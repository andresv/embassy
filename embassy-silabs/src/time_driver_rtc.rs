//! `embassy-time` driver on the Series 0 24-bit RTC (`time-driver-rtc`), at 32768 Hz on LFACLK.
//!
//! Series 0 TIMERs are 16-bit, and their power-of-two prescalers cannot make an exact 1 MHz tick
//! from HFRCO at 14 MHz or HFXO at 48 MHz.

use core::cell::{Cell, RefCell};
use core::sync::atomic::{AtomicU32, Ordering, compiler_fence};
use core::task::Waker;

use critical_section::CriticalSection;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_time_driver::Driver;
use embassy_time_queue_utils::Queue;

use crate::interrupt::typelevel::Interrupt;
use crate::pac::RTC;
use crate::peripherals;

/// Half the 24-bit counter range.
///
/// `period` counts half wraps, like the embassy-nrf RTC driver: the overflow (counter 0) and COMP1
/// (counter `HALF`) interrupts each add 1. Its parity gives the counter half, so `now()` stays
/// correct when it races an overflow.
const HALF: u32 = 0x80_0000;
/// 24-bit counter mask.
const MASK: u32 = 0xFF_FFFF;
/// Alarm distance below which the COMP0 interrupt is armed.
const ARM_AHEAD: u64 = 0xC0_0000;
// COMP0 matching, measured on an EFM32GG390F1024 at 14, 21 and 48 MHz with LFRCO and LFXO:
//
// - `IF.COMP0` sets when the counter goes from COMP0 to COMP0 + 1, up to about 1 µs before `CNT`
//   reads COMP0 + 1. COMP0 is therefore one less than the alarm, and the interrupt waits for the
//   counter to reach the alarm.
// - A COMP0 value one ahead of the counter is always matched, even when written at the end of a
//   tick. A COMP0 value equal to the counter can be missed.
//
// COMP0, COMP1 and CTRL are in the LF clock domain, and a write while `SYNCBUSY` is set is lost,
// so each write waits for `SYNCBUSY`, and each COMP0 write is also waited for afterwards.

/// `RtcDriver::comp0` before the first COMP0 write: no 24-bit value.
const COMP0_UNKNOWN: u32 = u32::MAX;

#[inline]
fn calc_now(period: u32, counter: u32) -> u64 {
    ((period as u64) << 23) + ((counter ^ ((period & 1) << 23)) as u64)
}

pub(crate) struct RtcDriver {
    period: AtomicU32,
    state: Mutex<CriticalSectionRawMutex, State>,
}

/// Alarm state. `comp0` and `armed` mirror the RTC registers.
struct State {
    alarm: Cell<u64>,
    /// The value last written to COMP0.
    ///
    /// Each `Timer` poll schedules a wake-up, mostly with an unchanged alarm. Skipping the write of
    /// an unchanged value saves its `SYNCBUSY` wait, up to 3 LFACLK cycles in a critical section.
    comp0: Cell<u32>,
    /// `IEN.COMP0`, so arming doesn't need a read-modify-write of the LE register.
    armed: Cell<bool>,
    queue: RefCell<Queue>,
}

embassy_time_driver::time_driver_impl!(static DRIVER: RtcDriver = RtcDriver {
    period: AtomicU32::new(0),
    state: Mutex::new(State {
        alarm: Cell::new(u64::MAX),
        comp0: Cell::new(COMP0_UNKNOWN),
        armed: Cell::new(false),
        queue: RefCell::new(Queue::new()),
    }),
});

// Without `rt` there is no RTC interrupt handler to call these methods.
#[cfg_attr(not(feature = "rt"), allow(dead_code))]
impl RtcDriver {
    fn init(&'static self, _cs: CriticalSection, irq_prio: crate::interrupt::Priority) {
        // `cmu::init_clocks` has started LFACLK.
        crate::cmu::enable::<peripherals::RTC>();

        // A bootloader can have changed `LFAPRESC0.RTC`.
        crate::cmu::set_divider::<peripherals::RTC>(1);
        let rtc_clk = crate::cmu::frequency::<peripherals::RTC>().0 as u64;
        assert!(
            rtc_clk == embassy_time_driver::TICK_HZ,
            "time-driver-rtc: the RTC clock is not TICK_HZ (32768 Hz)"
        );

        // Stop the RTC. A disable and enable restarts the counter at 0.
        while RTC.syncbusy().read().ctrl() {}
        RTC.ctrl().write(|_| {});

        // A COMP0 write still in sync, from a bootloader, would make `set_alarm`'s first write
        // lost while `comp0` caches it.
        while RTC.syncbusy().read().comp0() {}

        // COMP1 marks the half period, and COMP0 is the alarm.
        while RTC.syncbusy().read().comp1() {}
        RTC.comp1().write(|w| w.set_comp1(HALF));

        RTC.if_clr().write(|w| {
            w.set_of(true);
            w.set_comp0(true);
            w.set_comp1(true);
        });
        RTC.ien().write(|w| {
            w.set_of(true);
            w.set_comp1(true);
        });

        while RTC.syncbusy().read().ctrl() {}
        RTC.ctrl().write(|w| w.set_en(true));

        <crate::interrupt::typelevel::RTC as Interrupt>::unpend();
        <crate::interrupt::typelevel::RTC as Interrupt>::set_priority(irq_prio);
        unsafe { <crate::interrupt::typelevel::RTC as Interrupt>::enable() };
    }

    pub(crate) fn on_interrupt(&self) {
        // `set_alarm` clears `IF.COMP0` in the critical section that changes COMP0, so a flag read
        // in the same critical section as `alarm` is a match of the COMP0 value for that alarm.
        let (flags, armed_alarm) = critical_section::with(|cs| {
            let flags = RTC.if_().read();
            RTC.if_clr().write_value(flags);
            let state = self.state.borrow(cs);
            let alarm = (flags.comp0() && state.armed.get()).then(|| state.alarm.get());
            (flags, alarm)
        });

        if flags.of() {
            self.next_period();
        }
        if flags.comp1() {
            self.next_period();
        }
        if let Some(alarm) = armed_alarm {
            // The flag can be ahead of `CNT` by about 1 µs. Waiting keeps the alarm from being
            // early. The counter is then leaving `alarm - 1`, so the wait is at most that 1 µs.
            while self.now() + 1 == alarm {}
            critical_section::with(|cs| self.trigger_alarm(cs));
        }
    }

    fn next_period(&self) {
        critical_section::with(|cs| {
            // Only the ISR changes `period`, so a relaxed RMW is safe.
            let period = self.period.load(Ordering::Relaxed) + 1;
            self.period.store(period, Ordering::Relaxed);
            let t = (period as u64) << 23;

            let state = self.state.borrow(cs);
            if state.alarm.get() < t + ARM_AHEAD {
                // A far alarm wrote COMP0 with the interrupt off; the counter matches it every
                // full wrap (~512 s), so clear a stale flag before arming.
                RTC.if_clr().write(|w| w.set_comp0(true));
                Self::arm(state, true);
            }
        });
    }

    /// Sets `IEN.COMP0`.
    fn arm(state: &State, on: bool) {
        if state.armed.get() != on {
            RTC.ien().modify(|w| w.set_comp0(on));
            state.armed.set(on);
        }
    }

    fn trigger_alarm(&self, cs: CriticalSection) {
        let state = self.state.borrow(cs);
        // `set_alarm` arms or disarms the interrupt on every return.
        state.alarm.set(u64::MAX);

        let mut next = state.queue.borrow_mut().next_expiration(self.now());
        while !self.set_alarm(state, next) {
            next = state.queue.borrow_mut().next_expiration(self.now());
        }
    }

    fn set_alarm(&self, state: &State, timestamp: u64) -> bool {
        state.alarm.set(timestamp);

        loop {
            let t = self.now();
            if timestamp <= t {
                Self::arm(state, false);
                state.alarm.set(u64::MAX);
                return false;
            }

            // Write COMP0 even for a far alarm, so `next_period` only has to arm the interrupt.
            // The match is at the end of the COMP0 count, so `timestamp - 1` fires at `timestamp`.
            let match_at = (timestamp - 1).max(t + 1);
            let value = match_at as u32 & MASK;
            let near = timestamp - t < ARM_AHEAD;
            let comp0 = &state.comp0;
            // Whether COMP0 is in effect and its flag untouched since before this call.
            let mut settled = false;
            if comp0.get() != value {
                RTC.comp0().write(|w| w.set_comp0(value));
                comp0.set(value);
                // Every write is waited for here, so no write finds `SYNCBUSY` set, and the check
                // below sees the new value in effect.
                while RTC.syncbusy().read().comp0() {}
                // A set flag is from the old value. A match of `value` cleared here means the
                // counter passed `match_at`, which the check below catches.
                RTC.if_clr().write(|w| w.set_comp0(true));
            } else if !(near && state.armed.get()) {
                // A set flag is from an earlier match of this value while the interrupt was off.
                // Arming the interrupt would fire it.
                RTC.if_clr().write(|w| w.set_comp0(true));
            } else {
                // COMP0 keeps its value and the interrupt stays armed: a set flag is a match of
                // `value`, and the pending interrupt handles it.
                settled = true;
            }

            if near {
                Self::arm(state, true);
                // If the counter reached `match_at` during the write, the match can be missed, and
                // the clear can have removed a flag set just before `CNT` changed, so try again.
                // A settled COMP0 still matches when the counter leaves `match_at`, and a retry
                // would move it a tick later. A second match is harmless: the interrupt finds
                // nothing expired.
                let t = self.now();
                if t < match_at || (settled && t == match_at) {
                    return true;
                }
            } else {
                Self::arm(state, false);
                return true;
            }
        }
    }
}

impl Driver for RtcDriver {
    fn now(&self) -> u64 {
        let period = self.period.load(Ordering::Relaxed);
        compiler_fence(Ordering::Acquire);
        let counter = RTC.cnt().read().cnt();
        calc_now(period, counter)
    }

    fn schedule_wake(&self, at: u64, waker: &Waker) {
        // `Timer` schedules a wake-up for a past deadline too: it always yields once.
        let now = self.now();
        if at <= now {
            waker.wake_by_ref();
            return;
        }
        critical_section::with(|cs| {
            let state = self.state.borrow(cs);
            let mut queue = state.queue.borrow_mut();
            // A future `alarm` is the earliest expiration in the queue, and `at` can only lower it.
            // Each poll of a pending `Timer` schedules again, so this skips most alarm updates. A
            // past `alarm` is updated anyway: its interrupt may be pending, or have been missed.
            let alarm = state.alarm.get();
            if queue.schedule_wake(at, waker) && (at < alarm || alarm <= now) {
                // A timer that expires after `now` makes `set_alarm` fail, and the loop dequeues it.
                let mut next = queue.next_expiration(now);
                while !self.set_alarm(state, next) {
                    next = queue.next_expiration(self.now());
                }
            }
        });
    }
}

pub(crate) fn init(cs: CriticalSection, irq_prio: crate::interrupt::Priority) {
    DRIVER.init(cs, irq_prio);
}

#[cfg(feature = "rt")]
pub(crate) const fn get_driver() -> &'static RtcDriver {
    &DRIVER
}
