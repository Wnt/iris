// Platform specific implementations

use std::cell::Cell;
use std::sync::atomic::{AtomicU64, Ordering::{Acquire, Relaxed, Release}};
use std::sync::{Mutex, Once, OnceLock};

static HOST_CLOCK: OnceLock<(quanta::Clock, u64)> = OnceLock::new();

thread_local! {
    /// The largest reading this thread was given, so none reads below its own earlier one.
    static LAST: Cell<u64> = const { Cell::new(0) };
}

/// Host nanoseconds since the first call. Another socket's TSC can run a few hundred ns behind,
/// so take a difference of readings from two threads with `saturating_sub` (or modularly).
#[inline]
pub fn get_host_ticks() -> u64 {
    let (c, t0) = HOST_CLOCK.get_or_init(|| {
        let c = quanta::Clock::new();
        let t0 = c.raw();
        (c, t0)
    });
    let t = c.delta_as_nanos(*t0, c.raw());
    LAST.with(|l| {
        let t = t.max(l.get());
        l.set(t);
        t
    })
}

/// How often the beat thread notes that the process runs.
const BEAT_NS: u64 = 250_000_000;
/// Silence of the beat that means the whole process was stopped, and not that the host is busy.
/// A shorter stop stays in the clock; a guest soon catches up with that.
const STOPPED_NS: u64 = 3_000_000_000;

/// Host time less the time this process was stopped (SIGSTOP), so that a machine sees no gap.
struct Awake {
    /// The last beat.
    beat: AtomicU64,
    /// Nanoseconds stopped so far. Written before `beat`, under `lock`.
    stopped: AtomicU64,
    lock: Mutex<()>,
}

impl Awake {
    const fn new() -> Self {
        Awake { beat: AtomicU64::new(0), stopped: AtomicU64::new(0), lock: Mutex::new(()) }
    }

    /// The reading for host time `t`. Up to two beats of a stop stay in it: the last beat
    /// is older than the last reading, and the clock must not step back.
    #[inline]
    fn at(&self, t: u64) -> u64 {
        if t.saturating_sub(self.beat.load(Acquire)) > STOPPED_NS {
            self.resumed(t);
        }
        t.saturating_sub(self.stopped.load(Relaxed))
    }

    #[cold]
    fn resumed(&self, t: u64) {
        let _g = self.lock.lock().unwrap_or_else(|e| e.into_inner());
        let gap = t.saturating_sub(self.beat.load(Relaxed));
        if gap > STOPPED_NS {
            self.stopped.fetch_add(gap - 2 * BEAT_NS, Relaxed);
            self.beat.store(t, Release);
            eprintln!("iris: the process was stopped for {} s; the machine's clock leaves that out", gap / 1_000_000_000);
        }
    }

    fn beat(&self, t: u64) {
        self.at(t);
        self.beat.fetch_max(t, Release);
    }
}

/// `get_host_ticks` without the time the process was stopped. A guest that finds hours gone
/// works through every clock tick it missed, one by one, and answers nothing meanwhile.
#[inline]
pub fn get_awake_ticks() -> u64 {
    static AWAKE: Awake = Awake::new();
    static BEAT: Once = Once::new();
    thread_local! {
        static LAST_AWAKE: Cell<u64> = const { Cell::new(0) };
    }
    BEAT.call_once(|| {
        AWAKE.beat.store(get_host_ticks(), Release);
        let _ = std::thread::Builder::new().name("awake-clock".into()).spawn(|| loop {
            AWAKE.beat(get_host_ticks());
            std::thread::sleep(std::time::Duration::from_nanos(BEAT_NS));
        });
    });
    let t = AWAKE.at(get_host_ticks());
    LAST_AWAKE.with(|l| {
        let t = t.max(l.get());
        l.set(t);
        t
    })
}

/// Ticks per second of `get_host_ticks`.
pub fn get_host_tick_frequency() -> u64 {
    1_000_000_000
}

#[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
pub mod x86 {
    use std::arch::asm;
    /// Set FPU rounding mode to match MIPS FCSR
    /// MIPS RM (bits 1:0): 0=RN, 1=RZ, 2=RP, 3=RM
    /// x86 MXCSR (bits 14:13): 00=RN, 01=RM, 10=RP, 11=RZ
    pub fn set_fpu_mode(mips_rm: u8) {
        let x86_rm = match mips_rm & 0x3 {
            0 => 0b00, // Nearest
            1 => 0b11, // Zero (Truncate)
            2 => 0b10, // +Inf (Up)
            3 => 0b01, // -Inf (Down)
            _ => unreachable!(),
        };

        unsafe {
            let mut mxcsr: u32 = 0;
            // Read MXCSR
            asm!("stmxcsr [{}]", in(reg) &mut mxcsr, options(nostack));
            
            // Clear rounding bits (14:13)
            mxcsr &= !(0x3 << 13);
            // Set new rounding bits
            mxcsr |= x86_rm << 13;
            
            // Write MXCSR
            asm!("ldmxcsr [{}]", in(reg) &mxcsr, options(nostack));
        }
    }

    /// Get FPU status flags translated to MIPS FCSR format (bits 6:2)
    pub fn get_fpu_status() -> u32 {
        let mut mxcsr: u32 = 0;
        unsafe {
            asm!("stmxcsr [{}]", in(reg) &mut mxcsr, options(nostack));
        }
        
        let mut mips_flags = 0;
        if (mxcsr & 0x01) != 0 { mips_flags |= 1 << 6; } // Invalid -> V
        if (mxcsr & 0x04) != 0 { mips_flags |= 1 << 5; } // DivZero -> Z
        if (mxcsr & 0x08) != 0 { mips_flags |= 1 << 4; } // Overflow -> O
        if (mxcsr & 0x10) != 0 { mips_flags |= 1 << 3; } // Underflow -> U
        if (mxcsr & 0x20) != 0 { mips_flags |= 1 << 2; } // Inexact -> I
        
        mips_flags
    }

    /// Clear FPU status flags
    pub fn clear_fpu_status() {
        unsafe {
            let mut mxcsr: u32 = 0;
            asm!("stmxcsr [{}]", in(reg) &mut mxcsr, options(nostack));
            mxcsr &= !0x3F; // Clear sticky flags
            asm!("ldmxcsr [{}]", in(reg) &mxcsr, options(nostack));
        }
    }
}

#[cfg(target_arch = "aarch64")]
pub mod aarch64 {
    use std::arch::asm;
    /// Set FPU rounding mode to match MIPS FCSR
    /// MIPS RM (bits 1:0): 0=RN, 1=RZ, 2=RP, 3=RM
    /// ARM64 FPCR (bits 23:22): 00=RN, 01=RP, 10=RM, 11=RZ
    pub fn set_fpu_mode(mips_rm: u8) {
        let arm_rm = match mips_rm & 0x3 {
            0 => 0b00, // Nearest
            1 => 0b11, // Zero
            2 => 0b01, // +Inf
            3 => 0b10, // -Inf
            _ => unreachable!(),
        };

        unsafe {
            let mut fpcr: u64;
            asm!("mrs {}, fpcr", out(reg) fpcr, options(nomem, nostack));
            
            // Clear RMode bits (23:22)
            fpcr &= !(0x3 << 22);
            // Set new RMode bits
            fpcr |= (arm_rm as u64) << 22;
            
            asm!("msr fpcr, {}", in(reg) fpcr, options(nomem, nostack));
        }
    }

    /// Get FPU status flags translated to MIPS FCSR format (bits 6:2)
    pub fn get_fpu_status() -> u32 {
        let fpsr: u64;
        unsafe {
            asm!("mrs {}, fpsr", out(reg) fpsr, options(nomem, nostack));
        }
        
        let mut mips_flags = 0;
        if (fpsr & 0x01) != 0 { mips_flags |= 1 << 6; } // Invalid -> V
        if (fpsr & 0x02) != 0 { mips_flags |= 1 << 5; } // DivZero -> Z
        if (fpsr & 0x04) != 0 { mips_flags |= 1 << 4; } // Overflow -> O
        if (fpsr & 0x08) != 0 { mips_flags |= 1 << 3; } // Underflow -> U
        if (fpsr & 0x10) != 0 { mips_flags |= 1 << 2; } // Inexact -> I
        
        mips_flags
    }

    /// Clear FPU status flags
    pub fn clear_fpu_status() {
        unsafe {
            let zero: u64 = 0;
            asm!("msr fpsr, {}", in(reg) zero, options(nomem, nostack));
        }
    }
}

// Fallback
#[cfg(not(any(target_arch = "x86", target_arch = "x86_64", target_arch = "aarch64")))]
pub mod generic {
    pub fn set_fpu_mode(_mips_rm: u8) {
        // Not implemented
    }

    pub fn get_fpu_status() -> u32 {
        0
    }

    pub fn clear_fpu_status() {
        // Not implemented
    }
}

#[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
pub use x86::*;

#[cfg(target_arch = "aarch64")]
pub use aarch64::*;

#[cfg(not(any(target_arch = "x86", target_arch = "x86_64", target_arch = "aarch64")))]
pub use generic::*;

#[cfg(test)]
mod tests {
    #[test]
    fn host_ticks_never_read_below_an_earlier_reading_from_any_thread() {
        let hs: Vec<_> = (0..4).map(|_| std::thread::spawn(|| (0..50_000).map(|_| super::get_host_ticks()).collect::<Vec<_>>())).collect();
        let last = super::get_host_ticks();
        for h in hs {
            assert!(h.join().unwrap().windows(2).all(|w| w[0] <= w[1]));
        }
        assert!(super::get_host_ticks() >= last);
    }

    #[test]
    fn a_stop_of_the_process_is_left_out_of_the_awake_clock() {
        use super::{Awake, BEAT_NS, STOPPED_NS};
        const HOURS: u64 = 12_487 * 1_000_000_000;
        let c = Awake::new();
        c.beat(BEAT_NS);
        assert_eq!(c.at(BEAT_NS + STOPPED_NS), BEAT_NS + STOPPED_NS, "a late beat is no stop");
        let before = c.at(2 * BEAT_NS - 1);
        let after = c.at(2 * BEAT_NS + HOURS);
        assert!(after >= before && after - before <= 2 * BEAT_NS, "{before} -> {after}");
        assert_eq!(c.at(2 * BEAT_NS + HOURS + 5), after + 5, "and it runs on from there");
        c.beat(3 * BEAT_NS + HOURS);
        assert_eq!(c.at(3 * BEAT_NS + HOURS), after + BEAT_NS, "one stop is left out once");
    }
}
