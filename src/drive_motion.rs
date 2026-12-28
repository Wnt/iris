// license:BSD-3-Clause
// copyright-holders:osgallery lab
//! What the disk drives do, told as it happens: the lamp of a drive and the way
//! of its arm.
//!
//! The control socket (`ctlsock.rs`) listens while a client has asked for
//! `LAMPS`; until then a command costs one relaxed load here. Nothing of this
//! belongs to the machine's state, so no checkpoint knows of it.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::OnceLock;
use std::time::Instant;

use parking_lot::Mutex;

/// The whole way of the arm: places are told in this many parts of the disk.
pub const PLACES: u64 = 1024;
/// A listener that falls behind by so many commands misses the oldest.
const KEPT: usize = 512;

/// One read or write that a drive has done.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Access {
    /// Milliseconds of the host's clock since the first listener came.
    pub ms: u64,
    pub cdrom: bool,
    /// Where the arm stood before and where it stands now, if it moved.
    pub seek: Option<(u64, u64)>,
}

/// Where the arm of one drive stands, in blocks' own share of the disk.
#[derive(Debug, Default)]
pub struct Arm(AtomicU64);

static LISTENING: AtomicBool = AtomicBool::new(false);
static HEARD: Mutex<VecDeque<Access>> = Mutex::new(VecDeque::new());
static START: OnceLock<Instant> = OnceLock::new();

/// Milliseconds on the clock that [`Access::ms`] uses.
fn now() -> u64 {
    START.get_or_init(Instant::now).elapsed().as_millis() as u64
}

/// Starts or stops the listening. What was heard before is forgotten.
pub fn listen(on: bool) {
    let mut heard = HEARD.lock();
    heard.clear();
    now();
    LISTENING.store(on, Ordering::Relaxed);
}

/// Everything heard since the last call, oldest first.
pub fn take() -> VecDeque<Access> {
    std::mem::take(&mut *HEARD.lock())
}

/// The part of the disk that holds block `lba` of `blocks`.
fn place(lba: u64, blocks: u64) -> u64 {
    (u128::from(lba) * u128::from(PLACES) / u128::from(blocks.max(1))).min(u128::from(PLACES - 1)) as u64
}

impl Arm {
    /// The drive has read or written `count` blocks from `lba` on.
    pub fn went(&self, lba: u64, count: u64, blocks: u64, cdrom: bool) {
        // The arm is followed also while nobody listens, so that the first
        // way told is a true one.
        let to = place(lba, blocks);
        let from = self.0.swap(place(lba + count.saturating_sub(1), blocks), Ordering::Relaxed);
        if !LISTENING.load(Ordering::Relaxed) {
            return;
        }
        let access = Access { ms: now(), cdrom, seek: (from != to).then_some((from, to)) };
        let mut heard = HEARD.lock();
        if heard.len() == KEPT {
            heard.pop_front();
        }
        heard.push_back(access);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn places_span_the_disk() {
        assert_eq!([0, 500, 999].map(|lba| place(lba, 1000)), [0, 512, 1022]);
        assert_eq!(place(5, 0), PLACES - 1);
        assert_eq!(place(u64::MAX, u64::MAX), PLACES - 1);
    }

    #[test]
    fn a_way_is_told_only_when_the_arm_moves_and_somebody_listens() {
        let arm = Arm::default();
        arm.went(512, 8, 1024, false);
        listen(true);
        arm.went(520, 8, 1024, false);
        arm.went(527, 1, 1024, false);
        arm.went(100, 1, 1024, false);
        // Other tests may use disks at the same time: only these ways count here.
        let ways: Vec<_> = take().into_iter().filter_map(|a| a.seek).collect();
        listen(false);
        assert!(ways.contains(&(519, 520)) && ways.contains(&(527, 100)), "{ways:?}");
        assert!(!ways.iter().any(|&(_, to)| to == 527), "one place to the next in a read is no way: {ways:?}");
        arm.went(900, 1, 1024, false);
        assert!(!take().iter().any(|a| a.seek == Some((100, 900))));
    }
}
