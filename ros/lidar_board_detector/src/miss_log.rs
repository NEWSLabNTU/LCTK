//! Rate limiting for the per-frame "no board selected" log.
//!
//! Without a board in view the selector misses on every frame, and logging each
//! miss at INFO buried the few lines that matter: in one four-minute Constellation
//! run, 139 of 940 log lines were this message (#161). A miss is still worth
//! seeing, so this keeps the first one, any change of reason, and a periodic count
//! of the repeats in between.
//!
//! The policy is kept free of ROS and of the clock so it can be tested: the caller
//! passes `now` and does the logging.

use std::time::{Duration, Instant};

/// What to log for one observation.
#[derive(Debug, PartialEq, Eq)]
pub enum MissReport {
    /// Log this miss in full. `unreported` is how many repeats of the previous
    /// reason went unlogged since its last line.
    Full { unreported: u64 },
    /// The same reason has repeated `repeats` times over `elapsed` without a line.
    Summary { repeats: u64, elapsed: Duration },
    /// Suppressed.
    Quiet,
}

/// Repeated misses since a reason was last logged.
#[derive(Debug, PartialEq, Eq)]
pub struct Unreported {
    pub reason: &'static str,
    pub repeats: u64,
    pub elapsed: Duration,
}

#[derive(Debug)]
pub struct MissLog {
    period: Duration,
    current: Option<&'static str>,
    repeats: u64,
    since: Option<Instant>,
}

impl MissLog {
    pub const fn new(period: Duration) -> Self {
        Self {
            period,
            current: None,
            repeats: 0,
            since: None,
        }
    }

    /// A frame missed for `reason`. `reason` identifies the gate that failed, not
    /// the frame's measured numbers, which vary on every frame.
    pub fn miss(&mut self, reason: &'static str, now: Instant) -> MissReport {
        if self.current != Some(reason) {
            let unreported = self.repeats;
            self.current = Some(reason);
            self.repeats = 0;
            self.since = Some(now);
            return MissReport::Full { unreported };
        }
        self.repeats += 1;
        let since = *self.since.get_or_insert(now);
        let elapsed = now.saturating_duration_since(since);
        if elapsed < self.period {
            return MissReport::Quiet;
        }
        let repeats = self.repeats;
        self.repeats = 0;
        self.since = Some(now);
        MissReport::Summary { repeats, elapsed }
    }

    /// A board was selected: the next miss is news again. Returns the repeats of
    /// the reason that was in force, if any went unlogged.
    pub fn hit(&mut self, now: Instant) -> Option<Unreported> {
        let reason = self.current.take()?;
        let repeats = std::mem::take(&mut self.repeats);
        let since = self.since.take().unwrap_or(now);
        (repeats > 0).then(|| Unreported {
            reason,
            repeats,
            elapsed: now.saturating_duration_since(since),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const PERIOD: Duration = Duration::from_secs(10);

    fn at(start: Instant, ms: u64) -> Instant {
        start + Duration::from_millis(ms)
    }

    #[test]
    fn first_miss_is_logged_and_repeats_are_suppressed() {
        let t0 = Instant::now();
        let mut log = MissLog::new(PERIOD);
        assert_eq!(
            log.miss("no clusters", t0),
            MissReport::Full { unreported: 0 }
        );
        for frame in 1..50 {
            assert_eq!(
                log.miss("no clusters", at(t0, frame * 100)),
                MissReport::Quiet
            );
        }
    }

    #[test]
    fn a_new_reason_is_logged_with_the_previous_reasons_unlogged_count() {
        let t0 = Instant::now();
        let mut log = MissLog::new(PERIOD);
        log.miss("no clusters", t0);
        log.miss("no clusters", at(t0, 100));
        log.miss("no clusters", at(t0, 200));
        assert_eq!(
            log.miss("flatness", at(t0, 300)),
            MissReport::Full { unreported: 2 }
        );
        assert_eq!(log.miss("flatness", at(t0, 400)), MissReport::Quiet);
    }

    #[test]
    fn repeats_are_summarized_once_per_period() {
        let t0 = Instant::now();
        let mut log = MissLog::new(PERIOD);
        log.miss("no clusters", t0);
        let mut summaries = Vec::new();
        // 10 Hz for 25 s.
        for frame in 1..=250 {
            if let MissReport::Summary { repeats, elapsed } =
                log.miss("no clusters", at(t0, frame * 100))
            {
                summaries.push((repeats, elapsed));
            }
        }
        assert_eq!(
            summaries,
            vec![
                (100, Duration::from_secs(10)),
                (100, Duration::from_secs(10)),
            ]
        );
    }

    #[test]
    fn a_hit_reports_unlogged_repeats_and_rearms_the_first_line() {
        let t0 = Instant::now();
        let mut log = MissLog::new(PERIOD);
        log.miss("no clusters", t0);
        log.miss("no clusters", at(t0, 100));
        assert_eq!(
            log.hit(at(t0, 200)),
            Some(Unreported {
                reason: "no clusters",
                repeats: 1,
                elapsed: Duration::from_millis(200),
            })
        );
        assert_eq!(log.hit(at(t0, 300)), None);
        assert_eq!(
            log.miss("no clusters", at(t0, 400)),
            MissReport::Full { unreported: 0 }
        );
    }

    #[test]
    fn a_hit_after_a_single_miss_reports_nothing() {
        let t0 = Instant::now();
        let mut log = MissLog::new(PERIOD);
        log.miss("no clusters", t0);
        assert_eq!(log.hit(at(t0, 100)), None);
    }
}
