//! The FMS's clock: real time when flying, faster (or slower) when replaying a flight log.
//!
//! Everything that waits or measures time asks the clock: the control loop's tick, the age of the
//! position, the mission reply timeout and the replay's pace. Run at 10x, all of them run 10x
//! faster together, so a replay makes the same decisions in a tenth of the time.
//!
//! Clock time is given as an `Instant`, so the code using it reads as with real time. At 1x it is
//! real time; at other speeds it runs ahead of (or behind) the real `Instant::now()`.

use std::thread;
use std::time::{Duration, Instant};

/// `Copy`: a clock is two plain numbers, so each thread simply gets its own copy. The copies agree
/// because they share `start`.
#[derive(Clone, Copy, Debug)]
pub struct Clock {
    start: Instant,
    speed: f64,
}

impl Clock {
    pub fn real() -> Self {
        Clock::with_speed(1.0)
    }

    /// A clock running `speed` times as fast as real time. `speed` must be positive and finite
    /// (checked where it is read from the command line).
    pub fn with_speed(speed: f64) -> Self {
        debug_assert!(speed > 0.0 && speed.is_finite(), "clock speed {speed}");
        Clock {
            start: Instant::now(),
            speed,
        }
    }

    /// The current clock time.
    pub fn now(&self) -> Instant {
        if self.speed == 1.0 {
            return Instant::now();
        }
        self.start + self.start.elapsed().mul_f64(self.speed)
    }

    /// The real time that `clock_time` takes, e.g. for `recv_timeout`.
    pub fn real_time(&self, clock_time: Duration) -> Duration {
        clock_time.div_f64(self.speed)
    }

    /// Sleeps for `clock_time` of clock time.
    pub fn sleep(&self, clock_time: Duration) {
        thread::sleep(self.real_time(clock_time));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_fast_clock_runs_ahead_of_real_time() {
        let clock = Clock::with_speed(10.0);
        let (start, real_start) = (clock.now(), Instant::now());
        clock.sleep(Duration::from_millis(500));
        let (clock_elapsed, real_elapsed) = (clock.now() - start, real_start.elapsed());
        assert!(
            clock_elapsed >= Duration::from_millis(500),
            "{clock_elapsed:?}"
        );
        assert!(
            real_elapsed < Duration::from_millis(300),
            "{real_elapsed:?}"
        );
    }

    #[test]
    fn real_durations_scale_with_speed() {
        let clock = Clock::with_speed(4.0);
        assert_eq!(
            clock.real_time(Duration::from_secs(2)),
            Duration::from_millis(500)
        );
        assert_eq!(
            Clock::real().real_time(Duration::from_secs(2)),
            Duration::from_secs(2)
        );
    }
}
