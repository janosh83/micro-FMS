//! Comparing a replay's commands with the original flight's: what a code or tuning change does to
//! the same flight.
//!
//! The replay (`replay.rs`) hands over both sides in log time: the original FMS's commands as it
//! reads them from the log, and the replaying FMS's as it sends them. Each replayed command is
//! paired with the nearest original of the same kind within `PAIR_WINDOW_US`, then the pairs are
//! compared. No I/O here, so it is tested on made-up commands.

use crate::lnav;
use mavlink::dialects::ardupilotmega::{MavCmd, MavMessage};

/// Two commands this close in log time answer the same cycle. The loop runs at 2 Hz, so the next
/// cycle's is 500 ms away.
const PAIR_WINDOW_US: u64 = 250_000;
/// Smaller differences are rounding (the commands carry `f32`).
const SAME_COURSE_DEG: f64 = 0.5;
const SAME_ALT_M: f64 = 0.5;
const SAME_SPEED_MPS: f64 = 0.1;
const SAME_ACCEL_MPS2: f64 = 0.01;
/// How many differences the report lists one by one.
const LISTED: usize = 10;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Course,
    Altitude,
    Speed,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Command {
    pub time_us: u64,
    pub kind: Kind,
    /// Course in degrees, or altitude in meters.
    pub value: f64,
    /// For a course, the turn's centripetal acceleration limit (the bank limit); 0 for altitude.
    pub accel_mps2: f64,
}

impl Command {
    /// The FMS's guided commands (`guided.rs`); `None` for any other message.
    pub fn from_message(time_us: u64, message: &MavMessage) -> Option<Self> {
        let MavMessage::COMMAND_INT(c) = message else {
            return None;
        };
        let (kind, value, accel_mps2) = match c.command {
            MavCmd::MAV_CMD_GUIDED_CHANGE_HEADING => (Kind::Course, c.param2, c.param3),
            MavCmd::MAV_CMD_GUIDED_CHANGE_ALTITUDE => (Kind::Altitude, c.z, 0.0),
            MavCmd::MAV_CMD_GUIDED_CHANGE_SPEED => (Kind::Speed, c.param2, 0.0),
            _ => return None,
        };
        Some(Command {
            time_us,
            kind,
            value: value as f64,
            accel_mps2: accel_mps2 as f64,
        })
    }

    /// How far apart two commands of the same kind are, in the kind's unit; courses across north.
    fn difference(&self, other: &Command) -> f64 {
        match self.kind {
            Kind::Course => lnav::course_change_deg(self.value, other.value).abs(),
            Kind::Altitude | Kind::Speed => (other.value - self.value).abs(),
        }
    }

    fn same_as(&self, other: &Command) -> bool {
        let tolerance = match self.kind {
            Kind::Course => SAME_COURSE_DEG,
            Kind::Altitude => SAME_ALT_M,
            Kind::Speed => SAME_SPEED_MPS,
        };
        self.difference(other) <= tolerance
            && (self.accel_mps2 - other.accel_mps2).abs() <= SAME_ACCEL_MPS2
    }
}

/// Both sides as the replay goes. Each arrives in time order.
#[derive(Debug, Default)]
pub struct Comparison {
    original: Vec<Command>,
    replayed: Vec<Command>,
}

/// One moment where the two differ. `None` on a side that sent nothing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Difference {
    pub time_us: u64,
    pub kind: Kind,
    pub original: Option<Command>,
    pub replayed: Option<Command>,
}

/// The result for one kind of command.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct Tally {
    pub original: usize,
    pub replayed: usize,
    pub same: usize,
    /// Paired, but different.
    pub differ: usize,
    pub only_original: usize,
    pub only_replayed: usize,
    /// The largest difference between paired commands, in the kind's unit.
    pub max_difference: f64,
}

impl Comparison {
    pub fn original(&mut self, command: Command) {
        self.original.push(command);
    }

    pub fn replayed(&mut self, command: Command) {
        self.replayed.push(command);
    }

    /// Pairs the commands of `kind` and tallies them. All differences of every kind, in time
    /// order, go to `differences`.
    fn tally(&self, kind: Kind, differences: &mut Vec<Difference>) -> Tally {
        let original: Vec<&Command> = self.original.iter().filter(|c| c.kind == kind).collect();
        let replayed: Vec<&Command> = self.replayed.iter().filter(|c| c.kind == kind).collect();
        let mut tally = Tally {
            original: original.len(),
            replayed: replayed.len(),
            ..Tally::default()
        };
        let mut paired = vec![false; original.len()];
        // Both lists are in time order, so the candidates for each replayed command start where
        // the last pairing left off: one pass, like merging two sorted lists.
        let mut first = 0;
        for r in &replayed {
            while first < original.len() && original[first].time_us + PAIR_WINDOW_US < r.time_us {
                first += 1;
            }
            let nearest = (first..original.len())
                .take_while(|&i| original[i].time_us <= r.time_us + PAIR_WINDOW_US)
                .filter(|&i| !paired[i])
                .min_by_key(|&i| original[i].time_us.abs_diff(r.time_us));
            let Some(i) = nearest else {
                tally.only_replayed += 1;
                differences.push(Difference {
                    time_us: r.time_us,
                    kind,
                    original: None,
                    replayed: Some(**r),
                });
                continue;
            };
            paired[i] = true;
            let o = original[i];
            tally.max_difference = tally.max_difference.max(o.difference(r));
            if o.same_as(r) {
                tally.same += 1;
            } else {
                tally.differ += 1;
                differences.push(Difference {
                    time_us: o.time_us,
                    kind,
                    original: Some(*o),
                    replayed: Some(**r),
                });
            }
        }
        for (o, _) in original.iter().zip(&paired).filter(|(_, p)| !**p) {
            tally.only_original += 1;
            differences.push(Difference {
                time_us: o.time_us,
                kind,
                original: Some(**o),
                replayed: None,
            });
        }
        tally
    }

    /// The comparison as text, with times in seconds from `start_us` (the log's first record).
    pub fn report(&self, start_us: u64) -> String {
        let mut differences = Vec::new();
        let course = self.tally(Kind::Course, &mut differences);
        let altitude = self.tally(Kind::Altitude, &mut differences);
        let speed = self.tally(Kind::Speed, &mut differences);
        differences.sort_by_key(|d| d.time_us);

        let mut out = String::from("Commands, replay against the original:\n");
        let mut kinds = vec![("course", "°", &course), ("altitude", " m", &altitude)];
        // Speeds only where the mission had any.
        if speed.original + speed.replayed > 0 {
            kinds.push(("speed", " m/s", &speed));
        }
        for (name, unit, t) in kinds {
            out += &format!(
                "  {name:<8} {} original, {} replayed: {} the same, {} differ (at most {:.1}{unit}), \
                 {} only in the original, {} only in the replay\n",
                t.original,
                t.replayed,
                t.same,
                t.differ,
                t.max_difference,
                t.only_original,
                t.only_replayed
            );
        }
        if differences.is_empty() {
            out += "  No differences.\n";
            return out;
        }
        let shown = differences.len().min(LISTED);
        out += &format!("  First {shown} of {} differences:\n", differences.len());
        for d in &differences[..shown] {
            let show = |c: Option<Command>| match (c, d.kind) {
                (None, _) => "none".to_string(),
                (Some(c), Kind::Course) => {
                    format!("{:5.1}° at {:.2} m/s²", c.value, c.accel_mps2)
                }
                (Some(c), Kind::Altitude) => format!("{:5.1} m", c.value),
                (Some(c), Kind::Speed) => format!("{:5.1} m/s", c.value),
            };
            let seconds = d.time_us.saturating_sub(start_us) as f64 / 1e6;
            out += &format!(
                "  {seconds:8.1} s  {:<8} {} -> {}\n",
                format!("{:?}", d.kind).to_lowercase(),
                show(d.original),
                show(d.replayed)
            );
        }
        out
    }

    /// Whether the replay commanded exactly what the original did.
    #[cfg(test)]
    pub fn is_same(&self) -> bool {
        let mut differences = Vec::new();
        for kind in [Kind::Course, Kind::Altitude, Kind::Speed] {
            self.tally(kind, &mut differences);
        }
        differences.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn course(time_ms: u64, deg: f64) -> Command {
        Command {
            time_us: time_ms * 1000,
            kind: Kind::Course,
            value: deg,
            accel_mps2: 5.66,
        }
    }

    fn alt(time_ms: u64, m: f64) -> Command {
        Command {
            time_us: time_ms * 1000,
            kind: Kind::Altitude,
            value: m,
            accel_mps2: 0.0,
        }
    }

    fn compare(original: &[Command], replayed: &[Command]) -> Comparison {
        let mut c = Comparison::default();
        original.iter().for_each(|&o| c.original(o));
        replayed.iter().for_each(|&r| c.replayed(r));
        c
    }

    #[test]
    fn the_same_commands_a_little_later_are_the_same() {
        let c = compare(
            &[
                course(0, 90.0),
                alt(0, 80.0),
                course(500, 91.0),
                alt(500, 80.0),
            ],
            &[
                course(30, 90.0),
                alt(30, 80.2),
                course(540, 91.1),
                alt(540, 80.0),
            ],
        );
        assert!(c.is_same(), "{}", c.report(0));
        let mut differences = Vec::new();
        let t = c.tally(Kind::Course, &mut differences);
        assert_eq!((t.original, t.replayed, t.same), (2, 2, 2));
    }

    #[test]
    fn courses_are_compared_across_north() {
        let c = compare(&[course(0, 359.8)], &[course(0, 0.1)]);
        assert!(c.is_same(), "{}", c.report(0));
    }

    #[test]
    fn differences_missing_and_extra_commands_are_counted() {
        let c = compare(
            &[course(0, 90.0), course(500, 95.0), course(1000, 100.0)],
            // The second is 5° off; the third was not sent; one more came a cycle later.
            &[course(0, 90.0), course(500, 100.0), course(1500, 105.0)],
        );
        let mut differences = Vec::new();
        let t = c.tally(Kind::Course, &mut differences);
        assert_eq!(
            (t.same, t.differ, t.only_original, t.only_replayed),
            (1, 1, 1, 1)
        );
        assert!((t.max_difference - 5.0).abs() < 1e-9);
        assert_eq!(differences.len(), 3);
        assert!(!c.is_same());
        let report = c.report(0);
        assert!(
            report.contains("0.5 s  course    95.0° at 5.66 m/s² -> 100.0° at 5.66 m/s²"),
            "{report}"
        );
    }

    #[test]
    fn a_changed_bank_limit_is_a_difference() {
        let mut replayed = course(0, 90.0);
        replayed.accel_mps2 = 4.06;
        assert!(!compare(&[course(0, 90.0)], &[replayed]).is_same());
    }

    #[test]
    fn each_original_pairs_with_one_replayed_command() {
        // Two replayed commands in one cycle: the second has no original left to pair with.
        let c = compare(&[alt(0, 80.0)], &[alt(0, 80.0), alt(100, 80.0)]);
        let mut differences = Vec::new();
        let t = c.tally(Kind::Altitude, &mut differences);
        assert_eq!((t.same, t.only_replayed), (1, 1));
    }

    #[test]
    fn only_guided_commands_are_read() {
        let heading = crate::guided::change_course(1, 123.0, 25.0);
        let c = Command::from_message(7, &heading).unwrap();
        assert_eq!((c.kind, c.time_us), (Kind::Course, 7));
        assert!((c.value - 123.0).abs() < 1e-4);
        let target = crate::vnav::Target {
            alt_m: 80.0,
            mode: crate::vnav::Mode::Level,
        };
        let a = Command::from_message(8, &crate::guided::change_altitude(1, target)).unwrap();
        assert_eq!((a.kind, a.value), (Kind::Altitude, 80.0));
        let heartbeat = MavMessage::HEARTBEAT(Default::default());
        assert!(Command::from_message(9, &heartbeat).is_none());
    }

    #[test]
    fn speeds_are_compared_and_shown_only_if_any() {
        let speed = |time_ms: u64, mps: f64| Command {
            time_us: time_ms * 1000,
            kind: Kind::Speed,
            value: mps,
            accel_mps2: 0.0,
        };
        let c = compare(&[speed(0, 18.0)], &[speed(0, 20.0)]);
        assert!(!c.is_same());
        assert!(
            c.report(0)
                .contains("  speed    1 original, 1 replayed: 0 the same, 1 differ")
        );
        let message = crate::guided::change_speed(1, 18.0);
        assert_eq!(Command::from_message(0, &message), Some(speed(0, 18.0)));
        assert!(
            !compare(&[course(0, 90.0)], &[course(0, 90.0)])
                .report(0)
                .contains("speed")
        );
    }
}
