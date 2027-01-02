//! FMS settings from a TOML file (`fms.toml`), so they can be changed on the Pi without a rebuild.
//!
//! A file that cannot be read, does not parse or holds unusable values is an error: the FMS
//! must not fly on settings that were not what the pilot meant. Keys left out take the defaults.

use crate::predict::BatterySettings;
use crate::route::Tuning;
use serde::Deserialize;
use std::fmt;
use std::path::Path;

/// Not `Copy`, unlike `Tuning`: a `String` owns memory on the heap, so copying it means
/// `.clone()`, said out loud.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Settings {
    /// Bank limit sent to ArduPlane with every course. ArduPlane also caps it at `ROLL_LIMIT_DEG`.
    pub max_bank_deg: f64,
    /// Where the web CDU listens, `address:port`.
    pub web_address: String,
    /// Directory for the flight logs, relative to where the FMS is started. Empty: no log.
    pub log_dir: String,
    /// The `[tuning]` table.
    pub tuning: Tuning,
    /// The `[battery]` table.
    pub battery: BatterySettings,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            max_bank_deg: 30.0,
            web_address: "0.0.0.0:8080".to_string(),
            log_dir: "logs".to_string(),
            tuning: Tuning::default(),
            battery: BatterySettings::default(),
        }
    }
}

/// Everything that can go wrong with the settings file.
///
/// A custom error is an ordinary enum: one variant per kind of failure, each carrying what is
/// needed to explain it. Python would use an exception class per case; here the compiler makes
/// sure every caller that `match`es on it handles them all.
#[derive(Debug)]
pub enum Error {
    Read(std::io::Error),
    Parse(toml::de::Error),
    /// The file parsed, but some values are unusable. One message per problem.
    Invalid(Vec<String>),
}

/// `Display` is the message for people, like `__str__` in Python. (`Debug`, derived above, is
/// like `__repr__`.)
impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            Error::Read(e) => write!(f, "cannot read: {e}"),
            Error::Parse(e) => write!(f, "not valid settings: {e}"),
            Error::Invalid(problems) => write!(f, "unusable values: {}", problems.join("; ")),
        }
    }
}

/// Makes it a standard error, so `?` can pass it on as `Box<dyn Error>` like any other.
impl std::error::Error for Error {}

/// `From` conversions let `?` turn a library's error into ours: `read_to_string(path)?` inside a
/// function returning `Result<_, Error>` becomes `Error::Read(e)` by itself.
impl From<std::io::Error> for Error {
    fn from(e: std::io::Error) -> Self {
        Error::Read(e)
    }
}

impl From<toml::de::Error> for Error {
    fn from(e: toml::de::Error) -> Self {
        Error::Parse(e)
    }
}

/// Reads the settings from `path`. `Ok(None)` if there is no such file.
pub fn load(path: &Path) -> Result<Option<Settings>, Error> {
    match std::fs::read_to_string(path) {
        Ok(text) => parse(&text).map(Some),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(e.into()),
    }
}

pub fn parse(text: &str) -> Result<Settings, Error> {
    let settings: Settings = toml::from_str(text)?;
    let problems = settings.problems();
    if problems.is_empty() {
        Ok(settings)
    } else {
        Err(Error::Invalid(problems))
    }
}

impl Settings {
    /// What is wrong with the values, if anything. The types are already checked by parsing;
    /// this checks the ranges.
    fn problems(&self) -> Vec<String> {
        let t = &self.tuning;
        let mut problems = Vec::new();
        // A closure that captures `problems` mutably: a small local function, like a nested
        // `def` in Python that appends to a list from the enclosing scope.
        let mut check = |name: &str, value: f64, min: f64, max: f64| {
            // TOML allows `nan` and `inf`, and NaN fails every comparison, so test the range
            // this way round.
            if !(min..=max).contains(&value) {
                problems.push(format!("{name} = {value} is outside {min}..{max}"));
            }
        };
        check("max_bank_deg", self.max_bank_deg, 5.0, 60.0);
        check("tuning.lookahead_s", t.lookahead_s, 1.0, 30.0);
        check("tuning.turn_bank_deg", t.turn_bank_deg, 5.0, 60.0);
        check(
            "tuning.sharp_turn_bank_deg",
            t.sharp_turn_bank_deg,
            5.0,
            60.0,
        );
        check("tuning.teardrop_bank_deg", t.teardrop_bank_deg, 5.0, 60.0);
        check("tuning.heading_gain", t.heading_gain, 100.0, 50000.0);
        check("tuning.descent_rate_mps", t.descent_rate_mps, 0.5, 10.0);
        check("tuning.sink_limit_mps", t.sink_limit_mps, 0.5, 20.0);
        check("tuning.climb_limit_mps", t.climb_limit_mps, 0.5, 20.0);
        check("tuning.min_alt_m", t.min_alt_m, 0.0, 500.0);
        check(
            "battery.cruise_current_a",
            self.battery.cruise_current_a,
            0.1,
            300.0,
        );
        check(
            "battery.reserve_percent",
            self.battery.reserve_percent,
            0.0,
            90.0,
        );
        if let Err(e) = self.web_address.parse::<std::net::SocketAddr>() {
            problems.push(format!(
                "web_address = \"{}\" is not address:port ({e})",
                self.web_address
            ));
        }
        if t.sharp_turn_bank_deg >= self.max_bank_deg {
            problems.push(format!(
                "tuning.sharp_turn_bank_deg ({}) must be below max_bank_deg ({}), leaving bank to correct with",
                t.sharp_turn_bank_deg, self.max_bank_deg
            ));
        }
        if t.teardrop_bank_deg >= self.max_bank_deg {
            problems.push(format!(
                "tuning.teardrop_bank_deg ({}) must be below max_bank_deg ({}), leaving bank to correct with",
                t.teardrop_bank_deg, self.max_bank_deg
            ));
        }
        if t.descent_rate_mps > t.sink_limit_mps {
            problems.push(format!(
                "tuning.descent_rate_mps ({}) must not be above tuning.sink_limit_mps ({})",
                t.descent_rate_mps, t.sink_limit_mps
            ));
        }
        if t.turn_bank_deg > t.teardrop_bank_deg {
            problems.push(format!(
                "tuning.turn_bank_deg ({}) must not be above tuning.teardrop_bank_deg ({})",
                t.turn_bank_deg, t.teardrop_bank_deg
            ));
        }
        if t.turn_bank_deg > t.sharp_turn_bank_deg {
            problems.push(format!(
                "tuning.turn_bank_deg ({}) must not be above tuning.sharp_turn_bank_deg ({})",
                t.turn_bank_deg, t.sharp_turn_bank_deg
            ));
        }
        problems
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty_file_gives_defaults() {
        assert_eq!(parse("").unwrap(), Settings::default());
    }

    #[test]
    fn keys_left_out_keep_defaults() {
        let s = parse("max_bank_deg = 35.0\n[tuning]\nheading_gain = 4000.0\n").unwrap();
        assert_eq!(s.max_bank_deg, 35.0);
        assert_eq!(s.tuning.heading_gain, 4000.0);
        assert_eq!(s.tuning.turn_bank_deg, Tuning::default().turn_bank_deg);
    }

    #[test]
    fn the_example_file_is_valid_and_matches_the_defaults() {
        // `include_str!` puts the file's text into the program at compile time.
        assert_eq!(
            parse(include_str!("../fms.toml")).unwrap(),
            Settings::default()
        );
    }

    #[test]
    fn misspelled_key_is_an_error() {
        let e = parse("[tuning]\nheading_gian = 4000.0\n").unwrap_err();
        assert!(matches!(e, Error::Parse(_)), "{e}");
        assert!(e.to_string().contains("heading_gian"), "{e}");
    }

    #[test]
    fn web_address_needs_a_port() {
        let e = parse("web_address = \"0.0.0.0\"").unwrap_err();
        assert!(e.to_string().contains("web_address"), "{e}");
    }

    #[test]
    fn whole_numbers_are_fine() {
        assert_eq!(parse("max_bank_deg = 30").unwrap().max_bank_deg, 30.0);
    }

    #[test]
    fn wrong_type_is_an_error() {
        assert!(matches!(
            parse("max_bank_deg = \"30\""),
            Err(Error::Parse(_))
        ));
    }

    #[test]
    fn values_out_of_range_are_all_reported() {
        let e = parse("max_bank_deg = 20.0\n[tuning]\nlookahead_s = nan\n").unwrap_err();
        let Error::Invalid(problems) = e else {
            panic!("expected Invalid, got {e}");
        };
        // lookahead NaN, and the default sharp (25°) and teardrop (22.5°) banks are not below
        // a 20° limit.
        assert_eq!(problems.len(), 3, "{problems:?}");
    }

    #[test]
    fn missing_file_is_none() {
        assert!(load(Path::new("no/such/fms.toml")).unwrap().is_none());
    }
}
