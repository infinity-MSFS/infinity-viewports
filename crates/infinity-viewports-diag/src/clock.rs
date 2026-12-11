// Copyright (c) 2026 Infinity Simulations LLC.
// SPDX-License-Identifier: MIT

//! UTC stamps. The manager's crash report gives the moment the sim exited in
//! UTC, so every line the DLLs write carries the same clock.

use std::fmt;
use std::time::{SystemTime, UNIX_EPOCH};

/// A moment, as milliseconds since the Unix epoch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Utc(pub u64);

/// Now. Does not allocate or lock (it is called from the fault handler).
pub fn now() -> Utc {
    Utc(SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0))
}

impl Utc {
    /// `HH:MM:SS.mmm`.
    pub fn time(self) -> Time {
        Time(self.0)
    }

    /// `YYYY-MM-DD HH:MM:SS UTC`.
    pub fn date_time(self) -> DateTime {
        DateTime(self.0)
    }
}

pub struct Time(u64);

impl fmt::Display for Time {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let ms = self.0 % 86_400_000;
        write!(
            f,
            "{:02}:{:02}:{:02}.{:03}",
            ms / 3_600_000,
            ms / 60_000 % 60,
            ms / 1000 % 60,
            ms % 1000
        )
    }
}

pub struct DateTime(u64);

impl fmt::Display for DateTime {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let secs = self.0 / 1000;
        let (y, m, d) = civil_from_days((secs / 86_400) as i64);
        let rem = secs % 86_400;
        write!(
            f,
            "{y:04}-{m:02}-{d:02} {:02}:{:02}:{:02} UTC",
            rem / 3600,
            rem / 60 % 60,
            rem % 60
        )
    }
}

/// Days since 1970-01-01 to a civil date (Howard Hinnant's algorithm).
fn civil_from_days(z: i64) -> (i64, u32, u32) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    (era * 400 + yoe + i64::from(m <= 2), m, d)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stamps_render() {
        assert_eq!(Utc(0).date_time().to_string(), "1970-01-01 00:00:00 UTC");
        let t = Utc(1_796_774_400_000 + 3_723_045);
        assert_eq!(t.date_time().to_string(), "2026-12-09 01:02:03 UTC");
        assert_eq!(t.time().to_string(), "01:02:03.045");
    }
}
