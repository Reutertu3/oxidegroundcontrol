//! Display units. The vehicle and the files always use SI units; only the shown text changes.

use std::sync::atomic::{AtomicU8, Ordering};

use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Distance {
    #[default]
    Metres,
    Feet,
}

#[derive(Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Speed {
    #[default]
    MetresPerSecond,
    KilometresPerHour,
    Knots,
    MilesPerHour,
}

impl Distance {
    pub const ALL: [Self; 2] = [Self::Metres, Self::Feet];

    pub fn name(self) -> &'static str {
        match self {
            Self::Metres => "Metres",
            Self::Feet => "Feet",
        }
    }

    fn convert(self, m: f32) -> (f32, &'static str) {
        match self {
            Self::Metres => (m, "m"),
            Self::Feet => (m / 0.3048, "ft"),
        }
    }
}

impl Speed {
    pub const ALL: [Self; 4] = [
        Self::MetresPerSecond,
        Self::KilometresPerHour,
        Self::Knots,
        Self::MilesPerHour,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Self::MetresPerSecond => "m/s",
            Self::KilometresPerHour => "km/h",
            Self::Knots => "Knots",
            Self::MilesPerHour => "mph",
        }
    }

    fn convert(self, ms: f32) -> (f32, &'static str) {
        match self {
            Self::MetresPerSecond => (ms, "m/s"),
            Self::KilometresPerHour => (ms * 3.6, "km/h"),
            Self::Knots => (ms * 3600.0 / 1852.0, "kn"),
            Self::MilesPerHour => (ms * 3600.0 / 1609.344, "mph"),
        }
    }
}

static DISTANCE: AtomicU8 = AtomicU8::new(0);
static SPEED: AtomicU8 = AtomicU8::new(0);

pub fn set(distance: Distance, speed: Speed) {
    DISTANCE.store(distance as u8, Ordering::Relaxed);
    SPEED.store(speed as u8, Ordering::Relaxed);
}

fn distance_unit() -> Distance {
    Distance::ALL[DISTANCE.load(Ordering::Relaxed) as usize]
}

fn speed_unit() -> Speed {
    Speed::ALL[SPEED.load(Ordering::Relaxed) as usize]
}

/// `precision` decimals; `signed` adds a + to positive values.
pub fn distance(m: f32, precision: usize, signed: bool) -> String {
    let (v, unit) = distance_unit().convert(m);
    if signed {
        format!("{v:+.precision$} {unit}")
    } else {
        format!("{v:.precision$} {unit}")
    }
}

pub fn speed(ms: f32, signed: bool) -> String {
    let (v, unit) = speed_unit().convert(ms);
    if signed {
        format!("{v:+.1} {unit}")
    } else {
        format!("{v:.1} {unit}")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn conversions() {
        assert_eq!(Distance::Feet.convert(30.48).0.round(), 100.0);
        assert!((Speed::Knots.convert(1852.0 / 3600.0).0 - 1.0).abs() < 1e-5);
        assert!((Speed::KilometresPerHour.convert(10.0).0 - 36.0).abs() < 1e-4);
        assert!((Speed::MilesPerHour.convert(1609.344 / 3600.0).0 - 1.0).abs() < 1e-5);
        for (i, d) in Distance::ALL.iter().enumerate() {
            assert_eq!(*d as usize, i);
        }
        for (i, s) in Speed::ALL.iter().enumerate() {
            assert_eq!(*s as usize, i);
        }
    }
}
