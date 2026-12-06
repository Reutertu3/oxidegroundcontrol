//! Reads the RTCM 3 messages that Oxide shows: the position of the reference station and the signal of its
//! satellites. The frames go to the vehicle unchanged.

use crate::vehicle::Satellite;

/// What a frame tells about the reference station.
#[derive(Debug, PartialEq)]
pub enum Decoded {
    /// 1005, 1006: the reference station (for a virtual reference station, the virtual one). 1032: the physical
    /// station near a virtual one. Latitude and longitude in degrees.
    Station { physical: bool, at: (f64, f64) },
    /// The satellites of one GNSS in one epoch, with the strongest signal of each.
    Sky {
        system: &'static str,
        satellites: Vec<Satellite>,
    },
}

/// Bits of the message body, most significant bit first.
struct Bits<'a> {
    data: &'a [u8],
    at: usize,
}

impl Bits<'_> {
    fn u(&mut self, n: usize) -> Option<u64> {
        if self.at + n > self.data.len() * 8 {
            return None;
        }
        let mut v = 0;
        for _ in 0..n {
            let bit = (self.data[self.at / 8] >> (7 - self.at % 8)) & 1;
            v = v << 1 | u64::from(bit);
            self.at += 1;
        }
        Some(v)
    }

    fn i(&mut self, n: usize) -> Option<i64> {
        let v = self.u(n)? as i64;
        Some(if v >> (n - 1) & 1 == 1 { v - (1 << n) } else { v })
    }

    fn skip(&mut self, n: usize) -> Option<()> {
        (self.at + n <= self.data.len() * 8).then(|| self.at += n)
    }
}

/// The frame with its 3-byte header and CRC, as `ntrip::Framer` gives it.
pub fn decode(frame: &[u8]) -> Option<Decoded> {
    let mut b = Bits {
        data: frame.get(3..frame.len().checked_sub(3)?)?,
        at: 0,
    };
    let kind = b.u(12)? as u16;
    match kind {
        1005 | 1006 => {
            b.skip(12 + 6 + 4)?;
            let x = b.i(38)?;
            b.skip(2)?;
            let y = b.i(38)?;
            b.skip(2)?;
            let z = b.i(38)?;
            station(false, x, y, z)
        }
        1032 => {
            b.skip(12 + 12 + 6)?;
            let (x, y, z) = (b.i(38)?, b.i(38)?, b.i(38)?);
            station(true, x, y, z)
        }
        1004 => legacy(
            &mut b,
            "G",
            12 + 30 + 1,
            1 + 3,
            1 + 24 + 20 + 7 + 8,
            2 + 14 + 20 + 7 + 8,
        ),
        1012 => legacy(
            &mut b,
            "R",
            12 + 27 + 1,
            1 + 3,
            1 + 5 + 25 + 20 + 7 + 7,
            2 + 14 + 20 + 7 + 8,
        ),
        1071..=1127 => msm(&mut b, kind),
        _ => None,
    }
}

fn station(physical: bool, x: i64, y: i64, z: i64) -> Option<Decoded> {
    // Some casters send zeros when they hide the station.
    (x != 0 || y != 0 || z != 0).then(|| Decoded::Station {
        physical,
        at: geodetic(x as f64 * 1e-4, y as f64 * 1e-4, z as f64 * 1e-4),
    })
}

/// 1004 and 1012: a header with the satellite count, then for each satellite the ID, the L1 data with its C/N0
/// (0.25 dB-Hz), and the L2 data.
fn legacy(b: &mut Bits, system: &'static str, before: usize, after: usize, l1: usize, l2: usize) -> Option<Decoded> {
    b.skip(before)?;
    let count = b.u(5)?;
    b.skip(after)?;
    let mut satellites = Vec::new();
    for _ in 0..count {
        let id = b.u(6)? as u8;
        b.skip(l1)?;
        let cnr = b.u(8)?;
        b.skip(l2)?;
        if cnr > 0 {
            satellites.push(Satellite {
                system,
                id,
                snr: (cnr as f32 * 0.25).round() as u8,
                used: true,
            });
        }
    }
    Some(Decoded::Sky { system, satellites })
}

/// MSM4 to MSM7: a satellite mask, a signal mask and a cell mask, then satellite data and cell data. The C/N0 of
/// each cell is after the other cell fields.
fn msm(b: &mut Bits, kind: u16) -> Option<Decoded> {
    let system = match kind / 10 {
        107 => "G",
        108 => "R",
        109 => "E",
        110 => "S",
        111 => "J",
        112 => "C",
        _ => return None,
    };
    // (satellite bits, cell bits before the C/N0, C/N0 bits, C/N0 scale)
    let (per_satellite, before_cnr, cnr_bits, scale) = match kind % 10 {
        4 => (18, 15 + 22 + 4 + 1, 6, 1.0),
        5 => (36, 15 + 22 + 4 + 1, 6, 1.0),
        6 => (18, 20 + 24 + 10 + 1, 10, 0.0625),
        7 => (36, 20 + 24 + 10 + 1, 10, 0.0625),
        _ => return None,
    };
    b.skip(12 + 30 + 1 + 3 + 7 + 2 + 2 + 1 + 3)?;
    let satellite_mask = b.u(64)?;
    let signal_mask = b.u(32)?;
    let ids: Vec<u8> = (0..64u8)
        .filter(|i| satellite_mask >> (63 - i) & 1 == 1)
        .map(|i| i + 1)
        .collect();
    let signals = signal_mask.count_ones() as usize;
    if ids.len() * signals > 64 {
        return None;
    }
    // The satellite of each cell, in the order of the cell data.
    let mut cells = Vec::new();
    for satellite in 0..ids.len() {
        for _ in 0..signals {
            if b.u(1)? == 1 {
                cells.push(satellite);
            }
        }
    }
    b.skip(ids.len() * per_satellite + cells.len() * before_cnr)?;
    let mut best = vec![0f32; ids.len()];
    for &satellite in &cells {
        let cnr = b.u(cnr_bits)? as f32 * scale;
        best[satellite] = best[satellite].max(cnr);
    }
    let satellites = ids
        .iter()
        .zip(best)
        .filter(|(_, cnr)| *cnr > 0.0)
        .map(|(&id, cnr)| Satellite {
            system,
            id,
            snr: cnr.round() as u8,
            used: true,
        })
        .collect();
    Some(Decoded::Sky { system, satellites })
}

/// WGS84 latitude and longitude in degrees of an earth-centred position in metres. ETRS89 is the same on a map.
fn geodetic(x: f64, y: f64, z: f64) -> (f64, f64) {
    const A: f64 = 6_378_137.0;
    const F: f64 = 1.0 / 298.257_223_563;
    let e2 = F * (2.0 - F);
    let p = x.hypot(y);
    let mut lat = z.atan2(p * (1.0 - e2));
    for _ in 0..5 {
        let n = A / (1.0 - e2 * lat.sin().powi(2)).sqrt();
        let h = p / lat.cos() - n;
        lat = z.atan2(p * (1.0 - e2 * n / (n + h)));
    }
    (lat.to_degrees(), y.atan2(x).to_degrees())
}

/// The distance in metres between two positions some kilometres apart.
pub fn distance_m(a: (f64, f64), b: (f64, f64)) -> f64 {
    const METRES_PER_DEG: f64 = 111_320.0;
    let north = (b.0 - a.0) * METRES_PER_DEG;
    let east = (b.1 - a.1) * METRES_PER_DEG * a.0.to_radians().cos();
    north.hypot(east)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// SAPOS NRW frames, with GGA at 51.2 N 7.0 E (VRS_3_4G_NW and MAC_3_2G_NW).
    fn frame(name: &str) -> Vec<u8> {
        let path = format!("{}/src/testdata/sapos_{name}.rtcm", env!("CARGO_MANIFEST_DIR"));
        std::fs::read(&path).unwrap_or_default()
    }

    fn sky(name: &str) -> (&'static str, Vec<Satellite>) {
        match decode(&frame(name)) {
            Some(Decoded::Sky { system, satellites }) => (system, satellites),
            other => panic!("{name}: {other:?}"),
        }
    }

    #[test]
    fn the_virtual_station_is_at_the_gga_position() {
        let Some(Decoded::Station { physical: false, at }) = decode(&frame("vrs_1006")) else {
            panic!("no station");
        };
        assert!(distance_m(at, (51.2, 7.0)) < 2_000.0, "{at:?}");
        let Some(Decoded::Station { physical: true, at }) = decode(&frame("vrs_1032")) else {
            panic!("no physical station");
        };
        // The nearest SAPOS station, some kilometres away, in North Rhine-Westphalia.
        let d = distance_m(at, (51.2, 7.0));
        assert!((1_000.0..80_000.0).contains(&d), "{at:?}, {d} m");
    }

    #[test]
    fn msm4_gives_one_bar_per_satellite_of_each_system() {
        for (name, system, max_id) in [
            ("vrs_1074", "G", 32),
            ("vrs_1084", "R", 24),
            ("vrs_1094", "E", 36),
            ("vrs_1124", "C", 63),
        ] {
            let (s, satellites) = sky(name);
            assert_eq!(s, system);
            assert!((4..=20).contains(&satellites.len()), "{name}: {}", satellites.len());
            for sat in &satellites {
                assert!((1..=max_id).contains(&sat.id), "{name}: {sat:?}");
                assert!((20..=60).contains(&sat.snr), "{name}: {sat:?}");
            }
        }
    }

    #[test]
    fn legacy_observations_give_the_l1_signal() {
        for (name, system) in [("mac_1004", "G"), ("mac_1012", "R")] {
            let (s, satellites) = sky(name);
            assert_eq!(s, system);
            assert!((4..=20).contains(&satellites.len()), "{name}: {}", satellites.len());
            assert!(
                satellites.iter().all(|sat| (20..=60).contains(&sat.snr) && sat.id >= 1),
                "{satellites:?}"
            );
        }
    }

    #[test]
    fn short_or_odd_frames_give_nothing() {
        let full = frame("vrs_1074");
        for len in 0..full.len() {
            let _ = decode(&full[..len]);
        }
        assert_eq!(decode(&[]), None);
        assert_eq!(decode(&[0xd3, 0, 2, 0x3f, 0x00, 0, 0, 0]), None, "type 1008");
    }
}
