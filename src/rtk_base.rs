//! RTK base station: a u-blox receiver on a serial port does a survey-in or uses a fixed position, then its RTCM3
//! output goes to the vehicles. The configuration follows QGroundControl's UBX plan: CFG-VALSET for protocol 27 and
//! newer (F9P), CFG-TMODE3 and CFG-MSG for older receivers (M8P). A receiver refuses the kind it does not know.

use std::io::{Read, Write};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use eframe::egui;
use serde::{Deserialize, Serialize};

use crate::ntrip::{self, State, Status};
use crate::vehicle::Satellite;

const RETRY_DELAY: Duration = Duration::from_secs(3);
const DATA_TIMEOUT: Duration = Duration::from_secs(10);
const MAX_UBX_PAYLOAD: usize = 4096;

const CLASS_NAV: u8 = 0x01;
const CLASS_CFG: u8 = 0x06;
const CLASS_RTCM: u8 = 0xF5;
const NAV_SVIN: u8 = 0x3B;
const NAV_SAT: u8 = 0x35;
const CFG_PRT: u8 = 0x00;
const CFG_MSG: u8 = 0x01;
const CFG_TMODE3: u8 = 0x71;
const CFG_VALSET: u8 = 0x8A;

const TMODE_MODE: u32 = 0x2003_0001;
const TMODE_POS_TYPE: u32 = 0x2003_0002;
const TMODE_LAT: u32 = 0x4003_0009;
const TMODE_LON: u32 = 0x4003_000a;
const TMODE_HEIGHT: u32 = 0x4003_000b;
const TMODE_LAT_HP: u32 = 0x2003_000c;
const TMODE_LON_HP: u32 = 0x2003_000d;
const TMODE_HEIGHT_HP: u32 = 0x2003_000e;
const TMODE_FIXED_POS_ACC: u32 = 0x4003_000f;
const TMODE_SVIN_MIN_DUR: u32 = 0x4003_0010;
const TMODE_SVIN_ACC_LIMIT: u32 = 0x4003_0011;
const USBOUTPROT_UBX: u32 = 0x1078_0001;
const USBOUTPROT_RTCM3X: u32 = 0x1078_0004;
const MSGOUT_NAV_SVIN_USB: u32 = 0x2091_008b;
const MSGOUT_NAV_SAT_USB: u32 = 0x2091_0018;

/// RTCM3 output: station position (1005), MSM7 of GPS, GLONASS, Galileo and BeiDou, and GLONASS biases (1230).
/// (USB key, legacy message ID).
const RTCM_OUTPUT: [(u32, u8); 6] = [
    (0x2091_02c0, 0x05),
    (0x2091_02cf, 0x4D),
    (0x2091_02d4, 0x57),
    (0x2091_031b, 0x61),
    (0x2091_02d9, 0x7F),
    (0x2091_0306, 0xE6),
];

#[derive(Clone, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct Config {
    pub port: String,
    pub baud: u32,
    /// Survey-in, else the fixed position.
    pub survey: bool,
    pub survey_seconds: u32,
    pub survey_accuracy_m: f32,
    pub lat: f64,
    pub lon: f64,
    /// Height above the WGS84 ellipsoid.
    pub height_m: f64,
    pub fixed_accuracy_m: f32,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            port: String::new(),
            baud: 115_200,
            survey: true,
            survey_seconds: 180,
            survey_accuracy_m: 2.0,
            lat: 0.0,
            lon: 0.0,
            height_m: 0.0,
            fixed_accuracy_m: 0.5,
        }
    }
}

#[derive(Clone, Copy, Default, PartialEq, Debug)]
pub struct Survey {
    pub seconds: u32,
    pub accuracy_m: f32,
    pub valid: bool,
    pub active: bool,
    /// Mean position: latitude and longitude in degrees, height above the ellipsoid in metres.
    pub mean: (f64, f64, f64),
}

#[derive(Default)]
pub struct BaseStatus {
    pub rtcm: Status,
    pub survey: Option<Survey>,
    /// From UBX-NAV-SAT.
    pub sky: Vec<Satellite>,
}

pub struct Base {
    stop: Arc<AtomicBool>,
    pub status: Arc<Mutex<BaseStatus>>,
}

impl Drop for Base {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

impl Base {
    /// Runs until dropped. `sink` gets each RTCM3 frame.
    pub fn start(config: Config, sink: impl Fn(Vec<u8>) + Send + 'static, ctx: egui::Context) -> Self {
        let stop = Arc::new(AtomicBool::new(false));
        let status = Arc::new(Mutex::new(BaseStatus::default()));
        let (halt, shared) = (stop.clone(), status.clone());
        std::thread::spawn(move || {
            while !halt.load(Ordering::Relaxed) {
                shared.lock().unwrap().rtcm.state = State::Connecting;
                ctx.request_repaint_after(crate::FRAME);
                let why = session(&config, &sink, &shared, &halt, &ctx).err();
                if halt.load(Ordering::Relaxed) {
                    break;
                }
                let why = why.unwrap_or_else(|| "The receiver stopped".into());
                shared.lock().unwrap().rtcm.state = State::Retrying(why);
                ctx.request_repaint_after(crate::FRAME);
                std::thread::sleep(RETRY_DELAY);
            }
        });
        Self { stop, status }
    }
}

fn session(
    config: &Config,
    sink: &impl Fn(Vec<u8>),
    status: &Mutex<BaseStatus>,
    stop: &AtomicBool,
    ctx: &egui::Context,
) -> Result<(), String> {
    let mut port = serialport::new(&config.port, config.baud)
        .timeout(Duration::from_millis(200))
        .open()
        .map_err(|e| format!("{}: {e}", config.port))?;
    for frame in configuration(config) {
        port.write_all(&frame).map_err(|e| e.to_string())?;
        // Older receivers drop a message that arrives while they still parse the previous one.
        std::thread::sleep(Duration::from_millis(50));
    }
    let mut rtcm_on = !config.survey;
    let mut splitter = Splitter::default();
    let mut buf = [0u8; 1024];
    let mut last_rx = Instant::now();
    status.lock().unwrap().survey = None;
    while !stop.load(Ordering::Relaxed) {
        let n = match port.read(&mut buf) {
            Ok(n) => n,
            Err(e) if e.kind() == std::io::ErrorKind::TimedOut => 0,
            Err(e) => return Err(e.to_string()),
        };
        if n > 0 {
            last_rx = Instant::now();
        } else if last_rx.elapsed() > DATA_TIMEOUT {
            return Err("No data from the receiver. Examine the port and the baud rate.".into());
        }
        for frame in splitter.push(&buf[..n]) {
            let mut s = status.lock().unwrap();
            match frame {
                Frame::Ubx(CLASS_NAV, NAV_SVIN, payload) => {
                    let Some(survey) = parse_svin(&payload) else { continue };
                    s.survey = Some(survey);
                    s.rtcm.state = State::Connected;
                    if survey.valid && !rtcm_on {
                        rtcm_on = true;
                        drop(s);
                        for frame in rtcm_output() {
                            port.write_all(&frame).map_err(|e| e.to_string())?;
                            std::thread::sleep(Duration::from_millis(50));
                        }
                    }
                }
                Frame::Ubx(CLASS_NAV, NAV_SAT, payload) => {
                    s.sky = parse_sat(&payload);
                    s.rtcm.state = State::Connected;
                }
                Frame::Ubx(..) => s.rtcm.state = State::Connected,
                Frame::Rtcm(frame) => {
                    s.rtcm.state = State::Connected;
                    s.rtcm.bytes += frame.len() as u64;
                    *s.rtcm.messages.entry(ntrip::message_type(&frame)).or_default() += 1;
                    s.rtcm.last_rx = Some(Instant::now());
                    drop(s);
                    sink(frame);
                }
            }
            ctx.request_repaint_after(crate::FRAME);
        }
    }
    Ok(())
}

/// The messages that put the receiver in base mode. In survey-in mode, RTCM output starts when the survey is valid.
fn configuration(config: &Config) -> Vec<Vec<u8>> {
    let mut out = vec![
        // Legacy CFG-PRT for USB (port 3): UBX in, UBX, NMEA and RTCM3 out.
        ubx(CLASS_CFG, CFG_PRT, &cfg_prt_usb()),
        valset(&[(USBOUTPROT_UBX, 1), (USBOUTPROT_RTCM3X, 1)]),
        // Leave any previous time mode before the new one.
        valset(&[(TMODE_MODE, 0)]),
        ubx(CLASS_CFG, CFG_TMODE3, &tmode3(0, &[0; 3], &[0; 3], 0, 0, 0)),
        // Satellite signal levels for the GPS view, once per second.
        valset(&[(MSGOUT_NAV_SAT_USB, 1)]),
        ubx(CLASS_CFG, CFG_MSG, &[CLASS_NAV, NAV_SAT, 1]),
    ];
    if config.survey {
        let accuracy = tenth_mm(config.survey_accuracy_m);
        out.push(valset(&[
            (TMODE_MODE, 1),
            (TMODE_SVIN_MIN_DUR, config.survey_seconds as u64),
            (TMODE_SVIN_ACC_LIMIT, accuracy as u64),
            (MSGOUT_NAV_SVIN_USB, 1),
        ]));
        out.push(ubx(
            CLASS_CFG,
            CFG_TMODE3,
            &tmode3(1, &[0; 3], &[0; 3], 0, config.survey_seconds, accuracy),
        ));
        out.push(ubx(CLASS_CFG, CFG_MSG, &[CLASS_NAV, NAV_SVIN, 1]));
    } else {
        let (main, hp) = fixed_position(config.lat, config.lon, config.height_m);
        let accuracy = tenth_mm(config.fixed_accuracy_m);
        out.push(valset(&[
            (TMODE_MODE, 2),
            (TMODE_POS_TYPE, 1),
            (TMODE_LAT, main[0] as u32 as u64),
            (TMODE_LAT_HP, hp[0] as u8 as u64),
            (TMODE_LON, main[1] as u32 as u64),
            (TMODE_LON_HP, hp[1] as u8 as u64),
            (TMODE_HEIGHT, main[2] as u32 as u64),
            (TMODE_HEIGHT_HP, hp[2] as u8 as u64),
            (TMODE_FIXED_POS_ACC, accuracy as u64),
        ]));
        out.push(ubx(
            CLASS_CFG,
            CFG_TMODE3,
            &tmode3(2 | 1 << 8, &main, &hp, accuracy, 0, 0),
        ));
        out.extend(rtcm_output());
    }
    out
}

fn rtcm_output() -> Vec<Vec<u8>> {
    let items: Vec<(u32, u64)> = RTCM_OUTPUT.iter().map(|&(key, _)| (key, 1)).collect();
    let mut out = vec![valset(&items)];
    out.extend(
        RTCM_OUTPUT
            .iter()
            .map(|&(_, id)| ubx(CLASS_CFG, CFG_MSG, &[CLASS_RTCM, id, 1])),
    );
    out
}

fn tenth_mm(metres: f32) -> u32 {
    (metres.max(0.0) * 10_000.0).round() as u32
}

/// Latitude and longitude in 1e-7 degrees and height in cm, each with a high-precision part (1e-9 degrees, 0.1 mm).
fn fixed_position(lat: f64, lon: f64, height_m: f64) -> ([i32; 3], [i8; 3]) {
    let split = |v: f64| {
        let fine = v.round() as i64;
        ((fine / 100) as i32, (fine % 100) as i8)
    };
    let (la, la_hp) = split(lat * 1e9);
    let (lo, lo_hp) = split(lon * 1e9);
    let (h, h_hp) = split(height_m * 1e4);
    ([la, lo, h], [la_hp, lo_hp, h_hp])
}

fn cfg_prt_usb() -> [u8; 20] {
    let mut p = [0u8; 20];
    p[0] = 3;
    p[12..14].copy_from_slice(&1u16.to_le_bytes());
    p[14..16].copy_from_slice(&(1u16 | 1 << 1 | 1 << 5).to_le_bytes());
    p
}

fn tmode3(flags: u16, position: &[i32; 3], hp: &[i8; 3], fixed_acc: u32, min_dur: u32, acc_limit: u32) -> [u8; 40] {
    let mut p = [0u8; 40];
    p[2..4].copy_from_slice(&flags.to_le_bytes());
    for (i, v) in position.iter().enumerate() {
        p[4 + 4 * i..8 + 4 * i].copy_from_slice(&v.to_le_bytes());
    }
    for (i, v) in hp.iter().enumerate() {
        p[16 + i] = *v as u8;
    }
    p[20..24].copy_from_slice(&fixed_acc.to_le_bytes());
    p[24..28].copy_from_slice(&min_dur.to_le_bytes());
    p[28..32].copy_from_slice(&acc_limit.to_le_bytes());
    p
}

/// CFG-VALSET to the RAM layer. The size of each value comes from bits 28..30 of its key.
fn valset(items: &[(u32, u64)]) -> Vec<u8> {
    let mut p = vec![0, 1, 0, 0];
    for &(key, value) in items {
        p.extend(key.to_le_bytes());
        let size = match (key >> 28) & 0x7 {
            1 | 2 => 1,
            3 => 2,
            4 => 4,
            _ => 8,
        };
        p.extend(&value.to_le_bytes()[..size]);
    }
    ubx(CLASS_CFG, CFG_VALSET, &p)
}

fn ubx(class: u8, id: u8, payload: &[u8]) -> Vec<u8> {
    let mut f = vec![0xB5, 0x62, class, id];
    f.extend((payload.len() as u16).to_le_bytes());
    f.extend(payload);
    let (a, b) = checksum(&f[2..]);
    f.extend([a, b]);
    f
}

/// The 8-bit Fletcher checksum of UBX, over class, ID, length and payload.
fn checksum(data: &[u8]) -> (u8, u8) {
    data.iter().fold((0u8, 0u8), |(a, b), &x| {
        let a = a.wrapping_add(x);
        (a, b.wrapping_add(a))
    })
}

/// UBX-NAV-SAT: an 8-byte header, then 12 bytes per satellite.
fn parse_sat(p: &[u8]) -> Vec<Satellite> {
    p.get(8..)
        .unwrap_or_default()
        .as_chunks::<12>()
        .0
        .iter()
        .map(|b| Satellite {
            system: match b[0] {
                0 => "G",
                1 => "S",
                2 => "E",
                3 => "C",
                5 => "J",
                6 => "R",
                _ => "",
            },
            id: b[1],
            snr: b[2],
            used: b[8] & 0x08 != 0,
        })
        .collect()
}

fn parse_svin(p: &[u8]) -> Option<Survey> {
    let u32_at = |i: usize| Some(u32::from_le_bytes(p.get(i..i + 4)?.try_into().ok()?));
    // Mean ECEF in cm (offset 12) plus a part in 0.1 mm (offset 24).
    let axis = |i: usize| Some(u32_at(12 + 4 * i)? as i32 as f64 / 100.0 + *p.get(24 + i)? as i8 as f64 / 10_000.0);
    Some(Survey {
        seconds: u32_at(8)?,
        accuracy_m: u32_at(28)? as f32 / 10_000.0,
        valid: *p.get(36)? == 1,
        active: *p.get(37)? == 1,
        mean: ecef_to_lla(axis(0)?, axis(1)?, axis(2)?),
    })
}

/// WGS84, by iteration of the latitude. Converges to below 1 mm in a few steps near the surface.
fn ecef_to_lla(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    const A: f64 = 6_378_137.0;
    const E2: f64 = 6.694_379_990_14e-3;
    let p = x.hypot(y);
    let mut lat = z.atan2(p * (1.0 - E2));
    let mut h = 0.0;
    for _ in 0..6 {
        let n = A / (1.0 - E2 * lat.sin().powi(2)).sqrt();
        h = p / lat.cos() - n;
        lat = z.atan2(p * (1.0 - E2 * n / (n + h)));
    }
    (lat.to_degrees(), y.atan2(x).to_degrees(), h)
}

#[derive(Debug, PartialEq)]
pub enum Frame {
    Ubx(u8, u8, Vec<u8>),
    Rtcm(Vec<u8>),
}

/// Splits the receiver output into UBX and RTCM3 frames. NMEA and damaged frames are skipped.
#[derive(Default)]
pub struct Splitter {
    buf: Vec<u8>,
}

impl Splitter {
    pub fn push(&mut self, data: &[u8]) -> Vec<Frame> {
        self.buf.extend_from_slice(data);
        let mut out = Vec::new();
        loop {
            let Some(start) = self.buf.iter().position(|&b| b == 0xB5 || b == 0xD3) else {
                self.buf.clear();
                break;
            };
            self.buf.drain(..start);
            let b = &self.buf;
            let (total, frame) = if b[0] == 0xB5 {
                if b.len() < 2 {
                    break;
                }
                if b[1] != 0x62 {
                    self.buf.drain(..1);
                    continue;
                }
                if b.len() < 6 {
                    break;
                }
                let len = u16::from_le_bytes([b[4], b[5]]) as usize;
                if len > MAX_UBX_PAYLOAD {
                    self.buf.drain(..1);
                    continue;
                }
                let total = 8 + len;
                if b.len() < total {
                    break;
                }
                let ok = checksum(&b[2..total - 2]) == (b[total - 2], b[total - 1]);
                (total, ok.then(|| Frame::Ubx(b[2], b[3], b[6..total - 2].to_vec())))
            } else {
                if b.len() < 3 {
                    break;
                }
                if b[1] & 0xFC != 0 {
                    self.buf.drain(..1);
                    continue;
                }
                let total = 6 + (((b[1] as usize) & 0x03) << 8 | b[2] as usize);
                if b.len() < total {
                    break;
                }
                let crc = u32::from_be_bytes([0, b[total - 3], b[total - 2], b[total - 1]]);
                let ok = ntrip::crc24q(&b[..total - 3]) == crc;
                (total, ok.then(|| Frame::Rtcm(b[..total].to_vec())))
            };
            match frame {
                Some(f) => {
                    out.push(f);
                    self.buf.drain(..total);
                }
                None => {
                    self.buf.drain(..1);
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rtcm(kind: u16, len: usize) -> Vec<u8> {
        let mut payload = vec![0u8; len];
        payload[0] = (kind >> 4) as u8;
        payload[1] = ((kind & 0xF) << 4) as u8;
        let mut f = vec![0xD3, (len >> 8) as u8, len as u8];
        f.extend(payload);
        let crc = ntrip::crc24q(&f);
        f.extend(&crc.to_be_bytes()[1..]);
        f
    }

    #[test]
    fn ubx_checksum_matches_a_known_frame() {
        // CFG-MSG that turns off NMEA GLL on the current port.
        assert_eq!(
            ubx(CLASS_CFG, CFG_MSG, &[0xF0, 0x01, 0x00]),
            [0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0xF0, 0x01, 0x00, 0xFB, 0x11]
        );
    }

    #[test]
    fn splitter_separates_ubx_rtcm_and_nmea_across_reads() {
        let mut svin = [0u8; 40];
        svin[8..12].copy_from_slice(&95u32.to_le_bytes());
        svin[28..32].copy_from_slice(&15_000u32.to_le_bytes());
        svin[37] = 1;
        let mut stream = b"$GNGGA,1,2,3*00\r\n".to_vec();
        stream.extend(ubx(CLASS_NAV, NAV_SVIN, &svin));
        stream.extend(rtcm(1077, 120));
        let mut damaged = rtcm(1005, 19);
        damaged[10] ^= 0xFF;
        stream.extend(damaged);
        stream.extend(rtcm(1230, 6));

        let mut s = Splitter::default();
        let mut frames = Vec::new();
        for chunk in stream.chunks(7) {
            frames.extend(s.push(chunk));
        }
        assert_eq!(frames.len(), 3, "{frames:?}");
        let Frame::Ubx(CLASS_NAV, NAV_SVIN, payload) = &frames[0] else {
            panic!("{:?}", frames[0])
        };
        let s = parse_svin(payload).unwrap();
        assert_eq!((s.seconds, s.accuracy_m, s.valid, s.active), (95, 1.5, false, true));
        assert!(matches!(&frames[1], Frame::Rtcm(f) if ntrip::message_type(f) == 1077));
        assert!(matches!(&frames[2], Frame::Rtcm(f) if ntrip::message_type(f) == 1230));
    }

    #[test]
    fn valset_sizes_values_by_key() {
        let f = valset(&[(TMODE_MODE, 1), (TMODE_SVIN_MIN_DUR, 300)]);
        // header 6, version/layers 4, key 4 + 1 byte, key 4 + 4 bytes, checksum 2
        assert_eq!(f.len(), 6 + 4 + 5 + 8 + 2);
        assert_eq!(&f[10..15], &[0x01, 0x00, 0x03, 0x20, 1]);
        assert_eq!(&f[15..23], &[0x10, 0x00, 0x03, 0x40, 0x2C, 0x01, 0, 0]);
    }

    #[test]
    fn survey_mean_in_degrees() {
        // 47.4 N 8.55 E, 500 m: X 4 277 327.0125, Y 643 067.3473, Z 4 672 347.4592 (m).
        let mut svin = [0u8; 40];
        for (i, (cm, hp)) in [(427_732_701i32, 25i8), (64_306_734, 73), (467_234_745, 92)]
            .into_iter()
            .enumerate()
        {
            svin[12 + 4 * i..16 + 4 * i].copy_from_slice(&cm.to_le_bytes());
            svin[24 + i] = hp as u8;
        }
        let (lat, lon, h) = parse_svin(&svin).unwrap().mean;
        assert!(
            (lat - 47.4).abs() < 1e-6 && (lon - 8.55).abs() < 1e-6 && (h - 500.0).abs() < 0.001,
            "{lat} {lon} {h}"
        );
    }

    #[test]
    fn fixed_position_keeps_the_high_precision_part() {
        let (main, hp) = fixed_position(47.123_456_789, -8.5, 512.3456);
        assert_eq!(main, [471_234_567, -85_000_000, 51_234]);
        assert_eq!(hp, [89, 0, 56]);
        let t = tmode3(2 | 1 << 8, &main, &hp, 5000, 0, 0);
        assert_eq!(&t[2..4], &[0x02, 0x01]);
        assert_eq!(i32::from_le_bytes(t[4..8].try_into().unwrap()), 471_234_567);
        assert_eq!(t[16] as i8, 89);
    }

    #[test]
    fn satellites_from_nav_sat() {
        let mut p = vec![0; 8];
        p.extend([6, 12, 41, 30, 0, 1, 0, 0, 0x0F, 0, 0, 0]); // GLONASS 12, used
        p.extend([2, 5, 18, 10, 0, 0, 0, 0, 0x04, 0, 0, 0]); // Galileo 5, not used
        p.extend([0, 1, 2]); // cut off
        let sky = parse_sat(&p);
        assert_eq!(sky.len(), 2);
        assert_eq!((sky[0].system, sky[0].id, sky[0].snr, sky[0].used), ("R", 12, 41, true));
        assert_eq!((sky[1].system, sky[1].id, sky[1].snr, sky[1].used), ("E", 5, 18, false));
        assert!(parse_sat(&[1, 2]).is_empty());
    }

    #[test]
    fn survey_mode_starts_rtcm_only_after_the_survey() {
        let survey = configuration(&Config::default());
        let rtcm_msg = |f: &Vec<u8>| f[2..4] == [CLASS_CFG, CFG_MSG] && f[6] == CLASS_RTCM;
        assert!(!survey.iter().any(rtcm_msg));
        let fixed = configuration(&Config {
            survey: false,
            ..Config::default()
        });
        assert_eq!(fixed.iter().filter(|f| rtcm_msg(f)).count(), RTCM_OUTPUT.len());
    }
}
