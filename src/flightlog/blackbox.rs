//! Blackbox logs of Betaflight (`.bbl`, `.bfl`), data version 2.
//!
//! The frames are coded with a variable length and are predicted from the frames before, thus the file cannot be
//! indexed like a DataFlash log. The parser decodes all frames into records of fixed size: the time in µs (u64,
//! `TimeUS`), then each field as i32. The topics are `main` (I and P frames), `slow` (S), `gps` (G) and `home` (H).
//! A file with more than one log (a flash download) gives the longest log.

use std::collections::BTreeMap;

use super::{Field, FlightLog, Format, Kind, Text, Topic};

pub const MAGIC: &[u8] = b"H Product:Blackbox flight data recorder";

const SIGNED_VB: u8 = 0;
const UNSIGNED_VB: u8 = 1;
const NEG_14BIT: u8 = 3;
const TAG8_8SVB: u8 = 6;
const TAG2_3S32: u8 = 7;
const TAG8_4S16: u8 = 8;
const NULL: u8 = 9;
const TAG2_3SVARIABLE: u8 = 10;

#[derive(Default)]
struct FrameDef {
    names: Vec<String>,
    signed: Vec<bool>,
    predictor: Vec<u8>,
    encoding: Vec<u8>,
}

struct Reader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl Reader<'_> {
    fn byte(&mut self) -> Option<u8> {
        let b = *self.data.get(self.pos)?;
        self.pos += 1;
        Some(b)
    }

    fn uvb(&mut self) -> Option<u32> {
        let mut v = 0u32;
        for i in 0..5 {
            let b = self.byte()?;
            v |= u32::from(b & 0x7F) << (7 * i);
            if b & 0x80 == 0 {
                return Some(v);
            }
        }
        None
    }

    fn svb(&mut self) -> Option<i32> {
        let u = self.uvb()?;
        Some((u >> 1) as i32 ^ -((u & 1) as i32))
    }

    fn le(&mut self, n: usize) -> Option<i32> {
        let mut v = 0u32;
        for i in 0..n {
            v |= u32::from(self.byte()?) << (8 * i);
        }
        Some(sext(v, 8 * n as u32))
    }

    /// The fourth selector of TAG2_3S32 and TAG2_3SVARIABLE: a size of 1 to 4 bytes for each of the three values.
    fn three_sized(&mut self, lead: u8, out: &mut [i32]) -> Option<()> {
        for (i, v) in out.iter_mut().enumerate().take(3) {
            *v = self.le(usize::from((lead >> (2 * i)) & 3) + 1)?;
        }
        Some(())
    }

    fn tag2_3s32(&mut self, out: &mut [i32]) -> Option<()> {
        let lead = self.byte()?;
        match lead >> 6 {
            0 => {
                out[0] = sext(u32::from(lead >> 4) & 3, 2);
                out[1] = sext(u32::from(lead >> 2) & 3, 2);
                out[2] = sext(u32::from(lead) & 3, 2);
            }
            1 => {
                out[0] = sext(u32::from(lead) & 0xF, 4);
                let b = u32::from(self.byte()?);
                out[1] = sext(b >> 4, 4);
                out[2] = sext(b & 0xF, 4);
            }
            2 => {
                out[0] = sext(u32::from(lead) & 0x3F, 6);
                out[1] = sext(u32::from(self.byte()?) & 0x3F, 6);
                out[2] = sext(u32::from(self.byte()?) & 0x3F, 6);
            }
            _ => self.three_sized(lead, out)?,
        }
        Some(())
    }

    fn tag2_3svariable(&mut self, out: &mut [i32]) -> Option<()> {
        let lead = self.byte()?;
        let l = u32::from(lead);
        match lead >> 6 {
            0 => {
                out[0] = sext((l >> 4) & 3, 2);
                out[1] = sext((l >> 2) & 3, 2);
                out[2] = sext(l & 3, 2);
            }
            1 => {
                let b1 = u32::from(self.byte()?);
                out[0] = sext((l & 0x3E) >> 1, 5);
                out[1] = sext(((l & 1) << 4) | (b1 >> 4), 5);
                out[2] = sext(b1 & 0xF, 4);
            }
            2 => {
                let (b1, b2) = (u32::from(self.byte()?), u32::from(self.byte()?));
                out[0] = sext(((l & 0x3F) << 2) | (b1 >> 6), 8);
                out[1] = sext(((b1 & 0x3F) << 1) | (b2 >> 7), 7);
                out[2] = sext(b2 & 0x7F, 7);
            }
            _ => self.three_sized(lead, out)?,
        }
        Some(())
    }

    fn tag8_4s16(&mut self, out: &mut [i32]) -> Option<()> {
        let mut selector = self.byte()?;
        let (mut buffer, mut half) = (0u32, false);
        for v in out.iter_mut().take(4) {
            *v = match selector & 3 {
                0 => 0,
                1 if !half => {
                    buffer = u32::from(self.byte()?);
                    half = true;
                    sext(buffer >> 4, 4)
                }
                1 => {
                    half = false;
                    sext(buffer & 0xF, 4)
                }
                2 if !half => sext(u32::from(self.byte()?), 8),
                2 => {
                    let high = buffer << 4;
                    buffer = u32::from(self.byte()?);
                    sext((high | (buffer >> 4)) & 0xFF, 8)
                }
                _ if !half => {
                    let (a, b) = (u32::from(self.byte()?), u32::from(self.byte()?));
                    sext((a << 8) | b, 16)
                }
                _ => {
                    let (a, b) = (u32::from(self.byte()?), u32::from(self.byte()?));
                    let v = sext(((buffer << 12) | (a << 4) | (b >> 4)) & 0xFFFF, 16);
                    buffer = b;
                    v
                }
            };
            selector >>= 2;
        }
        Some(())
    }

    fn tag8_8svb(&mut self, out: &mut [i32]) -> Option<()> {
        if out.len() == 1 {
            out[0] = self.svb()?;
            return Some(());
        }
        let header = self.byte()?;
        for (i, v) in out.iter_mut().enumerate() {
            *v = if header & (1 << i) != 0 { self.svb()? } else { 0 };
        }
        Some(())
    }

    /// The raw values of one frame, before the prediction.
    fn fields(&mut self, def: &FrameDef) -> Option<Vec<i32>> {
        let n = def.encoding.len();
        let mut v = vec![0i32; n + 8];
        let mut i = 0;
        while i < n {
            match def.encoding[i] {
                SIGNED_VB => v[i] = self.svb()?,
                UNSIGNED_VB => v[i] = self.uvb()? as i32,
                NEG_14BIT => v[i] = -sext(self.uvb()?, 14),
                NULL => {}
                TAG2_3S32 => {
                    self.tag2_3s32(&mut v[i..])?;
                    i += 2;
                }
                TAG2_3SVARIABLE => {
                    self.tag2_3svariable(&mut v[i..])?;
                    i += 2;
                }
                TAG8_4S16 => {
                    self.tag8_4s16(&mut v[i..])?;
                    i += 3;
                }
                TAG8_8SVB => {
                    let group = def.encoding[i..n.min(i + 8)]
                        .iter()
                        .take_while(|e| **e == TAG8_8SVB)
                        .count();
                    self.tag8_8svb(&mut v[i..i + group])?;
                    i += group - 1;
                }
                _ => return None,
            }
            i += 1;
        }
        v.truncate(n);
        Some(v)
    }
}

fn sext(v: u32, bits: u32) -> i32 {
    let shift = 32 - bits;
    ((v << shift) as i32) >> shift
}

/// The header values that the predictors use.
struct Context {
    minthrottle: i32,
    vbatref: i32,
    min_motor: i32,
    /// Loop iterations from one main frame to the next.
    step: i32,
    home: [i32; 2],
    last_time: i32,
}

/// Applies the predictors of `def` to the raw values `v`. `prev` and `prev2` are the two frames before (the same
/// frame after an I frame).
fn predict(def: &FrameDef, v: &mut [i32], prev: Option<(&[i32], &[i32])>, cx: &Context) {
    let motor0 = def.names.iter().position(|n| n == "motor[0]");
    for i in 0..v.len() {
        let signed = def.signed.get(i).copied().unwrap_or(false);
        let p = prev.map(|(a, b)| (a[i], b[i]));
        let add = match def.predictor.get(i).copied().unwrap_or(0) {
            1 => p.map_or(0, |(a, _)| a),
            2 => p.map_or(0, |(a, b)| a.wrapping_mul(2).wrapping_sub(b)),
            3 => p.map_or(0, |(a, b)| {
                if signed {
                    ((i64::from(a) + i64::from(b)) / 2) as i32
                } else {
                    ((u64::from(a as u32) + u64::from(b as u32)) / 2) as i32
                }
            }),
            4 => cx.minthrottle,
            5 => motor0.filter(|m| *m < i).map_or(0, |m| v[m]),
            6 => p.map_or(0, |(a, _)| a.wrapping_add(cx.step) - v[i]),
            7 => {
                let k = def.names[i].ends_with("[1]") as usize;
                cx.home[k]
            }
            8 => 1500,
            9 => cx.vbatref,
            10 => cx.last_time,
            11 => cx.min_motor,
            _ => 0,
        };
        v[i] = v[i].wrapping_add(add);
    }
}

/// The topic of a frame type and its records.
struct Out {
    topic: Topic,
}

impl Out {
    fn new(def: &FrameDef) -> Self {
        let mut fields = vec![Field {
            name: "TimeUS".into(),
            kind: Kind::U64,
            offset: 0,
            scale: 1.0,
        }];
        for (i, name) in def.names.iter().enumerate() {
            let scale = match name.as_str() {
                "vbatLatest" | "amperageLatest" => 0.01,
                "GPS_coord[0]" | "GPS_coord[1]" | "GPS_home[0]" | "GPS_home[1]" => 1e-7,
                _ => 1.0,
            };
            fields.push(Field {
                name: name.clone(),
                kind: Kind::I32,
                offset: 8 + 4 * i,
                scale,
            });
        }
        Out {
            topic: Topic {
                fields,
                records: Vec::new(),
                time: Some(0),
            },
        }
    }

    fn push(&mut self, data: &mut Vec<u8>, time: u64, values: &[i32]) {
        self.topic.records.push(data.len());
        data.extend(time.to_le_bytes());
        for v in values {
            data.extend(v.to_le_bytes());
        }
    }
}

fn parse_list<T>(text: &str, f: impl Fn(&str) -> T) -> Vec<T> {
    text.split(',').map(|s| f(s.trim())).collect()
}

pub fn parse(file: Vec<u8>) -> Result<FlightLog, String> {
    // A flash download holds all logs one after the other: take the longest.
    let mut starts: Vec<usize> = file
        .windows(MAGIC.len())
        .enumerate()
        .filter(|(_, w)| *w == MAGIC)
        .map(|(i, _)| i)
        .collect();
    starts.push(file.len());
    let (from, to) = starts
        .windows(2)
        .map(|w| (w[0], w[1]))
        .max_by_key(|(a, b)| b - a)
        .ok_or("This is not a Blackbox log of Betaflight.")?;
    let log = &file[from..to];

    // The header: lines `H name:value` up to the first frame.
    let mut pos = 0;
    let mut header = BTreeMap::new();
    while log.get(pos) == Some(&b'H') && log.get(pos + 1) == Some(&b' ') {
        let end = log[pos..]
            .iter()
            .position(|b| *b == b'\n')
            .map_or(log.len(), |e| pos + e);
        let line = String::from_utf8_lossy(&log[pos + 2..end]);
        if let Some((k, v)) = line.split_once(':') {
            header.insert(k.to_string(), v.trim_end_matches('\r').to_string());
        }
        pos = end + 1;
    }
    let def = |t: char| {
        let get = |what: &str| header.get(&format!("Field {t} {what}")).map(String::as_str);
        let mut d = FrameDef {
            names: get("name").map_or_else(Vec::new, |s| parse_list(s, str::to_string)),
            ..Default::default()
        };
        d.signed = get("signed").map_or_else(Vec::new, |s| parse_list(s, |x| x == "1"));
        d.predictor = get("predictor").map_or_else(Vec::new, |s| parse_list(s, |x| x.parse().unwrap_or(0)));
        d.encoding = get("encoding").map_or_else(Vec::new, |s| parse_list(s, |x| x.parse().unwrap_or(0)));
        d
    };
    let i_def = def('I');
    if i_def.names.is_empty() || i_def.encoding.len() != i_def.names.len() {
        return Err("The Blackbox log has no main frame definition.".into());
    }
    let mut p_def = def('P');
    p_def.names = i_def.names.clone();
    p_def.signed = i_def.signed.clone();
    let (s_def, g_def, h_def) = (def('S'), def('G'), def('H'));
    let num = |k: &str| {
        header
            .get(k)
            .and_then(|v| v.split(',').next()?.trim().parse::<i32>().ok())
    };
    // `P interval` is `1/4` (old) or the number of loop iterations (new).
    let step = match header.get("P interval").map(|s| s.split_once('/')) {
        Some(Some((a, b))) => b.parse::<i32>().unwrap_or(1) / a.parse::<i32>().unwrap_or(1).max(1),
        _ => num("P interval").unwrap_or(1),
    }
    .max(1);
    let mut cx = Context {
        minthrottle: num("minthrottle").unwrap_or(1150),
        vbatref: num("vbatref").unwrap_or(4095),
        min_motor: num("motorOutput").unwrap_or(0),
        step,
        home: [0; 2],
        last_time: 0,
    };
    let time_index = i_def.names.iter().position(|n| n == "time");

    let mut data = Vec::new();
    let (mut main, mut slow, mut gps, mut home) =
        (Out::new(&i_def), Out::new(&s_def), Out::new(&g_def), Out::new(&h_def));
    let mut texts = Vec::new();
    let (mut prev, mut prev2): (Option<Vec<i32>>, Option<Vec<i32>>) = (None, None);
    let mut damaged = 0;
    // The time in µs with the wrap of the 32 bit time of the board.
    let (mut high, mut last_low, mut now) = (0u64, 0u32, 0u64);
    let mut r = Reader { data: log, pos };
    let is_frame = |b: Option<&u8>| matches!(b, None | Some(b'I' | b'P' | b'S' | b'G' | b'H' | b'E'));
    while let Some(kind) = r.byte() {
        let start = r.pos - 1;
        let ok = match kind {
            b'I' | b'P' => {
                let intra = kind == b'I';
                let d = if intra { &i_def } else { &p_def };
                match (r.fields(d), intra, &prev) {
                    (Some(mut v), true, _) => {
                        predict(d, &mut v, None, &cx);
                        Some(v)
                    }
                    (Some(mut v), false, Some(p)) => {
                        let p2 = prev2.as_ref().unwrap_or(p);
                        predict(d, &mut v, Some((p, p2)), &cx);
                        Some(v)
                    }
                    _ => None,
                }
                .filter(|_| is_frame(log.get(r.pos)))
                .map(|v| {
                    if let Some(t) = time_index.map(|i| v[i] as u32) {
                        if t < last_low && last_low - t > 0x8000_0000 {
                            high += 1 << 32;
                        }
                        last_low = t;
                        now = high + u64::from(t);
                        cx.last_time = t as i32;
                    }
                    main.push(&mut data, now, &v);
                    if intra {
                        prev2 = Some(v.clone());
                    } else {
                        prev2 = prev.take();
                    }
                    prev = Some(v);
                })
                .is_some()
            }
            b'S' | b'G' | b'H' => {
                let (d, out) = match kind {
                    b'S' => (&s_def, &mut slow),
                    b'G' => (&g_def, &mut gps),
                    _ => (&h_def, &mut home),
                };
                match r.fields(d).filter(|_| is_frame(log.get(r.pos)) && !d.names.is_empty()) {
                    Some(mut v) => {
                        predict(d, &mut v, None, &cx);
                        if kind == b'H' {
                            cx.home = [v.first().copied().unwrap_or(0), v.get(1).copied().unwrap_or(0)];
                        }
                        let t = match d.names.iter().position(|n| n == "time") {
                            Some(i) => high + u64::from(v[i] as u32),
                            None => now,
                        };
                        out.push(&mut data, t, &v);
                        true
                    }
                    None => false,
                }
            }
            b'E' => match event(&mut r) {
                Some(Event::End) => break,
                Some(Event::Text(severity, text)) => {
                    texts.push((now, severity, text));
                    true
                }
                Some(Event::Resume) => {
                    prev = None;
                    true
                }
                None => false,
            },
            _ => false,
        };
        if !ok {
            // Find the next frame after a damaged one; a P frame needs an I frame first.
            damaged += 1;
            prev = None;
            r.pos = start + 1;
            while r.pos < log.len() && !matches!(log[r.pos], b'I' | b'S' | b'G' | b'H' | b'E') {
                r.pos += 1;
            }
        }
    }

    let mut topics = BTreeMap::new();
    for (name, out) in [("main", main), ("slow", slow), ("gps", gps), ("home", home)] {
        if !out.topic.records.is_empty() {
            topics.insert(name.to_string(), out.topic);
        }
    }
    let (start_us, end_us) = super::span(&data, &topics).unwrap_or((0, 0));
    let mut info = BTreeMap::new();
    for (key, name) in [
        ("Firmware revision", "Firmware"),
        ("Board information", "Board"),
        ("Craft name", "Craft"),
        ("Log start datetime", "Start"),
    ] {
        if let Some(v) = header.get(key).filter(|v| !v.is_empty()) {
            info.insert(name.to_string(), v.clone());
        }
    }
    let params = header
        .iter()
        .filter(|(k, _)| !k.starts_with("Field "))
        .filter_map(|(k, v)| Some((k.clone(), v.parse::<f64>().ok()?)))
        .collect();
    let texts = texts
        .into_iter()
        .map(|(t, severity, text)| Text {
            t: t.saturating_sub(start_us) as f64 / 1e6,
            severity,
            text,
        })
        .collect();
    Ok(FlightLog {
        format: Format::Blackbox,
        data,
        topics,
        params,
        texts,
        info,
        start_us,
        duration: end_us.saturating_sub(start_us) as f64 / 1e6,
        damaged,
    })
}

enum Event {
    Text(u8, String),
    Resume,
    End,
}

/// An event frame (`E`) after its marker.
fn event(r: &mut Reader) -> Option<Event> {
    Some(match r.byte()? {
        0 => {
            r.uvb()?;
            Event::Text(6, "Sync beep".into())
        }
        13 => {
            let function = r.byte()?;
            let value = if function & 0x80 != 0 {
                f32::from_bits(r.le(4)? as u32).to_string()
            } else {
                r.svb()?.to_string()
            };
            Event::Text(6, format!("In-flight adjustment {}: {value}", function & 0x7F))
        }
        14 => {
            r.uvb()?;
            r.uvb()?;
            Event::Resume
        }
        15 => Event::Text(5, format!("Disarmed (reason {})", r.uvb()?)),
        30 => {
            let flags = r.uvb()?;
            r.uvb()?;
            Event::Text(6, format!("Flight mode flags {flags:#x}"))
        }
        40 => Event::Text(2, format!("IMU failure {}", r.uvb()?)),
        255 => Event::End,
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn variable_bytes_and_tags() {
        let mut r = Reader {
            data: &[0x96, 0x01, 0x03, 0x04],
            pos: 0,
        };
        assert_eq!(r.uvb(), Some(150));
        assert_eq!(r.svb(), Some(-2));
        assert_eq!(r.svb(), Some(2));
        // TAG2_3S32 with 4 bit values: 0x5F gives -1, then 0x12 gives 1 and 2.
        let mut out = [0; 3];
        Reader {
            data: &[0x4F, 0x12],
            pos: 0,
        }
        .tag2_3s32(&mut out)
        .unwrap();
        assert_eq!(out, [-1, 1, 2]);
        // TAG8_4S16: selectors 1 (4 bit), 0, 2 (8 bit), 3 (16 bit), with the nibble offset after the first value.
        let mut out = [0; 4];
        Reader {
            data: &[0b11_10_00_01, 0x7F, 0xF1, 0x23, 0x40],
            pos: 0,
        }
        .tag8_4s16(&mut out)
        .unwrap();
        assert_eq!(out, [7, 0, -1, 0x1234]);
    }

    #[test]
    fn decodes_a_small_log() {
        let mut file = b"H Product:Blackbox flight data recorder by Nicholas Sherlock\n\
            H Field I name:loopIteration,time,vbatLatest\n\
            H Field I signed:0,0,0\nH Field I predictor:0,0,9\nH Field I encoding:1,1,3\n\
            H Field P predictor:6,2,1\nH Field P encoding:9,0,0\n\
            H P interval:4\nH vbatref:1600\nH Firmware revision:Betaflight 4.5.2\n"
            .to_vec();
        // I: iteration 0, time 1000 µs, battery 15.20 V (vbatref - 80: NEG_14BIT of 80).
        file.extend([b'I', 0, 0xE8, 0x07, 0x50]);
        // P: time on the straight line plus 2 µs, battery 1 lower.
        file.extend([b'P', 0x04, 0x01]);
        file.extend([b'E', 255]);
        file.extend(b"End of log\0");
        let log = parse(file).unwrap();
        assert_eq!(log.format, Format::Blackbox);
        assert_eq!(log.damaged, 0);
        let it = log.series("main", "loopIteration").unwrap();
        assert_eq!(it.v, [0.0, 4.0]);
        let time = log.series("main", "time").unwrap();
        assert_eq!(time.v, [1000.0, 1002.0]);
        let volts = log.series("main", "vbatLatest").unwrap();
        assert!((volts.v[0] - 15.2).abs() < 1e-9 && (volts.v[1] - 15.19).abs() < 1e-9);
        assert_eq!(log.info["Firmware"], "Betaflight 4.5.2");
    }

    /// `OXIDE_BBL=path/to/log.bbl cargo test flightlog::blackbox -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn real_bbl() {
        let path = std::env::var("OXIDE_BBL").expect("OXIDE_BBL=path");
        let log = FlightLog::open(std::path::Path::new(&path)).unwrap();
        println!(
            "{:?} {:.1} s, {} damaged, {:?}",
            log.format, log.duration, log.damaged, log.info
        );
        for (name, t) in &log.topics {
            println!("{name}: {} records", t.records.len());
        }
        let time = log.series("main", "TimeUS").unwrap();
        let back = time.v.windows(2).filter(|w| w[1] <= w[0]).count();
        println!("time steps backwards: {back}");
        for f in [
            "loopIteration",
            "vbatLatest",
            "amperageLatest",
            "gyroADC[0]",
            "rcCommand[3]",
            "motor[0]",
            "motor[3]",
        ] {
            if let Some(s) = log.series("main", f) {
                let head: Vec<f64> = s.v.iter().take(6).copied().collect();
                println!("{f}: {:?} .. {:?} first {head:?}", s.min(), s.max());
            }
        }
        for f in ["GPS_numSat", "GPS_coord[0]", "GPS_coord[1]"] {
            if let Some(s) = log.series("gps", f) {
                println!("{f}: {:?} .. {:?}", s.min(), s.max());
            }
        }
        for t in log.texts.iter().take(10) {
            println!("{:8.2} {}", t.t, t.text);
        }
    }
}
