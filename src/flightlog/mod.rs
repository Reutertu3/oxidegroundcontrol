//! Flight logs of ArduPilot (DataFlash `.bin`), PX4 (ULog `.ulg`) and Betaflight (Blackbox `.bbl`), for the flight
//! review.
//!
//! The file stays in memory as bytes. Parsing makes only an index: the topics (message types and instances), their
//! fields and where their records are. [`FlightLog::series`] decodes one field when a chart needs it. Thus a large
//! log with IMU data at 1 kHz loads fast and uses little more memory than its size.

mod blackbox;
mod dataflash;
mod html;
mod review;
mod ulog;

use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    DataFlash,
    ULog,
    Blackbox,
}

/// The type of a field in a record.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Kind {
    I8,
    U8,
    I16,
    U16,
    I32,
    U32,
    I64,
    U64,
    F32,
    F64,
    Bool,
    /// Text of this many bytes.
    Text(usize),
}

impl Kind {
    pub fn size(self) -> usize {
        match self {
            Kind::I8 | Kind::U8 | Kind::Bool => 1,
            Kind::I16 | Kind::U16 => 2,
            Kind::I32 | Kind::U32 | Kind::F32 => 4,
            Kind::I64 | Kind::U64 | Kind::F64 => 8,
            Kind::Text(n) => n,
        }
    }

    fn read(self, b: &[u8]) -> Option<f64> {
        let a = |n: usize| b.get(..n);
        Some(match self {
            Kind::I8 => *b.first()? as i8 as f64,
            Kind::U8 | Kind::Bool => *b.first()? as f64,
            Kind::I16 => i16::from_le_bytes(a(2)?.try_into().ok()?) as f64,
            Kind::U16 => u16::from_le_bytes(a(2)?.try_into().ok()?) as f64,
            Kind::I32 => i32::from_le_bytes(a(4)?.try_into().ok()?) as f64,
            Kind::U32 => u32::from_le_bytes(a(4)?.try_into().ok()?) as f64,
            Kind::I64 => i64::from_le_bytes(a(8)?.try_into().ok()?) as f64,
            Kind::U64 => u64::from_le_bytes(a(8)?.try_into().ok()?) as f64,
            Kind::F32 => f32::from_le_bytes(a(4)?.try_into().ok()?) as f64,
            Kind::F64 => f64::from_le_bytes(a(8)?.try_into().ok()?),
            Kind::Text(_) => return None,
        })
    }
}

#[derive(Clone, Debug)]
pub struct Field {
    pub name: String,
    pub kind: Kind,
    /// Offset in the record payload.
    pub offset: usize,
    /// The value in the file times this is the value (DataFlash `c`, `e`, `L`: 0.01 and 1e-7).
    pub scale: f64,
}

/// A message type (DataFlash) or topic (ULog), one instance.
#[derive(Clone, Debug, Default)]
pub struct Topic {
    pub fields: Vec<Field>,
    /// Offset of each record payload in the file, in time order.
    pub records: Vec<usize>,
    /// The field with the time in microseconds.
    time: Option<usize>,
}

impl Topic {
    pub fn field(&self, name: &str) -> Option<&Field> {
        self.fields.iter().find(|f| f.name == name)
    }
}

/// A text message of the autopilot.
#[derive(Clone, Debug, PartialEq)]
pub struct Text {
    /// Seconds since the start of the log.
    pub t: f64,
    /// MAVLink severity: 0 emergency to 7 debug.
    pub severity: u8,
    pub text: String,
}

/// Values of one field over time.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Series {
    /// Seconds since the start of the log.
    pub t: Vec<f64>,
    pub v: Vec<f64>,
}

impl Series {
    pub fn is_empty(&self) -> bool {
        self.t.is_empty()
    }

    /// The value at time `t` (the last sample at or before it).
    pub fn at(&self, t: f64) -> Option<f64> {
        let i = self.t.partition_point(|&x| x <= t);
        self.v.get(i.checked_sub(1)?).copied()
    }

    pub fn max(&self) -> Option<f64> {
        self.v.iter().copied().filter(|v| v.is_finite()).reduce(f64::max)
    }

    pub fn min(&self) -> Option<f64> {
        self.v.iter().copied().filter(|v| v.is_finite()).reduce(f64::min)
    }
}

pub struct FlightLog {
    pub format: Format,
    data: Vec<u8>,
    pub topics: BTreeMap<String, Topic>,
    pub params: BTreeMap<String, f64>,
    pub texts: Vec<Text>,
    /// Firmware, vehicle and hardware information (ULog info, ArduPilot VER and the first messages).
    pub info: BTreeMap<String, String>,
    /// The first time in the log in microseconds: series start at 0 s.
    pub start_us: u64,
    /// The last time in the log, in seconds after the start.
    pub duration: f64,
    /// Records that were cut or had an unknown type.
    pub damaged: usize,
}

impl FlightLog {
    pub fn open(path: &std::path::Path) -> Result<Self, String> {
        let data = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
        Self::parse(data)
    }

    pub fn parse(data: Vec<u8>) -> Result<Self, String> {
        if data.starts_with(ulog::MAGIC) {
            ulog::parse(data)
        } else if data.starts_with(&dataflash::HEAD) {
            dataflash::parse(data)
        } else if data
            .windows(blackbox::MAGIC.len())
            .take(4096)
            .any(|w| w == blackbox::MAGIC)
        {
            blackbox::parse(data)
        } else {
            Err(
                "This is not a DataFlash log (.bin) of ArduPilot, a ULog (.ulg) of PX4 or a Blackbox log (.bbl) of \
                 Betaflight."
                    .into(),
            )
        }
    }

    /// One field of one topic, in time order.
    pub fn series(&self, topic: &str, field: &str) -> Option<Series> {
        let topic = self.topics.get(topic)?;
        let f = topic.field(field)?;
        let time = topic.fields.get(topic.time?)?;
        let mut s = Series {
            t: Vec::with_capacity(topic.records.len()),
            v: Vec::with_capacity(topic.records.len()),
        };
        for &r in &topic.records {
            let (Some(t), Some(v)) = (
                self.data.get(r + time.offset..).and_then(|b| time.kind.read(b)),
                self.data.get(r + f.offset..).and_then(|b| f.kind.read(b)),
            ) else {
                continue;
            };
            s.t.push((t - self.start_us as f64) / 1e6);
            s.v.push(v * f.scale);
        }
        Some(s)
    }

    /// A text field of each record, with its time.
    pub fn strings(&self, topic: &str, field: &str) -> Vec<(f64, String)> {
        let (Some(topic), Some(f)) = (
            self.topics.get(topic),
            self.topics.get(topic).and_then(|t| t.field(field)),
        ) else {
            return Vec::new();
        };
        let Some(time) = topic.time.and_then(|i| topic.fields.get(i)) else {
            return Vec::new();
        };
        topic
            .records
            .iter()
            .filter_map(|&r| {
                let t = self.data.get(r + time.offset..).and_then(|b| time.kind.read(b))?;
                let bytes = self.data.get(r + f.offset..r + f.offset + f.kind.size())?;
                Some(((t - self.start_us as f64) / 1e6, text(bytes)))
            })
            .collect()
    }

    /// The first series that exists, of `(topic, field)` candidates: the names differ between firmware versions.
    pub fn first_series(&self, candidates: &[(&str, &str)]) -> Option<Series> {
        candidates
            .iter()
            .find_map(|(t, f)| self.series(t, f).filter(|s| !s.is_empty()))
    }

    pub fn has(&self, topic: &str) -> bool {
        self.topics.get(topic).is_some_and(|t| !t.records.is_empty())
    }

    pub fn param(&self, name: &str) -> Option<f64> {
        self.params.get(name).copied()
    }
}

/// Reads a log and writes its flight review to `data_dir()/reviews/NAME.html`. Returns the file of the review.
pub fn write_review(path: &std::path::Path) -> Result<std::path::PathBuf, String> {
    let started = std::time::Instant::now();
    let log = FlightLog::open(path)?;
    let name = path
        .file_name()
        .map_or("log".into(), |n| n.to_string_lossy().into_owned());
    let html = html::render(&log, &name);
    let dir = crate::diag::data_dir()
        .ok_or("No data folder (HOME or APPDATA is not set).")?
        .join("reviews");
    std::fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let out = dir.join(format!("{name}.html"));
    std::fs::write(&out, html).map_err(|e| format!("{}: {e}", out.display()))?;
    log::info!(
        "Flight review of {name} in {}: {:?}, {} topics, {:.0} s, {} damaged records, made in {:.1} s",
        out.display(),
        log.format,
        log.topics.len(),
        log.duration,
        log.damaged,
        started.elapsed().as_secs_f64()
    );
    Ok(out)
}

/// Text up to the first zero byte.
fn text(bytes: &[u8]) -> String {
    let end = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
    String::from_utf8_lossy(&bytes[..end]).trim_end().to_owned()
}

/// The time span of all topics with records, in microseconds.
fn span(data: &[u8], topics: &BTreeMap<String, Topic>) -> Option<(u64, u64)> {
    let mut span: Option<(u64, u64)> = None;
    for topic in topics.values() {
        let Some(time) = topic.time.and_then(|i| topic.fields.get(i)) else {
            continue;
        };
        let at = |r: &usize| data.get(r + time.offset..).and_then(|b| time.kind.read(b));
        // Logs start some records with time 0 (before the clock): take the first non-zero time.
        let first = topic.records.iter().filter_map(at).find(|&t| t > 0.0);
        let last = topic.records.last().and_then(at);
        if let (Some(a), Some(b)) = (first, last) {
            let (a, b) = (a as u64, b as u64);
            span = Some(span.map_or((a, b), |(x, y)| (x.min(a), y.max(b))));
        }
    }
    span
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn series_lookup_by_time() {
        let s = Series {
            t: vec![0.0, 1.0, 2.0],
            v: vec![10.0, 20.0, 30.0],
        };
        assert_eq!(s.at(-1.0), None);
        assert_eq!(s.at(1.5), Some(20.0));
        assert_eq!(s.at(5.0), Some(30.0));
        assert_eq!((s.min(), s.max()), (Some(10.0), Some(30.0)));
    }

    #[test]
    fn unknown_files_are_refused() {
        assert!(FlightLog::parse(b"hello".to_vec()).is_err());
    }

    /// Parses a real log: `OXIDE_LOG=path/to/log.bin cargo test flightlog::tests::real_log -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn real_log() {
        let path = std::env::var("OXIDE_LOG").expect("OXIDE_LOG=path");
        let t = std::time::Instant::now();
        let log = FlightLog::open(std::path::Path::new(&path)).unwrap();
        println!(
            "{:?}: {} topics, {} params, {} texts, {:.1} s, {} damaged, parsed in {:?}",
            log.format,
            log.topics.len(),
            log.params.len(),
            log.texts.len(),
            log.duration,
            log.damaged,
            t.elapsed()
        );
        println!("info: {:?}", log.info);
        for (name, topic) in log.topics.iter().take(400) {
            let fields: Vec<&str> = topic.fields.iter().map(|f| f.name.as_str()).collect();
            println!("{name} ({}): {}", topic.records.len(), fields.join(" "));
        }
        for t in log.texts.iter().take(20) {
            println!("{:8.2} [{}] {}", t.t, t.severity, t.text);
        }
        if let Ok(out) = std::env::var("OXIDE_REVIEW") {
            let t = std::time::Instant::now();
            std::fs::write(&out, html::render(&log, &path)).unwrap();
            println!("review {out} in {:?}", t.elapsed());
        }
    }
}
