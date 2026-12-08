//! PX4 ULog files (`.ulg`): a header, definitions (formats, info, parameters), then data and text messages.

use std::collections::{BTreeMap, HashMap};

use super::{Field, FlightLog, Format, Kind, Text, Topic, span, text};

pub const MAGIC: &[u8] = b"ULog\x01\x12\x35";
const HEADER: usize = 16;

/// A subscription (`A` message): a topic instance and its data records.
struct Sub {
    name: String,
    multi_id: u8,
    /// Payload offset and size of each data message.
    records: Vec<(usize, usize)>,
}

fn primitive(t: &str) -> Option<Kind> {
    Some(match t {
        "int8_t" => Kind::I8,
        "uint8_t" => Kind::U8,
        "int16_t" => Kind::I16,
        "uint16_t" => Kind::U16,
        "int32_t" => Kind::I32,
        "uint32_t" => Kind::U32,
        "int64_t" => Kind::I64,
        "uint64_t" => Kind::U64,
        "float" => Kind::F32,
        "double" => Kind::F64,
        "bool" => Kind::Bool,
        "char" => Kind::Text(1),
        _ => return None,
    })
}

/// `float[3]` gives `("float", Some(3))`.
fn split_array(t: &str) -> (&str, Option<usize>) {
    match t.split_once('[') {
        Some((base, n)) => (base, n.trim_end_matches(']').parse().ok()),
        None => (t, None),
    }
}

/// The flat fields of format `name` from `offset`, with nested formats as `outer.inner` and arrays as `a[0]`.
/// Returns the size. `depth` stops a format that contains itself.
fn flatten(
    formats: &HashMap<String, String>,
    name: &str,
    prefix: &str,
    offset: usize,
    out: &mut Vec<Field>,
    depth: usize,
) -> Option<usize> {
    if depth > 8 {
        return None;
    }
    let mut at = offset;
    for item in formats.get(name)?.split(';').filter(|s| !s.is_empty()) {
        let (ty, field) = item.trim().split_once(' ')?;
        let (base, count) = split_array(ty);
        // A message has at most 65535 bytes: a larger format is damaged.
        if count.unwrap_or(1) > usize::from(u16::MAX) || at > usize::from(u16::MAX) {
            return None;
        }
        let full = format!("{prefix}{field}");
        if base == "char" {
            let n = count.unwrap_or(1);
            out.push(Field {
                name: full,
                kind: Kind::Text(n),
                offset: at,
                scale: 1.0,
            });
            at += n;
            continue;
        }
        for i in 0..count.unwrap_or(1) {
            let name = if count.is_some() {
                format!("{full}[{i}]")
            } else {
                full.clone()
            };
            match primitive(base) {
                Some(kind) => {
                    if !field.starts_with("_padding") {
                        out.push(Field {
                            name,
                            kind,
                            offset: at,
                            scale: 1.0,
                        });
                    }
                    at += kind.size();
                }
                None => at += flatten(formats, base, &format!("{name}."), at, out, depth + 1)? - at,
            }
        }
    }
    Some(at)
}

/// A key `type name` and its value of an info or parameter message, as a number or a text.
fn key_value(b: &[u8]) -> Option<(String, Result<f64, String>)> {
    let n = *b.first()? as usize;
    let key = std::str::from_utf8(b.get(1..1 + n)?).ok()?;
    let value = b.get(1 + n..)?;
    let (ty, name) = key.split_once(' ')?;
    let v = if ty.starts_with("char") {
        Err(text(value))
    } else {
        Ok(primitive(ty)?.read(value)?)
    };
    Some((name.to_owned(), v))
}

pub fn parse(data: Vec<u8>) -> Result<FlightLog, String> {
    if data.len() < HEADER {
        return Err("The ULog file is shorter than its header.".into());
    }
    let mut formats: HashMap<String, String> = HashMap::new();
    let mut subs: Vec<Sub> = Vec::new();
    let mut by_id: HashMap<u16, usize> = HashMap::new();
    let mut params = BTreeMap::new();
    let mut info = BTreeMap::new();
    // Times are in microseconds here, made relative after the span is known.
    let mut texts: Vec<(u64, u8, String)> = Vec::new();
    let mut damaged = 0;
    let mut at = HEADER;
    while at + 3 <= data.len() {
        let size = u16::from_le_bytes([data[at], data[at + 1]]) as usize;
        let ty = data[at + 2];
        let Some(b) = data.get(at + 3..at + 3 + size) else {
            // The last message was cut when the log stopped.
            break;
        };
        match ty {
            b'F' => {
                if let Some((name, fields)) = String::from_utf8_lossy(b).split_once(':') {
                    formats.insert(name.to_owned(), fields.to_owned());
                }
            }
            b'A' if b.len() > 3 => {
                let id = u16::from_le_bytes([b[1], b[2]]);
                by_id.insert(id, subs.len());
                subs.push(Sub {
                    name: text(&b[3..]),
                    multi_id: b[0],
                    records: Vec::new(),
                });
            }
            b'D' if b.len() >= 2 => match by_id.get(&u16::from_le_bytes([b[0], b[1]])) {
                Some(&i) => subs[i].records.push((at + 5, size - 2)),
                None => damaged += 1,
            },
            b'I' => {
                if let Some((k, v)) = key_value(b) {
                    info.insert(k, v.map_or_else(|s| s, |n| n.to_string()));
                }
            }
            b'P' => {
                if let Some((k, Ok(v))) = key_value(b) {
                    params.insert(k, v);
                }
            }
            b'L' if b.len() >= 9 => {
                let t = u64::from_le_bytes(b[1..9].try_into().unwrap_or_default());
                texts.push((t, b[0].saturating_sub(b'0'), text(&b[9..])));
            }
            b'C' if b.len() >= 11 => {
                let t = u64::from_le_bytes(b[3..11].try_into().unwrap_or_default());
                texts.push((t, b[0].saturating_sub(b'0'), text(&b[11..])));
            }
            b'B' | b'M' | b'Q' | b'R' | b'S' | b'O' => {}
            _ => damaged += 1,
        }
        at += 3 + size;
    }

    let mut topics = BTreeMap::new();
    for sub in subs {
        let mut fields = Vec::new();
        let Some(size) = flatten(&formats, &sub.name, "", 0, &mut fields, 0) else {
            damaged += 1;
            continue;
        };
        // The logger leaves out the padding at the end; a message shorter than the last field is damaged.
        let needed = fields.last().map_or(0, |f| f.offset + f.kind.size()).min(size);
        let total = sub.records.len();
        let records: Vec<usize> = sub.records.into_iter().filter(|r| r.1 >= needed).map(|r| r.0).collect();
        damaged += total - records.len();
        let time = fields.iter().position(|f| f.name == "timestamp");
        let name = if sub.multi_id == 0 {
            sub.name
        } else {
            format!("{}[{}]", sub.name, sub.multi_id)
        };
        topics.insert(name, Topic { fields, records, time });
    }

    let (first_us, end_us) = span(&data, &topics).unwrap_or((0, 0));
    // The header has the time when the logger started. Topics published before it have their old time.
    let header_us = u64::from_le_bytes(data[8..16].try_into().unwrap_or_default());
    let start_us = if header_us > first_us && header_us < end_us {
        header_us
    } else {
        first_us
    };
    let texts = texts
        .into_iter()
        .map(|(t, severity, text)| Text {
            t: (t as f64 - start_us as f64) / 1e6,
            severity: severity.min(7),
            text,
        })
        .collect();
    if let Some(v) = info.get("ver_sw_release").and_then(|v| v.parse::<u64>().ok()) {
        // 0xAABBCCTT: major, minor, patch, type (255 release).
        info.insert(
            "firmware".into(),
            format!("PX4 {}.{}.{}", v >> 24 & 0xff, v >> 16 & 0xff, v >> 8 & 0xff),
        );
    }
    info.insert("vehicle".into(), "PX4".into());
    Ok(FlightLog {
        format: Format::ULog,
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

#[cfg(test)]
pub mod tests {
    use super::*;

    fn msg(ty: u8, b: &[u8]) -> Vec<u8> {
        let mut m = (b.len() as u16).to_le_bytes().to_vec();
        m.push(ty);
        m.extend_from_slice(b);
        m
    }

    fn kv(ty: u8, key: &str, value: &[u8]) -> Vec<u8> {
        let mut b = vec![key.len() as u8];
        b.extend(key.as_bytes());
        b.extend(value);
        msg(ty, &b)
    }

    pub fn sample() -> Vec<u8> {
        let mut log = MAGIC.to_vec();
        log.push(1);
        log.extend(0u64.to_le_bytes());
        log.extend(msg(b'F', b"vec3:float x;float y;float z;"));
        log.extend(msg(
            b'F',
            b"vehicle_attitude:uint64_t timestamp;float[2] q;vec3 rate;uint8_t[3] _padding0;char[4] name;",
        ));
        log.extend(kv(b'I', "char[5] sys_name", b"PX4\0\0"));
        log.extend(kv(b'I', "uint32_t ver_sw_release", &0x010f0400u32.to_le_bytes()));
        log.extend(kv(b'P', "float MC_ROLL_P", &6.5f32.to_le_bytes()));
        log.extend(kv(b'P', "int32_t IMU_GYRO_RATEMAX", &800i32.to_le_bytes()));
        let mut a = vec![1u8];
        a.extend(7u16.to_le_bytes());
        a.extend(b"vehicle_attitude");
        log.extend(msg(b'A', &a));
        for (t, q0) in [(2_000_000u64, 1.0f32), (2_500_000, 0.5)] {
            let mut d = 7u16.to_le_bytes().to_vec();
            d.extend(t.to_le_bytes());
            for v in [q0, 0.0, 0.1, 0.2, 0.3] {
                d.extend(v.to_le_bytes());
            }
            d.extend([0, 0, 0]);
            d.extend(b"ab\0\0");
            log.extend(msg(b'D', &d));
        }
        let mut l = vec![b'4'];
        l.extend(2_250_000u64.to_le_bytes());
        l.extend(b"Takeoff detected");
        log.extend(msg(b'L', &l));
        // A message cut at the end of the file.
        log.extend(&msg(b'D', &[7, 0, 1, 2, 3])[..5]);
        log
    }

    #[test]
    fn nested_formats_arrays_padding_info_params_and_texts() {
        let log = FlightLog::parse(sample()).unwrap();
        assert_eq!(log.format, Format::ULog);
        let topic = &log.topics["vehicle_attitude[1]"];
        let names: Vec<&str> = topic.fields.iter().map(|f| f.name.as_str()).collect();
        assert_eq!(
            names,
            ["timestamp", "q[0]", "q[1]", "rate.x", "rate.y", "rate.z", "name"]
        );
        assert_eq!(topic.field("name").unwrap().offset, 8 + 20 + 3);
        let q = log.series("vehicle_attitude[1]", "q[0]").unwrap();
        assert_eq!(q.t, vec![0.0, 0.5]);
        assert_eq!(q.v, vec![1.0, 0.5]);
        assert_eq!(
            log.series("vehicle_attitude[1]", "rate.z").unwrap().v[0],
            0.30000001192092896
        );
        assert_eq!(log.strings("vehicle_attitude[1]", "name")[0].1, "ab");
        assert_eq!(log.param("MC_ROLL_P"), Some(6.5));
        assert_eq!(log.param("IMU_GYRO_RATEMAX"), Some(800.0));
        assert_eq!(log.info["sys_name"], "PX4");
        assert_eq!(log.info["firmware"], "PX4 1.15.4");
        assert_eq!(
            log.texts,
            vec![Text {
                t: 0.25,
                severity: 4,
                text: "Takeoff detected".into()
            }]
        );
        assert_eq!(log.duration, 0.5);
    }

    #[test]
    fn a_huge_array_is_refused() {
        let formats = HashMap::from([("a".to_owned(), "float[4000000000] x;".to_owned())]);
        assert_eq!(flatten(&formats, "a", "", 0, &mut Vec::new(), 0), None);
    }

    #[test]
    fn a_format_that_contains_itself_is_refused() {
        let formats = HashMap::from([("a".to_owned(), "a inner;".to_owned())]);
        assert_eq!(flatten(&formats, "a", "", 0, &mut Vec::new(), 0), None);
    }
}
