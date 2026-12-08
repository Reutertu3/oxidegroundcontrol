//! ArduPilot DataFlash logs (`.bin`): records `A3 95 id payload`, described by FMT records (id 128).

use std::collections::BTreeMap;

use super::{Field, FlightLog, Format, Kind, Text, Topic, span, text};

pub const HEAD: [u8; 2] = [0xa3, 0x95];
const FMT: u8 = 128;
const FMT_LEN: usize = 89;

struct Type {
    name: String,
    /// The record length with the 3 header bytes.
    len: usize,
    fields: Vec<Field>,
    records: Vec<usize>,
}

/// The field kind and scale of a DataFlash format letter.
fn kind(c: u8) -> Option<(Kind, f64)> {
    Some(match c {
        b'b' => (Kind::I8, 1.0),
        b'B' | b'M' => (Kind::U8, 1.0),
        b'h' => (Kind::I16, 1.0),
        b'H' => (Kind::U16, 1.0),
        b'i' => (Kind::I32, 1.0),
        b'I' => (Kind::U32, 1.0),
        b'q' => (Kind::I64, 1.0),
        b'Q' => (Kind::U64, 1.0),
        b'f' => (Kind::F32, 1.0),
        b'd' => (Kind::F64, 1.0),
        b'c' => (Kind::I16, 0.01),
        b'C' => (Kind::U16, 0.01),
        b'e' => (Kind::I32, 0.01),
        b'E' => (Kind::U32, 0.01),
        b'L' => (Kind::I32, 1e-7),
        b'n' => (Kind::Text(4), 1.0),
        b'N' => (Kind::Text(16), 1.0),
        b'Z' => (Kind::Text(64), 1.0),
        b'a' => (Kind::Text(64), 1.0),
        _ => return None,
    })
}

fn fields(format: &str, columns: &str) -> Option<Vec<Field>> {
    let mut offset = 0;
    let mut out = Vec::new();
    for (c, name) in format.bytes().zip(columns.split(',')) {
        let (kind, scale) = kind(c)?;
        if c == b'a' {
            // int16[32]: the batch sampler (ISBD) has its samples in these.
            for i in 0..32 {
                out.push(Field {
                    name: format!("{}[{i}]", name.trim()),
                    kind: Kind::I16,
                    offset: offset + 2 * i,
                    scale,
                });
            }
            offset += 64;
            continue;
        }
        out.push(Field {
            name: name.trim().to_owned(),
            kind,
            offset,
            scale,
        });
        offset += kind.size();
    }
    Some(out)
}

pub fn parse(data: Vec<u8>) -> Result<FlightLog, String> {
    let mut types: BTreeMap<u8, Type> = BTreeMap::new();
    let mut damaged = 0;
    let mut at = 0;
    while at + 3 <= data.len() {
        if data[at..at + 2] != HEAD {
            // Find the next record: a cut write or a damaged block.
            damaged += 1;
            match data[at + 1..].windows(2).position(|w| w == HEAD) {
                Some(p) => at += 1 + p,
                None => break,
            }
            continue;
        }
        let id = data[at + 2];
        if id == FMT {
            let Some(p) = data.get(at + 3..at + FMT_LEN) else { break };
            let (ty, len) = (p[0], p[1] as usize);
            let (name, format, columns) = (text(&p[2..6]), text(&p[6..22]), text(&p[22..86]));
            // A format larger than its record would read into the next record.
            if let Some(fields) =
                fields(&format, &columns).filter(|f| f.last().is_none_or(|l| l.offset + l.kind.size() + 3 <= len))
            {
                types.entry(ty).or_insert(Type {
                    name,
                    len,
                    fields,
                    records: Vec::new(),
                });
            }
            at += FMT_LEN;
            continue;
        }
        let Some(t) = types.get_mut(&id) else {
            damaged += 1;
            at += 1;
            continue;
        };
        if at + t.len > data.len() {
            break;
        }
        t.records.push(at + 3);
        at += t.len;
    }
    if types.is_empty() {
        return Err("The log has no format records (FMT).".into());
    }

    // FMTU gives the unit of each field; '#' marks the instance field (IMU 0, IMU 1).
    let mut instance_field: BTreeMap<u8, usize> = BTreeMap::new();
    if let Some(fmtu) = types.values().find(|t| t.name == "FMTU") {
        let (ty, units) = (
            fmtu.fields.iter().position(|f| f.name == "FmtType"),
            fmtu.fields.iter().position(|f| f.name == "UnitIds"),
        );
        if let (Some(ty), Some(units)) = (ty, units) {
            let (ty, units) = (&fmtu.fields[ty], &fmtu.fields[units]);
            for &r in &fmtu.records {
                let Some(id) = data.get(r + ty.offset) else { continue };
                let Some(u) = data.get(r + units.offset..r + units.offset + 16) else {
                    continue;
                };
                if let Some(i) = u.iter().position(|&c| c == b'#') {
                    instance_field.insert(*id, i);
                }
            }
        }
    }

    let mut topics = BTreeMap::new();
    for (id, t) in types {
        let time = t.fields.iter().position(|f| f.name == "TimeUS");
        let split = instance_field
            .get(&id)
            .and_then(|&i| t.fields.get(i))
            .filter(|f| f.kind.size() <= 8);
        let mut by_instance: BTreeMap<u64, Vec<usize>> = BTreeMap::new();
        match split {
            Some(f) => {
                for &r in &t.records {
                    let n = data.get(r + f.offset..).and_then(|b| f.kind.read(b)).unwrap_or(0.0);
                    by_instance.entry(n as u64).or_default().push(r);
                }
            }
            None => {
                by_instance.insert(0, t.records);
            }
        }
        for (n, records) in by_instance {
            let name = if n == 0 {
                t.name.clone()
            } else {
                format!("{}[{n}]", t.name)
            };
            topics.insert(
                name,
                Topic {
                    fields: t.fields.clone(),
                    records,
                    time,
                },
            );
        }
    }

    let (start_us, end_us) = span(&data, &topics).unwrap_or((0, 0));
    let mut log = FlightLog {
        format: Format::DataFlash,
        data,
        topics,
        params: BTreeMap::new(),
        texts: Vec::new(),
        info: BTreeMap::new(),
        start_us,
        duration: end_us.saturating_sub(start_us) as f64 / 1e6,
        damaged,
    };
    let names = log.strings("PARM", "Name");
    if let Some(values) = log.series("PARM", "Value") {
        // Both come from the same records, in the same order.
        for ((_, name), v) in names.into_iter().zip(values.v) {
            log.params.insert(name, v);
        }
    }
    log.texts = log
        .strings("MSG", "Message")
        .into_iter()
        .map(|(t, text)| Text { t, severity: 6, text })
        .collect();
    if let (Some(sub), Some(code)) = (log.series("ERR", "Subsys"), log.series("ERR", "ECode")) {
        for ((t, s), c) in sub.t.iter().zip(sub.v).zip(code.v) {
            log.texts.push(Text {
                t: *t,
                severity: 3,
                text: format!("Error: subsystem {s}, code {c}"),
            });
        }
    }
    log.texts.sort_by(|a, b| a.t.total_cmp(&b.t));
    if let Some((_, fw)) = log.strings("VER", "FWS").into_iter().next() {
        log.info.insert("firmware".into(), fw);
    } else if let Some(fw) = log.texts.iter().find(|m| m.text.starts_with("Ardu")) {
        log.info.insert("firmware".into(), fw.text.clone());
    }
    if let Some(fw) = log.info.get("firmware") {
        let vehicle = fw.split_whitespace().next().unwrap_or_default().to_owned();
        log.info.insert("vehicle".into(), vehicle);
    }
    Ok(log)
}

#[cfg(test)]
pub mod tests {
    use super::*;

    fn pad(s: &str, n: usize) -> Vec<u8> {
        let mut b = s.as_bytes().to_vec();
        b.resize(n, 0);
        b
    }

    pub fn fmt(ty: u8, name: &str, format: &str, columns: &str) -> Vec<u8> {
        let len = 3 + format.bytes().map(|c| kind(c).unwrap().0.size()).sum::<usize>();
        let mut r = vec![0xa3, 0x95, FMT, ty, len as u8];
        r.extend(pad(name, 4));
        r.extend(pad(format, 16));
        r.extend(pad(columns, 64));
        r
    }

    pub fn record(ty: u8, payload: &[u8]) -> Vec<u8> {
        let mut r = vec![0xa3, 0x95, ty];
        r.extend_from_slice(payload);
        r
    }

    /// A small log: attitude with centidegrees, two IMU instances, a parameter and a message.
    pub fn sample() -> Vec<u8> {
        let mut log = fmt(128, "FMT", "BBnNZ", "Type,Length,Name,Format,Columns");
        log.extend(fmt(129, "FMTU", "QBNN", "TimeUS,FmtType,UnitIds,MultIds"));
        log.extend(fmt(130, "ATT", "Qcc", "TimeUS,Roll,DesRoll"));
        log.extend(fmt(131, "IMU", "QBf", "TimeUS,I,GyrX"));
        log.extend(fmt(132, "PARM", "QNf", "TimeUS,Name,Value"));
        log.extend(fmt(133, "MSG", "QZ", "TimeUS,Message"));
        let mut fmtu = 0u64.to_le_bytes().to_vec();
        fmtu.push(131);
        fmtu.extend(pad("s#E", 16));
        fmtu.extend(pad("FF-", 16));
        log.extend(record(129, &fmtu));
        for (t, roll) in [(1_000_000u64, 1234i16), (1_100_000, -500)] {
            let mut p = t.to_le_bytes().to_vec();
            p.extend(roll.to_le_bytes());
            p.extend(0i16.to_le_bytes());
            log.extend(record(130, &p));
        }
        for (t, i, g) in [(1_000_000u64, 0u8, 0.5f32), (1_000_500, 1, -0.25), (1_001_000, 0, 0.75)] {
            let mut p = t.to_le_bytes().to_vec();
            p.push(i);
            p.extend(g.to_le_bytes());
            log.extend(record(131, &p));
        }
        let mut p = 1_000_000u64.to_le_bytes().to_vec();
        p.extend(pad("INS_HNTCH_ENABLE", 16));
        p.extend(1.0f32.to_le_bytes());
        log.extend(record(132, &p));
        // A damaged byte between records.
        log.push(0x55);
        let mut p = 1_050_000u64.to_le_bytes().to_vec();
        p.extend(pad("ArduCopter V4.5.7 (2a3dc4b7)", 64));
        log.extend(record(133, &p));
        log
    }

    #[test]
    fn records_fields_instances_params_and_messages() {
        let log = FlightLog::parse(sample()).unwrap();
        assert_eq!(log.format, Format::DataFlash);
        let roll = log.series("ATT", "Roll").unwrap();
        assert_eq!(roll.t, vec![0.0, 0.1]);
        assert_eq!(roll.v, vec![12.34, -5.0]);
        assert_eq!(log.series("IMU", "GyrX").unwrap().v, vec![0.5, 0.75]);
        assert_eq!(log.series("IMU[1]", "GyrX").unwrap().v, vec![-0.25]);
        assert_eq!(log.param("INS_HNTCH_ENABLE"), Some(1.0));
        assert_eq!(log.texts.len(), 1);
        assert_eq!(log.texts[0].text, "ArduCopter V4.5.7 (2a3dc4b7)");
        assert_eq!(log.info.get("vehicle").map(String::as_str), Some("ArduCopter"));
        assert_eq!(log.damaged, 1);
        assert!((log.duration - 0.1).abs() < 1e-9);
    }

    #[test]
    fn a_cut_last_record_is_ignored() {
        let mut data = sample();
        data.extend(record(130, &[1, 2, 3]));
        let log = FlightLog::parse(data).unwrap();
        assert_eq!(log.series("ATT", "Roll").unwrap().v.len(), 2);
    }
}
