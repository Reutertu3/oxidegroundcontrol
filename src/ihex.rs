//! Intel HEX files, for ESC firmware.

use std::collections::BTreeMap;
use std::ops::Range;

/// The data bytes of an Intel HEX file by address. A file without its end record is an error: it is truncated.
pub fn parse(text: &str) -> Result<BTreeMap<u32, u8>, String> {
    let mut data = BTreeMap::new();
    let mut base = 0u32;
    for (n, line) in text.lines().enumerate().map(|(n, l)| (n + 1, l.trim())) {
        if line.is_empty() {
            continue;
        }
        let bad = |what: &str| format!("Line {n} of the HEX file: {what}.");
        let hex = line.strip_prefix(':').ok_or_else(|| bad("no ':' at the start"))?;
        let bytes: Vec<u8> = (0..hex.len() / 2)
            .map(|i| u8::from_str_radix(hex.get(2 * i..2 * i + 2).unwrap_or("x"), 16))
            .collect::<Result<_, _>>()
            .map_err(|_| bad("not hexadecimal"))?;
        if hex.len() % 2 != 0 || bytes.len() < 5 || bytes.len() != 5 + bytes[0] as usize {
            return Err(bad("wrong length"));
        }
        if bytes.iter().fold(0u8, |s, b| s.wrapping_add(*b)) != 0 {
            return Err(bad("wrong checksum"));
        }
        let offset = u16::from_be_bytes([bytes[1], bytes[2]]) as u32;
        let payload = &bytes[4..bytes.len() - 1];
        match (bytes[3], payload) {
            (0, _) => {
                for (i, b) in payload.iter().enumerate() {
                    if data.insert(base.wrapping_add(offset + i as u32), *b).is_some() {
                        return Err(bad("an address that has data already"));
                    }
                }
            }
            (1, _) => return Ok(data),
            (2, [hi, lo]) => base = (u16::from_be_bytes([*hi, *lo]) as u32) << 4,
            (4, [hi, lo]) => base = (u16::from_be_bytes([*hi, *lo]) as u32) << 16,
            (3 | 5, _) => {}
            _ => return Err(bad("unknown record")),
        }
    }
    Err("The HEX file has no end record. It is possibly incomplete.".into())
}

/// The bytes of `flash`, with 0xff where the file has no data. Data in `forbidden` is an error; data outside the two
/// ranges is ignored.
pub fn image(data: &BTreeMap<u32, u8>, flash: Range<u32>, forbidden: Range<u32>) -> Result<Vec<u8>, String> {
    if let Some(a) = data.range(forbidden).next().map(|(a, _)| a) {
        return Err(format!("The HEX file has data at {a:#06x}, in the bootloader area."));
    }
    let mut out = vec![0xff; flash.len()];
    for (a, b) in data.range(flash.clone()) {
        out[(a - flash.start) as usize] = *b;
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_records_and_bases() {
        let text = ":0300000002 0D90 5E\n:020000040001F9\n:02001000AABB89\n:00000001FF\n".replace(' ', "");
        let data = parse(&text).unwrap();
        assert_eq!(data.get(&0), Some(&0x02));
        assert_eq!(data.get(&2), Some(&0x90));
        assert_eq!(data.get(&0x10011), Some(&0xbb));
        assert_eq!(image(&data, 0..4, 0x100..0x200).unwrap(), [0x02, 0x0d, 0x90, 0xff]);
        assert!(image(&data, 0..4, 0x10000..0x10400).unwrap_err().contains("0x10010"));
    }

    #[test]
    fn refuses_bad_files() {
        for (text, error) in [
            (":03000000020D905F\n:00000001FF\n", "checksum"),
            (":03000000020D90\n:00000001FF\n", "length"),
            ("0300000002 0D905E\n", "':'"),
            (":0300000002ZZ905E\n", "hexadecimal"),
            (":0300000002 0D905E\n", "end record"),
            (":0300000002 0D905E\n:0100020011EC\n:00000001FF\n", "has data already"),
            (":00000006FA\n:00000001FF\n", "unknown"),
        ] {
            let err = parse(&text.replace(' ', "")).unwrap_err();
            assert!(err.contains(error), "{text}: {err}");
        }
    }
}
