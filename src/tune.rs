//! AM32 startup tunes: RTTTL text to and from the Bluejay melody format in the AM32 settings block. The conversion
//! follows bluejay-rtttl-parse, which the AM32 configurator uses.
//!
//! The 128 bytes: the tempo (2 bytes), the default octave and the default note length, then pairs of
//! (pulses, pitch). A pitch of 0 is a pause of `pulses` ms. The pair (0, 0) ends the tune. The pair (255, pitch)
//! adds 255 pulses to the next pair. A first byte of 0xFF gives the default beeps of the firmware.

pub const LEN: usize = 128;

const C4: f32 = 261.63;

/// The presets of `assets/tunes.txt`: (name, one RTTTL voice for each ESC).
pub fn presets() -> Vec<(&'static str, Vec<&'static str>)> {
    parse_presets(include_str!("../assets/tunes.txt"))
}

/// The voice line for the default beeps of the firmware (empty RTTTL text).
const DEFAULT_BEEPS: &str = "default";

/// The presets of a tune file: each "[Name]" line starts a preset, the lines below it are the voices. A voice
/// "default" is empty text: the default beeps.
pub fn parse_presets(text: &str) -> Vec<(&str, Vec<&str>)> {
    let mut out: Vec<(&str, Vec<&str>)> = Vec::new();
    for line in text.lines().map(str::trim) {
        if let Some(name) = line.strip_prefix('[').and_then(|l| l.strip_suffix(']')) {
            out.push((name, Vec::new()));
        } else if let Some((_, voices)) = out.last_mut()
            && !line.is_empty()
            && !line.starts_with('#')
        {
            voices.push(if line == DEFAULT_BEEPS { "" } else { line });
        }
    }
    out
}

/// A tune file with one preset: the RTTTL text of each ESC on one line.
pub fn preset_file(name: &str, voices: &[&str]) -> String {
    let mut out = format!("[{name}]\n");
    for voice in voices {
        let line = voice.split_whitespace().collect::<Vec<_>>().join(" ");
        out += if line.is_empty() { DEFAULT_BEEPS } else { &line };
        out.push('\n');
    }
    out
}

const NOTES: [&str; 12] = ["c", "c#", "d", "d#", "e", "f", "f#", "g", "g#", "a", "a#", "b"];

/// The bytes of a tune. Empty text gives the default beeps.
pub fn encode(text: &str) -> Result<[u8; LEN], String> {
    let mut out = [0u8; LEN];
    let text = text.trim();
    if text.is_empty() {
        return Ok([0xff; LEN]);
    }
    let [_, defaults, notes] = text.split(':').collect::<Vec<_>>()[..] else {
        return Err("A tune has three parts: name:d=4,o=5,b=120:notes".into());
    };
    let (mut length, mut octave, mut bpm) = (4u32, 6u32, 63u32);
    for setting in defaults.split(',').map(str::trim).filter(|s| !s.is_empty()) {
        let setting = setting.to_lowercase();
        let (key, value) = setting
            .split_once('=')
            .ok_or(format!("\"{setting}\" is not a setting"))?;
        let value: u32 = value
            .trim()
            .parse()
            .map_err(|_| format!("\"{setting}\" is not a number"))?;
        match key.trim() {
            "d" if [1, 2, 4, 8, 16, 32].contains(&value) => length = value,
            "o" if (3..=8).contains(&value) => octave = value,
            "b" if (25..=900).contains(&value) => bpm = value,
            _ => {
                return Err(format!(
                    "\"{setting}\" is not valid: d is 1 to 32, o is 3 to 8, b is 25 to 900"
                ));
            }
        }
    }
    out[..4].copy_from_slice(&[(bpm >> 8) as u8, bpm as u8, octave as u8, length as u8]);
    let mut at = 4;
    for note in notes.split(',').map(str::trim).filter(|n| !n.is_empty()) {
        let (freq, ms) = parse_note(&note.to_lowercase(), length, octave, bpm)?;
        let (mut left, pitch) = match freq {
            0.0 => (ms.round() as u32, 0),
            f => {
                let pitch = (1e6 / (f * 24.72) - 399.3 / 24.72).round();
                // D3 needs 259. The ESC plays it at its lowest pitch, 255: 28 cents high. So every note that `decode`
                // gives is a note that `encode` takes.
                if !(1.0..=259.0).contains(&pitch) {
                    return Err(format!("\"{note}\" is out of the range of the ESC: D3 to D7"));
                }
                let pitch = pitch.min(255.0);
                ((ms * f / 1000.0).round() as u32, pitch as u8)
            }
        };
        while left > 0 {
            if at + 2 > LEN {
                return Err(format!("The tune is too long: it ends before \"{note}\"."));
            }
            let n = left.min(chunk(pitch));
            out[at..at + 2].copy_from_slice(&[n as u8, pitch]);
            at += 2;
            left -= n;
        }
    }
    Ok(out)
}

/// The frequency in Hz (0 for a pause) and the length in ms of one RTTTL note.
fn parse_note(note: &str, length: u32, octave: u32, bpm: u32) -> Result<(f32, f32), String> {
    let bad = || format!("\"{note}\" is not a note");
    let digits = note.find(|c: char| !c.is_ascii_digit()).ok_or_else(bad)?;
    let length = match &note[..digits] {
        "" => length,
        d => d
            .parse()
            .ok()
            .filter(|d| [1, 2, 4, 8, 16, 32, 64].contains(d))
            .ok_or_else(bad)?,
    };
    let rest = &note[digits..];
    let (name, rest) = match [
        "c#", "d#", "f#", "g#", "a#", "h", "p", "c", "d", "e", "f", "g", "a", "b",
    ]
    .into_iter()
    .find_map(|n| Some((n, rest.strip_prefix(n)?)))
    {
        Some(("h", rest)) => ("b", rest),
        Some(found) => found,
        None => return Err(bad()),
    };
    let mut dots = 0;
    let mut note_octave = octave;
    for c in rest.chars() {
        match c {
            '.' => dots += 1,
            '3'..='8' => note_octave = c.to_digit(10).unwrap_or(octave),
            _ => return Err(bad()),
        }
    }
    let ms = 240_000.0 / bpm as f32 / length as f32 * [1.0, 1.5, 1.75, 1.875][dots.min(3)];
    if name == "p" {
        return Ok((0.0, ms));
    }
    let index = NOTES.iter().position(|n| *n == name).ok_or_else(bad)? as i32;
    let semitones = index + (note_octave as i32 - 4) * 12;
    let freq = (C4 * 2f32.powf(semitones as f32 / 12.0) * 10.0).round() / 10.0;
    Ok((freq, ms))
}

/// The RTTTL text of a tune, or empty text for the default beeps.
pub fn decode(data: &[u8]) -> String {
    if data.len() < 4 || data[0] == 0xff {
        return String::new();
    }
    // The tempo only sets how the text shows the note lengths: the ESC plays pulses. A tempo out of the RTTTL range
    // would give thousands of short notes.
    let bpm = match u16::from_be_bytes([data[0], data[1]]) {
        b @ 25..=900 => f32::from(b),
        _ => 120.0,
    };
    // An erased or empty header: these defaults make the text valid. The tune itself stays the same.
    let octave = if (3..=8).contains(&data[2]) { data[2] } else { 5 };
    let length = if [1, 2, 4, 8, 16, 32].contains(&data[3]) {
        data[3]
    } else {
        4
    };
    // (pitch, pulses or ms of pause), with the pulses of the firmware.
    let mut notes: Vec<(u8, u32)> = Vec::new();
    let (mut extra, mut last) = (0u32, None);
    for &[pair_pulses, pitch] in data[4..].as_chunks::<2>().0 {
        if pair_pulses == 0 && pitch == 0 {
            break;
        }
        if pair_pulses == 255 && pitch != 0 {
            extra += 255;
            continue;
        }
        let pulses = extra + u32::from(pair_pulses);
        extra = 0;
        let split = last == Some((pitch, chunk(pitch)));
        match notes.last_mut() {
            Some(n) if split => n.1 += pulses,
            _ => notes.push((pitch, pulses)),
        }
        last = Some((pitch, u32::from(pair_pulses)));
    }
    let whole = 240_000.0 / bpm;
    let mut text = String::new();
    for (pitch, pulses) in notes {
        // The length comes from the frequency of the note, not from the rounded pitch of the ESC.
        let (name, note_octave, ms) = match pitch {
            0 => ("p", octave, pulses as f32),
            p => {
                let semitones = (12.0 * (frequency(p) / C4).log2()).round() as i32;
                let freq = C4 * 2f32.powf(semitones as f32 / 12.0);
                let name = NOTES[semitones.rem_euclid(12) as usize];
                (
                    name,
                    (4 + semitones.div_euclid(12)) as u8,
                    pulses as f32 * 1000.0 / freq,
                )
            }
        };
        let mut left = (ms / whole * 64.0).round() / 64.0;
        while left >= 1.0 / 64.0 {
            let part = left.min(1.5);
            // part × len is 1 to 2: a plain note, or a dotted note from 1.5.
            let len = 2f32.powi(-part.log2().floor() as i32);
            let dotted = part * len >= 1.5;
            if len as u8 != length {
                text += &len.to_string();
            }
            text += name;
            if name != "p" && note_octave != octave {
                text += &note_octave.to_string();
            }
            if dotted {
                text.push('.');
            }
            text.push(',');
            left -= (if dotted { 1.5 } else { 1.0 }) / len;
        }
    }
    text.pop();
    format!("Tune:d={length},o={octave},b={bpm}:{text}")
}

/// The most pulses in one pair of `encode`: a note longer than that takes more pairs. The firmware plays a pair
/// in one delay and resets its watchdog only between pairs. The watchdog of the F051 chips can end after 1.3 s, so a
/// pair plays at most 500 ms. Not 255 either: the firmware adds a pair of 255 pulses to the next pair.
fn chunk(pitch: u8) -> u32 {
    match pitch {
        0 => 255,
        // Firmware time of a pair: pulses × (pitch × 247 + 4000) / 11000 ms.
        p => (MAX_PAIR_MS * 11_000 / (u32::from(p) * 247 + 4000)).min(254),
    }
}

const MAX_PAIR_MS: u32 = 500;

pub fn frequency(pitch: u8) -> f32 {
    1e6 / (24.72 * f32::from(pitch) + 399.3)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_tune_survives_the_round_trip() {
        let text = "Tune:d=4,o=5,b=160:8c6,8e6,8g6,p,c7,8a,8f#,16g.,2d";
        let bytes = encode(text).unwrap_or_else(|e| panic!("{e}"));
        assert_eq!(bytes[..4], [0, 160, 5, 4]);
        assert_eq!(decode(&bytes), text);
        assert_eq!(encode(&decode(&bytes)), Ok(bytes));
    }

    #[test]
    fn long_notes_split_into_pairs_that_the_watchdog_allows() {
        // A whole C7 at 63 bpm: about 7970 pulses.
        let bytes = encode("x:d=1,o=7,b=63:c").unwrap_or([0; LEN]);
        let pairs: Vec<_> = bytes[4..]
            .as_chunks::<2>()
            .0
            .iter()
            .take_while(|p| **p != [0, 0])
            .collect();
        assert!(pairs.len() > 30 && pairs.iter().all(|p| p[0] <= 254));
        assert_eq!(decode(&bytes), "Tune:d=1,o=7,b=63:c");
        // The lowest note, long: no pair plays longer than the watchdog allows.
        let bytes = encode("x:d=1,o=3,b=25:d#").unwrap_or([0; LEN]);
        let pairs = bytes[4..].as_chunks::<2>().0.iter().take_while(|p| **p != [0, 0]);
        let ms = pairs
            .map(|p| u32::from(p[0]) * (u32::from(p[1]) * 247 + 4000) / 11_000)
            .max();
        assert!(ms.is_some_and(|ms| ms <= MAX_PAIR_MS), "{ms:?} ms");
        assert_eq!(decode(&bytes), "Tune:d=1,o=3,b=25:d#");
    }

    #[test]
    fn firmware_continuation_pairs_are_one_note() {
        // A half F4 at 60 bpm, as the configurator writes its 698 pulses: (255, p), (255, p), (188, p).
        let p = 100;
        let mut bytes = [0u8; LEN];
        bytes[..10].copy_from_slice(&[0, 60, 5, 4, 255, p, 255, p, 188, p]);
        assert_eq!(decode(&bytes), "Tune:d=4,o=5,b=60:2f4");
    }

    #[test]
    fn a_saved_tune_file_loads_the_same_tunes() {
        let voices = ["a:d=4,o=5,b=120:c,\n e", "", "b:d=8,o=6,b=90:g"];
        let file = preset_file("Mine", &voices);
        let loaded = parse_presets(&file);
        assert_eq!(loaded.len(), 1);
        assert_eq!(loaded[0].0, "Mine");
        assert_eq!(loaded[0].1, ["a:d=4,o=5,b=120:c, e", "", "b:d=8,o=6,b=90:g"]);
        for (voice, saved) in voices.iter().zip(&loaded[0].1) {
            assert_eq!(encode(voice), encode(saved));
        }
        assert!(parse_presets("no preset\nc,e").is_empty());
    }

    #[test]
    fn empty_text_is_the_default_beeps() {
        assert_eq!(encode(" "), Ok([0xff; LEN]));
        assert_eq!(decode(&[0xff; LEN]), "");
        // All zero: no notes, so the ESC is silent at the start.
        let silent = decode(&[0; LEN]);
        assert_eq!(silent, "Tune:d=4,o=5,b=120:");
        assert!(encode(&silent).is_ok_and(|b| b[4..].iter().all(|x| *x == 0)));
    }

    #[test]
    fn odd_text_gives_an_error_and_no_panic() {
        for text in [
            "x:d=4:ä",
            "x:d=4:cä",
            "x:d=4:#",
            "x:d=4:c#ä",
            "::",
            "x:d=4:,,,",
            "x:d=4:8",
            "x:d=4:.",
            "x:d==4:c",
            "x:d=4:p.....",
            "ä:d=4:c",
            "x:D=4,O=5,B=120:C",
            "x:d=4,o=5,b=120:c\n,e",
        ] {
            let _ = encode(text);
        }
        assert!(encode("x:D=4,O=5,B=120:C,E").is_ok(), "upper case");
        assert!(encode("x:d=4,o=5,b=120:c,\n e , g").is_ok(), "line breaks and spaces");
    }

    #[test]
    fn huge_numbers_and_long_text_give_an_error() {
        for text in [
            "x:d=99999999999999999999:c",
            "x:b=4294967296:c",
            "x:d=4:99999999999999999999c",
            "x:d=4:c99999",
            "x:d=4:\u{200b}c",
            "x:d=4:c\u{0}",
        ] {
            assert!(encode(text).is_err(), "{text:?}");
        }
        let long = format!("x:d=32,o=5,b=900:{}", ["c"; 100_000].join(","));
        assert!(
            encode(&long).is_err_and(|e| e.len() < 100),
            "short error for a long tune"
        );
    }

    #[test]
    fn any_bytes_from_an_esc_decode_to_short_valid_text() {
        let mut seed = 0x2545_f491_4f6c_dd1du64;
        for _ in 0..20_000 {
            let mut bytes = [0u8; LEN];
            for b in &mut bytes {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                *b = seed as u8;
            }
            bytes[0] &= 0x7f;
            let text = decode(&bytes);
            assert!(text.len() < 8_000, "{} characters", text.len());
            // A tune can get too long: `encode` splits long notes in shorter pairs than other tools.
            if let Err(e) = encode(&text) {
                assert!(e.contains("too long"), "{e}: {text}");
            }
        }
    }

    #[test]
    fn bad_tunes_are_refused() {
        assert!(encode("no colons").is_err());
        assert!(encode("x:d=3:c").is_err());
        assert!(encode("x:o=5:c2").is_err(), "octave 2 is too low");
        assert!(encode("x:o=5:k").is_err());
        let long = format!("x:d=1,o=7,b=63:{}", ["c"; 20].join(","));
        assert!(encode(&long).is_err());
    }
}
