//! Preview of ESC startup tunes on the speakers of the computer. The sound comes from the tune bytes, as the ESC
//! plays them: one square-wave voice for each ESC. On Linux, cpal uses PulseAudio when a server is available
//! (PulseAudio itself or pipewire-pulse), else ALSA (with the pipewire-alsa or pulse plugins, or the hardware).

use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use cpal::{FromSample, SampleFormat, SizedSample};

/// The level of one voice. Four voices together stay below full scale.
const VOLUME: f32 = 0.12;

/// The tune that plays. Drop it to stop the sound.
pub struct Playing {
    _stream: cpal::Stream,
    end: std::time::Instant,
}

impl Playing {
    /// The time until the tune ends, zero after its end.
    pub fn left(&self) -> std::time::Duration {
        self.end.saturating_duration_since(std::time::Instant::now())
    }
}

/// Plays the tunes (128-byte blocks) together. A block with the default beeps is silent.
pub fn play(tunes: &[impl AsRef<[u8]>]) -> Result<Playing, String> {
    let device = cpal::default_host()
        .default_output_device()
        .ok_or("No sound output found.")?;
    let config = device.default_output_config().map_err(|e| e.to_string())?;
    let rate = config.sample_rate() as f32;
    let channels = usize::from(config.channels());
    let samples = render(tunes, rate);
    let end = std::time::Instant::now() + std::time::Duration::from_secs_f32(samples.len() as f32 / rate + 0.3);
    let stream = match config.sample_format() {
        SampleFormat::F32 => stream::<f32>(&device, &config.into(), channels, samples),
        SampleFormat::I16 => stream::<i16>(&device, &config.into(), channels, samples),
        SampleFormat::I32 => stream::<i32>(&device, &config.into(), channels, samples),
        SampleFormat::U16 => stream::<u16>(&device, &config.into(), channels, samples),
        f => {
            return Err(format!(
                "The sound output uses {f}, which the preview does not support."
            ));
        }
    }?;
    stream.play().map_err(|e| e.to_string())?;
    Ok(Playing { _stream: stream, end })
}

fn stream<T: SizedSample + FromSample<f32>>(
    device: &cpal::Device,
    config: &cpal::StreamConfig,
    channels: usize,
    samples: Vec<f32>,
) -> Result<cpal::Stream, String> {
    let mut at = 0;
    device
        .build_output_stream(
            *config,
            move |out: &mut [T], _| {
                for frame in out.chunks_mut(channels) {
                    let v = T::from_sample(samples.get(at).copied().unwrap_or(0.0));
                    frame.fill(v);
                    at += 1;
                }
            },
            |e| log::warn!("Tune preview: {e}"),
            None,
        )
        .map_err(|e| e.to_string())
}

/// The mono samples of all tunes at `rate` Hz.
fn render(tunes: &[impl AsRef<[u8]>], rate: f32) -> Vec<f32> {
    let mut mix: Vec<f32> = Vec::new();
    for tune in tunes {
        let mut t = 0usize;
        for (freq, secs) in notes(tune.as_ref()) {
            let n = (secs * rate) as usize;
            if mix.len() < t + n {
                mix.resize(t + n, 0.0);
            }
            if freq > 0.0 {
                // A short fade at both ends of the note: no clicks between notes.
                let fade = (0.003 * rate) as usize;
                for (i, s) in mix[t..t + n].iter_mut().enumerate() {
                    let phase = (i as f32 * freq / rate).fract();
                    let edge = (i.min(n - i) as f32 / fade.max(1) as f32).min(1.0);
                    *s += if phase < 0.5 { VOLUME } else { -VOLUME } * edge;
                }
            }
            t += n;
        }
    }
    // One-pole low-pass: the motor bells do not give the hard edges of a square wave.
    let k = 1.0 - (-2.0 * std::f32::consts::PI * 4000.0 / rate).exp();
    let mut y = 0.0;
    for s in &mut mix {
        y += k * (*s - y);
        *s = y.clamp(-1.0, 1.0);
    }
    mix
}

/// (frequency in Hz or 0 for a pause, length in s) of the tune bytes, as the firmware reads them.
fn notes(tune: &[u8]) -> Vec<(f32, f32)> {
    let mut out = Vec::new();
    if tune.first().is_none_or(|b| *b == 0xff) {
        return out;
    }
    let mut extra = 0u32;
    for &[pulses, pitch] in tune.get(4..).unwrap_or_default().as_chunks::<2>().0 {
        match (pulses, pitch) {
            (0, 0) => break,
            (255, p) if p != 0 => extra += 255,
            (n, 0) => {
                out.push((0.0, (extra + u32::from(n)) as f32 / 1000.0));
                extra = 0;
            }
            (n, p) => {
                // AM32 sounds.c: the pitch period and the note length, in integers as the firmware has them. A note
                // plays 10/11 of its pulses × period: 9 % shorter than the RTTTL length. Pauses are exact.
                let period = u32::from(p) * 247 + 4000;
                let ms = (extra + u32::from(n)) * period / 11_000;
                out.push(((10_000_000 / period) as f32, ms as f32 / 1000.0));
                extra = 0;
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn notes_have_the_pitch_and_length_of_the_text() {
        let bytes = crate::tune::encode("x:d=16,o=5,b=60:a,p").unwrap_or([0; crate::tune::LEN]);
        let notes = notes(&bytes);
        assert_eq!(notes.len(), 2);
        let (f, s) = notes[0];
        assert!(
            (f - 880.0).abs() < 10.0 && (s - 0.25 * 10.0 / 11.0).abs() < 0.01,
            "{f} Hz {s} s"
        );
        assert_eq!(notes[1], (0.0, 0.25));
        assert!(super::notes(&[0xff; crate::tune::LEN]).is_empty(), "default beeps");
        // Continuation pairs, as the configurator writes them, and a pause after them.
        let mut bytes = [0u8; crate::tune::LEN];
        bytes[4..12].copy_from_slice(&[255, 100, 188, 100, 255, 0, 10, 100]);
        let n = super::notes(&bytes);
        assert_eq!(n.len(), 3);
        assert_eq!(n[0], (348.0, 1.155), "443 pulses");
        assert_eq!(n[1], (0.0, 0.255));
        assert_eq!(n[2], (348.0, 0.026), "no extra pulses after the pause");
    }

    #[test]
    fn voices_mix_without_clipping() {
        let bytes = crate::tune::encode("x:d=4,o=5,b=120:c,e,g").unwrap_or([0; crate::tune::LEN]);
        let mix = render(&[bytes; 4], 48_000.0);
        assert!((mix.len() as f32 / 48_000.0 - 1.5 * 10.0 / 11.0).abs() < 0.05);
        assert!(mix.iter().all(|s| s.abs() < 1.0));
    }

    #[test]
    fn presets_fit_the_esc_and_their_voices_end_together() {
        let presets = crate::tune::presets();
        assert!(presets.len() >= 10);
        for (name, voices) in presets {
            assert!(!voices.is_empty(), "{name}");
            let lengths: Vec<f32> = voices
                .iter()
                .map(|v| match crate::tune::encode(v) {
                    Ok(b) => notes(&b).iter().map(|n| n.1).sum(),
                    Err(e) => panic!("{name}: {e}"),
                })
                .collect();
            let (min, max) = lengths
                .iter()
                .fold((f32::MAX, 0f32), |(a, b), l| (a.min(*l), b.max(*l)));
            assert!(max - min < 0.06, "{name}: voices end at {lengths:?} s");
        }
    }

    /// Listen to all presets: `cargo test plays_all_presets -- --ignored --nocapture`.
    #[test]
    #[ignore = "plays sound"]
    fn plays_all_presets() {
        for (name, voices) in crate::tune::presets() {
            println!("{name}");
            let tunes: Vec<_> = voices.iter().filter_map(|v| crate::tune::encode(v).ok()).collect();
            let secs = render(&tunes, 1000.0).len() as u64;
            let playing = play(&tunes).unwrap_or_else(|e| panic!("{e}"));
            std::thread::sleep(std::time::Duration::from_millis(secs + 700));
            drop(playing);
        }
    }
}
