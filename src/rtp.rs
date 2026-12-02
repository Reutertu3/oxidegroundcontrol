//! RTP payload format for H.264 (RFC 6184): single NAL unit, STAP-A and FU-A packets.

const START_CODE: [u8; 4] = [0, 0, 0, 1];

/// Collects RTP packets into Annex B access units for the decoder.
#[derive(Default)]
pub struct H264Depacketizer {
    frame: Vec<u8>,
    fragment: Option<Vec<u8>>,
    next_seq: Option<u16>,
}

impl H264Depacketizer {
    /// Returns an access unit when a packet with the marker bit completes it.
    pub fn push(&mut self, packet: &[u8]) -> Option<Vec<u8>> {
        let payload = payload(packet)?;
        let seq = u16::from_be_bytes([packet[2], packet[3]]);
        if self.next_seq.is_some_and(|next| next != seq) {
            self.fragment = None;
        }
        self.next_seq = Some(seq.wrapping_add(1));

        if let Some((&head, rest)) = payload.split_first() {
            match head & 0x1f {
                1..=23 => self.nal(payload),
                24 => {
                    let mut rest = rest;
                    while let [a, b, tail @ ..] = rest {
                        let size = u16::from_be_bytes([*a, *b]) as usize;
                        let Some(nal) = tail.get(..size) else { break };
                        self.nal(nal);
                        rest = &tail[size..];
                    }
                }
                28 => {
                    if let Some((&fu, data)) = rest.split_first() {
                        if fu & 0x80 != 0 {
                            self.fragment = Some(vec![(head & 0xe0) | (fu & 0x1f)]);
                        }
                        if let Some(fragment) = &mut self.fragment {
                            fragment.extend_from_slice(data);
                        }
                        if fu & 0x40 != 0
                            && let Some(nal) = self.fragment.take()
                        {
                            self.nal(&nal);
                        }
                    }
                }
                _ => {}
            }
        }
        let marker = packet[1] & 0x80 != 0;
        (marker && !self.frame.is_empty()).then(|| std::mem::take(&mut self.frame))
    }

    fn nal(&mut self, nal: &[u8]) {
        self.frame.extend_from_slice(&START_CODE);
        self.frame.extend_from_slice(nal);
    }
}

fn payload(packet: &[u8]) -> Option<&[u8]> {
    let first = *packet.first()?;
    if packet.len() < 12 || first >> 6 != 2 {
        return None;
    }
    let mut start = 12 + 4 * (first & 0x0f) as usize;
    if first & 0x10 != 0 {
        let words = packet.get(start + 2..start + 4)?;
        start += 4 + 4 * u16::from_be_bytes([words[0], words[1]]) as usize;
    }
    let mut end = packet.len();
    if first & 0x20 != 0 {
        end = end.checked_sub(*packet.last()? as usize)?;
    }
    packet.get(start..end)
}

#[cfg(test)]
mod tests {
    use super::*;
    use openh264::decoder::Decoder;
    use openh264::encoder::Encoder;
    use openh264::formats::{RgbSliceU8, YUVBuffer, YUVSource};

    fn rtp(seq: u16, marker: bool, payload: &[u8]) -> Vec<u8> {
        let mut p = vec![0x80, if marker { 0xe0 } else { 0x60 }];
        p.extend_from_slice(&seq.to_be_bytes());
        p.extend_from_slice(&[0; 8]);
        p.extend_from_slice(payload);
        p
    }

    fn nals(annex_b: &[u8]) -> Vec<&[u8]> {
        let starts: Vec<usize> = (0..annex_b.len().saturating_sub(2))
            .filter(|&i| annex_b[i..i + 3] == [0, 0, 1])
            .collect();
        starts
            .iter()
            .enumerate()
            .map(|(n, &s)| {
                let mut end = starts.get(n + 1).copied().unwrap_or(annex_b.len());
                if end < annex_b.len() && annex_b[end - 1] == 0 {
                    end -= 1;
                }
                &annex_b[s + 3..end]
            })
            .collect()
    }

    /// Encodes one picture, sends the parameter sets as STAP-A and the slices as FU-A, and decodes the result.
    #[test]
    fn encoded_picture_survives_packetization() {
        let (w, h) = (64, 48);
        let rgb: Vec<u8> = (0..w * h * 3).map(|i| (i % 251) as u8).collect();
        let yuv = YUVBuffer::from_rgb8_source(RgbSliceU8::new(&rgb, (w, h)));
        let stream = Encoder::new().unwrap().encode(&yuv).unwrap().to_vec();

        let (params, slices): (Vec<&[u8]>, Vec<&[u8]>) = nals(&stream).into_iter().partition(|n| n[0] & 0x1f >= 7);
        let mut packets = Vec::new();
        let mut stap = vec![24];
        for p in params {
            stap.extend_from_slice(&(p.len() as u16).to_be_bytes());
            stap.extend_from_slice(p);
        }
        packets.push(stap);
        for slice in slices {
            let chunks: Vec<&[u8]> = slice[1..].chunks(40).collect();
            for (i, chunk) in chunks.iter().enumerate() {
                let start = if i == 0 { 0x80 } else { 0 };
                let end = if i + 1 == chunks.len() { 0x40 } else { 0 };
                let mut fu = vec![(slice[0] & 0xe0) | 28, start | end | (slice[0] & 0x1f)];
                fu.extend_from_slice(chunk);
                packets.push(fu);
            }
        }
        assert!(packets.len() > 3, "the slice must be fragmented");

        let mut depacketizer = H264Depacketizer::default();
        let last = packets.len() - 1;
        let units: Vec<Vec<u8>> = packets
            .iter()
            .enumerate()
            .filter_map(|(i, p)| depacketizer.push(&rtp(i as u16, i == last, p)))
            .collect();
        assert_eq!(units.len(), 1);

        let mut decoder = Decoder::new().unwrap();
        let picture = decoder.decode(&units[0]).unwrap().expect("a picture");
        assert_eq!(picture.dimensions(), (w, h));
    }

    #[test]
    fn lost_fragment_drops_the_nal() {
        let mut d = H264Depacketizer::default();
        d.push(&rtp(1, false, &[0x7c, 0x85, 1, 2]));
        d.push(&rtp(3, true, &[0x7c, 0x45, 3, 4]));
        assert!(d.frame.is_empty());
    }

    #[test]
    fn header_extension_and_padding_are_skipped() {
        let mut p = vec![0xb1, 0x80, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0];
        p.extend_from_slice(&[0, 0, 0, 0]); // one CSRC
        p.extend_from_slice(&[0xbe, 0xde, 0, 1, 9, 9, 9, 9]); // extension of one word
        p.extend_from_slice(&[0x65, 7]); // NAL
        p.extend_from_slice(&[0, 2]); // padding
        assert_eq!(payload(&p), Some(&[0x65, 7][..]));
    }
}
