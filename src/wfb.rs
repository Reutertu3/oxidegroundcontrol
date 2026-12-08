//! OpenIPC video link: the receive side of WFB-ng (`wfb_rx`), without wfb-ng installed.
//!
//! A Wi-Fi adapter in monitor mode receives the frames. Each frame has a radiotap header, an IEEE 802.11 data
//! header with the channel ID in the MAC addresses, and one WFB-ng packet:
//! - session packet: FEC settings and the session key, sealed with `crypto_box` (camera key to ground key);
//! - data packet: one fragment of a Reed-Solomon block, ChaCha20-Poly1305 with an 8-byte nonce.
//!
//! Two ways get the frames:
//! - an RTL8812AU on USB through the driver of the app (`crate::rtl8812au`), on each system;
//! - on Linux, any adapter with a kernel driver that has monitor mode. Monitor mode and the raw socket need root:
//!   the app starts itself again through `pkexec` with `--wfb-rx` ([`forward`]). That process only sets up the
//!   adapter and sends the frames to the app on localhost.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use chacha20::ChaCha20Legacy;
use chacha20::cipher::{KeyIvInit, StreamCipher, StreamCipherSeek};
use crypto_box::aead::Aead;
use crypto_box::aead::generic_array::GenericArray;
use crypto_box::{PublicKey, SalsaBox, SecretKey};
use poly1305::Poly1305;
use poly1305::universal_hash::KeyInit;
use subtle::ConstantTimeEq;

/// Link ID of the wfb-ng link domain "default", which OpenIPC uses. The video is radio port 0.
pub const OPENIPC_CHANNEL: u32 = 7669206 << 8;
/// The MAVLink telemetry from the camera: radio port 0x10 of wfb-ng.
const OPENIPC_TELEMETRY: u32 = OPENIPC_CHANNEL | 0x10;
/// The `gs.key` that pairs with the `drone.key` of the OpenIPC firmware.
const OPENIPC_KEY: &[u8; 64] = include_bytes!("../assets/openipc_gs.key");

const IEEE80211_HEADER: usize = 24;
/// Blocks that wait for fragments, as `RX_RING_SIZE` of wfb-ng.
const RING: usize = 40;
const MAX_BLOCK: u64 = (1 << 55) - 1;
const PACKET_DATA: u8 = 1;
const PACKET_SESSION: u8 = 2;
const FEC_VDM_RS: u8 = 1;
/// The FEC fragment only closes a block.
const FEC_ONLY: u8 = 1;

/// The antenna signal (dBm) of a radiotap header: the fields before it are TSFT (8 bytes, aligned to 8), flags,
/// rate, channel (4 bytes, aligned to 2) and FHSS (2 bytes).
pub fn radiotap_signal(capture: &[u8]) -> Option<i8> {
    let word = |at: usize| Some(u32::from_le_bytes(capture.get(at..at + 4)?.try_into().ok()?));
    let present = word(4)?;
    if present & (1 << 5) == 0 {
        return None;
    }
    let mut at = 8;
    while word(at - 4)? & 1 << 31 != 0 {
        at += 4;
    }
    for (bit, size, align) in [(0, 8, 8), (1, 1, 1), (2, 1, 1), (3, 4, 2), (4, 2, 1)] {
        if present & (1 << bit) != 0 {
            at = at.next_multiple_of(align) + size;
        }
    }
    capture.get(at).map(|&s| s as i8)
}

/// The 802.11 frame in a monitor-mode capture, without the radiotap header and the FCS.
pub fn wifi_frame(capture: &[u8]) -> Option<&[u8]> {
    let len = u16::from_le_bytes([*capture.get(2)?, *capture.get(3)?]) as usize;
    let word = |at: usize| Some(u32::from_le_bytes(capture.get(at..at + 4)?.try_into().ok()?));
    let present = word(4)?;
    let mut fields = 8;
    while word(fields - 4)? & 1 << 31 != 0 {
        fields += 4;
    }
    let mut flags = 0;
    if present & 2 != 0 {
        // The TSFT field (8 bytes, aligned to 8) comes before the flags.
        let at = if present & 1 != 0 {
            fields.next_multiple_of(8) + 8
        } else {
            fields
        };
        flags = *capture.get(at)?;
    }
    if flags & 0x40 != 0 {
        return None; // bad FCS
    }
    let end = if flags & 0x10 != 0 {
        capture.len().checked_sub(4)?
    } else {
        capture.len()
    };
    capture.get(len..end)
}

#[derive(Default, Clone, Copy, Debug)]
pub struct Stats {
    /// Frames of this channel.
    pub frames: u64,
    /// WFB-ng frames of other channels (other link IDs and radio ports).
    pub other: u64,
    /// Session packets that the key did not open.
    pub bad_sessions: u64,
    /// Data fragments that FEC put back.
    pub recovered: u64,
    /// Data fragments that FEC could not put back.
    pub lost: u64,
    /// MAVLink packets of the telemetry channel, sent to the telemetry port.
    pub telemetry: u64,
    /// Frames of the telemetry channel (radio port 0x10).
    pub telemetry_frames: u64,
    /// The mean signal of the frames of the last second, in dBm, when the adapter gives it.
    pub signal: Option<i8>,
    /// The channel ID (link ID and radio port) of the last frame of another channel.
    pub last_other: u32,
}

/// Session packets, decryption and FEC of one channel (`Aggregator` of wfb-ng).
pub struct Aggregator {
    session_box: SalsaBox,
    channel: u32,
    epoch: u64,
    session: Option<Session>,
    pub stats: Stats,
}

struct Session {
    key: [u8; 32],
    fec: Fec,
    ring: VecDeque<Block>,
    last_block: Option<u64>,
}

struct Block {
    idx: u64,
    fragments: Vec<Option<Vec<u8>>>,
    /// The fragments before this one went out.
    sent: usize,
    count: usize,
}

impl Aggregator {
    /// `key` is a wfb-ng `gs.key`: the ground secret key, then the camera public key.
    pub fn new(key: &[u8], channel: u32) -> Option<Self> {
        let secret: [u8; 32] = key.get(..32)?.try_into().ok()?;
        let public: [u8; 32] = key.get(32..)?.try_into().ok()?;
        Some(Self {
            session_box: SalsaBox::new(&PublicKey::from(public), &SecretKey::from(secret)),
            channel,
            epoch: 0,
            session: None,
            stats: Stats::default(),
        })
    }

    pub fn has_session(&self) -> bool {
        self.session.is_some()
    }

    /// Takes an 802.11 frame and gives the UDP packets (RTP for the video) that it completes.
    pub fn push(&mut self, frame: &[u8], out: &mut dyn FnMut(&[u8])) {
        if frame.len() <= IEEE80211_HEADER || frame[10..12] != [0x57, 0x42] {
            return;
        }
        if frame[12..16] != self.channel.to_be_bytes() {
            self.stats.other += 1;
            self.stats.last_other = u32::from_be_bytes([frame[12], frame[13], frame[14], frame[15]]);
            return;
        }
        self.stats.frames += 1;
        let packet = &frame[IEEE80211_HEADER..];
        match packet[0] {
            PACKET_SESSION => self.session_packet(packet),
            PACKET_DATA => {
                if let Some(session) = &mut self.session {
                    session.data_packet(packet, &mut self.stats, out);
                }
            }
            _ => {}
        }
    }

    fn session_packet(&mut self, packet: &[u8]) {
        let Some(nonce) = packet.get(1..25) else { return };
        let Ok(data) = self.session_box.decrypt(GenericArray::from_slice(nonce), &packet[25..]) else {
            self.stats.bad_sessions += 1;
            return;
        };
        if data.len() < 47 {
            return;
        }
        let epoch = u64::from_be_bytes(data[0..8].try_into().unwrap_or_default());
        let channel = u32::from_be_bytes(data[8..12].try_into().unwrap_or_default());
        let (fec_type, k, n) = (data[12], data[13] as usize, data[14] as usize);
        if epoch < self.epoch || channel != self.channel || fec_type != FEC_VDM_RS || k < 1 || k > n {
            return;
        }
        let key: [u8; 32] = data[15..47].try_into().unwrap_or_default();
        if self.session.as_ref().is_none_or(|s| s.key != key) {
            self.epoch = epoch;
            self.session = Some(Session {
                key,
                fec: Fec::new(k, n),
                ring: VecDeque::with_capacity(RING),
                last_block: None,
            });
        }
    }
}

impl Session {
    fn data_packet(&mut self, packet: &[u8], stats: &mut Stats, out: &mut dyn FnMut(&[u8])) {
        let Some(plain) = open_data(&self.key, packet).filter(|p| p.len() >= 3) else {
            return;
        };
        let nonce = u64::from_be_bytes(packet[1..9].try_into().unwrap_or_default());
        let (idx, fragment) = (nonce >> 8, (nonce & 0xff) as usize);
        let (k, n) = (self.fec.k, self.fec.n);
        if idx > MAX_BLOCK || fragment >= n {
            return;
        }
        let Some(pos) = self.slot(idx, stats, out) else { return };
        let block = &mut self.ring[pos];
        if block.fragments[fragment].is_some() {
            return;
        }
        block.fragments[fragment] = Some(plain);
        block.count += 1;

        // The oldest block sends its fragments as soon as there is no gap before them.
        if pos == 0 {
            while block.sent < k
                && let Some(data) = &block.fragments[block.sent]
            {
                emit(data, out);
                block.sent += 1;
            }
            if block.sent == k {
                self.ring.pop_front();
                return;
            }
        }

        if block.sent < k && block.count == k {
            for _ in 0..pos {
                self.flush_front(stats, out);
            }
            let block = &mut self.ring[0];
            let missing = (block.sent..k).filter(|&f| block.fragments[f].is_none()).count();
            if missing > 0 {
                self.fec.recover(&mut block.fragments);
                stats.recovered += missing as u64;
            }
            for data in block.fragments[block.sent..k].iter().flatten() {
                emit(data, out);
            }
            self.ring.pop_front();
        }
    }

    /// The ring position of the block, with empty blocks for the ones skipped. `None`: the block went out.
    fn slot(&mut self, idx: u64, stats: &mut Stats, out: &mut dyn FnMut(&[u8])) -> Option<usize> {
        if let Some(pos) = self.ring.iter().position(|b| b.idx == idx) {
            return Some(pos);
        }
        if self.last_block.is_some_and(|last| idx <= last) {
            return None;
        }
        let new = self.last_block.map_or(1, |last| (idx - last).min(RING as u64)) as usize;
        self.last_block = Some(idx);
        for i in 0..new {
            if self.ring.len() == RING {
                self.flush_front(stats, out);
            }
            self.ring.push_back(Block {
                idx: idx - (new - 1 - i) as u64,
                fragments: vec![None; self.fec.n],
                sent: 0,
                count: 0,
            });
        }
        Some(self.ring.len() - 1)
    }

    /// Sends what the oldest block has and drops it.
    fn flush_front(&mut self, stats: &mut Stats, out: &mut dyn FnMut(&[u8])) {
        if let Some(block) = self.ring.pop_front() {
            for data in &block.fragments[block.sent..self.fec.k] {
                match data {
                    Some(data) => emit(data, out),
                    None => stats.lost += 1,
                }
            }
        }
    }
}

fn emit(data: &[u8], out: &mut dyn FnMut(&[u8])) {
    let size = u16::from_be_bytes([data[1], data[2]]) as usize;
    if data[0] & FEC_ONLY == 0
        && let Some(payload) = data.get(3..3 + size)
    {
        out(payload);
    }
}

/// `crypto_aead_chacha20poly1305_decrypt` of libsodium (the original construction, 8-byte nonce). The packet
/// header (type and nonce, 9 bytes) is the additional data.
fn open_data(key: &[u8; 32], packet: &[u8]) -> Option<Vec<u8>> {
    let (header, rest) = packet.split_at_checked(9)?;
    let (cipher, tag) = rest.split_at_checked(rest.len().checked_sub(16)?)?;
    let mut chacha = ChaCha20Legacy::new(key.into(), header[1..9].into());
    let mut mac_key = [0; 32];
    chacha.apply_keystream(&mut mac_key);
    let mut mac = Vec::with_capacity(header.len() + cipher.len() + 16);
    mac.extend_from_slice(header);
    mac.extend_from_slice(&(header.len() as u64).to_le_bytes());
    mac.extend_from_slice(cipher);
    mac.extend_from_slice(&(cipher.len() as u64).to_le_bytes());
    let expected = Poly1305::new(&mac_key.into()).compute_unpadded(&mac);
    if !bool::from(expected.as_slice().ct_eq(tag)) {
        return None;
    }
    chacha.seek(64);
    let mut plain = cipher.to_vec();
    chacha.apply_keystream(&mut plain);
    Some(plain)
}

/// GF(2^8) with the polynomial 0x11d, as zfex (Rizzo FEC).
const GF: ([u8; 510], [u8; 256]) = {
    let (mut exp, mut log) = ([0; 510], [0; 256]);
    let mut x: u16 = 1;
    let mut i = 0;
    while i < 255 {
        exp[i] = x as u8;
        exp[i + 255] = x as u8;
        log[x as usize] = i as u8;
        x <<= 1;
        if x & 0x100 != 0 {
            x ^= 0x11d;
        }
        i += 1;
    }
    (exp, log)
};

fn mul(a: u8, b: u8) -> u8 {
    if a == 0 || b == 0 {
        0
    } else {
        GF.0[GF.1[a as usize] as usize + GF.1[b as usize] as usize]
    }
}

fn inverse(a: u8) -> u8 {
    GF.0[255 - GF.1[a as usize] as usize]
}

/// Inverse of a k × k matrix (Gauss-Jordan). `None` if it is singular.
fn invert(matrix: &[u8], k: usize) -> Option<Vec<u8>> {
    let mut a = matrix.to_vec();
    let mut inv: Vec<u8> = (0..k * k).map(|i| u8::from(i / k == i % k)).collect();
    for col in 0..k {
        let pivot = (col..k).find(|&r| a[r * k + col] != 0)?;
        for c in 0..k {
            a.swap(pivot * k + c, col * k + c);
            inv.swap(pivot * k + c, col * k + c);
        }
        let scale = inverse(a[col * k + col]);
        for c in 0..k {
            a[col * k + c] = mul(a[col * k + c], scale);
            inv[col * k + c] = mul(inv[col * k + c], scale);
        }
        for r in (0..k).filter(|&r| r != col) {
            let f = a[r * k + col];
            for c in 0..k {
                a[r * k + c] ^= mul(f, a[col * k + c]);
                inv[r * k + c] ^= mul(f, inv[col * k + c]);
            }
        }
    }
    Some(inv)
}

/// Systematic Reed-Solomon code on a Vandermonde matrix, as `fec_new` of zfex: k data and n - k FEC fragments.
struct Fec {
    k: usize,
    n: usize,
    /// n × k: the identity, then the rows of the FEC fragments.
    matrix: Vec<u8>,
}

impl Fec {
    fn new(k: usize, n: usize) -> Self {
        // Row 0 is the point 0, row r the point alpha^(r - 1).
        let vandermonde = |r: usize, c: usize| {
            if r == 0 {
                u8::from(c == 0)
            } else {
                GF.0[((r - 1) * c) % 255]
            }
        };
        let top: Vec<u8> = (0..k * k).map(|i| vandermonde(i / k, i % k)).collect();
        let top_inv = invert(&top, k).unwrap_or_default();
        let mut matrix: Vec<u8> = (0..k * k).map(|i| u8::from(i / k == i % k)).collect();
        for r in k..n {
            for c in 0..k {
                matrix.push((0..k).fold(0, |acc, i| acc ^ mul(vandermonde(r, i), top_inv[i * k + c])));
            }
        }
        Self { k, n, matrix }
    }

    /// Fills the missing data fragments (0..k) from any k fragments. Short fragments count as zero-padded.
    fn recover(&self, fragments: &mut [Option<Vec<u8>>]) {
        let k = self.k;
        let size = fragments.iter().flatten().map(Vec::len).max().unwrap_or(0);
        let mut spare = (k..self.n).filter(|&j| fragments[j].is_some());
        let rows: Option<Vec<usize>> = (0..k)
            .map(|i| if fragments[i].is_some() { Some(i) } else { spare.next() })
            .collect();
        let Some(rows) = rows else { return };
        let m: Vec<u8> = rows
            .iter()
            .flat_map(|&r| self.matrix[r * k..(r + 1) * k].iter().copied())
            .collect();
        let Some(inv) = invert(&m, k) else { return };
        let recovered: Vec<(usize, Vec<u8>)> = (0..k)
            .filter(|&i| fragments[i].is_none())
            .map(|i| {
                let mut data = vec![0; size];
                for (col, &r) in rows.iter().enumerate() {
                    let c = inv[i * k + col];
                    if let Some(src) = &fragments[r] {
                        for (d, &s) in data.iter_mut().zip(src) {
                            *d ^= mul(c, s);
                        }
                    }
                }
                (i, data)
            })
            .collect();
        for (i, data) in recovered {
            fragments[i] = Some(data);
        }
    }
}

#[cfg(target_os = "linux")]
pub use linux::{forward, install_usb_rule, request_usb_rule, usb_rule_installed};

const POLL: Duration = Duration::from_millis(200);

/// Gives the received frames of up to [`POLL`] to its argument.
type Frames = Box<dyn FnMut(&mut dyn FnMut(&[u8], Option<i8>)) -> Result<(), String>>;

/// The adapters for the OpenIPC link: `(id, label)`.
pub fn adapters() -> Vec<(String, String)> {
    #[allow(unused_mut)]
    let mut list = crate::rtl8812au::adapters();
    #[cfg(target_os = "linux")]
    list.extend(linux::adapters());
    list
}

/// Receives the OpenIPC video until `stop`. `rtp` gets each RTP packet, `status` what the link waits for.
pub fn receive(
    config: &crate::video::Config,
    stop: &AtomicBool,
    status: &dyn Fn(Option<String>, Stats),
    rtp: &mut dyn FnMut(&[u8]),
) -> Result<(), String> {
    if config.interface.is_empty() {
        return Err("Select the Wi-Fi adapter of the OpenIPC link in Settings, Video.".into());
    }
    let path = config.key.trim();
    let key = if path.is_empty() {
        OPENIPC_KEY.to_vec()
    } else {
        std::fs::read(path).map_err(|e| format!("{path}: {e}"))?
    };
    let bad_key = "The key file must be a gs.key of wfb-ng (64 bytes).";
    let mut aggregator = Aggregator::new(&key, OPENIPC_CHANNEL).ok_or(bad_key)?;
    let mut telemetry = Aggregator::new(&key, OPENIPC_TELEMETRY).ok_or(bad_key)?;
    // The telemetry goes to a MAVLink link of the app, by default "UDP port 14550" of Connections.
    let telemetry_out = (config.telemetry_port != 0)
        .then(|| {
            let socket = std::net::UdpSocket::bind(("127.0.0.1", 0)).ok()?;
            socket.connect(("127.0.0.1", config.telemetry_port)).ok()?;
            Some(socket)
        })
        .flatten();
    let mut sent = 0;

    let mut poll: Frames = if config.interface.starts_with(crate::rtl8812au::PREFIX) {
        status(
            Some(format!("Starting the adapter on {}", config.interface)),
            aggregator.stats,
        );
        let channel = u8::try_from(config.channel).map_err(|_| format!("No channel {}.", config.channel))?;
        let mut adapter = crate::rtl8812au::Receiver::open(&config.interface, channel, config.wide)?;
        log::info!("{} open on channel {channel}", config.interface);
        Box::new(move |frame| adapter.poll(POLL, frame))
    } else {
        capture(config)?
    };

    let mut report = Instant::now();
    let (mut signal_sum, mut signal_count) = (0i64, 0i64);
    // For the log: the first session, and the first session that the key did not open.
    let (mut had_session, mut told_bad_key) = (false, false);
    let waiting = format!("No OpenIPC frames on {}, channel {}", config.interface, config.channel);
    status(Some(waiting.clone()), aggregator.stats);
    while !stop.load(Ordering::Relaxed) {
        poll(&mut |frame, signal| {
            if let Some(s) = signal
                && frame.get(12..15) == Some(&OPENIPC_CHANNEL.to_be_bytes()[..3])
            {
                signal_sum += i64::from(s);
                signal_count += 1;
            }
            if frame.get(12..16) == Some(&OPENIPC_TELEMETRY.to_be_bytes()) {
                telemetry.push(frame, &mut |mavlink| {
                    // msposd (the default router of OpenIPC) sends MSP on the same port.
                    if !matches!(mavlink.first(), Some(0xfd | 0xfe)) {
                        return;
                    }
                    if let Some(socket) = &telemetry_out {
                        // Nothing listens: the app gets the packets when the link opens.
                        let _ = socket.send(mavlink);
                        sent += 1;
                    }
                });
            } else {
                aggregator.push(frame, rtp);
            }
        })?;
        if report.elapsed() >= Duration::from_secs(1) {
            report = Instant::now();
            aggregator.stats.signal = (signal_count > 0).then(|| (signal_sum / signal_count) as i8);
            if aggregator.has_session() != had_session {
                had_session = aggregator.has_session();
                log::info!("OpenIPC session {}", if had_session { "opened" } else { "closed" });
            }
            if aggregator.stats.bad_sessions > 0 && !told_bad_key {
                told_bad_key = true;
                log::warn!("OpenIPC: the key does not open the session of the camera");
            }
            (signal_sum, signal_count) = (0, 0);
            let s = Stats {
                telemetry: sent,
                telemetry_frames: telemetry.stats.frames,
                ..aggregator.stats
            };
            status(
                if aggregator.has_session() {
                    None
                } else if s.bad_sessions > 0 {
                    Some(
                        "The key does not open the session of the camera. Select the gs.key that pairs with the \
                         drone.key of the camera."
                            .into(),
                    )
                } else if s.frames > 0 {
                    Some("OpenIPC frames received. Waiting for the session key.".into())
                } else {
                    Some(waiting.clone())
                },
                s,
            );
        }
    }
    Ok(())
}

#[cfg(target_os = "linux")]
use linux::capture;

#[cfg(not(target_os = "linux"))]
fn capture(_config: &crate::video::Config) -> Result<Frames, String> {
    Err("On this system, the OpenIPC link needs an RTL8812AU adapter on USB.".into())
}

#[cfg(target_os = "linux")]
mod linux {
    use std::ffi::CString;
    use std::fs::File;
    use std::io::Read;
    use std::net::UdpSocket;
    use std::os::fd::FromRawFd;
    use std::process::{Child, Command, Stdio};
    use std::time::{Duration, Instant};

    use super::{Frames, IEEE80211_HEADER, POLL, radiotap_signal, wifi_frame};
    use crate::video::Config;

    /// The Wi-Fi interfaces: `(name, "name (kernel driver)")`.
    pub fn adapters() -> Vec<(String, String)> {
        let Ok(dir) = std::fs::read_dir("/sys/class/net") else {
            return Vec::new();
        };
        let mut list: Vec<(String, String)> = dir
            .flatten()
            .filter(|e| e.path().join("phy80211").exists())
            .map(|e| {
                let driver = std::fs::read_link(e.path().join("device/driver"))
                    .ok()
                    .and_then(|p| Some(p.file_name()?.to_string_lossy().into_owned()))
                    .unwrap_or_default();
                let name = e.file_name().to_string_lossy().into_owned();
                (name.clone(), format!("{name} ({driver})"))
            })
            .collect();
        list.sort();
        list
    }

    /// Starts the root helper for a kernel interface and gives a poll of its frames.
    pub fn capture(config: &Config) -> Result<Frames, String> {
        let socket = UdpSocket::bind(("127.0.0.1", 0)).map_err(|e| e.to_string())?;
        socket.set_read_timeout(Some(POLL)).map_err(|e| e.to_string())?;
        receive_buffer(&socket, 8 << 20);
        let port = socket.local_addr().map_err(|e| e.to_string())?.port();
        let process = Command::new("pkexec")
            .arg(exe()?)
            .arg("--wfb-rx")
            .args([
                config.interface.as_str(),
                &config.channel.to_string(),
                if config.wide { "HT40+" } else { "HT20" },
                &port.to_string(),
            ])
            .stdin(Stdio::piped())
            .stdout(Stdio::null())
            .stderr(Stdio::piped())
            .spawn()
            .map_err(|e| format!("pkexec: {e}. The OpenIPC link needs polkit to set the adapter to monitor mode."))?;
        let mut helper = Helper(process);
        let mut buf = vec![0; 8192];
        let mut check = Instant::now();
        Ok(Box::new(move |frame| {
            match socket.recv(&mut buf) {
                // The helper puts the signal before the frame; i8::MIN: none.
                Ok(n) if n > 1 => frame(&buf[1..n], Some(buf[0] as i8).filter(|&s| s != i8::MIN)),
                Ok(_) => {}
                Err(e) if matches!(e.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut) => {}
                Err(e) => return Err(e.to_string()),
            }
            if check.elapsed() >= Duration::from_secs(1) {
                check = Instant::now();
                helper.check()?;
            }
            Ok(())
        }))
    }

    /// A larger receive buffer holds the frames of a short stop of the receiver (the default holds about 0.2 s).
    /// The kernel limits it to `net.core.rmem_max`.
    fn receive_buffer(socket: &UdpSocket, bytes: libc::c_int) {
        use std::os::fd::AsRawFd;
        // SAFETY: the descriptor is open for the life of `socket`; the value is a c_int of the given size.
        unsafe {
            libc::setsockopt(
                socket.as_raw_fd(),
                libc::SOL_SOCKET,
                libc::SO_RCVBUF,
                (&raw const bytes).cast(),
                std::mem::size_of::<libc::c_int>() as libc::socklen_t,
            );
        }
    }

    /// In an AppImage, the executable is in a FUSE mount that root cannot open.
    fn exe() -> Result<std::path::PathBuf, String> {
        match std::env::var_os("APPIMAGE") {
            Some(path) => Ok(path.into()),
            None => std::env::current_exe().map_err(|e| e.to_string()),
        }
    }

    /// True when the current udev rule of the built-in RTL8812AU driver is installed.
    pub fn usb_rule_installed() -> bool {
        std::fs::read_to_string(crate::rtl8812au::UDEV_RULE_PATH).is_ok_and(|r| r == crate::rtl8812au::udev_rule())
    }

    /// Installs the udev rule through `pkexec` (`--install-usb-rule`). Blocks until the password dialog closes.
    pub fn request_usb_rule() -> Result<(), String> {
        let output = Command::new("pkexec")
            .arg(exe()?)
            .arg("--install-usb-rule")
            .output()
            .map_err(|e| format!("pkexec: {e}"))?;
        match output.status.code() {
            Some(0) => Ok(()),
            Some(126 | 127) => Err("The authentication was not done. The USB access is not changed.".into()),
            _ => Err(String::from_utf8_lossy(&output.stderr).trim().to_owned()),
        }
    }

    /// `oxide-gcs --install-usb-rule`, as root: writes the udev rule and applies it to the connected adapters.
    pub fn install_usb_rule() -> Result<(), String> {
        let path = crate::rtl8812au::UDEV_RULE_PATH;
        std::fs::write(path, crate::rtl8812au::udev_rule()).map_err(|e| format!("{path}: {e}"))?;
        run("udevadm", &["control", "--reload"])?;
        run("udevadm", &["trigger", "--subsystem-match=usb", "--action=change"])
    }

    /// The helper runs as root, so it cannot be killed: it stops when its standard input closes.
    struct Helper(Child);

    impl Helper {
        fn check(&mut self) -> Result<(), String> {
            let Ok(Some(code)) = self.0.try_wait() else {
                return Ok(());
            };
            let mut text = String::new();
            if let Some(mut err) = self.0.stderr.take() {
                let _ = err.read_to_string(&mut text);
            }
            Err(match code.code() {
                Some(126 | 127) => "The OpenIPC link needs administrator rights to set the adapter to monitor mode. \
                                    The authentication was not done."
                    .into(),
                _ => format!("OpenIPC receiver stopped: {}", text.trim()),
            })
        }
    }

    impl Drop for Helper {
        fn drop(&mut self) {
            drop(self.0.stdin.take());
            let _ = self.0.wait();
        }
    }

    /// `oxide-gcs --wfb-rx INTERFACE CHANNEL HT20|HT40+ PORT`, as root: sets the adapter to monitor mode and sends
    /// each WFB-ng frame (802.11 header and packet) to UDP `PORT` on localhost. Stops when standard input closes.
    pub fn forward(args: &[String]) -> Result<(), String> {
        let [interface, channel, width, port] = args else {
            return Err("usage: oxide-gcs --wfb-rx INTERFACE CHANNEL HT20|HT40+ PORT".into());
        };
        let port: u16 = port.parse().map_err(|_| format!("not a port: {port}"))?;
        // NetworkManager would set the adapter back to managed mode.
        let _ = run("nmcli", &["device", "set", interface, "managed", "no"]);
        // rtw88_8812au stops to receive when an adapter in monitor mode is set up again: change only what differs.
        let info = Command::new("iw")
            .args(["dev", interface, "info"])
            .output()
            .map_err(|e| format!("iw: {e}"))?;
        let info = String::from_utf8_lossy(&info.stdout);
        if !info.contains("type monitor") {
            run("ip", &["link", "set", interface, "down"])?;
            run("iw", &["dev", interface, "set", "monitor", "otherbss"])
                .or_else(|_| run("iw", &["dev", interface, "set", "type", "monitor"]))?;
        }
        run("ip", &["link", "set", interface, "up"])?;
        let mhz = if width == "HT20" { "20" } else { "40" };
        if !info.contains(&format!("channel {channel} ")) || !info.contains(&format!("width: {mhz} MHz")) {
            run("iw", &["dev", interface, "set", "channel", channel, width])?;
        }

        let mut capture = monitor_socket(interface)?;
        let out = UdpSocket::bind(("127.0.0.1", 0)).map_err(|e| e.to_string())?;
        out.connect(("127.0.0.1", port)).map_err(|e| e.to_string())?;
        std::thread::spawn(|| {
            let _ = std::io::copy(&mut std::io::stdin(), &mut std::io::sink());
            std::process::exit(0);
        });
        let mut buf = vec![0; 8192];
        let mut packet = Vec::with_capacity(8192);
        loop {
            let n = capture.read(&mut buf).map_err(|e| format!("{interface}: {e}"))?;
            let Some(frame) = wifi_frame(&buf[..n]) else { continue };
            // Data frames (0x08) or RTS frames (0xb4, wfb-ng option -f rts) from a WFB-ng address.
            if frame.len() <= IEEE80211_HEADER || !matches!(frame[0], 0x08 | 0xb4) || frame[10..12] != [0x57, 0x42] {
                continue;
            }
            packet.clear();
            packet.push(radiotap_signal(&buf[..n]).unwrap_or(i8::MIN) as u8);
            packet.extend_from_slice(frame);
            if let Err(e) = out.send(&packet)
                && e.kind() == std::io::ErrorKind::ConnectionRefused
            {
                return Ok(());
            }
        }
    }

    fn run(cmd: &str, args: &[&str]) -> Result<(), String> {
        let output = Command::new(cmd)
            .args(args)
            .output()
            .map_err(|e| format!("{cmd}: {e}"))?;
        if output.status.success() {
            Ok(())
        } else {
            Err(format!(
                "{cmd} {}: {}",
                args.join(" "),
                String::from_utf8_lossy(&output.stderr).trim()
            ))
        }
    }

    fn monitor_socket(interface: &str) -> Result<File, String> {
        let error = |what: &str| format!("{interface}: {what}: {}", std::io::Error::last_os_error());
        let name = CString::new(interface).map_err(|_| format!("not an interface name: {interface}"))?;
        let protocol = (libc::ETH_P_ALL as u16).to_be();
        // SAFETY: `name` is a valid C string; the socket descriptor goes into a `File` at once, which owns it.
        unsafe {
            let index = libc::if_nametoindex(name.as_ptr());
            if index == 0 {
                return Err(error("no such interface"));
            }
            let fd = libc::socket(libc::AF_PACKET, libc::SOCK_RAW, protocol as i32);
            if fd < 0 {
                return Err(error("raw socket"));
            }
            let file = File::from_raw_fd(fd);
            let mut addr: libc::sockaddr_ll = std::mem::zeroed();
            addr.sll_family = libc::AF_PACKET as u16;
            addr.sll_protocol = protocol;
            addr.sll_ifindex = index as i32;
            if libc::bind(
                fd,
                (&raw const addr).cast(),
                std::mem::size_of::<libc::sockaddr_ll>() as libc::socklen_t,
            ) != 0
            {
                return Err(error("bind"));
            }
            Ok(file)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Frames from a reference transmitter (libsodium and the zfex of wfb-ng, same layout as wfb-ng `tx`): one
    /// session packet (k = 4, n = 6), then two blocks of four data and two FEC fragments. Payload p has
    /// 5 + 3p bytes with the values p * 16 + i.
    fn frames() -> Vec<Vec<u8>> {
        include_str!("testdata/wfb_frames.hex")
            .lines()
            .map(|l| {
                (0..l.len())
                    .step_by(2)
                    .map(|i| u8::from_str_radix(&l[i..i + 2], 16).unwrap())
                    .collect()
            })
            .collect()
    }

    fn expected(p: usize) -> Vec<u8> {
        (0..5 + 3 * p).map(|i| (p * 16 + i) as u8).collect()
    }

    fn receive(frames: impl Iterator<Item = Vec<u8>>) -> (Vec<Vec<u8>>, Stats) {
        let key = include_bytes!("testdata/wfb_key.bin");
        let mut agg = Aggregator::new(key, OPENIPC_CHANNEL).unwrap();
        let mut out = Vec::new();
        for f in frames {
            agg.push(&f, &mut |p| out.push(p.to_vec()));
        }
        (out, agg.stats)
    }

    #[test]
    fn all_fragments() {
        let (out, stats) = receive(frames().into_iter());
        assert_eq!(out, (0..8).map(expected).collect::<Vec<_>>());
        assert_eq!(stats.recovered, 0);
    }

    #[test]
    fn fec_recovers_lost_fragments() {
        // Frame 0 is the session; block 0 is frames 1..=6, block 1 frames 7..=12.
        let lost = [2, 3, 7, 10];
        let (out, stats) = receive(
            frames()
                .into_iter()
                .enumerate()
                .filter(|(i, _)| !lost.contains(i))
                .map(|(_, f)| f),
        );
        assert_eq!(out, (0..8).map(expected).collect::<Vec<_>>());
        assert_eq!(stats.recovered, 4);
    }

    #[test]
    fn too_many_lost_fragments_skip_the_gap() {
        let lost = [1, 2, 3];
        let (out, _) = receive(
            frames()
                .into_iter()
                .enumerate()
                .filter(|(i, _)| !lost.contains(i))
                .map(|(_, f)| f),
        );
        // Block 0 keeps only payload 3 and goes out when block 1 is complete.
        assert_eq!(out, [3, 4, 5, 6, 7].map(expected));
    }

    #[test]
    fn wrong_key_opens_nothing() {
        let mut agg = Aggregator::new(OPENIPC_KEY, OPENIPC_CHANNEL).unwrap();
        let mut n = 0;
        for f in frames() {
            agg.push(&f, &mut |_| n += 1);
        }
        assert_eq!((n, agg.stats.bad_sessions, agg.has_session()), (0, 1, false));
    }

    #[test]
    fn other_channel_is_ignored() {
        let mut agg = Aggregator::new(include_bytes!("testdata/wfb_key.bin"), OPENIPC_CHANNEL + 16).unwrap();
        for f in frames() {
            agg.push(&f, &mut |_| panic!("no packet expected"));
        }
        assert_eq!(agg.stats.frames, 0);
    }

    #[test]
    fn radiotap_header_and_fcs_are_removed() {
        // Present: TSFT and flags; flags 0x10 (FCS at the end).
        let mut capture = vec![0, 0, 17, 0, 0x03, 0, 0, 0];
        capture.extend_from_slice(&[0; 8]); // TSFT
        capture.push(0x10);
        capture.extend_from_slice(&[0x08, 1, 2, 3]);
        capture.extend_from_slice(&[0xaa; 4]); // FCS
        assert_eq!(wifi_frame(&capture), Some(&[0x08, 1, 2, 3][..]));
        let bad_fcs = capture.len() - 9;
        capture[bad_fcs] = 0x50;
        assert_eq!(wifi_frame(&capture), None);
    }

    #[test]
    fn radiotap_signal_after_tsft_flags_rate_and_channel() {
        let mut capture = vec![0, 0, 26, 0, 0x2f, 0, 0, 0];
        capture.extend_from_slice(&[0; 8]); // TSFT
        capture.extend_from_slice(&[0x10, 0x0c]); // flags, rate
        capture.extend_from_slice(&[0x85, 0x16, 0x40, 0x01]); // channel
        capture.push(-58i8 as u8);
        assert_eq!(radiotap_signal(&capture), Some(-58));
        capture[4] = 0x0f;
        assert_eq!(radiotap_signal(&capture), None);
    }

    #[test]
    fn radiotap_with_extended_present_words() {
        // Two present words, flags without TSFT: the flags byte is right after the words.
        let mut capture = vec![0, 0, 13, 0, 0x02, 0, 0, 0x80, 0, 0, 0, 0, 0x00];
        capture.extend_from_slice(&[0x08, 9]);
        assert_eq!(wifi_frame(&capture), Some(&[0x08, 9][..]));
    }

    /// Receives the camera for 30 s, as the app does. `OXIDE_WFB=ADAPTER:CHANNEL`, the adapter as in Settings.
    /// - USB driver: `OXIDE_WFB=usb:3-2.4.1:161 cargo test wfb::tests::receive_on_hardware -- --ignored --nocapture`
    /// - Kernel driver: a polkit password dialog opens. The helper is the built program, given as APPIMAGE (the test
    ///   program has no `--wfb-rx`): `cargo build && APPIMAGE=$PWD/target/debug/oxide-gcs OXIDE_WFB=wlan1:161
    ///   cargo test wfb::tests::receive_on_hardware -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn receive_on_hardware() {
        use std::sync::atomic::{AtomicBool, Ordering};

        let spec = std::env::var("OXIDE_WFB").unwrap_or_else(|_| "wlan1:161".into());
        let (interface, channel) = spec.rsplit_once(':').expect("OXIDE_WFB=ADAPTER:CHANNEL");
        let config = crate::video::Config {
            link: crate::video::Link::OpenIpc,
            interface: interface.into(),
            channel: channel.parse().expect("channel"),
            ..Default::default()
        };
        let stop = AtomicBool::new(false);
        let (mut packets, mut units, mut codec) = (0, 0, None);
        let mut depacketizer = crate::rtp::Depacketizer::default();
        std::thread::scope(|s| {
            s.spawn(|| {
                std::thread::sleep(std::time::Duration::from_secs(30));
                stop.store(true, Ordering::Relaxed);
            });
            let result = super::receive(
                &config,
                &stop,
                &|status, stats| eprintln!("status: {status:?} {stats:?}"),
                &mut |p| {
                    packets += 1;
                    if let Some((c, _)) = depacketizer.push(p) {
                        units += 1;
                        codec = Some(c);
                    }
                },
            );
            eprintln!("result: {result:?}");
        });
        eprintln!("{packets} RTP packets, {units} access units, codec {codec:?}");
        assert!(units > 0);
    }
}
