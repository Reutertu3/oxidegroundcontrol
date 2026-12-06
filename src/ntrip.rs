//! NTRIP client: RTCM3 corrections from a caster, forwarded to the vehicles as GPS_RTCM_DATA.

use std::collections::{BTreeMap, VecDeque};
use std::io::{ErrorKind, Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use base64::Engine;
use eframe::egui;
use mavlink::dialects::ardupilotmega::{GPS_RTCM_DATA_DATA, MavMessage};
use serde::{Deserialize, Serialize};

/// A caster with its credentials, saved under a name.
#[derive(Clone, PartialEq, Serialize, Deserialize)]
pub struct Profile {
    pub name: String,
    pub config: Config,
}

/// Saves `config` as `name`, in place of a profile with the same name.
pub fn save_profile(profiles: &mut Vec<Profile>, name: &str, config: &Config) {
    let profile = Profile {
        name: name.trim().to_string(),
        config: config.clone(),
    };
    match profiles.iter_mut().find(|p| p.name == profile.name) {
        Some(p) => *p = profile,
        None => profiles.push(profile),
    }
}

const GGA_INTERVAL: Duration = Duration::from_secs(5);
const DATA_TIMEOUT: Duration = Duration::from_secs(30);
const RETRY_DELAY: Duration = Duration::from_secs(3);
const FRAGMENT: usize = 180;

#[derive(Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Config {
    pub host: String,
    pub port: u16,
    pub mountpoint: String,
    pub user: String,
    pub password: String,
    /// RTCM message types to forward, separated by commas. Empty forwards all.
    pub whitelist: String,
    /// Sends the vehicle position as NMEA GGA, which casters with virtual reference stations need.
    pub send_gga: bool,
    /// The caster wants TLS (NTRIP over HTTPS, often port 443).
    pub tls: bool,
    /// Latitude and longitude for GGA while no vehicle has a position. Corrections of a virtual reference station
    /// are good for some kilometres around it.
    pub fallback: Option<(f64, f64)>,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            host: String::new(),
            port: 2101,
            mountpoint: String::new(),
            user: String::new(),
            password: String::new(),
            whitelist: String::new(),
            send_gga: true,
            tls: false,
            fallback: None,
        }
    }
}

impl Config {
    pub fn allowed(&self) -> Vec<u16> {
        self.whitelist
            .split(',')
            .filter_map(|t| t.trim().parse().ok())
            .collect()
    }

    /// Forwards only `types`, or all types when `types` is empty.
    pub fn set_allowed(&mut self, types: &std::collections::BTreeSet<u16>) {
        self.whitelist = types.iter().map(u16::to_string).collect::<Vec<_>>().join(", ");
    }
}

/// The RTCM types that most casters send and that the GPS of a vehicle uses for RTK.
pub const COMMON_TYPES: [u16; 17] = [
    1004, 1005, 1006, 1012, 1074, 1077, 1084, 1087, 1094, 1097, 1124, 1127, 1230, 1008, 1033, 1019, 1020,
];

/// What an RTCM 3 message carries, and true when the GPS of a vehicle uses it for RTK.
pub fn describe(kind: u16) -> (String, bool) {
    let system = |t: u16| match t / 10 {
        107 => "GPS",
        108 => "GLONASS",
        109 => "Galileo",
        110 => "SBAS",
        111 => "QZSS",
        112 => "BeiDou",
        _ => "",
    };
    let (text, used) = match kind {
        1001..=1004 => (
            "GPS observations, older format. The GPS can use them when the caster sends no MSM",
            true,
        ),
        1005 => ("Position of the reference station", true),
        1006 => ("Position of the reference station, with the antenna height", true),
        1007 | 1008 => ("Antenna type of the reference station", false),
        1009..=1012 => ("GLONASS observations, older format", true),
        1013 => ("System parameters of the caster", false),
        1014..=1017 => (
            "Network RTK (MAC) corrections. Most GPS modules of vehicles do not use them",
            false,
        ),
        1019 => ("GPS orbit data. The GPS gets it from the satellites", false),
        1020 => ("GLONASS orbit data. The GPS gets it from the satellites", false),
        1021..=1027 => ("Coordinate transformation, for surveying software", false),
        1029 => ("Text message", false),
        1030 | 1031 => ("Network residuals, for network RTK", false),
        1032 => ("Position of the physical reference station near a virtual one", false),
        1033 => ("Receiver and antenna type of the reference station", false),
        1034 | 1035 => (
            "Area correction parameters (FKP). Most GPS modules of vehicles do not use them",
            false,
        ),
        1037..=1039 => ("GLONASS network RTK corrections", false),
        1042 => ("BeiDou orbit data. The GPS gets it from the satellites", false),
        1044 => ("QZSS orbit data. The GPS gets it from the satellites", false),
        1045 | 1046 => ("Galileo orbit data. The GPS gets it from the satellites", false),
        1230 => ("GLONASS code-phase biases. RTK with GLONASS needs them", true),
        4072 => ("u-blox moving base data, not for a caster", false),
        t @ 1071..=1127 if !system(t).is_empty() => {
            let level = match t % 10 {
                1 => "MSM1: code only",
                2 => "MSM2: carrier phase only",
                3 => "MSM3: code and carrier phase",
                4 => "MSM4: code, carrier phase and signal strength",
                5 => "MSM5: as MSM4, with Doppler",
                6 => "MSM6: as MSM4, with high resolution",
                7 => "MSM7: as MSM5, with high resolution",
                _ => "unknown MSM",
            };
            let used = (4..=7).contains(&(t % 10)) && t / 10 != 110;
            return (format!("{} observations, {level}", system(t)), used);
        }
        _ => ("Not known to Oxide", false),
    };
    (text.to_string(), used)
}

#[derive(Clone, PartialEq, Default)]
pub enum State {
    #[default]
    Connecting,
    Connected,
    /// The client connects again after the delay.
    Retrying(String),
    /// The client stopped: the settings must change first.
    Stopped(String),
}

#[derive(Default)]
pub struct Status {
    pub state: State,
    pub bytes: u64,
    /// The arrivals of the last `RATE_WINDOW`: (time, bytes).
    recent: VecDeque<(Instant, u64)>,
    /// Forwarded messages by RTCM type.
    pub messages: BTreeMap<u16, u32>,
    /// Frames over 720 bytes, which GPS_RTCM_DATA cannot carry.
    pub dropped: u32,
    /// The first data of this connection.
    pub first_rx: Option<Instant>,
    pub last_rx: Option<Instant>,
    /// The reference station (1005, 1006): for a virtual reference station, the virtual one.
    pub station: Option<(f64, f64)>,
    /// The physical station near a virtual reference station (1032).
    pub physical: Option<(f64, f64)>,
    /// The satellites of the reference station, by GNSS, from the last observation message of each.
    pub sky: BTreeMap<&'static str, (Instant, Vec<crate::vehicle::Satellite>)>,
}

/// The data rate is the mean over this time. Casters send in bursts, about one each second.
const RATE_WINDOW: Duration = Duration::from_secs(5);

/// Satellites older than this are out of view.
const SKY_TIMEOUT: Duration = Duration::from_secs(10);

impl Status {
    /// Counts `n` bytes that arrived at `now`.
    pub fn received(&mut self, n: usize, now: Instant) {
        self.bytes += n as u64;
        self.first_rx.get_or_insert(now);
        self.last_rx = Some(now);
        self.recent.push_back((now, n as u64));
        while self
            .recent
            .front()
            .is_some_and(|(t, _)| now.duration_since(*t) > RATE_WINDOW)
        {
            self.recent.pop_front();
        }
    }

    /// Bytes per second over the last `RATE_WINDOW`, at `now`.
    pub fn rate(&self, now: Instant) -> f64 {
        let bytes: u64 = self
            .recent
            .iter()
            .filter(|(t, _)| now.saturating_duration_since(*t) <= RATE_WINDOW)
            .map(|(_, n)| n)
            .sum();
        bytes as f64 / RATE_WINDOW.as_secs_f64()
    }

    /// The satellites of the reference station that the caster sent in the last seconds.
    pub fn satellites(&self) -> Vec<crate::vehicle::Satellite> {
        self.sky
            .values()
            .filter(|(at, _)| at.elapsed() < SKY_TIMEOUT)
            .flat_map(|(_, s)| s.iter().copied())
            .collect()
    }

    fn observe(&mut self, frame: &[u8]) {
        match crate::rtcm::decode(frame) {
            Some(crate::rtcm::Decoded::Station { physical: false, at }) => self.station = Some(at),
            Some(crate::rtcm::Decoded::Station { physical: true, at }) => self.physical = Some(at),
            Some(crate::rtcm::Decoded::Sky { system, satellites }) => {
                self.sky.insert(system, (Instant::now(), satellites));
            }
            None => {}
        }
    }
}

/// A running client. Dropping it disconnects.
pub struct Ntrip {
    stop: Arc<AtomicBool>,
    pub status: Arc<Mutex<Status>>,
    position: Arc<Mutex<Option<(f64, f64, f32)>>>,
}

impl Drop for Ntrip {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

enum Error {
    Retry(String),
    Stop(String),
}

impl From<std::io::Error> for Error {
    fn from(e: std::io::Error) -> Self {
        Error::Retry(e.to_string())
    }
}

impl Ntrip {
    /// `sink` receives each complete RTCM3 frame that passes the whitelist.
    pub fn start(config: Config, sink: impl Fn(Vec<u8>) + Send + 'static, ctx: egui::Context) -> Self {
        let client = Self {
            stop: Arc::default(),
            status: Arc::default(),
            position: Arc::default(),
        };
        let (stop, status, position) = (client.stop.clone(), client.status.clone(), client.position.clone());
        std::thread::spawn(move || {
            while !stop.load(Ordering::Relaxed) {
                status.lock().unwrap().state = State::Connecting;
                ctx.request_repaint_after(crate::FRAME);
                let result = session(&config, &sink, &stop, &status, &position, &ctx);
                let state = match result {
                    Ok(()) => return,
                    Err(Error::Retry(why)) => State::Retrying(why),
                    Err(Error::Stop(why)) => State::Stopped(why),
                };
                let stopped = matches!(state, State::Stopped(_));
                status.lock().unwrap().state = state;
                ctx.request_repaint_after(crate::FRAME);
                if stopped {
                    return;
                }
                let until = Instant::now() + RETRY_DELAY;
                while Instant::now() < until && !stop.load(Ordering::Relaxed) {
                    std::thread::sleep(Duration::from_millis(100));
                }
            }
        });
        client
    }

    /// The position for GGA: latitude and longitude in degrees, altitude above mean sea level in metres.
    pub fn set_position(&self, position: Option<(f64, f64, f32)>) {
        *self.position.lock().unwrap() = position;
    }

    /// The position that goes to the caster as GGA.
    pub fn position(&self) -> Option<(f64, f64)> {
        self.position.lock().unwrap().map(|(lat, lon, _)| (lat, lon))
    }
}

fn session(
    config: &Config,
    sink: &impl Fn(Vec<u8>),
    stop: &AtomicBool,
    status: &Mutex<Status>,
    position: &Mutex<Option<(f64, f64, f32)>>,
    ctx: &egui::Context,
) -> Result<(), Error> {
    let (mut stream, reply) = open(config, stop)?;
    let (mut pending, mut dechunk) = match reply {
        Reply::Data { data, chunked } => (data, chunked.then(Dechunk::default)),
        Reply::SourceTable(table) => {
            let names: Vec<String> = mountpoints(&table).into_iter().map(|m| m.name).collect();
            return Err(Error::Stop(format!(
                "Mountpoint not found. The caster has: {}",
                names.join(", ")
            )));
        }
    };
    let allowed = config.allowed();
    let mut framer = Framer::default();
    let mut last_gga: Option<Instant> = None;
    let mut last_rx = Instant::now();
    let mut buf = vec![0; 4096];
    status.lock().unwrap().state = State::Connected;

    while !stop.load(Ordering::Relaxed) {
        if config.send_gga
            && last_gga.is_none_or(|t| t.elapsed() >= GGA_INTERVAL)
            && let Some((lat, lon, alt)) = *position.lock().unwrap()
        {
            stream.write_all(gga(lat, lon, alt, SystemTime::now()).as_bytes())?;
            last_gga = Some(Instant::now());
        }
        // Data that came with the reply header is handled before the next read can fail.
        if pending.is_empty() {
            let n = match stream.read(&mut buf) {
                Ok(0) => return Err(Error::Retry("The caster closed the connection".into())),
                Ok(n) => n,
                Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => 0,
                Err(e) => return Err(e.into()),
            };
            pending.extend_from_slice(&buf[..n]);
        }
        if pending.is_empty() {
            if last_rx.elapsed() > DATA_TIMEOUT {
                return Err(Error::Retry("No data from the caster for 30 s".into()));
            }
            continue;
        }
        last_rx = Instant::now();
        let frames = match &mut dechunk {
            Some(d) => framer.push(&d.push(&pending)?),
            None => framer.push(&pending),
        };
        let mut s = status.lock().unwrap();
        s.received(pending.len(), last_rx);
        pending.clear();
        for frame in frames {
            // Also the types that the filter keeps from the vehicle.
            s.observe(&frame);
            let kind = message_type(&frame);
            if frame.len() > 4 * FRAGMENT {
                s.dropped += 1;
            } else if allowed.is_empty() || allowed.contains(&kind) {
                *s.messages.entry(kind).or_default() += 1;
                sink(frame);
            }
        }
        drop(s);
        ctx.request_repaint_after(crate::FRAME);
    }
    Ok(())
}

trait Stream: Read + Write + Send {}
impl<T: Read + Write + Send> Stream for T {}

fn connect(config: &Config) -> Result<Box<dyn Stream>, Error> {
    let host = config.host.trim();
    let address = (host, config.port)
        .to_socket_addrs()?
        .next()
        .ok_or_else(|| Error::Retry("The host name has no address".into()))?;
    let tcp = TcpStream::connect_timeout(&address, Duration::from_secs(10))?;
    tcp.set_read_timeout(Some(Duration::from_secs(1)))?;
    tcp.set_write_timeout(Some(Duration::from_secs(5)))?;
    if !config.tls {
        return Ok(Box::new(tcp));
    }
    use rustls_platform_verifier::ConfigVerifierExt;
    let tls = rustls::ClientConfig::with_platform_verifier().map_err(|e| Error::Stop(format!("TLS: {e}")))?;
    let name = rustls::pki_types::ServerName::try_from(host.to_string())
        .map_err(|_| Error::Stop("The host name is not valid for TLS".into()))?;
    let session = rustls::ClientConnection::new(Arc::new(tls), name).map_err(|e| Error::Stop(format!("TLS: {e}")))?;
    Ok(Box::new(rustls::StreamOwned::new(session, tcp)))
}

/// Connects and sends an NTRIP 2.0 request. A caster that does not answer it gets an NTRIP 1.0 request on a new
/// connection.
fn open(config: &Config, stop: &AtomicBool) -> Result<(Box<dyn Stream>, Reply), Error> {
    let attempt = |v2: bool| -> Result<(Box<dyn Stream>, Reply), Error> {
        let mut stream = connect(config)?;
        stream.write_all(request(config, v2).as_bytes())?;
        let reply = read_header(&mut *stream, stop)?;
        Ok((stream, reply))
    };
    match attempt(true) {
        Err(Error::Retry(_)) if !stop.load(Ordering::Relaxed) => attempt(false),
        result => result,
    }
}

/// An NTRIP 2.0 request (HTTP/1.1), or an NTRIP 1.0 request, which old casters need.
fn request(config: &Config, v2: bool) -> String {
    let auth = if config.user.is_empty() {
        String::new()
    } else {
        let token = base64::engine::general_purpose::STANDARD.encode(format!("{}:{}", config.user, config.password));
        format!("Authorization: Basic {token}\r\n")
    };
    let version = if v2 {
        format!(
            "HTTP/1.1\r\nHost: {}:{}\r\nNtrip-Version: Ntrip/2.0",
            config.host.trim(),
            config.port
        )
    } else {
        "HTTP/1.0".into()
    };
    format!(
        "GET /{} {version}\r\nUser-Agent: NTRIP OxideGroundControl/{}\r\nAccept: */*\r\n{auth}Connection: close\r\n\r\n",
        config.mountpoint.trim().trim_start_matches('/'),
        env!("CARGO_PKG_VERSION"),
    )
}

enum Reply {
    /// The data that came with the reply header. NTRIP 2.0 casters can send it in chunks (HTTP/1.1).
    Data {
        data: Vec<u8>,
        chunked: bool,
    },
    SourceTable(String),
}

/// Reads the reply up to the start of the data, or the full source table.
fn read_header(stream: &mut dyn Stream, stop: &AtomicBool) -> Result<Reply, Error> {
    let started = Instant::now();
    let mut reply = Vec::new();
    let mut buf = [0; 1024];
    loop {
        if let Some(end) = header_end(&reply) {
            let header = String::from_utf8_lossy(&reply[..end]).into_owned();
            let mut rest = reply.split_off(end);
            let (status_line, _) = header.split_once("\r\n").unwrap_or((&header, ""));
            let chunked = header.to_ascii_lowercase().contains("transfer-encoding: chunked");
            if status_line.starts_with("ICY 200") || (status_line.contains(" 200") && !is_source_table(&header)) {
                return Ok(Reply::Data { data: rest, chunked });
            }
            if is_source_table(&header) {
                // The table ends with ENDSOURCETABLE; it is short, so read until it arrives or the caster closes.
                while !String::from_utf8_lossy(&rest).contains("ENDSOURCETABLE") && started.elapsed().as_secs() < 10 {
                    match stream.read(&mut buf) {
                        Ok(0) => break,
                        Ok(n) => rest.extend_from_slice(&buf[..n]),
                        Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {}
                        Err(e) => return Err(e.into()),
                    }
                }
                if chunked {
                    rest = Dechunk::default().push(&rest)?;
                }
                return Ok(Reply::SourceTable(String::from_utf8_lossy(&rest).into_owned()));
            }
            if status_line.contains(" 401") {
                return Err(Error::Stop(
                    "The caster did not accept the user name or password".into(),
                ));
            }
            return Err(Error::Retry(format!("The caster replied: {}", status_line.trim())));
        }
        if reply.len() > 16 * 1024 || started.elapsed() > Duration::from_secs(10) || stop.load(Ordering::Relaxed) {
            return Err(Error::Retry("The caster sent no valid reply".into()));
        }
        match stream.read(&mut buf) {
            Ok(0) => return Err(Error::Retry("The caster closed the connection".into())),
            Ok(n) => reply.extend_from_slice(&buf[..n]),
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {}
            Err(e) => return Err(e.into()),
        }
    }
}

/// End of the reply header. An NTRIP 1.0 "ICY 200 OK" line can come without the empty line after it.
fn header_end(reply: &[u8]) -> Option<usize> {
    if let Some(i) = reply.windows(4).position(|w| w == b"\r\n\r\n") {
        return Some(i + 4);
    }
    let first_line = reply.windows(2).position(|w| w == b"\r\n")? + 2;
    (reply.starts_with(b"ICY 200") && reply.len() > first_line).then_some(first_line)
}

/// Removes the chunk sizes of HTTP/1.1 chunked transfer encoding from a byte stream.
#[derive(Default)]
struct Dechunk {
    buf: Vec<u8>,
    /// Bytes of the current chunk that did not arrive yet.
    left: usize,
    /// The line end after a chunk did not arrive yet.
    line_end: bool,
}

impl Dechunk {
    fn push(&mut self, data: &[u8]) -> Result<Vec<u8>, Error> {
        self.buf.extend_from_slice(data);
        let mut out = Vec::new();
        loop {
            if self.left > 0 {
                let n = self.left.min(self.buf.len());
                out.extend(self.buf.drain(..n));
                self.left -= n;
                if self.left > 0 {
                    break;
                }
                self.line_end = true;
            }
            if self.line_end {
                if self.buf.len() < 2 {
                    break;
                }
                self.buf.drain(..2);
                self.line_end = false;
            }
            let Some(end) = self.buf.windows(2).position(|w| w == b"\r\n") else {
                if self.buf.len() > 64 {
                    return Err(Error::Retry("The caster sent a bad chunk size".into()));
                }
                break;
            };
            let line = String::from_utf8_lossy(&self.buf[..end]).into_owned();
            let size = line.split(';').next().unwrap_or_default().trim();
            self.left =
                usize::from_str_radix(size, 16).map_err(|_| Error::Retry("The caster sent a bad chunk size".into()))?;
            self.buf.drain(..end + 2);
            // The last chunk (size 0) ends the data. The caster then closes the connection.
            if self.left == 0 {
                self.buf.clear();
                break;
            }
        }
        Ok(out)
    }
}

fn is_source_table(header: &str) -> bool {
    header.starts_with("SOURCETABLE") || header.to_ascii_lowercase().contains("gnss/sourcetable")
}

/// A mountpoint from an STR line of a source table.
#[derive(Clone, Debug, PartialEq)]
pub struct Mount {
    pub name: String,
    /// For example "RTCM 3" or "RTCM 3.2".
    pub format: String,
    /// For example "GPS+GLO+GAL".
    pub systems: String,
    /// The caster needs the position of the receiver (NMEA GGA).
    pub nmea: bool,
    /// The corrections come from a network of stations, not from one station.
    pub network: bool,
    /// The approximate position in the source table. For a network, often its centre.
    pub at: Option<(f64, f64)>,
}

impl Mount {
    /// A short explanation in plain words, from the name and the STR fields.
    pub fn description(&self) -> String {
        let name = self.name.to_ascii_uppercase();
        let kind = if !self.format.contains("RTCM 3") {
            "Not usable: this application sends only RTCM 3 to the vehicle."
        } else if name.contains("VRS") {
            "Virtual reference station: the caster makes corrections for your position. Needs GGA."
        } else if name.contains("MAC") {
            "Master-auxiliary corrections from a network of stations."
        } else if name.contains("FKP") {
            "Area correction parameters (FKP). Few receivers use them; prefer VRS or MAC."
        } else if self.network {
            "Corrections from a network of stations."
        } else {
            "Corrections from one reference station. Accuracy drops with the distance to it."
        };
        let gga = if self.nmea && !kind.contains("GGA") {
            " Needs GGA."
        } else {
            ""
        };
        format!("{kind}{gga} {}, {}", self.format, self.systems.replace('+', ", "))
    }
}

/// The STR lines of a source table.
pub fn mountpoints(table: &str) -> Vec<Mount> {
    table
        .lines()
        .filter_map(|l| {
            let f: Vec<&str> = l.strip_prefix("STR;")?.split(';').collect();
            let field = |i: usize| f.get(i).map_or("", |v| v.trim());
            Some(Mount {
                name: field(0).to_string(),
                format: field(2).to_string(),
                systems: field(5).to_string(),
                nmea: field(10) == "1",
                network: field(11) == "1",
                at: match (field(8).parse::<f64>(), field(9).parse::<f64>()) {
                    (Ok(lat), Ok(lon)) if (lat, lon) != (0.0, 0.0) => Some((lat, lon)),
                    _ => None,
                },
            })
        })
        .filter(|m| !m.name.is_empty())
        .collect()
}

/// Asks the caster for its source table. Blocks for at most some seconds.
pub fn fetch_mounts(config: &Config) -> Result<Vec<Mount>, String> {
    let config = Config {
        mountpoint: String::new(),
        ..config.clone()
    };
    let text = |e: Error| match e {
        Error::Retry(why) | Error::Stop(why) => why,
    };
    match open(&config, &AtomicBool::new(false)).map_err(text)?.1 {
        Reply::SourceTable(table) => Ok(mountpoints(&table)),
        Reply::Data { .. } => Err("The caster sent data, not a list of mountpoints".into()),
    }
}

/// Cuts a byte stream into RTCM3 frames with a correct CRC-24Q. Other bytes are skipped.
#[derive(Default)]
pub struct Framer {
    buf: Vec<u8>,
}

impl Framer {
    pub fn push(&mut self, data: &[u8]) -> Vec<Vec<u8>> {
        self.buf.extend_from_slice(data);
        let mut frames = Vec::new();
        loop {
            match self.buf.iter().position(|&b| b == 0xd3) {
                Some(i) => drop(self.buf.drain(..i)),
                None => {
                    self.buf.clear();
                    break;
                }
            }
            if self.buf.len() < 3 {
                break;
            }
            let len = (((self.buf[1] & 0x03) as usize) << 8) | self.buf[2] as usize;
            let total = 3 + len + 3;
            if self.buf[1] & 0xfc != 0 {
                self.buf.drain(..1);
                continue;
            }
            if self.buf.len() < total {
                break;
            }
            let crc = u32::from_be_bytes([0, self.buf[total - 3], self.buf[total - 2], self.buf[total - 1]]);
            if crc24q(&self.buf[..total - 3]) == crc {
                frames.push(self.buf.drain(..total).collect());
            } else {
                self.buf.drain(..1);
            }
        }
        frames
    }
}

pub fn crc24q(data: &[u8]) -> u32 {
    let mut crc = 0u32;
    for &b in data {
        crc ^= (b as u32) << 16;
        for _ in 0..8 {
            crc <<= 1;
            if crc & 0x0100_0000 != 0 {
                crc ^= 0x0186_4cfb;
            }
        }
    }
    crc & 0x00ff_ffff
}

/// The 12-bit message number at the start of the payload.
pub fn message_type(frame: &[u8]) -> u16 {
    match frame {
        [_, _, _, a, b, ..] => ((*a as u16) << 4) | (*b as u16 >> 4),
        _ => 0,
    }
}

/// GPS_RTCM_DATA messages for one RTCM frame. A frame of 180 bytes or more is sent in up to four fragments;
/// an empty fragment closes a frame that fills its last fragment. Frames over 720 bytes cannot be sent.
pub fn to_mavlink(sequence: u8, frame: &[u8]) -> Vec<MavMessage> {
    let message = |flags: u8, chunk: &[u8]| {
        let mut data = [0; FRAGMENT];
        data[..chunk.len()].copy_from_slice(chunk);
        MavMessage::GPS_RTCM_DATA(GPS_RTCM_DATA_DATA {
            flags,
            len: chunk.len() as u8,
            data,
        })
    };
    let sequence = (sequence & 0x1f) << 3;
    if frame.len() < FRAGMENT {
        return vec![message(sequence, frame)];
    }
    if frame.len() > 4 * FRAGMENT {
        return Vec::new();
    }
    let mut chunks: Vec<&[u8]> = frame.chunks(FRAGMENT).collect();
    if chunks.len() < 4 && frame.len().is_multiple_of(FRAGMENT) {
        chunks.push(&[]);
    }
    chunks
        .iter()
        .enumerate()
        .map(|(i, chunk)| message(1 | ((i as u8) << 1) | sequence, chunk))
        .collect()
}

/// An NMEA GGA sentence with a 3D fix, as casters with virtual reference stations expect.
pub fn gga(lat: f64, lon: f64, alt_m: f32, now: SystemTime) -> String {
    let secs = now.duration_since(UNIX_EPOCH).map_or(0, |d| d.as_secs()) % 86_400;
    let angle = |v: f64, width: usize| {
        let minutes_e5 = (v.abs() * 60.0 * 1e5).round() as u64;
        let (degrees, rest) = (minutes_e5 / 6_000_000, minutes_e5 % 6_000_000);
        format!("{degrees:0width$}{:02}.{:05}", rest / 100_000, rest % 100_000)
    };
    let body = format!(
        "GPGGA,{:02}{:02}{:02}.00,{},{},{},{},1,12,1.0,{:.1},M,0.0,M,,",
        secs / 3600,
        secs / 60 % 60,
        secs % 60,
        angle(lat, 2),
        if lat < 0.0 { 'S' } else { 'N' },
        angle(lon, 3),
        if lon < 0.0 { 'W' } else { 'E' },
        alt_m,
    );
    format!("${body}*{:02X}\r\n", nmea_checksum(&body))
}

fn nmea_checksum(body: &str) -> u8 {
    body.bytes().fold(0, |acc, b| acc ^ b)
}

#[cfg(test)]
mod tests {
    #[test]
    fn message_types_are_explained() {
        assert_eq!(
            describe(1074),
            (
                "GPS observations, MSM4: code, carrier phase and signal strength".into(),
                true
            )
        );
        assert!(describe(1127).0.starts_with("BeiDou") && describe(1127).1);
        assert!(!describe(1104).1, "SBAS");
        assert!(!describe(1073).1, "MSM3");
        assert!(!describe(1025).1 && !describe(1033).1 && !describe(1015).1);
        assert!(describe(1006).1 && describe(1230).1 && describe(1004).1);
        assert_eq!(describe(999).0, "Not known to Oxide");
        let mut c = Config::default();
        c.set_allowed(&[1074, 1006].into());
        assert_eq!((c.whitelist.as_str(), c.allowed()), ("1006, 1074", vec![1006, 1074]));
        c.set_allowed(&Default::default());
        assert!(c.allowed().is_empty(), "none selected: all types");
    }

    #[test]
    fn settings_without_a_fallback_position_still_load() {
        let old = r#"{"host":"caster.example","port":2101,"mountpoint":"VRS","send_gga":true}"#;
        let c: Config = serde_json::from_str(old).unwrap_or_default();
        assert!(c.host == "caster.example" && c.fallback.is_none());
        let with = Config {
            fallback: Some((51.5, 7.47)),
            ..c
        };
        let json = serde_json::to_string(&with).unwrap_or_default();
        assert!(serde_json::from_str::<Config>(&json).is_ok_and(|c| c == with));
    }

    #[test]
    fn a_saved_profile_replaces_one_with_the_same_name() {
        let mut profiles = Vec::new();
        let mut c = Config {
            host: "caster.example".into(),
            password: "secret".into(),
            ..Config::default()
        };
        save_profile(&mut profiles, " Home ", &c);
        c.mountpoint = "NEAR".into();
        save_profile(&mut profiles, "Home", &c);
        save_profile(&mut profiles, "Field", &Config::default());
        assert_eq!(profiles.len(), 2);
        assert!(profiles[0].name == "Home" && profiles[0].config == c);
    }

    use super::*;

    fn frame(kind: u16, payload_len: usize) -> Vec<u8> {
        let mut payload = vec![0u8; payload_len.max(2)];
        payload[0] = (kind >> 4) as u8;
        payload[1] = ((kind & 0x0f) << 4) as u8;
        let mut f = vec![0xd3, (payload.len() >> 8) as u8, payload.len() as u8];
        f.extend_from_slice(&payload);
        let crc = crc24q(&f);
        f.extend_from_slice(&crc.to_be_bytes()[1..]);
        f
    }

    #[test]
    fn crc24q_check_value() {
        assert_eq!(crc24q(b"123456789"), 0x00cd_e703);
    }

    #[test]
    fn framer_finds_frames_in_noise_and_across_reads() {
        let a = frame(1005, 19);
        let b = frame(1077, 300);
        let mut stream = vec![0x00, 0xd3, 0xff, 0x42];
        stream.extend_from_slice(&a);
        stream.extend_from_slice(&[0xd3, 0x00, 0x05, 1, 2]); // bad CRC
        stream.extend_from_slice(&b);
        let mut framer = Framer::default();
        let (first, second) = stream.split_at(stream.len() - 100);
        let mut frames = framer.push(first);
        frames.extend(framer.push(second));
        assert_eq!(frames, vec![a, b]);
        assert_eq!(message_type(&frames[1]), 1077);
    }

    #[test]
    fn fragments_follow_the_flags_layout() {
        let small = to_mavlink(33, &[7; 100]);
        assert!(matches!(&small[..], [MavMessage::GPS_RTCM_DATA(m)] if m.flags == (1 << 3) && m.len == 100));

        let big = to_mavlink(2, &[7; 400]);
        let flags: Vec<(u8, u8)> = big
            .iter()
            .map(|m| match m {
                MavMessage::GPS_RTCM_DATA(d) => (d.flags, d.len),
                _ => unreachable!(),
            })
            .collect();
        assert_eq!(flags, vec![(0b10001, 180), (0b10011, 180), (0b10101, 40)]);

        let exact = to_mavlink(0, &[7; 360]);
        assert_eq!(
            exact.len(),
            3,
            "an empty fragment closes a frame that fills its fragments"
        );
        assert!(to_mavlink(0, &[7; 721]).is_empty());
    }

    #[test]
    fn fragments_survive_mavlink_encoding() {
        let original = frame(1077, 400);
        let mut joined = Vec::new();
        for msg in to_mavlink(5, &original) {
            let mut wire = Vec::new();
            let header = mavlink::MavHeader::default();
            mavlink::write_versioned_msg(&mut wire, mavlink::MavlinkVersion::V2, header, &msg).unwrap();
            let (_, back) = mavlink::MavlinkReader::new(&wire[..])
                .read_any_message::<MavMessage>()
                .unwrap();
            match back {
                MavMessage::GPS_RTCM_DATA(d) => joined.extend_from_slice(&d.data[..d.len as usize]),
                other => panic!("{other:?}"),
            }
        }
        assert_eq!(joined, original);
    }

    #[test]
    fn gga_matches_the_nmea_format() {
        // 12:35:19 UTC, 48°07.038' N, 11°31.000' E
        let t = UNIX_EPOCH + Duration::from_secs(12 * 3600 + 35 * 60 + 19);
        let s = gga(48.1173, 11.516_666_67, 545.4, t);
        assert!(s.starts_with("$GPGGA,123519.00,4807.03800,N,01131.00000,E,1,12,1.0,545.4,M,0.0,M,,*"));
        let body = &s[1..s.find('*').unwrap()];
        assert_eq!(&s[s.len() - 4..s.len() - 2], format!("{:02X}", nmea_checksum(body)));
        assert!(gga(-33.5, -70.25, 0.0, t).contains("3330.00000,S,07015.00000,W"));
        assert!(
            gga(10.999_999_999, 0.0, 0.0, t).contains(",1100.00000,N,"),
            "minutes never round to 60"
        );
    }

    #[test]
    fn nmea_checksum_of_a_known_sentence() {
        assert_eq!(
            nmea_checksum("GPGGA,092750.000,5321.6802,N,00630.3372,W,1,8,1.03,61.7,M,55.2,M,,"),
            0x76
        );
    }

    #[test]
    fn reply_headers() {
        assert_eq!(header_end(b"ICY 200 OK\r\n\xd3\x00"), Some(12));
        assert_eq!(header_end(b"ICY 200 OK\r\n"), None);
        assert_eq!(header_end(b"HTTP/1.1 200 OK\r\nServer: x\r\n\r\n\xd3"), Some(30));
        let table = "STR;MOUNT1;Berlin;RTCM 3.2\r\nCAS;x\r\nSTR;MOUNT2;Bonn;RTCM 3.3\r\nENDSOURCETABLE\r\n";
        let names: Vec<String> = mountpoints(table).into_iter().map(|m| m.name).collect();
        assert_eq!(names, vec!["MOUNT1", "MOUNT2"]);
        let config = Config {
            mountpoint: "/MOUNT1".into(),
            user: "a".into(),
            password: "b".into(),
            ..Default::default()
        };
        let r = request(&config, false);
        assert!(r.starts_with("GET /MOUNT1 HTTP/1.0\r\n") && r.contains("Authorization: Basic YTpi\r\n"));
        let r = request(&config, true);
        assert!(r.starts_with("GET /MOUNT1 HTTP/1.1\r\nHost: :2101\r\nNtrip-Version: Ntrip/2.0\r\n"));
    }

    /// An unknown mountpoint gets the source table; the client stops and names the mountpoints.
    #[test]
    fn unknown_mountpoint_stops_with_the_list() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        std::thread::spawn(move || {
            let (mut s, _) = listener.accept().unwrap();
            let _ = s.read(&mut [0; 512]).unwrap();
            s.write_all(b"SOURCETABLE 200 OK\r\n\r\nSTR;A1;x\r\nSTR;B2;y\r\nENDSOURCETABLE\r\n")
                .unwrap();
        });
        let config = Config {
            host: "127.0.0.1".into(),
            port,
            mountpoint: "NOPE".into(),
            ..Default::default()
        };
        let client = Ntrip::start(config, |_| {}, egui::Context::default());
        let until = Instant::now() + Duration::from_secs(5);
        loop {
            if let State::Stopped(why) = &client.status.lock().unwrap().state {
                assert!(why.ends_with("A1, B2"), "{why}");
                break;
            }
            assert!(Instant::now() < until, "the client did not stop");
            std::thread::sleep(Duration::from_millis(20));
        }
    }

    /// STR lines of a SAPOS caster: the fields and the explanation of each kind.
    #[test]
    fn source_table_lines() {
        let table = "SOURCETABLE 200 OK\r\n\
            STR;VRS_3_4G_NW;VRS_3_4G_NW;RTCM 3;;2;GPS+GLO+GAL+BDS;;;50.68;7.16;1;1;Leica GNSS Spider;none;B;Y;9600;\r\n\
            STR;EPS_NW;EPS_NW;RTCM 2;;0;GPS;SAPOS-NW_EPS;DEU;50.68;7.16;0;0;Leica GNSS Spider;none;B;Y;9600;\r\n\
            STR;;broken\r\nENDSOURCETABLE\r\n";
        let m = mountpoints(table);
        assert_eq!(m.len(), 2);
        assert_eq!(
            m[0],
            Mount {
                name: "VRS_3_4G_NW".into(),
                format: "RTCM 3".into(),
                systems: "GPS+GLO+GAL+BDS".into(),
                nmea: true,
                network: true,
                at: Some((50.68, 7.16)),
            }
        );
        assert!(m[0].description().starts_with("Virtual reference station"));
        assert!(m[0].description().ends_with("GPS, GLO, GAL, BDS"));
        assert!(!m[1].nmea && m[1].description().starts_with("Not usable"));
    }

    /// The source table request has no mountpoint and returns the parsed list.
    #[test]
    fn fetch_mounts_from_a_local_caster() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        std::thread::spawn(move || {
            let (mut s, _) = listener.accept().unwrap();
            let mut req = [0; 512];
            let n = s.read(&mut req).unwrap();
            assert!(String::from_utf8_lossy(&req[..n]).starts_with("GET / HTTP/1.1"));
            // NTRIP 2.0: the table comes in chunks, and a chunk ends inside a line.
            s.write_all(b"HTTP/1.1 200 OK\r\nContent-Type: gnss/sourcetable\r\nTransfer-Encoding: chunked\r\n\r\n")
                .unwrap();
            s.write_all(b"6\r\nSTR;A1\r\n1d\r\n;x;RTCM 3.2\r\nENDSOURCETABLE\r\n\r\n0\r\n\r\n")
                .unwrap();
        });
        let config = Config {
            host: "127.0.0.1".into(),
            port,
            mountpoint: "OLD".into(),
            ..Default::default()
        };
        let m = fetch_mounts(&config).unwrap_or_default();
        assert_eq!(m.len(), 1);
        assert_eq!(m[0].name, "A1");
    }

    /// A local caster that checks the request, sends noise and two frames, then closes.
    #[test]
    fn session_against_a_local_caster() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let (a, b) = (frame(1005, 19), frame(1230, 8));
        let sent = [a.clone(), b.clone()].concat();
        std::thread::spawn(move || {
            let (mut s, _) = listener.accept().unwrap();
            let mut req = [0; 512];
            let n = s.read(&mut req).unwrap();
            // An NTRIP 1.0 caster that does not know the NTRIP 2.0 request.
            assert!(String::from_utf8_lossy(&req[..n]).starts_with("GET /M HTTP/1.1"));
            s.write_all(b"HTTP/1.0 400 Bad Request\r\n\r\n").unwrap();
            drop(s);
            let (mut s, _) = listener.accept().unwrap();
            let n = s.read(&mut req).unwrap();
            assert!(String::from_utf8_lossy(&req[..n]).starts_with("GET /M HTTP/1.0"));
            s.write_all(b"ICY 200 OK\r\n").unwrap();
            s.write_all(&[0x55, 0x55]).unwrap();
            s.write_all(&sent).unwrap();
        });
        let received = Arc::new(Mutex::new(Vec::new()));
        let r = received.clone();
        let config = Config {
            host: "127.0.0.1".into(),
            port,
            mountpoint: "M".into(),
            whitelist: "1005".into(),
            ..Default::default()
        };
        let client = Ntrip::start(config, move |f| r.lock().unwrap().push(f), egui::Context::default());
        let until = Instant::now() + Duration::from_secs(5);
        while received.lock().unwrap().is_empty() && Instant::now() < until {
            std::thread::sleep(Duration::from_millis(20));
        }
        assert_eq!(
            *received.lock().unwrap(),
            vec![a],
            "only the whitelisted frame is forwarded"
        );
        assert_eq!(client.status.lock().unwrap().messages.get(&1005), Some(&1));
    }

    #[test]
    fn chunks_across_reads() {
        let mut d = Dechunk::default();
        let mut out = Vec::new();
        for part in [&b"3\r\nab"[..], b"c\r", b"\n2;ext=1\r\nde\r\n", b"0\r\n\r\n"] {
            out.extend(d.push(part).unwrap_or_default());
        }
        assert_eq!(out, b"abcde");
        assert!(Dechunk::default().push(b"zz\r\n").is_err());
    }

    /// An NTRIP 2.0 caster sends the data in chunks; a chunk ends inside an RTCM frame.
    #[test]
    fn ntrip2_session_with_chunks() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let a = frame(1005, 19);
        let (first, second) = a.split_at(10);
        let mut body = format!("{:x}\r\n", first.len()).into_bytes();
        body.extend_from_slice(first);
        body.extend_from_slice(format!("\r\n{:x}\r\n", second.len()).as_bytes());
        body.extend_from_slice(second);
        body.extend_from_slice(b"\r\n");
        std::thread::spawn(move || {
            let (mut s, _) = listener.accept().unwrap();
            let mut req = [0; 512];
            let n = s.read(&mut req).unwrap();
            let req = String::from_utf8_lossy(&req[..n]).into_owned();
            assert!(req.starts_with("GET /M HTTP/1.1") && req.contains("Ntrip-Version: Ntrip/2.0"));
            s.write_all(b"HTTP/1.1 200 OK\r\nContent-Type: gnss/data\r\nTransfer-Encoding: chunked\r\n\r\n")
                .unwrap();
            s.write_all(&body).unwrap();
            std::thread::sleep(Duration::from_secs(2));
        });
        let received = Arc::new(Mutex::new(Vec::new()));
        let r = received.clone();
        let config = Config {
            host: "127.0.0.1".into(),
            port,
            mountpoint: "M".into(),
            ..Default::default()
        };
        let _client = Ntrip::start(config, move |f| r.lock().unwrap().push(f), egui::Context::default());
        let until = Instant::now() + Duration::from_secs(5);
        while received.lock().unwrap().is_empty() && Instant::now() < until {
            std::thread::sleep(Duration::from_millis(20));
        }
        assert_eq!(*received.lock().unwrap(), vec![a]);
    }

    #[test]
    #[ignore = "needs the network"]
    fn tls_handshake_and_request() {
        let config = Config {
            host: "www.rust-lang.org".into(),
            port: 443,
            tls: true,
            ..Config::default()
        };
        let mut stream = connect(&config).unwrap_or_else(|_| panic!("no TLS connection"));
        stream.write_all(request(&config, true).as_bytes()).unwrap();
        // A web server is not a caster; any HTTP reply shows that TLS works.
        match read_header(&mut *stream, &AtomicBool::new(false)) {
            Ok(Reply::Data { .. } | Reply::SourceTable(_)) => {}
            Err(Error::Retry(why)) => assert!(why.contains("replied: HTTP/"), "{why}"),
            Err(Error::Stop(why)) => panic!("{why}"),
        }
    }

    #[test]
    fn the_data_rate_is_the_mean_of_the_last_seconds() {
        let mut s = Status::default();
        let t0 = Instant::now();
        for i in 0..10 {
            s.received(1000, t0 + Duration::from_secs(i));
        }
        let now = t0 + Duration::from_secs(9);
        assert_eq!(s.bytes, 10_000);
        assert_eq!(s.rate(now), 1200.0, "6 bursts in the last 5 s, the oldest at the edge");
        assert_eq!(s.rate(now + Duration::from_secs(6)), 0.0, "no data: no rate");
    }
}
