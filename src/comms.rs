//! Byte transports (UDP, TCP, serial) that survive unplugging, timeouts and restarts.

use std::collections::{HashMap, VecDeque};
use std::io::{self, Read, Write};
use std::net::{SocketAddr, TcpStream, ToSocketAddrs, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::MavMessage;
use mavlink::error::MessageReadError;
use mavlink::{MavHeader, MavlinkReader};
use serde::{Deserialize, Serialize};

const READ_TIMEOUT: Duration = Duration::from_millis(200);
/// A serial write waits this long for space in the kernel buffer, then the frame is dropped.
const WRITE_TIMEOUT: Duration = Duration::from_millis(5);
const REOPEN_DELAY: Duration = Duration::from_secs(1);
const TCP_CONNECT_TIMEOUT: Duration = Duration::from_secs(3);
const MAX_UDP_PEERS: usize = 8;

pub const SERIAL_BAUDS: &[u32] = &[
    9600, 19200, 38400, 57600, 115200, 230400, 460800, 500000, 921600, 1500000, 2000000,
];

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum LinkKind {
    UdpListen { port: u16 },
    UdpTo { address: String },
    Tcp { address: String },
    Serial { port: String, baud: u32 },
}

impl LinkKind {
    pub fn describe(&self) -> String {
        match self {
            LinkKind::UdpListen { port } => format!("UDP :{port}"),
            LinkKind::UdpTo { address } => format!("UDP → {address}"),
            LinkKind::Tcp { address } => format!("TCP {address}"),
            LinkKind::Serial { port, baud } => format!("{port} @ {baud}"),
        }
    }

    /// Parses the classic mavlink address strings (`udpin:0.0.0.0:14550`, `tcpout:host:port`, `serial:/dev/ttyACM0:57600`).
    pub fn parse(address: &str) -> Option<Self> {
        let (scheme, rest) = address.split_once(':')?;
        match scheme {
            "udpin" => Some(LinkKind::UdpListen {
                port: rest.rsplit_once(':')?.1.parse().ok()?,
            }),
            "udpout" | "udpbcast" => Some(LinkKind::UdpTo { address: rest.into() }),
            "tcpout" => Some(LinkKind::Tcp { address: rest.into() }),
            "serial" => {
                let (port, baud) = rest.rsplit_once(':')?;
                Some(LinkKind::Serial {
                    port: port.into(),
                    baud: baud.parse().ok()?,
                })
            }
            _ => None,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub enum LinkState {
    #[default]
    Connecting,
    Open,
    Failed(String),
}

/// Sequence gaps in this time after a port opens are not loss: a device such as a DroneBridge ground unit sends the
/// old data in its buffer first, and the jump from that data to the live data is not a lost message.
const SEQUENCE_WARMUP: Duration = Duration::from_secs(2);

/// Lost messages from gaps in the MAVLink sequence number of each source.
struct Sequence {
    last: HashMap<(u32, u8), u8>,
    opened: Instant,
}

impl Sequence {
    fn new(opened: Instant) -> Self {
        Sequence {
            last: HashMap::new(),
            opened,
        }
    }

    fn lost(&mut self, header: &MavHeader, now: Instant) -> u64 {
        let prev = self
            .last
            .insert((header.system_id, header.component_id), header.sequence);
        match prev {
            Some(prev) if now - self.opened >= SEQUENCE_WARMUP => {
                u64::from(header.sequence.wrapping_sub(prev).wrapping_sub(1))
            }
            _ => 0,
        }
    }
}

/// The link history keeps this many samples, one each second.
pub const HISTORY: usize = 300;

#[derive(Clone, Debug, Default)]
pub struct LinkInfo {
    pub state: LinkState,
    pub rx_bytes: u64,
    pub tx_bytes: u64,
    pub rx_msgs: u64,
    pub lost_msgs: u64,
    pub last_rx: Option<Instant>,
    /// When the port or socket last opened.
    pub opened: Option<Instant>,
    /// One sample each second, the newest last.
    pub history: VecDeque<LinkSample>,
    /// The counters at the last sample.
    counted: Option<(Instant, [u64; 4])>,
}

/// The traffic of a link in the second before `at`, per second.
#[derive(Clone, Copy, Debug)]
pub struct LinkSample {
    pub at: Instant,
    pub msgs: f32,
    pub lost: f32,
    pub rx_bytes: f32,
    pub tx_bytes: f32,
}

impl LinkInfo {
    /// Share of messages lost since the link opened, from MAVLink sequence gaps.
    pub fn loss_pct(&self) -> f32 {
        loss(self.rx_msgs as f32, self.lost_msgs as f32)
    }

    /// Adds a sample when a second or more went by since the last one.
    pub fn sample(&mut self, now: Instant) {
        let counters = [self.rx_msgs, self.lost_msgs, self.rx_bytes, self.tx_bytes];
        let Some((then, before)) = self.counted else {
            self.counted = Some((now, counters));
            return;
        };
        let secs = (now - then).as_secs_f32();
        if secs < 1.0 {
            return;
        }
        let rate = |i: usize| counters[i].saturating_sub(before[i]) as f32 / secs;
        if self.history.len() == HISTORY {
            self.history.pop_front();
        }
        self.history.push_back(LinkSample {
            at: now,
            msgs: rate(0),
            lost: rate(1),
            rx_bytes: rate(2),
            tx_bytes: rate(3),
        });
        self.counted = Some((now, counters));
    }

    /// The newest sample, while the link is sampled.
    pub fn rate(&self) -> Option<&LinkSample> {
        self.history.back()
    }

    /// Share of messages lost in the last `samples` seconds.
    pub fn recent_loss_pct(&self, samples: usize) -> Option<f32> {
        let recent = self.history.iter().rev().take(samples);
        let (got, lost) = recent.fold((0.0, 0.0), |(g, l), s| (g + s.msgs, l + s.lost));
        (got + lost > 0.0).then(|| loss(got, lost))
    }
}

impl LinkSample {
    pub fn loss_pct(&self) -> f32 {
        loss(self.msgs, self.lost)
    }
}

fn loss(got: f32, lost: f32) -> f32 {
    if got + lost == 0.0 {
        0.0
    } else {
        lost * 100.0 / (got + lost)
    }
}

type Deliver = Box<dyn Fn(MavHeader, MavMessage) -> bool + Send>;
type Writer = Box<dyn Write + Send>;
/// Receives a copy of all bytes from the port while a raw session holds the link.
type Tap = Arc<Mutex<Option<std::sync::mpsc::Sender<Vec<u8>>>>>;

pub struct LinkHandle {
    pub id: u32,
    pub kind: LinkKind,
    /// Created by autoconnect rather than by the user.
    pub auto: bool,
    /// Sends nothing until a MAVLink message comes in. A flight controller with another protocol on the port can
    /// take bytes of a MAVLink frame as a command: Betaflight opens its CLI on `#` and reboots on `R`.
    pub listen_first: bool,
    pub info: Arc<Mutex<LinkInfo>>,
    writer: Arc<Mutex<Option<Writer>>>,
    tap: Tap,
    stop: Arc<AtomicBool>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl LinkHandle {
    pub fn spawn(id: u32, kind: LinkKind, auto: bool, deliver: Deliver) -> Self {
        let handle = Self {
            id,
            kind: kind.clone(),
            auto,
            listen_first: false,
            info: Arc::default(),
            writer: Arc::default(),
            tap: Arc::default(),
            stop: Arc::default(),
            thread: None,
        };
        let mut handle = handle;
        let (info, writer, tap, stop) = (
            handle.info.clone(),
            handle.writer.clone(),
            handle.tap.clone(),
            handle.stop.clone(),
        );
        handle.thread = Some(std::thread::spawn(move || run(kind, info, writer, tap, stop, deliver)));
        handle
    }

    /// Takes the port for a raw byte session. The link sends no MAVLink until the session is dropped.
    /// None when another session holds the link.
    pub fn raw(&self) -> Option<RawPort> {
        let mut tap = self.tap.lock().unwrap();
        if tap.is_some() {
            return None;
        }
        let (tx, rx) = std::sync::mpsc::channel();
        *tap = Some(tx);
        Some(RawPort {
            writer: self.writer.clone(),
            tap: self.tap.clone(),
            rx,
            pending: Vec::new(),
        })
    }

    /// Closes the link and waits until its thread has closed the port or socket.
    pub fn close(mut self) {
        self.stop.store(true, Ordering::Relaxed);
        self.writer.lock().unwrap().take();
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }

    pub fn send(&self, frame: &[u8]) {
        if self.tap.lock().unwrap().is_some() || self.listen_first && self.info.lock().unwrap().rx_msgs == 0 {
            return;
        }
        let mut slot = self.writer.lock().unwrap();
        let Some(w) = slot.as_mut() else {
            return;
        };
        // A failed write means the device went away; the reader notices and reopens.
        if w.write_all(frame).and_then(|_| w.flush()).is_ok() {
            self.info.lock().unwrap().tx_bytes += frame.len() as u64;
        }
    }
}

impl Drop for LinkHandle {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        self.writer.lock().unwrap().take();
    }
}

/// The bytes of a link for a protocol other than MAVLink. Dropping it gives the link back to MAVLink.
pub struct RawPort {
    writer: Arc<Mutex<Option<Writer>>>,
    tap: Tap,
    rx: std::sync::mpsc::Receiver<Vec<u8>>,
    pending: Vec<u8>,
}

impl RawPort {
    pub fn write(&mut self, data: &[u8]) -> io::Result<()> {
        match self.writer.lock().unwrap().as_mut() {
            Some(w) => w.write_all(data).and_then(|_| w.flush()),
            None => Err(io::Error::new(io::ErrorKind::NotConnected, "the link is closed")),
        }
    }

    /// Drops the bytes received so far.
    pub fn clear(&mut self) {
        self.pending.clear();
        while self.rx.try_recv().is_ok() {}
    }

    /// Waits until `parse` finds a reply in the received bytes. `parse` returns the reply and the bytes it used.
    /// Waits `time` for more bytes and keeps them for `read`. True when none came.
    pub fn quiet(&mut self, time: Duration) -> bool {
        match self.rx.recv_timeout(time) {
            Ok(bytes) => {
                self.pending.extend(bytes);
                false
            }
            Err(_) => true,
        }
    }

    pub fn read<T>(&mut self, timeout: Duration, parse: impl Fn(&[u8]) -> Option<(T, usize)>) -> Option<T> {
        let until = Instant::now() + timeout;
        loop {
            if let Some((reply, used)) = parse(&self.pending) {
                self.pending.drain(..used);
                return Some(reply);
            }
            let left = until.checked_duration_since(Instant::now())?;
            self.pending.extend(self.rx.recv_timeout(left).ok()?);
        }
    }
}

impl Drop for RawPort {
    fn drop(&mut self) {
        self.tap.lock().unwrap().take();
    }
}

fn run(
    kind: LinkKind,
    info: Arc<Mutex<LinkInfo>>,
    writer: Arc<Mutex<Option<Writer>>>,
    tap: Tap,
    stop: Arc<AtomicBool>,
    deliver: Deliver,
) {
    let sleep = |d: Duration| {
        let until = Instant::now() + d;
        while Instant::now() < until && !stop.load(Ordering::Relaxed) {
            std::thread::sleep(Duration::from_millis(50));
        }
    };
    // A link that cannot open tries again every few seconds: log only a new reason.
    let mut last_failure = String::new();
    while !stop.load(Ordering::Relaxed) {
        info.lock().unwrap().state = LinkState::Connecting;
        let (reader, w) = match open(&kind) {
            Ok(pair) => pair,
            Err(e) => {
                let reason = explain(&e, &kind);
                if reason != last_failure {
                    log::warn!("Link {}: {reason}", kind.describe());
                    last_failure.clone_from(&reason);
                }
                info.lock().unwrap().state = LinkState::Failed(reason);
                sleep(REOPEN_DELAY * 2);
                continue;
            }
        };
        last_failure.clear();
        log::info!("Link {} open", kind.describe());
        *writer.lock().unwrap() = Some(w);
        {
            let mut i = info.lock().unwrap();
            i.state = LinkState::Open;
            i.opened = Some(Instant::now());
        }

        let mut reader = MavlinkReader::new(Counting {
            inner: reader,
            info: info.clone(),
            tap: tap.clone(),
        });
        let mut seq = Sequence::new(Instant::now());
        while !stop.load(Ordering::Relaxed) {
            match reader.read_any_message::<MavMessage>() {
                Ok((header, msg)) => {
                    let mut i = info.lock().unwrap();
                    i.lost_msgs += seq.lost(&header, Instant::now());
                    i.rx_msgs += 1;
                    i.last_rx = Some(Instant::now());
                    drop(i);
                    if !deliver(header, msg) {
                        return;
                    }
                }
                Err(MessageReadError::Io(e)) if is_transient(&e) => {}
                Err(MessageReadError::Io(e)) => {
                    let reason = explain(&e, &kind);
                    log::warn!("Link {} lost: {reason}", kind.describe());
                    info.lock().unwrap().state = LinkState::Failed(reason);
                    break;
                }
                Err(_) => {} // Corrupt or unknown frames are routine on radio links.
            }
        }
        writer.lock().unwrap().take();
        sleep(REOPEN_DELAY);
    }
}

fn is_transient(e: &io::Error) -> bool {
    matches!(
        e.kind(),
        io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
    )
}

struct Counting<R> {
    inner: R,
    info: Arc<Mutex<LinkInfo>>,
    tap: Tap,
}

impl<R: Read> Read for Counting<R> {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        let n = self.inner.read(buf)?;
        if n > 0
            && let Some(tx) = self.tap.lock().unwrap().as_ref()
        {
            let _ = tx.send(buf[..n].to_vec());
        }
        self.info.lock().unwrap().rx_bytes += n as u64;
        Ok(n)
    }
}

type Pair = (Box<dyn Read + Send>, Writer);

fn open(kind: &LinkKind) -> io::Result<Pair> {
    match kind {
        LinkKind::UdpListen { port } => {
            let socket = UdpSocket::bind(("0.0.0.0", *port))?;
            socket.set_read_timeout(Some(READ_TIMEOUT))?;
            let peers = Arc::new(Mutex::new(Vec::new()));
            let writer = UdpWriter {
                socket: socket.try_clone()?,
                peers: peers.clone(),
            };
            Ok((
                Box::new(UdpReader::new(socket, Some(peers))),
                Box::new(Buffered::new(writer)),
            ))
        }
        LinkKind::UdpTo { address } => {
            let socket = UdpSocket::bind("0.0.0.0:0")?;
            socket.connect(address.as_str())?;
            socket.set_read_timeout(Some(READ_TIMEOUT))?;
            let writer = UdpWriter {
                socket: socket.try_clone()?,
                peers: Arc::default(),
            };
            Ok((Box::new(UdpReader::new(socket, None)), Box::new(Buffered::new(writer))))
        }
        LinkKind::Tcp { address } => {
            let addr = address
                .to_socket_addrs()?
                .next()
                .ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, "address did not resolve"))?;
            let stream = TcpStream::connect_timeout(&addr, TCP_CONNECT_TIMEOUT)?;
            stream.set_read_timeout(Some(READ_TIMEOUT))?;
            stream.set_nodelay(true)?;
            Ok((Box::new(stream.try_clone()?), Box::new(stream)))
        }
        LinkKind::Serial { port, baud } => {
            let serial = serialport::new(port, *baud).timeout(READ_TIMEOUT).open()?;
            let mut writer = serial.try_clone()?;
            // On Windows the two handles share one timeout, which the reader needs.
            if cfg!(unix) {
                writer.set_timeout(WRITE_TIMEOUT)?;
            }
            Ok((Box::new(serial), Box::new(SerialWriter(writer))))
        }
    }
}

/// The sending side of a serial port. A device can stop taking data, for example a USB interface of the autopilot
/// without a protocol. The sender must not wait for it: a write waits only `WRITE_TIMEOUT`, `flush` does not wait
/// (a serial flush is `tcdrain`, without a timeout), and the close discards the unsent bytes (the last close of a
/// port waits 30 s for them).
struct SerialWriter(Box<dyn serialport::SerialPort>);

impl Write for SerialWriter {
    fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        self.0.write(data)
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

impl Drop for SerialWriter {
    fn drop(&mut self) {
        let _ = self.0.clear(serialport::ClearBuffer::Output);
    }
}

/// UDP needs whole frames per datagram, so writes are collected and sent on flush.
struct Buffered<W: Write> {
    inner: W,
    buf: Vec<u8>,
}

impl<W: Write> Buffered<W> {
    fn new(inner: W) -> Self {
        Self { inner, buf: Vec::new() }
    }
}

impl<W: Write> Write for Buffered<W> {
    fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        self.buf.extend_from_slice(data);
        Ok(data.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        let result = self.inner.write(&self.buf).map(|_| ());
        self.buf.clear();
        result
    }
}

struct UdpWriter {
    socket: UdpSocket,
    /// Peers that have sent to a listening socket; empty for a connected one.
    peers: Arc<Mutex<Vec<SocketAddr>>>,
}

impl Write for UdpWriter {
    fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        let peers = self.peers.lock().unwrap();
        if peers.is_empty() {
            // A connected socket has a fixed peer; a listening one has nobody to talk to yet.
            return match self.socket.peer_addr() {
                Ok(_) => self.socket.send(data),
                Err(_) => Ok(data.len()),
            };
        }
        for peer in peers.iter() {
            self.socket.send_to(data, peer)?;
        }
        Ok(data.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

/// Reads whole datagrams so frames larger than the caller's buffer are never truncated.
struct UdpReader {
    socket: UdpSocket,
    peers: Option<Arc<Mutex<Vec<SocketAddr>>>>,
    buf: Vec<u8>,
    pos: usize,
    len: usize,
}

impl UdpReader {
    fn new(socket: UdpSocket, peers: Option<Arc<Mutex<Vec<SocketAddr>>>>) -> Self {
        Self {
            socket,
            peers,
            buf: vec![0; 65536],
            pos: 0,
            len: 0,
        }
    }
}

impl Read for UdpReader {
    fn read(&mut self, out: &mut [u8]) -> io::Result<usize> {
        if self.pos == self.len {
            let (n, from) = match self.socket.recv_from(&mut self.buf) {
                Ok(r) => r,
                // ICMP port-unreachable from a peer that is not up yet.
                Err(e)
                    if e.kind() == io::ErrorKind::ConnectionRefused || e.kind() == io::ErrorKind::ConnectionReset =>
                {
                    return Err(io::Error::new(io::ErrorKind::TimedOut, e));
                }
                Err(e) => return Err(e),
            };
            if let Some(peers) = &self.peers {
                let mut peers = peers.lock().unwrap();
                if !peers.contains(&from) && peers.len() < MAX_UDP_PEERS {
                    peers.push(from);
                }
            }
            self.pos = 0;
            self.len = n;
        }
        let n = out.len().min(self.len - self.pos);
        out[..n].copy_from_slice(&self.buf[self.pos..self.pos + n]);
        self.pos += n;
        Ok(n)
    }
}

/// Turns OS errors into something a pilot can act on.
pub fn explain(e: &io::Error, kind: &LinkKind) -> String {
    let text = e.to_string();
    let lower = text.to_lowercase();
    match kind {
        LinkKind::Serial { port, .. } => {
            if e.kind() == io::ErrorKind::PermissionDenied && cfg!(target_os = "linux") {
                format!(
                    "No permission to open {port}. Add yourself to the serial group and log in again: \
                     sudo usermod -aG dialout $USER (Debian/Ubuntu/Fedora) or uucp (Arch)."
                )
            } else if e.kind() == io::ErrorKind::NotFound {
                format!("{port} is not present. Is the device plugged in?")
            } else if lower.contains("busy")
                || lower.contains("access is denied")
                || e.kind() == io::ErrorKind::PermissionDenied
            {
                format!("{port} is in use by another program (another ground station, ModemManager or brltty).")
            } else {
                format!("{port}: {text}")
            }
        }
        LinkKind::UdpListen { port } if e.kind() == io::ErrorKind::AddrInUse => {
            format!("UDP port {port} is already used by another program (QGroundControl, MAVProxy?).")
        }
        LinkKind::Tcp { address } if e.kind() == io::ErrorKind::ConnectionRefused => {
            format!("Nothing is listening at {address}.")
        }
        _ => text,
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct PortInfo {
    pub name: String,
    pub label: String,
    /// Baud to autoconnect at, when this looks like a flight controller or telemetry radio.
    pub autoconnect_baud: Option<u32>,
    pub bootloader: bool,
    pub flight_controller: bool,
    pub usb: Option<UsbId>,
}

/// A USB serial interface. It keeps this identity when the system gives it another port name, for example after a
/// reboot of the device while the old port was still open. The bootloader has another product ID.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UsbId {
    pub vid: u16,
    pub pid: u16,
    pub serial: String,
    pub interface: Option<u8>,
}

/// The port where the device `id` is now, when `port` is gone or another device took its name.
pub fn device_port(port: &str, id: &UsbId, ports: &[PortInfo]) -> Option<String> {
    if ports.iter().any(|p| p.name == port && p.usb.as_ref() == Some(id)) {
        return None;
    }
    ports
        .iter()
        .find(|p| p.usb.as_ref() == Some(id))
        .map(|p| p.name.clone())
}

const FLIGHT_CONTROLLER_VIDS: &[u16] = &[0x26ac, 0x2dae, 0x3162, 0x35a7, 0x3185, 0x1fc9];

fn is_bootloader(product: &str) -> bool {
    let product = product.to_lowercase();
    product.contains("bootloader")
        || product.ends_with("-bl")
        || product.ends_with(" bl")
        || product.contains(" bl ")
        || product.contains("-bl ")
}

fn is_flight_controller(vid: u16, pid: u16) -> bool {
    FLIGHT_CONTROLLER_VIDS.contains(&vid) || matches!((vid, pid), (0x1209, 0x5740 | 0x5741) | (0x0483, 0x5740))
}

fn classify(vid: u16, pid: u16, product: &str) -> Option<u32> {
    if is_bootloader(product) {
        return None;
    }
    let product = product.to_lowercase();
    let radio_name = ["radio", "sik", "rfd", "telem"].iter().any(|k| product.contains(k));
    match (vid, pid) {
        // Includes ArduPilot ChibiOS and STM32 virtual COM ports.
        (v, p) if is_flight_controller(v, p) => Some(115200),
        (0x0403, 0x6015) => Some(57600),
        (0x0403, 0x6001) | (0x10c4, 0xea60) if radio_name => Some(57600),
        _ => None,
    }
}

pub fn scan_ports() -> Vec<PortInfo> {
    let Ok(ports) = serialport::available_ports() else {
        return Vec::new();
    };
    ports
        .into_iter()
        .map(|p| match p.port_type {
            serialport::SerialPortType::UsbPort(usb) => {
                let product = usb.product.clone().unwrap_or_default();
                let maker = usb.manufacturer.clone().unwrap_or_default();
                PortInfo {
                    label: format!("{} {}", maker, product).trim().to_string(),
                    autoconnect_baud: classify(usb.vid, usb.pid, &product),
                    bootloader: is_bootloader(&product),
                    flight_controller: is_flight_controller(usb.vid, usb.pid),
                    usb: usb.serial_number.clone().map(|serial| UsbId {
                        vid: usb.vid,
                        pid: usb.pid,
                        serial,
                        interface: usb.interface,
                    }),
                    name: p.port_name,
                }
            }
            _ => PortInfo {
                label: String::new(),
                autoconnect_baud: None,
                bootloader: false,
                flight_controller: false,
                usb: None,
                name: p.port_name,
            },
        })
        .collect()
}

/// True when `port` is a flight controller in `ports`, also when `port` is a link to it, such as a
/// `/dev/serial/by-id` name.
pub fn is_flight_controller_port(port: &str, ports: &[PortInfo]) -> bool {
    let real = std::fs::canonicalize(port).ok();
    ports
        .iter()
        .any(|p| p.flight_controller && (p.name == port || real.as_deref() == Some(std::path::Path::new(&p.name))))
}

/// Known troublemakers that grab serial ports on Linux.
pub fn diagnostics() -> Vec<String> {
    let mut warnings = Vec::new();
    if !cfg!(target_os = "linux") {
        return warnings;
    }
    let running = |name: &str| {
        std::fs::read_dir("/proc")
            .into_iter()
            .flatten()
            .flatten()
            .any(|e| std::fs::read_to_string(e.path().join("comm")).is_ok_and(|c| c.trim() == name))
    };
    if running("ModemManager") {
        warnings.push(
            "ModemManager is running and probes new USB serial devices, which can block flight controllers \
             for several seconds. Consider: sudo systemctl disable --now ModemManager"
                .into(),
        );
    }
    if running("brltty") {
        warnings.push(
            "brltty is running and may claim USB serial adapters (FTDI/CH340). Consider removing it if radios fail \
             to connect."
                .into(),
        );
    }
    warnings
}

#[cfg(test)]
mod tests {
    #[cfg(unix)]
    #[test]
    fn a_by_id_name_of_a_flight_controller_is_a_flight_controller() {
        let dir = std::env::temp_dir().join(format!("oxide-port-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let tty = dir.join("ttyACM0");
        let by_id = dir.join("usb-Betaflight-if00");
        std::fs::write(&tty, b"").unwrap();
        let _ = std::fs::remove_file(&by_id);
        std::os::unix::fs::symlink(&tty, &by_id).unwrap();
        let name = std::fs::canonicalize(&tty).unwrap().to_string_lossy().into_owned();
        let fc = |flight_controller| PortInfo {
            name: name.clone(),
            label: String::new(),
            autoconnect_baud: None,
            bootloader: false,
            flight_controller,
            usb: None,
        };
        let by_id = by_id.to_string_lossy();
        assert!(super::is_flight_controller_port(&by_id, &[fc(true)]));
        assert!(super::is_flight_controller_port(&name, &[fc(true)]));
        assert!(!super::is_flight_controller_port(&by_id, &[fc(false)]));
        assert!(!super::is_flight_controller_port(
            "/dev/oxide-no-such-port",
            &[fc(true)]
        ));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    use super::*;

    /// A link that listens first sends nothing to a silent device, for example Betaflight, which takes stray bytes as
    /// commands. It sends after the first MAVLink message.
    #[cfg(unix)]
    #[test]
    fn a_listen_first_link_sends_only_after_mavlink_came_in() {
        use serialport::SerialPort;

        let (mut fc, host) = serialport::TTYPort::pair().unwrap();
        fc.set_timeout(Duration::from_millis(300)).unwrap();
        let kind = LinkKind::Serial {
            port: host.name().unwrap(),
            baud: 115200,
        };
        let mut link = LinkHandle::spawn(1, kind, true, Box::new(|_, _| true));
        link.listen_first = true;
        let until = Instant::now() + Duration::from_secs(3);
        while link.info.lock().unwrap().state != LinkState::Open {
            assert!(Instant::now() < until, "link did not open");
            std::thread::sleep(Duration::from_millis(20));
        }
        let mut buf = [0u8; 64];
        link.send(b"#R");
        assert!(fc.read(&mut buf).is_err(), "nothing goes to a silent device");

        let mut frame = Vec::new();
        let heartbeat = mavlink::dialects::ardupilotmega::MavMessage::HEARTBEAT(Default::default());
        mavlink::write_v2_msg(&mut frame, MavHeader::default(), &heartbeat).unwrap();
        fc.write_all(&frame).unwrap();
        while link.info.lock().unwrap().rx_msgs == 0 {
            assert!(Instant::now() < until, "heartbeat not received");
            std::thread::sleep(Duration::from_millis(20));
        }
        link.send(b"ok");
        assert_eq!(fc.read(&mut buf).unwrap(), 2);
        link.close();
    }

    #[test]
    fn sequence_gaps_after_the_warmup_are_loss() {
        let t0 = Instant::now();
        let mut seq = Sequence::new(t0);
        let h = |system_id, sequence| MavHeader {
            system_id,
            component_id: 1,
            sequence,
        };
        // Old buffered data, then the live data: the jump is not loss.
        assert_eq!(seq.lost(&h(1, 10), t0), 0);
        assert_eq!(seq.lost(&h(1, 150), t0 + Duration::from_millis(300)), 0);
        let live = t0 + SEQUENCE_WARMUP;
        assert_eq!(seq.lost(&h(1, 151), live), 0);
        assert_eq!(seq.lost(&h(1, 154), live), 2);
        // Each source has its own sequence, and the number wraps at 255.
        assert_eq!(seq.lost(&h(2, 255), live), 0);
        assert_eq!(seq.lost(&h(2, 1), live), 1);
    }

    #[test]
    fn link_samples_give_rates_and_recent_loss() {
        let t0 = Instant::now();
        let mut i = LinkInfo::default();
        i.sample(t0);
        assert!(i.rate().is_none());
        (i.rx_msgs, i.lost_msgs, i.rx_bytes) = (90, 10, 2000);
        i.sample(t0 + Duration::from_millis(500));
        assert!(i.rate().is_none(), "no sample before a second");
        i.sample(t0 + Duration::from_secs(2));
        let r = i.rate().unwrap();
        assert_eq!((r.msgs, r.lost, r.rx_bytes), (45.0, 5.0, 1000.0));
        assert_eq!(r.loss_pct(), 10.0);
        i.sample(t0 + Duration::from_secs(3));
        // The last second had no traffic: no loss, and the loss of the two seconds is the loss of the first.
        assert_eq!(i.recent_loss_pct(1), None);
        assert_eq!(i.recent_loss_pct(10), Some(10.0));
        for n in 4..400 {
            i.sample(t0 + Duration::from_secs(n));
        }
        assert_eq!(i.history.len(), HISTORY);
    }

    #[test]
    fn a_device_on_a_new_port_name_is_found_by_its_usb_identity() {
        let id = |pid, interface| UsbId {
            vid: 0x1209,
            pid,
            serial: "2F003F001651303437373535".into(),
            interface: Some(interface),
        };
        let port = |name: &str, usb: UsbId| PortInfo {
            name: name.into(),
            label: String::new(),
            autoconnect_baud: Some(115200),
            bootloader: false,
            flight_controller: true,
            usb: Some(usb),
        };
        let link = id(0x5740, 0);
        // After a firmware flash the kernel gave the next free names, because ttyACM0 was still open.
        let gone = [port("/dev/ttyACM1", id(0x5740, 0)), port("/dev/ttyACM2", id(0x5740, 2))];
        assert_eq!(device_port("/dev/ttyACM0", &link, &gone), Some("/dev/ttyACM1".into()));
        // Or the name stays, but another interface of the board has it now.
        let taken = [port("/dev/ttyACM0", id(0x5740, 0)), port("/dev/ttyACM1", id(0x5740, 2))];
        assert_eq!(device_port("/dev/ttyACM1", &link, &taken), Some("/dev/ttyACM0".into()));
        // The device is still on its port.
        assert_eq!(device_port("/dev/ttyACM0", &link, &taken), None);
        // The bootloader has another product ID: the link waits for the firmware.
        assert_eq!(
            device_port("/dev/ttyACM0", &link, &[port("/dev/ttyACM1", id(0x5741, 0))]),
            None
        );
    }

    /// The other end of the pseudo-terminal is never read, as a USB interface without a protocol.
    #[cfg(unix)]
    #[test]
    fn a_serial_send_does_not_wait_for_a_device_that_takes_no_data() {
        use serialport::SerialPort;
        let (_device, port) = serialport::TTYPort::pair().unwrap();
        let kind = LinkKind::Serial {
            port: port.name().unwrap(),
            baud: 115200,
        };
        let (_reader, mut w) = open(&kind).unwrap();
        let frame = [0u8; 280];
        let mut slowest = Duration::ZERO;
        let full = (0..10_000).any(|_| {
            let start = Instant::now();
            let failed = w.write_all(&frame).is_err();
            slowest = slowest.max(start.elapsed());
            failed
        });
        assert!(full, "the buffer never got full");
        assert!(slowest < Duration::from_millis(50), "a write waited {slowest:?}");
        assert!(w.flush().is_ok());
    }

    #[test]
    fn parses_legacy_addresses() {
        assert_eq!(
            LinkKind::parse("udpin:0.0.0.0:14550"),
            Some(LinkKind::UdpListen { port: 14550 })
        );
        assert_eq!(
            LinkKind::parse("serial:/dev/ttyACM0:57600"),
            Some(LinkKind::Serial {
                port: "/dev/ttyACM0".into(),
                baud: 57600
            })
        );
        assert_eq!(
            LinkKind::parse("serial:COM3:115200"),
            Some(LinkKind::Serial {
                port: "COM3".into(),
                baud: 115200
            })
        );
        assert_eq!(
            LinkKind::parse("tcpout:127.0.0.1:5760"),
            Some(LinkKind::Tcp {
                address: "127.0.0.1:5760".into()
            })
        );
        assert_eq!(LinkKind::parse("bogus"), None);
    }

    #[test]
    fn autoconnect_skips_bootloaders_and_unknown_adapters() {
        assert_eq!(classify(0x26ac, 0x0032, "PX4 FMU v5.x"), Some(115200));
        assert_eq!(classify(0x26ac, 0x0032, "PX4 BL FMU v5.x"), None);
        assert_eq!(classify(0x2dae, 0x1016, "CubeOrange-BL"), None);
        assert_eq!(classify(0x0403, 0x6015, "FT231X USB UART"), Some(57600));
        assert_eq!(classify(0x0403, 0x6001, "FT232R USB UART"), None);
        assert_eq!(classify(0x10c4, 0xea60, "RFD900x radio"), Some(57600));
    }

    #[cfg(unix)]
    #[test]
    fn serial_link_receives_and_reports_unplug() {
        use serialport::SerialPort;

        // A pseudo-terminal pair stands in for a USB flight controller.
        let (mut device, host) = serialport::TTYPort::pair().unwrap();
        let path = host.name().unwrap();
        let (tx, rx) = std::sync::mpsc::channel();
        let link = LinkHandle::spawn(
            1,
            LinkKind::Serial {
                port: path.clone(),
                baud: 57600,
            },
            false,
            Box::new(move |h, m| tx.send((h, m)).is_ok()),
        );

        let mut frame = Vec::new();
        let hb = MavMessage::HEARTBEAT(Default::default());
        mavlink::write_versioned_msg(&mut frame, mavlink::MavlinkVersion::V2, MavHeader::default(), &hb).unwrap();
        let deadline = Instant::now() + Duration::from_secs(3);
        loop {
            assert!(Instant::now() < deadline, "no message over serial");
            // Fails until the link has opened its end.
            let _ = device.write_all(&frame);
            if rx.recv_timeout(Duration::from_millis(100)).is_ok() {
                break;
            }
        }

        drop(host);
        drop(device);
        let deadline = Instant::now() + Duration::from_secs(3);
        while !matches!(link.info.lock().unwrap().state, LinkState::Failed(_)) {
            assert!(Instant::now() < deadline, "unplug not detected");
            std::thread::sleep(Duration::from_millis(20));
        }
    }

    #[test]
    fn udp_link_reconnects_after_port_frees_up() {
        // Occupy the port so the first open fails with a clear message, then free it.
        let blocker = UdpSocket::bind("0.0.0.0:24600").unwrap();
        let (tx, rx) = std::sync::mpsc::channel();
        let link = LinkHandle::spawn(
            1,
            LinkKind::UdpListen { port: 24600 },
            false,
            Box::new(move |h, m| tx.send((h, m)).is_ok()),
        );
        let deadline = Instant::now() + Duration::from_secs(3);
        while !matches!(link.info.lock().unwrap().state, LinkState::Failed(_)) {
            assert!(Instant::now() < deadline);
            std::thread::sleep(Duration::from_millis(20));
        }
        assert!(matches!(&link.info.lock().unwrap().state, LinkState::Failed(m) if m.contains("already used")));
        drop(blocker);

        let vehicle = UdpSocket::bind("127.0.0.1:0").unwrap();
        let hb = MavMessage::HEARTBEAT(Default::default());
        let mut frame = Vec::new();
        mavlink::write_versioned_msg(&mut frame, mavlink::MavlinkVersion::V2, MavHeader::default(), &hb).unwrap();
        let deadline = Instant::now() + Duration::from_secs(6);
        loop {
            assert!(Instant::now() < deadline, "link never recovered");
            vehicle.send_to(&frame, "127.0.0.1:24600").unwrap();
            if rx.recv_timeout(Duration::from_millis(100)).is_ok() {
                break;
            }
        }
        assert_eq!(link.info.lock().unwrap().state, LinkState::Open);
    }
}
