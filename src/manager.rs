//! Owns the links and every vehicle's protocol state; the UI talks to it through [`Manager::send`].

use std::collections::{BTreeMap, HashMap, HashSet};
use std::path::PathBuf;
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use eframe::egui;
use mavlink::dialects::ardupilotmega::{self as apm, MavCmd, MavMessage, MavResult, MavSeverity};
use mavlink::{MavHeader, MavlinkVersion, Message};

use crate::calibration::{CalState, Calibration, Sensor};
use crate::comms::{self, LinkHandle, LinkInfo, LinkKind, PortInfo};
use crate::joystick::{self, ButtonAction, Joystick, Sticks};
use crate::logs::Logs;
use crate::mission::{Kind, Outcome, PlanItem, Transfer};
use crate::param_meta::MetaMap;
use crate::param_meta::Px4Docs;
use crate::params::{ParamStore, WriteState};
use crate::vehicle::{Firmware, Target, Vehicle};

const HEARTBEAT_PERIOD: Duration = Duration::from_secs(1);
/// SYSTEM_TIME older than this, with heartbeats: the link was lost, or the vehicle restarted.
const TIME_STALE: Duration = Duration::from_secs(3);
const TICK: Duration = Duration::from_millis(100);
const PORT_SCAN_PERIOD: Duration = Duration::from_secs(1);
/// A port must exist this long before autoconnect opens it, so a booting board can leave its bootloader.
const PORT_SETTLE: Duration = Duration::from_millis(1500);
const UDP_DEFAULT_PORT: u16 = 14550;
/// A vehicle that lost its link while disarmed is removed after this time. One that was armed stays until the
/// operator removes it.
/// The motor test of a Betaflight board stops when the UI did not ask for it for this time.
const MOTOR_TEST_HOLD: Duration = Duration::from_millis(300);
const LOST_REMOVE_AFTER: Duration = Duration::from_secs(60);
const ARDUPILOT_STREAM_HZ: u16 = 4;
const GCS_SYSTEM_ID: u8 = 255;
/// A radio without a heartbeat for this time is removed.
const RADIO_TIMEOUT: Duration = Duration::from_secs(10);
const GCS_COMPONENT_ID: u8 = 190;
const MANUAL_CONTROL_PERIOD: Duration = Duration::from_millis(50);
const TRAFFIC_TIMEOUT: Duration = Duration::from_secs(15);
const CAMERA_POLL: Duration = Duration::from_secs(2);
/// CAMERA_INFORMATION requests before the GCS decides that there is no camera.
const CAMERA_TRIES: u8 = 5;
const CAMERA_INFORMATION: f32 = 259.0;
const CAMERA_CAPTURE_STATUS: f32 = 262.0;
/// A flight controller port without MAVLink for this time gets an MSP probe. ArduPilot and PX4 send MAVLink on USB
/// at once.
const MSP_PROBE_AFTER: Duration = Duration::from_secs(3);

pub enum VehicleCmd {
    Arm(bool),
    SetMode(u32),
    Takeoff(f32),
    Land,
    ReturnHome,
    StartMission,
    RequestParams,
    SetParam(String, f64),
    Upload(Kind, Vec<PlanItem>),
    Download(Kind),
    Clear(Kind),
    Calibrate(Sensor),
    CalibrationNext,
    /// ArduPilot compass: save the offsets of the calibration.
    AcceptCalibration,
    CancelCalibration,
    Reboot {
        bootloader: bool,
    },
    /// A COMMAND_LONG with the given parameters.
    Command(MavCmd, [f32; 7]),
    ListLogs,
    /// Logs and the files to save them to, downloaded one after the other.
    DownloadLogs(Vec<(u16, PathBuf)>),
    CancelLog,
    EraseLogs,
    /// Reads the RAM information once (ArduPilot).
    ReadMemory,
}

pub enum Command {
    Vehicle(u8, VehicleCmd),
    AddLink(LinkKind),
    /// Experimental: open the ESC pass-through on the serial link of this vehicle and read the AM32 settings.
    /// MAVLink on that link pauses until [`Command::EscDisconnect`].
    EscConnect(u8),
    /// Motor test of this Betaflight vehicle: the value of each motor (1000 to 2000). Send it again at least each
    /// 300 ms; without it the board thread stops all motors.
    BetaflightMotors(u8, Vec<u16>),
    /// Writes mode range slots (by index) and a new channel map to this Betaflight vehicle, then saves them.
    BetaflightModes(
        u8,
        Vec<(u8, crate::msp::ModeRange)>,
        Vec<(u8, crate::msp::Adjustment)>,
        Option<Vec<u8>>,
    ),
    /// A Blackbox action on this Betaflight vehicle.
    BetaflightBlackbox(u8, BlackboxCmd),
    /// Runs CLI lines on this Betaflight vehicle (a text setting, the `aux` or `led` lines of a backup) and saves.
    BetaflightCli(u8, Vec<String>),
    /// Saves the settings of this Betaflight vehicle (CLI `diff all`) and restarts it into its DFU bootloader. The
    /// answer is the settings text.
    BetaflightBootloader(u8, Sender<Result<String, String>>),
    /// Read the settings of the connected ESCs again.
    ReadEscs,
    /// Write AM32 ESC settings to the connected ESCs, then show them as read back.
    WriteEscs(Vec<crate::esc::Job>),
    /// Highly experimental: flash a BLHeli_S or Bluejay file into one connected ESC (by its index).
    FlashEsc(u8, Box<crate::esc::SilabsFirmware>),
    EscDisconnect,
    RemoveLink(u32),
    SetAutoconnect {
        usb: bool,
        udp: bool,
    },
    /// Closes every serial link and keeps them closed, so the firmware flasher can own the port.
    PauseSerial(bool),
    /// Sends the gamepad to this vehicle as MANUAL_CONTROL, or stops with `None`.
    Joystick(Option<u8>),
    /// The action of each gamepad button, in the order of [`joystick::BUTTONS`].
    JoystickButtons(Vec<ButtonAction>),
    /// One RTCM3 frame for the GPS of every vehicle.
    Rtcm(Vec<u8>),
    /// Removes a vehicle and everything known about it.
    Forget(u8),
    /// Reads all settings of the telemetry radio with this system ID.
    RadioRead(u8),
    /// Writes one setting of the telemetry radio with this system ID.
    RadioSet(u8, String, f64),
    /// Closes all links and ends the manager. The sender is dropped when all ports are closed.
    Shutdown(Sender<()>),
}

/// Everything known about one vehicle.
#[derive(Default)]
pub struct VehicleCtx {
    pub vehicle: Vehicle,
    /// Different for each vehicle that had this system ID: a new vehicle with the ID of a lost one gets a new entry.
    pub generation: u64,
    /// The link that the vehicle's heartbeats came on.
    pub link: u32,
    pub params: ParamStore,
    pub mission_busy: Option<&'static str>,
    /// The mission the vehicle holds, as last uploaded or downloaded.
    pub vehicle_mission: Vec<PlanItem>,
    /// Bumped whenever `vehicle_mission`, `vehicle_fence` or `vehicle_rally` is replaced.
    pub mission_rev: u64,
    pub vehicle_fence: Vec<PlanItem>,
    pub vehicle_rally: Vec<PlanItem>,
    /// Lists to download when the current transfer ends, last first.
    queued: Vec<Kind>,
    pub calibration: Option<Calibration>,
    pub logs: Logs,
    /// The parameter documentation of a PX4 vehicle, or of the settings of a Betaflight board.
    pub px4_docs: Px4Docs,
    /// The modes, ranges and channel map of a Betaflight board.
    pub betaflight_modes: Option<crate::betaflight::Modes>,
    /// The flash chip and the SD card of a Betaflight board, as last read.
    pub blackbox_storage: Option<crate::msp::Storage>,
    /// A flash download: the bytes read and the bytes to read.
    pub blackbox_progress: Option<(u32, u32)>,
    /// The RAM of an ArduPilot vehicle, read when the setup summary shows.
    pub memory: crate::sensors::MemoryRead,
    transfer: Option<Transfer>,
    camera_poll: Option<Instant>,
    camera_tries: u8,
}

impl VehicleCtx {
    fn start_transfer(&mut self, (t, first): (Transfer, MavMessage)) -> Option<MavMessage> {
        if self.transfer.is_some() {
            self.vehicle.log(
                MavSeverity::MAV_SEVERITY_WARNING,
                "Mission transfer already in progress",
            );
            return None;
        }
        self.mission_busy = Some(t.label());
        self.transfer = Some(t);
        Some(first)
    }

    /// Returns the first message of the next queued download.
    fn finish_transfer(&mut self, outcome: Outcome, now: Instant) -> Option<MavMessage> {
        let kind = self
            .transfer
            .take()
            .map_or(Kind::MAV_MISSION_TYPE_MISSION, |t| t.kind());
        self.mission_busy = None;
        let name = match kind {
            Kind::MAV_MISSION_TYPE_FENCE => "Fence",
            Kind::MAV_MISSION_TYPE_RALLY => "Rally points",
            _ => "Mission",
        };
        let stored = match outcome {
            Outcome::Uploaded(items) => Some((items, "uploaded")),
            Outcome::Downloaded(items) => Some((items, "downloaded")),
            Outcome::Cleared => Some((Vec::new(), "cleared")),
            Outcome::Failed(why) => {
                self.vehicle.log(MavSeverity::MAV_SEVERITY_ERROR, why);
                None
            }
        };
        if let Some((items, verb)) = stored {
            self.vehicle
                .log(MavSeverity::MAV_SEVERITY_INFO, format!("{name} {verb}"));
            *match kind {
                Kind::MAV_MISSION_TYPE_FENCE => &mut self.vehicle_fence,
                Kind::MAV_MISSION_TYPE_RALLY => &mut self.vehicle_rally,
                _ => &mut self.vehicle_mission,
            } = items;
            self.mission_rev += 1;
        }
        let next = self.queued.pop()?;
        let target = self.vehicle.target?;
        let ardupilot = self.vehicle.firmware == Firmware::ArduPilot;
        self.start_transfer(Transfer::download(next, target, ardupilot, now))
    }
}

#[derive(Clone)]
pub struct LinkView {
    pub id: u32,
    pub kind: LinkKind,
    pub auto: bool,
    pub info: LinkInfo,
}

/// State shared between the worker thread and the UI.
#[derive(Default)]
pub struct Shared {
    pub vehicles: BTreeMap<u8, VehicleCtx>,
    pub links: Vec<LinkView>,
    pub ports: Vec<PortInfo>,
    pub warnings: Vec<String>,
    pub autoconnect_usb: bool,
    pub udp_listen: bool,
    pub serial_paused: bool,
    /// Last message of each kind per (system, component), for the inspector.
    pub inspector: BTreeMap<(u8, u8, &'static str), Inspected>,
    /// ADS-B traffic by ICAO address.
    pub traffic: BTreeMap<u32, Traffic>,
    /// The connected gamepad and its sticks.
    pub gamepad: Option<(String, Sticks)>,
    pub joystick_target: Option<u8>,
    pub esc: crate::esc::State,
    /// DroneBridge and other telemetry radios (component 68) by system ID.
    pub radios: BTreeMap<u8, crate::radio::Radio>,
}

impl Shared {
    /// The link is the USB port of a flight controller, not a telemetry radio or a network link. Only there the
    /// bootloader comes up on the same cable after a reboot, and only there the ESC pass-through is fast and safe.
    pub fn on_usb(&self, link: u32) -> bool {
        self.links.iter().find(|l| l.id == link).is_some_and(|l| match &l.kind {
            LinkKind::Serial { port, .. } => self.ports.iter().any(|p| &p.name == port && p.flight_controller),
            _ => false,
        })
    }
}

pub struct Inspected {
    pub count: u64,
    /// Messages per second over the last complete window.
    pub hz: f32,
    pub last_at: Instant,
    pub msg: MavMessage,
    window_start: Instant,
    window_count: u32,
}

pub struct Traffic {
    pub callsign: String,
    pub lat: f64,
    pub lon: f64,
    pub alt_m: f32,
    pub heading_deg: f32,
    pub at: Instant,
}

enum Event {
    /// A message and the ID of the link it came on.
    Mav(u32, MavHeader, Box<MavMessage>),
    Ui(Command),
}

pub struct Manager {
    pub shared: Arc<Mutex<Shared>>,
    tx: Sender<Event>,
}

pub struct LinkSettings {
    pub autoconnect_usb: bool,
    pub udp_listen: bool,
    pub manual: Vec<LinkKind>,
}

impl Manager {
    pub fn start(ctx: egui::Context, settings: LinkSettings) -> Self {
        let shared = Arc::new(Mutex::new(Shared {
            autoconnect_usb: settings.autoconnect_usb,
            udp_listen: settings.udp_listen,
            warnings: comms::diagnostics(),
            ..Default::default()
        }));
        let (tx, rx) = mpsc::channel();
        let mut worker = Worker::new(shared.clone(), ctx, tx.clone());
        for kind in settings.manual {
            worker.add_link(kind, false);
        }
        std::thread::spawn(move || worker.run(rx));
        Self { shared, tx }
    }

    pub fn send(&self, cmd: Command) {
        let _ = self.tx.send(Event::Ui(cmd));
    }

    /// Closes all links, so that serial ports are free for other programs. Waits at most `timeout`.
    pub fn shutdown(&self, timeout: Duration) {
        let (done, wait) = mpsc::channel();
        self.send(Command::Shutdown(done));
        let _ = wait.recv_timeout(timeout);
    }

    /// A sender for other threads.
    pub fn sender(&self) -> CommandSender {
        CommandSender(self.tx.clone())
    }
}

#[derive(Clone)]
pub struct CommandSender(Sender<Event>);

impl CommandSender {
    pub fn send(&self, cmd: Command) {
        let _ = self.0.send(Event::Ui(cmd));
    }
}

struct Worker {
    shared: Arc<Mutex<Shared>>,
    ctx: egui::Context,
    tx: Sender<Event>,
    links: Vec<LinkHandle>,
    next_link_id: u32,
    /// The last `VehicleCtx::generation` given.
    generation: u64,
    port_first_seen: HashMap<String, Instant>,
    /// The USB device of each manual serial link, so that the link follows its device to a new port name.
    link_usb: HashMap<u32, comms::UsbId>,
    /// Ports the user closed; autoconnect skips them until they are unplugged.
    ignored_ports: HashSet<String>,
    last_scan: Option<Instant>,
    /// Links of Betaflight boards that can restart after a CLI session, and until when their port can be away.
    restarts: HashMap<u32, Instant>,
    last_heartbeat: Option<Instant>,
    sequence: u8,
    /// Manual serial links closed by [`Command::PauseSerial`], reopened when it ends.
    paused_links: Vec<(LinkKind, Option<comms::UsbId>)>,
    joystick: Option<Joystick>,
    last_manual: Option<Instant>,
    button_actions: Vec<ButtonAction>,
    last_buttons: u16,
    rtcm_sequence: u8,
    /// The steps for the ESC session thread, while it runs.
    esc: Option<Sender<EscStep>>,
    /// The link of the ESC session and its thread.
    esc_thread: Option<(u32, std::thread::JoinHandle<()>)>,
    /// The MSP probe or Betaflight board thread of each link that has one.
    boards: HashMap<u32, BoardThread>,
    /// The link of the board whose thread runs the ESC session, from the request on.
    esc_board: Option<u32>,
}

/// The Blackbox actions on a Betaflight board.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BlackboxCmd {
    /// Read the state of the flash and of the SD card.
    Summary,
    /// Copy the logs in the flash into a `.bbl` file.
    Download,
    /// Erase the flash.
    Erase,
    /// Restart the board as a USB drive, which shows the logs on the SD card.
    MassStorage,
}

enum BoardCmd {
    /// Run an ESC session with these steps.
    Esc(Receiver<EscStep>),
    /// Save the settings and restart into the DFU bootloader. The board thread ends after it.
    Bootloader(Sender<Result<String, String>>),
    /// Calibrate the accelerometer (level) or the compass.
    Calibrate(Sensor),
    /// Read all settings with the CLI.
    ReadSettings,
    /// Write one setting. The thread collects the settings that come together, then saves them with one restart.
    SetSetting(String, f64),
    /// Spin the motors with these values (1000 to 2000) for the next 300 ms.
    MotorTest(Vec<u16>),
    /// Write mode range slots (by index) and a channel map, then save them.
    WriteModes(
        Vec<(u8, crate::msp::ModeRange)>,
        Vec<(u8, crate::msp::Adjustment)>,
        Option<Vec<u8>>,
    ),
    Blackbox(BlackboxCmd),
    Cli(Vec<String>),
}

/// Copies the used part of the flash into `<data folder>/blackbox/<board>_<time>.bbl` and returns the path.
fn blackbox_download(
    port: &mut crate::comms::RawPort,
    board: &crate::betaflight::Board,
    mut progress: impl FnMut(u32, u32),
) -> Result<String, String> {
    let used = match crate::betaflight::read_storage(port)?.flash {
        Some((_, _, used)) if used > 0 => used,
        Some(_) => return Err("The flash has no logs.".into()),
        None => return Err("The board has no flash. Use the SD card as a USB drive.".into()),
    };
    progress(0, used);
    let data = crate::betaflight::download_flash(port, used, |done| progress(done, used))?;
    let dir = crate::diag::data_dir()
        .ok_or("Oxide found no folder for the log.")?
        .join("blackbox");
    let secs = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    let name = if board.board.board.is_empty() {
        &board.board.id
    } else {
        &board.board.board
    };
    let path = dir.join(format!("{name}_{secs}.bbl"));
    std::fs::create_dir_all(&dir)
        .and_then(|()| std::fs::write(&path, data))
        .map_err(|e| format!("Cannot save {}: {e}", path.display()))?;
    Ok(path.display().to_string())
}

struct BoardThread {
    tx: Sender<BoardCmd>,
    /// None after the thread has ended and was joined. The thread returns true for a Betaflight board.
    thread: Option<std::thread::JoinHandle<bool>>,
}

enum EscStep {
    Read,
    Write(Vec<crate::esc::Job>, std::path::PathBuf),
    Flash(u8, Box<crate::esc::SilabsFirmware>),
}

pub fn command(target: Target, command: MavCmd, p: [f32; 7]) -> MavMessage {
    MavMessage::COMMAND_LONG(apm::COMMAND_LONG_DATA {
        param1: p[0],
        param2: p[1],
        param3: p[2],
        param4: p[3],
        param5: p[4],
        param6: p[5],
        param7: p[6],
        command,
        target_system: target.system,
        target_component: target.component,
        confirmation: 0,
    })
}

fn set_mode(target: Target, firmware: Firmware, custom_mode: u32) -> MavMessage {
    let custom_enabled = apm::MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED.bits() as f32;
    let p = match firmware {
        Firmware::Px4 => [
            custom_enabled,
            ((custom_mode >> 16) & 0xff) as f32,
            (custom_mode >> 24) as f32,
            0.0,
            0.0,
            0.0,
            0.0,
        ],
        _ => [custom_enabled, custom_mode as f32, 0.0, 0.0, 0.0, 0.0, 0.0],
    };
    command(target, MavCmd::MAV_CMD_DO_SET_MODE, p)
}

impl Worker {
    fn run(mut self, rx: Receiver<Event>) {
        // gilrs must live on the thread that polls it.
        self.joystick = Joystick::open();
        loop {
            match rx.recv_timeout(TICK) {
                // A link that was just closed can still deliver; its vehicles must not come back.
                Ok(Event::Mav(link, header, msg)) => {
                    if self.links.iter().any(|l| l.id == link) {
                        self.on_mav(link, &header, &msg)
                    }
                }
                Ok(Event::Ui(Command::Shutdown(done))) => {
                    self.end_esc(|_| true);
                    for link in self.links.drain(..) {
                        link.close();
                    }
                    drop(done);
                    return;
                }
                Ok(Event::Ui(cmd)) => self.on_command(cmd),
                Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => return,
            }
            self.tick();
        }
    }

    fn new(shared: Arc<Mutex<Shared>>, ctx: egui::Context, tx: Sender<Event>) -> Self {
        Worker {
            shared,
            ctx,
            tx,
            links: Vec::new(),
            next_link_id: 1,
            generation: 0,
            port_first_seen: HashMap::new(),
            link_usb: HashMap::new(),
            ignored_ports: HashSet::new(),
            last_scan: None,
            restarts: HashMap::new(),
            last_heartbeat: None,
            sequence: 0,
            paused_links: Vec::new(),
            joystick: None,
            last_manual: None,
            button_actions: Vec::new(),
            last_buttons: 0,
            rtcm_sequence: 0,
            esc: None,
            esc_thread: None,
            boards: HashMap::new(),
            esc_board: None,
        }
    }

    /// Ends the ESC session if `on` is true for its link, and waits for its thread. The session must send the
    /// exit of the pass-through while the link is open, else the flight controller stays in the pass-through and
    /// sends no MAVLink until a power cycle.
    fn end_esc(&mut self, on: impl Fn(u32) -> bool) {
        let ended: Vec<u32> = self.boards.keys().copied().filter(|l| on(*l)).collect();
        if !ended.is_empty() {
            // A board thread in an ESC session ends only after the session.
            if self.esc_board.is_some_and(|l| ended.contains(&l)) {
                self.esc = None;
                self.esc_board = None;
            }
            for link in ended {
                if let Some(BoardThread { tx, thread }) = self.boards.remove(&link) {
                    drop(tx);
                    if let Some(t) = thread {
                        let _ = t.join();
                    }
                }
            }
        }
        if self.esc_thread.as_ref().is_some_and(|(link, _)| on(*link)) {
            self.esc = None;
            if let Some((_, t)) = self.esc_thread.take() {
                let _ = t.join();
            }
        }
    }

    fn esc_fail(&self, e: &str) {
        self.shared.lock().unwrap().esc.outcome = Some(Err(e.to_string()));
        self.ctx.request_repaint();
    }

    fn esc_step(&mut self, step: EscStep) {
        let busy = self.shared.lock().unwrap().esc.running.is_some();
        match &self.esc {
            _ if busy => self.esc_fail("Wait until the ESC step is complete."),
            Some(tx) if tx.send(step).is_ok() => {
                let mut s = self.shared.lock().unwrap();
                s.esc.running = Some("Starting".into());
                s.esc.outcome = None;
            }
            _ => self.esc_fail("The ESCs are not connected."),
        }
    }

    /// Opens the ESC pass-through on the serial link of the vehicle in a thread, which keeps it open until the
    /// disconnect, a failed keep-alive or the end of the link.
    fn esc_connect(&mut self, system: u8) {
        // A session that failed to open or lost the ESCs has ended its thread, but its sender stays.
        let ended = {
            let s = self.shared.lock().unwrap();
            s.esc.connected.is_none() && s.esc.running.is_none()
        };
        if ended {
            self.esc = None;
        }
        if self.esc.is_some() {
            return self.esc_fail("The ESCs are connected already.");
        }
        let (link, usb, firmware) = {
            let s = self.shared.lock().unwrap();
            let v = s.vehicles.get(&system);
            let link = v.map(|v| v.link);
            (link, link.is_some_and(|l| s.on_usb(l)), v.map(|v| v.vehicle.firmware))
        };
        let Some(link) = self.links.iter().find(|l| Some(l.id) == link) else {
            return self.esc_fail("The vehicle has no link.");
        };
        if !usb {
            return self.esc_fail("Connect the flight controller by USB. A telemetry radio is too slow and not safe for ESC pass-through.");
        }
        if firmware == Some(Firmware::Betaflight) {
            // The board thread owns the port: it runs the session between its polls.
            let (tx, rx) = mpsc::channel();
            let sent = self
                .boards
                .get(&link.id)
                .is_some_and(|b| b.tx.send(BoardCmd::Esc(rx)).is_ok());
            if !sent {
                return self.esc_fail("The Betaflight board is not connected.");
            }
            self.esc = Some(tx);
            self.esc_board = Some(link.id);
            return self.notify().update(|s| {
                s.esc.running = Some("Starting".into());
                s.esc.outcome = None;
            });
        }
        let Some(port) = link.raw() else {
            return self.esc_fail("An ESC session already uses the link.");
        };
        let link = link.id;
        let (tx, rx) = mpsc::channel();
        self.esc = Some(tx);
        self.esc_board = None;
        let notify = self.notify();
        notify.update(|s| {
            s.esc.running = Some("Starting".into());
            s.esc.outcome = None;
        });
        self.esc_thread = Some((
            link,
            std::thread::spawn(move || {
                let mut port = port;
                esc_session(&mut port, Firmware::ArduPilot, system, &rx, &notify);
            }),
        ));
    }

    fn notify(&self) -> Notify {
        Notify {
            shared: self.shared.clone(),
            ctx: self.ctx.clone(),
        }
    }

    /// Asks a silent flight controller port for MSP, after it sent no MAVLink for some time. A port that is not
    /// Betaflight gets MAVLink from then on. Ends the board threads of links that are gone.
    fn manage_boards(&mut self, now: Instant) {
        self.boards.retain(|id, _| self.links.iter().any(|l| l.id == *id));
        let mut probe = Vec::new();
        for l in self
            .links
            .iter()
            .filter(|l| l.listen_first && !self.boards.contains_key(&l.id))
        {
            let info = l.info.lock().unwrap();
            let silent = info.state == comms::LinkState::Open
                && info.rx_msgs == 0
                && info.opened.is_some_and(|t| now - t >= MSP_PROBE_AFTER);
            drop(info);
            if silent && let Some(port) = l.raw() {
                probe.push((l.id, port));
            }
        }
        for (link, port) in probe {
            self.spawn_board(link, port);
        }
        for (id, board) in &mut self.boards {
            if board.thread.as_ref().is_some_and(|t| t.is_finished()) {
                let betaflight = board.thread.take().is_some_and(|t| t.join().unwrap_or(false));
                if !betaflight && let Some(l) = self.links.iter_mut().find(|l| l.id == *id) {
                    l.listen_first = false;
                }
            }
        }
    }

    /// Identifies the board on `port`. A Betaflight board becomes a vehicle; the thread then polls it and runs its
    /// ESC sessions until the board is lost or the manager drops its sender. The thread returns true for Betaflight.
    fn spawn_board(&mut self, link: u32, mut port: comms::RawPort) {
        use crate::betaflight;
        let (tx, rx) = mpsc::channel();
        self.generation += 1;
        let generation = self.generation;
        let notify = self.notify();
        let thread = std::thread::spawn(move || {
            let board = match betaflight::identify(&mut port) {
                Ok(b) => b,
                Err(e) => {
                    log::info!("Link {link}: no MSP answer ({e}), MAVLink from now on");
                    return false;
                }
            };
            if !board.is_betaflight() {
                log::info!("Link {link}: MSP firmware {}, not Betaflight", board.variant);
                return false;
            }
            log::info!("Link {link}: {board:?}");
            let now = Instant::now();
            let mut system = None;
            notify.update(|s| {
                // MSP has no system ID. The board takes the highest free one, away from the usual MAVLink IDs.
                system = (1..GCS_SYSTEM_ID).rev().find(|id| !s.vehicles.contains_key(id));
                if let Some(id) = system {
                    s.vehicles.insert(
                        id,
                        VehicleCtx {
                            vehicle: betaflight::vehicle(&board, now),
                            generation,
                            link,
                            ..Default::default()
                        },
                    );
                }
            });
            let Some(system) = system else {
                return true;
            };
            match betaflight::read_modes(&mut port) {
                Ok(modes) => notify.update(|s| {
                    if let Some(v) = s.vehicles.get_mut(&system) {
                        v.betaflight_modes = Some(modes);
                    }
                }),
                Err(e) => log::warn!("Link {link}: Betaflight modes not read: {e}"),
            }
            let (mut round, mut answered) = (0u32, Instant::now());
            // A calibration in the board: when it started and how long it takes.
            let mut calibrating: Option<(Instant, Duration)> = None;
            // The documentation of the settings as last read: the names of the values in the selection lists.
            let mut docs = Arc::new(MetaMap::new());
            // A command that came while the thread collected settings to write.
            let mut next = None;
            // The motor test: the values and when the UI sent them.
            let mut motor_test: Option<(Vec<u16>, Instant)> = None;
            let armed = || {
                notify
                    .shared
                    .lock()
                    .unwrap()
                    .vehicles
                    .get(&system)
                    .is_some_and(|v| v.vehicle.armed)
            };
            // Betaflight 4.5.4 and 2025.12 leave the CLI without a restart: the settings are read at once, after the
            // first poll has read the armed state.
            let mut read_soon = board.version >= (4, 5, 4);
            loop {
                if read_soon && round > 0 {
                    read_soon = false;
                    next.get_or_insert(BoardCmd::ReadSettings);
                }
                let cmd = match next.take() {
                    Some(c) => Ok(c),
                    None => rx.recv_timeout(betaflight::POLL),
                };
                match cmd {
                    Ok(BoardCmd::ReadSettings) => {
                        let result = if armed() {
                            Err("Disarm the vehicle.".to_string())
                        } else {
                            betaflight::read_settings(&mut port)
                        };
                        // The time of the restart does not count as lost.
                        answered = Instant::now() + betaflight::RESTART;
                        notify.update(|s| {
                            if let Some(v) = s.vehicles.get_mut(&system) {
                                match result {
                                    Ok((params, meta)) => {
                                        docs = Arc::new(meta);
                                        v.params.replace(params);
                                        v.px4_docs = Px4Docs::Ready(docs.clone());
                                    }
                                    Err(e) => v
                                        .vehicle
                                        .log(MavSeverity::MAV_SEVERITY_WARNING, format!("Settings not read: {e}")),
                                }
                            }
                        });
                    }
                    Ok(BoardCmd::MotorTest(values)) => motor_test = Some((values, Instant::now())),
                    Ok(BoardCmd::Cli(lines)) => {
                        // One command for each line: no line breaks or control characters.
                        let printable =
                            |l: &String| !l.is_empty() && l.chars().all(|c| c.is_ascii_graphic() || c == ' ');
                        let result = if armed() {
                            Err("Disarm the vehicle.".to_string())
                        } else if !lines.iter().all(printable) {
                            Err("Use letters, digits, spaces and signs only.".to_string())
                        } else {
                            betaflight::write_settings(&mut port, &lines)
                        };
                        let name = match lines.as_slice() {
                            [one] => one.clone(),
                            more => format!("{} CLI lines", more.len()),
                        };
                        answered = Instant::now() + betaflight::RESTART;
                        notify.update(|s| {
                            let Some(v) = s.vehicles.get_mut(&system) else { return };
                            let (errors, fresh) = result.unwrap_or_else(|e| (vec![e], None));
                            for e in &errors {
                                v.vehicle.log(MavSeverity::MAV_SEVERITY_WARNING, format!("{name}: {e}"));
                            }
                            if let Some((params, meta)) = fresh {
                                docs = Arc::new(meta);
                                v.params.replace(params);
                                v.px4_docs = Px4Docs::Ready(docs.clone());
                                if errors.is_empty() {
                                    v.vehicle.log(MavSeverity::MAV_SEVERITY_INFO, format!("{name} saved"));
                                }
                            }
                        });
                    }
                    Ok(BoardCmd::Blackbox(action)) => {
                        let log = |level, text: String| {
                            notify.update(|s| {
                                if let Some(v) = s.vehicles.get_mut(&system) {
                                    v.vehicle.log(level, text);
                                }
                            })
                        };
                        if action != BlackboxCmd::Summary && armed() {
                            log(
                                MavSeverity::MAV_SEVERITY_WARNING,
                                "Blackbox: disarm the vehicle.".into(),
                            );
                            continue;
                        }
                        let result = match action {
                            BlackboxCmd::Summary => Ok(()),
                            BlackboxCmd::Download => blackbox_download(&mut port, &board, |done, total| {
                                notify.update(|s| {
                                    if let Some(v) = s.vehicles.get_mut(&system) {
                                        v.blackbox_progress = (done < total).then_some((done, total));
                                    }
                                })
                            })
                            .map(|path| log(MavSeverity::MAV_SEVERITY_INFO, format!("Blackbox log saved: {path}"))),
                            BlackboxCmd::Erase => betaflight::erase_flash(&mut port)
                                .map(|()| log(MavSeverity::MAV_SEVERITY_INFO, "Blackbox flash erased".into())),
                            BlackboxCmd::MassStorage => {
                                let reply = crate::msp::ask(
                                    &mut port,
                                    crate::msp::REBOOT,
                                    &[crate::msp::REBOOT_MSC],
                                    Duration::from_secs(1),
                                );
                                answered = Instant::now() + betaflight::RESTART;
                                reply.map(|_| ())
                            }
                        };
                        if let Err(e) = result {
                            log(MavSeverity::MAV_SEVERITY_WARNING, format!("Blackbox: {e}"));
                        }
                        if action != BlackboxCmd::MassStorage {
                            let storage = betaflight::read_storage(&mut port).ok();
                            notify.update(|s| {
                                if let Some(v) = s.vehicles.get_mut(&system) {
                                    v.blackbox_storage = storage;
                                    v.blackbox_progress = None;
                                }
                            });
                        }
                    }
                    Ok(BoardCmd::WriteModes(ranges, adjustments, map)) => {
                        let result = if armed() {
                            Err("Disarm the vehicle.".to_string())
                        } else {
                            betaflight::write_modes(&mut port, &ranges, &adjustments, map.as_deref())
                        };
                        notify.update(|s| {
                            if let Some(v) = s.vehicles.get_mut(&system) {
                                match result {
                                    Ok(modes) => {
                                        v.betaflight_modes = Some(modes);
                                        v.vehicle.log(MavSeverity::MAV_SEVERITY_INFO, "Modes saved");
                                    }
                                    Err(e) => v
                                        .vehicle
                                        .log(MavSeverity::MAV_SEVERITY_WARNING, format!("Modes not saved: {e}")),
                                }
                            }
                        });
                    }
                    Ok(BoardCmd::SetSetting(name, value)) => {
                        let mut changes = vec![(name, value)];
                        // The UI sends the changes of one write together.
                        loop {
                            match rx.recv_timeout(Duration::from_millis(200)) {
                                Ok(BoardCmd::SetSetting(n, v)) => changes.push((n, v)),
                                Ok(other) => {
                                    next = Some(other);
                                    break;
                                }
                                Err(_) => break,
                            }
                        }
                        let mut lines = Vec::new();
                        notify.update(|s| {
                            if let Some(v) = s.vehicles.get_mut(&system) {
                                let current = |n: &str| v.params.params.get(n).map(|p| p.value);
                                lines = betaflight::commands(&changes, current, &docs);
                                for (n, _) in &changes {
                                    v.params.set_result(n, WriteState::Pending, None);
                                }
                            }
                        });
                        let result = if armed() {
                            Err("Disarm the vehicle.".to_string())
                        } else {
                            betaflight::write_settings(&mut port, &lines)
                        };
                        // The time of the restart does not count as lost.
                        answered = Instant::now() + betaflight::RESTART;
                        notify.update(|s| {
                            let Some(v) = s.vehicles.get_mut(&system) else { return };
                            let (errors, fresh) = match result {
                                Ok(written) => written,
                                Err(e) => (vec![e], None),
                            };
                            for e in &errors {
                                v.vehicle.log(MavSeverity::MAV_SEVERITY_WARNING, e.clone());
                            }
                            // The values that the board read back decide each outcome. The board can change more
                            // than the written settings: the simplified tuning sets the PIDs and filters.
                            let Some((params, meta)) = fresh else {
                                for (name, _) in &changes {
                                    let state = match v.params.params.get(name) {
                                        Some(p) if !errors.is_empty() => WriteState::Rejected(p.value),
                                        _ => WriteState::NoResponse,
                                    };
                                    v.params.set_result(name, state, None);
                                }
                                return;
                            };
                            docs = Arc::new(meta);
                            v.params.replace(params);
                            v.px4_docs = Px4Docs::Ready(docs.clone());
                            for (name, value) in &changes {
                                let state = match v.params.params.get(name).map(|p| p.value) {
                                    Some(now) if now == *value => WriteState::Written,
                                    Some(now) => WriteState::Rejected(now),
                                    None => WriteState::NoResponse,
                                };
                                v.params.set_result(name, state, None);
                            }
                        });
                    }
                    Ok(BoardCmd::Esc(steps)) => {
                        esc_session(&mut port, Firmware::Betaflight, system, &steps, &notify);
                        answered = Instant::now();
                    }
                    Ok(BoardCmd::Calibrate(sensor)) => {
                        let started = if armed() {
                            Err("Disarm the vehicle.".to_string())
                        } else {
                            betaflight::calibrate(&mut port, sensor)
                        };
                        let mut cal = Calibration::betaflight(sensor);
                        if let Err(e) = &started {
                            cal.state = CalState::Failed(e.clone());
                        }
                        notify.update(|s| {
                            if let Some(v) = s.vehicles.get_mut(&system) {
                                v.calibration = Some(cal);
                            }
                        });
                        calibrating = started.ok().map(|d| (Instant::now(), d));
                    }
                    Ok(BoardCmd::Bootloader(reply)) => {
                        let result = if armed() {
                            Err("Disarm the vehicle.".into())
                        } else {
                            betaflight::diff_and_bootloader(&mut port)
                        };
                        let restarted = result.is_ok();
                        let _ = reply.send(result);
                        if restarted {
                            break;
                        }
                    }
                    Err(RecvTimeoutError::Timeout) => {}
                    Err(RecvTimeoutError::Disconnected) => break,
                }
                // The motors turn only while the UI asks for it. An armed board gets no motor values.
                if let Some((values, at)) = &motor_test {
                    let stop = at.elapsed() > MOTOR_TEST_HOLD || armed();
                    let values = if stop { &vec![1000; 8] } else { values };
                    if let Err(e) = crate::msp::ask(
                        &mut port,
                        crate::msp::SET_MOTOR,
                        &crate::msp::set_motors(values),
                        betaflight::POLL,
                    ) {
                        log::warn!("Link {link}: motor test: {e}");
                    }
                    if stop {
                        motor_test = None;
                    }
                }
                match betaflight::poll(&mut port, round) {
                    Ok(sample) => {
                        answered = Instant::now();
                        let progress = calibrating.map(|(t, d)| t.elapsed().as_secs_f32() / d.as_secs_f32());
                        if progress.is_some_and(|p| p >= 1.0) {
                            calibrating = None;
                        }
                        notify.update(|s| {
                            if let Some(v) = s.vehicles.get_mut(&system) {
                                sample.apply(&mut v.vehicle, Instant::now());
                                if let (Some(p), Some(c)) = (progress, v.calibration.as_mut()) {
                                    c.progress = (p.min(1.0) * 100.0) as u8;
                                    if p >= 1.0 {
                                        c.state = CalState::Done;
                                        c.instruction = "Betaflight saved the calibration.".into();
                                    }
                                }
                            }
                        });
                    }
                    Err(e) => {
                        if answered.elapsed() >= betaflight::LOST_AFTER {
                            log::warn!("Link {link}: the Betaflight board does not answer: {e}");
                            break;
                        }
                    }
                }
                round = round.wrapping_add(1);
            }
            // An ESC request that came after the last poll gets an answer, else the ESC page waits for ever.
            if rx.try_recv().is_ok() {
                notify.update(|s| {
                    s.esc.running = None;
                    s.esc.outcome = Some(Err("The Betaflight board does not answer.".into()));
                });
            }
            true
        });
        self.boards.insert(
            link,
            BoardThread {
                tx,
                thread: Some(thread),
            },
        );
    }

    fn add_link(&mut self, kind: LinkKind, auto: bool) {
        let tx = self.tx.clone();
        let link = self.next_link_id;
        let deliver = Box::new(move |h, m| tx.send(Event::Mav(link, h, Box::new(m))).is_ok());
        // Saved links open before the first port scan, so the ports are scanned here.
        let listen_first = match &kind {
            LinkKind::Serial { port, .. } => comms::scan_ports()
                .iter()
                .any(|p| &p.name == port && p.flight_controller),
            _ => false,
        };
        let mut handle = LinkHandle::spawn(self.next_link_id, kind, auto, deliver);
        handle.listen_first = listen_first;
        self.links.push(handle);
        self.next_link_id += 1;
    }

    fn send(&mut self, msgs: impl IntoIterator<Item = MavMessage>) {
        for msg in msgs {
            let header = MavHeader {
                system_id: GCS_SYSTEM_ID as u32,
                component_id: GCS_COMPONENT_ID,
                sequence: self.sequence,
            };
            self.sequence = self.sequence.wrapping_add(1);
            let mut frame = Vec::with_capacity(280);
            if mavlink::write_versioned_msg(&mut frame, MavlinkVersion::V2, header, &msg).is_err() {
                continue;
            }
            for link in &self.links {
                link.send(&frame);
            }
        }
    }

    fn on_mav(&mut self, link: u32, header: &MavHeader, msg: &MavMessage) {
        let Ok(system) = u8::try_from(header.system_id) else {
            return;
        };
        let now = Instant::now();
        let mut out = Vec::new();
        {
            let mut s = self.shared.lock().unwrap();
            inspect(&mut s.inspector, system, header.component_id, msg, now);
            if let MavMessage::ADSB_VEHICLE(a) = msg {
                s.traffic.insert(
                    a.ICAO_address,
                    Traffic {
                        callsign: a.callsign.to_str().unwrap_or_default().trim().to_string(),
                        lat: a.lat as f64 / 1e7,
                        lon: a.lon as f64 / 1e7,
                        alt_m: a.altitude as f32 / 1000.0,
                        heading_deg: a.heading as f32 / 100.0,
                        at: now,
                    },
                );
            }
            // A DroneBridge air unit has the system ID of the vehicle. Its messages (COMMAND_ACK, AUTOPILOT_VERSION) go
            // only to the radio, not to the command, calibration, log and transfer handlers of the vehicle.
            if header.component_id == crate::radio::COMPONENT {
                out.extend(on_radio(&mut s, link, system, msg, now));
                drop(s);
                self.send(out);
                self.ctx.request_repaint_after(crate::FRAME);
                return;
            }
            let is_new_autopilot = match msg {
                MavMessage::HEARTBEAT(hb)
                    if hb.autopilot != apm::MavAutopilot::MAV_AUTOPILOT_INVALID
                        && hb.mavtype != apm::MavType::MAV_TYPE_GCS =>
                {
                    s.vehicles.get(&system).is_none_or(|v| is_other_vehicle(v, hb, link))
                }
                _ => false,
            };
            if is_new_autopilot {
                self.generation += 1;
                let replaced = s.vehicles.insert(
                    system,
                    VehicleCtx {
                        generation: self.generation,
                        link,
                        ..Default::default()
                    },
                );
                if replaced.is_some() {
                    if s.joystick_target == Some(system) {
                        s.joystick_target = None;
                    }
                    if let Some(v) = s.vehicles.get_mut(&system) {
                        v.vehicle.log(
                            MavSeverity::MAV_SEVERITY_WARNING,
                            "Another vehicle with this system ID connected. The data of the lost vehicle is removed.",
                        );
                    }
                }
            }
            let Some(v) = s.vehicles.get_mut(&system) else {
                return;
            };
            let from_target = v.vehicle.target.is_some_and(|t| t.component == header.component_id);
            let restarted = match msg {
                MavMessage::SYSTEM_TIME(t) => from_target && restarted(v.vehicle.uptime, t.time_boot_ms),
                _ => false,
            };
            // A reboot resets the stream rates, so SYSTEM_TIME can stop. Ask for it again to find the restart.
            let time_stale = matches!(msg, MavMessage::HEARTBEAT(_))
                && from_target
                && v.vehicle
                    .uptime
                    .is_some_and(|(_, at)| now.saturating_duration_since(at) > TIME_STALE);
            v.vehicle.apply(header, msg);
            let Some(target) = v.vehicle.target else {
                return;
            };
            if time_stale && !is_new_autopilot {
                out.extend(request_streams(v, target));
                let system_time = [2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
                out.push(command(target, MavCmd::MAV_CMD_REQUEST_MESSAGE, system_time));
            }
            if restarted && !is_new_autopilot {
                // A reboot can change parameters, for example the compass order.
                v.vehicle.log(
                    MavSeverity::MAV_SEVERITY_INFO,
                    "The vehicle restarted. Reading the parameters again.",
                );
                out.extend(
                    v.params
                        .request_all(target, v.vehicle.firmware == Firmware::ArduPilot, now),
                );
            }
            if let Some(c) = &mut v.calibration {
                c.handle(msg);
            }
            out.extend(v.logs.handle(msg, target, now));
            out.extend(v.px4_docs.handle(msg, target, now));
            out.extend(v.memory.handle(msg, now));
            if is_new_autopilot {
                out.extend(on_new_vehicle(v, target, now));
            }
            match msg {
                // Other components, for example a DroneBridge radio, have their own parameters.
                MavMessage::PARAM_VALUE(p) if header.component_id == target.component => {
                    if let Some(note) = v.params.handle(p, now) {
                        v.vehicle.log(MavSeverity::MAV_SEVERITY_WARNING, note);
                    }
                }
                // A vehicle without a camera refuses the discovery requests.
                MavMessage::COMMAND_ACK(a)
                    if a.command != MavCmd::MAV_CMD_REQUEST_MESSAGE
                        && !matches!(
                            a.result,
                            MavResult::MAV_RESULT_ACCEPTED | MavResult::MAV_RESULT_IN_PROGRESS
                        ) =>
                {
                    let cmd = format!("{:?}", a.command).replace("MAV_CMD_", "");
                    let result = format!("{:?}", a.result).replace("MAV_RESULT_", "");
                    v.vehicle
                        .log(MavSeverity::MAV_SEVERITY_WARNING, format!("{cmd} {result}"));
                }
                _ => {
                    if let Some(t) = &mut v.transfer {
                        let (reply, outcome) = t.handle(msg, now);
                        out.extend(reply);
                        if let Some(o) = outcome {
                            out.extend(v.finish_transfer(o, now));
                        }
                    }
                }
            }
        }
        self.send(out);
        self.ctx.request_repaint_after(crate::FRAME);
    }

    fn on_command(&mut self, cmd: Command) {
        match cmd {
            Command::AddLink(kind) => {
                // The port takes one link: the baud that the user selected replaces the autoconnect baud.
                self.links.retain(|l| !(l.auto && same_serial_port(&l.kind, &kind)));
                self.add_link(kind, false);
            }
            Command::EscConnect(system) => self.esc_connect(system),
            Command::BetaflightMotors(system, values) => {
                let link = self.shared.lock().unwrap().vehicles.get(&system).map(|v| v.link);
                if let Some(board) = link.and_then(|l| self.boards.get(&l)) {
                    let _ = board.tx.send(BoardCmd::MotorTest(values));
                }
            }
            Command::BetaflightCli(system, lines) => {
                let link = self.shared.lock().unwrap().vehicles.get(&system).map(|v| v.link);
                if let Some(board) = link.and_then(|l| self.boards.get(&l)) {
                    let _ = board.tx.send(BoardCmd::Cli(lines));
                }
            }
            Command::BetaflightBlackbox(system, action) => {
                let link = self.shared.lock().unwrap().vehicles.get(&system).map(|v| v.link);
                if let Some(board) = link.and_then(|l| self.boards.get(&l)) {
                    let _ = board.tx.send(BoardCmd::Blackbox(action));
                }
            }
            Command::BetaflightModes(system, ranges, adjustments, map) => {
                let link = self.shared.lock().unwrap().vehicles.get(&system).map(|v| v.link);
                if let Some(board) = link.and_then(|l| self.boards.get(&l)) {
                    let _ = board.tx.send(BoardCmd::WriteModes(ranges, adjustments, map));
                }
            }
            Command::BetaflightBootloader(system, reply) => {
                let link = self.shared.lock().unwrap().vehicles.get(&system).map(|v| v.link);
                let board = link.and_then(|l| self.boards.get(&l));
                let refused = if self.esc.is_some() {
                    Some("Disconnect the ESCs first.")
                } else if board.is_none_or(|b| b.tx.send(BoardCmd::Bootloader(reply.clone())).is_err()) {
                    Some("The Betaflight board is not connected.")
                } else {
                    None
                };
                if let Some(e) = refused {
                    let _ = reply.send(Err(e.into()));
                }
            }
            Command::ReadEscs => self.esc_step(EscStep::Read),
            Command::WriteEscs(jobs) => {
                let jobs: Vec<_> = jobs.into_iter().filter(|j| j.changes()).collect();
                if jobs.is_empty() {
                    return self.esc_fail("No setting changed.");
                }
                match crate::esc::save_backups(&jobs) {
                    Ok(dir) => self.esc_step(EscStep::Write(jobs, dir)),
                    Err(e) => self.esc_fail(&e),
                }
            }
            Command::FlashEsc(index, fw) => self.esc_step(EscStep::Flash(index, fw)),
            // Closing the channel ends the session.
            Command::EscDisconnect => self.esc = None,
            Command::Forget(id) => forget(&mut self.shared.lock().unwrap(), &[id]),
            Command::RadioRead(system) => {
                let out = self
                    .shared
                    .lock()
                    .unwrap()
                    .radios
                    .get_mut(&system)
                    .map(|r| r.params.request_all(radio_target(system), false, Instant::now()));
                self.send(out.into_iter().flatten());
            }
            Command::RadioSet(system, name, value) => {
                let out = self
                    .shared
                    .lock()
                    .unwrap()
                    .radios
                    .get_mut(&system)
                    .and_then(|r| r.params.set(radio_target(system), &name, value, Instant::now()));
                self.send(out);
            }
            // `run` handles it before this.
            Command::Shutdown(_) => {}
            Command::RemoveLink(id) => {
                self.end_esc(|link| link == id);
                for l in self.links.iter().filter(|l| l.id == id && l.auto) {
                    if let LinkKind::Serial { port, .. } = &l.kind {
                        self.ignored_ports.insert(port.clone());
                    }
                }
                self.links.retain(|l| l.id != id);
                self.link_usb.remove(&id);
            }
            Command::SetAutoconnect { usb, udp } => {
                let mut s = self.shared.lock().unwrap();
                s.autoconnect_usb = usb;
                s.udp_listen = udp;
            }
            Command::Joystick(target) => self.shared.lock().unwrap().joystick_target = target,
            Command::JoystickButtons(actions) => self.button_actions = actions,
            Command::Rtcm(frame) => {
                let msgs = crate::ntrip::to_mavlink(self.rtcm_sequence, &frame);
                self.rtcm_sequence = self.rtcm_sequence.wrapping_add(1);
                self.send(msgs);
            }
            Command::PauseSerial(pause) => {
                self.shared.lock().unwrap().serial_paused = pause;
                if pause {
                    let serial = |l: &LinkHandle| matches!(l.kind, LinkKind::Serial { .. });
                    let esc_serial: Vec<u32> = self.links.iter().filter(|l| serial(l)).map(|l| l.id).collect();
                    self.end_esc(|link| esc_serial.contains(&link));
                    let paused: Vec<_> = self
                        .links
                        .iter()
                        .filter(|l| serial(l) && !l.auto)
                        .map(|l| (l.kind.clone(), self.link_usb.remove(&l.id)))
                        .collect();
                    self.paused_links.extend(paused);
                    self.links.retain(|l| !serial(l));
                } else {
                    for (kind, usb) in std::mem::take(&mut self.paused_links) {
                        if let Some(usb) = usb {
                            self.link_usb.insert(self.next_link_id, usb);
                        }
                        self.add_link(kind, false);
                    }
                }
            }
            Command::Vehicle(system, cmd) => {
                let betaflight = {
                    let s = self.shared.lock().unwrap();
                    s.vehicles
                        .get(&system)
                        .filter(|v| v.vehicle.firmware == Firmware::Betaflight)
                        .map(|v| v.link)
                };
                // The port of a Betaflight board speaks MSP: no MAVLink goes to it.
                if let Some(link) = betaflight {
                    let board_cmd = match cmd {
                        VehicleCmd::Calibrate(sensor) => Some(BoardCmd::Calibrate(sensor)),
                        VehicleCmd::RequestParams => Some(BoardCmd::ReadSettings),
                        VehicleCmd::SetParam(name, value) => Some(BoardCmd::SetSetting(name, value)),
                        _ => None,
                    };
                    if let (Some(c), Some(board)) = (board_cmd, self.boards.get(&link)) {
                        if matches!(c, BoardCmd::ReadSettings | BoardCmd::SetSetting(..)) {
                            self.restarts
                                .insert(link, Instant::now() + crate::betaflight::RESTART * 2);
                        }
                        let _ = board.tx.send(c);
                    }
                    return;
                }
                let out = {
                    let mut s = self.shared.lock().unwrap();
                    match s.vehicles.get_mut(&system) {
                        Some(v) => vehicle_command(v, cmd, Instant::now()),
                        None => Vec::new(),
                    }
                };
                self.send(out);
            }
        }
        self.sync_links(Instant::now());
    }

    fn manage_ports(&mut self, now: Instant) {
        if self.last_scan.is_some_and(|t| now - t < PORT_SCAN_PERIOD) {
            return;
        }
        self.last_scan = Some(now);
        let ports = comms::scan_ports();
        self.port_first_seen
            .retain(|name, _| ports.iter().any(|p| &p.name == name));
        self.ignored_ports.retain(|name| ports.iter().any(|p| &p.name == name));
        for p in &ports {
            self.port_first_seen.entry(p.name.clone()).or_insert(now);
        }
        self.follow_moved_ports(&ports);

        let (usb, udp) = {
            let mut s = self.shared.lock().unwrap();
            s.ports = ports.clone();
            (s.autoconnect_usb && !s.serial_paused, s.udp_listen)
        };

        // Autoconnected serial links go away with their port, or when autoconnect is switched off. A Betaflight board
        // keeps its link while it restarts after a CLI session: the link opens the port again.
        self.restarts.retain(|_, until| now < *until);
        let restarts = &self.restarts;
        self.links.retain(|l| match &l.kind {
            LinkKind::Serial { port, .. } if l.auto => {
                usb && (ports.iter().any(|p| &p.name == port) || restarts.contains_key(&l.id))
            }
            LinkKind::UdpListen { port } if l.auto && *port == UDP_DEFAULT_PORT => udp,
            _ => true,
        });

        if udp
            && !self
                .links
                .iter()
                .any(|l| l.kind == LinkKind::UdpListen { port: UDP_DEFAULT_PORT })
        {
            self.add_link(LinkKind::UdpListen { port: UDP_DEFAULT_PORT }, true);
        }
        if usb {
            for p in &ports {
                let Some(baud) = p.autoconnect_baud else {
                    continue;
                };
                let settled = self
                    .port_first_seen
                    .get(&p.name)
                    .is_some_and(|t| now - *t >= PORT_SETTLE);
                let linked = self
                    .links
                    .iter()
                    .any(|l| matches!(&l.kind, LinkKind::Serial { port, .. } if port == &p.name));
                if settled && !linked && !self.ignored_ports.contains(&p.name) {
                    self.add_link(
                        LinkKind::Serial {
                            port: p.name.clone(),
                            baud,
                        },
                        true,
                    );
                }
            }
        }
    }

    /// Opens a manual serial link again on the new port name of its device. The link learns its device from the
    /// first scan that finds its port.
    fn follow_moved_ports(&mut self, ports: &[PortInfo]) {
        let mut moved = Vec::new();
        for l in self.links.iter().filter(|l| !l.auto) {
            let LinkKind::Serial { port, baud } = &l.kind else {
                continue;
            };
            let Some(id) = self.link_usb.get(&l.id) else {
                if let Some(usb) = ports.iter().find(|p| &p.name == port).and_then(|p| p.usb.clone()) {
                    self.link_usb.insert(l.id, usb);
                }
                continue;
            };
            let Some(new) = comms::device_port(port, id, ports) else {
                continue;
            };
            let used = self
                .links
                .iter()
                .any(|o| !o.auto && matches!(&o.kind, LinkKind::Serial { port, .. } if *port == new));
            if !used {
                moved.push((l.id, LinkKind::Serial { port: new, baud: *baud }));
            }
        }
        for (old, kind) in moved {
            self.links.retain(|l| l.id != old);
            // An autoconnect link on the new port gives way, as for a link that the user adds.
            self.links.retain(|l| !(l.auto && same_serial_port(&l.kind, &kind)));
            if let Some(usb) = self.link_usb.remove(&old) {
                self.link_usb.insert(self.next_link_id, usb);
            }
            self.add_link(kind, false);
        }
    }

    fn sync_links(&self, now: Instant) {
        let views = self
            .links
            .iter()
            .map(|l| {
                let mut info = l.info.lock().unwrap();
                info.sample(now);
                LinkView {
                    id: l.id,
                    kind: l.kind.clone(),
                    auto: l.auto,
                    info: info.clone(),
                }
            })
            .collect();
        self.shared.lock().unwrap().links = views;
    }

    fn tick(&mut self) {
        let now = Instant::now();
        self.manage_ports(now);
        self.manage_boards(now);
        self.sync_links(now);

        let mut out = Vec::new();
        if self.last_heartbeat.is_none_or(|t| now - t >= HEARTBEAT_PERIOD) {
            self.last_heartbeat = Some(now);
            out.push(MavMessage::HEARTBEAT(apm::HEARTBEAT_DATA {
                mavtype: apm::MavType::MAV_TYPE_GCS,
                autopilot: apm::MavAutopilot::MAV_AUTOPILOT_INVALID,
                system_status: apm::MavState::MAV_STATE_ACTIVE,
                mavlink_version: 3,
                ..Default::default()
            }));
            // Keeps link and vehicle timeouts on screen current without traffic.
            self.ctx.request_repaint_after(crate::FRAME);
        }
        {
            let mut s = self.shared.lock().unwrap();
            s.traffic.retain(|_, t| now - t.at < TRAFFIC_TIMEOUT);
            let expired: Vec<u8> = s
                .vehicles
                .iter()
                .filter(|(id, v)| is_expired(&v.vehicle, now) && s.esc.connected != Some(**id))
                .map(|(id, _)| *id)
                .collect();
            forget(&mut s, &expired);
            s.gamepad = self.joystick.as_mut().and_then(|j| j.poll());
            let manual_due = self.last_manual.is_none_or(|t| now - t >= MANUAL_CONTROL_PERIOD);
            if let (Some(system), Some((_, sticks)), true) = (s.joystick_target, s.gamepad.as_ref(), manual_due) {
                self.last_manual = Some(now);
                out.push(sticks.to_message(system));
            }
            let buttons = s.gamepad.as_ref().map_or(0, |(_, sticks)| sticks.buttons);
            let presses: Vec<usize> = joystick::pressed(self.last_buttons, buttons).collect();
            self.last_buttons = buttons;
            if let Some(v) = s.joystick_target.and_then(|system| s.vehicles.get_mut(&system)) {
                for i in presses {
                    let action = self.button_actions.get(i).cloned().unwrap_or_default();
                    if let Some(cmd) = button_command(&action, &v.vehicle) {
                        out.extend(vehicle_command(v, cmd, now));
                    }
                }
            }
            s.radios.retain(|_, r| now - r.last_seen < RADIO_TIMEOUT);
            for (system, r) in &mut s.radios {
                out.extend(r.params.tick(radio_target(*system), now).0);
            }
            for v in s.vehicles.values_mut() {
                let Some(target) = v.vehicle.target else {
                    continue;
                };
                out.extend(v.logs.tick(target, now));
                if v.vehicle.firmware == Firmware::Px4 && !v.params.loading() && !v.params.params.is_empty() {
                    out.extend(v.px4_docs.ask(target, now));
                }
                out.extend(v.px4_docs.tick(target, now));
                out.extend(v.memory.tick(now));
                out.extend(camera_poll(v, target, now));
                let (msgs, notes) = v.params.tick(target, now);
                out.extend(msgs);
                for n in notes {
                    v.vehicle.log(MavSeverity::MAV_SEVERITY_WARNING, n);
                }
                if let Some(t) = &mut v.transfer {
                    let (resend, outcome) = t.tick(now);
                    out.extend(resend);
                    if let Some(o) = outcome {
                        out.extend(v.finish_transfer(o, now));
                    }
                }
            }
        }
        self.send(out);
    }
}

/// Changes the shared state from a worker thread and redraws the UI.
#[derive(Clone)]
struct Notify {
    shared: Arc<Mutex<Shared>>,
    ctx: egui::Context,
}

impl Notify {
    fn update(&self, f: impl FnOnce(&mut Shared)) {
        f(&mut self.shared.lock().unwrap());
        self.ctx.request_repaint();
    }
}

/// Runs an ESC session on `port` until the UI closes `rx`, or the ESCs are lost.
fn esc_session(port: &mut comms::RawPort, firmware: Firmware, system: u8, rx: &Receiver<EscStep>, notify: &Notify) {
    use crate::esc;
    let progress = |step: String| notify.update(|s| s.esc.running = Some(step));
    let mut lost = None;
    match esc::Session::open(port, firmware, &progress) {
        Err(e) => lost = Some(e),
        Ok(mut session) => {
            notify.update(|s| s.esc.connected = Some(system));
            let mut step = Some(EscStep::Read);
            loop {
                match step.take() {
                    Some(EscStep::Read) => {
                        let escs = session.read_all(progress);
                        notify.update(|s| {
                            s.esc.escs = escs;
                            s.esc.running = None;
                            s.esc.outcome = None;
                        });
                    }
                    Some(EscStep::Write(jobs, dir)) => {
                        let result = session.write_all(&jobs, progress);
                        notify.update(|s| {
                            s.esc.running = None;
                            s.esc.outcome = Some(write_outcome(&mut s.esc.escs, Ok(result), jobs.len(), &dir));
                        });
                    }
                    Some(EscStep::Flash(index, fw)) => {
                        let result = session.flash_silabs(index, &fw, progress).map(|backup| {
                            format!(
                                "ESC {} has {} now, with its default settings. Backup of the flash before: {}",
                                index + 1,
                                fw.name(),
                                backup.display()
                            )
                        });
                        // The ESCs as they are now, also after a flash that stopped.
                        let escs = session.read_all(progress);
                        notify.update(|s| {
                            s.esc.escs = escs;
                            s.esc.running = None;
                            s.esc.outcome = Some(result);
                        });
                    }
                    None => {}
                }
                match rx.recv_timeout(esc::KEEP_ALIVE) {
                    Ok(next) => step = Some(next),
                    Err(RecvTimeoutError::Disconnected) => break,
                    Err(RecvTimeoutError::Timeout) => {
                        if let Err(e) = session.keep_alive() {
                            lost = Some(format!("The connection to the ESCs is lost: {e}."));
                            break;
                        }
                    }
                }
            }
        }
    }
    notify.update(|s| {
        s.esc.connected = None;
        s.esc.running = None;
        if let Some(e) = lost {
            s.esc.outcome = Some(Err(e));
        }
        // MAVLink starts again now: the vehicle gets the full time to send a heartbeat before it expires.
        if let Some(v) = s.vehicles.get_mut(&system) {
            v.vehicle.last_heartbeat = Some(Instant::now());
        }
    });
}

fn radio_target(system: u8) -> Target {
    Target {
        system,
        component: crate::radio::COMPONENT,
    }
}

/// Tracks a telemetry radio by its heartbeat or its RADIO_STATUS. A DroneBridge unit is asked for its settings when it
/// is new, and for its version until it answers.
fn on_radio(s: &mut Shared, link: u32, system: u8, msg: &MavMessage, now: Instant) -> Vec<MavMessage> {
    let mut out = Vec::new();
    match msg {
        MavMessage::HEARTBEAT(hb) if hb.autopilot == apm::MavAutopilot::MAV_AUTOPILOT_INVALID => {
            let r = s
                .radios
                .entry(system)
                .or_insert_with(|| crate::radio::Radio::new(system, link, now));
            r.last_seen = now;
            r.link = link;
            if !std::mem::replace(&mut r.heartbeat, true) {
                // A radio that does not know the parameter protocol only gets the retries of the list.
                out.extend(r.params.request_all(radio_target(system), false, now));
            }
            if r.version.is_none() && r.version_asks < crate::radio::VERSION_ASKS {
                r.version_asks += 1;
                let autopilot_version = [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
                out.push(command(
                    radio_target(system),
                    MavCmd::MAV_CMD_REQUEST_MESSAGE,
                    autopilot_version,
                ));
            }
        }
        // SiK radios and the ExpressLRS receiver send only RADIO_STATUS, no HEARTBEAT.
        MavMessage::RADIO_STATUS(st) => {
            let r = s
                .radios
                .entry(system)
                .or_insert_with(|| crate::radio::Radio::new(system, link, now));
            r.last_seen = now;
            r.link = link;
            r.on_status(st, now);
        }
        MavMessage::AUTOPILOT_VERSION(a) => {
            if let Some(r) = s.radios.get_mut(&system) {
                r.version = Some(crate::radio::Version::of(a));
            }
        }
        // DroneBridge 2.2 answers a read by index with an empty name.
        MavMessage::PARAM_VALUE(p) if !p.param_id.to_str().unwrap_or_default().is_empty() => {
            if let Some(r) = s.radios.get_mut(&system) {
                r.params.handle(p, now);
            }
        }
        _ => {}
    }
    out
}

fn inspect(
    inspector: &mut BTreeMap<(u8, u8, &'static str), Inspected>,
    system: u8,
    component: u8,
    msg: &MavMessage,
    now: Instant,
) {
    let entry = inspector
        .entry((system, component, msg.message_name()))
        .or_insert_with(|| Inspected {
            count: 0,
            hz: 0.0,
            last_at: now,
            msg: msg.clone(),
            window_start: now,
            window_count: 0,
        });
    // Counting over a window stays correct when messages arrive in bursts.
    let window = (now - entry.window_start).as_secs_f32();
    if window >= 1.0 {
        entry.hz = entry.window_count as f32 / window;
        entry.window_start = now;
        entry.window_count = 0;
    }
    entry.window_count += 1;
    entry.count += 1;
    entry.last_at = now;
    entry.msg = msg.clone();
}

/// Asks all components for CAMERA_INFORMATION until one answers, then polls the capture status of that camera.
fn camera_poll(v: &mut VehicleCtx, target: Target, now: Instant) -> Option<MavMessage> {
    if v.camera_poll.is_some_and(|t| now - t < CAMERA_POLL) {
        return None;
    }
    v.camera_poll = Some(now);
    let (component, id) = match &v.vehicle.camera {
        Some(c) => (c.component, CAMERA_CAPTURE_STATUS),
        None if v.camera_tries < CAMERA_TRIES => {
            v.camera_tries += 1;
            (0, CAMERA_INFORMATION)
        }
        None => return None,
    };
    let to = Target { component, ..target };
    Some(command(
        to,
        MavCmd::MAV_CMD_REQUEST_MESSAGE,
        [id, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    ))
}

/// A heartbeat for the system ID of a lost vehicle is from another vehicle when the firmware, the vehicle type or
/// the link is different. A vehicle that has its link is never replaced.
fn is_other_vehicle(v: &VehicleCtx, hb: &apm::HEARTBEAT_DATA, link: u32) -> bool {
    !v.vehicle.connected()
        && (Firmware::of(hb.autopilot) != v.vehicle.firmware || hb.mavtype != v.vehicle.mav_type || link != v.link)
}

/// A vehicle that lost its link while disarmed, long enough ago.
fn is_expired(v: &Vehicle, now: Instant) -> bool {
    !v.armed
        && v.last_heartbeat
            .is_some_and(|t| now.saturating_duration_since(t) >= LOST_REMOVE_AFTER)
}

/// Puts the read-back blocks into `escs` and tells which ESCs got the new settings.
fn write_outcome(
    escs: &mut [Result<crate::esc::EscInfo, String>],
    result: Result<Vec<crate::esc::Written>, String>,
    jobs: usize,
    backup: &std::path::Path,
) -> Result<String, String> {
    let results = result.map_err(|e| format!("{e} No ESC was changed."))?;
    let mut written = Vec::new();
    for (index, r) in results {
        match r {
            Ok(block) => {
                if let Some(Ok(esc)) = escs.get_mut(usize::from(index)) {
                    esc.settings = block;
                }
                written.push(format!("ESC {}", index + 1));
            }
            Err(e) => {
                let done = match written.is_empty() {
                    true => String::new(),
                    false => format!(" Written: {}.", written.join(", ")),
                };
                let left = match jobs - written.len() - 1 {
                    0 => String::new(),
                    n => format!(" Oxide stopped: {n} more ESCs not written."),
                };
                return Err(format!(
                    "ESC {}: {e}{done}{left} Backup: {}",
                    index + 1,
                    backup.display()
                ));
            }
        }
    }
    Ok(format!(
        "Settings written to {}. Backup: {}",
        written.join(", "),
        backup.display()
    ))
}

fn forget(s: &mut Shared, ids: &[u8]) {
    s.vehicles.retain(|id, _| !ids.contains(id));
    if s.joystick_target.is_some_and(|id| ids.contains(&id)) {
        s.joystick_target = None;
    }
}

fn same_serial_port(a: &LinkKind, b: &LinkKind) -> bool {
    matches!((a, b), (LinkKind::Serial { port: p, .. }, LinkKind::Serial { port: q, .. }) if p == q)
}

/// True when the boot time of the vehicle went back, so it started again. Two seconds of margin allow for
/// messages that arrive out of order.
fn restarted(last: Option<(Duration, Instant)>, time_boot_ms: u32) -> bool {
    last.is_some_and(|(boot, _)| u128::from(time_boot_ms) + 2000 < boot.as_millis())
}

fn request_streams(v: &VehicleCtx, target: Target) -> Option<MavMessage> {
    // Deprecated in MAVLink, but ArduPilot links without configured SRx rates need it.
    #[allow(deprecated)]
    (v.vehicle.firmware == Firmware::ArduPilot).then_some(MavMessage::REQUEST_DATA_STREAM(
        apm::REQUEST_DATA_STREAM_DATA {
            req_message_rate: ARDUPILOT_STREAM_HZ,
            target_system: target.system,
            target_component: target.component,
            req_stream_id: apm::MavDataStream::MAV_DATA_STREAM_ALL,
            start_stop: 1,
        },
    ))
}

fn on_new_vehicle(v: &mut VehicleCtx, target: Target, now: Instant) -> Vec<MavMessage> {
    let mut out = Vec::new();
    let ardupilot = v.vehicle.firmware == Firmware::ArduPilot;
    v.params.bytewise = v.vehicle.firmware == Firmware::Px4;
    out.extend(request_streams(v, target));
    if ardupilot {
        // The banner names the board. The vehicle sends it at boot, which can be before the link.
        out.push(command(target, MavCmd::MAV_CMD_DO_SEND_BANNER, [0.0; 7]));
    }
    out.push(command(
        target,
        MavCmd::MAV_CMD_REQUEST_MESSAGE,
        [148.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], // AUTOPILOT_VERSION
    ));
    out.extend(v.params.request_all(target, ardupilot, now));
    v.queued = vec![Kind::MAV_MISSION_TYPE_RALLY, Kind::MAV_MISSION_TYPE_FENCE];
    out.extend(v.start_transfer(Transfer::download(
        Kind::MAV_MISSION_TYPE_MISSION,
        target,
        ardupilot,
        now,
    )));
    out
}

/// The vehicle command of a gamepad button. Buttons act only while the gamepad flies the vehicle.
fn button_command(action: &ButtonAction, v: &Vehicle) -> Option<VehicleCmd> {
    let photo = [0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0];
    Some(match action {
        ButtonAction::Nothing => return None,
        ButtonAction::Arm => VehicleCmd::Arm(true),
        ButtonAction::Disarm => VehicleCmd::Arm(false),
        ButtonAction::Land => VehicleCmd::Land,
        ButtonAction::Return => VehicleCmd::ReturnHome,
        ButtonAction::StartMission => VehicleCmd::StartMission,
        ButtonAction::Photo => VehicleCmd::Command(MavCmd::MAV_CMD_IMAGE_START_CAPTURE, photo),
        ButtonAction::StartVideo => VehicleCmd::Command(MavCmd::MAV_CMD_VIDEO_START_CAPTURE, [0.0; 7]),
        ButtonAction::StopVideo => VehicleCmd::Command(MavCmd::MAV_CMD_VIDEO_STOP_CAPTURE, [0.0; 7]),
        ButtonAction::Mode(name) => {
            let (_, mode) = v.modes().iter().find(|(n, _)| n == name)?;
            VehicleCmd::SetMode(*mode)
        }
    })
}

fn vehicle_command(v: &mut VehicleCtx, cmd: VehicleCmd, now: Instant) -> Vec<MavMessage> {
    let Some(target) = v.vehicle.target else {
        return Vec::new();
    };
    let firmware = v.vehicle.firmware;
    let ardupilot = firmware == Firmware::ArduPilot;
    let zero = [0.0; 7];
    let mut out = Vec::new();
    match cmd {
        VehicleCmd::Arm(arm) => {
            let p = [if arm { 1.0 } else { 0.0 }, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
            out.push(command(target, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, p));
        }
        VehicleCmd::SetMode(mode) => out.push(set_mode(target, firmware, mode)),
        VehicleCmd::Takeoff(alt) if ardupilot => {
            // ArduCopter only accepts takeoff in Guided.
            if v.vehicle.is_copter() {
                out.push(set_mode(target, firmware, 4));
            }
            out.push(command(
                target,
                MavCmd::MAV_CMD_NAV_TAKEOFF,
                [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, alt],
            ));
        }
        VehicleCmd::Takeoff(alt) => {
            // PX4 takes an AMSL altitude.
            let home_amsl = v.vehicle.alt_amsl_m - v.vehicle.alt_rel_m;
            let nan = f32::NAN;
            out.push(command(
                target,
                MavCmd::MAV_CMD_NAV_TAKEOFF,
                [-1.0, 0.0, 0.0, nan, nan, nan, home_amsl + alt],
            ));
        }
        VehicleCmd::Land => out.push(command(target, MavCmd::MAV_CMD_NAV_LAND, zero)),
        VehicleCmd::ReturnHome => out.push(command(target, MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, zero)),
        VehicleCmd::StartMission => out.push(command(target, MavCmd::MAV_CMD_MISSION_START, zero)),
        VehicleCmd::RequestParams => out.extend(v.params.request_all(
            target,
            v.vehicle.firmware == Firmware::ArduPilot,
            now,
        )),
        VehicleCmd::SetParam(name, value) => out.extend(v.params.set(target, &name, value, now)),
        VehicleCmd::Upload(kind, items) => {
            out.extend(v.start_transfer(Transfer::upload(items, kind, target, ardupilot, now)))
        }
        VehicleCmd::Download(kind) => out.extend(v.start_transfer(Transfer::download(kind, target, ardupilot, now))),
        VehicleCmd::Clear(kind) => out.extend(v.start_transfer(Transfer::clear(kind, target, now))),
        VehicleCmd::Calibrate(sensor) => {
            let (cal, msg) = Calibration::start(sensor, target, firmware);
            v.calibration = Some(cal);
            out.push(msg);
        }
        VehicleCmd::CalibrationNext => out.extend(v.calibration.as_mut().and_then(|c| c.confirm_position())),
        VehicleCmd::AcceptCalibration => out.extend(v.calibration.as_mut().and_then(|c| c.accept())),
        VehicleCmd::CancelCalibration => out.extend(v.calibration.as_mut().map(|c| c.cancel())),
        VehicleCmd::Command(cmd, p) => {
            let to_camera = matches!(
                cmd,
                MavCmd::MAV_CMD_IMAGE_START_CAPTURE
                    | MavCmd::MAV_CMD_VIDEO_START_CAPTURE
                    | MavCmd::MAV_CMD_VIDEO_STOP_CAPTURE
            );
            let target = match &v.vehicle.camera {
                Some(c) if to_camera => Target {
                    component: c.component,
                    ..target
                },
                _ => target,
            };
            if to_camera {
                v.camera_poll = None;
            }
            out.push(command(target, cmd, p));
        }
        VehicleCmd::ListLogs => out.push(v.logs.request_list(target, now)),
        VehicleCmd::DownloadLogs(jobs) => out.extend(v.logs.start(target, jobs, now)),
        VehicleCmd::CancelLog => out.push(v.logs.cancel(target)),
        VehicleCmd::EraseLogs => out.push(v.logs.erase(target)),
        VehicleCmd::ReadMemory => out.extend(v.memory.start(target, now)),
        VehicleCmd::Reboot { bootloader } => {
            let p = [if bootloader { 3.0 } else { 1.0 }, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
            out.push(command(target, MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, p));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_link_replaces_the_autoconnect_link_of_its_port_only() {
        let serial = |port: &str, baud| LinkKind::Serial {
            port: port.into(),
            baud,
        };
        assert!(same_serial_port(
            &serial("/dev/ttyACM0", 115200),
            &serial("/dev/ttyACM0", 921600)
        ));
        assert!(!same_serial_port(
            &serial("/dev/ttyACM0", 115200),
            &serial("/dev/ttyACM1", 115200)
        ));
        assert!(!same_serial_port(
            &LinkKind::UdpListen { port: 14550 },
            &serial("/dev/ttyACM0", 115200)
        ));
    }

    #[test]
    fn a_connect_after_a_failed_esc_session_starts_a_new_one() {
        let (tx, _) = mpsc::channel();
        let mut worker = Worker::new(Arc::default(), egui::Context::default(), tx);
        // The sender of a session whose thread has ended: the receiver is gone, nothing runs.
        worker.esc = Some(mpsc::channel().0);
        worker.esc_connect(1);
        let outcome = worker.shared.lock().unwrap().esc.outcome.clone();
        assert_eq!(outcome, Some(Err("The vehicle has no link.".into())));
        assert!(worker.esc.is_none());
    }

    #[test]
    fn a_boot_time_that_goes_back_is_a_restart() {
        let at = |ms| Some((Duration::from_millis(ms), Instant::now()));
        assert!(restarted(at(600_000), 3_000));
        assert!(!restarted(at(600_000), 601_000));
        assert!(!restarted(at(600_000), 599_000), "a late message is not a restart");
        assert!(!restarted(None, 3_000));
    }

    fn heartbeat(autopilot: apm::MavAutopilot) -> MavMessage {
        MavMessage::HEARTBEAT(apm::HEARTBEAT_DATA {
            autopilot,
            mavtype: apm::MavType::MAV_TYPE_QUADROTOR,
            ..Default::default()
        })
    }

    /// A silent flight controller port gets an MSP probe. A Betaflight board becomes a vehicle; another port gets
    /// MAVLink from then on.
    #[cfg(unix)]
    #[test]
    fn a_silent_port_is_probed_for_betaflight() {
        use serialport::SerialPort;

        let (silent, silent_host) = serialport::TTYPort::pair().unwrap();
        let board = crate::betaflight::tests::fake_board(false);
        let (tx, _rx) = mpsc::channel();
        let shared = Arc::new(Mutex::new(Shared::default()));
        let mut w = Worker::new(shared.clone(), egui::Context::default(), tx);
        for (id, port) in [(1, silent_host.name().unwrap()), (2, board.port.clone())] {
            let mut link = LinkHandle::spawn(id, LinkKind::Serial { port, baud: 115200 }, true, Box::new(|_, _| true));
            link.listen_first = true;
            w.links.push(link);
        }
        let deadline = Instant::now() + Duration::from_secs(5);
        let open = |w: &Worker| {
            w.links
                .iter()
                .all(|l| l.info.lock().unwrap().state == comms::LinkState::Open)
        };
        while !open(&w) {
            assert!(Instant::now() < deadline, "links did not open");
            std::thread::sleep(Duration::from_millis(20));
        }
        // Not yet: the ports are new.
        w.manage_boards(Instant::now());
        assert!(w.boards.is_empty());
        let later = Instant::now() + MSP_PROBE_AFTER;
        loop {
            w.manage_boards(later);
            let betaflight =
                shared.lock().unwrap().vehicles.values().any(|v| {
                    v.link == 2 && v.vehicle.firmware == Firmware::Betaflight && v.vehicle.attitude_at.is_some()
                });
            if betaflight && !w.links[0].listen_first {
                break;
            }
            assert!(Instant::now() < deadline, "no probe result");
            std::thread::sleep(Duration::from_millis(50));
        }
        assert!(w.links[1].listen_first, "no MAVLink to the Betaflight board");

        // The settings go through the board thread and its CLI.
        let system = shared
            .lock()
            .unwrap()
            .vehicles
            .iter()
            .find(|(_, v)| v.link == 2)
            .map(|(id, _)| *id)
            .unwrap();
        let wait = |what: &str, done: &dyn Fn(&VehicleCtx) -> bool| {
            let deadline = Instant::now() + Duration::from_secs(5);
            while !done(&shared.lock().unwrap().vehicles[&system]) {
                assert!(Instant::now() < deadline, "{what}");
                std::thread::sleep(Duration::from_millis(20));
            }
        };
        // The motor test runs while the UI asks, then the board thread stops the motors.
        w.on_command(Command::BetaflightMotors(system, vec![1100, 1000, 1000, 1000]));
        wait("the motor does not turn", &|v| {
            v.vehicle.betaflight_motors.first() == Some(&1100)
        });
        wait("the motor does not stop", &|v| {
            v.vehicle.betaflight_motors.first() == Some(&1000)
        });
        assert_eq!(
            shared.lock().unwrap().vehicles[&system].vehicle.betaflight_motors.len(),
            8
        );

        w.on_command(Command::Vehicle(system, VehicleCmd::RequestParams));
        assert!(w.restarts.contains_key(&2), "the link stays while the board restarts");
        wait("no settings", &|v| v.params.params.len() == 28);
        w.on_command(Command::Vehicle(
            system,
            VehicleCmd::SetParam("gyro_lpf1_type".into(), 2.0),
        ));
        w.on_command(Command::Vehicle(
            system,
            VehicleCmd::SetParam("gyro_lpf1_static_hz".into(), 2000.0),
        ));
        wait("no write outcome", &|v| {
            v.params
                .write_state("gyro_lpf1_static_hz")
                .is_some_and(|s| s != WriteState::Pending)
        });
        {
            let v = &shared.lock().unwrap().vehicles[&system];
            assert_eq!(v.params.write_state("gyro_lpf1_type"), Some(WriteState::Written));
            assert_eq!(v.params.params["gyro_lpf1_type"].value, 2.0);
            assert_eq!(
                v.params.write_state("gyro_lpf1_static_hz"),
                Some(WriteState::Rejected(250.0))
            );
        }
        w.end_esc(|_| true);
        assert!(w.boards.is_empty());
        drop(silent);
    }

    #[test]
    fn shutdown_frees_the_ports_of_the_links() {
        let port = std::net::UdpSocket::bind("0.0.0.0:0")
            .unwrap()
            .local_addr()
            .unwrap()
            .port();
        let manager = Manager::start(
            egui::Context::default(),
            LinkSettings {
                autoconnect_usb: false,
                udp_listen: false,
                manual: vec![LinkKind::UdpListen { port }],
            },
        );
        let deadline = Instant::now() + Duration::from_secs(5);
        while std::net::UdpSocket::bind(("0.0.0.0", port)).is_ok() {
            assert!(Instant::now() < deadline, "the link did not open its port");
            std::thread::sleep(Duration::from_millis(20));
        }
        manager.shutdown(Duration::from_secs(2));
        assert!(
            std::net::UdpSocket::bind(("0.0.0.0", port)).is_ok(),
            "the port is still open"
        );
    }

    #[test]
    fn a_lost_system_id_goes_to_another_vehicle_only_when_it_differs() {
        let MavMessage::HEARTBEAT(px4) = heartbeat(apm::MavAutopilot::MAV_AUTOPILOT_PX4) else {
            unreachable!()
        };
        let MavMessage::HEARTBEAT(ardupilot) = heartbeat(apm::MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA) else {
            unreachable!()
        };
        let header = MavHeader {
            system_id: 1,
            component_id: 1,
            sequence: 0,
        };
        let mut v = VehicleCtx {
            link: 3,
            ..Default::default()
        };
        v.vehicle.apply(&header, &MavMessage::HEARTBEAT(px4.clone()));
        assert!(
            !is_other_vehicle(&v, &ardupilot, 3),
            "a vehicle with link is never replaced"
        );

        v.vehicle.last_heartbeat = Some(Instant::now() - Duration::from_secs(10));
        assert!(!is_other_vehicle(&v, &px4, 3), "the same vehicle comes back");
        assert!(is_other_vehicle(&v, &ardupilot, 3), "other firmware");
        assert!(is_other_vehicle(&v, &px4, 4), "other link");
        let plane = apm::HEARTBEAT_DATA {
            mavtype: apm::MavType::MAV_TYPE_FIXED_WING,
            ..px4
        };
        assert!(is_other_vehicle(&v, &plane, 3), "other vehicle type");
    }

    #[test]
    fn only_disarmed_lost_vehicles_expire() {
        let now = Instant::now();
        let mut v = Vehicle {
            last_heartbeat: Some(now - LOST_REMOVE_AFTER + Duration::from_secs(1)),
            ..Default::default()
        };
        assert!(!is_expired(&v, now));
        v.last_heartbeat = Some(now - LOST_REMOVE_AFTER);
        assert!(is_expired(&v, now));
        v.armed = true;
        assert!(
            !is_expired(&v, now),
            "an armed vehicle stays until the operator removes it"
        );
    }

    #[test]
    fn tracks_two_vehicles_and_requests_their_parameters() {
        let manager = Manager::start(
            egui::Context::default(),
            LinkSettings {
                autoconnect_usb: false,
                udp_listen: false,
                manual: vec![LinkKind::UdpListen { port: 24650 }],
            },
        );
        let vehicle = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        vehicle.set_read_timeout(Some(Duration::from_millis(100))).unwrap();
        let frame = |sys: u32, msg: &MavMessage| {
            let mut f = Vec::new();
            let header = MavHeader {
                system_id: sys,
                component_id: 1,
                sequence: 0,
            };
            mavlink::write_versioned_msg(&mut f, MavlinkVersion::V2, header, msg).unwrap();
            f
        };
        let px4 = frame(1, &heartbeat(apm::MavAutopilot::MAV_AUTOPILOT_PX4));
        let apm_hb = frame(2, &heartbeat(apm::MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA));

        let deadline = Instant::now() + Duration::from_secs(5);
        while manager.shared.lock().unwrap().vehicles.len() < 2 {
            assert!(Instant::now() < deadline, "vehicles not discovered");
            vehicle.send_to(&px4, "127.0.0.1:24650").unwrap();
            vehicle.send_to(&apm_hb, "127.0.0.1:24650").unwrap();
            std::thread::sleep(Duration::from_millis(50));
        }
        {
            let s = manager.shared.lock().unwrap();
            assert_eq!(s.vehicles[&1].vehicle.firmware, Firmware::Px4);
            assert_eq!(s.vehicles[&2].vehicle.firmware, Firmware::ArduPilot);
        }

        // Each vehicle gets its own parameter request.
        let mut targets = Vec::new();
        let mut buf = [0u8; 2048];
        let deadline = Instant::now() + Duration::from_secs(3);
        while targets.len() < 2 && Instant::now() < deadline {
            let Ok(n) = vehicle.recv(&mut buf) else { continue };
            let msg = mavlink::MavlinkReader::new(&buf[..n]).read_any_message::<MavMessage>();
            if let Ok((_, MavMessage::PARAM_REQUEST_LIST(r))) = msg {
                targets.push(r.target_system);
            }
        }
        targets.sort();
        targets.dedup();
        assert_eq!(targets, vec![1, 2]);
    }
    /// A DroneBridge air unit has the system ID of the vehicle. Its parameters must not go into the vehicle list.
    #[test]
    fn a_dronebridge_unit_has_its_own_parameters() {
        let manager = Manager::start(
            egui::Context::default(),
            LinkSettings {
                autoconnect_usb: false,
                udp_listen: false,
                manual: vec![LinkKind::UdpListen { port: 24651 }],
            },
        );
        let peer = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        peer.set_read_timeout(Some(Duration::from_millis(100))).unwrap();
        let frame = |component: u8, msg: &MavMessage| {
            let mut f = Vec::new();
            let header = MavHeader {
                system_id: 1,
                component_id: component,
                sequence: 0,
            };
            mavlink::write_versioned_msg(&mut f, MavlinkVersion::V2, header, msg).unwrap();
            f
        };
        let autopilot = frame(1, &heartbeat(apm::MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA));
        let radio = frame(
            crate::radio::COMPONENT,
            &MavMessage::HEARTBEAT(apm::HEARTBEAT_DATA {
                mavtype: apm::MavType::MAV_TYPE_ONBOARD_CONTROLLER,
                autopilot: apm::MavAutopilot::MAV_AUTOPILOT_INVALID,
                ..Default::default()
            }),
        );
        let mode = |name: &str| {
            frame(
                crate::radio::COMPONENT,
                &MavMessage::PARAM_VALUE(apm::PARAM_VALUE_DATA {
                    // DroneBridge leaves old bytes above the u8.
                    param_value: f32::from_bits(0xe104),
                    param_count: 1,
                    param_index: 0,
                    param_id: name.into(),
                    param_type: apm::MavParamType::MAV_PARAM_TYPE_UINT8,
                }),
            )
        };

        // Oxide asks the new radio for its list and its version.
        let (mut asked, mut asked_version) = (false, false);
        let mut buf = [0u8; 2048];
        let deadline = Instant::now() + Duration::from_secs(5);
        // The first datagrams can come before the link has its socket: also wait for the vehicle.
        while !(asked && asked_version && manager.shared.lock().unwrap().vehicles.contains_key(&1)) {
            assert!(
                Instant::now() < deadline,
                "no vehicle, PARAM_REQUEST_LIST or version request"
            );
            peer.send_to(&autopilot, "127.0.0.1:24651").unwrap();
            peer.send_to(&radio, "127.0.0.1:24651").unwrap();
            while let Ok(n) = peer.recv(&mut buf) {
                let radio = (1, crate::radio::COMPONENT);
                match mavlink::MavlinkReader::new(&buf[..n]).read_any_message::<MavMessage>() {
                    Ok((_, MavMessage::PARAM_REQUEST_LIST(r))) => {
                        asked |= (r.target_system, r.target_component) == radio;
                    }
                    Ok((_, MavMessage::COMMAND_LONG(c))) => {
                        asked_version |= (c.target_system, c.target_component) == radio
                            && c.command == MavCmd::MAV_CMD_REQUEST_MESSAGE
                            && c.param1 == 148.0;
                    }
                    _ => {}
                }
            }
        }
        // DroneBridge 2.2.0 answers with its version. The air unit has the system ID of the vehicle.
        let version = frame(
            crate::radio::COMPONENT,
            &MavMessage::AUTOPILOT_VERSION(apm::AUTOPILOT_VERSION_DATA {
                flight_sw_version: 0x0202_00FF,
                middleware_sw_version: 18,
                ..Default::default()
            }),
        );
        peer.send_to(&version, "127.0.0.1:24651").unwrap();
        peer.send_to(&mode(""), "127.0.0.1:24651").unwrap();
        peer.send_to(&mode("SYS_ESP32_MODE"), "127.0.0.1:24651").unwrap();
        let deadline = Instant::now() + Duration::from_secs(3);
        loop {
            {
                let s = manager.shared.lock().unwrap();
                if let Some(r) = s.radios.get(&1).filter(|r| r.is_dronebridge()) {
                    assert_eq!(r.mode(), Some(crate::radio::MODE_ESPNOW_AIR));
                    assert!(!r.params.params.contains_key(""), "a value without a name");
                    assert!(!s.vehicles[&1].params.params.contains_key("SYS_ESP32_MODE"));
                    assert_eq!(r.version.map(|v| v.to_string()).as_deref(), Some("2.2.0"));
                    assert_eq!(
                        s.vehicles[&1].vehicle.version, None,
                        "the radio version is not the autopilot version"
                    );
                    break;
                }
            }
            assert!(Instant::now() < deadline, "the radio parameter did not arrive");
            std::thread::sleep(Duration::from_millis(20));
        }
    }

    /// Changes RADIO_RSSI_DBM of each DroneBridge unit on OXIDE_RADIO_PORT and writes the old value back.
    #[test]
    #[ignore = "writes to DroneBridge units"]
    fn dronebridge_write_on_hardware() {
        let port = std::env::var("OXIDE_RADIO_PORT").expect("set OXIDE_RADIO_PORT, for example /dev/ttyACM0");
        let manager = Manager::start(
            egui::Context::default(),
            LinkSettings {
                autoconnect_usb: false,
                udp_listen: false,
                manual: vec![LinkKind::Serial { port, baud: 115200 }],
            },
        );
        let t = Instant::now();
        let wait = |what: &str, secs: u64, done: &dyn Fn(&Shared) -> bool| {
            let deadline = Instant::now() + Duration::from_secs(secs);
            while !done(&manager.shared.lock().unwrap()) {
                assert!(Instant::now() < deadline, "{what}: timeout");
                std::thread::sleep(Duration::from_millis(50));
            }
        };
        let loaded = |system: u8| {
            move |s: &Shared| {
                s.radios
                    .get(&system)
                    .is_some_and(|r| r.is_dronebridge() && !r.params.loading())
            }
        };
        let value = |system: u8| manager.shared.lock().unwrap().radios[&system].params.params["RADIO_RSSI_DBM"].value;
        let rssi = |system: u8| {
            let s = manager.shared.lock().unwrap();
            match s
                .inspector
                .get(&(system, crate::radio::COMPONENT, "RADIO_STATUS"))
                .map(|i| &i.msg)
            {
                Some(MavMessage::RADIO_STATUS(r)) => Some((r.rssi, r.remrssi)),
                _ => None,
            }
        };
        const NAME: &str = "RADIO_RSSI_DBM";
        wait("the ground and the air unit", 20, &|s: &Shared| {
            s.radios
                .values()
                .filter(|r| r.is_dronebridge() && !r.params.loading())
                .count()
                >= 2
        });
        let mut units: Vec<(u8, f64)> = manager
            .shared
            .lock()
            .unwrap()
            .radios
            .iter()
            .map(|(id, r)| (*id, r.mode().unwrap_or(0.0)))
            .collect();
        units.sort_by_key(|(_, mode)| *mode != crate::radio::MODE_ESPNOW_GND);
        for (system, mode) in units {
            let role = crate::radio::role(Some(mode));
            let old = value(system);
            let new = 1.0 - old;
            println!(
                "[{:5.1}s] {role} (system {system}): {NAME} {old}, RADIO_STATUS {:?}",
                t.elapsed().as_secs_f32(),
                rssi(system)
            );
            for (to, step) in [(new, "write"), (old, "write back")] {
                manager.send(Command::RadioSet(system, NAME.into(), to));
                wait(step, 15, &|s: &Shared| {
                    !matches!(
                        s.radios[&system].params.write_state(NAME),
                        None | Some(crate::params::WriteState::Pending)
                    )
                });
                let state = manager.shared.lock().unwrap().radios[&system].params.write_state(NAME);
                assert_eq!(state, Some(crate::params::WriteState::Written), "{step} of {role}");
                std::thread::sleep(Duration::from_secs(3));
                println!(
                    "[{:5.1}s]   {step} {to}: confirmed, RADIO_STATUS {:?}",
                    t.elapsed().as_secs_f32(),
                    rssi(system)
                );
                manager.send(Command::RadioRead(system));
                // The manager clears the list when it sends the request.
                std::thread::sleep(Duration::from_millis(300));
                wait("read again", 20, &loaded(system));
                assert_eq!(value(system), to, "read-back of {role}");
                println!(
                    "[{:5.1}s]   read again: {NAME} {}",
                    t.elapsed().as_secs_f32(),
                    value(system)
                );
            }
        }
        manager.shutdown(Duration::from_secs(5));
    }
}
