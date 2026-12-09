//! Flashing PX4 and ArduPilot `.px4`/`.apj` images through the PX4 serial bootloader, and Betaflight `.hex` files
//! through the STM32 DFU bootloader.

use std::io::{self, Read, Write};
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use base64::Engine;
use eframe::egui;

use crate::comms;
use crate::releases::{self, ArduPilotManifest, Candidate, Channel, Stack};

const INSYNC: u8 = 0x12;
const EOC: u8 = 0x20;
const OK: u8 = 0x10;
const FAILED: u8 = 0x11;
const INVALID: u8 = 0x13;
const GET_SYNC: u8 = 0x21;
const GET_DEVICE: u8 = 0x22;
const CHIP_ERASE: u8 = 0x23;
const PROG_MULTI: u8 = 0x27;
const GET_CRC: u8 = 0x29;
const REBOOT: u8 = 0x30;
const INFO_BL_REV: u8 = 1;
const INFO_BOARD_ID: u8 = 2;
const INFO_FLASH_SIZE: u8 = 4;
const PROG_MULTI_MAX: usize = 252;
const ERASE_TIMEOUT: Duration = Duration::from_secs(30);
const FIND_TIMEOUT: Duration = Duration::from_secs(60);

pub struct Image {
    pub board_id: u32,
    pub description: String,
    pub data: Vec<u8>,
}

impl Image {
    pub fn load(path: &Path) -> Result<Self, String> {
        let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
        Self::parse(&text)
    }

    pub fn parse(json: &str) -> Result<Self, String> {
        let v: serde_json::Value = serde_json::from_str(json).map_err(|e| format!("Not a firmware file: {e}"))?;
        let board_id = v["board_id"].as_u64().ok_or("Firmware file has no board_id")? as u32;
        let packed = base64::engine::general_purpose::STANDARD
            .decode(v["image"].as_str().ok_or("Firmware file has no image")?)
            .map_err(|e| format!("Corrupt image: {e}"))?;
        let mut data = Vec::new();
        flate2::read::ZlibDecoder::new(&packed[..])
            .read_to_end(&mut data)
            .map_err(|e| format!("Corrupt image: {e}"))?;
        while data.len() % 4 != 0 {
            data.push(0xff);
        }
        let description = ["summary", "description", "version"]
            .iter()
            .filter_map(|k| v[k].as_str())
            .find(|s| !s.is_empty())
            .unwrap_or("")
            .to_string();
        Ok(Self {
            board_id,
            description,
            data,
        })
    }
}

/// The bootloader's checksum: CRC-32 without the usual inversions, over the image padded with 0xff to flash size.
fn crc(image: &[u8], flash_size: usize) -> u32 {
    let mut state = 0u32;
    let mut feed = |b: u8| {
        state ^= b as u32;
        for _ in 0..8 {
            state = if state & 1 != 0 {
                (state >> 1) ^ 0xedb8_8320
            } else {
                state >> 1
            };
        }
    };
    image.iter().for_each(|&b| feed(b));
    (image.len()..flash_size).for_each(|_| feed(0xff));
    state
}

struct Bootloader<P> {
    port: P,
}

impl<P: Read + Write> Bootloader<P> {
    fn byte(&mut self, deadline: Instant) -> io::Result<u8> {
        let mut b = [0u8];
        loop {
            match self.port.read(&mut b) {
                Ok(1) => return Ok(b[0]),
                Ok(_) => {}
                Err(e) if e.kind() == io::ErrorKind::TimedOut && Instant::now() < deadline => {}
                Err(e) => return Err(e),
            }
            if Instant::now() >= deadline {
                return Err(io::ErrorKind::TimedOut.into());
            }
        }
    }

    fn sync(&mut self, timeout: Duration) -> Result<(), String> {
        let deadline = Instant::now() + timeout;
        let err = |e: io::Error| format!("No answer from bootloader: {e}");
        let insync = self.byte(deadline).map_err(err)?;
        let status = self.byte(deadline).map_err(err)?;
        match (insync, status) {
            (INSYNC, OK) => Ok(()),
            (INSYNC, FAILED) => Err("Bootloader reported failure".into()),
            (INSYNC, INVALID) => Err("Bootloader rejected the command".into()),
            _ => Err(format!("Bootloader out of sync ({insync:#x} {status:#x})")),
        }
    }

    fn send(&mut self, bytes: &[u8]) -> Result<(), String> {
        self.port
            .write_all(bytes)
            .and_then(|_| self.port.flush())
            .map_err(|e| format!("Write failed: {e}"))
    }

    fn get_sync(&mut self) -> Result<(), String> {
        self.send(&[GET_SYNC, EOC])?;
        self.sync(Duration::from_millis(500))
    }

    fn info(&mut self, param: u8) -> Result<u32, String> {
        self.send(&[GET_DEVICE, param, EOC])?;
        let deadline = Instant::now() + Duration::from_secs(1);
        let mut v = [0u8; 4];
        for b in &mut v {
            *b = self.byte(deadline).map_err(|e| format!("No device info: {e}"))?;
        }
        self.sync(Duration::from_secs(1))?;
        Ok(u32::from_le_bytes(v))
    }
}

#[derive(Clone, PartialEq, Debug)]
pub enum Stage {
    Searching,
    Downloading(String),
    /// More than one firmware fits the board. The user selects one with `Flash::choose`.
    Choose(Vec<Candidate>),
    /// Betaflight: saving the settings and restarting the board into its DFU bootloader.
    Rebooting,
    Erasing,
    Programming(f32),
    Verifying,
    /// With a note for the user, for example where the settings backup is.
    Done(String),
    Failed(String),
}

impl Stage {
    pub fn finished(&self) -> bool {
        matches!(self, Stage::Done(_) | Stage::Failed(_))
    }
}

/// Erases, programs and verifies; `progress` sees every stage change. `image` gives the firmware for the
/// board ID that the bootloader reports.
fn flash<P: Read + Write>(
    port: P,
    image: &mut dyn FnMut(u32) -> Result<Image, String>,
    progress: &mut dyn FnMut(Stage),
) -> Result<(), String> {
    let mut bl = Bootloader { port };
    // Clear whatever the bootloader has buffered, then sync.
    let mut synced = Err(String::new());
    for _ in 0..3 {
        synced = bl.get_sync();
        if synced.is_ok() {
            break;
        }
    }
    synced?;
    let rev = bl.info(INFO_BL_REV)?;
    if !(3..=5).contains(&rev) {
        return Err(format!("Bootloader protocol {rev} is not supported"));
    }
    let board = bl.info(INFO_BOARD_ID)?;
    let image = match image(board) {
        Ok(image) => image,
        Err(e) => {
            // Start the firmware that is on the board.
            let _ = bl.send(&[REBOOT, EOC]);
            return Err(e);
        }
    };
    if board != image.board_id {
        return Err(format!(
            "This firmware is for board {}, the connected board is {board}",
            image.board_id
        ));
    }
    let flash_size = bl.info(INFO_FLASH_SIZE)? as usize;
    if image.data.len() > flash_size {
        return Err(format!(
            "Firmware is {} bytes, the board holds {flash_size}",
            image.data.len()
        ));
    }

    progress(Stage::Erasing);
    bl.send(&[CHIP_ERASE, EOC])?;
    bl.sync(ERASE_TIMEOUT)?;

    let chunks = image.data.chunks(PROG_MULTI_MAX);
    let total = chunks.len();
    for (i, chunk) in chunks.enumerate() {
        let mut frame = Vec::with_capacity(chunk.len() + 3);
        frame.extend([PROG_MULTI, chunk.len() as u8]);
        frame.extend(chunk);
        frame.push(EOC);
        bl.send(&frame)?;
        bl.sync(Duration::from_secs(1))?;
        if i % 32 == 0 {
            progress(Stage::Programming(i as f32 / total as f32));
        }
    }

    progress(Stage::Verifying);
    bl.send(&[GET_CRC, EOC])?;
    let deadline = Instant::now() + Duration::from_secs(5);
    let mut v = [0u8; 4];
    for b in &mut v {
        *b = bl.byte(deadline).map_err(|e| format!("No checksum: {e}"))?;
    }
    bl.sync(Duration::from_secs(1))?;
    let expected = crc(&image.data, flash_size);
    if u32::from_le_bytes(v) != expected {
        return Err("Verification failed: checksum mismatch. Flash again before flying.".into());
    }
    bl.send(&[REBOOT, EOC])?;
    Ok(())
}

pub enum Source {
    File(Image),
    Release(Stack, Channel),
    Betaflight {
        firmware: Betaflight,
        /// For a connected board: saves its settings (CLI `diff all`) and restarts it into DFU. Without it, the
        /// user starts the bootloader (boot button).
        reboot: Option<Reboot>,
    },
}

pub type Reboot = Box<dyn FnOnce() -> Result<String, String> + Send>;

pub enum Betaflight {
    /// A build for the target: `release`, else the newest release of `channel`; with the `options`, else the options
    /// of these keys (MSP_BUILD_INFO).
    Build {
        target: String,
        channel: Channel,
        keys: Vec<u16>,
        release: Option<String>,
        options: Option<Vec<String>>,
    },
    /// A local HEX file. `target` is the board that is connected, if any.
    Hex {
        data: std::collections::BTreeMap<u32, u8>,
        target: Option<String>,
    },
}

pub struct Flash {
    pub stage: Mutex<Stage>,
    choice: Mutex<Option<usize>>,
    cancelled: AtomicBool,
}

impl Flash {
    /// The answer to `Stage::Choose`.
    pub fn choose(&self, index: usize) {
        *self.choice.lock().unwrap() = Some(index);
    }

    pub fn cancel(&self) {
        self.cancelled.store(true, Ordering::Relaxed);
    }
}

/// Waits for a bootloader to appear on a USB port, then flashes it. Autoconnect must be paused meanwhile.
pub fn start(source: Source, ctx: egui::Context) -> Arc<Flash> {
    let state = Arc::new(Flash {
        stage: Mutex::new(Stage::Searching),
        choice: Mutex::new(None),
        cancelled: AtomicBool::new(false),
    });
    let shared = state.clone();
    std::thread::spawn(move || {
        let set = |s: Stage| {
            *shared.stage.lock().unwrap() = s;
            ctx.request_repaint_after(crate::FRAME);
        };
        let result = match source {
            Source::Betaflight { firmware, reboot } => run_betaflight(firmware, reboot, &set),
            source => run(source, &shared, &set).map(|()| String::new()),
        };
        set(match result {
            Ok(note) => Stage::Done(note),
            Err(e) => Stage::Failed(e),
        });
    });
    state
}

fn run(source: Source, shared: &Flash, set: &dyn Fn(Stage)) -> Result<(), String> {
    if matches!(source, Source::Release(Stack::Betaflight, _)) {
        return Err("Betaflight firmware needs the DFU bootloader".into());
    }
    let manifest = match source {
        Source::Release(Stack::ArduPilot(_), _) => {
            set(Stage::Downloading("the ArduPilot firmware list".into()));
            let m = ArduPilotManifest::download()?;
            set(Stage::Searching);
            Some(m)
        }
        _ => None,
    };
    let mut file = None;
    let release = match source {
        Source::File(image) => {
            file = Some(image);
            None
        }
        Source::Release(stack, channel) => Some((stack, channel)),
        Source::Betaflight { .. } => return Err("Betaflight firmware needs the DFU bootloader".into()),
    };
    let mut image = |board: u32| -> Result<Image, String> {
        let Some((stack, channel)) = release else {
            return file.take().ok_or_else(|| "No firmware".to_string());
        };
        let candidates: Vec<Candidate> = match (stack, &manifest) {
            (Stack::ArduPilot(vehicle), Some(m)) => m.candidates(board, vehicle, channel),
            _ => releases::px4_candidate(board, channel).into_iter().collect(),
        };
        let pick = match candidates.len() {
            0 => {
                return Err(format!(
                    "There is no {channel:?} firmware of this kind for board {board}"
                ));
            }
            1 => candidates[0].clone(),
            _ => {
                set(Stage::Choose(candidates.clone()));
                loop {
                    if shared.cancelled.load(Ordering::Relaxed) {
                        return Err("Cancelled. The board starts its old firmware.".into());
                    }
                    if let Some(i) = shared.choice.lock().unwrap().take()
                        && let Some(c) = candidates.get(i)
                    {
                        break c.clone();
                    }
                    std::thread::sleep(Duration::from_millis(100));
                }
            }
        };
        set(Stage::Downloading(format!("{} {}", pick.name, pick.version)));
        let bytes = releases::get(&pick.url)?;
        let text = String::from_utf8(bytes).map_err(|_| "The download is not a firmware file".to_string())?;
        Image::parse(&text)
    };
    find_and_flash(&mut image, &mut |s| set(s))
}

/// True when the firmware has the board name of the target in it. Betaflight puts it in the firmware with the board
/// configuration.
fn betaflight_target_in(image: &std::collections::BTreeMap<u32, u8>, target: &str) -> bool {
    let bytes: Vec<u8> = image.values().copied().collect();
    !target.is_empty() && bytes.windows(target.len()).any(|w| w == target.as_bytes())
}

pub(crate) fn run_betaflight(
    firmware: Betaflight,
    reboot: Option<Reboot>,
    set: &dyn Fn(Stage),
) -> Result<String, String> {
    let mut notes = Vec::new();
    let (image, target) = match firmware {
        Betaflight::Build {
            target,
            channel,
            keys,
            release,
            options,
        } => {
            set(Stage::Downloading("the Betaflight release list".into()));
            let releases = releases::betaflight_releases(&target)?;
            let release = match release {
                Some(r) => releases::betaflight_listed(&releases)
                    .into_iter()
                    .find(|x| x.release == r)
                    .ok_or_else(|| format!("The build server does not build Betaflight {r} for {target}."))?,
                None => releases::betaflight_pick(&releases, channel)
                    .ok_or_else(|| format!("The build server has no {channel:?} release for {target}."))?,
            }
            .release
            .clone();
            let what = format!("Betaflight {release} for {target}");
            set(Stage::Downloading(format!("{what} (the build server builds it)")));
            let (hex, missing) = releases::betaflight_build(&target, &release, &keys, options.as_deref(), &|status| {
                set(Stage::Downloading(format!("{what} (build {status})")));
            })?;
            if !missing.is_empty() {
                notes.push(format!(
                    "Betaflight {release} does not have {} build options of the old firmware (keys {missing:x?}).",
                    missing.len()
                ));
            }
            (crate::ihex::parse(&hex)?, Some(target))
        }
        Betaflight::Hex { data, target } => (data, target),
    };
    if let Some(target) = &target
        && !betaflight_target_in(&image, target)
    {
        return Err(format!(
            "The firmware is not for {target}. Oxide did not change the board."
        ));
    }
    if let Some(reboot) = reboot {
        set(Stage::Rebooting);
        let diff = reboot()?;
        let dir = crate::diag::data_dir()
            .ok_or("Oxide found no folder for the settings backup.")?
            .join("betaflight-backups");
        let secs = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.as_secs());
        let path = dir.join(format!("{}_{secs}.txt", target.as_deref().unwrap_or("board")));
        std::fs::create_dir_all(&dir)
            .and_then(|()| std::fs::write(&path, diff))
            .map_err(|e| format!("Cannot save the settings backup {}: {e}", path.display()))?;
        notes.push(format!(
            "The settings before the flash (CLI diff all) are in {}.",
            path.display()
        ));
    }
    set(Stage::Searching);
    let deadline = Instant::now() + FIND_TIMEOUT;
    let mut device = loop {
        match crate::dfu::Device::find() {
            Some(found) => break found?,
            None if Instant::now() < deadline => std::thread::sleep(Duration::from_millis(200)),
            None => {
                return Err(
                    "No DFU bootloader found. Hold the boot button of the board while you connect it, then push \
                     Flash again."
                        .into(),
                );
            }
        }
    };
    let (pages, transfer) = (device.pages.clone(), device.transfer);
    crate::dfu::flash(&mut device, &pages, transfer, &image, &mut |step| {
        set(match step {
            crate::dfu::Step::Erasing(_) => Stage::Erasing,
            crate::dfu::Step::Writing(f) => Stage::Programming(f),
            crate::dfu::Step::Verifying(_) => Stage::Verifying,
        })
    })?;
    Ok(notes.join(" "))
}

fn find_and_flash(
    image: &mut dyn FnMut(u32) -> Result<Image, String>,
    set: &mut dyn FnMut(Stage),
) -> Result<(), String> {
    let deadline = Instant::now() + FIND_TIMEOUT;
    while Instant::now() < deadline {
        for p in comms::scan_ports()
            .into_iter()
            .filter(|p| p.bootloader || p.flight_controller)
        {
            let Ok(port) = serialport::new(&p.name, 115_200)
                .timeout(Duration::from_millis(100))
                .open()
            else {
                continue;
            };
            let mut bl = Bootloader { port };
            if bl.get_sync().is_err() && bl.get_sync().is_err() {
                continue;
            }
            return flash(bl.port, image, set);
        }
        std::thread::sleep(Duration::from_millis(100));
    }
    Err("No bootloader found. Unplug the board, press Flash, then plug it back in.".into())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;

    /// Speaks the bootloader protocol over an in-memory "port".
    struct FakeBootloader {
        board_id: u32,
        flash: Vec<u8>,
        written: usize,
        rx: Vec<u8>,
        tx: VecDeque<u8>,
        rebooted: bool,
    }

    impl FakeBootloader {
        fn new(board_id: u32, flash_size: usize) -> Self {
            Self {
                board_id,
                flash: vec![0xff; flash_size],
                written: 0,
                rx: Vec::new(),
                tx: VecDeque::new(),
                rebooted: false,
            }
        }

        fn reply(&mut self, extra: &[u8]) {
            self.tx.extend(extra);
            self.tx.extend([INSYNC, OK]);
        }

        fn process(&mut self) {
            loop {
                let Some(&cmd) = self.rx.first() else { return };
                let need = match cmd {
                    GET_DEVICE => 3,
                    PROG_MULTI if self.rx.len() >= 2 => self.rx[1] as usize + 3,
                    PROG_MULTI => return,
                    _ => 2,
                };
                if self.rx.len() < need {
                    return;
                }
                let frame: Vec<u8> = self.rx.drain(..need).collect();
                assert_eq!(*frame.last().unwrap(), EOC);
                match cmd {
                    GET_SYNC => self.reply(&[]),
                    GET_DEVICE => {
                        let v: u32 = match frame[1] {
                            INFO_BL_REV => 5,
                            INFO_BOARD_ID => self.board_id,
                            INFO_FLASH_SIZE => self.flash.len() as u32,
                            _ => 0,
                        };
                        self.reply(&v.to_le_bytes());
                    }
                    CHIP_ERASE => {
                        self.flash.fill(0xff);
                        self.written = 0;
                        self.reply(&[]);
                    }
                    PROG_MULTI => {
                        let data = &frame[2..frame.len() - 1];
                        self.flash[self.written..self.written + data.len()].copy_from_slice(data);
                        self.written += data.len();
                        self.reply(&[]);
                    }
                    GET_CRC => {
                        let c = crc(&self.flash, self.flash.len());
                        self.reply(&c.to_le_bytes());
                    }
                    REBOOT => self.rebooted = true,
                    _ => self.tx.extend([INSYNC, INVALID]),
                }
            }
        }
    }

    impl Read for &mut FakeBootloader {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            match self.tx.pop_front() {
                Some(b) => {
                    buf[0] = b;
                    Ok(1)
                }
                None => Err(io::ErrorKind::TimedOut.into()),
            }
        }
    }

    impl Write for &mut FakeBootloader {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            self.rx.extend(buf);
            self.process();
            Ok(buf.len())
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    fn image(board_id: u32, data: Vec<u8>) -> Image {
        Image {
            board_id,
            description: String::new(),
            data,
        }
    }

    #[test]
    fn flashes_and_verifies() {
        let data: Vec<u8> = (0..1000u32).map(|i| (i * 7) as u8).collect();
        let mut bl = FakeBootloader::new(9, 4096);
        let mut stages = Vec::new();
        flash(&mut bl, &mut |_| Ok(image(9, data.clone())), &mut |s| stages.push(s)).unwrap();
        assert_eq!(&bl.flash[..data.len()], &data[..]);
        assert!(bl.rebooted);
        assert!(stages.contains(&Stage::Erasing) && stages.contains(&Stage::Verifying));
    }

    #[test]
    fn refuses_firmware_for_another_board() {
        let mut bl = FakeBootloader::new(50, 4096);
        let err = flash(&mut bl, &mut |_| Ok(image(9, vec![1, 2, 3, 4])), &mut |_| {}).unwrap_err();
        assert!(err.contains("board 9"), "{err}");
        assert!(bl.flash.iter().all(|&b| b == 0xff), "nothing may be erased or written");
    }

    #[test]
    fn no_firmware_for_the_board_restarts_the_old_one() {
        let mut bl = FakeBootloader::new(50, 4096);
        let mut asked = None;
        let err = flash(
            &mut bl,
            &mut |board| {
                asked = Some(board);
                Err("none".into())
            },
            &mut |_| {},
        )
        .unwrap_err();
        assert_eq!((err.as_str(), asked), ("none", Some(50)));
        assert!(bl.rebooted);
        assert!(bl.flash.iter().all(|&b| b == 0xff));
    }

    #[test]
    fn crc_matches_bootloader_reference() {
        // Python: binascii.crc32(b"123456789", 0xffffffff) ^ 0xffffffff, i.e. CRC-32 without inversions.
        assert_eq!(crc(b"123456789", 9), 0x2dfd_2d88);
        assert_eq!(crc(b"12345678", 12), crc(b"12345678\xff\xff\xff\xff", 12));
    }

    #[test]
    fn parses_apj() {
        use std::io::Write as _;
        let mut z = flate2::write::ZlibEncoder::new(Vec::new(), flate2::Compression::default());
        z.write_all(&[1, 2, 3, 4, 5]).unwrap();
        let packed = base64::engine::general_purpose::STANDARD.encode(z.finish().unwrap());
        let json = format!(r#"{{"board_id": 140, "image": "{packed}", "summary": "CubeOrange"}}"#);
        let img = Image::parse(&json).unwrap();
        assert_eq!(img.board_id, 140);
        assert_eq!(img.data, vec![1, 2, 3, 4, 5, 0xff, 0xff, 0xff]);
        assert_eq!(img.description, "CubeOrange");
    }
}
