//! Experimental: AM32, BLHeli_S and Bluejay ESC settings through the ArduPilot BLHeli pass-through (SERVO_BLH_*),
//! on a USB link.
//!
//! The flight controller switches its MAVLink port to the ESC protocols when it gets an MSP command. MSP
//! SET_PASSTHROUGH starts the 4-way interface, which reaches the bootloader of each ESC on its motor signal wire.
//! The port carries no MAVLink until the session sends InterfaceExit.
//!
//! A write goes only to the settings block at the settings address of the chip. The AM32 bootloader erases the
//! page before it programs the block, and it refuses addresses below the application, so the bootloader stays and
//! a bad block can be written again. BLHeli_S and Bluejay keep their settings in one flash page of a SiLabs EFM8
//! (0x1A00, or 0x3000 on the EFM8BB51): the write erases that page first, and only when the rest of the page is
//! empty. ArduPilot acknowledges every write, so only the read-back tells the result.

use std::path::PathBuf;
use std::time::Duration;

use crate::comms::RawPort;
use crate::msp;
use crate::vehicle::Firmware;

const FOUR_WAY_REQUEST: u8 = 0x2f;
const FOUR_WAY_REPLY: u8 = 0x2e;
const CMD_INTERFACE_TEST_ALIVE: u8 = 0x30;
const CMD_INTERFACE_EXIT: u8 = 0x34;
const CMD_DEVICE_RESET: u8 = 0x35;
const CMD_DEVICE_INIT_FLASH: u8 = 0x37;
const CMD_DEVICE_PAGE_ERASE: u8 = 0x39;
const CMD_DEVICE_READ: u8 = 0x3a;
const CMD_DEVICE_WRITE: u8 = 0x3b;
const ACK_OK: u8 = 0;
/// Interface mode of an ARM bootloader, which AM32 uses.
const MODE_ARM_BLB: u8 = 4;
/// Interface mode of a SiLabs bootloader, which BLHeli_S uses.
const MODE_SIL_BLB: u8 = 1;

/// The BLHeli_S settings (the "EEPROM") in the flash of the EFM8, as in the BLHeli_S configurators.
pub const BLHELI_S_SIZE: usize = 0x70;
const BLHELI_S_LAYOUT: u8 = 33;
/// Bluejay adds the startup melody and some bytes after it. Its configurator reads and writes 0xFF bytes.
pub const BLUEJAY_SIZE: usize = 0xff;
const BLUEJAY_TUNE: std::ops::Range<usize> = 0x70..0xf0;
/// The settings layouts of Bluejay 0.15 to 0.22 that Oxide changes. Bluejay counts its layouts from 200.
const BLUEJAY_LAYOUTS: std::ops::RangeInclusive<u8> = 204..=209;
/// The first Bluejay layout with the startup melody.
const BLUEJAY_MELODY_LAYOUT: u8 = 203;
/// The MCU string of BLHeli_S, at 0x50 of its settings.
const BLHELI_S_MCU: std::ops::Range<usize> = 0x50..0x58;

/// The AM32 EEprom_t: 48 setting bytes, the 128-byte startup tune and a 16-byte CAN block. A write erases the
/// page, so it must carry all of them.
pub const SETTINGS_SIZE: usize = 192;
const TUNE: std::ops::Range<usize> = 48..176;
/// The bootloader puts its own version into this byte of a settings write.
const BOOTLOADER_VERSION_BYTE: usize = 2;
/// The firmware file name is 32 bytes before the settings.
const FILE_NAME_OFFSET: u16 = 32;

const REPLY_TIMEOUT: Duration = Duration::from_secs(3);
const RETRIES: usize = 3;
/// Four requests per second for 10 s: more than the 4 s that ArduPilot waits after the last MAVLink message.
/// Betaflight answers the first request.
const PASSTHROUGH_TRIES: usize = 40;
/// The wait before a keep-alive frame makes ArduPilot send its answer.
const NUDGE: Duration = Duration::from_millis(100);
/// The wait for the answer to the reset of an ESC at the end of a session.
const RESET_TIMEOUT: Duration = Duration::from_millis(500);
/// How long a connect to the bootloader of an ESC can be refused, and the pause between two tries.
const INIT_PATIENCE: Duration = Duration::from_secs(3);
/// The quiet time after the start of the pass-through, before the first connect. An ESC firmware jumps to its
/// bootloader only after its signal line has been idle for a time, and each connect try puts pulses on the line: an
/// ESC that gets tries at once never gets there. BLHeli_S 16.7 ESCs (EFM8BB51) on Betaflight 4.5 needed about 3 s
/// (2026-12-08): the first ESC that got tries refused for many seconds, the others then connected at once.
const BOOTLOADER_WAIT: Duration = Duration::from_secs(4);

#[cfg(test)]
thread_local! {
    /// A fake flight controller of the tests: its ESCs are in the bootloader at once, and its backups go to a
    /// temporary folder. The hardware checks keep the folder of the user.
    static FAKE_FC: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

fn bootloader_wait() -> Duration {
    #[cfg(test)]
    if FAKE_FC.with(|c| c.get()) {
        return Duration::ZERO;
    }
    BOOTLOADER_WAIT
}
const INIT_PAUSE: Duration = Duration::from_millis(200);

fn crc16_xmodem(data: &[u8]) -> u16 {
    data.iter().fold(0u16, |mut crc, b| {
        crc ^= u16::from(*b) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
        crc
    })
}

/// A 4-way request. At least one parameter byte; a length of 0 means 256.
pub fn four_way(cmd: u8, address: u16, params: &[u8]) -> Vec<u8> {
    let params = if params.is_empty() { &[0][..] } else { params };
    let mut frame = vec![
        FOUR_WAY_REQUEST,
        cmd,
        (address >> 8) as u8,
        address as u8,
        params.len() as u8,
    ];
    frame.extend_from_slice(params);
    frame.extend_from_slice(&crc16_xmodem(&frame).to_be_bytes());
    frame
}

#[derive(Debug, PartialEq)]
pub struct Reply {
    pub cmd: u8,
    pub address: u16,
    pub params: Vec<u8>,
    pub ack: u8,
}

/// Finds a 4-way reply with a correct checksum, and returns it and the bytes used.
pub fn four_way_reply(buf: &[u8]) -> Option<(Reply, usize)> {
    let mut from = 0;
    while let Some(i) = buf[from..].iter().position(|b| *b == FOUR_WAY_REPLY) {
        let start = from + i;
        let frame = &buf[start..];
        let count = match *frame.get(4)? {
            0 => 256,
            n => n as usize,
        };
        let end = 8 + count;
        // A stray start byte can claim more bytes than arrived; a later reply can still be complete.
        if let Some(frame) = frame.get(..end)
            && crc16_xmodem(&frame[..end - 2]) == u16::from_be_bytes([frame[end - 2], frame[end - 1]])
        {
            let reply = Reply {
                cmd: frame[1],
                address: u16::from_be_bytes([frame[2], frame[3]]),
                params: frame[5..5 + count].to_vec(),
                ack: frame[5 + count],
            };
            return Some((reply, start + end));
        }
        from = start + 1;
    }
    None
}

/// The address of the AM32 settings for a bootloader signature, or None for an unknown chip.
pub fn settings_address(signature: u16) -> Option<u16> {
    match signature {
        // The settings offsets of the 64 KB chips in the AM32 configurator (src/mcu.ts). Both have 1 KB pages.
        0x1f06 => Some(0x7c00),
        0x3506 => Some(0xf800),
        _ => None,
    }
}

/// The settings address and the flash page size of a SiLabs chip, as in the ESC configurator.
fn silabs_flash(signature: u16) -> Option<(u16, u16)> {
    match signature {
        // EFM8BB10 and EFM8BB21.
        0xe8b1 | 0xe8b2 => Some((0x1a00, 512)),
        // EFM8BB51.
        0xe8b5 => Some((0x3000, 2048)),
        _ => None,
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Family {
    Am32,
    BlheliS,
    Bluejay,
}

/// The firmware of a settings block as read.
pub fn family(settings: &[u8]) -> Option<Family> {
    match settings.len() {
        SETTINGS_SIZE => Some(Family::Am32),
        BLHELI_S_SIZE if settings[BLHELI_S_MCU] == *b"#BLHELI$" => Some(Family::BlheliS),
        BLUEJAY_SIZE if settings[BLHELI_S_MCU] == *b"#BLHELI$" && (200..255).contains(&settings[2]) => {
            Some(Family::Bluejay)
        }
        _ => None,
    }
}

/// The firmware and the settings version, for the ESC card.
pub fn version_text(settings: &[u8]) -> Option<(String, String)> {
    let [a, b, c, d, e, ..] = *settings else {
        return None;
    };
    match family(settings)? {
        Family::Am32 => Some((format!("AM32 {d}.{e:02}"), format!("Settings version {b}"))),
        Family::Bluejay => Some((format!("Bluejay {a}.{b}"), format!("Settings layout {c}"))),
        Family::BlheliS => Some((format!("BLHeli_S {a}.{b}"), format!("Settings layout {c}"))),
    }
}

/// The text of a 16-byte name field of BLHeli_S, for example "#C_H_15#" as C_H_15.
fn blheli_name(b: &[u8]) -> Option<String> {
    let name: String = String::from_utf8_lossy(b)
        .trim_matches(|c: char| c == '#' || c.is_whitespace())
        .into();
    (!name.is_empty() && name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_')).then_some(name)
}

#[derive(Clone, Debug, PartialEq)]
pub struct EscInfo {
    pub index: u8,
    pub signature: u16,
    /// AM32 target, for example SEQURE_4IN1_F421, or BLHeli_S and Bluejay layout, for example C_H_15.
    pub file_name: Option<String>,
    pub settings: Vec<u8>,
}

/// The ESC page of the ground station: the ESCs of the last read and the session.
#[derive(Clone, Debug, Default)]
pub struct State {
    pub escs: Vec<Result<EscInfo, String>>,
    /// The vehicle whose ESCs are connected. Its MAVLink pauses until the disconnect.
    pub connected: Option<u8>,
    /// The step that runs: the connect, a read or a write.
    pub running: Option<String>,
    /// The result of the last step.
    pub outcome: Option<Result<String, String>>,
}

/// The time between two keep-alive frames while the session is idle.
pub const KEEP_ALIVE: Duration = Duration::from_secs(1);

/// The 4-way interface of the flight controller. Dropping it ends the pass-through: ArduPilot then sends MAVLink
/// again, and Betaflight answers MSP again.
pub struct Session<'a> {
    port: &'a mut RawPort,
    count: u8,
    firmware: Firmware,
    /// The ESCs whose bootloader answered. They get a reset before the session ends.
    connected: Vec<u8>,
    opened: std::time::Instant,
}

impl<'a> Session<'a> {
    /// Asks the flight controller for the 4-way interface. ArduPilot and Betaflight both use MSP SET_PASSTHROUGH
    /// for it; ArduPilot copies the Betaflight protocol.
    pub fn open(port: &'a mut RawPort, firmware: Firmware, progress: &impl Fn(String)) -> Result<Session<'a>, String> {
        let mut session = Session {
            port,
            count: 0,
            firmware,
            connected: Vec::new(),
            opened: std::time::Instant::now(),
        };
        let betaflight = firmware == Firmware::Betaflight;
        if !betaflight {
            progress("Waiting for the flight controller to leave MAVLink".into());
        }
        session.port.clear();
        // ArduPilot gives the port to the ESC protocols only after 4 s without MAVLink from the ground station.
        let mut answer = None;
        let mut write_failed = false;
        for _ in 0..PASSTHROUGH_TRIES {
            // After an ESC session a Betaflight board does not read USB for a short time, and a write times out.
            if session.port.write(&msp::request(msp::SET_PASSTHROUGH, &[])).is_err() {
                write_failed = true;
                std::thread::sleep(Duration::from_millis(250));
                continue;
            }
            // ArduPilot sends the answer when the next request arrives.
            // A late reply to an earlier MSP request of the Betaflight board thread does not count.
            answer = session
                .port
                .read(Duration::from_millis(250), msp::reply)
                .filter(|f| f.cmd == msp::SET_PASSTHROUGH);
            if answer.is_some() {
                break;
            }
        }
        let frame = answer.ok_or(if write_failed {
            "The flight controller does not read the USB port. Wait some seconds and try again, \
             or disconnect and connect the USB cable."
        } else if betaflight {
            "The flight controller did not answer. Disarm the vehicle."
        } else {
            "The flight controller did not answer. Set SERVO_BLH_AUTO to 1, reboot, and disarm the vehicle."
        })?;
        progress("Starting the pass-through".into());
        match (frame.cmd, frame.error, frame.data.first()) {
            (msp::SET_PASSTHROUGH, false, Some(n)) if *n > 0 => {
                session.count = *n;
                session.opened = std::time::Instant::now();
                Ok(session)
            }
            _ => Err("The flight controller refused the pass-through. Disarm the vehicle.".into()),
        }
    }

    fn request(&mut self, cmd: u8, address: u16, params: &[u8]) -> Result<Reply, String> {
        let frame = four_way(cmd, address, params);
        let mut last = "no answer".to_string();
        for _ in 0..RETRIES {
            self.port.clear();
            self.port.write(&frame).map_err(|e| e.to_string())?;
            let until = std::time::Instant::now() + REPLY_TIMEOUT;
            last = "no answer".into();
            while std::time::Instant::now() < until {
                // ArduPilot sends an answer only when the next frame arrives, so ask with a harmless frame. Betaflight
                // answers when the step is done: each extra frame is only more traffic to the ESC bootloader.
                let wait = if self.firmware == Firmware::Betaflight {
                    REPLY_TIMEOUT
                } else {
                    NUDGE
                };
                let Some(r) = self.port.read(wait, four_way_reply) else {
                    if self.firmware == Firmware::Betaflight {
                        break;
                    }
                    self.port
                        .write(&four_way(CMD_INTERFACE_TEST_ALIVE, 0, &[0]))
                        .map_err(|e| e.to_string())?;
                    continue;
                };
                // Answers to the keep-alive frames and late answers to earlier requests do not count. The answer to
                // an erase has the page address that the flight controller computed.
                if r.cmd != cmd || cmd != CMD_DEVICE_PAGE_ERASE && r.address != address {
                    continue;
                }
                if r.ack == ACK_OK {
                    return Ok(r);
                }
                last = format!("refused (code {})", r.ack);
                break;
            }
        }
        Err(last)
    }

    fn read(&mut self, address: u16, len: usize) -> Result<Vec<u8>, String> {
        let r = self.request(CMD_DEVICE_READ, address, &[len as u8])?;
        if r.params.len() != len {
            return Err(format!("read {} of {len} bytes", r.params.len()));
        }
        Ok(r.params)
    }

    /// Connects to the bootloader of an ESC. Returns the chip signature, the settings address and, for a SiLabs
    /// chip, its flash page size.
    fn init(&mut self, index: u8) -> Result<(u16, u16, Option<u16>), String> {
        // After the start of the pass-through, an ESC can refuse for some hundred milliseconds before its bootloader
        // answers. A refused connect changes nothing on the ESC.
        if self.connected.is_empty() {
            let quiet = (self.opened + bootloader_wait()).saturating_duration_since(std::time::Instant::now());
            std::thread::sleep(quiet);
        }
        let until = std::time::Instant::now() + INIT_PATIENCE;
        let init = loop {
            match self.request(CMD_DEVICE_INIT_FLASH, 0, &[index]) {
                Err(e) if e.starts_with("refused") && std::time::Instant::now() < until => {
                    std::thread::sleep(INIT_PAUSE);
                }
                other => break other?,
            }
        };
        if !self.connected.contains(&index) {
            self.connected.push(index);
        }
        let [lo, hi, _, mode, ..] = init.params[..] else {
            return Err("short answer from the bootloader".into());
        };
        let signature = u16::from_le_bytes([lo, hi]);
        match mode {
            MODE_ARM_BLB => {
                let address =
                    settings_address(signature).ok_or(format!("unknown chip (signature {signature:#06x})"))?;
                Ok((signature, address, None))
            }
            MODE_SIL_BLB => {
                let (address, page) =
                    silabs_flash(signature).ok_or(format!("unknown SiLabs chip (signature {signature:#06x})"))?;
                Ok((signature, address, Some(page)))
            }
            _ => Err(format!("bootloader mode {mode}: neither AM32 nor BLHeli_S")),
        }
    }

    fn read_esc(&mut self, index: u8) -> Result<EscInfo, String> {
        let (signature, address, page) = self.init(index)?;
        let (settings, file_name) = match page {
            Some(_) => {
                // Bluejay has the larger block; BLHeli_S uses only its start.
                let mut settings = self.read(address, BLUEJAY_SIZE)?;
                if family(&settings).is_none() {
                    settings.truncate(BLHELI_S_SIZE);
                }
                if family(&settings).is_none() {
                    return Err("a SiLabs ESC without BLHeli_S or Bluejay settings".into());
                }
                let name = blheli_name(&settings[0x40..0x50]);
                (settings, name)
            }
            None => {
                let settings = self.read(address, SETTINGS_SIZE)?;
                let name = self.read(address - FILE_NAME_OFFSET, 16)?;
                let name = String::from_utf8(name.into_iter().take_while(|b| *b != 0).collect())
                    .ok()
                    .filter(|n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_'));
                (settings, name)
            }
        };
        Ok(EscInfo {
            index,
            signature,
            file_name,
            settings,
        })
    }

    /// Writes the settings block of a job and returns the block that the ESC then holds. This is the only write.
    fn write_esc(&mut self, job: &Job) -> Result<Vec<u8>, String> {
        let (signature, address, page) = self.init(job.index)?;
        let size = job.new.len();
        if signature != job.signature || page.is_some() == (family(&job.read) == Some(Family::Am32)) {
            return Err("a different chip answered. Read the ESCs again.".into());
        }
        if self.read(address, size)? != job.read {
            return Err("the settings changed after the read. Read the ESCs again.".into());
        }
        let silabs = page.is_some();
        if let Some(page) = page {
            // The erase clears the whole page. The configurators keep only the settings in it.
            let mut at = usize::from(address) + size;
            let end = usize::from(address) + usize::from(page);
            while at < end {
                let n = (end - at).min(256);
                if self.read(at as u16, n)?.iter().any(|b| *b != 0xff) {
                    return Err("the flash page of the settings holds other data. Oxide does not erase it.".into());
                }
                at += n;
            }
            // The 4-way interface counts SiLabs pages in 512 bytes on every chip; the bootloader erases the page
            // that holds the address.
            self.request(CMD_DEVICE_PAGE_ERASE, 0, &[(address / 512) as u8])?;
        }
        self.request(CMD_DEVICE_WRITE, address, &job.new)?;
        let back = self.read(address, size)?;
        if !(back == job.new || !silabs && same_block(&back, &job.new)) {
            return Err("the read-back is different from the written settings. Restore the backup.".into());
        }
        Ok(back)
    }
}

/// True when the ESC holds `written`. The bootloader replaces the bootloader version byte.
fn same_block(back: &[u8], written: &[u8]) -> bool {
    back.len() == written.len()
        && back
            .iter()
            .zip(written)
            .enumerate()
            .all(|(i, (a, b))| a == b || i == BOOTLOADER_VERSION_BYTE)
}

impl Drop for Session<'_> {
    fn drop(&mut self) {
        // The reset starts the ESC firmware again, as the configurators do. An ESC that stays in its bootloader
        // after the session gets the motor signal (DShot) as bootloader input.
        for index in std::mem::take(&mut self.connected) {
            let _ = self.port.write(&four_way(CMD_DEVICE_RESET, 0, &[index]));
            // Betaflight answers each step; ArduPilot answers when the next frame arrives.
            if self.firmware == Firmware::Betaflight {
                let _ = self.port.read(RESET_TIMEOUT, |b| {
                    four_way_reply(b).map(|(r, used)| (r.cmd == CMD_DEVICE_RESET, used))
                });
            }
        }
        // Gives the port back to MAVLink. ArduPilot answers, but the answer is not needed.
        let _ = self.port.write(&four_way(CMD_INTERFACE_EXIT, 0, &[0]));
        std::thread::sleep(Duration::from_millis(100));
    }
}

/// The index of an ESC, and the block it holds after the write or the reason the write failed.
pub type Written = (u8, Result<Vec<u8>, String>);

impl Session<'_> {
    /// Reads the settings of all ESCs. `progress` gets a text for each step.
    pub fn read_all(&mut self, progress: impl Fn(String)) -> Vec<Result<EscInfo, String>> {
        let mut escs: Vec<_> = (0..self.count)
            .map(|i| {
                progress(format!("Reading ESC {} of {}", i + 1, self.count));
                self.read_esc(i)
            })
            .collect();
        // On the test drone, ESC 1 sometimes refuses until the pass-through has used another ESC.
        for (i, esc) in (0..self.count).zip(escs.iter_mut()) {
            if esc.as_ref().is_err_and(|e| e.starts_with("refused")) {
                progress(format!("Reading ESC {} of {} again", i + 1, self.count));
                *esc = self.read_esc(i);
            }
        }
        escs
    }

    /// Writes the jobs one ESC at a time, and stops at the first failure. Returns the result of each ESC it
    /// tried, with the block that the ESC then holds.
    pub fn write_all(&mut self, jobs: &[Job], progress: impl Fn(String)) -> Vec<Written> {
        let mut results = Vec::new();
        for job in jobs {
            if job.index >= self.count {
                results.push((job.index, Err("the flight controller does not have this ESC".into())));
                break;
            }
            progress(format!("Writing ESC {}", job.index + 1));
            let result = self.write_esc(job);
            let failed = result.is_err();
            results.push((job.index, result));
            if failed {
                break;
            }
        }
        results
    }

    /// Reads the flash of one ESC that [`flash_size`] gives. Only reads: a backup before a firmware change.
    /// Stops at the first read that fails and keeps what it read before.
    pub fn read_flash(&mut self, index: u8, progress: impl Fn(String)) -> Result<FlashDump, String> {
        let (signature, _, _) = self.init(index)?;
        let size = flash_size(signature).ok_or(format!("unknown flash size (signature {signature:#06x})"))?;
        let mut dump = FlashDump {
            index,
            signature,
            bytes: Vec::with_capacity(size),
            error: None,
        };
        while dump.bytes.len() < size {
            let at = dump.bytes.len();
            if at.is_multiple_of(0x1000) {
                progress(format!(
                    "Reading the flash of ESC {}: {} of {} KB",
                    index + 1,
                    at / 1024,
                    size / 1024
                ));
            }
            // 256 bytes is the longest 4-way read; the last address of a 64 KB chip is 0xFFFF.
            match self.read(at as u16, (size - at).min(256)) {
                Ok(b) => dump.bytes.extend(b),
                Err(e) => {
                    dump.error = Some(format!("at {at:#06x}: {e}"));
                    break;
                }
            }
        }
        Ok(dump)
    }

    /// Flashes a BLHeli_S or Bluejay file into a SiLabs ESC (see [`silabs_flash_plan`]). First it saves the whole
    /// flash as a backup, and it refuses a file for another chip or with another layout tag. Returns the backup.
    pub fn flash_silabs(
        &mut self,
        index: u8,
        fw: &SilabsFirmware,
        progress: impl Fn(String),
    ) -> Result<PathBuf, String> {
        let dump = self.read_flash(index, &progress)?;
        if let Some(e) = &dump.error {
            return Err(format!("The backup read failed {e}. Oxide did not change the ESC."));
        }
        let backup = save_dump(&dump)?;
        let (Some((settings, page)), true) = (silabs_flash(dump.signature), dump.signature == fw.signature) else {
            return Err("The file is for another chip. Oxide did not change the ESC.".into());
        };
        let at = usize::from(settings);
        let tags = at + 0x40..at + 0x60;
        if dump.bytes[tags.clone()] != fw.image[tags.clone()] {
            let esc = blheli_name(&dump.bytes[at + 0x40..at + 0x50]).unwrap_or_else(|| "no tag".into());
            return Err(format!(
                "The ESC has the layout {esc}, the file {}. Oxide did not change the ESC.",
                fw.layout
            ));
        }
        let bootloader = silabs_bootloader(dump.signature).ok_or("Oxide does not know the bootloader of this chip")?;
        let ops = silabs_flash_plan(
            &fw.image,
            &dump.bytes[at..at + BLHELI_S_SIZE],
            usize::from(page),
            at,
            bootloader,
        )?;
        let total = ops.len();
        for (n, op) in ops.into_iter().enumerate() {
            if n % 8 == 0 {
                progress(format!("Flashing ESC {}: {}%", index + 1, n * 100 / total));
            }
            let result = match &op {
                Op::Erase(a) => self.request(CMD_DEVICE_PAGE_ERASE, 0, &[(a / 512) as u8]).map(|_| ()),
                Op::Write(a, data) => self.request(CMD_DEVICE_WRITE, *a as u16, data).map(|_| ()),
                Op::Verify(a, data) => self.read(*a as u16, data.len()).and_then(|back| {
                    (back == *data)
                        .then_some(())
                        .ok_or_else(|| "the read-back is different".to_string())
                }),
            };
            let step = match op {
                Op::Erase(a) => format!("the erase at {a:#06x}"),
                Op::Write(a, _) => format!("the write at {a:#06x}"),
                Op::Verify(a, _) => format!("the read-back at {a:#06x}"),
            };
            result.map_err(|e| {
                format!(
                    "The flash of ESC {} stopped at {step}: {e}. The ESC needs a new flash; its bootloader is \
                     not changed. Backup: {}",
                    index + 1,
                    backup.display()
                )
            })?;
        }
        Ok(backup)
    }

    /// Keeps the 4-way interface open. Fails when the flight controller no longer answers.
    pub fn keep_alive(&mut self) -> Result<(), String> {
        self.request(CMD_INTERFACE_TEST_ALIVE, 0, &[0]).map(|_| ())
    }
}

/// A setting of the AM32 settings block, decoded for display.
pub struct Setting {
    pub label: &'static str,
    pub value: String,
}

fn on_off(v: u8) -> String {
    (if v == 0 { "Off" } else { "On" }).into()
}

/// The settings of an AM32 settings block that the firmware reads, with their units.
pub fn am32_settings(b: &[u8]) -> Vec<Setting> {
    if family(b) != Some(Family::Am32) {
        return Vec::new();
    }
    let Some(b) = b.get(..48) else {
        return Vec::new();
    };
    let version = b[1];
    let mut rows = vec![
        ("Firmware", format!("{}.{:02}", b[3], b[4])),
        ("Settings version", version.to_string()),
        ("Bootloader version", b[2].to_string()),
        ("Direction reversed", on_off(b[17])),
        ("Bidirectional (3D)", on_off(b[18])),
        ("Sinusoidal startup", on_off(b[19])),
        ("Complementary PWM", on_off(b[20])),
        (
            "Variable PWM frequency",
            match b[21] {
                0 => "Off".into(),
                1 => "On".into(),
                2 => "By RPM".into(),
                v => v.to_string(),
            },
        ),
        ("Stuck rotor protection", on_off(b[22])),
        (
            "Timing advance",
            match b[23] {
                v @ 0..=3 => format!("{:.1}°", f32::from(v) * 7.5),
                v @ 10..=42 => format!("{:.1}°", f32::from(v - 10) * 30.0 / 32.0),
                v => format!("{v} (not valid)"),
            },
        ),
        ("Auto timing advance", on_off(b[47])),
        ("PWM frequency", format!("{} kHz", b[24])),
        ("Startup power", b[25].to_string()),
        ("Motor KV", (u32::from(b[26]) * 40 + 20).to_string()),
        ("Motor poles", b[27].to_string()),
        ("Brake on stop", on_off(b[28])),
        ("Stall protection", on_off(b[29])),
    ];
    if version >= 1 {
        rows.extend([
            ("Beep volume", b[30].to_string()),
            ("Interval telemetry", on_off(b[31])),
            ("Servo low", format!("{} µs", u32::from(b[32]) * 2 + 750)),
            ("Servo high", format!("{} µs", u32::from(b[33]) * 2 + 1750)),
            ("Servo neutral", format!("{} µs", u32::from(b[34]) + 1374)),
            ("Servo dead band", b[35].to_string()),
            ("Low voltage cutoff", on_off(b[36])),
            (
                "Cutoff voltage",
                format!("{:.2} V per cell", (f32::from(b[37]) + 250.0) / 100.0),
            ),
            ("RC car reversing", on_off(b[38])),
        ]);
    }
    if version >= 2 {
        rows.extend([
            ("Hall sensors", on_off(b[39])),
            ("Sine mode range", format!("{} %", b[40])),
            ("Brake strength", b[41].to_string()),
            ("Running brake level", b[42].to_string()),
            (
                "Temperature limit",
                match b[43] {
                    v @ 70..=140 => format!("{v} °C"),
                    _ => "Off".into(),
                },
            ),
            (
                "Current limit",
                match b[44] {
                    v @ 1..=100 => format!("{} A", u32::from(v) * 2),
                    _ => "Off".into(),
                },
            ),
            ("Sine mode power", b[45].to_string()),
            (
                "Input",
                match b[46] {
                    0 => "Auto".into(),
                    1 => "DShot".into(),
                    2 => "Servo".into(),
                    3 => "Serial".into(),
                    4 => "EDT arm".into(),
                    v => v.to_string(),
                },
            ),
        ]);
    }
    // Settings version 3 uses the bytes of the old name string.
    if version >= 3 {
        rows.extend([
            ("Maximum ramp", format!("{:.1} % per ms", f32::from(b[5]) / 10.0)),
            ("Minimum duty cycle", format!("{:.1} %", f32::from(b[6]) / 2.0)),
            ("Stick calibration disabled", on_off(b[7])),
            ("Absolute voltage cutoff", format!("{:.1} V", f32::from(b[8]) / 2.0)),
            ("Active brake power", format!("{} %", b[12])),
        ]);
    }
    rows.into_iter()
        .map(|(label, value)| Setting { label, value })
        .collect()
}

/// The bytes of the startup tune (AM32, Bluejay 0.12 and later). Both use the Bluejay melody format.
fn tune_range(settings: &[u8]) -> Option<std::ops::Range<usize>> {
    match family(settings)? {
        Family::Am32 => Some(TUNE),
        Family::Bluejay if settings[2] >= BLUEJAY_MELODY_LAYOUT => Some(BLUEJAY_TUNE),
        _ => None,
    }
}

/// True when the settings block has a startup tune.
pub fn tunes(settings: &[u8]) -> bool {
    tune_range(settings).is_some()
}

/// True when the firmware plays the tune of the settings, not its default beeps.
pub fn has_tune(settings: &[u8]) -> bool {
    tune_range(settings).is_some_and(|r| settings[r.start] != 0xff)
}

pub fn tune(settings: &[u8]) -> &[u8] {
    tune_range(settings).map_or(&[], |r| &settings[r])
}

/// `settings` with the startup tune `bytes`.
pub fn with_tune(settings: &[u8], bytes: &[u8; crate::tune::LEN]) -> Vec<u8> {
    let mut new = settings.to_vec();
    if let Some(r) = tune_range(settings) {
        new[r].copy_from_slice(bytes);
    }
    new
}

#[derive(Clone, Copy, Debug)]
pub enum Kind {
    /// 0 or 1.
    Switch,
    /// The value is the index of the option.
    Choice(&'static [&'static str]),
    /// Options with their raw values.
    Values(&'static [(u8, &'static str)]),
    /// Shown as raw * scale + add.
    Number {
        min: u8,
        max: u8,
        step: u8,
        scale: f32,
        add: f32,
        decimals: usize,
        unit: &'static str,
        /// The value at which the firmware turns the function off.
        off: Option<u8>,
    },
}

/// A setting that Oxide changes, with the raw values that the configurator of the firmware writes.
#[derive(Clone, Copy, Debug)]
pub struct Field {
    pub offset: usize,
    pub label: &'static str,
    pub kind: Kind,
    /// The raw value of the first option of a choice.
    pub first: u8,
    /// The settings layouts that have the field: AM32 byte 1, Bluejay byte 2.
    min_layout: u8,
    max_layout: u8,
    /// Major * 100 + minor, AM32 only.
    min_firmware: u16,
    /// Other conditions on the block, for example the hardware of the layout.
    only: fn(&[u8]) -> bool,
    /// What the setting does and when to change it, for the tooltip.
    pub help: &'static str,
}

const fn field(offset: usize, label: &'static str, kind: Kind) -> Field {
    Field {
        offset,
        label,
        kind,
        first: 0,
        min_layout: 0,
        max_layout: u8::MAX,
        min_firmware: 0,
        only: |_| true,
        help: "",
    }
}

const fn switch(offset: usize, label: &'static str) -> Field {
    field(offset, label, Kind::Switch)
}

const fn choice(offset: usize, label: &'static str, options: &'static [&'static str]) -> Field {
    field(offset, label, Kind::Choice(options))
}

const fn values(offset: usize, label: &'static str, options: &'static [(u8, &'static str)]) -> Field {
    field(offset, label, Kind::Values(options))
}

const fn num(offset: usize, label: &'static str, min: u8, max: u8, unit: &'static str) -> Field {
    let kind = Kind::Number {
        min,
        max,
        step: 1,
        scale: 1.0,
        add: 0.0,
        decimals: 0,
        unit,
        off: None,
    };
    field(offset, label, kind)
}

impl Field {
    const fn scaled(mut self, by: f32, plus: f32, places: usize) -> Self {
        if let Kind::Number {
            scale, add, decimals, ..
        } = &mut self.kind
        {
            (*scale, *add, *decimals) = (by, plus, places);
        }
        self
    }

    const fn step(mut self, n: u8) -> Self {
        if let Kind::Number { step, .. } = &mut self.kind {
            *step = n;
        }
        self
    }

    const fn off_at(mut self, v: u8) -> Self {
        if let Kind::Number { off, .. } = &mut self.kind {
            *off = Some(v);
        }
        self
    }

    /// A choice whose first option has the raw value `v`.
    const fn from(mut self, v: u8) -> Self {
        self.first = v;
        self
    }

    const fn since(mut self, layout: u8, firmware: u16) -> Self {
        (self.min_layout, self.min_firmware) = (layout, firmware);
        self
    }

    const fn layouts(mut self, from: u8, to: u8) -> Self {
        (self.min_layout, self.max_layout) = (from, to);
        self
    }

    const fn help(mut self, text: &'static str) -> Self {
        self.help = text;
        self
    }

    const fn only(mut self, when: fn(&[u8]) -> bool) -> Self {
        self.only = when;
        self
    }

    fn applies(&self, settings: &[u8]) -> bool {
        (self.only)(settings)
            && match family(settings) {
                Some(Family::Am32) => settings[1] >= self.min_layout && firmware(settings) >= self.min_firmware,
                Some(Family::Bluejay) => (self.min_layout..=self.max_layout).contains(&settings[2]),
                _ => true,
            }
    }

    pub fn valid(&self, v: u8) -> bool {
        match self.kind {
            Kind::Switch => v <= 1,
            Kind::Choice(options) => v >= self.first && usize::from(v - self.first) < options.len(),
            Kind::Values(options) => options.iter().any(|(raw, _)| *raw == v),
            Kind::Number { min, max, step, .. } => (min..=max).contains(&v) && (v - min).is_multiple_of(step),
        }
    }

    pub fn text(&self, v: u8) -> String {
        match self.kind {
            Kind::Switch => on_off(v),
            Kind::Choice(options) => v
                .checked_sub(self.first)
                .and_then(|i| options.get(usize::from(i)))
                .map_or(v.to_string(), |o| o.to_string()),
            Kind::Values(options) => options
                .iter()
                .find(|(raw, _)| *raw == v)
                .map_or(v.to_string(), |(_, o)| o.to_string()),
            // The firmware also turns the function off for values out of range, as the AM32 configurator shows.
            Kind::Number {
                off: Some(o), min, max, ..
            } if v == o || !(min..=max).contains(&v) => "Off".into(),
            Kind::Number { min, max, .. } if !(min..=max).contains(&v) => format!("{v} (not valid)"),
            Kind::Number {
                scale,
                add,
                decimals,
                unit,
                ..
            } => {
                let value = format!("{:.decimals$}", f32::from(v) * scale + add);
                match unit {
                    "" => value,
                    "°" => format!("{value}°"),
                    u => format!("{value} {u}"),
                }
            }
        }
    }
}

type Groups = &'static [(&'static str, &'static [Field])];

/// The settings of each ESC on its own.
const AM32_PER_ESC: &[Field] = &[
    switch(0x11, "Reversed").help(
        "Reverses the turn direction of this motor. Use it when a motor turns the \
        wrong way: you do not need to change the motor wires.",
    ),
    switch(0x12, "3D mode").help(
        "Bidirectional mode: the centre throttle stops the motor, lower values \
        turn it backwards. Use it only if the flight controller is set for it \
        (ArduPilot: SERVO_BLH_3DMASK), and never for a normal multicopter \
        flight.",
    ),
];
const BLHELI_S_PER_ESC: &[Field] = &[choice(
    0x0b,
    "Direction",
    &["Normal", "Reversed", "Bidirectional", "Bidirectional reversed"],
)
.from(1)
.help(
    "The turn direction of this motor. If a motor turns the wrong way, select \
    Reversed: you do not need to change the motor wires. Bidirectional (3D) \
    lets the motor turn in the two directions: the centre throttle stops the \
    motor. Use Bidirectional only if the flight controller is set for it \
    (ArduPilot: SERVO_BLH_3DMASK), and never for a normal multicopter \
    flight.",
)];

/// Bluejay has the direction of BLHeli_S. Only some layouts have an LED (the configurator checks the first letter
/// of the layout name).
const BLUEJAY_PER_ESC: &[Field] = &[
    BLHELI_S_PER_ESC[0],
    values(
        0x28,
        "LED",
        &[
            (0x00, "Off"),
            (0x03, "Blue"),
            (0x0c, "Green"),
            (0x30, "Red"),
            (0x0f, "Cyan"),
            (0x33, "Magenta"),
            (0x3c, "Yellow"),
            (0x3f, "White"),
        ],
    )
    .only(|b| b"EJMQU".contains(&b[0x41]))
    .help("The colour of the LED on the ESC. Only some ESC layouts have an LED."),
];

pub fn per_esc(settings: &[u8]) -> impl Iterator<Item = &'static Field> + '_ {
    let fields = match family(settings) {
        Some(Family::Am32) => AM32_PER_ESC,
        Some(Family::BlheliS) => BLHELI_S_PER_ESC,
        Some(Family::Bluejay) => BLUEJAY_PER_ESC,
        None => &[],
    };
    fields.iter().filter(|f| f.applies(settings))
}

/// The settings in the groups of the configurator of the firmware. An edit applies to all selected ESCs.
pub fn groups(settings: &[u8]) -> Groups {
    match family(settings) {
        Some(Family::Am32) => AM32_GROUPS,
        Some(Family::BlheliS) => BLHELI_S_GROUPS,
        Some(Family::Bluejay) => BLUEJAY_GROUPS,
        None => &[],
    }
}

/// Bluejay settings layouts 204 to 209, with the values of the ESC configurator (src/sources/Bluejay/settings.js).
const BLUEJAY_GROUPS: Groups = &[
    (
        "Motor",
        &[
            num(0x04, "Minimum startup power", 0, 255, "")
                .scaled(1000.0 / 2047.0, 1000.0, 0)
                .help(
                    "The power at which the motor starts to turn, on a throttle scale of 1000 \
                    to 2000. Increase it if a motor does not start smoothly or stutters at \
                    arming. Decrease it if the motors twitch too much at the start.",
                ),
            num(0x07, "Maximum startup power", 1, 75, "")
                .scaled(4.0, 1000.0, 0)
                .help(
                    "The highest power while the motor starts and turns slowly, on a throttle \
                    scale of 1000 to 2000. Increase it for heavy propellers or low-KV motors \
                    that do not start. Too much power can cause a desync at the start.",
                ),
            choice(
                0x09,
                "Rampup power",
                &[
                    "Off",
                    "1x (more protection)",
                    "2x",
                    "3x",
                    "4x",
                    "5x",
                    "6x",
                    "7x",
                    "8x",
                    "9x",
                    "10x",
                    "11x",
                    "12x",
                    "13x (less protection)",
                ],
            )
            .help(
                "Limits the power at low motor speed in relation to the speed. 1x gives \
                the most protection against desync and current spikes during a fast \
                throttle increase from low speed. Higher values give more punch from low \
                speed. Off gives no limit.",
            ),
            choice(
                0x15,
                "Motor timing",
                &[
                    "0° (low)",
                    "7.5° (medium low)",
                    "15° (medium)",
                    "22.5° (medium high)",
                    "30° (high)",
                ],
            )
            .from(1)
            .help(
                "When the ESC switches to the next motor coil, before the rotor reaches \
                it. More timing gives more speed and power, but more current and heat. \
                Less timing is more efficient and smooth. Medium high suits most \
                multicopter motors. Increase it only if a motor desyncs at high speed.",
            ),
            choice(0x1f, "Demag compensation", &["Off", "Low", "High"])
                .from(1)
                .help(
                    "Protects against desync: after a fast throttle increase, the motor coils \
                    can stay magnetised and hide the rotor position from the ESC. Demag \
                    compensation then cuts the power for a short time. High gives the most \
                    protection, with a little less punch. Use High for large propellers or \
                    low-KV motors that desync.",
                ),
            switch(0x06, "Dithering").layouts(0, 207).help(
                "Makes the low throttle steps finer: the ESC alternates between two power \
                values. It gives smoother motors at low throttle. Bluejay 0.21 and later \
                do not have this setting.",
            ),
            values(
                0x0a,
                "PWM frequency",
                &[(24, "24 kHz"), (48, "48 kHz"), (96, "96 kHz"), (0, "Dynamic")],
            )
            .layouts(209, u8::MAX)
            .help(
                "How often the ESC switches the motor power each second. 24 kHz gives the \
                finest throttle steps and the most low-speed torque. 96 kHz gives \
                smoother and quieter motors, with coarser throttle steps and more heat \
                in the ESC. 48 kHz is between the two. Dynamic changes the frequency \
                with the throttle: 96 kHz at low throttle, 48 kHz at medium throttle and \
                24 kHz at high throttle.",
            ),
            num(0x2c, "Dynamic PWM: 96 to 48 kHz threshold", 0, 255, "")
                .layouts(209, u8::MAX)
                .help(
                    "With dynamic PWM: the throttle at which the ESC changes from 96 kHz to \
                    48 kHz, from 0 to 255 (255 is full throttle). This value must not be \
                    above the 48 to 24 kHz threshold.",
                ),
            num(0x2b, "Dynamic PWM: 48 to 24 kHz threshold", 0, 255, "")
                .layouts(209, u8::MAX)
                .help(
                    "With dynamic PWM: the throttle at which the ESC changes from 48 kHz to \
                    24 kHz, from 0 to 255 (255 is full throttle).",
                ),
        ],
    ),
    (
        "Safety",
        &[
            choice(0x29, "Power rating", &["1S", "2S+"])
                .from(1)
                .layouts(206, u8::MAX)
                .help(
                    "Select 1S only for a 1S battery. With 1S, the ESC does not reset when \
                    the supply voltage drops under load. For 2S and more, keep 2S+: then the \
                    ESC resets safely at a voltage that is too low.",
                ),
            choice(
                0x23,
                "Temperature protection",
                &[
                    "Off", "80 °C", "90 °C", "100 °C", "110 °C", "120 °C", "130 °C", "140 °C",
                ],
            )
            .help(
                "The ESC reduces the motor power when its temperature is above this \
                limit. This protects the ESC, but the model can lose thrust in the air. \
                Off gives full power at all temperatures.",
            ),
            switch(0x2a, "Force EDT arm").layouts(207, u8::MAX).help(
                "The ESC arms only after the flight controller turns on extended DShot \
                telemetry (EDT). This prevents a start of the motors by a wrong signal. \
                If the flight controller does not turn on EDT (ArduPilot: \
                SERVO_DSHOT_ESC), the motors do not start.",
            ),
        ],
    ),
    (
        "Brake",
        &[
            switch(0x27, "Brake on stop").help(
                "At zero throttle, the ESC brakes the motor with the braking strength: \
                the motor stops fast and resists turning. Keep it off on a multicopter.",
            ),
            num(0x10, "Braking strength", 0, 255, "").help(
                "How strongly the ESC brakes the motor when the throttle decreases, and \
                at zero throttle with brake on stop. 255 gives the fastest response. \
                Lower values give softer stops and smaller current spikes, for example \
                with large propellers.",
            ),
        ],
    ),
    (
        "Beeps",
        &[
            num(0x1b, "Beep strength", 0, 255, "").help(
                "The loudness of the beeps at power-on and arming. Low values are quiet. \
                The beeps drive current through the motor: high values make the ESC and \
                the motor warm when the beeps continue for a long time. 0 turns the \
                beeps off.",
            ),
            num(0x1c, "Beacon strength", 0, 255, "").help(
                "The loudness of the beacon: the beeps that help you find a lost model. \
                The beacon starts when the ESC gets no signal for the beacon delay. A \
                loud beacon is easier to find, but it uses more battery and makes the \
                motor warm. 0 turns the beacon off.",
            ),
            choice(0x1d, "Beacon delay", &["1 min", "2 min", "5 min", "10 min", "Infinite"])
                .from(1)
                .help(
                    "The time without a throttle signal before the beacon starts. Infinite \
                    turns the beacon off.",
                ),
        ],
    ),
];

/// BLHeli_S 16.x, settings layout 33, with the values of the BLHeli_S configurators. Oxide leaves the throttle
/// range (PPM minimum, centre and maximum) to the stick calibration.
const BLHELI_S_GROUPS: Groups = &[
    (
        "Motor",
        &[
            choice(
                0x09,
                "Startup power",
                &[
                    "0.031", "0.047", "0.063", "0.094", "0.125", "0.188", "0.25", "0.38", "0.50", "0.75", "1.00",
                    "1.25", "1.50",
                ],
            )
            .from(1)
            .help(
                "The maximum power while the motor starts from a stop. Increase it if a \
                motor with large or heavy propellers does not start or shakes at the \
                start. Too much power can cause a desync or a hard jerk at the start.",
            ),
            choice(
                0x15,
                "Motor timing",
                &["Low", "Medium low", "Medium", "Medium high", "High"],
            )
            .from(1)
            .help(
                "When the ESC switches to the next motor coil, before the rotor reaches \
                it. More timing gives more speed and power, but more current and heat. \
                Less timing is more efficient and smooth. Medium high suits most \
                multicopter motors. Increase it only if a motor desyncs at high speed.",
            ),
            choice(0x1f, "Demag compensation", &["Off", "Low", "High"])
                .from(1)
                .help(
                    "Protects against desync: after a fast throttle increase, the motor coils \
                    can stay magnetised and hide the rotor position from the ESC. Demag \
                    compensation then cuts the power for a short time. High gives the most \
                    protection, with a little less punch. Use High for large propellers or \
                    low-KV motors that desync.",
                ),
            switch(0x24, "Low RPM power protection").help(
                "Limits the power at low motor speed, which protects a blocked or slow \
                motor from too much current. Turn it off only if a low-KV motor on a low \
                battery voltage cannot get to full power.",
            ),
            switch(0x27, "Brake on stop").help(
                "At zero throttle, the ESC shorts the motor coils: the motor stops fast \
                and resists turning. Keep it off on a multicopter. Use it for folding \
                propellers on an aeroplane.",
            ),
            choice(
                0x23,
                "Temperature protection",
                &[
                    "Off", "80 °C", "90 °C", "100 °C", "110 °C", "120 °C", "130 °C", "140 °C",
                ],
            )
            .help(
                "The ESC reduces the motor power when its temperature is above this \
                limit. This protects the ESC, but the model can lose thrust in the air. \
                Off gives full power at all temperatures.",
            ),
        ],
    ),
    (
        "Beeps",
        &[
            num(0x1b, "Beep strength", 1, 255, "").help(
                "The loudness of the beeps at power-on and arming. Low values are quiet. \
                The beeps drive current through the motor: high values make the ESC and \
                the motor warm when the beeps continue for a long time.",
            ),
            num(0x1c, "Beacon strength", 1, 255, "").help(
                "The loudness of the beacon: the beeps that help you find a lost model. \
                The beacon starts when the ESC gets no signal for the beacon delay. A \
                loud beacon is easier to find, but it uses more battery and makes the \
                motor warm.",
            ),
            choice(0x1d, "Beacon delay", &["1 min", "2 min", "5 min", "10 min", "Infinite"])
                .from(1)
                .help(
                    "The time without a throttle signal before the beacon starts. Infinite \
                    turns the beacon off.",
                ),
        ],
    ),
];

const AM32_GROUPS: Groups = &[
    (
        "Essentials",
        &[
            choice(0x2e, "Protocol", &["Auto", "DShot", "Servo", "Serial", "EDT arm"]).help(
                "The throttle signal from the flight controller. Auto finds the signal at \
                power-on. Select a protocol only if the automatic detection fails. EDT \
                arm: DShot, and the ESC arms only after the flight controller turns on \
                extended DShot telemetry.",
            ),
            switch(0x07, "Disable stick calibration").help(
                "With a servo PWM signal, the ESC learns the throttle range at power-on \
                when the throttle is high. Turn on this setting to prevent an accidental \
                calibration. DShot does not use it.",
            ),
        ],
    ),
    (
        "Motor",
        &[
            switch(0x16, "Stuck rotor protection").help(
                "Stops the motor when it does not turn after some start attempts, for \
                example when the propeller is blocked. This protects the motor and the \
                ESC from heat.",
            ),
            switch(0x1d, "Stall protection").help(
                "Increases the power when the motor speed becomes too low under load, so \
                that the motor does not stop. This is for crawlers and other slow \
                vehicles. Keep it off on a multicopter.",
            ),
            switch(0x27, "Hall sensors").help(
                "Uses the hall sensors of a sensored motor for the rotor position. Turn \
                it on only if the motor has hall sensors and they are connected.",
            ),
            switch(0x1f, "30 ms interval telemetry").help(
                "Sends the telemetry (voltage, current, temperature, speed) on the \
                telemetry wire every 30 ms without a request. Use it only if the flight \
                controller does not request the telemetry.",
            ),
            switch(0x14, "Complementary PWM").help(
                "Drives the low-side switches while the power is off (active \
                freewheeling). This gives less heat and a faster response when the \
                throttle decreases. Keep it on unless the ESC hardware needs it off.",
            ),
            choice(0x15, "PWM type", &["Fixed", "Variable", "By RPM"]).help(
                "Fixed: the ESC always uses the PWM frequency. Variable and By RPM: the \
                ESC changes the frequency with the motor speed, and By RPM does not use \
                the PWM frequency setting.",
            ),
            switch(0x2f, "Auto timing advance").help(
                "The ESC sets the timing advance automatically from the motor behaviour. \
                The timing advance setting then has no effect.",
            ),
            num(0x17, "Timing advance", 10, 42, "°").scaled(0.9375, -9.375, 1).help(
                "When the ESC switches to the next motor coil, before the rotor reaches \
                it. More timing gives more speed and power, but more current and heat. \
                15 to 22.5° suits most multicopter motors. Increase it only if a motor \
                desyncs at high speed.",
            ),
            num(0x19, "Startup power", 50, 150, "%").help(
                "The power while the motor starts from a stop. Increase it if a motor \
                with large or heavy propellers does not start or shakes at the start. \
                Too much power can cause a desync or a jerk.",
            ),
            num(0x1a, "Motor KV", 0, 255, "").scaled(40.0, 20.0, 0).help(
                "The KV value on the motor label (speed in rpm per volt). Set the value \
                of your motor: AM32 uses it to calculate the motor speed.",
            ),
            num(0x1b, "Motor poles", 2, 36, "").step(2).help(
                "The number of magnets in the motor bell. Count them, or refer to the \
                motor data: most 22xx and larger motors have 14, small motors often 12. \
                AM32 uses it to calculate the motor speed.",
            ),
            num(0x1e, "Beep volume", 0, 11, "")
                .help("The loudness of the beeps at power-on and arming, from 0 (off) to 11."),
            num(0x18, "PWM frequency", 8, 144, "kHz").help(
                "How often the ESC switches the motor power each second. Higher values \
                give smoother and quieter motors, but more heat in the ESC. Lower values \
                give more low-speed torque. 24 kHz suits most multicopters.",
            ),
            choice(
                0x0e,
                "Demag compensation",
                &["Off", "Coast only", "1/32 power cut", "1/16 power cut", "1/8 power cut"],
            )
            .since(4, 222)
            .help(
                "Protects against desync: after a fast throttle increase, the motor coils \
                can stay magnetised and hide the rotor position. Coast only lets the \
                motor coast; the power cuts are stronger protection with less punch. Use \
                a stronger value for large propellers or low-KV motors that desync.",
            ),
        ],
    ),
    (
        "Extended",
        &[
            num(0x05, "Ramp rate", 1, 250, "% duty cycle per ms")
                .scaled(0.1, 0.0, 1)
                .help(
                    "The maximum power increase per millisecond. Lower values give a softer \
                    throttle response and prevent a desync with heavy propellers. Higher \
                    values give a faster response.",
                ),
            num(0x06, "Minimum duty cycle", 0, 50, "%").scaled(0.5, 0.0, 1).help(
                "The lowest power while the motor turns. Increase it if the motor stops \
                or stutters at low throttle.",
            ),
        ],
    ),
    (
        "Limits",
        &[
            choice(0x24, "Low voltage cutoff", &["Off", "Cell based", "Absolute"]).help(
                "Reduces the power when the battery voltage is too low. Cell based uses \
                the cell count that the ESC finds at power-on; Absolute uses a fixed \
                voltage. On an aircraft, a cutoff in the air can cause a crash: use the \
                battery failsafe of the flight controller instead, and keep this off.",
            ),
            num(0x25, "Cutoff voltage per cell", 0, 100, "V")
                .scaled(0.01, 2.5, 2)
                .help(
                    "With a cell-based cutoff: the voltage of one cell at which the ESC \
                    reduces the power.",
                ),
            num(0x08, "Absolute cutoff voltage", 2, 200, "V")
                .scaled(0.5, 0.0, 1)
                .help(
                    "With an absolute cutoff: the battery voltage at which the ESC reduces \
                    the power.",
                ),
            num(0x2b, "Temperature limit", 70, 141, "°C").off_at(141).help(
                "The ESC reduces the motor power above this temperature. This protects \
                the ESC, but the model can lose thrust in the air. The highest value \
                turns the limit off.",
            ),
            num(0x2c, "Current limit", 1, 101, "A")
                .scaled(2.0, 0.0, 0)
                .off_at(101)
                .help(
                    "The ESC reduces the motor power above this current. It needs a current \
                    sensor on the ESC. The highest value turns the limit off.",
                ),
        ],
    ),
    (
        "Current control",
        &[
            num(0x09, "Current P", 0, 255, "").scaled(2.0, 0.0, 0).help(
                "The proportional gain of the current limit. Keep the default unless the \
                current limit oscillates. Only used with a current limit.",
            ),
            num(0x0a, "Current I", 0, 255, "").help(
                "The integral gain of the current limit. Keep the default unless the \
                current limit oscillates. Only used with a current limit.",
            ),
            num(0x0b, "Current D", 0, 255, "").scaled(2.0, 0.0, 0).help(
                "The derivative gain of the current limit. Keep the default unless the \
                current limit oscillates. Only used with a current limit.",
            ),
        ],
    ),
    (
        "Sinusoidal startup",
        &[
            switch(0x13, "Sinusoidal startup").help(
                "Starts the motor with a smooth sine drive up to the sine mode range, \
                then changes to the normal drive. It gives a quiet and smooth start, for \
                example for gimbals, cars or large propellers.",
            ),
            num(0x28, "Sine mode range", 5, 25, "%").help(
                "With sinusoidal startup: the throttle in percent up to which the ESC \
                uses the sine drive.",
            ),
            num(0x2d, "Sine mode power", 1, 10, "").help(
                "With sinusoidal startup: the power of the sine drive. Increase it if the \
                motor does not start in sine mode.",
            ),
        ],
    ),
    (
        "Brake",
        &[
            choice(0x1c, "Brake on stop", &["Off", "Brake on stop", "Active brake"]).help(
                "At zero throttle: Off lets the motor turn freely. Brake on stop shorts \
                the motor coils, so the motor stops fast. Active brake holds the motor \
                with the active brake power. Keep it off on a multicopter.",
            ),
            switch(0x26, "Car type reverse braking").help(
                "In bidirectional mode, like a car ESC: the first reverse throttle \
                brakes, and reverse starts only after the throttle returned to neutral.",
            ),
            choice(
                0x0d,
                "Brake on zero throttle",
                &[
                    "Default",
                    "Coast",
                    "Brake",
                    "Brake on stop after 1 s",
                    "Brake on stop after 2 s",
                    "Brake on stop after 3 s",
                    "Brake on stop after 4 s",
                    "Brake on stop after 5 s",
                    "Brake on stop after 6 s",
                    "Brake on stop after 7 s",
                ],
            )
            .since(4, 0)
            .help(
                "What the ESC does at zero throttle: coast, brake, or coast first and \
                brake after the selected time. Default uses the brake on stop setting.",
            ),
            num(0x29, "Brake strength", 1, 10, "").help(
                "In bidirectional car mode: the brake force at neutral throttle (drag \
                brake).",
            ),
            num(0x2a, "Running brake level", 1, 10, "").help(
                "In bidirectional car mode: the brake force when the throttle decreases \
                while the motor turns.",
            ),
            num(0x0c, "Active brake power", 0, 10, "%")
                .scaled(0.5, 0.0, 1)
                .off_at(0)
                .help("With active brake: the power that holds the stopped motor."),
        ],
    ),
    (
        "Servo",
        &[
            num(0x20, "Low threshold", 0, 255, "µs").scaled(2.0, 750.0, 0).help(
                "With a servo PWM signal: the pulse width for zero throttle. Stick \
                calibration sets it automatically.",
            ),
            num(0x21, "High threshold", 0, 255, "µs").scaled(2.0, 1750.0, 0).help(
                "With a servo PWM signal: the pulse width for full throttle. Stick \
                calibration sets it automatically.",
            ),
            num(0x22, "Neutral", 0, 255, "µs").scaled(1.0, 1374.0, 0).help(
                "With a servo PWM signal in bidirectional mode: the pulse width at which \
                the motor stops.",
            ),
            num(0x23, "Dead band", 0, 100, "").help(
                "With a servo PWM signal in bidirectional mode: the range around neutral \
                in which the motor stays stopped.",
            ),
        ],
    ),
];

fn firmware(settings: &[u8]) -> u16 {
    u16::from(settings[3]) * 100 + u16::from(settings[4])
}

/// The settings that Oxide can change on this ESC.
pub fn fields(settings: &[u8]) -> impl Iterator<Item = &'static Field> + '_ {
    groups(settings)
        .iter()
        .flat_map(|(_, f)| f.iter())
        .filter(|f| f.applies(settings))
        .chain(per_esc(settings))
}

/// True when the firmware ignores the setting at `offset` because of other settings in the block. The AM32
/// configurator disables these controls.
pub fn ignored(offset: usize, b: &[u8]) -> bool {
    match family(b) {
        // The thresholds apply only to the dynamic PWM frequency.
        Some(Family::Bluejay) => return matches!(offset, 0x2b | 0x2c) && b[0x0a] != 0,
        Some(Family::Am32) => {}
        _ => return false,
    }
    let car_reverse = b[0x26] != 0;
    match offset {
        0x17 => b[0x2f] == 1,
        0x18 => b[0x15] > 1,
        0x25 => b[0x24] != 1,
        0x08 => b[0x24] != 2,
        0x28 | 0x2d => b[0x13] == 0 || car_reverse,
        0x29 => b[0x1c] == 0 || car_reverse,
        0x2a => car_reverse,
        0x0c => b[0x1c] != 2,
        // The firmware uses the current controller only with a current limit of 1 to 100 (2 to 200 A).
        0x09..=0x0b => !(1..=100).contains(&b[0x2c]),
        _ => false,
    }
}

/// Ok when Oxide can change the settings of this block.
pub fn editable(settings: &[u8]) -> Result<(), String> {
    let [boot, layout, revision, main, sub, ..] = *settings else {
        return Err("The settings block is short.".into());
    };
    match family(settings) {
        None => return Err("Oxide does not know this settings block.".into()),
        Some(Family::BlheliS) if boot == 0xff => {
            return Err("The ESC has empty settings. Power the ESC off and on, then read again.".into());
        }
        Some(Family::BlheliS) if boot != 16 || revision != BLHELI_S_LAYOUT => {
            return Err("Oxide changes only BLHeli_S 16, settings layout 33.".into());
        }
        Some(Family::BlheliS) => return Ok(()),
        Some(Family::Bluejay) if boot == 0xff => {
            return Err("The ESC has empty settings. Power the ESC off and on, then read again.".into());
        }
        Some(Family::Bluejay) if !BLUEJAY_LAYOUTS.contains(&revision) => {
            return Err("Oxide changes only Bluejay 0.15 to 0.22 (settings layout 204 to 209).".into());
        }
        Some(Family::Bluejay) => return Ok(()),
        Some(Family::Am32) => {}
    }
    if boot != 1 {
        return Err("The last firmware flash is not complete. Flash the AM32 firmware again.".into());
    }
    if main <= 1 {
        return Err("The ESC has new, empty settings. Power the ESC off and on, then read again.".into());
    }
    if !(3..=4).contains(&layout) || u16::from(main) * 100 + u16::from(sub) < 219 {
        return Err("Oxide changes only AM32 2.19 or later, with settings version 3 or 4.".into());
    }
    Ok(())
}

/// A settings write to one ESC. Only `edit` and `restore` make one, after their checks.
#[derive(Clone, Debug)]
pub struct Job {
    index: u8,
    signature: u16,
    name: Option<String>,
    /// The block that the ESC held at the read. The ESC must still hold it before the write.
    read: Vec<u8>,
    new: Vec<u8>,
}

impl Job {
    /// A write of `new` that changes only settings that Oxide knows, each to a value that the firmware accepts, and
    /// the startup tune. The firmware reads any tune bytes safely.
    pub fn edit(esc: &EscInfo, new: Vec<u8>) -> Result<Job, String> {
        editable(&esc.settings)?;
        if new.len() != esc.settings.len() {
            return Err("The settings block is short.".into());
        }
        let tune = tune_range(&esc.settings).unwrap_or(0..0);
        let changed = esc.settings.iter().zip(&new).enumerate().filter(|(_, (a, b))| a != b);
        for (i, (_, v)) in changed.filter(|(i, _)| !tune.contains(i)) {
            let f = fields(&esc.settings)
                .find(|f| f.offset == i)
                .ok_or(format!("Byte {i} is not a setting that Oxide changes."))?;
            if !f.valid(*v) {
                return Err(format!("{}: the value {v} is not valid.", f.label));
            }
        }
        // The configurator keeps the change to 48 kHz at or below the change to 24 kHz.
        if family(&new) == Some(Family::Bluejay) && new[2] >= 209 && new[0x0a] == 0 && new[0x2c] > new[0x2b] {
            return Err("Dynamic PWM: the change to 48 kHz must not be above the change to 24 kHz.".into());
        }
        Ok(Job::new(esc, new))
    }

    /// A write of a backup file of this ESC, or of its block in a configuration file of all ESCs. The firmware
    /// version and the settings version must agree.
    pub fn restore(esc: &EscInfo, file: Vec<u8>) -> Result<Job, String> {
        let size = esc.settings.len();
        let file = match file.len() > size && file.len().is_multiple_of(size) {
            true => file
                .chunks(size)
                .nth(esc.index as usize)
                .ok_or(format!("The configuration file has no ESC {}.", esc.index + 1))?
                .to_vec(),
            false => file,
        };
        let (name, same) = match family(&esc.settings) {
            Some(Family::Am32) => (
                "AM32",
                (0..5).filter(|i| *i != BOOTLOADER_VERSION_BYTE).collect::<Vec<_>>(),
            ),
            // Revision, layout and the layout and MCU names.
            Some(Family::BlheliS) => ("BLHeli_S", (0..3).chain(0x40..0x60).collect()),
            Some(Family::Bluejay) => ("Bluejay", (0..3).chain(0x40..0x60).collect()),
            None => return Err("Oxide does not know the settings of this ESC.".into()),
        };
        if file.len() != size {
            return Err(format!("The file is not a {name} settings backup of {size} bytes."));
        }
        if same.iter().any(|i| file[*i] != esc.settings[*i]) {
            return Err(format!(
                "The backup is from a different {name} version or ESC, or a failed flash. Oxide restores only to \
                 the same {name} version."
            ));
        }
        Ok(Job::new(esc, file))
    }

    fn new(esc: &EscInfo, new: Vec<u8>) -> Job {
        Job {
            index: esc.index,
            signature: esc.signature,
            name: esc.file_name.clone(),
            read: esc.settings.clone(),
            new,
        }
    }

    pub fn changes(&self) -> bool {
        self.new != self.read
    }
}

/// The blocks of all ESCs in ESC order: the configuration file. Fails when an ESC was not read.
/// Why Oxide changes no settings of these ESCs, or None when all were read and have the same firmware, version and
/// settings layout. Settings of a mix can have the same offset and name but another meaning.
pub fn mismatch(escs: &[Result<EscInfo, String>]) -> Option<String> {
    let mut groups: Vec<(String, Vec<String>)> = Vec::new();
    for (i, esc) in escs.iter().enumerate() {
        let kind = match esc {
            Ok(e) => version_text(&e.settings).map_or_else(
                || "unknown settings".into(),
                |(f, l)| format!("{f}, {}", l.to_lowercase()),
            ),
            Err(_) => "not read".into(),
        };
        match groups.iter_mut().find(|(k, _)| *k == kind) {
            Some((_, n)) => n.push((i + 1).to_string()),
            None => groups.push((kind, vec![(i + 1).to_string()])),
        }
    }
    let unread = groups.iter().any(|(k, _)| k == "not read" || k == "unknown settings");
    (groups.len() > 1 || unread).then(|| {
        groups
            .iter()
            .map(|(k, n)| format!("ESC {}: {k}", n.join(", ")))
            .collect::<Vec<_>>()
            .join("; ")
    })
}

pub fn configuration(escs: &[Result<EscInfo, String>]) -> Result<Vec<u8>, String> {
    let size = escs
        .iter()
        .find_map(|e| e.as_ref().ok())
        .map_or(0, |e| e.settings.len());
    let mut file = Vec::with_capacity(escs.len() * size);
    for (i, esc) in escs.iter().enumerate() {
        match esc {
            Ok(e) if size > 0 && e.settings.len() == size => file.extend_from_slice(&e.settings),
            Ok(_) => {
                return Err(
                    "The ESCs have different firmware. Oxide saves a configuration only of ESCs with the same \
                     firmware."
                        .into(),
                );
            }
            _ => {
                return Err(format!(
                    "Oxide did not read ESC {}. Read the ESC settings again.",
                    i + 1
                ));
            }
        }
    }
    Ok(file)
}

/// The writes that restore a configuration file to all ESCs.
pub fn restore_all(escs: &[Result<EscInfo, String>], file: &[u8]) -> Result<Vec<Job>, String> {
    let size = escs
        .iter()
        .find_map(|e| e.as_ref().ok())
        .map_or(0, |e| e.settings.len());
    if size == 0 || file.len() != escs.len() * size {
        return Err(format!("The file is not a configuration of {} ESCs.", escs.len()));
    }
    escs.iter()
        .map(|esc| {
            let esc = esc.as_ref().map_err(|_| "Read the ESC settings again.".to_string())?;
            Job::restore(esc, file.to_vec()).map_err(|e| format!("ESC {}: {e}", esc.index + 1))
        })
        .collect()
}

/// The flash that the bootloader reads, in bytes from address 0 of the 4-way interface: the firmware and the
/// settings. A SiLabs bootloader refuses reads above (EFM8BB51: from 0x3800, 2026-12-08). The AM32 bootloader is at
/// the start and is included.
pub fn flash_size(signature: u16) -> Option<usize> {
    match signature {
        0xe8b1 | 0xe8b2 => Some(0x1c00),
        0xe8b5 => Some(0x3800),
        0x1f06 => Some(0x8000),
        0x3506 => Some(0x10000),
        _ => None,
    }
}

/// The flash of one ESC as its bootloader reads it.
pub struct FlashDump {
    pub index: u8,
    pub signature: u16,
    pub bytes: Vec<u8>,
    /// The read that failed. `bytes` holds the flash before it.
    pub error: Option<String>,
}

/// Saves a flash dump in the backup folder and returns its path. The name tells the ESC, the chip and, for a
/// dump that is not complete, "part".
pub fn save_dump(dump: &FlashDump) -> Result<PathBuf, String> {
    let dir = backup_dir().ok_or("Oxide found no folder for the backup.")?;
    std::fs::create_dir_all(&dir).map_err(|e| format!("Cannot make {}: {e}", dir.display()))?;
    let secs = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    let part = if dump.error.is_some() { "_part" } else { "" };
    let path = dir.join(format!(
        "esc{}_flash_{:04x}{part}_{secs}.bin",
        dump.index + 1,
        dump.signature
    ));
    save_new(&path, &dump.bytes)?;
    Ok(path)
}

/// A BLHeli_S or Bluejay release file for a SiLabs chip, as it goes into the flash.
#[derive(Clone, Debug)]
pub struct SilabsFirmware {
    /// The flash below the bootloader, with 0xff where the file has no data.
    pub image: Vec<u8>,
    /// The layout tag in the file, for example B_X_20. It must agree with the tag in the ESC.
    pub layout: String,
    /// The chip that the file is for.
    pub signature: u16,
}

impl SilabsFirmware {
    /// The firmware and its version, for example "Bluejay 0.21", from the settings in the file.
    pub fn name(&self) -> String {
        self.version()
            .map_or_else(|| "Unknown firmware".into(), |(name, _)| name)
    }

    /// The firmware and the settings layout, as [`version_text`] gives them for an ESC.
    pub fn version(&self) -> Option<(String, String)> {
        let at = silabs_flash(self.signature).map_or(0, |(a, _)| usize::from(a));
        let block = |size: usize| self.image.get(at..at + size).unwrap_or_default();
        [BLUEJAY_SIZE, BLHELI_S_SIZE]
            .into_iter()
            .find_map(|size| version_text(block(size)))
    }
}

/// One step of a firmware flash. Addresses are in the flash of the ESC.
#[derive(Debug, PartialEq)]
enum Op {
    /// Erases the page that holds the address.
    Erase(usize),
    Write(usize, Vec<u8>),
    /// Reads back and compares.
    Verify(usize, Vec<u8>),
}

/// The settings name that tells that a flash did not complete, as the ESC configurator writes it.
const FLASH_FAILED: &[u8; 16] = b"**FLASH*FAILED**";
/// The 8051 long jump.
const LJMP: u8 = 0x02;

/// The steps to flash `image` into a SiLabs ESC whose BLHeli_S settings block is `old`, in the order of the ESC
/// configurator (FourWay.js, flashSiLabs). An interrupted flash leaves the bootloader reachable, except in two short
/// windows: while page 1 gets the jump (step 2), and while pages 0 and 1 are written again (step 4):
/// 1. The settings page gets the old settings with the name **FLASH*FAILED**: the tags stay for a new try.
/// 2. Page 1 starts with a jump to the bootloader, then page 0 is erased: from address 0, the chip runs through the
///    erased page 0 (0xff is a one-byte instruction) to that jump.
/// 3. Pages 2 to the page before the settings, 4. pages 0 and 1, 5. the settings page.
fn silabs_flash_plan(
    image: &[u8],
    old: &[u8],
    page: usize,
    settings: usize,
    bootloader: usize,
) -> Result<Vec<Op>, String> {
    let end = image.len();
    let pages = end / page;
    if pages < 4 || !end.is_multiple_of(page) || settings != (pages - 1) * page || old.len() != BLHELI_S_SIZE {
        return Err("Oxide does not know the flash layout of this chip".into());
    }
    let mut ops = Vec::new();
    let write = |ops: &mut Vec<Op>, range: std::ops::Range<usize>| {
        for at in range.clone().step_by(256) {
            let chunk = &image[at..(at + 256).min(range.end)];
            // Writing 0xff changes nothing in erased flash.
            if chunk.iter().any(|b| *b != 0xff) {
                ops.push(Op::Write(at, chunk.to_vec()));
            }
        }
        for at in range.clone().step_by(256) {
            ops.push(Op::Verify(at, image[at..(at + 256).min(range.end)].to_vec()));
        }
    };
    let mut marked = old.to_vec();
    marked[0x60..0x70].copy_from_slice(FLASH_FAILED);
    ops.push(Op::Erase(settings));
    ops.push(Op::Write(settings, marked.clone()));
    ops.push(Op::Verify(settings, marked));

    let jump = vec![LJMP, (bootloader >> 8) as u8, bootloader as u8];
    ops.push(Op::Erase(page));
    ops.push(Op::Write(page, jump.clone()));
    ops.push(Op::Verify(page, jump));
    ops.push(Op::Erase(0));
    for at in (0..page).step_by(256) {
        ops.push(Op::Verify(at, vec![0xff; 256.min(page - at)]));
    }

    for p in 2..pages - 1 {
        ops.push(Op::Erase(p * page));
    }
    write(&mut ops, 2 * page..settings);
    ops.push(Op::Erase(0));
    ops.push(Op::Erase(page));
    write(&mut ops, 0..2 * page);
    ops.push(Op::Erase(settings));
    write(&mut ops, settings..end);
    Ok(ops)
}

/// The address of the BLHeli bootloader of a SiLabs chip, as in the ESC configurator (Hardware/Silabs.js). On the
/// EFM8BB51 it is not next to the firmware: the release files have it at 0xF000.
fn silabs_bootloader(signature: u16) -> Option<usize> {
    match signature {
        0xe8b1 | 0xe8b2 => Some(0x1c00),
        0xe8b5 => Some(0xf000),
        _ => None,
    }
}

/// The MCU tag of BLHeli_S and Bluejay for a SiLabs chip.
fn silabs_mcu_tag(signature: u16) -> Option<&'static [u8; 16]> {
    match signature {
        0xe8b1 => Some(b"#BLHELI$EFM8B10#"),
        0xe8b2 => Some(b"#BLHELI$EFM8B21#"),
        0xe8b5 => Some(b"#BLHELI$EFM8B51#"),
        _ => None,
    }
}

/// The layout in a release file name: B_X_20_REV16_7.HEX and B-X-20_48_v0.21.0.hex give B_X_20.
fn layout_from_name(name: &str) -> Option<String> {
    let name = name.rsplit(['/', '\\']).next()?.to_ascii_uppercase().replace('-', "_");
    let mut parts = name.split('_');
    let (a, b, c) = (parts.next()?, parts.next()?, parts.next()?);
    let letter = |s: &str| s.len() == 1 && s.bytes().all(|b| b.is_ascii_uppercase());
    let number = |s: &str| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit());
    (letter(a) && letter(b) && number(c)).then(|| format!("{a}_{b}_{c}"))
}

/// Reads a BLHeli_S or Bluejay release file for the chip with `signature`. It refuses a file for another chip and a
/// file whose name and layout tag do not agree. It keeps only the flash below [`flash_size`].
pub fn silabs_hex(name: &str, text: &str, signature: u16) -> Result<SilabsFirmware, String> {
    let (Some(flash), Some((settings, _)), Some(mcu)) = (
        flash_size(signature),
        silabs_flash(signature),
        silabs_mcu_tag(signature),
    ) else {
        return Err(format!("Oxide cannot flash a chip with the signature {signature:04x}."));
    };
    let data = crate::ihex::parse(text)?;
    // Release files also hold the bootloader and the lock byte, above the flash that Oxide writes.
    let image = crate::ihex::image(&data, 0..flash as u32);
    if image[0] == 0xff {
        return Err("The HEX file has no firmware at address 0.".into());
    }
    let tags = settings as usize + 0x40;
    if image[tags + 16..tags + 32] != mcu[..] {
        let found = String::from_utf8_lossy(&image[tags + 16..tags + 32]).into_owned();
        return Err(format!(
            "The file is for the MCU {found:?}, the ESC has {:?}.",
            String::from_utf8_lossy(mcu)
        ));
    }
    let layout = blheli_name(&image[tags..tags + 16]).ok_or("The HEX file has no layout tag.")?;
    match layout_from_name(name) {
        Some(n) if n != layout => Err(format!(
            "The file name tells {n}, the layout tag in the file is {layout}."
        )),
        _ => Ok(SilabsFirmware {
            image,
            layout,
            signature,
        }),
    }
}

#[cfg_attr(not(test), allow(dead_code))]
impl Job {
    /// A write that puts the tags of a release file back into a BLHeli_S ESC that lost them, and keeps its settings.
    /// `dump` is the whole flash of the ESC: its code must be the code of the file, so the file is the firmware
    /// that the ESC runs.
    pub fn restore_tags(dump: &FlashDump, fw: &SilabsFirmware) -> Result<Job, String> {
        let (settings, _) = silabs_flash(dump.signature).ok_or("not a SiLabs ESC")?;
        let at = usize::from(settings);
        if dump.error.is_some() || Some(dump.bytes.len()) != flash_size(dump.signature) {
            return Err("the flash dump is not complete".into());
        }
        if dump.bytes.len() != fw.image.len() || dump.bytes[..at] != fw.image[..at] {
            return Err("the ESC runs other firmware than the file".into());
        }
        let read = dump.bytes[at..at + BLHELI_S_SIZE].to_vec();
        if read[..3] != fw.image[at..at + 3] {
            return Err("the settings in the ESC are for another firmware version".into());
        }
        if read[0x40..].iter().any(|b| *b != 0xff) {
            return Err("the ESC has its tags. Nothing to restore".into());
        }
        let mut new = read.clone();
        new[0x40..].copy_from_slice(&fw.image[at + 0x40..at + BLHELI_S_SIZE]);
        if family(&new) != Some(Family::BlheliS) {
            return Err("the file is not BLHeli_S".into());
        }
        Ok(Job {
            index: dump.index,
            signature: dump.signature,
            name: Some(format!("{}_before_tags", fw.layout)),
            read,
            new,
        })
    }
}

pub fn backup_dir() -> Option<PathBuf> {
    #[cfg(test)]
    if FAKE_FC.with(|c| c.get()) {
        return Some(std::env::temp_dir().join("oxide-test-esc-backups"));
    }
    Some(crate::diag::data_dir()?.join("esc-backups"))
}

/// Saves the block that each job replaces, and returns the folder.
pub fn save_backups(jobs: &[Job]) -> Result<PathBuf, String> {
    let dir = backup_dir().ok_or("Oxide found no folder for the backup.")?;
    std::fs::create_dir_all(&dir).map_err(|e| format!("Cannot make {}: {e}", dir.display()))?;
    let secs = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    for job in jobs {
        let name = format!(
            "esc{}_{}_{secs}.bin",
            job.index + 1,
            job.name.as_deref().unwrap_or("ESC")
        );
        save_new(&dir.join(name), &job.read)?;
    }
    Ok(dir)
}

/// Writes a file that does not replace one: a second backup in the same second gets a number.
fn save_new(path: &std::path::Path, data: &[u8]) -> Result<(), String> {
    use std::io::Write;
    for n in 1..100 {
        let try_path = match n {
            1 => path.to_path_buf(),
            n => path.with_extension(format!("{n}.bin")),
        };
        match std::fs::File::create_new(&try_path) {
            Ok(mut f) => {
                return f
                    .write_all(data)
                    .map_err(|e| format!("Cannot save {}: {e}", try_path.display()));
            }
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(e) => return Err(format!("Cannot save {}: {e}", try_path.display())),
        }
    }
    Err(format!("Cannot save {}: too many backups", path.display()))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An Intel HEX file with the bytes at their addresses.
    fn hex_file(chunks: &[(u16, &[u8])]) -> String {
        let mut out = String::new();
        for (address, bytes) in chunks {
            for (i, row) in bytes.chunks(16).enumerate() {
                let a = address + 16 * i as u16;
                let mut rec = vec![row.len() as u8, (a >> 8) as u8, a as u8, 0];
                rec.extend_from_slice(row);
                rec.push(rec.iter().fold(0u8, |s, b| s.wrapping_sub(*b)));
                out += &format!(":{}\n", rec.iter().map(|b| format!("{b:02X}")).collect::<String>());
            }
        }
        out + ":00000001FF\n"
    }

    #[test]
    fn reads_a_blheli_s_release_file() {
        let tags = b"#B_X_20#        #BLHELI$EFM8B51#                ";
        let code: &[u8] = &[0x02, 0x0d, 0x90];
        let file = hex_file(&[(0, code), (0x3040, tags), (0xf000, &[0xc2, 0xaf])]);
        let fw = silabs_hex("B_X_20_REV16_7.HEX", &file, 0xe8b5).unwrap();
        assert_eq!((fw.layout.as_str(), fw.image.len()), ("B_X_20", 0x3800));
        assert_eq!(&fw.image[..4], &[0x02, 0x0d, 0x90, 0xff]);
        assert_eq!(&fw.image[0x3040..0x3070], &tags[..]);
        // Bluejay names its files with dashes and the PWM frequency.
        assert!(silabs_hex("/x/B-X-20_48_v0.21.0.hex", &file, 0xe8b5).is_ok());
        assert!(silabs_hex("own.hex", &file, 0xe8b5).is_ok());

        for (name, file, sig, error) in [
            ("C_H_15_REV16_7.HEX", file.clone(), 0xe8b5, "file name tells C_H_15"),
            ("B_X_20_REV16_7.HEX", file.clone(), 0xe8b2, "MCU"),
            ("B_X_20_REV16_7.HEX", file.clone(), 0x1f06, "cannot flash"),
            (
                "x.hex",
                hex_file(&[(0, code), (0x3050, &tags[16..])]),
                0xe8b5,
                "no layout tag",
            ),
            ("x.hex", hex_file(&[(0x3040, tags)]), 0xe8b5, "no firmware"),
            ("x.hex", file.replace(":00000001FF\n", ""), 0xe8b5, "end record"),
        ] {
            let err = silabs_hex(name, &file, sig).err().unwrap_or_default();
            assert!(err.contains(error), "{name} {sig:04x}: {err}");
        }
    }

    /// Reads a real release file against a flash dump: OXIDE_HEX=<file> OXIDE_DUMP=<dump> cargo test release_file
    /// -- --ignored --nocapture
    #[test]
    #[ignore]
    fn release_file_against_a_dump() {
        let (hex, dump) = (
            std::env::var("OXIDE_HEX").unwrap(),
            std::env::var("OXIDE_DUMP").unwrap(),
        );
        let fw = silabs_hex(&hex, &std::fs::read_to_string(&hex).unwrap(), 0xe8b5).unwrap();
        let dump = std::fs::read(dump).unwrap();
        let differ: Vec<usize> = (0..dump.len()).filter(|&a| dump[a] != fw.image[a]).collect();
        println!("layout {}, {} bytes differ: {:x?}", fw.layout, differ.len(), differ);
    }

    #[test]
    fn four_way_frames_have_an_xmodem_checksum() {
        assert_eq!(crc16_xmodem(b"123456789"), 0x31c3);
        let frame = four_way(CMD_DEVICE_READ, 0x7c00, &[176]);
        assert_eq!(&frame[..6], &[0x2f, 0x3a, 0x7c, 0x00, 1, 176]);

        let mut reply = vec![0x2e, 0x3a, 0x7c, 0x00, 2, 0xaa, 0xbb, ACK_OK];
        reply.extend_from_slice(&crc16_xmodem(&reply).to_be_bytes());
        let mut buf = vec![0x2e, 0x00]; // A false start.
        buf.extend_from_slice(&reply);
        let expected = Reply {
            cmd: 0x3a,
            address: 0x7c00,
            params: vec![0xaa, 0xbb],
            ack: ACK_OK,
        };
        assert_eq!(four_way_reply(&buf), Some((expected, buf.len())));
        *buf.last_mut().unwrap() ^= 1;
        assert_eq!(four_way_reply(&buf), None);
    }

    /// A flight controller with one ESC, as ArduPilot answers on its USB port: AM32 on an AT32F421, or with
    /// `silabs` BLHeli_S on an EFM8BB21. The session runs on the link; the result is the flash at the end, or None
    /// when the session did not exit.
    #[cfg(unix)]
    fn with_fake_fc<T>(
        flash: Vec<u8>,
        writes_fail: bool,
        silabs: bool,
        session: impl FnOnce(RawPort) -> T,
    ) -> (T, Option<Vec<u8>>) {
        fake_fc(flash, writes_fail, silabs, false, session)
    }

    /// The fake flight controller of [`with_fake_fc`]. With `betaflight`, it answers each frame at once.
    #[cfg(unix)]
    fn fake_fc<T>(
        mut flash: Vec<u8>,
        writes_fail: bool,
        silabs: bool,
        betaflight: bool,
        session: impl FnOnce(RawPort) -> T,
    ) -> (T, Option<Vec<u8>>) {
        use std::io::{Read, Write};

        use serialport::SerialPort;

        use crate::comms::{LinkHandle, LinkKind, LinkState};

        FAKE_FC.with(|c| c.set(true));
        let (mut fc, host) = serialport::TTYPort::pair().unwrap();
        fc.set_timeout(Duration::from_millis(50)).unwrap();
        let link = LinkHandle::spawn(
            1,
            LinkKind::Serial {
                port: host.name().unwrap(),
                baud: 115200,
            },
            false,
            Box::new(|_, _| true),
        );
        let deadline = std::time::Instant::now() + Duration::from_secs(3);
        while link.info.lock().unwrap().state != LinkState::Open {
            assert!(std::time::Instant::now() < deadline, "link did not open");
            std::thread::sleep(Duration::from_millis(20));
        }

        let fake = std::thread::spawn(move || {
            let reply = |cmd: u8, address: u16, params: &[u8]| {
                let mut frame = vec![
                    FOUR_WAY_REPLY,
                    cmd,
                    (address >> 8) as u8,
                    address as u8,
                    params.len() as u8,
                ];
                frame.extend_from_slice(params);
                frame.push(ACK_OK);
                frame.extend_from_slice(&crc16_xmodem(&frame).to_be_bytes());
                frame
            };
            let mut buf = Vec::new();
            let mut held: Option<Vec<u8>> = None;
            // The bootloader was connected, and the ESC was not reset since.
            let mut in_bootloader = false;
            if betaflight {
                // Like a Betaflight board after an ESC session: it does not read USB at first.
                std::thread::sleep(Duration::from_millis(500));
            }
            let until = std::time::Instant::now() + Duration::from_secs(30);
            while std::time::Instant::now() < until {
                let mut chunk = [0u8; 256];
                if let Ok(n) = fc.read(&mut chunk) {
                    buf.extend_from_slice(&chunk[..n]);
                }
                let noise = buf.iter().take_while(|b| **b == 0).count();
                buf.drain(..noise);
                // Like ArduPilot on USB: an answer goes out only when the next frame arrives.
                if buf.starts_with(b"$M<") && buf.len() >= 6 {
                    buf.drain(..6);
                    if betaflight {
                        // A late reply to a poll of the board thread comes first.
                        fc.write_all(&[b'$', b'M', b'>', 0, 108, 108]).unwrap();
                    }
                    let answer = vec![b'$', b'M', b'>', 1, 245, 1, 1 ^ 245 ^ 1];
                    if let Some(h) = if betaflight { Some(answer) } else { held.replace(answer) } {
                        fc.write_all(&h).unwrap();
                    }
                }
                let Some(start) = buf.iter().position(|b| *b == FOUR_WAY_REQUEST) else {
                    continue;
                };
                let frame = &buf[start..];
                let Some(&len) = frame.get(4) else { continue };
                let len = if len == 0 { 256 } else { len as usize };
                if frame.len() < 7 + len {
                    continue;
                }
                let (cmd, address, params) = (frame[1], u16::from_be_bytes([frame[2], frame[3]]), &frame[5..5 + len]);
                let at = address as usize;
                in_bootloader |= cmd == CMD_DEVICE_INIT_FLASH;
                let answer = match cmd {
                    CMD_INTERFACE_TEST_ALIVE => reply(cmd, 0, &[0]),
                    CMD_DEVICE_RESET => {
                        in_bootloader = false;
                        reply(cmd, 0, &[0])
                    }
                    // An EFM8BB51 when the flash is larger than the 8 KB of an EFM8BB21.
                    CMD_DEVICE_INIT_FLASH if silabs && flash.len() > 0x2000 => {
                        reply(cmd, 0, &[0xb5, 0xe8, 0x64, MODE_SIL_BLB])
                    }
                    CMD_DEVICE_INIT_FLASH if silabs => reply(cmd, 0, &[0xb2, 0xe8, 0x64, MODE_SIL_BLB]),
                    CMD_DEVICE_INIT_FLASH => reply(cmd, 0, &[0x06, 0x1f, 0x02, MODE_ARM_BLB]),
                    // Like ArduPilot: the address is the parameter * 512. The chip erases its page there.
                    CMD_DEVICE_PAGE_ERASE if silabs => {
                        let size = if flash.len() > 0x2000 { 2048 } else { 512 };
                        let page = usize::from(params[0]) * 512 / size * size;
                        flash[page..page + size].fill(0xff);
                        // Betaflight and ArduPilot answer with the address they computed.
                        reply(cmd, u16::from(params[0]) * 512, &[0])
                    }
                    // SiLabs flash: programming clears bits only, so a write needs the erase first.
                    CMD_DEVICE_WRITE if silabs => {
                        flash[at..at + len].iter_mut().zip(params).for_each(|(f, p)| *f &= p);
                        reply(cmd, address, &[0])
                    }
                    CMD_DEVICE_READ => {
                        let n = if params[0] == 0 { 256 } else { params[0] as usize };
                        reply(cmd, address, &flash[at..at + n])
                    }
                    // The AM32 bootloader: it erases the page, programs the data and puts its version in byte 2.
                    // ArduPilot acknowledges also a write that failed.
                    CMD_DEVICE_WRITE => {
                        assert_eq!(at % 1024, 0, "a write must start a page");
                        if !writes_fail {
                            flash[at..at + 1024].fill(0xff);
                            flash[at..at + len].copy_from_slice(params);
                            flash[at + BOOTLOADER_VERSION_BYTE] = 9;
                        }
                        reply(cmd, address, &[0])
                    }
                    CMD_INTERFACE_EXIT => {
                        assert!(!in_bootloader, "the ESC stays in its bootloader after the session");
                        fc.write_all(&reply(cmd, 0, &[0])).unwrap();
                        return Some(flash);
                    }
                    _ => panic!("unexpected command {cmd:#x}"),
                };
                buf.drain(..start + 7 + len);
                if let Some(h) = if betaflight { Some(answer) } else { held.replace(answer) } {
                    fc.write_all(&h).unwrap();
                }
            }
            None
        });

        let port = link.raw().unwrap();
        assert!(link.raw().is_none(), "one session at a time");
        let result = session(port);
        let flash = fake.join().unwrap();
        assert!(link.raw().is_some(), "the link is free again");
        (result, flash)
    }

    /// The flash of an ESC with AM32 2.20 and settings version 3.
    fn esc_flash() -> (Vec<u8>, Vec<u8>) {
        let mut flash = vec![0xffu8; 0x8000];
        flash[0x7c00 - 32..0x7c00 - 32 + 16].copy_from_slice(b"SEQURE_4IN1_F421");
        let mut settings: Vec<u8> = (0..SETTINGS_SIZE as u8).collect();
        settings[..5].copy_from_slice(&[1, 3, 2, 2, 20]);
        settings[0x17] = 26;
        flash[0x7c00..0x7c00 + SETTINGS_SIZE].copy_from_slice(&settings);
        (flash, settings)
    }

    #[cfg(unix)]
    #[test]
    fn reads_an_am32_esc_through_a_fake_flight_controller() {
        let (flash, settings) = esc_flash();
        let (escs, flash) = with_fake_fc(flash, false, false, |mut port| {
            Session::open(&mut port, Firmware::ArduPilot, &|_| {})
                .map(|mut s| s.keep_alive().map(|_| s.read_all(|_| {})))
                .unwrap()
                .unwrap()
        });
        assert!(flash.is_some(), "the session must exit the pass-through");
        let esc = escs[0].as_ref().unwrap();
        assert_eq!(esc.signature, 0x1f06);
        assert_eq!(esc.file_name.as_deref(), Some("SEQURE_4IN1_F421"));
        assert_eq!(esc.settings, settings);
    }

    /// Betaflight answers at once and needs no wait for the end of MAVLink.
    #[cfg(unix)]
    #[test]
    fn reads_and_writes_an_am32_esc_through_a_fake_betaflight_board() {
        let (flash, settings) = esc_flash();
        let mut new = settings.clone();
        new[0x17] = 42;
        let job = Job::edit(&esc_info(settings.clone()), new.clone()).unwrap();
        let t = std::time::Instant::now();
        let ((escs, written), flash) = fake_fc(flash, false, false, true, |mut port| {
            // Fill the USB buffer of the board, so that the first requests time out.
            while port.write(&[0; 256]).is_ok() {}
            let mut s = Session::open(&mut port, Firmware::Betaflight, &|_| {}).unwrap();
            (s.read_all(|_| {}), s.write_all(&[job], |_| {}))
        });
        assert!(t.elapsed() < Duration::from_secs(2), "no wait for MAVLink to stop");
        assert_eq!(escs[0].as_ref().unwrap().settings, settings);
        let mut back = new.clone();
        back[BOOTLOADER_VERSION_BYTE] = 9;
        assert_eq!(written[0].1.as_ref().unwrap(), &back);
        assert_eq!(&flash.unwrap()[0x7c00..0x7c00 + SETTINGS_SIZE], &back[..]);
    }

    /// The dump is the whole flash, read in 256-byte steps, and the session sends only connect, read, reset and
    /// exit (the fake panics on other commands).
    #[cfg(unix)]
    #[test]
    fn reads_the_whole_flash_of_an_esc() {
        for (silabs, betaflight) in [(false, true), (true, true)] {
            let flash = if silabs {
                // An EFM8BB51 without its bootloader: 14 KB.
                let mut f: Vec<u8> = (0..0x3800).map(|i| (i * 7 % 251) as u8).collect();
                f[0x3000..0x3800].fill(0xff);
                f
            } else {
                esc_flash().0
            };
            let (dump, after) = fake_fc(flash.clone(), false, silabs, betaflight, |mut port| {
                let firmware = if betaflight {
                    Firmware::Betaflight
                } else {
                    Firmware::ArduPilot
                };
                let mut s = Session::open(&mut port, firmware, &|_| {}).unwrap();
                s.read_flash(0, |_| {}).unwrap()
            });
            assert_eq!(dump.error, None);
            assert_eq!(dump.bytes, flash);
            assert_eq!(after.unwrap(), flash, "a read changes nothing");
        }
    }

    fn esc_info(settings: Vec<u8>) -> EscInfo {
        EscInfo {
            index: 0,
            signature: 0x1f06,
            file_name: Some("SEQURE_4IN1_F421".into()),
            settings,
        }
    }

    #[cfg(unix)]
    #[test]
    fn writes_only_the_settings_block_and_reads_it_back() {
        let (flash, settings) = esc_flash();
        let mut new = settings.clone();
        new[0x17] = 42; // timing advance 30 degrees
        new[0x11] = 1; // reversed
        let job = Job::edit(&esc_info(settings.clone()), new.clone()).unwrap();
        let (results, after) = with_fake_fc(flash.clone(), false, false, |mut port| {
            Session::open(&mut port, Firmware::ArduPilot, &|_| {})
                .map(|mut s| s.write_all(&[job], |_| {}))
                .unwrap()
        });
        let after = after.expect("the session must exit the pass-through");
        let back = results[0].1.as_ref().unwrap();
        assert_eq!(back[BOOTLOADER_VERSION_BYTE], 9);
        assert!(same_block(back, &new));
        assert_eq!(&after[0x7c00..0x7c00 + SETTINGS_SIZE], &back[..]);
        // The firmware name before the block and all other flash stay.
        assert_eq!(after[..0x7c00], flash[..0x7c00]);
    }

    #[cfg(unix)]
    #[test]
    fn a_lost_write_is_an_error() {
        let (flash, settings) = esc_flash();
        let mut new = settings.clone();
        new[0x19] = 100;
        let job = Job::edit(&esc_info(settings), new).unwrap();
        let (results, after) = with_fake_fc(flash.clone(), true, false, |mut port| {
            Session::open(&mut port, Firmware::ArduPilot, &|_| {})
                .map(|mut s| s.write_all(&[job], |_| {}))
                .unwrap()
        });
        assert!(results[0].1.as_ref().unwrap_err().contains("read-back"));
        assert_eq!(after.unwrap(), flash);
    }

    #[cfg(unix)]
    #[test]
    fn no_write_when_the_esc_changed_after_the_read() {
        let (mut flash, settings) = esc_flash();
        flash[0x7c00 + 0x19] = 60;
        let mut new = settings.clone();
        new[0x19] = 100;
        let job = Job::edit(&esc_info(settings), new).unwrap();
        let (results, after) = with_fake_fc(flash.clone(), false, false, |mut port| {
            Session::open(&mut port, Firmware::ArduPilot, &|_| {})
                .map(|mut s| s.write_all(&[job], |_| {}))
                .unwrap()
        });
        assert!(results[0].1.as_ref().unwrap_err().contains("changed after the read"));
        assert_eq!(after.unwrap(), flash);
    }

    /// The settings of ESC 1 of the JHEMCU H743HD test drone (C_H_15, BLHeli_S 16.7), after the beep strength
    /// was set to 1.
    fn blheli_s_block() -> Vec<u8> {
        let mut b = vec![0xffu8; BLHELI_S_SIZE];
        let head = [
            0x10, 0x07, 0x21, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x09, 0xff, 0x01, 0xff, 0x55, 0xaa, 0x01, 0xff, 0xff,
            0xff, 0xff, 0xff, 0x03, 0xff, 0xff, 0xff, 0x05, 0xff, 0x01, 0x50, 0x04, 0xff, 0x02, 0xff, 0x7a, 0xff, 0x07,
            0x01, 0xff, 0xff, 0x00, 0x00,
        ];
        b[..head.len()].copy_from_slice(&head);
        b[0x40..0x50].copy_from_slice(b"#C_H_15#        ");
        b[0x50..0x60].copy_from_slice(b"#BLHELI$EFM8B21#");
        b[0x60..0x70].copy_from_slice(b"                ");
        b
    }

    /// 8 KB of an EFM8 with BLHeli_S: code below the settings page, the settings at 0x1A00, the bootloader at 0x1C00.
    fn blheli_s_flash() -> Vec<u8> {
        let mut flash: Vec<u8> = (0..0x2000).map(|i| (i % 251) as u8).collect();
        flash[0x1a00..0x1c00].fill(0xff);
        flash[0x1a00..0x1a00 + BLHELI_S_SIZE].copy_from_slice(&blheli_s_block());
        flash
    }

    #[test]
    fn blheli_s_settings_as_the_configurator_shows_them() {
        let b = blheli_s_block();
        assert_eq!(family(&b), Some(Family::BlheliS));
        assert!(editable(&b).is_ok());
        assert_eq!(blheli_name(&b[0x40..0x50]).as_deref(), Some("C_H_15"));
        assert_eq!(
            version_text(&b),
            Some(("BLHeli_S 16.7".into(), "Settings layout 33".into()))
        );
        let shown: Vec<(&str, String)> = fields(&b).map(|f| (f.label, f.text(b[f.offset]))).collect();
        for want in [
            ("Startup power", "0.50"),
            ("Motor timing", "Medium"),
            ("Demag compensation", "Low"),
            ("Temperature protection", "140 °C"),
            ("Beep strength", "1"),
            ("Beacon strength", "80"),
            ("Beacon delay", "10 min"),
            ("Brake on stop", "Off"),
            ("Low RPM power protection", "On"),
            ("Direction", "Normal"),
        ] {
            assert!(
                shown.contains(&(want.0, want.1.to_string())),
                "{want:?} not in {shown:?}"
            );
        }
        assert!(!tunes(&b) && tune(&b).is_empty() && am32_settings(&b).is_empty());
        assert!(!ignored(0x26, &b), "AM32 rules do not apply");
    }

    /// Bluejay 0.21 (layout 208) with the defaults of the ESC configurator. Not read from an ESC: replace it with a
    /// real block after the hardware test.
    fn bluejay_block() -> Vec<u8> {
        let mut b = vec![0xffu8; BLUEJAY_SIZE];
        for (at, v) in [
            (0x00, 0),
            (0x01, 21),
            (0x02, 208),
            (0x04, 51),
            (0x07, 5),
            (0x09, 9),
            (0x0b, 1),
            (0x0d, 0x55),
            (0x0e, 0xaa),
            (0x10, 255),
            (0x15, 4),
            (0x1b, 40),
            (0x1c, 80),
            (0x1d, 4),
            (0x1f, 2),
            (0x23, 0),
            (0x27, 0),
            (0x28, 0),
            (0x29, 2),
            (0x2a, 0),
        ] {
            b[at] = v;
        }
        b[0x40..0x50].copy_from_slice(b"#S_H_90#        ");
        b[0x50..0x60].copy_from_slice(b"#BLHELI$EFM8B21#");
        b[0x60..0x70].copy_from_slice(b"Bluejay         ");
        let melody = [
            2, 58, 4, 32, 52, 66, 13, 0, 69, 45, 13, 0, 52, 66, 13, 0, 78, 39, 211, 0, 69, 45, 208, 25, 52, 25, 0,
        ];
        b[0x70..0xf0].fill(0);
        b[0x70..0x70 + melody.len()].copy_from_slice(&melody);
        b
    }

    #[test]
    fn bluejay_settings_as_the_configurator_shows_them() {
        let b = bluejay_block();
        assert_eq!(family(&b), Some(Family::Bluejay));
        assert!(editable(&b).is_ok());
        assert_eq!(
            version_text(&b),
            Some(("Bluejay 0.21".into(), "Settings layout 208".into()))
        );
        let shown: Vec<(&str, String)> = fields(&b).map(|f| (f.label, f.text(b[f.offset]))).collect();
        for want in [
            ("Minimum startup power", "1025"),
            ("Maximum startup power", "1020"),
            ("Rampup power", "9x"),
            ("Motor timing", "22.5° (medium high)"),
            ("Demag compensation", "Low"),
            ("Power rating", "2S+"),
            ("Temperature protection", "Off"),
            ("Force EDT arm", "Off"),
            ("Brake on stop", "Off"),
            ("Braking strength", "255"),
            ("Beep strength", "40"),
            ("Beacon delay", "10 min"),
            ("Direction", "Normal"),
        ] {
            assert!(
                shown.contains(&(want.0, want.1.to_string())),
                "{want:?} not in {shown:?}"
            );
        }
        assert!(!shown.iter().any(|(l, _)| *l == "Dithering"), "removed in layout 208");
        assert!(has_tune(&b) && tune(&b) == &b[0x70..0xf0]);

        let mut old = b.clone();
        old[2] = 206;
        let labels: Vec<&str> = fields(&old).map(|f| f.label).collect();
        assert!(labels.contains(&"Dithering") && !labels.contains(&"Force EDT arm"));
        old[2] = 203;
        assert!(editable(&old).is_err(), "Bluejay 0.12");
        assert!(tunes(&old), "a melody since layout 203");
        let mut blheli = blheli_s_block();
        blheli[2] = 208;
        assert_eq!(family(&blheli), Some(Family::BlheliS), "a short block is not Bluejay");
        assert!(editable(&blheli).is_err());
    }

    #[test]
    fn every_setting_has_help() {
        let groups = [AM32_GROUPS, BLHELI_S_GROUPS, BLUEJAY_GROUPS];
        let per_esc = [AM32_PER_ESC, BLHELI_S_PER_ESC, BLUEJAY_PER_ESC];
        let fields = groups
            .iter()
            .flat_map(|g| g.iter().flat_map(|(_, f)| f.iter()))
            .chain(per_esc.iter().flat_map(|f| f.iter()));
        for f in fields {
            assert!(f.help.len() > 40, "{} has no help", f.label);
            assert!(
                f.help.ends_with('.') && !f.help.contains("  "),
                "{}: {:?}",
                f.label,
                f.help
            );
        }
    }

    #[test]
    fn bluejay_0_22_pwm_frequency_and_led() {
        let mut b = bluejay_block();
        b[1] = 22;
        b[2] = 209;
        (b[0x0a], b[0x2b], b[0x2c]) = (24, 170, 85);
        let esc = EscInfo {
            index: 0,
            signature: 0xe8b2,
            file_name: Some("S_H_90".into()),
            settings: b.clone(),
        };
        let edit = |changes: &[(usize, u8)]| {
            let mut new = b.clone();
            changes.iter().for_each(|(at, v)| new[*at] = *v);
            Job::edit(&esc, new)
        };
        let pwm = fields(&b)
            .find(|f| f.offset == 0x0a)
            .expect("PWM frequency in layout 209");
        assert_eq!(pwm.text(24), "24 kHz");
        assert_eq!(pwm.text(0), "Dynamic");
        assert!(edit(&[(0x0a, 96)]).is_ok());
        assert!(edit(&[(0x0a, 50)]).is_err(), "no 50 kHz");
        assert!(ignored(0x2b, &b), "thresholds only for dynamic PWM");
        let mut dynamic = b.clone();
        dynamic[0x0a] = 0;
        assert!(!ignored(0x2c, &dynamic));
        assert!(edit(&[(0x0a, 0), (0x2c, 100)]).is_ok());
        assert!(edit(&[(0x0a, 0), (0x2c, 200)]).is_err(), "96 to 48 above 48 to 24");

        assert!(!per_esc(&b).any(|f| f.offset == 0x28), "no LED on an S layout");
        assert!(edit(&[(0x28, 0x03)]).is_err());
        let mut led = b.clone();
        led[0x41] = b'J';
        let blue = fields(&led).find(|f| f.offset == 0x28).expect("LED on a J layout");
        assert_eq!(blue.text(0x03), "Blue");
        assert!(!blue.valid(0x04));

        b[2] = 208;
        assert!(!fields(&b).any(|f| f.offset == 0x0a), "fixed PWM before layout 209");
    }

    /// The EFM8BB51 keeps the settings at 0x3000 in a 2048-byte page, but the 4-way erase counts 512-byte units.
    #[cfg(unix)]
    #[test]
    fn a_bluejay_write_on_an_efm8bb51_erases_only_the_settings_page() {
        let mut flash: Vec<u8> = (0..0xf800).map(|i| (i % 251) as u8).collect();
        flash[0x3000..0x3800].fill(0xff);
        flash[0x3000..0x3000 + BLUEJAY_SIZE].copy_from_slice(&bluejay_block());
        let (escs, _) = with_fake_fc(flash.clone(), false, true, |mut port| {
            Session::open(&mut port, Firmware::ArduPilot, &|_| {})
                .unwrap()
                .read_all(|_| {})
        });
        let esc = escs[0].clone().unwrap();
        assert_eq!((esc.signature, esc.settings.clone()), (0xe8b5, bluejay_block()));
        let mut new = esc.settings.clone();
        new[0x1b] = 100;
        let job = Job::edit(&esc, new.clone()).unwrap();
        let (results, after) = with_fake_fc(flash.clone(), false, true, |mut port| {
            Session::open(&mut port, Firmware::ArduPilot, &|_| {})
                .unwrap()
                .write_all(&[job], |_| {})
        });
        assert_eq!(results[0].1.as_ref().unwrap(), &new);
        let after = after.unwrap();
        assert_eq!(after[..0x3000], flash[..0x3000], "the firmware stays");
        assert_eq!(&after[0x3000..0x3000 + BLUEJAY_SIZE], &new[..]);
        assert_eq!(after[0x3000 + BLUEJAY_SIZE..], flash[0x3000 + BLUEJAY_SIZE..]);
    }

    #[cfg(unix)]
    #[test]
    fn reads_and_writes_a_bluejay_esc_through_a_fake_flight_controller() {
        let mut flash: Vec<u8> = (0..0x2000).map(|i| (i % 251) as u8).collect();
        flash[0x1a00..0x1c00].fill(0xff);
        flash[0x1a00..0x1a00 + BLUEJAY_SIZE].copy_from_slice(&bluejay_block());
        let (escs, _) = with_fake_fc(flash.clone(), false, true, |mut port| {
            Session::open(&mut port, Firmware::ArduPilot, &|_| {})
                .unwrap()
                .read_all(|_| {})
        });
        let esc = escs[0].clone().unwrap();
        assert_eq!(esc.file_name.as_deref(), Some("S_H_90"));
        assert_eq!(esc.settings, bluejay_block());

        let mut new = with_tune(&esc.settings, &crate::tune::encode("x:d=4,o=5,b=120:c,e,g").unwrap());
        new[0x1b] = 0; // beep strength 0 is valid on Bluejay
        new[0x0b] = 2;
        assert!(
            Job::edit(&esc, {
                let mut bad = new.clone();
                bad[0x0a] = 48;
                bad
            })
            .is_err(),
            "the PWM frequency is not a setting that Oxide changes"
        );
        let job = Job::edit(&esc, new.clone()).unwrap();
        let (results, after) = with_fake_fc(flash.clone(), false, true, |mut port| {
            Session::open(&mut port, Firmware::ArduPilot, &|_| {})
                .unwrap()
                .write_all(&[job], |_| {})
        });
        assert_eq!(results[0].1.as_ref().unwrap(), &new);
        let after = after.unwrap();
        assert_eq!(&after[0x1a00..0x1a00 + BLUEJAY_SIZE], &new[..]);
        assert_eq!(after[..0x1a00], flash[..0x1a00], "the firmware stays");
        assert_eq!(
            after[0x1aff..],
            flash[0x1aff..],
            "the rest of the page and the bootloader stay"
        );
    }

    #[test]
    fn a_blheli_s_edit_changes_only_known_settings_in_range() {
        let b = blheli_s_block();
        let esc = EscInfo {
            index: 0,
            signature: 0xe8b2,
            file_name: Some("C_H_15".into()),
            settings: b.clone(),
        };
        let edit = |offset: usize, v: u8| {
            let mut new = b.clone();
            new[offset] = v;
            Job::edit(&esc, new)
        };
        assert!(edit(0x0b, 2).is_ok(), "reversed");
        assert!(edit(0x0b, 0).is_err(), "direction values start at 1");
        assert!(edit(0x0b, 5).is_err());
        assert!(edit(0x1b, 0).is_err(), "beep strength starts at 1");
        assert!(edit(0x1b, 200).is_ok());
        assert!(
            edit(0x0d, 0x00).is_err(),
            "the mode is not a setting that Oxide changes"
        );
        assert!(edit(0x45, b'X').is_err(), "the layout name");
        let mut other = b.clone();
        other[1] = 6;
        assert!(Job::restore(&esc, other).is_err(), "another BLHeli_S version");
        assert!(Job::restore(&esc, b.clone()).is_ok());
        let mut bluejay = b.clone();
        bluejay[2] = 200;
        assert!(editable(&bluejay).is_err());
    }

    #[cfg(unix)]
    #[test]
    fn reads_and_writes_a_blheli_s_esc_through_a_fake_flight_controller() {
        let flash = blheli_s_flash();
        let (escs, _) = with_fake_fc(flash.clone(), false, true, |mut port| {
            Session::open(&mut port, Firmware::ArduPilot, &|_| {})
                .unwrap()
                .read_all(|_| {})
        });
        let esc = escs[0].clone().unwrap();
        assert_eq!((esc.signature, esc.file_name.as_deref()), (0xe8b2, Some("C_H_15")));
        assert_eq!(esc.settings, blheli_s_block());

        let mut new = esc.settings.clone();
        new[0x1b] = 40; // beep strength: needs bits set, so only an erase before the write gives it
        new[0x0b] = 2;
        let job = Job::edit(&esc, new.clone()).unwrap();
        let (results, after) = with_fake_fc(flash.clone(), false, true, |mut port| {
            Session::open(&mut port, Firmware::ArduPilot, &|_| {})
                .unwrap()
                .write_all(&[job], |_| {})
        });
        assert_eq!(results[0].1.as_ref().unwrap(), &new);
        let after = after.unwrap();
        assert_eq!(&after[0x1a00..0x1a00 + BLHELI_S_SIZE], &new[..]);
        assert_eq!(after[..0x1a00], flash[..0x1a00], "the firmware stays");
        assert_eq!(after[0x1c00..], flash[0x1c00..], "the bootloader stays");
    }

    /// A BLHeli_S ESC (EFM8BB51, B_X_20) and a Bluejay file for it: other code and other settings, the same tags.
    fn bb51_and_bluejay() -> (Vec<u8>, SilabsFirmware) {
        let (mut flash, old) = untagged_bb51();
        flash[0x3040..0x3070].copy_from_slice(&old.image[0x3040..0x3070]);
        let mut image: Vec<u8> = (0..0x3800).map(|i| (i * 13 % 241) as u8).collect();
        image[0..3].copy_from_slice(&[LJMP, 0x2f, 0xfd]);
        image[0x2800..0x3000].fill(0xff); // a gap in the code: the plan skips writes of 0xff
        image[0x3000..0x3800].fill(0xff);
        image[0x3000..0x3003].copy_from_slice(&[0, 21, 208]);
        image[0x3040..0x3060].copy_from_slice(&old.image[0x3040..0x3060]);
        image[0x3060..0x3070].copy_from_slice(b"Bluejay (.0)    ");
        let fw = SilabsFirmware {
            image,
            layout: "B_X_20".into(),
            signature: 0xe8b5,
        };
        (flash, fw)
    }

    /// Runs the plan on a copy of the flash, as the bootloader does, and returns the flash after each step.
    fn run_plan(flash: &[u8], ops: &[Op], page: usize) -> Vec<Vec<u8>> {
        let mut f = flash.to_vec();
        let mut states = Vec::new();
        for op in ops {
            match op {
                Op::Erase(a) => f[a / page * page..(a / page + 1) * page].fill(0xff),
                Op::Write(a, d) => f[*a..a + d.len()].iter_mut().zip(d).for_each(|(f, d)| *f &= d),
                Op::Verify(a, d) => assert_eq!(&f[*a..a + d.len()], &d[..], "read-back at {a:#x}"),
            }
            states.push(f.clone());
        }
        states
    }

    #[test]
    fn the_flash_plan_keeps_the_bootloader_reachable() {
        let (flash, fw) = bb51_and_bluejay();
        let (page, settings) = (2048, 0x3000);
        let ops = silabs_flash_plan(&fw.image, &flash[0x3000..0x3070], page, settings, 0xf000).unwrap();
        assert!(
            ops.iter().all(|op| match op {
                Op::Erase(a) | Op::Write(a, _) | Op::Verify(a, _) => *a < 0x3800,
            }),
            "nothing goes above the flash that the bootloader reads"
        );
        let states = run_plan(&flash, &ops, page);
        assert_eq!(states.last().unwrap(), &fw.image, "the ESC holds the file");

        // From address 0 the chip reaches the bootloader, or the old or the new firmware is whole.
        let code = |f: &[u8]| f[..settings].to_vec();
        let safe = |f: &[u8]| {
            let first = f.iter().position(|b| *b != 0xff).unwrap_or(0);
            // The BB51 bootloader is at 0xF000 (ESC configurator, Hardware/Silabs.js).
            let to_bootloader = first == page && f[page..page + 3] == [LJMP, 0xf0, 0x00];
            to_bootloader || code(f) == code(&flash) || code(f) == code(&fw.image)
        };
        let unsafe_steps: Vec<usize> = (0..ops.len()).filter(|&i| !safe(&states[i])).collect();
        // Two windows, as in the ESC configurator: flash programming only clears bits, so the old reset vector
        // cannot become a jump to the bootloader without an erase.
        let windows: Vec<&[usize]> = unsafe_steps.chunk_by(|a, b| *b == a + 1).collect();
        assert_eq!(windows.len(), 2, "{windows:?}");
        // 1: page 1 gets the jump while page 0 still has the old reset vector, which goes into page 1.
        let jump = windows[0].iter().map(|&i| &ops[i]);
        assert!(
            jump.clone()
                .all(|op| matches!(op, Op::Erase(a) | Op::Write(a, _) | Op::Verify(a, _) if *a == page))
        );
        assert_eq!(windows[0].len(), 3);
        // 2: the second write of pages 0 and 1, from their erase to their last write.
        let (first, last) = (windows[1][0], *windows[1].last().unwrap());
        assert_eq!(ops[first], Op::Erase(page));
        assert!(
            ops[first + 1..=last]
                .iter()
                .all(|op| matches!(op, Op::Write(a, _) if *a < 2 * page))
        );
        assert!(
            ops[..first].contains(&Op::Erase(0)),
            "page 0 was erased before, behind the jump"
        );
        // An interrupted flash keeps the tags, so the same file can flash the ESC again.
        for s in &states {
            assert!(s[0x3040..0x3060] == flash[0x3040..0x3060] || s[0x3040..0x3060] == [0xff; 32]);
        }
        let marked = states.iter().position(|s| s[0x3060..0x3070] == *FLASH_FAILED).unwrap();
        assert!(marked < first, "the settings tell that the flash did not complete");
    }

    #[cfg(unix)]
    #[test]
    fn flashes_bluejay_into_a_blheli_s_esc_through_a_fake_betaflight_board() {
        let (flash, fw) = bb51_and_bluejay();
        let ((backup, escs), after) = fake_fc(flash.clone(), false, true, true, |mut port| {
            let mut s = Session::open(&mut port, Firmware::Betaflight, &|_| {}).unwrap();
            (s.flash_silabs(0, &fw, |_| {}), s.read_all(|_| {}))
        });
        let backup = backup.unwrap();
        assert_eq!(std::fs::read(&backup).unwrap(), flash, "the backup is the flash before");
        let _ = std::fs::remove_file(backup);
        assert_eq!(after.unwrap()[..0x3800], fw.image[..], "the ESC holds the file");
        let esc = escs[0].as_ref().unwrap();
        assert_eq!(family(&esc.settings), Some(Family::Bluejay));
        assert_eq!(fw.name(), "Bluejay 0.21");

        // Another layout or another chip: no change at all.
        for (layout, signature, error) in [
            (b"#C_H_15#", 0xe8b5, "layout B_X_20, the file C_H_15"),
            (b"#B_X_20#", 0xe8b2, "another chip"),
        ] {
            let mut other = fw.clone();
            other.image[0x3040..0x3048].copy_from_slice(layout);
            other.layout = blheli_name(layout).unwrap();
            other.signature = signature;
            let (result, after) = fake_fc(flash.clone(), false, true, true, |mut port| {
                Session::open(&mut port, Firmware::Betaflight, &|_| {})
                    .unwrap()
                    .flash_silabs(0, &other, |_| {})
            });
            let err = result.unwrap_err();
            assert!(err.contains(error), "{err}");
            assert_eq!(after.unwrap(), flash);
        }
    }

    /// An EFM8BB51 with BLHeli_S B_X_20 whose tags were erased, as the test ESCs of TODO.md 1.11, and its release
    /// file.
    fn untagged_bb51() -> (Vec<u8>, SilabsFirmware) {
        let mut block = blheli_s_block();
        block[0x40..0x60].copy_from_slice(b"#B_X_20#        #BLHELI$EFM8B51#");
        let mut image: Vec<u8> = (0..0x3800).map(|i| (i * 7 % 251) as u8).collect();
        image[0x3000..0x3800].fill(0xff);
        image[0x3000..0x3000 + BLHELI_S_SIZE].copy_from_slice(&block);
        let mut flash = image.clone();
        flash[0x3040..0x3070].fill(0xff);
        flash[0x300c] = 0; // a setting of the owner, kept
        let fw = SilabsFirmware {
            image,
            layout: "B_X_20".into(),
            signature: 0xe8b5,
        };
        (flash, fw)
    }

    #[cfg(unix)]
    #[test]
    fn restores_the_tags_of_a_blheli_s_esc() {
        let (flash, fw) = untagged_bb51();
        let dump = |bytes: &[u8]| FlashDump {
            index: 0,
            signature: 0xe8b5,
            bytes: bytes.to_vec(),
            error: None,
        };
        // As the hardware check: the dump, the write and a read in one session.
        let ((results, escs), after) = fake_fc(flash.clone(), false, true, true, |mut port| {
            let mut s = Session::open(&mut port, Firmware::Betaflight, &|_| {}).unwrap();
            let job = Job::restore_tags(&s.read_flash(0, |_| {}).unwrap(), &fw).unwrap();
            (s.write_all(&[job], |_| {}), s.read_all(|_| {}))
        });
        assert!(results[0].1.is_ok(), "{results:?}");
        let after = after.unwrap();
        assert_eq!(&after[0x3040..0x3070], &fw.image[0x3040..0x3070], "the tags are back");
        assert_eq!(after[0x300c], 0, "the settings of the ESC stay");
        let mut expected = flash.clone();
        expected[0x3040..0x3070].copy_from_slice(&fw.image[0x3040..0x3070]);
        assert_eq!(after, expected, "nothing else changes");
        let esc = escs[0].as_ref().unwrap();
        assert_eq!(
            esc.file_name.as_deref(),
            Some("B_X_20"),
            "the ESC reads as BLHeli_S again"
        );

        let mut other_code = flash.clone();
        other_code[0x100] ^= 1;
        let mut tagged = flash.clone();
        tagged[0x3040] = b'#';
        let mut version = flash.clone();
        version[0x3001] = 6;
        let mut part = dump(&flash);
        part.error = Some("at 0x2000".into());
        for (d, error) in [
            (dump(&other_code), "other firmware"),
            (dump(&tagged), "has its tags"),
            (dump(&version), "firmware version"),
            (dump(&flash[..0x2000]), "not complete"),
            (part, "not complete"),
        ] {
            let err = Job::restore_tags(&d, &fw).err().unwrap_or_default();
            assert!(err.contains(error), "{error}: {err}");
        }
    }

    #[test]
    fn settings_change_only_when_all_escs_have_the_same_firmware_and_layout() {
        let info = |settings: Vec<u8>| -> Result<EscInfo, String> {
            Ok(EscInfo {
                index: 0,
                signature: 0xe8b5,
                file_name: Some("B_X_20".into()),
                settings,
            })
        };
        let blheli = blheli_s_block();
        let mut bluejay = vec![0xffu8; BLUEJAY_SIZE];
        bluejay[..3].copy_from_slice(&[0, 21, 208]);
        bluejay[0x40..0x60].copy_from_slice(b"#B_X_20#        #BLHELI$EFM8B51#");
        assert_eq!(mismatch(&[info(blheli.clone()), info(blheli.clone())]), None);
        assert_eq!(
            mismatch(&[
                info(bluejay.clone()),
                info(bluejay.clone()),
                info(blheli.clone()),
                info(blheli.clone())
            ]),
            Some("ESC 1, 2: Bluejay 0.21, settings layout 208; ESC 3, 4: BLHeli_S 16.7, settings layout 33".into())
        );
        // The same firmware version with another settings layout is a mix too.
        let mut other_layout = bluejay.clone();
        other_layout[2] = 207;
        assert!(mismatch(&[info(bluejay.clone()), info(other_layout)]).is_some());
        assert_eq!(
            mismatch(&[info(blheli.clone()), Err("refused".into())]),
            Some("ESC 1: BLHeli_S 16.7, settings layout 33; ESC 2: not read".into())
        );
        assert!(
            configuration(&[info(bluejay), info(blheli)])
                .unwrap_err()
                .contains("different firmware")
        );
    }

    #[cfg(unix)]
    #[test]
    fn no_blheli_s_erase_when_the_page_holds_other_data() {
        let mut flash = blheli_s_flash();
        flash[0x1b80] = 0x12;
        let esc = EscInfo {
            index: 0,
            signature: 0xe8b2,
            file_name: None,
            settings: blheli_s_block(),
        };
        let mut new = esc.settings.clone();
        new[0x1b] = 40;
        let job = Job::edit(&esc, new).unwrap();
        let (results, after) = with_fake_fc(flash.clone(), false, true, |mut port| {
            Session::open(&mut port, Firmware::ArduPilot, &|_| {})
                .unwrap()
                .write_all(&[job], |_| {})
        });
        assert!(results[0].1.as_ref().unwrap_err().contains("other data"));
        assert_eq!(after.unwrap(), flash);
    }

    #[test]
    fn an_edit_changes_only_known_settings_in_range() {
        let (_, settings) = esc_flash();
        let esc = esc_info(settings.clone());
        let edit = |offset: usize, v: u8| {
            let mut new = settings.clone();
            new[offset] = v;
            Job::edit(&esc, new)
        };
        assert!(edit(0x1b, 14).is_ok(), "14 motor poles");
        assert!(edit(0x1b, 13).is_err(), "odd motor poles");
        assert!(edit(0x17, 43).is_err(), "timing advance above 42");
        assert!(edit(0x2e, 5).is_err(), "DroneCAN input on a PWM ESC");
        assert!(edit(0x03, 21).is_err(), "firmware version byte");
        assert!(edit(0x30, 0).is_ok(), "startup tune");
        assert!(edit(0xb0, 0).is_err(), "CAN block");
        assert!(edit(0x0d, 1).is_err(), "settings version 4 only");
        assert!(Job::edit(&esc, settings[..176].to_vec()).is_err());

        let mut old = settings.clone();
        old[4] = 18; // AM32 2.18
        assert!(Job::edit(&esc_info(old.clone()), old).is_err());
        let mut fresh = settings.clone();
        fresh[0] = 0; // flash not complete
        assert!(editable(&fresh).is_err());
    }

    /// ESC 1 of a Sequre 4-in-1 (AT32F421, AM32 2.20, settings version 3), as read through ArduPilot.
    const REAL_ESC: [u8; 48] = [
        0x01, 0x03, 0x13, 0x02, 0x14, 0xa0, 0x04, 0x00, 0x0a, 0x64, 0x00, 0x32, 0x02, 0xff, 0xff, 0xff, 0xff, 0x01,
        0x00, 0x00, 0x01, 0x01, 0x01, 0x1a, 0x18, 0x64, 0x2b, 0x0e, 0x00, 0x00, 0x03, 0x00, 0x80, 0x80, 0x80, 0x32,
        0x00, 0x32, 0x00, 0x00, 0x0f, 0x0a, 0x0a, 0x8d, 0x66, 0x06, 0x01, 0x00,
    ];

    #[test]
    fn edits_of_a_real_esc_change_one_byte_each() {
        let mut settings = REAL_ESC.to_vec();
        settings.resize(SETTINGS_SIZE, 0);
        let esc = esc_info(settings.clone());
        assert!(editable(&settings).is_ok());
        for f in fields(&settings) {
            let v = settings[f.offset];
            assert!(f.valid(v) || f.text(v) == "Off", "{} = {v}", f.label);
            let Kind::Number { min, max, .. } = f.kind else {
                continue;
            };
            for v in [min, max] {
                let mut new = settings.clone();
                new[f.offset] = v;
                let job = Job::edit(&esc, new);
                assert!(job.is_ok(), "{} = {v}: {:?}", f.label, job.err());
            }
        }
        let mut new = settings.clone();
        new[0x17] = 27;
        let job = Job::edit(&esc, new).unwrap_or_else(|e| panic!("{e}"));
        let changed: Vec<usize> = (0..SETTINGS_SIZE).filter(|i| job.new[*i] != job.read[*i]).collect();
        assert_eq!(changed, [0x17]);
        let tune = crate::tune::encode("x:d=8,o=5,b=120:c,e,g").unwrap_or([0; crate::tune::LEN]);
        let job = Job::edit(&esc, with_tune(&settings, &tune));
        // esc-configurator issue 551: a melody write must not rewrite the settings. Ramp 160 is 0xA0, the byte that
        // its name field trimmed as a space.
        assert_eq!(settings[0x05], 0xa0);
        assert!(job.is_ok_and(|j| j.new[TUNE] == tune
            && j.new[..TUNE.start] == settings[..TUNE.start]
            && j.new[TUNE.end..] == settings[TUNE.end..]));
        for byte in [0, 1, 2, 3, 4, 0x0d, 0x0f, 0xb0, 0xbf] {
            let mut new = settings.clone();
            new[byte] ^= 1;
            assert!(Job::edit(&esc, new).is_err(), "byte {byte:#04x}");
        }
    }

    #[test]
    fn a_backup_never_replaces_a_backup() {
        let dir = std::env::temp_dir().join(format!("oxide-esc-backup-{}", std::process::id()));
        let _ = std::fs::create_dir_all(&dir);
        let path = dir.join("esc1_AM32_1.bin");
        assert!(save_new(&path, b"first").is_ok() && save_new(&path, b"second").is_ok());
        assert_eq!(std::fs::read(&path).ok().as_deref(), Some(&b"first"[..]));
        assert_eq!(
            std::fs::read(dir.join("esc1_AM32_1.2.bin")).ok().as_deref(),
            Some(&b"second"[..])
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_restore_needs_the_same_firmware() {
        let (_, settings) = esc_flash();
        let esc = esc_info(settings.clone());
        let mut file = settings.clone();
        file[0xb0] = 7;
        file[BOOTLOADER_VERSION_BYTE] = 1;
        assert!(
            Job::restore(&esc, file.clone()).is_ok(),
            "all bytes, also the CAN block"
        );
        file[4] = 21;
        assert!(Job::restore(&esc, file).is_err());
        assert!(Job::restore(&esc, settings[..176].to_vec()).is_err());
    }

    #[test]
    fn a_configuration_restores_each_esc_from_its_block() {
        let (_, settings) = esc_flash();
        let escs: Vec<_> = (0..2)
            .map(|i| {
                let mut b = settings.clone();
                b[0x11] = i;
                Ok(EscInfo {
                    index: i,
                    ..esc_info(b)
                })
            })
            .collect();
        let mut file = configuration(&escs).unwrap_or_default();
        assert_eq!(file.len(), 2 * SETTINGS_SIZE);
        file[SETTINGS_SIZE + 0x11] = 0; // ESC 2 not reversed
        let jobs = restore_all(&escs, &file).unwrap_or_default();
        assert_eq!(jobs.iter().map(Job::changes).collect::<Vec<_>>(), [false, true]);
        let Ok(esc2) = &escs[1] else { unreachable!() };
        assert!(Job::restore(esc2, file.clone()).is_ok_and(|j| j.new[0x11] == 0));
        assert!(restore_all(&escs[..1], &file).is_err(), "ESC count must agree");
        let failed = vec![escs[0].clone(), Err("no answer".into())];
        assert!(configuration(&failed).is_err());
    }

    #[test]
    fn settings_that_the_firmware_ignores() {
        let mut b = esc_flash().1;
        b[0x2f] = 1;
        assert!(ignored(0x17, &b), "timing advance with auto timing");
        b[0x2f] = 0;
        assert!(!ignored(0x17, &b));
        b[0x2c] = 101;
        assert!(ignored(0x0a, &b), "current I without a current limit");
        b[0x2c] = 20;
        assert!(!ignored(0x0a, &b));
        b[0x24] = 2;
        assert!(ignored(0x25, &b) && !ignored(0x08, &b), "absolute cutoff");
    }

    #[test]
    fn fields_show_their_units() {
        let find = |label: &str| {
            AM32_GROUPS
                .iter()
                .flat_map(|(_, f)| *f)
                .find(|f| f.label == label)
                .unwrap()
        };
        assert_eq!(find("Timing advance").text(26), "15.0°");
        assert_eq!(find("Motor KV").text(55), "2220");
        assert_eq!(find("Cutoff voltage per cell").text(80), "3.30 V");
        assert_eq!(find("Current limit").text(101), "Off");
        assert_eq!(find("Current limit").text(20), "40 A");
        assert_eq!(find("Current limit").text(0), "Off");
        assert_eq!(find("Temperature limit").text(255), "Off");
        assert_eq!(find("Motor poles").text(0), "0 (not valid)");
        assert_eq!(find("Low threshold").text(0), "750 µs");
        assert_eq!(find("Ramp rate").text(250), "25.0 % duty cycle per ms");
        let offsets: Vec<usize> = fields(&esc_flash().1).map(|f| f.offset).collect();
        let mut unique = offsets.clone();
        unique.sort();
        unique.dedup();
        assert_eq!(offsets.len(), unique.len(), "one field for each byte");
        assert!(offsets.iter().all(|o| *o < 48 && *o > 4));
    }

    #[test]
    fn am32_settings_have_units() {
        let mut b = vec![0u8; SETTINGS_SIZE];
        b[1] = 2; // settings version
        b[3] = 2;
        b[4] = 18;
        b[23] = 26; // 16 * 30 / 32 = 15 degrees
        b[26] = 55; // 2220 KV
        b[37] = 80; // 3.30 V
        b[44] = 101;
        let rows = am32_settings(&b);
        let value = |label: &str| rows.iter().find(|r| r.label == label).map(|r| r.value.clone());
        assert_eq!(value("Firmware").as_deref(), Some("2.18"));
        assert_eq!(value("Timing advance").as_deref(), Some("15.0°"));
        assert_eq!(value("Motor KV").as_deref(), Some("2220"));
        assert_eq!(value("Cutoff voltage").as_deref(), Some("3.30 V per cell"));
        assert_eq!(value("Current limit").as_deref(), Some("Off"));
        assert_eq!(value("Maximum ramp"), None, "version 2 has a name string there");
        b[0x30] = 0xff;
        assert!(!has_tune(&b), "0xFF: the default beeps");
        b[0x30] = 0;
        assert!(has_tune(&b));
    }
}

/// Tests on a real drone with powered ESCs. Refer to testing/README.md. Run them one at a time (`--test-threads 1`
/// or one test name): each one opens the serial port.
#[cfg(test)]
pub(crate) mod hardware {
    use std::time::{Duration, Instant};

    use mavlink::dialects::ardupilotmega as apm;

    use super::*;
    use crate::comms::{LinkHandle, LinkKind, LinkState};

    /// OXIDE_PORT, else the first ArduPilot, PX4 or Betaflight board in /dev/serial/by-id.
    pub(crate) fn port() -> String {
        if let Ok(port) = std::env::var("OXIDE_PORT") {
            return port;
        }
        let mut boards: Vec<_> = std::fs::read_dir("/dev/serial/by-id")
            .map(|d| d.flatten().map(|e| e.path()).collect())
            .unwrap_or_default();
        boards.retain(|p| {
            ["ArduPilot", "PX4", "Betaflight"]
                .iter()
                .any(|n| p.to_string_lossy().contains(n))
        });
        boards.sort();
        let board = boards.first().expect("no flight controller; set OXIDE_PORT");
        board.to_string_lossy().into_owned()
    }

    fn link() -> LinkHandle {
        let kind = LinkKind::Serial {
            port: port(),
            baud: 115200,
        };
        let link = LinkHandle::spawn(1, kind, false, Box::new(|_, _| true));
        let t = Instant::now();
        while link.info.lock().unwrap().state != LinkState::Open {
            assert!(
                t.elapsed() < Duration::from_secs(10),
                "the port does not open; is Oxide running?"
            );
            std::thread::sleep(Duration::from_millis(50));
        }
        link
    }

    fn progress(t: Instant) -> impl Fn(String) {
        move |s| eprintln!("[{:5.1}s] {s}", t.elapsed().as_secs_f32())
    }

    fn read(session: &mut Session, t: Instant) -> Vec<EscInfo> {
        let results = session.read_all(progress(t));
        let failed: Vec<String> = results
            .iter()
            .enumerate()
            .filter_map(|(i, e)| e.as_ref().err().map(|e| format!("ESC {}: {e}", i + 1)))
            .collect();
        assert!(failed.is_empty(), "{failed:?}");
        assert!(!results.is_empty(), "no ESC; has the drone battery power?");
        results.into_iter().flatten().collect()
    }

    /// After the session, the flight controller must send MAVLink again.
    fn mavlink_comes_back(link: LinkHandle) {
        let mut hb = Vec::new();
        let msg = apm::MavMessage::HEARTBEAT(apm::HEARTBEAT_DATA {
            mavtype: apm::MavType::MAV_TYPE_GCS,
            ..Default::default()
        });
        let header = mavlink::MavHeader::default();
        mavlink::write_versioned_msg(&mut hb, mavlink::MavlinkVersion::V2, header, &msg).unwrap();
        let before = link.info.lock().unwrap().rx_msgs;
        let t = Instant::now();
        while link.info.lock().unwrap().rx_msgs == before {
            assert!(
                t.elapsed() < Duration::from_secs(10),
                "no MAVLink 10 s after the ESC session"
            );
            link.send(&hb);
            std::thread::sleep(Duration::from_millis(500));
        }
        eprintln!("MAVLink again after {:.1} s", t.elapsed().as_secs_f32());
        link.close();
    }

    /// Reads the whole flash of one ESC into the backup folder. Only reads. `OXIDE_ESC` selects the ESC (1 is the
    /// first, the default). A Betaflight board is found by its port name.
    #[test]
    #[ignore = "needs a flight controller with powered ESCs"]
    fn dump_flash() {
        let index = std::env::var("OXIDE_ESC")
            .ok()
            .and_then(|e| e.parse::<u8>().ok())
            .unwrap_or(1)
            .saturating_sub(1);
        let firmware = if port().contains("Betaflight") {
            Firmware::Betaflight
        } else {
            Firmware::ArduPilot
        };
        let link = link();
        let t = Instant::now();
        let mut port = link.raw().unwrap();
        let dump = {
            let mut session = Session::open(&mut port, firmware, &progress(t)).unwrap();
            session.read_flash(index, progress(t)).unwrap()
        };
        let path = save_dump(&dump).unwrap();
        eprintln!(
            "ESC {}: {:#06x}, {} bytes in {:.1} s, error {:?}, saved to {}",
            index + 1,
            dump.signature,
            dump.bytes.len(),
            t.elapsed().as_secs_f32(),
            dump.error,
            path.display()
        );
        assert_eq!(dump.error, None);
    }

    /// Puts the tags of a BLHeli_S release file back into one ESC (TODO.md 3.2, step 3). WRITES to the ESC, only with
    /// OXIDE_WRITE=restore-tags. OXIDE_HEX is the release file, OXIDE_ESC the ESC (1 is the first). The whole flash
    /// goes into the backup folder first.
    #[test]
    #[ignore = "writes to an ESC"]
    fn restore_tags() {
        assert_eq!(
            std::env::var("OXIDE_WRITE").as_deref(),
            Ok("restore-tags"),
            "a write needs OXIDE_WRITE"
        );
        let hex = std::env::var("OXIDE_HEX").expect("OXIDE_HEX");
        let index = std::env::var("OXIDE_ESC")
            .ok()
            .and_then(|e| e.parse::<u8>().ok())
            .unwrap_or(1)
            .saturating_sub(1);
        let firmware = if port().contains("Betaflight") {
            Firmware::Betaflight
        } else {
            Firmware::ArduPilot
        };
        let text = std::fs::read_to_string(&hex).unwrap();
        let link = link();
        let t = Instant::now();
        let mut port = link.raw().unwrap();
        let mut session = Session::open(&mut port, firmware, &progress(t)).unwrap();
        let dump = session.read_flash(index, progress(t)).unwrap();
        eprintln!("backup: {}", save_dump(&dump).unwrap().display());
        let fw = silabs_hex(&hex, &text, dump.signature).unwrap();
        let job = Job::restore_tags(&dump, &fw).unwrap();
        save_backups(std::slice::from_ref(&job)).unwrap();
        let results = session.write_all(&[job], progress(t));
        let esc = session.read_all(progress(t)).remove(usize::from(index));
        drop(session);
        eprintln!(
            "ESC {}: write {:?}, now {:?}",
            index + 1,
            results[0].1.as_ref().map(|_| "ok"),
            esc.map(|e| e.file_name)
        );
        assert!(results[0].1.is_ok());
    }

    /// Flashes a BLHeli_S or Bluejay file into one ESC (TODO.md 3.2, step 4). FLASHES the ESC, only with
    /// OXIDE_WRITE=flash. OXIDE_HEX is the release file, OXIDE_ESC the ESC (1 is the first).
    #[test]
    #[ignore = "flashes an ESC"]
    fn flash_firmware() {
        assert_eq!(
            std::env::var("OXIDE_WRITE").as_deref(),
            Ok("flash"),
            "a flash needs OXIDE_WRITE"
        );
        let hex = std::env::var("OXIDE_HEX").expect("OXIDE_HEX");
        let index = std::env::var("OXIDE_ESC")
            .ok()
            .and_then(|e| e.parse::<u8>().ok())
            .unwrap_or(1)
            .saturating_sub(1);
        let firmware = if port().contains("Betaflight") {
            Firmware::Betaflight
        } else {
            Firmware::ArduPilot
        };
        let text = std::fs::read_to_string(&hex).unwrap();
        let link = link();
        let t = Instant::now();
        let mut port = link.raw().unwrap();
        let mut session = Session::open(&mut port, firmware, &progress(t)).unwrap();
        let before = session.read_all(progress(t)).remove(usize::from(index)).unwrap();
        let fw = silabs_hex(&hex, &text, before.signature).unwrap();
        eprintln!(
            "ESC {}: {:?} -> {}",
            index + 1,
            version_text(&before.settings),
            fw.name()
        );
        let result = session.flash_silabs(index, &fw, progress(t));
        let after = session.read_all(progress(t)).remove(usize::from(index));
        drop(session);
        eprintln!("flash {result:?}, now {:?}", after.map(|e| version_text(&e.settings)));
        assert!(result.is_ok());
    }

    #[test]
    #[ignore = "needs a drone with powered ESCs"]
    fn read_escs() {
        let link = link();
        let t = Instant::now();
        let mut port = link.raw().unwrap();
        let mut session = Session::open(&mut port, Firmware::ArduPilot, &progress(t)).unwrap();
        let first = read(&mut session, t);
        for e in &first {
            println!(
                "ESC {} signature {:#06x} {} {:?} editable {:?}",
                e.index + 1,
                e.signature,
                e.file_name.as_deref().unwrap_or("?"),
                version_text(&e.settings),
                editable(&e.settings)
            );
            for f in fields(&e.settings) {
                let v = e.settings[f.offset];
                // Out of range can be the "off" value of the firmware; Oxide shows such a value as Off.
                assert!(
                    !f.text(v).contains("not valid"),
                    "ESC {}: {} = {v}",
                    e.index + 1,
                    f.label
                );
                println!("  {:<28} {:>4} = {}", f.label, v, f.text(v));
            }
            let text = crate::tune::decode(tune(&e.settings));
            println!(
                "  startup tune: {}",
                if text.is_empty() { "(default beeps)" } else { &text }
            );
        }
        for _ in 0..2 {
            std::thread::sleep(KEEP_ALIVE);
            session.keep_alive().unwrap();
        }
        let second = read(&mut session, t);
        assert_eq!(first, second, "two reads give other bytes");
        drop(session);
        mavlink_comes_back(link);
    }

    /// Changes only the beep volume of one ESC: OXIDE_ESC (1, 2, ...) and OXIDE_ESC_VOLUME (AM32 0 to 11, BLHeli_S
    /// 1 to 255, Bluejay 0 to 255).
    #[test]
    #[ignore = "writes to an ESC"]
    fn write_beep_volume() {
        let number = std::env::var("OXIDE_ESC").ok().and_then(|v| v.parse::<usize>().ok());
        let volume = std::env::var("OXIDE_ESC_VOLUME")
            .ok()
            .and_then(|v| v.parse::<u8>().ok());
        let (Some(number @ 1..), Some(volume)) = (number, volume) else {
            panic!("set OXIDE_ESC (1, 2, ...) and OXIDE_ESC_VOLUME (AM32 0 to 11, BLHeli_S and Bluejay 0 to 255)");
        };
        let link = link();
        let t = Instant::now();
        let mut port = link.raw().unwrap();
        let mut session = Session::open(&mut port, Firmware::ArduPilot, &progress(t)).unwrap();
        let before = read(&mut session, t);
        let esc = before.get(number - 1).expect("no ESC with this number");
        // The beep strength of BLHeli_S and Bluejay, the beep volume of AM32.
        let volume_at = if family(&esc.settings) == Some(Family::Am32) {
            0x1e
        } else {
            0x1b
        };
        let dir = backup_dir().unwrap();
        std::fs::create_dir_all(&dir).unwrap();
        let all: Vec<_> = before.iter().cloned().map(Ok).collect();
        let file = dir.join("hardware_test_before_volume.bin");
        save_new(&file, &configuration(&all).unwrap()).unwrap();
        println!(
            "configuration before the write: {} (or with a .N suffix)",
            file.display()
        );

        println!("ESC {number} beep volume {} -> {volume}", esc.settings[volume_at]);
        let mut new = esc.settings.clone();
        new[volume_at] = volume;
        let job = Job::edit(esc, new).unwrap();
        println!(
            "backup: {}",
            save_backups(std::slice::from_ref(&job)).unwrap().display()
        );
        for (i, written) in session.write_all(&[job], progress(t)) {
            let back = written.unwrap_or_else(|e| panic!("ESC {}: {e}", i + 1));
            assert_eq!(back[volume_at], volume, "read-back of ESC {}", i + 1);
        }

        std::thread::sleep(KEEP_ALIVE);
        session.keep_alive().unwrap();
        let after = read(&mut session, t);
        for (a, b) in before.iter().zip(&after) {
            let changed: Vec<usize> = (0..a.settings.len())
                .filter(|&k| a.settings[k] != b.settings[k])
                .collect();
            let expected = if a.index as usize == number - 1 && esc.settings[volume_at] != volume {
                vec![volume_at]
            } else {
                vec![]
            };
            assert_eq!(changed, expected, "changed bytes of ESC {}", a.index + 1);
        }
        println!("ESC {number}: only the beep volume changed");
        drop(session);
        mavlink_comes_back(link);
    }
}
