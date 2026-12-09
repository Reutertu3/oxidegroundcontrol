//! MSP, the MultiWii Serial Protocol of Betaflight and INAV: frames in version 1 (`$M`) and version 2 (`$X`), and
//! the messages that the ground station reads.
//!
//! The decoders follow `src/main/msp/msp.c` of Betaflight 4.5. They read only the fields that they need, and they
//! accept longer data: a newer firmware adds fields at the end.

use std::time::Duration;

use crate::comms::RawPort;

pub const API_VERSION: u16 = 1;
pub const FC_VARIANT: u16 = 2;
pub const FC_VERSION: u16 = 3;
pub const BOARD_INFO: u16 = 4;
pub const BUILD_INFO: u16 = 5;
pub const NAME: u16 = 10;
pub const SONAR_ALTITUDE: u16 = 58;
pub const STATUS: u16 = 101;
pub const RAW_IMU: u16 = 102;
pub const RC: u16 = 105;
pub const RAW_GPS: u16 = 106;
pub const ALTITUDE: u16 = 109;
pub const MOTOR: u16 = 104;
pub const SET_MOTOR: u16 = 214;
pub const MODE_RANGES: u16 = 34;
pub const MODE_RANGES_EXTRA: u16 = 238;
pub const ADJUSTMENT_RANGES: u16 = 52;
pub const SET_ADJUSTMENT_RANGE: u16 = 53;
pub const SET_MODE_RANGE: u16 = 35;
pub const RX_MAP: u16 = 64;
pub const SET_RX_MAP: u16 = 65;
pub const BOXNAMES: u16 = 116;
pub const BOXIDS: u16 = 119;
pub const EEPROM_WRITE: u16 = 250;
pub const ACC_CALIBRATION: u16 = 205;
pub const MAG_CALIBRATION: u16 = 206;
pub const ATTITUDE: u16 = 108;
pub const ANALOG: u16 = 110;
pub const SET_PASSTHROUGH: u16 = 245;
pub const REBOOT: u16 = 68;
pub const DATAFLASH_SUMMARY: u16 = 70;
pub const DATAFLASH_READ: u16 = 71;
pub const DATAFLASH_ERASE: u16 = 72;
pub const SDCARD_SUMMARY: u16 = 79;
/// MSP_REBOOT: restart as a USB mass storage device, which shows the files of the SD card.
pub const REBOOT_MSC: u8 = 2;

/// A reply of the flight controller. `error` is true for a `!` frame: the flight controller does not know the
/// command, or refused it.
#[derive(Debug, PartialEq)]
pub struct Frame {
    pub cmd: u16,
    pub data: Vec<u8>,
    pub error: bool,
}

/// A version 1 request. Its command and length are one byte each.
pub fn request_v1(cmd: u8, data: &[u8]) -> Vec<u8> {
    let mut frame = vec![b'$', b'M', b'<', data.len() as u8, cmd];
    frame.extend_from_slice(data);
    frame.push(frame[3..].iter().fold(0, |c, b| c ^ b));
    frame
}

/// A version 2 request, for commands above 255 and data longer than 255 bytes.
pub fn request_v2(cmd: u16, data: &[u8]) -> Vec<u8> {
    let mut frame = vec![b'$', b'X', b'<', 0];
    frame.extend_from_slice(&cmd.to_le_bytes());
    frame.extend_from_slice(&(data.len() as u16).to_le_bytes());
    frame.extend_from_slice(data);
    frame.push(crc8_dvb_s2(&frame[3..]));
    frame
}

/// A request in version 1 when the command and the data fit, else in version 2.
pub fn request(cmd: u16, data: &[u8]) -> Vec<u8> {
    match u8::try_from(cmd) {
        Ok(c) if data.len() < 255 => request_v1(c, data),
        _ => request_v2(cmd, data),
    }
}

fn crc8_dvb_s2(data: &[u8]) -> u8 {
    data.iter().fold(0u8, |mut crc, b| {
        crc ^= b;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 { (crc << 1) ^ 0xd5 } else { crc << 1 };
        }
        crc
    })
}

/// Finds the first reply (`$M>`, `$M!`, `$X>` or `$X!`) and returns it and the bytes used. A reply with a bad
/// checksum is skipped. None until a complete reply is in `buf`.
pub fn reply(buf: &[u8]) -> Option<(Frame, usize)> {
    let mut from = 0;
    loop {
        let start = from
            + buf[from..]
                .windows(3)
                .position(|w| w[0] == b'$' && matches!(w[1], b'M' | b'X') && matches!(w[2], b'>' | b'!'))?;
        let frame = &buf[start..];
        let error = frame[2] == b'!';
        let parsed = if frame[1] == b'M' {
            let len = usize::from(*frame.get(3)?);
            let body = frame.get(3..5 + len)?;
            let check = *frame.get(5 + len)?;
            (body.iter().fold(0, |c, b| c ^ b) == check).then(|| (u16::from(body[1]), body[2..].to_vec(), 6 + len))
        } else {
            let len = usize::from(u16::from_le_bytes([*frame.get(6)?, *frame.get(7)?]));
            let body = frame.get(3..8 + len)?;
            let check = *frame.get(8 + len)?;
            (crc8_dvb_s2(body) == check).then(|| (u16::from_le_bytes([body[1], body[2]]), body[5..].to_vec(), 9 + len))
        };
        match parsed {
            Some((cmd, data, used)) => return Some((Frame { cmd, data, error }, start + used)),
            None => from = start + 1,
        }
    }
}

/// Sends a request and waits for its reply. Replies to other commands are skipped.
pub fn ask(port: &mut RawPort, cmd: u16, data: &[u8], timeout: Duration) -> Result<Vec<u8>, String> {
    ask_frame(port, &request(cmd, data), cmd, timeout)
}

/// [`ask`] in MSP version 2, for a reply that can be longer than 255 bytes: Betaflight answers in the version of the
/// request.
pub fn ask_v2(port: &mut RawPort, cmd: u16, data: &[u8], timeout: Duration) -> Result<Vec<u8>, String> {
    ask_frame(port, &request_v2(cmd, data), cmd, timeout)
}

fn ask_frame(port: &mut RawPort, frame: &[u8], cmd: u16, timeout: Duration) -> Result<Vec<u8>, String> {
    port.write(frame).map_err(|e| e.to_string())?;
    let until = std::time::Instant::now() + timeout;
    loop {
        let left = until
            .checked_duration_since(std::time::Instant::now())
            .ok_or_else(|| format!("no answer to MSP command {cmd}"))?;
        let frame = port
            .read(left, reply)
            .ok_or_else(|| format!("no answer to MSP command {cmd}"))?;
        if frame.cmd == cmd {
            return if frame.error {
                Err(format!("the flight controller refused MSP command {cmd}"))
            } else {
                Ok(frame.data)
            };
        }
    }
}

fn u16_at(d: &[u8], at: usize) -> Option<u16> {
    Some(u16::from_le_bytes([*d.get(at)?, *d.get(at + 1)?]))
}

fn i16_at(d: &[u8], at: usize) -> Option<i16> {
    u16_at(d, at).map(|v| v as i16)
}

fn i32_at(d: &[u8], at: usize) -> Option<i32> {
    u32_at(d, at).map(|v| v as i32)
}

fn u32_at(d: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(d.get(at..at + 4)?.try_into().ok()?))
}

fn text(d: &[u8]) -> String {
    String::from_utf8_lossy(d).trim_end_matches('\0').trim().to_string()
}

/// A string with its length byte in front, at `at`. Returns the string and the position after it.
fn counted(d: &[u8], at: usize) -> Option<(String, usize)> {
    let len = usize::from(*d.get(at)?);
    Some((text(d.get(at + 1..at + 1 + len)?), at + 1 + len))
}

/// MSP_API_VERSION: protocol version, then the API version.
pub fn api_version(d: &[u8]) -> Option<(u8, u8)> {
    Some((*d.get(1)?, *d.get(2)?))
}

/// MSP_FC_VARIANT: four letters, `BTFL` for Betaflight, `INAV`, `EMUF` for EmuFlight.
pub fn fc_variant(d: &[u8]) -> Option<String> {
    Some(text(d.get(..4)?))
}

/// MSP_FC_VERSION: major, minor, patch.
pub fn fc_version(d: &[u8]) -> Option<(u8, u8, u8)> {
    Some((*d.first()?, *d.get(1)?, *d.get(2)?))
}

/// MSP_BUILD_INFO from API 1.46: date[11], time[8], git revision[7], then the keys of the build options as u16
/// until 0. The keys are the "key" values of the build server options.
pub fn build_options(d: &[u8]) -> Vec<u16> {
    d.get(26..)
        .unwrap_or_default()
        .as_chunks::<2>()
        .0
        .iter()
        .map(|c| u16::from_le_bytes(*c))
        .take_while(|k| *k != 0)
        .collect()
}

#[derive(Debug, Default, PartialEq)]
pub struct BoardInfo {
    /// Four letters, for example `S7X2`.
    pub id: String,
    /// The firmware target, for example `STM32F7X2`. Empty before API 1.37.
    pub target: String,
    /// The board of a unified target, for example `SPEEDYBEEF7V3`. Empty when the firmware has no board config.
    pub board: String,
}

/// MSP_BOARD_INFO: id[4], hardware revision u16, OSD type u8, capabilities u8, target name, board name, ...
pub fn board_info(d: &[u8]) -> Option<BoardInfo> {
    let id = text(d.get(..4)?);
    let Some((target, at)) = counted(d, 8) else {
        return Some(BoardInfo {
            id,
            ..Default::default()
        });
    };
    let board = counted(d, at).map(|(b, _)| b).unwrap_or_default();
    Some(BoardInfo { id, target, board })
}

#[derive(Debug, PartialEq)]
pub struct Status {
    /// The time of one control loop, in µs.
    pub cycle_us: u16,
    pub armed: bool,
    /// The sensors that the firmware found and uses: the `SENSOR_` bits.
    pub sensors: u16,
    /// Processor load in percent.
    pub cpu_load: Option<u16>,
    /// The modes that are on, one bit for each box in the order of MSP_BOXNAMES. Bit 0 is ARM.
    pub modes: u128,
    /// Why the board does not arm: the number of flags of the firmware and the flags (`armingDisableFlags_e`).
    pub arming: Option<(u8, u32)>,
}

pub const SENSOR_ACC: u16 = 1 << 0;
pub const SENSOR_BARO: u16 = 1 << 1;
pub const SENSOR_MAG: u16 = 1 << 2;
pub const SENSOR_GPS: u16 = 1 << 3;
pub const SENSOR_RANGEFINDER: u16 = 1 << 4;
pub const SENSOR_GYRO: u16 = 1 << 5;

/// MSP_STATUS: cycle time u16, I2C errors u16, sensors u16, flight mode flags u32, profile u8, CPU load u16, ... Bit
/// 0 of the flight mode flags is ARM: Betaflight puts BOXARM first in its list of active boxes.
pub fn status(d: &[u8]) -> Option<Status> {
    let mut modes = u128::from(u32_at(d, 6)?);
    // The bits after the first 32: a count of bytes at 15, then the bytes.
    let count = d.get(15).map_or(0, |n| usize::from(*n));
    for (i, b) in d.iter().skip(16).take(count.min(12)).enumerate() {
        modes |= u128::from(*b) << (32 + 8 * i);
    }
    // Then the number of arming flags and the flags.
    let arming = d.get(16 + count).and_then(|n| Some((*n, u32_at(d, 17 + count)?)));
    Some(Status {
        cycle_us: u16_at(d, 0)?,
        armed: modes & 1 != 0,
        sensors: u16_at(d, 4)?,
        cpu_load: u16_at(d, 11),
        modes,
        arming,
    })
}

/// One mode activation range (MSP_MODE_RANGES): the mode is on while the AUX channel is in the range. A step is
/// 25 µs from 900 µs.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ModeRange {
    /// The permanent ID of the mode (MSP_BOXIDS).
    pub id: u8,
    /// 0 is AUX 1, the fifth channel.
    pub aux: u8,
    pub start: u8,
    pub end: u8,
    /// How the ranges of one mode combine: 0 OR, 1 AND (MSP_MODE_RANGES_EXTRA).
    pub logic: u8,
    /// The permanent ID of the mode that this mode follows, 0 for none. Then the channel and range do not count.
    pub linked: u8,
}

impl ModeRange {
    /// Betaflight uses a range only when it is not empty, or when it is linked to a mode.
    pub fn used(&self) -> bool {
        self.start < self.end || self.linked != 0
    }

    pub fn us(step: u8) -> u16 {
        900 + 25 * u16::from(step)
    }

    /// The step of a channel value, limited to 900 to 2100 µs.
    pub fn step(us: u16) -> u8 {
        ((us.clamp(900, 2100) - 900 + 12) / 25) as u8
    }

    /// The payload of MSP_SET_MODE_RANGE for slot `index`, with the logic and the linked mode.
    pub fn set(&self, index: u8) -> [u8; 7] {
        [index, self.id, self.aux, self.start, self.end, self.logic, self.linked]
    }
}

/// MSP_MODE_RANGES_EXTRA: the count, then for each slot the permanent ID, the logic and the linked mode.
pub fn mode_ranges_extra(d: &[u8], ranges: &mut [ModeRange]) {
    for (r, &[_, logic, linked]) in ranges.iter_mut().zip(d.get(1..).unwrap_or_default().as_chunks::<3>().0) {
        (r.logic, r.linked) = (logic, linked);
    }
}

/// An adjustment range: while channel `aux` is in the range, channel `switch_aux` changes the value of `function`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Adjustment {
    /// 0 is AUX 1.
    pub aux: u8,
    pub start: u8,
    pub end: u8,
    /// `adjustmentFunction_e` of fc/rc_adjustments.h, 0 for none.
    pub function: u8,
    /// The channel that sets the value, 0 is AUX 1.
    pub switch_aux: u8,
}

impl Adjustment {
    pub fn used(&self) -> bool {
        self.start < self.end
    }

    /// The payload of MSP_SET_ADJUSTMENT_RANGE for slot `index`.
    pub fn set(&self, index: u8) -> [u8; 7] {
        [index, 0, self.aux, self.start, self.end, self.function, self.switch_aux]
    }
}

/// MSP_ADJUSTMENT_RANGES: for each slot a zero byte, the channel, the range, the function and the value channel.
pub fn adjustment_ranges(d: &[u8]) -> Vec<Adjustment> {
    d.as_chunks::<6>()
        .0
        .iter()
        .map(|&[_, aux, start, end, function, switch_aux]| Adjustment {
            aux,
            start,
            end,
            function,
            switch_aux,
        })
        .collect()
}

pub fn mode_ranges(d: &[u8]) -> Vec<ModeRange> {
    d.as_chunks::<4>()
        .0
        .iter()
        .map(|&[id, aux, start, end]| ModeRange {
            id,
            aux,
            start,
            end,
            ..Default::default()
        })
        .collect()
}

/// MSP_MOTOR: the output of each of 8 motors (1000 to 2000), 0 for a motor that the mixer does not use.
pub fn motors(d: &[u8]) -> Vec<u16> {
    d.as_chunks::<2>().0.iter().map(|b| u16::from_le_bytes(*b)).collect()
}

/// The payload of MSP_SET_MOTOR: 8 values; Betaflight reads one for each motor of its mixer.
pub fn set_motors(values: &[u16]) -> Vec<u8> {
    (0..8)
        .flat_map(|i| values.get(i).copied().unwrap_or(1000).to_le_bytes())
        .collect()
}

/// MSP_BOXNAMES: the names, each with a `;` after it.
pub fn box_names(d: &[u8]) -> Vec<String> {
    String::from_utf8_lossy(d)
        .split(';')
        .filter(|n| !n.is_empty())
        .map(str::to_string)
        .collect()
}

/// MSP_RAW_IMU, in the units of the Betaflight configurator.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Imu {
    /// In g.
    pub acc: [f32; 3],
    /// In deg/s.
    pub gyro: [f32; 3],
    /// Raw counts of the magnetometer.
    pub mag: [i16; 3],
}

/// MSP_RAW_IMU: acc, gyro and mag, three i16 each. The accelerometer has 2048 counts per g, the gyro 16.4 / 4 per
/// deg/s.
pub fn raw_imu(d: &[u8]) -> Option<Imu> {
    let v = |i: usize| i16_at(d, 2 * i);
    Some(Imu {
        acc: [v(0)?, v(1)?, v(2)?].map(|a| f32::from(a) / 2048.0),
        gyro: [v(3)?, v(4)?, v(5)?].map(|g| f32::from(g) * 4.0 / 16.4),
        mag: [v(6)?, v(7)?, v(8)?],
    })
}

/// MSP_ALTITUDE: the estimated altitude above the start point in cm (i32) and the climb rate in cm/s (i16). Returns
/// metres and m/s.
pub fn altitude(d: &[u8]) -> Option<(f32, f32)> {
    Some((i32_at(d, 0)? as f32 / 100.0, f32::from(i16_at(d, 4)?) / 100.0))
}

/// MSP_SONAR_ALTITUDE: the rangefinder distance in cm (i32), negative without a valid reading. Returns metres.
pub fn rangefinder(d: &[u8]) -> Option<f32> {
    let cm = i32_at(d, 0)?;
    (cm >= 0).then(|| cm as f32 / 100.0)
}

#[derive(Clone, Debug, PartialEq)]
pub struct Gps {
    pub fix: bool,
    pub satellites: u8,
    /// Degrees.
    pub lat: f64,
    pub lon: f64,
    /// Metres above sea level.
    pub alt_m: f32,
    /// m/s.
    pub speed: f32,
    /// Degrees.
    pub course: f32,
}

/// MSP_RAW_GPS: fix u8, satellites u8, lat i32 and lon i32 in 1e-7°, altitude u16 in m, speed u16 in cm/s, course
/// u16 in 0.1°, then (API 1.46) the PDOP.
pub fn raw_gps(d: &[u8]) -> Option<Gps> {
    Some(Gps {
        fix: *d.first()? != 0,
        satellites: *d.get(1)?,
        lat: f64::from(i32_at(d, 2)?) / 1e7,
        lon: f64::from(i32_at(d, 6)?) / 1e7,
        alt_m: f32::from(u16_at(d, 10)?),
        speed: f32::from(u16_at(d, 12)?) / 100.0,
        course: f32::from(u16_at(d, 14)?) / 10.0,
    })
}

/// MSP_RC: one u16 per channel, in µs.
pub fn rc(d: &[u8]) -> Vec<u16> {
    d.as_chunks::<2>().0.iter().map(|c| u16::from_le_bytes(*c)).collect()
}

/// MSP_ATTITUDE: roll and pitch in 0.1°, heading in degrees. Betaflight has positive pitch for nose down
/// (`osd_elements.c`); the result has the MAVLink sign, positive for nose up.
pub fn attitude(d: &[u8]) -> Option<(f32, f32, f32)> {
    Some((
        f32::from(i16_at(d, 0)?) / 10.0,
        -f32::from(i16_at(d, 2)?) / 10.0,
        f32::from(i16_at(d, 4)?),
    ))
}

#[derive(Debug, PartialEq)]
pub struct Analog {
    pub volts: f32,
    pub used_mah: u16,
    /// 0 to 1023.
    pub rssi: u16,
    pub amps: f32,
}

/// MSP_ANALOG: voltage u8 (0.1 V), mAh drawn u16, RSSI u16, current i16 (0.01 A), and since API 1.41 the voltage
/// u16 in 0.01 V.
pub fn analog(d: &[u8]) -> Option<Analog> {
    let volts = u16_at(d, 7).map_or(f32::from(*d.first()?) / 10.0, |v| f32::from(v) / 100.0);
    Some(Analog {
        volts,
        used_mah: u16_at(d, 1)?,
        rssi: u16_at(d, 3)?,
        amps: f32::from(i16_at(d, 5)?) / 100.0,
    })
}

/// The log storage of the board: the flash chip and the SD card.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Storage {
    /// The flash: ready, size and used bytes. None without a flash chip.
    pub flash: Option<(bool, u32, u32)>,
    /// The SD card: state (0 none, 1 error, 2 and 3 starting, 4 ready), free and total kB. None without a slot.
    pub sd: Option<(u8, u32, u32)>,
}

/// MSP_DATAFLASH_SUMMARY: flags u8 (bit 0 ready, bit 1 supported), sectors u32, size u32, used u32.
pub fn dataflash_summary(d: &[u8]) -> Option<(bool, u32, u32)> {
    let flags = *d.first()?;
    (flags & 2 != 0).then_some((flags & 1 != 0, u32_at(d, 5)?, u32_at(d, 9)?))
}

/// MSP_SDCARD_SUMMARY: flags u8 (bit 0 supported), state u8, last error u8, free kB u32, total kB u32.
pub fn sdcard_summary(d: &[u8]) -> Option<(u8, u32, u32)> {
    (*d.first()? & 1 != 0).then_some((*d.get(1)?, u32_at(d, 3)?, u32_at(d, 7)?))
}

/// The request of MSP_DATAFLASH_READ: address u32, length u16, compression u8 (0: no compression).
pub fn dataflash_request(address: u32, len: u16) -> Vec<u8> {
    let mut d = address.to_le_bytes().to_vec();
    d.extend(len.to_le_bytes());
    d.push(0);
    d
}

/// The reply of MSP_DATAFLASH_READ: address u32, length u16, compression u8, then the data.
pub fn dataflash_data(d: &[u8]) -> Option<(u32, &[u8])> {
    let len = usize::from(u16_at(d, 4)?);
    if *d.get(6)? != 0 {
        return None;
    }
    Some((u32_at(d, 0)?, d.get(7..7 + len)?))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(s: &str) -> Vec<u8> {
        (0..s.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
            .collect()
    }

    /// Answers of an OMNIBUSF4SD with Betaflight 4.5.2 on the bench: gyro, accelerometer and barometer, no GPS.
    #[test]
    fn reads_the_sensors() {
        let st = status(&hex("7d0000002300000000000029000400001a04000000001d00")).unwrap();
        assert_eq!((st.cycle_us, st.armed, st.cpu_load), (125, false, Some(41)));
        assert_eq!(st.sensors, SENSOR_ACC | SENSOR_BARO | SENSOR_GYRO);
        assert_eq!(st.modes, 0);

        let imu = raw_imu(&hex("fffa3c005c06fdffc8ff080000000000000000")).unwrap();
        assert_eq!(imu.acc[0], -1281.0 / 2048.0);
        assert!((imu.gyro[1] + 56.0 * 4.0 / 16.4).abs() < 1e-4);
        assert_eq!(imu.mag, [0, 0, 0]);
        assert!(raw_imu(&[0; 17]).is_none());

        assert_eq!(altitude(&hex("a70000000000")), Some((1.67, 0.0)));
        assert_eq!(altitude(&hex("9cffffff38ff")), Some((-1.0, -2.0)));
        assert_eq!(rangefinder(&hex("00000000")), Some(0.0));
        assert_eq!(rangefinder(&hex("ffffffff")), None);

        assert_eq!(raw_gps(&[0; 18]).map(|g| (g.fix, g.satellites)), Some((false, 0)));
        // 3D fix, 14 satellites, 51.2345678 N 7.0123456 E, 123 m, 5.00 m/s, 270.5°.
        let mut d = vec![2, 14];
        d.extend(512_345_678i32.to_le_bytes());
        d.extend(70_123_456i32.to_le_bytes());
        d.extend(123u16.to_le_bytes());
        d.extend(500u16.to_le_bytes());
        d.extend(2705u16.to_le_bytes());
        let g = raw_gps(&d).unwrap();
        assert_eq!(
            (g.fix, g.satellites, g.alt_m, g.speed, g.course),
            (true, 14, 123.0, 5.0, 270.5)
        );
        assert!((g.lat - 51.2345678).abs() < 1e-9 && (g.lon - 7.0123456).abs() < 1e-9);

        let ch = rc(&hex("dc05dc05dc057503dc05dc05dc05dc05dc05dc05dc05dc05dc05dc05dc05dc05"));
        assert_eq!((ch.len(), ch[0], ch[3]), (16, 1500, 885));
    }

    #[test]
    fn reads_the_build_options() {
        // MSP_BUILD_INFO of a DAKEFPVF722 with Betaflight 4.5.2.
        let d = b"Aug 15 202500:39:14024f8e1\x01\x10\x14\x40\x17\x40\x1c\x40\x1d\x40\x20\x40\x21\x40\x22\x40\x25\x40\x27\x20\x2b\x20";
        let keys = build_options(d);
        assert_eq!(keys.len(), 11);
        assert_eq!((keys[0], keys[9], keys[10]), (0x1001, 0x2027, 0x202b));
        assert!(build_options(&d[..20]).is_empty());
        assert_eq!(build_options(&[d.as_slice(), &[0, 0, 5, 5]].concat()).len(), 11);
    }

    #[test]
    fn version_1_frames() {
        assert_eq!(request_v1(245, &[]), vec![b'$', b'M', b'<', 0, 245, 245]);
        let reply_frame = [b'$', b'M', b'>', 1, 245, 4, 1 ^ 245 ^ 4];
        let mut buf = vec![0x00, b'$', b'M']; // A false start.
        buf.extend_from_slice(&reply_frame);
        let f = Frame {
            cmd: 245,
            data: vec![4],
            error: false,
        };
        assert_eq!(reply(&buf), Some((f, buf.len())));
        assert_eq!(reply(&reply_frame[..6]), None);
        let mut bad = reply_frame;
        bad[6] ^= 1;
        assert_eq!(reply(&bad), None);
    }

    #[test]
    fn version_2_frames() {
        // Betaflight Configurator: MSP2_COMMON_SETTING_INFO (0x1007) with no data.
        let frame = request_v2(0x1007, &[]);
        assert_eq!(&frame[..8], &[b'$', b'X', b'<', 0, 0x07, 0x10, 0, 0]);
        assert_eq!(frame[8], crc8_dvb_s2(&frame[3..8]));
        let mut answer = frame.clone();
        answer[2] = b'!';
        let f = Frame {
            cmd: 0x1007,
            data: vec![],
            error: true,
        };
        assert_eq!(reply(&answer), Some((f, 9)));
        assert_eq!(request(5000, &[]), request_v2(5000, &[]));
        assert_eq!(request(2, &[]), request_v1(2, &[]));
    }

    #[test]
    fn a_bad_frame_does_not_hide_the_next() {
        let mut buf = vec![b'$', b'M', b'>', 1, 2, 9, 0]; // Bad checksum.
        let good = [b'$', b'M', b'>', 1, 3, 7, 1 ^ 3 ^ 7];
        buf.extend_from_slice(&good);
        let (f, used) = reply(&buf).unwrap();
        assert_eq!((f.cmd, f.data, used), (3, vec![7], buf.len()));
    }

    #[test]
    fn decodes_the_identification() {
        assert_eq!(api_version(&[0, 1, 46]), Some((1, 46)));
        assert_eq!(fc_variant(b"BTFL"), Some("BTFL".into()));
        assert_eq!(fc_version(&[4, 5, 1]), Some((4, 5, 1)));
        let mut d = b"S7X2".to_vec();
        d.extend_from_slice(&[0, 0, 2, 0x37]);
        d.push(9);
        d.extend_from_slice(b"STM32F7X2");
        d.push(13);
        d.extend_from_slice(b"SPEEDYBEEF7V3");
        d.extend_from_slice(&[4, b'S', b'P', b'B', b'E']); // Manufacturer, ignored.
        let info = board_info(&d).unwrap();
        assert_eq!(
            (info.id.as_str(), info.target.as_str(), info.board.as_str()),
            ("S7X2", "STM32F7X2", "SPEEDYBEEF7V3")
        );
        // Before API 1.37: only the id and the revision.
        assert_eq!(board_info(b"OMNB\0\0").unwrap().target, "");
    }

    #[test]
    fn reads_the_modes() {
        // MSP_STATUS with 34 boxes: ANGLE (bit 1) and bit 33 on.
        let mut s = hex("7d000000230002000000002900040001");
        s.push(0b10);
        assert_eq!(status(&s).unwrap().modes, (1 << 33) | 0b10);

        assert_eq!(box_names(b"ARM;ANGLE;HORIZON;"), ["ARM", "ANGLE", "HORIZON"]);
        assert_eq!(motors(&[0xe8, 0x03, 0xd0, 0x07, 0, 0]), [1000, 2000, 0]);
        assert_eq!(set_motors(&[1100])[..4], [0x4c, 0x04, 0xe8, 0x03]);
        assert_eq!(set_motors(&[]).len(), 16);
        let ranges = mode_ranges(&[0, 0, 36, 48, 1, 1, 0, 0]);
        assert!(ranges[0].used() && !ranges[1].used());
        assert_eq!(
            (ModeRange::us(ranges[0].start), ModeRange::us(ranges[0].end)),
            (1800, 2100)
        );
        assert_eq!(
            (ModeRange::step(1500), ModeRange::step(3000), ModeRange::step(0)),
            (24, 48, 0)
        );
        assert_eq!(ranges[0].set(3), [3, 0, 0, 36, 48, 0, 0]);
    }

    #[test]
    fn decodes_the_telemetry() {
        let mut s = vec![0x7d, 0x00, 0, 0, 0x23, 0x00];
        s.extend_from_slice(&1u32.to_le_bytes());
        assert_eq!(
            status(&s),
            Some(Status {
                cycle_us: 125,
                armed: true,
                sensors: 0x23,
                cpu_load: None,
                modes: 1,
                arming: None,
            })
        );
        s[6] = 0b10;
        assert!(!status(&s).unwrap().armed);

        let mut a = Vec::new();
        for v in [-125i16, 300, 270] {
            a.extend_from_slice(&v.to_le_bytes());
        }
        assert_eq!(
            attitude(&a),
            Some((-12.5, -30.0, 270.0)),
            "nose down in Betaflight is negative pitch"
        );

        // 16.8 V in the old byte, 16.83 V in the new field, 1500 mAh, RSSI 512, 12.34 A.
        let mut an = vec![168];
        an.extend_from_slice(&1500u16.to_le_bytes());
        an.extend_from_slice(&512u16.to_le_bytes());
        an.extend_from_slice(&1234i16.to_le_bytes());
        let old = analog(&an).unwrap();
        assert_eq!((old.volts, old.used_mah, old.rssi), (16.8, 1500, 512));
        an.extend_from_slice(&1683u16.to_le_bytes());
        assert_eq!(analog(&an).unwrap().volts, 16.83);
        assert_eq!(analog(&an).unwrap().amps, 12.34);
    }

    #[test]
    fn blackbox_storage() {
        // The answers of an OMNIBUSF4SD (4.5.2) without a flash chip and without an SD card.
        assert_eq!(dataflash_summary(&[0; 13]), None);
        assert_eq!(sdcard_summary(&hex("0100000000000000000000")), Some((0, 0, 0)));
        let mut flash = vec![3];
        for v in [32u32, 2_097_152, 4096] {
            flash.extend(v.to_le_bytes());
        }
        assert_eq!(dataflash_summary(&flash), Some((true, 2_097_152, 4096)));
        assert_eq!(dataflash_request(0x1000, 4096), hex("00100000001000"));
        let reply = hex("0010000003000048324e");
        assert_eq!(dataflash_data(&reply), Some((0x1000, &b"H2N"[..])));
        assert_eq!(dataflash_data(&hex("001000000300014832")), None);
    }

    #[test]
    fn mode_logic_and_adjustments() {
        let mut ranges = mode_ranges(&hex("000024300101000c"));
        mode_ranges_extra(&hex("02000000010101"), &mut ranges);
        assert_eq!((ranges[1].logic, ranges[1].linked), (1, 1));
        assert_eq!(ranges[1].set(1), [1, 1, 1, 0, 12, 1, 1]);
        let linked = ModeRange {
            id: 13,
            linked: 1,
            ..Default::default()
        };
        assert!(linked.used(), "a linked mode needs no range");
        let adj = adjustment_ranges(&hex("000230300c01000000000000"));
        assert_eq!(adj.len(), 2);
        assert_eq!(
            adj[0],
            Adjustment {
                aux: 2,
                start: 48,
                end: 48,
                function: 12,
                switch_aux: 1
            }
        );
        assert!(!adj[0].used() && !adj[1].used());
        assert_eq!(adj[0].set(4), [4, 0, 2, 48, 48, 12, 1]);
    }

    #[test]
    fn arming_flags_after_the_modes() {
        // Two extra mode bytes, then 26 flags: bit 2 (no receiver signal) and bit 25 (arm switch).
        let mut d = hex("7d0000002b000000000000290000");
        d.extend([0, 2, 0xAA, 0xBB, 26]);
        d.extend((1u32 << 2 | 1 << 25).to_le_bytes());
        let s = status(&d).unwrap();
        assert_eq!(s.modes >> 32, 0xBBAA);
        assert_eq!(s.arming, Some((26, 1 << 2 | 1 << 25)));
        assert_eq!(status(&hex("7d0000002b0000000000002900")).unwrap().arming, None);
    }
}
