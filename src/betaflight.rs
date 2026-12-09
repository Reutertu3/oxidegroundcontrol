//! Betaflight flight controllers on USB, over MSP.
//!
//! Autoconnect listens first on the USB port of a flight controller. When no MAVLink comes in, the manager asks the
//! port for MSP_API_VERSION. A Betaflight board then shows as a vehicle with [`Firmware::Betaflight`]: the board
//! thread polls its attitude, battery and armed state, and it runs the ESC pass-through on the same port.

use std::time::{Duration, Instant};

use crate::comms::RawPort;
use crate::msp;
use crate::vehicle::{Firmware, Vehicle};

/// The wait for a reply. Betaflight answers on USB in some milliseconds.
const REPLY_TIMEOUT: Duration = Duration::from_millis(500);
/// The time between two attitude requests. The battery and the status are read at each fifth.
pub const POLL: Duration = Duration::from_millis(100);
const SLOW_EVERY: u32 = 5;
/// The time without an answer after which the board is lost. After an ESC session, Betaflight 4.5 can take
/// 3 s before it reads its USB port again (DAKEFPVF722, 2026-12-08).
pub const LOST_AFTER: Duration = Duration::from_secs(6);

#[derive(Debug, PartialEq)]
pub struct Board {
    /// MSP_FC_VARIANT: `BTFL` for Betaflight.
    pub variant: String,
    pub version: (u8, u8, u8),
    pub api: (u8, u8),
    pub board: msp::BoardInfo,
    /// The craft name of the pilot.
    pub name: String,
    /// The keys of the build options (MSP_BUILD_INFO, from API 1.46).
    pub options: Vec<u16>,
}

impl Board {
    pub fn is_betaflight(&self) -> bool {
        self.variant == "BTFL"
    }
}

/// Asks the port for MSP identification. An error when the port does not speak MSP.
pub fn identify(port: &mut RawPort) -> Result<Board, String> {
    port.clear();
    let mut ask = |cmd| msp::ask(port, cmd, &[], REPLY_TIMEOUT);
    let api = msp::api_version(&ask(msp::API_VERSION)?).ok_or("short MSP_API_VERSION")?;
    let variant = msp::fc_variant(&ask(msp::FC_VARIANT)?).ok_or("short MSP_FC_VARIANT")?;
    let version = msp::fc_version(&ask(msp::FC_VERSION)?).ok_or("short MSP_FC_VERSION")?;
    // ArduPilot answers the identification for its BLHeli pass-through, but not the rest.
    let board = ask(msp::BOARD_INFO)
        .ok()
        .and_then(|d| msp::board_info(&d))
        .unwrap_or_default();
    let name = ask(msp::NAME)
        .map(|d| String::from_utf8_lossy(&d).trim().to_string())
        .unwrap_or_default();
    let options = if api >= (1, 46) {
        ask(msp::BUILD_INFO).map(|d| msp::build_options(&d)).unwrap_or_default()
    } else {
        Vec::new()
    };
    Ok(Board {
        variant,
        version,
        api,
        board,
        name,
        options,
    })
}

/// Starts a calibration in the board: the accelerometer (Accel or Level, the board level and still) or the compass.
/// Returns the time that Betaflight takes, as the Betaflight configurator waits it. The board saves the result.
pub fn calibrate(port: &mut RawPort, sensor: crate::calibration::Sensor) -> Result<Duration, String> {
    use crate::calibration::Sensor;
    let (cmd, time) = match sensor {
        Sensor::Accel | Sensor::Level => (msp::ACC_CALIBRATION, Duration::from_secs(2)),
        Sensor::Compass => (msp::MAG_CALIBRATION, Duration::from_secs(30)),
        Sensor::Gyro | Sensor::Baro => return Err("Betaflight calibrates this sensor at each start.".into()),
    };
    msp::ask(port, cmd, &[], REPLY_TIMEOUT)?;
    Ok(time)
}

/// Saves the settings as the text of the CLI command `diff all`, then restarts the board into its ROM DFU bootloader
/// (CLI `bl`). The board must be disarmed. The text can go back into the CLI of the same firmware version.
pub fn diff_and_bootloader(port: &mut RawPort) -> Result<String, String> {
    let find = |b: &[u8], what: &[u8]| b.windows(what.len()).position(|w| w == what);
    let write = |port: &mut RawPort, data: &[u8]| port.write(data).map_err(|e| format!("USB: {e}"));
    port.clear();
    write(port, b"#")?;
    port.read(Duration::from_secs(2), |b| find(b, b"\r\n# ").map(|i| ((), i + 4)))
        .ok_or("The board did not start its CLI.")?;
    write(port, b"diff all\r\n")?;
    const END: &[u8] = b"\r\nsave\r\n# ";
    let diff = port.read(Duration::from_secs(10), |b| {
        find(b, END).map(|i| {
            (
                String::from_utf8_lossy(&b[..i + END.len() - 2]).into_owned(),
                i + END.len(),
            )
        })
    });
    let Some(diff) = diff else {
        // Leaves the CLI without a save: the board restarts its firmware.
        let _ = write(port, b"exit\r\n");
        return Err("The board did not send its settings (CLI diff all). It restarts.".into());
    };
    write(port, b"bl\r\n")?;
    // Without the echo of the command.
    Ok(diff
        .split_once("\r\n")
        .map_or(diff.clone(), |(_, rest)| rest.to_string()))
}

/// The vehicle as it shows before the first poll.
pub fn vehicle(board: &Board, now: Instant) -> Vehicle {
    let mut v = Vehicle {
        firmware: Firmware::Betaflight,
        version: Some(board.version),
        last_heartbeat: Some(now),
        build_options: board.options.clone(),
        ..Default::default()
    };
    let label = [&board.board.board, &board.board.target, &board.board.id]
        .into_iter()
        .find(|t| !t.is_empty())
        .cloned()
        .unwrap_or_default();
    v.board = Some((label.clone(), String::new()));
    v.log(
        mavlink::dialects::ardupilotmega::MavSeverity::MAV_SEVERITY_INFO,
        format!(
            "Betaflight {} on {label}{}",
            v.version_text().unwrap_or_default(),
            if board.name.is_empty() {
                String::new()
            } else {
                format!(", craft name {}", board.name)
            }
        ),
    );
    v
}

/// One poll of the board. The slow values are read only in some polls.
#[derive(Debug, Default, PartialEq)]
pub struct Sample {
    pub attitude: (f32, f32, f32),
    pub imu: Option<msp::Imu>,
    pub status: Option<msp::Status>,
    pub analog: Option<msp::Analog>,
    /// Altitude above the start point (m) and climb rate (m/s).
    pub altitude: Option<(f32, f32)>,
    pub gps: Option<msp::Gps>,
    /// The poll asked the rangefinder; None in it is no valid reading.
    pub rangefinder: Option<Option<f32>>,
    pub rc: Option<Vec<u16>>,
}

/// The MAV_SYS_STATUS_SENSOR bit of each Betaflight sensor bit, for the sensor health of the vehicle.
const SENSOR_BITS: [(u16, u32); 6] = [
    (msp::SENSOR_GYRO, 1 << 0),
    (msp::SENSOR_ACC, 1 << 1),
    (msp::SENSOR_MAG, 1 << 2),
    (msp::SENSOR_BARO, 1 << 3),
    (msp::SENSOR_GPS, 1 << 5),
    (msp::SENSOR_RANGEFINDER, 1 << 8),
];

impl Sample {
    pub fn apply(&self, v: &mut Vehicle, now: Instant) {
        use mavlink::dialects::ardupilotmega::GpsFixType;
        (v.roll_deg, v.pitch_deg, v.heading_deg) = self.attitude;
        v.attitude_at = Some(now);
        if self.imu.is_some() {
            v.imu = self.imu;
        }
        if let Some(s) = &self.status {
            v.armed = s.armed;
            v.cpu_load = s.cpu_load.map(f32::from);
            // Betaflight sends the sensors that it found and uses: present, enabled and healthy are the same.
            let bits = SENSOR_BITS
                .iter()
                .filter(|(bf, _)| s.sensors & bf != 0)
                .fold(0, |all, (_, mav)| all | mav);
            v.sensors = Some((bits, bits, bits));
        }
        if let Some(a) = &self.analog {
            v.battery_v = Some(a.volts);
            v.battery_a = Some(a.amps);
            v.battery_used_mah = Some(f32::from(a.used_mah));
        }
        if let Some((alt, climb)) = self.altitude {
            (v.alt_rel_m, v.climb_rate) = (alt, climb);
        }
        if let Some(g) = &self.gps {
            v.satellites = g.satellites;
            v.gps_fix = if g.fix {
                GpsFixType::GPS_FIX_TYPE_3D_FIX
            } else {
                GpsFixType::GPS_FIX_TYPE_NO_FIX
            };
            if g.fix {
                v.set_position((g.lat, g.lon));
                v.alt_amsl_m = g.alt_m;
                v.ground_speed = g.speed;
            }
        }
        if let Some(r) = self.rangefinder {
            v.rangefinder = r.map(|m| (m, now));
        }
        if let Some(rc) = &self.rc {
            v.rc.clone_from(rc);
        }
        v.last_heartbeat = Some(now);
    }
}

/// Polls the board. `round` counts the polls: the attitude and the IMU each time, the rest at each fifth.
pub fn poll(port: &mut RawPort, round: u32) -> Result<Sample, String> {
    let mut ask = |cmd| msp::ask(port, cmd, &[], REPLY_TIMEOUT);
    let attitude = msp::attitude(&ask(msp::ATTITUDE)?).ok_or("short MSP_ATTITUDE")?;
    let mut sample = Sample {
        attitude,
        imu: ask(msp::RAW_IMU).ok().and_then(|d| msp::raw_imu(&d)),
        ..Default::default()
    };
    if round.is_multiple_of(SLOW_EVERY) {
        sample.status = ask(msp::STATUS).ok().and_then(|d| msp::status(&d));
        sample.analog = ask(msp::ANALOG).ok().and_then(|d| msp::analog(&d));
        let sensors = sample.status.as_ref().map_or(0, |s| s.sensors);
        if sensors & msp::SENSOR_BARO != 0 || sensors & msp::SENSOR_GPS != 0 {
            sample.altitude = ask(msp::ALTITUDE).ok().and_then(|d| msp::altitude(&d));
        }
        if sensors & msp::SENSOR_GPS != 0 {
            sample.gps = ask(msp::RAW_GPS).ok().and_then(|d| msp::raw_gps(&d));
        }
        if sensors & msp::SENSOR_RANGEFINDER != 0 {
            sample.rangefinder = ask(msp::SONAR_ALTITUDE).ok().map(|d| msp::rangefinder(&d));
        }
        sample.rc = ask(msp::RC).ok().map(|d| msp::rc(&d));
    }
    Ok(sample)
}

#[cfg(test)]
pub mod tests {
    use super::*;

    /// A fake board on a pseudo-terminal. Dropping it stops the board.
    #[cfg(unix)]
    pub struct FakeBoard {
        /// The port to open, as a link would.
        pub port: String,
        /// Keeps the port open.
        _host: serialport::TTYPort,
        stop: std::sync::Arc<std::sync::atomic::AtomicBool>,
        thread: Option<std::thread::JoinHandle<()>>,
    }

    #[cfg(unix)]
    impl Drop for FakeBoard {
        fn drop(&mut self) {
            self.stop.store(true, std::sync::atomic::Ordering::Relaxed);
            if let Some(t) = self.thread.take() {
                let _ = t.join();
            }
        }
    }

    /// A Betaflight 4.5.1 board. It answers the MSP requests it knows and refuses the rest. With `ardupilot`, it
    /// answers as the BLHeli emulation of ArduPilot: variant ARDU, nothing after FC_VERSION.
    #[cfg(unix)]
    pub fn fake_board(ardupilot: bool) -> FakeBoard {
        use std::io::{Read, Write};

        use serialport::SerialPort;

        let (mut fc, host) = serialport::TTYPort::pair().unwrap();
        fc.set_timeout(Duration::from_millis(50)).unwrap();
        let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let thread = std::thread::spawn({
            let stop = stop.clone();
            move || {
                let mut buf = Vec::new();
                while !stop.load(std::sync::atomic::Ordering::Relaxed) {
                    let mut chunk = [0u8; 256];
                    if let Ok(n) = fc.read(&mut chunk) {
                        buf.extend_from_slice(&chunk[..n]);
                    }
                    // The CLI, as far as the firmware flash uses it.
                    for (cmd, answer) in [
                        (&b"#"[..], &b"\r\nEntering CLI Mode, type 'exit' to return, or 'help'\r\n\r\n# "[..]),
                        (b"diff all\r\n", b"diff all\r\n\r\n# version\r\n# Betaflight / STM32F7X2\r\n\r\nset gyro_lpf1_static_hz = 0\r\n\r\n# save configuration\r\nsave\r\n# "),
                        (b"bl\r\n", b"bl\r\n\r\nRebooting to bootloader"),
                    ] {
                        if buf.starts_with(cmd) {
                            buf.drain(..cmd.len());
                            let _ = fc.write_all(answer);
                        }
                    }
                    while let Some(start) = buf.windows(3).position(|w| w == b"$M<") {
                        let Some(&len) = buf.get(start + 3) else { break };
                        let end = start + 6 + usize::from(len);
                        if buf.len() < end {
                            break;
                        }
                        let cmd = u16::from(buf[start + 4]);
                        buf.drain(..end);
                        let mut board = b"S7X2\0\0\x02\x37".to_vec();
                        board.push(9);
                        board.extend_from_slice(b"STM32F7X2");
                        board.push(13);
                        board.extend_from_slice(b"SPEEDYBEEF7V3");
                        let data: Option<Vec<u8>> = match cmd {
                            msp::API_VERSION => Some(vec![0, 1, 46]),
                            msp::FC_VARIANT if ardupilot => Some(b"ARDU".to_vec()),
                            msp::FC_VARIANT => Some(b"BTFL".to_vec()),
                            msp::FC_VERSION => Some(vec![4, 5, 1]),
                            _ if ardupilot => None,
                            msp::BOARD_INFO => Some(board),
                            msp::NAME => Some(b"Whoop".to_vec()),
                            msp::BUILD_INFO => Some(b"Aug 15 202500:39:14024f8e1\x01\x10\x27\x20".to_vec()),
                            msp::ATTITUDE => Some([-125i16, 300, 270].iter().flat_map(|v| v.to_le_bytes()).collect()),
                            // Gyro, accelerometer, barometer and GPS; 41 % CPU load.
                            msp::STATUS => Some(vec![0x7d, 0, 0, 0, 0x2b, 0, 1, 0, 0, 0, 0, 41, 0]),
                            msp::RAW_IMU => Some(
                                [-1281i16, 60, 1628, -3, -56, 8, 0, 0, 0]
                                    .iter()
                                    .flat_map(|v| v.to_le_bytes())
                                    .collect(),
                            ),
                            msp::ALTITUDE => Some(vec![0xa7, 0, 0, 0, 0x32, 0]),
                            msp::RAW_GPS => {
                                let mut d = vec![2, 14];
                                d.extend(512_345_678i32.to_le_bytes());
                                d.extend(70_123_456i32.to_le_bytes());
                                d.extend([123, 0, 0xf4, 0x01, 0, 0]);
                                Some(d)
                            }
                            msp::ACC_CALIBRATION | msp::MAG_CALIBRATION => Some(Vec::new()),
                            msp::RC => Some(
                                [1500u16, 1500, 1500, 885]
                                    .iter()
                                    .flat_map(|v| v.to_le_bytes())
                                    .collect(),
                            ),
                            msp::ANALOG => Some(vec![168, 0xdc, 0x05, 0, 2, 0xd2, 0x04, 0x93, 0x06]),
                            _ => None,
                        };
                        let frame = match data {
                            Some(d) => {
                                let mut f = msp::request_v1(cmd as u8, &d);
                                f[2] = b'>';
                                f
                            }
                            None => {
                                let mut f = msp::request_v1(cmd as u8, &[]);
                                f[2] = b'!';
                                f
                            }
                        };
                        let _ = fc.write_all(&frame);
                    }
                }
            }
        });
        FakeBoard {
            port: host.name().unwrap_or_default(),
            _host: host,
            stop,
            thread: Some(thread),
        }
    }

    #[cfg(unix)]
    fn with_fake_board<T>(ardupilot: bool, test: impl FnOnce(RawPort) -> T) -> T {
        use crate::comms::{LinkHandle, LinkKind, LinkState};

        let board = fake_board(ardupilot);
        let kind = LinkKind::Serial {
            port: board.port.clone(),
            baud: 115200,
        };
        let link = LinkHandle::spawn(1, kind, true, Box::new(|_, _| true));
        let until = Instant::now() + Duration::from_secs(3);
        while link.info.lock().unwrap().state != LinkState::Open {
            assert!(Instant::now() < until, "link did not open");
            std::thread::sleep(Duration::from_millis(20));
        }
        test(link.raw().unwrap())
    }

    #[cfg(unix)]
    #[test]
    fn identifies_and_polls_a_betaflight_board() {
        let (board, samples) = with_fake_board(false, |mut port| {
            let board = identify(&mut port).unwrap();
            (board, [poll(&mut port, 0).unwrap(), poll(&mut port, 1).unwrap()])
        });
        assert!(board.is_betaflight());
        assert_eq!(
            (board.version, board.api, board.name.as_str()),
            ((4, 5, 1), (1, 46), "Whoop")
        );
        assert_eq!(board.board.board, "SPEEDYBEEF7V3");
        assert_eq!(board.options, [0x1001, 0x2027]);

        let [first, second] = samples;
        assert_eq!(first.attitude, (-12.5, -30.0, 270.0));
        assert!(first.status.as_ref().unwrap().armed);
        assert_eq!(first.analog.as_ref().unwrap().volts, 16.83);
        assert_eq!(
            (second.status, second.analog),
            (None, None),
            "status and battery at each fifth poll"
        );

        let now = Instant::now();
        let mut v = vehicle(&board, now);
        assert_eq!(v.firmware, Firmware::Betaflight);
        assert_eq!(v.board.as_ref().unwrap().0, "SPEEDYBEEF7V3");
        assert_eq!(v.version_text().as_deref(), Some("4.5.1"));
        v.version = Some((26, 6, 2));
        assert_eq!(
            v.release_version(),
            Some([2026, 6, 2]),
            "Betaflight sends 2026.6.2 as 26.6.2"
        );
        first.apply(&mut v, now);
        assert!(v.armed && v.connected());
        assert_eq!((v.roll_deg, v.battery_v), (-12.5, Some(16.83)));
        assert_eq!(v.cpu_load, Some(41.0));
        assert_eq!(
            v.sensors,
            Some((0b10_1011, 0b10_1011, 0b10_1011)),
            "gyro, acc, baro, GPS"
        );
        assert_eq!(v.imu.unwrap().acc[2], 1628.0 / 2048.0);
        assert_eq!((v.alt_rel_m, v.climb_rate), (1.67, 0.5));
        assert_eq!((v.satellites, v.alt_amsl_m, v.ground_speed), (14, 123.0, 5.0));
        let (lat, lon) = v.position.unwrap();
        assert!((lat - 51.2345678).abs() < 1e-9 && (lon - 7.0123456).abs() < 1e-9);
        assert_eq!(v.trail.len(), 1);
        assert_eq!(v.rc, [1500, 1500, 1500, 885]);
        assert!(
            second.imu.is_some() && second.gps.is_none(),
            "the IMU each poll, the GPS at each fifth"
        );
    }

    #[cfg(unix)]
    #[test]
    fn starts_a_calibration() {
        use crate::calibration::Sensor;
        let times = with_fake_board(false, |mut port| {
            [Sensor::Level, Sensor::Compass, Sensor::Gyro].map(|s| calibrate(&mut port, s))
        });
        assert_eq!(times[0], Ok(Duration::from_secs(2)));
        assert_eq!(times[1], Ok(Duration::from_secs(30)));
        assert!(times[2].as_ref().is_err_and(|e| e.contains("at each start")));
    }

    #[cfg(unix)]
    #[test]
    fn saves_the_settings_then_starts_the_bootloader() {
        let diff = with_fake_board(false, |mut port| diff_and_bootloader(&mut port)).unwrap();
        assert!(diff.starts_with("\r\n# version"), "{diff:?}");
        assert!(
            diff.ends_with("set gyro_lpf1_static_hz = 0\r\n\r\n# save configuration\r\nsave\r\n"),
            "{diff:?}"
        );
    }

    /// ArduPilot answers the identification for its BLHeli pass-through. It is not a Betaflight board.
    #[cfg(unix)]
    #[test]
    fn ardupilot_is_not_a_betaflight_board() {
        let board = with_fake_board(true, |mut port| identify(&mut port).unwrap());
        assert!(!board.is_betaflight());
        assert_eq!(board.board, msp::BoardInfo::default());
    }
}

/// Checks on a real Betaflight board. They only read. Refer to testing/README.md.
#[cfg(test)]
#[cfg(unix)]
mod hardware {
    use super::*;
    use crate::comms::{LinkHandle, LinkKind, LinkState};

    fn open_link() -> LinkHandle {
        let kind = LinkKind::Serial {
            port: crate::esc::hardware::port(),
            baud: 115200,
        };
        let mut link = LinkHandle::spawn(1, kind, true, Box::new(|_, _| true));
        link.listen_first = true;
        let until = Instant::now() + Duration::from_secs(10);
        while link.info.lock().unwrap().state != LinkState::Open {
            assert!(Instant::now() < until, "the port does not open; is Oxide running?");
            std::thread::sleep(Duration::from_millis(50));
        }
        link
    }

    /// TODO.md 0: how long MSP needs after an ESC session, with the port kept open and with the port opened again
    /// (as a new process does). Only reads. OXIDE_CYCLES sessions each (default 5).
    #[test]
    #[ignore = "needs a Betaflight board on USB with powered ESCs"]
    fn msp_after_esc_sessions() {
        let cycles = std::env::var("OXIDE_CYCLES")
            .ok()
            .and_then(|c| c.parse().ok())
            .unwrap_or(5);
        for reopen in [false, true] {
            let mut link = open_link();
            for c in 0..cycles {
                if reopen && c > 0 {
                    drop(link);
                    link = open_link();
                }
                let mut port = link.raw().unwrap();
                let t = Instant::now();
                let mut errors: Vec<(String, usize)> = Vec::new();
                while t.elapsed() < Duration::from_secs(30) {
                    match msp::ask(&mut port, msp::API_VERSION, &[], Duration::from_millis(200)) {
                        Ok(_) => break,
                        Err(e) => match errors.iter_mut().find(|(k, _)| *k == e) {
                            Some((_, n)) => *n += 1,
                            None => errors.push((e, 1)),
                        },
                    }
                }
                eprintln!(
                    "reopen {reopen}, session {c}: MSP after {:.2} s {errors:?}",
                    t.elapsed().as_secs_f32()
                );
                let t = Instant::now();
                match crate::esc::Session::open(&mut port, Firmware::Betaflight, &|_| {}) {
                    Ok(mut s) => {
                        let read = s.read_all(|_| {}).iter().filter(|e| e.is_ok()).count();
                        eprintln!(
                            "  pass-through after {:.2} s, {read} ESCs read",
                            t.elapsed().as_secs_f32()
                        );
                    }
                    Err(e) => eprintln!("  pass-through failed after {:.2} s: {e}", t.elapsed().as_secs_f32()),
                }
            }
        }
    }

    /// Identifies the board, polls it for 2 s, and reads the ESCs through the pass-through.
    #[test]
    #[ignore = "needs a Betaflight board on USB"]
    fn betaflight_board() {
        let kind = LinkKind::Serial {
            port: crate::esc::hardware::port(),
            baud: 115200,
        };
        // A link that listens first never sends MAVLink to the board.
        let mut link = LinkHandle::spawn(1, kind, true, Box::new(|_, _| true));
        link.listen_first = true;
        let until = Instant::now() + Duration::from_secs(10);
        while link.info.lock().unwrap().state != LinkState::Open {
            assert!(Instant::now() < until, "the port does not open; is Oxide running?");
            std::thread::sleep(Duration::from_millis(50));
        }
        let mut port = link.raw().unwrap();
        let board = identify(&mut port).unwrap();
        eprintln!("{board:#?}");
        assert!(board.is_betaflight());
        for round in 0..20 {
            let sample = poll(&mut port, round).unwrap();
            if round % SLOW_EVERY == 0 {
                eprintln!("{sample:?}");
            }
            std::thread::sleep(POLL);
        }
        let t = Instant::now();
        let progress = |s: String| eprintln!("[{:5.1}s] {s}", t.elapsed().as_secs_f32());
        let escs = crate::esc::Session::open(&mut port, Firmware::Betaflight, &progress)
            .map(|mut s| s.read_all(progress))
            .unwrap();
        eprintln!("{} ESCs", escs.len());
        for (i, esc) in escs.iter().enumerate() {
            match esc {
                Ok(e) => eprintln!(
                    "ESC {}: {:?} {:04x} {:?} {:?}",
                    e.index + 1,
                    e.file_name,
                    e.signature,
                    crate::esc::family(&e.settings),
                    crate::esc::version_text(&e.settings)
                ),
                Err(e) => eprintln!("ESC {}: {e}", i + 1),
            }
        }
        // MSP answers again after the session.
        let t = Instant::now();
        let mut fails = 0;
        while let Err(e) = poll(&mut port, 0) {
            fails += 1;
            eprintln!("[{:5.2}s] {e}", t.elapsed().as_secs_f32());
            assert!(t.elapsed() < Duration::from_secs(10), "no MSP after the session");
        }
        eprintln!(
            "MSP again after {:.2} s, {fails} failed polls",
            t.elapsed().as_secs_f32()
        );
    }

    /// Saves the settings (CLI diff all), restarts the board into DFU, reads the start of the flash and the settings
    /// sector, then starts the firmware again. Erases and writes nothing. OXIDE_DFU=read cargo test
    /// betaflight::hardware::dfu_read_only -- --ignored --nocapture
    #[test]
    #[ignore]
    fn dfu_read_only() {
        assert_eq!(std::env::var("OXIDE_DFU").as_deref(), Ok("read"), "set OXIDE_DFU=read");
        let link = open_link();
        let mut port = link.raw().unwrap();
        let board = identify(&mut port).unwrap();
        println!(
            "{} {:?}, options {:x?}",
            board.board.board, board.version, board.options
        );
        let diff = diff_and_bootloader(&mut port).unwrap();
        println!(
            "diff all: {} lines, ends {:?}",
            diff.lines().count(),
            &diff[diff.len().saturating_sub(30)..]
        );
        drop(port);
        drop(link);
        let t = Instant::now();
        let mut dev = loop {
            if let Some(d) = crate::dfu::Device::find() {
                break d.unwrap();
            }
            assert!(t.elapsed() < Duration::from_secs(20), "no DFU bootloader");
            std::thread::sleep(Duration::from_millis(200));
        };
        let transfer = dev.transfer;
        println!(
            "DFU after {:.1} s, transfer {transfer}, pages:",
            t.elapsed().as_secs_f32()
        );
        for p in &dev.pages {
            println!("  {:#010x} {:6} writable {}", p.start, p.size, p.writable);
        }
        let start = crate::dfu::read(&mut dev, transfer, 0x0800_0000, 2048).unwrap();
        let sp = u32::from_le_bytes(start[..4].try_into().unwrap());
        let reset = u32::from_le_bytes(start[4..8].try_into().unwrap());
        println!("stack {sp:#010x}, reset {reset:#010x}");
        assert_eq!(sp >> 24, 0x20, "the stack is in RAM");
        assert_eq!(reset >> 24, 0x08, "the reset vector is in the flash");
        let settings = crate::dfu::read(&mut dev, transfer, 0x0800_4000, 0x4000).unwrap();
        println!(
            "settings sector: {} bytes not 0xff",
            settings.iter().filter(|b| **b != 0xff).count()
        );
        crate::dfu::leave(&mut dev, 0x0800_0000).unwrap();
        drop(dev);
        let t = Instant::now();
        while !crate::comms::scan_ports().iter().any(|p| p.flight_controller) {
            assert!(
                t.elapsed() < Duration::from_secs(20),
                "the board did not come back on USB"
            );
            std::thread::sleep(Duration::from_millis(200));
        }
        let link = open_link();
        let t = Instant::now();
        let board = loop {
            std::thread::sleep(Duration::from_millis(500));
            if let Some(mut port) = link.raw()
                && let Ok(b) = identify(&mut port)
            {
                break b;
            }
            assert!(
                t.elapsed() < Duration::from_secs(20),
                "the firmware did not start again"
            );
        };
        println!(
            "firmware again after {:.1} s: {:?}",
            t.elapsed().as_secs_f32(),
            board.version
        );
    }

    /// Flashes the newest Stable release with the build options of the board, as the Firmware tab does: the build
    /// server, the settings backup, DFU. WRITES THE FIRMWARE. OXIDE_DFU=flash cargo test
    /// betaflight::hardware::flash_stable -- --ignored --nocapture
    #[test]
    #[ignore]
    fn flash_stable() {
        use crate::firmware::{Betaflight, Stage};
        assert_eq!(
            std::env::var("OXIDE_DFU").as_deref(),
            Ok("flash"),
            "set OXIDE_DFU=flash"
        );
        let link = open_link();
        let mut port = link.raw().unwrap();
        let board = identify(&mut port).unwrap();
        println!(
            "before: {} {:?}, options {:x?}",
            board.board.board, board.version, board.options
        );
        let firmware = Betaflight::Build {
            target: board.board.board.clone(),
            channel: crate::releases::Channel::Stable,
            keys: board.options.clone(),
        };
        let reboot: crate::firmware::Reboot = Box::new(move || diff_and_bootloader(&mut port));
        let t = Instant::now();
        let last = std::sync::Mutex::new(String::new());
        let result = crate::firmware::run_betaflight(firmware, Some(reboot), &|stage: Stage| {
            let text = match &stage {
                Stage::Programming(f) => format!("Programming {}%", (f * 10.0) as u32 * 10),
                s => format!("{s:?}"),
            };
            let mut last = last.lock().unwrap();
            if *last != text {
                println!("[{:6.1}s] {text}", t.elapsed().as_secs_f32());
                *last = text;
            }
        });
        println!("result: {result:?}");
        drop(link);
        result.unwrap();
        let t = Instant::now();
        while !crate::comms::scan_ports().iter().any(|p| p.flight_controller) {
            assert!(
                t.elapsed() < Duration::from_secs(30),
                "the board did not come back on USB"
            );
            std::thread::sleep(Duration::from_millis(200));
        }
        let link = open_link();
        let t = Instant::now();
        let board = loop {
            std::thread::sleep(Duration::from_millis(500));
            if let Some(mut port) = link.raw()
                && let Ok(b) = identify(&mut port)
            {
                break b;
            }
            assert!(
                t.elapsed() < Duration::from_secs(30),
                "the new firmware does not answer MSP"
            );
        };
        println!(
            "after: {} {:?}, api {:?}, options {:x?}",
            board.board.board, board.version, board.api, board.options
        );
    }

    /// Calibrates the accelerometer: the board must be level and still. WRITES THE CALIBRATION. OXIDE_CAL=acc cargo
    /// test betaflight::hardware::calibrate_level -- --ignored --nocapture
    #[test]
    #[ignore]
    fn calibrate_level() {
        assert_eq!(std::env::var("OXIDE_CAL").as_deref(), Ok("acc"), "set OXIDE_CAL=acc");
        let link = open_link();
        let mut port = link.raw().unwrap();
        let board = identify(&mut port).unwrap();
        let attitude = |port: &mut RawPort| {
            let samples: Vec<Sample> = (0..5).map(|r| poll(port, r * SLOW_EVERY).unwrap()).collect();
            let s = samples.last().unwrap();
            (s.attitude, s.imu.map(|i| i.acc), s.status.as_ref().map(|s| s.armed))
        };
        println!("{} {:?}", board.board.board, board.version);
        let (before, acc, armed) = attitude(&mut port);
        println!("before: attitude {before:?}, acc {acc:?} g");
        assert_eq!(armed, Some(false), "the board must be disarmed");
        let time = calibrate(&mut port, crate::calibration::Sensor::Level).unwrap();
        std::thread::sleep(time + Duration::from_millis(500));
        let (after, acc, _) = attitude(&mut port);
        println!("after: attitude {after:?}, acc {acc:?} g");
    }
}
