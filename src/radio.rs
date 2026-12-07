//! DroneBridge for ESP32: the settings of a ground or air unit through the MAVLink parameter protocol.
//!
//! A DroneBridge unit is the MAVLink component 68 (telemetry radio) with a HEARTBEAT that has no autopilot. The ground
//! unit uses the system ID of the ground station, the air unit the system ID of the vehicle. It packs the values
//! byte-wise into the float field and leaves the other bytes as they are, so only the bytes of the type count. It
//! saves a written value at once and uses most values only after a restart. Text settings (Wi-Fi name, password, IP
//! addresses, ESP-NOW key) are not in the parameter protocol. The names, ranges and values follow
//! `main/db_parameters.c` of DroneBridge/ESP32.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{AUTOPILOT_VERSION_DATA, RADIO_STATUS_DATA};

use crate::params::ParamStore;

pub const COMPONENT: u8 = 68;

/// Values of SYS_ESP32_MODE.
pub const MODE_ESPNOW_AIR: f64 = 4.0;
pub const MODE_ESPNOW_GND: f64 = 5.0;

/// SiK radios send their RADIO_STATUS with this system ID ('3').
pub const SIK_SYSTEM: u8 = 51;
/// A DroneBridge unit is asked this many times for its version, one time each HEARTBEAT.
pub const VERSION_ASKS: u8 = 5;

/// A RADIO_STATUS that is older than this is not current.
pub const STATUS_TIMEOUT: Duration = Duration::from_secs(3);

pub struct Radio {
    pub system: u8,
    /// The link that the unit uses. Its messages reach Oxide only there.
    pub link: u32,
    pub params: ParamStore,
    pub last_seen: Instant,
    /// A HEARTBEAT came: the settings were asked for.
    pub heartbeat: bool,
    /// The firmware version from AUTOPILOT_VERSION (DroneBridge 2.2 and later), and the number of requests sent.
    pub version: Option<Version>,
    pub version_asks: u8,
    /// The last RADIO_STATUS of the unit, with its time.
    pub status: Option<(Instant, RADIO_STATUS_DATA)>,
    /// At most one sample each second, the newest last.
    pub history: VecDeque<Sample>,
}

/// One RADIO_STATUS. The signal values are raw: their scale is in `Radio::scale`.
#[derive(Clone, Copy, Debug)]
pub struct Sample {
    pub at: Instant,
    pub rssi: u8,
    pub remrssi: u8,
    pub noise: u8,
    /// Receive errors per second since the last sample.
    pub errors: f32,
}

/// The scale of the signal values in RADIO_STATUS. Each radio fills the fields in its own way.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Scale {
    /// DroneBridge with RADIO_RSSI_DBM on: each byte is a signed dBm value.
    Dbm,
    /// DroneBridge with RADIO_RSSI_DBM off: 0 to 100 %, no noise.
    Percent,
    /// SiK radios: dBm = value / 1.9 - 127.
    Sik,
    /// The ExpressLRS receiver in MAVLink mode (`SerialMavlink.cpp`): `rssi` is the uplink link quality × 2.55,
    /// `remrssi` the uplink RSSI in -dBm, `noise` the uplink SNR in dB (signed). No remote noise.
    Elrs,
}

impl Scale {
    /// The `rssi` field: dBm, or % for `Percent` and `Elrs` (link quality).
    pub fn signal(self, raw: u8) -> f32 {
        match self {
            Scale::Dbm => f32::from(raw as i8),
            Scale::Percent => f32::from(raw),
            Scale::Sik => f32::from(raw) / 1.9 - 127.0,
            Scale::Elrs => f32::from(raw) / 2.55,
        }
    }

    /// The `remrssi` field.
    pub fn remote(self, raw: u8) -> f32 {
        match self {
            Scale::Elrs => -f32::from(raw),
            _ => self.signal(raw),
        }
    }

    /// The `noise` or `remnoise` field in dBm, when the radio sends one.
    pub fn noise(self, raw: u8) -> Option<f32> {
        match self {
            Scale::Percent | Scale::Elrs => None,
            _ if raw == 0 => None,
            _ => Some(self.signal(raw)),
        }
    }

    pub fn signal_unit(self) -> &'static str {
        match self {
            Scale::Percent | Scale::Elrs => "%",
            _ => "dBm",
        }
    }

    pub fn remote_unit(self) -> &'static str {
        if self == Scale::Percent { "%" } else { "dBm" }
    }

    /// The names of the `rssi` and `remrssi` values.
    pub fn names(self) -> (&'static str, &'static str) {
        match self {
            Scale::Elrs => ("Link quality", "Uplink RSSI"),
            _ => ("Signal", "Remote signal"),
        }
    }

    /// The quality limits of the `rssi` value. ESP32 Wi-Fi and ESP-NOW: the noise floor is near -97 dBm, so the
    /// limits are 20 and 10 dB above it. SiK: sensitivity near -117 dBm. ExpressLRS: link quality.
    pub fn signal_band(self) -> Band {
        match self {
            Scale::Dbm => Band {
                min: -100.0,
                weak: -87.0,
                good: -77.0,
                max: -30.0,
                unit: "dBm",
            },
            Scale::Sik => Band {
                min: -120.0,
                weak: -105.0,
                good: -95.0,
                max: -40.0,
                unit: "dBm",
            },
            Scale::Percent => Band {
                min: 0.0,
                weak: 25.0,
                good: 50.0,
                max: 100.0,
                unit: "%",
            },
            Scale::Elrs => Band {
                min: 0.0,
                weak: 50.0,
                good: 70.0,
                max: 100.0,
                unit: "%",
            },
        }
    }

    /// The quality limits of the `remrssi` value. ExpressLRS: the RSSI that the sensitivity of the fast packet rates
    /// (about -100 dBm) still receives.
    pub fn remote_band(self) -> Band {
        match self {
            Scale::Elrs => Band {
                min: -120.0,
                weak: -100.0,
                good: -90.0,
                max: -40.0,
                unit: "dBm",
            },
            _ => self.signal_band(),
        }
    }

    /// The quality limits of the SNR. The SNR of ExpressLRS depends on the packet rate: its link quality tells the
    /// state.
    pub fn snr_band(self) -> Option<Band> {
        (self != Scale::Elrs).then_some(SNR_BAND)
    }

    /// Signal to noise ratio in dB at this unit.
    pub fn snr(self, st: &RADIO_STATUS_DATA) -> Option<f32> {
        match self {
            Scale::Elrs => Some(f32::from(st.noise as i8)),
            _ => self.noise(st.noise).map(|n| self.signal(st.rssi) - n),
        }
    }

    /// Signal to noise ratio in dB at the other unit.
    pub fn remote_snr(self, st: &RADIO_STATUS_DATA) -> Option<f32> {
        self.noise(st.remnoise).map(|n| self.remote(st.remrssi) - n)
    }
}

/// A firmware version from AUTOPILOT_VERSION: `flight_sw_version` holds major, minor, patch and the
/// FIRMWARE_VERSION_TYPE; DroneBridge puts its build number in `middleware_sw_version`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Version {
    pub major: u8,
    pub minor: u8,
    pub patch: u8,
    pub kind: u8,
    pub build: u32,
}

impl Version {
    pub fn of(a: &AUTOPILOT_VERSION_DATA) -> Version {
        let [major, minor, patch, kind] = a.flight_sw_version.to_be_bytes();
        Version {
            major,
            minor,
            patch,
            kind,
            build: a.middleware_sw_version,
        }
    }
}

impl std::fmt::Display for Version {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        write!(f, "{}.{}.{}", self.major, self.minor, self.patch)?;
        match self.kind {
            0..64 => write!(f, " dev"),
            64..128 => write!(f, " alpha"),
            128..192 => write!(f, " beta"),
            192..255 => write!(f, " RC"),
            255 => Ok(()),
        }
    }
}

/// The quality limits of a value (higher is better): bad below `weak`, weak below `good`. `min` and `max` are the ends
/// of its ribbon. The limits are rules of thumb for the receiver sensitivity of each radio.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Band {
    pub min: f32,
    pub weak: f32,
    pub good: f32,
    pub max: f32,
    pub unit: &'static str,
}

impl Band {
    pub fn quality(&self, v: f32) -> Quality {
        match v {
            v if v >= self.good => Quality::Good,
            v if v >= self.weak => Quality::Weak,
            _ => Quality::Bad,
        }
    }

    /// The limits in words, for the tooltip of the ribbon.
    pub fn text(&self) -> String {
        let u = self.unit;
        format!(
            "Good: {} {u} or more. Weak: {} to {} {u}. Bad: below {} {u}.",
            self.good, self.weak, self.good, self.weak
        )
    }
}

/// Signal minus noise: below 10 dB, packets get lost.
pub const SNR_BAND: Band = Band {
    min: 0.0,
    weak: 10.0,
    good: 20.0,
    max: 40.0,
    unit: "dB",
};

/// Signal quality from the signal to noise ratio (dB), or from the signal in percent.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Quality {
    Good,
    Weak,
    Bad,
}

impl Quality {
    pub fn of_loss(pct: f32) -> Quality {
        match pct {
            p if p <= 2.0 => Quality::Good,
            p if p <= 10.0 => Quality::Weak,
            _ => Quality::Bad,
        }
    }
}

impl Radio {
    pub fn new(system: u8, link: u32, now: Instant) -> Radio {
        Radio {
            system,
            link,
            params: ParamStore::new(true, true),
            last_seen: now,
            heartbeat: false,
            version: None,
            version_asks: 0,
            status: None,
            history: VecDeque::new(),
        }
    }

    /// Keeps a RADIO_STATUS of the unit.
    pub fn on_status(&mut self, st: &RADIO_STATUS_DATA, now: Instant) {
        if let Some((then, last)) = &self.status
            && now - *then >= Duration::from_millis(900)
        {
            let errors = f32::from(st.rxerrors.wrapping_sub(last.rxerrors)) / (now - *then).as_secs_f32();
            if self.history.len() == crate::comms::HISTORY {
                self.history.pop_front();
            }
            self.history.push_back(Sample {
                at: now,
                rssi: st.rssi,
                remrssi: st.remrssi,
                noise: st.noise,
                errors,
            });
        } else if self.status.is_some() {
            // Faster than one each second: the sample waits for the next status.
            return;
        }
        self.status = Some((now, st.clone()));
    }

    /// The last RADIO_STATUS, while it is current.
    pub fn current(&self, now: Instant) -> Option<&RADIO_STATUS_DATA> {
        self.status
            .as_ref()
            .filter(|(at, _)| now - *at < STATUS_TIMEOUT)
            .map(|(_, st)| st)
    }

    /// DroneBridge sends a HEARTBEAT, and dBm until its settings tell otherwise. SiK radios and the ExpressLRS
    /// receiver send only RADIO_STATUS; SiK radios use their own system ID.
    pub fn scale(&self) -> Scale {
        match self.params.params.get("RADIO_RSSI_DBM") {
            _ if !self.heartbeat && self.system == SIK_SYSTEM => Scale::Sik,
            _ if !self.heartbeat => Scale::Elrs,
            Some(p) if p.value == 0.0 => Scale::Percent,
            _ => Scale::Dbm,
        }
    }

    /// The name of the unit: its role, with its firmware version when it is known.
    pub fn name(&self) -> String {
        let role = role(self.mode());
        match (self.version, self.scale()) {
            (Some(v), _) => format!("{role}, DroneBridge {v}"),
            (None, Scale::Sik) => "SiK radio".into(),
            (None, Scale::Elrs) => "ExpressLRS receiver".into(),
            _ => role.into(),
        }
    }

    /// True when the unit answered the parameter protocol as DroneBridge does.
    pub fn is_dronebridge(&self) -> bool {
        self.params.params.contains_key("SYS_ESP32_MODE")
    }

    pub fn mode(&self) -> Option<f64> {
        self.params.params.get("SYS_ESP32_MODE").map(|p| p.value)
    }
}

#[derive(Clone, Copy, Debug)]
pub enum Kind {
    Switch,
    Choice(&'static [(f64, &'static str)]),
    Number { min: f64, max: f64, unit: &'static str },
}

pub struct Setting {
    pub name: &'static str,
    pub label: &'static str,
    pub kind: Kind,
    pub help: &'static str,
    /// A wrong value stops the link to the unit. Oxide asks before it writes it.
    pub cuts_link: bool,
}

impl Setting {
    pub fn text(&self, v: f64) -> String {
        match self.kind {
            Kind::Switch => (if v == 0.0 { "Off" } else { "On" }).into(),
            Kind::Choice(options) => options
                .iter()
                .find(|(raw, _)| *raw == v)
                .map_or(format!("{v}"), |(_, o)| o.to_string()),
            Kind::Number { unit: "", .. } => format!("{v}"),
            Kind::Number { unit, .. } => format!("{v} {unit}"),
        }
    }

    pub fn valid(&self, v: f64) -> bool {
        v.fract() == 0.0
            && match self.kind {
                Kind::Switch => v == 0.0 || v == 1.0,
                Kind::Choice(options) => options.iter().any(|(raw, _)| *raw == v),
                Kind::Number { min, max, .. } => (min..=max).contains(&v),
            }
    }
}

/// The GPIO range of the largest ESP32 (S3). DroneBridge refuses a pin that the chip of the unit does not have.
const GPIO: Kind = Kind::Number {
    min: 0.0,
    max: 48.0,
    unit: "",
};

pub const GROUPS: &[(&str, &[Setting])] = &[
    (
        "Radio",
        &[
            Setting {
                name: "SYS_ESP32_MODE",
                label: "Mode",
                kind: Kind::Choice(&[
                    (1.0, "Wi-Fi access point"),
                    (2.0, "Wi-Fi client"),
                    (3.0, "Wi-Fi access point, long range"),
                    (4.0, "ESP-NOW air"),
                    (5.0, "ESP-NOW ground"),
                ]),
                help: "The role of the unit. ESP-NOW air goes on the vehicle and ESP-NOW ground at the ground \
                       station: the two units find each other without a Wi-Fi network, with the longest range. The \
                       Wi-Fi modes connect the ground station by Wi-Fi (UDP or TCP). After a change of the air unit, \
                       Oxide cannot reach it until the ground side uses the matching mode.",
                cuts_link: true,
            },
            Setting {
                name: "WIFI_AP_CHANNEL",
                label: "Wi-Fi channel",
                kind: Kind::Number {
                    min: 1.0,
                    max: 13.0,
                    unit: "",
                },
                help: "The Wi-Fi channel of the access point and of ESP-NOW. Both units of an ESP-NOW link must use \
                       the same channel. Select a channel with few other networks.",
                cuts_link: true,
            },
            Setting {
                name: "WIFI_EN_GN",
                label: "Wi-Fi 802.11g/n",
                kind: Kind::Switch,
                help: "Off: the Wi-Fi client mode uses only 802.11b, which has the longest range. On: it also uses \
                       802.11g, n and ax, with higher data rates. Turn it on only if the Wi-Fi network does not \
                       accept 802.11b.",
                cuts_link: false,
            },
            Setting {
                name: "RADIO_EN_EXT_ANT",
                label: "External antenna",
                kind: Kind::Switch,
                help: "Uses the antenna connector on boards with an RF switch, for example the DroneBridge ESP32-C6 \
                       boards. Turn it on only if an antenna is connected there, else the range is very short. Other \
                       boards ignore it.",
                cuts_link: true,
            },
            Setting {
                name: "RADIO_DIS_ON_ARM",
                label: "Radio off when armed",
                kind: Kind::Switch,
                help: "The unit turns its radio off when the autopilot reports armed, for example to prevent \
                       interference with the RC link. Then there is no telemetry in flight. Keep it off for a \
                       telemetry link.",
                cuts_link: false,
            },
            Setting {
                name: "RADIO_RSSI_DBM",
                label: "Signal strength in dBm",
                kind: Kind::Switch,
                help: "The format of the signal strength in RADIO_STATUS. On: in dBm, as QGroundControl expects. \
                       Off: 0 to 100, as Mission Planner expects.",
                cuts_link: false,
            },
            Setting {
                name: "WIFI_UDP_CPORT",
                label: "UDP client port",
                kind: Kind::Number {
                    min: 0.0,
                    max: 65535.0,
                    unit: "",
                },
                help: "In the Wi-Fi modes, the unit also sends to this UDP port of the client IP address (set in the \
                       web interface). 0 turns it off.",
                cuts_link: false,
            },
        ],
    ),
    (
        "Serial port",
        &[
            Setting {
                name: "SERIAL_TEL_PROTO",
                label: "Protocol",
                kind: Kind::Choice(&[(1.0, "MSP and LTM"), (4.0, "MAVLink"), (5.0, "Transparent")]),
                help: "MAVLink: the unit reads the MAVLink frames, sends whole frames over the air, and has its own \
                       heartbeat, signal reports and these settings. Transparent: it sends the bytes as they come; \
                       Oxide can then not reach the settings. MSP and LTM: for Betaflight and iNav telemetry.",
                cuts_link: true,
            },
            Setting {
                name: "SERIAL_BAUD",
                label: "Baud rate",
                kind: Kind::Number {
                    min: 1200.0,
                    max: 5_000_000.0,
                    unit: "",
                },
                help: "The baud rate of the UART. It must be the same as the serial port of the flight controller \
                       (ArduPilot: SERIALn_BAUD) or of the ground station. 115200 suits most links.",
                cuts_link: true,
            },
            Setting {
                name: "SERIAL_TX_PIN",
                label: "TX pin",
                kind: GPIO,
                help: "The GPIO that sends to the RX of the flight controller or the ground station. A wrong pin \
                       stops the serial link of the unit.",
                cuts_link: true,
            },
            Setting {
                name: "SERIAL_RX_PIN",
                label: "RX pin",
                kind: GPIO,
                help: "The GPIO that receives from the TX of the flight controller or the ground station. A wrong pin \
                       stops the serial link of the unit.",
                cuts_link: true,
            },
            Setting {
                name: "SERIAL_RTS_PIN",
                label: "RTS pin",
                kind: GPIO,
                help: "The GPIO for RTS flow control, connected to CTS of the other device. The same pin for RTS \
                       and CTS turns flow control off. A wrong pin stops the serial link of the unit.",
                cuts_link: true,
            },
            Setting {
                name: "SERIAL_CTS_PIN",
                label: "CTS pin",
                kind: GPIO,
                help: "The GPIO for CTS flow control, connected to RTS of the other device. The same pin for RTS \
                       and CTS turns flow control off. A wrong pin stops the serial link of the unit.",
                cuts_link: true,
            },
            Setting {
                name: "SERIAL_RTS_THRES",
                label: "RTS threshold",
                kind: Kind::Number {
                    min: 0.0,
                    max: 127.0,
                    unit: "bytes",
                },
                help: "With flow control: the fill level of the receive buffer at which the unit tells the other \
                       device to wait. Keep the default unless bytes are lost.",
                cuts_link: false,
            },
            Setting {
                name: "SERIAL_PACK_SIZE",
                label: "Packet size",
                kind: Kind::Number {
                    min: 16.0,
                    max: 1023.0,
                    unit: "bytes",
                },
                help: "The unit collects up to this number of bytes before it sends a radio packet. Larger packets \
                       use the radio better, smaller packets give less delay. An ESP-NOW frame holds at most 250 \
                       bytes, so larger values do not help in the ESP-NOW modes.",
                cuts_link: false,
            },
            Setting {
                name: "SERIAL_T_OUT_MS",
                label: "Read timeout",
                kind: Kind::Number {
                    min: 1.0,
                    max: 65535.0,
                    unit: "ms",
                },
                help: "The unit sends the collected bytes after this time without new serial data, also when the \
                       packet is not full. Lower values give less delay, higher values fewer and fuller packets.",
                cuts_link: false,
            },
            Setting {
                name: "SERIAL_LTM_PACK",
                label: "LTM frames per packet",
                kind: Kind::Number {
                    min: 1.0,
                    max: 5.0,
                    unit: "",
                },
                help: "With the MSP and LTM protocol: the number of LTM frames in one radio packet.",
                cuts_link: false,
            },
            Setting {
                name: "ESPNOW_AIR2AIR",
                label: "Air to air",
                kind: Kind::Switch,
                help: "ESP-NOW air units also give the MAVLink of other air units to their flight controller, for \
                       example for a swarm. Newer DroneBridge versions only.",
                cuts_link: false,
            },
        ],
    ),
];

pub fn setting(name: &str) -> Option<&'static Setting> {
    GROUPS.iter().flat_map(|(_, s)| s.iter()).find(|s| s.name == name)
}

/// The text of the role of a unit, from its mode.
pub fn role(mode: Option<f64>) -> &'static str {
    match mode {
        Some(MODE_ESPNOW_AIR) => "Air unit",
        Some(MODE_ESPNOW_GND) => "Ground unit",
        Some(_) => "Wi-Fi unit",
        None => "Telemetry radio",
    }
}

#[cfg(test)]
mod tests {
    use mavlink::dialects::ardupilotmega::{self as apm, MavParamType};

    use super::*;

    #[test]
    fn signal_scales() {
        // The air unit in dBm mode: 221 is -35 dBm, 159 is -97 dBm.
        let st = |rssi, remrssi, noise, remnoise| RADIO_STATUS_DATA {
            rssi,
            remrssi,
            noise,
            remnoise,
            ..Default::default()
        };
        // The air unit in dBm mode: 221 is -35 dBm, 159 is -97 dBm.
        assert_eq!(Scale::Dbm.signal(221), -35.0);
        assert_eq!(Scale::Dbm.snr(&st(221, 220, 159, 160)), Some(62.0));
        assert_eq!(Scale::Dbm.remote_snr(&st(221, 220, 159, 160)), Some(60.0));
        assert_eq!(Scale::Percent.signal(100), 100.0);
        assert_eq!(Scale::Percent.snr(&st(100, 100, 50, 50)), None);
        assert!((Scale::Sik.signal(190) - -27.0).abs() < 0.01);
        assert_eq!(Scale::Sik.snr(&st(190, 190, 0, 0)), None, "no noise value");
        // ExpressLRS: link quality 80 % (204), uplink RSSI -62 dBm, SNR -3 dB (253).
        let elrs = st(204, 62, 253, 0);
        assert_eq!(Scale::Elrs.signal(elrs.rssi), 80.0);
        assert_eq!(Scale::Elrs.remote(elrs.remrssi), -62.0);
        assert_eq!(Scale::Elrs.snr(&elrs), Some(-3.0));
        assert_eq!(Scale::Elrs.remote_snr(&elrs), None);
        assert_eq!(SNR_BAND.quality(62.0), Quality::Good);
        assert_eq!(SNR_BAND.quality(15.0), Quality::Weak);
        assert_eq!(SNR_BAND.quality(10.0), Quality::Weak, "the limit is in the better band");
        assert_eq!(SNR_BAND.quality(9.9), Quality::Bad);
        assert_eq!(Quality::of_loss(12.0), Quality::Bad);
        // -35 dBm at an ESP32 is good; ExpressLRS at 60 % link quality is weak.
        assert_eq!(Scale::Dbm.signal_band().quality(-35.0), Quality::Good);
        assert_eq!(Scale::Elrs.signal_band().quality(60.0), Quality::Weak);
        assert_eq!(Scale::Elrs.snr_band(), None);
        for scale in [Scale::Dbm, Scale::Percent, Scale::Sik, Scale::Elrs] {
            for b in [scale.signal_band(), scale.remote_band()] {
                assert!(b.min < b.weak && b.weak < b.good && b.good < b.max, "{scale:?} {b:?}");
            }
        }
        assert_eq!(
            SNR_BAND.text(),
            "Good: 20 dB or more. Weak: 10 to 20 dB. Bad: below 10 dB."
        );
    }

    #[test]
    fn version_from_autopilot_version() {
        // DroneBridge 2.2.0: major, minor, patch, FIRMWARE_VERSION_TYPE_OFFICIAL; build 18.
        let a = AUTOPILOT_VERSION_DATA {
            flight_sw_version: 0x0202_00FF,
            middleware_sw_version: 18,
            ..Default::default()
        };
        let v = Version::of(&a);
        assert_eq!((v.major, v.minor, v.patch, v.build), (2, 2, 0, 18));
        assert_eq!(v.to_string(), "2.2.0");
        let beta = Version::of(&AUTOPILOT_VERSION_DATA {
            flight_sw_version: 0x0203_0080,
            ..Default::default()
        });
        assert_eq!(beta.to_string(), "2.3.0 beta");
    }

    #[test]
    fn radio_status_gives_one_sample_each_second() {
        let t0 = Instant::now();
        let mut r = Radio::new(SIK_SYSTEM, 1, t0);
        let st = |rxerrors| RADIO_STATUS_DATA {
            rssi: 221,
            noise: 159,
            rxerrors,
            ..Default::default()
        };
        r.on_status(&st(65530), t0);
        assert!(r.history.is_empty());
        r.on_status(&st(65531), t0 + Duration::from_millis(300));
        assert!(r.history.is_empty(), "faster than one each second");
        // The counter wraps at 65535.
        r.on_status(&st(4), t0 + Duration::from_secs(2));
        assert_eq!(r.history.len(), 1);
        assert_eq!(r.history[0].errors, 5.0);
        assert!(r.current(t0 + Duration::from_secs(4)).is_some());
        assert!(r.current(t0 + Duration::from_secs(6)).is_none());
        assert_eq!(r.scale(), Scale::Sik, "no HEARTBEAT, system 51: a SiK radio");
        r.system = 255;
        assert_eq!(
            r.scale(),
            Scale::Elrs,
            "no HEARTBEAT, other system: the ExpressLRS receiver"
        );
        r.heartbeat = true;
        assert_eq!(r.scale(), Scale::Dbm, "DroneBridge before its settings are read");
    }

    /// A PARAM_VALUE as the ground unit sent it: the type bytes, and old bytes of the union above them.
    fn value(name: &str, bits: u32, ptype: MavParamType, index: u16) -> apm::PARAM_VALUE_DATA {
        apm::PARAM_VALUE_DATA {
            param_value: f32::from_bits(bits),
            param_count: 17,
            param_index: index,
            param_id: name.into(),
            param_type: ptype,
        }
    }

    #[test]
    fn reads_the_values_of_a_real_ground_unit() {
        let now = Instant::now();
        let mut r = Radio::new(255, 1, now);
        use MavParamType::*;
        for (i, (name, bits, t)) in [
            ("SYS_ESP32_MODE", 0x0000_0005, MAV_PARAM_TYPE_UINT8),
            ("SERIAL_BAUD", 0x0000_e100, MAV_PARAM_TYPE_INT32),
            ("SERIAL_TX_PIN", 0x0000_e115, MAV_PARAM_TYPE_UINT8),
            ("SERIAL_PACK_SIZE", 0x0000_00d7, MAV_PARAM_TYPE_UINT16),
        ]
        .into_iter()
        .enumerate()
        {
            r.params.handle(&value(name, bits, t, i as u16), now);
        }
        let get = |n: &str| r.params.params[n].value;
        assert!(r.is_dronebridge());
        assert_eq!(role(r.mode()), "Ground unit");
        assert_eq!(get("SERIAL_BAUD"), 57600.0);
        assert_eq!(
            get("SERIAL_TX_PIN"),
            21.0,
            "the old 0xe1 byte above the u8 does not count"
        );
        assert_eq!(get("SERIAL_PACK_SIZE"), 215.0);
    }

    #[test]
    fn writes_are_byte_wise() {
        let now = Instant::now();
        let mut r = Radio::new(255, 1, now);
        r.params
            .handle(&value("SERIAL_BAUD", 57600, MavParamType::MAV_PARAM_TYPE_INT32, 4), now);
        let target = crate::vehicle::Target {
            system: 255,
            component: COMPONENT,
        };
        let Some(apm::MavMessage::PARAM_SET(set)) = r.params.set(target, "SERIAL_BAUD", 115200.0, now) else {
            panic!("no PARAM_SET");
        };
        assert_eq!(set.param_value.to_bits(), 115200);
        assert_eq!((set.target_system, set.target_component), (255, 68));
    }

    #[test]
    fn every_setting_has_a_valid_definition() {
        for (_, settings) in GROUPS {
            for s in *settings {
                assert!(
                    s.help.len() > 40 && s.help.ends_with('.') && !s.help.contains("  "),
                    "{}",
                    s.name
                );
                assert!(s.name.len() <= 16, "{}: MAVLink names have 16 characters", s.name);
            }
        }
        let mode = setting("SYS_ESP32_MODE").unwrap();
        assert!(mode.valid(5.0) && !mode.valid(0.0) && !mode.valid(4.5));
        assert_eq!(mode.text(5.0), "ESP-NOW ground");
        assert!(!setting("SERIAL_PACK_SIZE").unwrap().valid(2000.0));
    }
}
