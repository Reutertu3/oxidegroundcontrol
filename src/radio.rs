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

use mavlink::dialects::ardupilotmega::RADIO_STATUS_DATA;

use crate::params::ParamStore;

pub const COMPONENT: u8 = 68;

/// Values of SYS_ESP32_MODE.
pub const MODE_ESPNOW_AIR: f64 = 4.0;
pub const MODE_ESPNOW_GND: f64 = 5.0;

/// A RADIO_STATUS that is older than this is not current.
pub const STATUS_TIMEOUT: Duration = Duration::from_secs(3);

pub struct Radio {
    /// The link that the unit uses. Its messages reach Oxide only there.
    pub link: u32,
    pub params: ParamStore,
    pub last_seen: Instant,
    /// A HEARTBEAT came: the settings were asked for.
    pub heartbeat: bool,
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

/// The scale of the signal values in RADIO_STATUS.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Scale {
    /// DroneBridge with RADIO_RSSI_DBM on: the byte is a signed dBm value.
    Dbm,
    /// DroneBridge with RADIO_RSSI_DBM off: 0 to 100 %.
    Percent,
    /// SiK radios: dBm = value / 1.9 - 127.
    Sik,
}

impl Scale {
    /// The value in dBm, or in % for `Percent`.
    pub fn value(self, raw: u8) -> f32 {
        match self {
            Scale::Dbm => f32::from(raw as i8),
            Scale::Percent => f32::from(raw),
            Scale::Sik => f32::from(raw) / 1.9 - 127.0,
        }
    }

    pub fn unit(self) -> &'static str {
        if self == Scale::Percent { "%" } else { "dBm" }
    }

    /// Signal minus noise in dB. There is no noise value in the percent scale.
    pub fn snr(self, signal: u8, noise: u8) -> Option<f32> {
        (self != Scale::Percent && noise != 0).then(|| self.value(signal) - self.value(noise))
    }
}

/// Signal quality from the signal to noise ratio (dB), or from the signal in percent.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Quality {
    Good,
    Weak,
    Bad,
}

impl Quality {
    pub fn of_snr(db: f32) -> Quality {
        match db {
            d if d >= 20.0 => Quality::Good,
            d if d >= 10.0 => Quality::Weak,
            _ => Quality::Bad,
        }
    }

    pub fn of_percent(pct: f32) -> Quality {
        match pct {
            p if p >= 50.0 => Quality::Good,
            p if p >= 25.0 => Quality::Weak,
            _ => Quality::Bad,
        }
    }

    pub fn of_loss(pct: f32) -> Quality {
        match pct {
            p if p <= 2.0 => Quality::Good,
            p if p <= 10.0 => Quality::Weak,
            _ => Quality::Bad,
        }
    }
}

impl Radio {
    pub fn new(link: u32, now: Instant) -> Radio {
        Radio {
            link,
            params: ParamStore::new(true, true),
            last_seen: now,
            heartbeat: false,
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

    pub fn scale(&self) -> Scale {
        // A SiK radio sends no HEARTBEAT. DroneBridge sends dBm until its settings tell otherwise.
        match self.params.params.get("RADIO_RSSI_DBM") {
            _ if !self.heartbeat => Scale::Sik,
            Some(p) if p.value == 0.0 => Scale::Percent,
            _ => Scale::Dbm,
        }
    }

    /// The quality of the signal that this unit receives.
    pub fn quality(&self, st: &RADIO_STATUS_DATA) -> Quality {
        let scale = self.scale();
        match scale.snr(st.rssi, st.noise) {
            Some(db) => Quality::of_snr(db),
            None if scale == Scale::Percent => Quality::of_percent(scale.value(st.rssi)),
            None => Quality::Good,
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
        assert_eq!(Scale::Dbm.value(221), -35.0);
        assert_eq!(Scale::Dbm.snr(221, 159), Some(62.0));
        assert_eq!(Scale::Percent.value(100), 100.0);
        assert_eq!(Scale::Percent.snr(100, 50), None);
        assert!((Scale::Sik.value(190) - -27.0).abs() < 0.01);
        assert_eq!(Scale::Sik.snr(190, 0), None, "no noise value");
        assert_eq!(Quality::of_snr(62.0), Quality::Good);
        assert_eq!(Quality::of_snr(15.0), Quality::Weak);
        assert_eq!(Quality::of_loss(12.0), Quality::Bad);
    }

    #[test]
    fn radio_status_gives_one_sample_each_second() {
        let t0 = Instant::now();
        let mut r = Radio::new(1, t0);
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
        assert_eq!(r.scale(), Scale::Sik, "no HEARTBEAT: a SiK radio");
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
        let mut r = Radio::new(1, now);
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
        let mut r = Radio::new(1, now);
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
