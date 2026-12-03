//! Firmware from the PX4 and ArduPilot release servers, found by the board ID that the bootloader reports.

use std::io::Read;

use serde::Deserialize;

const PX4_URL: &str = "https://px4-travis.s3.amazonaws.com/Firmware";
const ARDUPILOT_MANIFEST: &str = "https://firmware.ardupilot.org/manifest.json.gz";
const TIMEOUT: std::time::Duration = std::time::Duration::from_secs(60);

/// PX4 build name of each board ID, from QGroundControl (PX4 Bootloader `board_types.txt`).
const PX4_BOARDS: &[(u32, &str)] = &[
    (9, "px4_fmu-v2_default"),
    (255, "px4_fmu-v3_default"),
    (11, "px4_fmu-v4_default"),
    (13, "px4_fmu-v4pro_default"),
    (20, "uvify_core_default"),
    (50, "px4_fmu-v5_default"),
    (51, "px4_fmu-v5x_default"),
    (52, "px4_fmu-v6_default"),
    (53, "px4_fmu-v6x_default"),
    (54, "px4_fmu-v6u_default"),
    (56, "px4_fmu-v6c_default"),
    (57, "ark_fmu-v6x_default"),
    (59, "ark_fpv_default"),
    (35, "px4_fmu-v6xrt_default"),
    (55, "sky-drones_smartap-airlink_default"),
    (88, "airmind_mindpx-v2_default"),
    (12, "bitcraze_crazyflie_default"),
    (14, "bitcraze_crazyflie21_default"),
    (42, "omnibus_f4sd_default"),
    (33, "mro_x21_default"),
    (65, "intel_aerofc-v1_default"),
    (123, "holybro_kakutef7_default"),
    (41775, "modalai_fc-v1_default"),
    (41776, "modalai_fc-v2_default"),
    (78, "holybro_pix32v5_default"),
    (79, "holybro_can-gps-v1_default"),
    (28, "nxp_fmuk66-v3_default"),
    (30, "nxp_fmuk66-e_default"),
    (31, "nxp_fmurt1062-v1_default"),
    (37, "nxp_mr-tropic_default"),
    (85, "freefly_can-rtk-gps_default"),
    (120, "cubepilot_cubeyellow_default"),
    (136, "mro_x21-777_default"),
    (139, "holybro_durandal-v1_default"),
    (140, "cubepilot_cubeorange_default"),
    (1063, "cubepilot_cubeorangeplus_default"),
    (141, "mro_ctrl-zero-f7_default"),
    (142, "mro_ctrl-zero-f7-oem_default"),
    (212, "thepeach_k1_default"),
    (213, "thepeach_r1_default"),
    (1009, "cuav_nora_default"),
    (1010, "cuav_x7pro_default"),
    (1017, "mro_pixracerpro_default"),
    (1022, "mro_ctrl-zero-classic_default"),
    (1023, "mro_ctrl-zero-h7_default"),
    (1024, "mro_ctrl-zero-h7-oem_default"),
    (1048, "holybro_kakuteh7_default"),
    (1053, "holybro_kakuteh7v2_default"),
    (1054, "holybro_kakuteh7mini_default"),
    (1058, "holybro_kakuteh7mini_default"),
    (1105, "holybro_kakuteh7-wing_default"),
    (1110, "jfb_jfb110_default"),
    (1200, "jfb_jfb200_default"),
    (1209, "gearup_airbrainh743_default"),
    (1218, "amovlab_flycore_default"),
    (1198, "aedrox_aedroxh7_default"),
    (1123, "siyi_n7_default"),
    (1124, "3dr_ctrl-zero-h7-oem-revg_default"),
    (1949, "agam_fmu-v6xrt_default"),
    (5600, "zeroone_x6_default"),
    (6110, "svehicle_e2_default"),
    (7000, "cuav_7-nano_default"),
    (7001, "cuav_fmu-v6x_default"),
    (7002, "cuav_x25-evo_default"),
    (7003, "cuav_x25-super_default"),
    (7004, "cuav_x25-mega_default"),
    (7120, "accton-godwit_ga1_default"),
];

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Channel {
    Stable,
    Beta,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Vehicle {
    Copter,
    Heli,
    Plane,
    Rover,
    Sub,
}

impl Vehicle {
    pub const ALL: [Self; 5] = [Self::Copter, Self::Heli, Self::Plane, Self::Rover, Self::Sub];

    pub fn name(self) -> &'static str {
        match self {
            Self::Copter => "Copter",
            Self::Heli => "Helicopter",
            Self::Plane => "Plane",
            Self::Rover => "Rover",
            Self::Sub => "Sub",
        }
    }

    fn mav_type(self) -> &'static str {
        match self {
            Self::Copter => "Copter",
            Self::Heli => "HELICOPTER",
            Self::Plane => "FIXED_WING",
            Self::Rover => "GROUND_ROVER",
            Self::Sub => "SUBMARINE",
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Stack {
    Px4,
    ArduPilot(Vehicle),
}

/// One firmware that fits the board.
#[derive(Clone, PartialEq, Debug)]
pub struct Candidate {
    pub name: String,
    pub version: String,
    pub url: String,
}

#[derive(Deserialize)]
struct Manifest {
    firmware: Vec<Entry>,
}

#[derive(Deserialize)]
struct Entry {
    board_id: Option<u32>,
    #[serde(rename = "mav-type", default)]
    mav_type: String,
    #[serde(rename = "mav-firmware-version-type", default)]
    release: String,
    #[serde(rename = "mav-firmware-version", default)]
    version: String,
    #[serde(default)]
    format: String,
    #[serde(default)]
    platform: String,
    #[serde(default)]
    url: String,
}

pub fn px4_candidate(board_id: u32, channel: Channel) -> Option<Candidate> {
    let (_, name) = PX4_BOARDS.iter().find(|(id, _)| *id == board_id)?;
    let dir = match channel {
        Channel::Stable => "stable",
        Channel::Beta => "beta",
    };
    Some(Candidate {
        name: name.to_string(),
        version: dir.into(),
        url: format!("{PX4_URL}/{dir}/{name}.px4"),
    })
}

/// The ArduPilot manifest, downloaded once per flash. Only the fields that select a firmware are kept.
pub struct ArduPilotManifest(Vec<Entry>);

impl ArduPilotManifest {
    pub fn download() -> Result<Self, String> {
        Self::parse_gz(&get(ARDUPILOT_MANIFEST)?)
    }

    fn parse_gz(gz: &[u8]) -> Result<Self, String> {
        let mut json = Vec::new();
        flate2::read::GzDecoder::new(gz)
            .read_to_end(&mut json)
            .map_err(|e| format!("Corrupt firmware list: {e}"))?;
        let m: Manifest = serde_json::from_slice(&json).map_err(|e| format!("Corrupt firmware list: {e}"))?;
        Ok(Self(m.firmware))
    }

    /// Several platforms can share a board ID (for example CubeOrange and CubeOrange-bdshot).
    pub fn candidates(&self, board_id: u32, vehicle: Vehicle, channel: Channel) -> Vec<Candidate> {
        let release = match channel {
            Channel::Stable => "OFFICIAL",
            Channel::Beta => "BETA",
        };
        let mut out: Vec<Candidate> = self
            .0
            .iter()
            .filter(|e| {
                e.board_id == Some(board_id)
                    && e.format == "apj"
                    && e.release == release
                    && e.mav_type == vehicle.mav_type()
                    && (vehicle == Vehicle::Heli || !e.platform.contains("-heli"))
            })
            .map(|e| Candidate {
                name: e.platform.clone(),
                version: e.version.clone(),
                url: e.url.clone(),
            })
            .collect();
        out.sort_by(|a, b| a.name.len().cmp(&b.name.len()).then(a.name.cmp(&b.name)));
        out.dedup_by(|a, b| a.url == b.url);
        out
    }
}

pub fn get(url: &str) -> Result<Vec<u8>, String> {
    let response = reqwest::blocking::Client::builder()
        .timeout(TIMEOUT)
        .build()
        .and_then(|c| c.get(url).send())
        .and_then(|r| r.error_for_status())
        .map_err(|e| format!("Download failed: {e}"))?;
    response
        .bytes()
        .map(|b| b.to_vec())
        .map_err(|e| format!("Download failed: {e}"))
}

#[cfg(test)]
mod tests {
    use std::io::Write;

    use super::*;

    #[test]
    fn px4_urls_by_board() {
        let c = px4_candidate(50, Channel::Stable).unwrap();
        assert_eq!(
            c.url,
            "https://px4-travis.s3.amazonaws.com/Firmware/stable/px4_fmu-v5_default.px4"
        );
        assert!(px4_candidate(50, Channel::Beta).unwrap().url.contains("/beta/"));
        assert!(px4_candidate(4242, Channel::Stable).is_none());
    }

    #[test]
    fn manifest_selects_by_board_vehicle_and_release() {
        let entry = |board: u32, mav_type: &str, release: &str, platform: &str| {
            format!(
                r#"{{"board_id": {board}, "mav-type": "{mav_type}", "mav-firmware-version-type": "{release}",
                "mav-firmware-version": "4.7.3", "format": "apj", "platform": "{platform}",
                "url": "https://x/{platform}/{mav_type}/{release}.apj", "latest": 0}}"#
            )
        };
        let json = format!(
            r#"{{"format-version": "1.0.0", "firmware": [{}, {}, {}, {}, {}, {{"board_id": 140, "format": "hex"}}]}}"#,
            entry(140, "Copter", "OFFICIAL", "CubeOrange-bdshot"),
            entry(140, "Copter", "OFFICIAL", "CubeOrange"),
            entry(140, "Copter", "BETA", "CubeOrange"),
            entry(140, "FIXED_WING", "OFFICIAL", "CubeOrange"),
            entry(9, "Copter", "OFFICIAL", "fmuv2"),
        );
        let mut gz = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::fast());
        gz.write_all(json.as_bytes()).unwrap();
        let m = ArduPilotManifest::parse_gz(&gz.finish().unwrap()).unwrap();

        let names: Vec<String> = m
            .candidates(140, Vehicle::Copter, Channel::Stable)
            .into_iter()
            .map(|c| c.name)
            .collect();
        assert_eq!(names, ["CubeOrange", "CubeOrange-bdshot"]);
        assert_eq!(m.candidates(140, Vehicle::Plane, Channel::Stable).len(), 1);
        assert_eq!(m.candidates(140, Vehicle::Copter, Channel::Beta).len(), 1);
        assert!(m.candidates(140, Vehicle::Sub, Channel::Stable).is_empty());
    }

    #[test]
    #[ignore = "needs the network"]
    fn live_release_servers() {
        let m = ArduPilotManifest::download().unwrap();
        let cube = m.candidates(140, Vehicle::Copter, Channel::Stable);
        assert!(cube.iter().any(|c| c.name == "CubeOrange"), "{cube:?}");

        let px4 = px4_candidate(50, Channel::Stable).unwrap();
        let text = String::from_utf8(get(&px4.url).unwrap()).unwrap();
        assert_eq!(crate::firmware::Image::parse(&text).unwrap().board_id, 50);
    }
}
