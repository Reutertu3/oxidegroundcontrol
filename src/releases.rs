//! Firmware from the PX4 and ArduPilot release servers, found by the board ID that the bootloader reports.

use std::io::Read;

use serde::Deserialize;

const PX4_URL: &str = "https://px4-travis.s3.amazonaws.com/Firmware";
const ARDUPILOT_MANIFEST: &str = "https://firmware.ardupilot.org/manifest.json.gz";
/// The PX4 releases, newest first. The "stable" and "beta" folders of `PX4_URL` do not tell their version.
const PX4_RELEASES: &str = "https://api.github.com/repos/PX4/PX4-Autopilot/releases?per_page=30";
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

    pub fn versions(&self) -> Versions {
        let mut table = std::collections::BTreeMap::new();
        let mut names = std::collections::BTreeMap::<u32, String>::new();
        for e in self.0.iter().filter(|e| e.format == "apj") {
            let Some(board) = e.board_id else { continue };
            let name = names.entry(board).or_insert_with(|| e.platform.clone());
            if (e.platform.len(), &e.platform) < (name.len(), name) {
                *name = e.platform.clone();
            }
            let newest = table
                .entry((board, e.mav_type.clone(), e.release.clone()))
                .or_insert_with(|| e.version.clone());
            if version_key(&e.version) > version_key(newest) {
                *newest = e.version.clone();
            }
        }
        Versions { newest: table, names }
    }

    /// Several platforms can share a board ID (for example CubeOrange and CubeOrange-bdshot).
    pub fn candidates(&self, board_id: u32, vehicle: Vehicle, channel: Channel) -> Vec<Candidate> {
        let release = release_name(channel);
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

/// The newest ArduPilot version of each board, vehicle type ("mav-type") and release, for the overview of the
/// Firmware tab.
#[derive(Debug, Default)]
pub struct Versions {
    newest: std::collections::BTreeMap<(u32, String, String), String>,
    /// The shortest platform name of each board, for example "CubeOrange" and not "CubeOrange-bdshot".
    names: std::collections::BTreeMap<u32, String>,
}

impl Versions {
    /// The newest version for the board, or for any board.
    pub fn latest(&self, board: Option<u32>, vehicle: Vehicle, channel: Channel) -> Option<&str> {
        let release = release_name(channel);
        self.newest
            .iter()
            .filter(|((b, t, r), _)| board.is_none_or(|board| *b == board) && t == vehicle.mav_type() && r == release)
            .map(|(_, v)| v.as_str())
            .max_by_key(|v| version_key(v))
    }

    pub fn board_name(&self, board: u32) -> Option<&str> {
        self.names.get(&board).map(String::as_str)
    }
}

/// The PX4 build of the board without "_default", for example "px4_fmu-v5".
pub fn px4_board_name(board: u32) -> Option<&'static str> {
    let (_, name) = PX4_BOARDS.iter().find(|(id, _)| *id == board)?;
    Some(name.trim_end_matches("_default"))
}

fn release_name(channel: Channel) -> &'static str {
    match channel {
        Channel::Stable => "OFFICIAL",
        Channel::Beta => "BETA",
    }
}

/// "4.7.3" and "v1.18.0-rc3" as numbers to compare: [4, 7, 3] and [1, 18, 0, 3].
pub fn version_key(version: &str) -> Vec<u32> {
    version
        .split(|c: char| !c.is_ascii_digit())
        .filter_map(|n| n.parse().ok())
        .collect()
}

/// The newest PX4 release and a pre-release that is newer than it, as "1.18.0".
pub fn px4_versions() -> Result<(String, Option<String>), String> {
    #[derive(Deserialize)]
    struct Release {
        tag_name: String,
        prerelease: bool,
        draft: bool,
    }
    let list: Vec<Release> =
        serde_json::from_slice(&get(PX4_RELEASES)?).map_err(|e| format!("Corrupt PX4 release list: {e}"))?;
    px4_pick(
        list.into_iter()
            .filter(|r| !r.draft)
            .map(|r| (r.tag_name, r.prerelease)),
    )
}

fn px4_pick(releases: impl Iterator<Item = (String, bool)>) -> Result<(String, Option<String>), String> {
    let mut beta = None;
    for (tag, prerelease) in releases {
        let tag = tag.trim_start_matches('v').to_string();
        if !prerelease {
            return Ok((tag, beta));
        }
        beta.get_or_insert(tag);
    }
    Err("The PX4 release list has no release.".into())
}

pub fn get(url: &str) -> Result<Vec<u8>, String> {
    let response = reqwest::blocking::Client::builder()
        .timeout(TIMEOUT)
        // GitHub refuses requests without a user agent.
        .user_agent(concat!("OxideGroundControl/", env!("CARGO_PKG_VERSION")))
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

        let v = m.versions();
        assert_eq!(v.latest(Some(140), Vehicle::Copter, Channel::Stable), Some("4.7.3"));
        assert_eq!(v.latest(None, Vehicle::Copter, Channel::Beta), Some("4.7.3"));
        assert_eq!(v.latest(Some(9), Vehicle::Copter, Channel::Beta), None);
        assert_eq!(v.latest(Some(140), Vehicle::Sub, Channel::Stable), None);
        assert_eq!(v.board_name(140), Some("CubeOrange"));
        assert_eq!(px4_board_name(50), Some("px4_fmu-v5"));
    }

    #[test]
    fn versions_compare_as_numbers() {
        assert!(version_key("4.10.0") > version_key("4.9.9"));
        assert_eq!(version_key("v1.18.0-rc3"), [1, 18, 0, 3]);
        let list = |l: &[(&str, bool)]| px4_pick(l.iter().map(|(t, p)| (t.to_string(), *p)));
        assert_eq!(
            list(&[("v1.18.0", false), ("v1.18.0-rc3", true)]),
            Ok(("1.18.0".into(), None))
        );
        assert_eq!(
            list(&[("v1.19.0-beta1", true), ("v1.19.0-alpha1", true), ("v1.18.0", false)]),
            Ok(("1.18.0".into(), Some("1.19.0-beta1".into())))
        );
        assert!(list(&[("v1.19.0-beta1", true)]).is_err());
    }

    #[test]
    #[ignore = "needs the network"]
    fn live_release_servers() {
        let m = ArduPilotManifest::download().unwrap();
        let cube = m.candidates(140, Vehicle::Copter, Channel::Stable);
        assert!(cube.iter().any(|c| c.name == "CubeOrange"), "{cube:?}");

        let versions = m.versions();
        assert!(versions.latest(Some(140), Vehicle::Copter, Channel::Stable).is_some());
        let (stable, _) = px4_versions().unwrap();
        assert!(version_key(&stable) >= vec![1, 16]);

        let px4 = px4_candidate(50, Channel::Stable).unwrap();
        let text = String::from_utf8(get(&px4.url).unwrap()).unwrap();
        assert_eq!(crate::firmware::Image::parse(&text).unwrap().board_id, 50);
    }
}
