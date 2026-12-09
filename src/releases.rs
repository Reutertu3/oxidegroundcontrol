//! Firmware from the PX4 and ArduPilot release servers, found by the board ID that the bootloader reports, and
//! Betaflight builds from the Betaflight build server, for the target that the board reports over MSP.

use std::io::Read;

use serde::Deserialize;

const PX4_URL: &str = "https://px4-travis.s3.amazonaws.com/Firmware";
const ARDUPILOT_MANIFEST: &str = "https://firmware.ardupilot.org/manifest.json.gz";
/// The PX4 releases, newest first. The "stable" and "beta" folders of `PX4_URL` do not tell their version.
const PX4_RELEASES: &str = "https://api.github.com/repos/PX4/PX4-Autopilot/releases?per_page=30";
const BETAFLIGHT: &str = "https://build.betaflight.com";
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
    /// A build of the Betaflight build server, through the DFU bootloader (see `firmware::Source::Betaflight`).
    Betaflight,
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

/// One Betaflight release for a target, from `/api/targets/<target>`.
#[derive(Deserialize, Clone, Debug, PartialEq)]
pub struct BetaflightRelease {
    pub release: String,
    /// Stable, ReleaseCandidate or Unstable.
    #[serde(rename = "type", default)]
    pub kind: String,
    #[serde(default)]
    withdrawn: bool,
    #[serde(rename = "cloudBuild", default)]
    cloud_build: bool,
}

#[derive(Deserialize)]
struct BetaflightTarget {
    releases: Vec<BetaflightRelease>,
}

/// A target or release name from the board or the server, before it goes into a URL.
fn betaflight_name(name: &str) -> Result<&str, String> {
    let ok = !name.is_empty() && name.bytes().all(|b| b.is_ascii_alphanumeric() || b"._-".contains(&b));
    ok.then_some(name)
        .ok_or_else(|| format!("{name:?} is not a Betaflight target or release name"))
}

/// The releases that the build server has for the target.
pub fn betaflight_releases(target: &str) -> Result<Vec<BetaflightRelease>, String> {
    let url = format!("{BETAFLIGHT}/api/targets/{}", betaflight_name(target)?);
    let t: BetaflightTarget = serde_json::from_slice(&get(&url).map_err(|e| {
        if e.contains("404") {
            format!("The Betaflight build server has no target {target}.")
        } else {
            e
        }
    })?)
    .map_err(|e| format!("Corrupt Betaflight release list: {e}"))?;
    Ok(t.releases)
}

/// The newest Stable release, or for Beta the newest release candidate that is newer than it. Only releases that
/// the server builds with options.
pub fn betaflight_pick(releases: &[BetaflightRelease], channel: Channel) -> Option<&BetaflightRelease> {
    let newest = |kind: &str| {
        releases
            .iter()
            .filter(|r| r.kind == kind && r.cloud_build && !r.withdrawn)
            .max_by_key(|r| version_key(&r.release))
    };
    let stable = newest("Stable");
    match channel {
        Channel::Stable => stable,
        Channel::Beta => newest("ReleaseCandidate")
            .filter(|rc| stable.is_none_or(|s| version_key(&rc.release) > version_key(&s.release))),
    }
}

/// The releases that the server builds and that are not withdrawn, newest first.
pub fn betaflight_listed(releases: &[BetaflightRelease]) -> Vec<&BetaflightRelease> {
    let mut list: Vec<_> = releases.iter().filter(|r| r.cloud_build && !r.withdrawn).collect();
    list.sort_by_key(|r| std::cmp::Reverse(version_key(&r.release)));
    list
}

/// A build option of a release, with the group that the Firmware tab shows it in.
#[derive(Clone, Debug, PartialEq)]
pub struct BuildOption {
    pub value: String,
    pub group: String,
}

fn betaflight_option_list(release: &str) -> Result<BetaflightOptions, String> {
    serde_json::from_slice(&get(&format!(
        "{BETAFLIGHT}/api/options/{}",
        betaflight_name(release)?
    ))?)
    .map_err(|e| format!("Corrupt Betaflight option list: {e}"))
}

/// All build options of a release, and the options to preselect: those of the firmware on the board (`keys`),
/// else the defaults.
pub fn betaflight_options(release: &str, keys: &[u16]) -> Result<(Vec<BuildOption>, Vec<String>), String> {
    let o = betaflight_option_list(release)?;
    let mut all = Vec::new();
    for (group, list) in [
        ("Radio protocol", &o.radio_protocols),
        ("Telemetry", &o.telemetry_protocols),
        ("Motor protocol", &o.motor_protocols),
        ("Other", &o.general_options),
    ] {
        for x in list.iter().filter(|x| !x.value.is_empty()) {
            let group = x
                .group
                .clone()
                .filter(|_| group == "Other")
                .unwrap_or_else(|| group.to_string());
            all.push(BuildOption {
                value: x.value.clone(),
                group,
            });
        }
    }
    let chosen = betaflight_choose(&o, keys)
        .0
        .into_iter()
        .filter(|v| v != "CLOUD_BUILD")
        .collect();
    Ok((all, chosen))
}

#[derive(Deserialize, Clone, Debug)]
struct BetaflightOption {
    value: String,
    #[serde(default)]
    key: Option<u16>,
    #[serde(default)]
    default: bool,
    #[serde(default)]
    group: Option<String>,
}

#[derive(Deserialize, Debug)]
#[serde(rename_all = "camelCase")]
struct BetaflightOptions {
    radio_protocols: Vec<BetaflightOption>,
    telemetry_protocols: Vec<BetaflightOption>,
    motor_protocols: Vec<BetaflightOption>,
    general_options: Vec<BetaflightOption>,
}

/// The build options for a release: the options of the firmware on the board (MSP_BUILD_INFO gives their keys),
/// else the defaults of the release as the Betaflight configurator selects them. The second list holds the keys
/// that the release does not know.
fn betaflight_choose(o: &BetaflightOptions, keys: &[u16]) -> (Vec<String>, Vec<u16>) {
    let all = || {
        [
            &o.radio_protocols,
            &o.telemetry_protocols,
            &o.motor_protocols,
            &o.general_options,
        ]
        .into_iter()
        .flatten()
    };
    let mut names = vec!["CLOUD_BUILD".to_string()];
    if keys.is_empty() {
        // One protocol of each kind and one OSD, then the general options.
        let first = |list: &[BetaflightOption]| list.iter().find(|x| x.default && !x.value.is_empty()).cloned();
        let osd: Vec<BetaflightOption> = o
            .general_options
            .iter()
            .filter(|x| x.group.as_deref() == Some("OSD"))
            .cloned()
            .collect();
        names.extend(
            [&o.radio_protocols[..], &o.telemetry_protocols, &osd, &o.motor_protocols]
                .into_iter()
                .filter_map(first)
                .map(|x| x.value),
        );
        names.extend(
            o.general_options
                .iter()
                .filter(|x| x.default && x.group.is_none())
                .map(|x| x.value.clone()),
        );
        return (names, Vec::new());
    }
    let mut missing = Vec::new();
    for k in keys {
        match all().find(|x| x.key == Some(*k)) {
            Some(x) => names.push(x.value.clone()),
            None => missing.push(*k),
        }
    }
    (names, missing)
}

#[derive(Deserialize)]
struct BetaflightBuild {
    key: String,
    url: String,
}

#[derive(Deserialize)]
struct BetaflightStatus {
    status: String,
}

/// Builds the release for the target on the build server and downloads the HEX file. The options are `chosen`, else
/// those of the firmware on the board, `keys` (see [`betaflight_choose`]). `wait` sees the state of the build.
/// Returns the file text and the keys of options that the release does not have.
pub fn betaflight_build(
    target: &str,
    release: &str,
    keys: &[u16],
    chosen: Option<&[String]>,
    wait: &dyn Fn(&str),
) -> Result<(String, Vec<u16>), String> {
    let (target, release) = (betaflight_name(target)?, betaflight_name(release)?);
    let (options, missing) = match chosen {
        Some(chosen) => {
            let known = betaflight_options(release, &[])?.0;
            let mut options = vec!["CLOUD_BUILD".to_string()];
            // Only names of the option list go to the server.
            options.extend(chosen.iter().filter(|c| known.iter().any(|k| k.value == **c)).cloned());
            (options, Vec::new())
        }
        None => betaflight_choose(&betaflight_option_list(release)?, keys),
    };
    let request = serde_json::json!({ "target": target, "release": release, "options": options });
    let response = client()
        .and_then(|c| {
            c.post(format!("{BETAFLIGHT}/api/builds"))
                .header(reqwest::header::CONTENT_TYPE, "application/json")
                .body(request.to_string())
                .send()
        })
        .and_then(|r| r.error_for_status())
        .and_then(|r| r.bytes())
        .map_err(|e| format!("The build request failed: {e}"))?;
    let build: BetaflightBuild =
        serde_json::from_slice(&response).map_err(|e| format!("Corrupt answer of the build server: {e}"))?;
    let key = betaflight_name(&build.key)?;
    // The Betaflight configurator asks every 5 s and gives a build about 2 minutes.
    let until = std::time::Instant::now() + std::time::Duration::from_secs(300);
    loop {
        let status: BetaflightStatus = serde_json::from_slice(&get(&format!("{BETAFLIGHT}/api/builds/{key}/status"))?)
            .map_err(|e| format!("Corrupt build status: {e}"))?;
        match status.status.as_str() {
            "success" => break,
            "queued" | "pending" | "processing" if std::time::Instant::now() < until => {
                wait(&status.status);
                std::thread::sleep(std::time::Duration::from_secs(5));
            }
            s => return Err(format!("The Betaflight build of {target} {release} stopped: {s}.")),
        }
    }
    if !build.url.starts_with("/api/builds/") {
        return Err("The build server gave no file.".into());
    }
    let hex = String::from_utf8(get(&format!("{BETAFLIGHT}{}", build.url))?)
        .map_err(|_| "The download is not a HEX file.".to_string())?;
    Ok((hex, missing))
}

fn client() -> reqwest::Result<reqwest::blocking::Client> {
    reqwest::blocking::Client::builder()
        .timeout(TIMEOUT)
        // GitHub refuses requests without a user agent.
        .user_agent(concat!("OxideGroundControl/", env!("CARGO_PKG_VERSION")))
        .build()
}

pub fn get(url: &str) -> Result<Vec<u8>, String> {
    let response = client()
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
    fn betaflight_release_and_options() {
        let rel = |release: &str, kind: &str, cloud: bool, withdrawn: bool| BetaflightRelease {
            release: release.into(),
            kind: kind.into(),
            withdrawn,
            cloud_build: cloud,
        };
        let list = [
            rel("4.5.5", "Stable", true, false),
            rel("2026.6.2", "Stable", true, false),
            rel("2026.6.3", "Stable", true, true),
            rel("2026.12.1", "ReleaseCandidate", true, false),
            rel("2027.6.0", "Unstable", true, false),
            rel("4.3.2", "Stable", false, false),
        ];
        assert_eq!(betaflight_pick(&list, Channel::Stable).unwrap().release, "2026.6.2");
        assert_eq!(betaflight_pick(&list, Channel::Beta).unwrap().release, "2026.12.1");
        assert!(betaflight_pick(&list[..2], Channel::Beta).is_none());
        // All that the server builds and that are not withdrawn, newest first: also the old 4.5.5.
        let listed: Vec<&str> = betaflight_listed(&list).iter().map(|r| r.release.as_str()).collect();
        assert_eq!(listed, ["2027.6.0", "2026.12.1", "2026.6.2", "4.5.5"]);
        assert!(betaflight_name("DAKEFPVF722").is_ok());
        assert!(betaflight_name("../x").is_err() && betaflight_name("a/b").is_err());

        // Parts of /api/options/2026.6.2.
        let o: BetaflightOptions = serde_json::from_str(
            r#"{"radioProtocols": [{"name": "CRSF", "value": "USE_SERIALRX_CRSF", "default": true, "key": 4097},
                {"name": "FPORT", "value": "USE_SERIALRX_FPORT", "default": false, "key": 4098}],
            "telemetryProtocols": [{"name": "[None]", "value": "", "default": false}],
            "motorProtocols": [{"name": "DSHOT", "value": "USE_DSHOT", "default": true, "key": 8231}],
            "generalOptions": [{"name": "GPS", "value": "USE_GPS", "default": true, "key": 16407},
                {"name": "OSD (Analog)", "value": "USE_OSD_SD", "default": true, "key": 16416, "group": "OSD"},
                {"name": "OSD (Digital)", "value": "USE_OSD_HD", "default": true, "key": 16417, "group": "OSD"},
                {"name": "LED", "value": "USE_LED_STRIP", "default": false, "key": 16412}]}"#,
        )
        .unwrap();
        let (names, missing) = betaflight_choose(&o, &[0x1002, 0x4020, 0x4021, 0x2027, 0x401c, 0x7777]);
        assert_eq!(
            names,
            [
                "CLOUD_BUILD",
                "USE_SERIALRX_FPORT",
                "USE_OSD_SD",
                "USE_OSD_HD",
                "USE_DSHOT",
                "USE_LED_STRIP"
            ]
        );
        assert_eq!(missing, [0x7777]);
        let (names, missing) = betaflight_choose(&o, &[]);
        assert_eq!(
            names,
            ["CLOUD_BUILD", "USE_SERIALRX_CRSF", "USE_OSD_SD", "USE_DSHOT", "USE_GPS"]
        );
        assert!(missing.is_empty());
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
