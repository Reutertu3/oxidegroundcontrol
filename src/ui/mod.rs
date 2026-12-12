mod battery;
mod bf_blackbox;
mod bf_osd;
#[cfg(all(debug_assertions, unix))]
mod debug;
mod esc;
mod fly;
mod hardware;
mod inspector;
mod links;
mod logview;
mod map;
mod offline;
mod osd;
mod params;
mod plan;
mod radio;
mod rc_link;
mod review;
mod rtk;
mod settings;
mod setup;
mod theme;
mod units;

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;
use std::time::{Duration, Instant};

use eframe::egui::{self, Align2, RichText};
use serde::{Deserialize, Serialize};

use mavlink::dialects::ardupilotmega::MavCmd;

use crate::comms::LinkKind;
use crate::firmware::{Flash, Image};
use crate::formation;
use crate::joystick::ButtonAction;
use crate::manager::{Command, Manager, Shared, VehicleCmd, VehicleCtx};
use crate::mission::{self, PlanItem};
use crate::ntrip::{self, Ntrip};
use crate::releases::{Channel, Stack};
use crate::rtk_base::{self, Base};
use crate::speech;
use crate::tiles::{Download, Source};
use crate::vehicle::Firmware;
use crate::video::Video;

const CONFIRM_WINDOW: Duration = Duration::from_secs(4);
/// 20 Hz: fast enough to see an overshoot, slow enough for a 57600 baud radio.
const FAST_RATE_US: f32 = 50_000.0;
const SETTINGS_KEY: &str = "oxide-settings";

#[derive(Clone, Copy, PartialEq, Eq)]
enum View {
    Fly,
    Plan,
    Setup,
    Params,
    Settings,
}

/// Actions that move the vehicle need a second click to confirm.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Action {
    Arm,
    Disarm,
    Takeoff,
    Land,
    ReturnHome,
    StartMission,
    ArmFormation,
    StartFormation,
    Reboot,
}

impl Action {
    fn label(self) -> &'static str {
        match self {
            Action::Arm => "Arm",
            Action::Disarm => "Disarm",
            Action::Takeoff => "Takeoff",
            Action::Land => "Land",
            Action::ReturnHome => "Return",
            Action::StartMission => "Start mission",
            Action::ArmFormation => "Arm the formation",
            Action::StartFormation => "Start the formation",
            Action::Reboot => "Reboot vehicle",
        }
    }
}

/// What survives a restart.
#[derive(Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    pub links: Vec<LinkKind>,
    pub autoconnect_usb: bool,
    pub udp_listen: bool,
    pub satellite: bool,
    pub takeoff_alt: f32,
    pub plan_alt: f32,
    pub video_collapsed: bool,
    /// Codec, frame rate, bit rate and link values below the video.
    pub video_info: bool,
    pub messages_collapsed: bool,
    /// The message list shows the local time of each message.
    pub message_times: bool,
    pub ntrip: ntrip::Config,
    /// Saved casters with their credentials. The passwords are plain text, as for `ntrip`.
    pub ntrip_profiles: Vec<ntrip::Profile>,
    /// The NTRIP client ran when the software stopped, so it starts again.
    pub ntrip_on: bool,
    pub rtk_base: rtk_base::Config,
    /// The base station ran when the software stopped, so it starts again.
    pub rtk_base_on: bool,
    pub joystick_buttons: Vec<ButtonAction>,
    pub instruments: fly::Instruments,
    /// Spoken announcements of arming, mode changes, link loss, battery and vehicle warnings.
    pub speech: bool,
    pub light: bool,
    /// The Glass look; `light` is then ignored.
    pub glass: bool,
    pub distance: units::Distance,
    pub speed: units::Speed,
    /// The top bar shows the voltage of one cell.
    pub cell_voltage: bool,
    /// 0: the cell count from the autopilot or estimated.
    pub battery_cells: u8,
    pub video: crate::video::Config,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            links: Vec::new(),
            autoconnect_usb: true,
            udp_listen: true,
            satellite: true,
            takeoff_alt: 10.0,
            plan_alt: 30.0,
            video_collapsed: false,
            video_info: true,
            messages_collapsed: false,
            message_times: false,
            ntrip: ntrip::Config::default(),
            ntrip_profiles: Vec::new(),
            ntrip_on: false,
            rtk_base: rtk_base::Config::default(),
            rtk_base_on: false,
            joystick_buttons: Vec::new(),
            instruments: fly::Instruments::default(),
            speech: true,
            light: false,
            glass: false,
            distance: units::Distance::Metres,
            speed: units::Speed::MetresPerSecond,
            cell_voltage: false,
            battery_cells: 0,
            video: crate::video::Config::default(),
        }
    }
}

impl Settings {
    pub fn load(storage: Option<&dyn eframe::Storage>) -> Self {
        storage
            .and_then(|s| s.get_string(SETTINGS_KEY))
            .and_then(|json| serde_json::from_str(&json).ok())
            .unwrap_or_default()
    }
}

/// The mode and adjustment ranges edited in Setup, Flight modes of Betaflight, for this vehicle and generation.
type ModeEdits = ((u8, u64), Vec<crate::msp::ModeRange>, Vec<crate::msp::Adjustment>);

pub struct App {
    manager: Manager,
    active: Option<u8>,
    /// The operator selected a vehicle without link: the app does not switch to another one by itself.
    keep_lost: bool,
    /// The `VehicleCtx::generation` of each vehicle, to see when a vehicle is removed or replaced.
    generations: BTreeMap<u8, u64>,
    view: View,
    map: map::MapView,
    video: Video,
    video_expanded: bool,
    /// The video fills the window.
    video_maximized: bool,
    /// The video is in its own window of the system.
    video_detached: bool,
    messages_expanded: bool,
    /// The messages are in their own window of the system.
    messages_detached: bool,
    video_collapsed: bool,
    video_info: bool,
    messages_collapsed: bool,
    message_times: bool,
    plan: Vec<PlanItem>,
    fence: Vec<PlanItem>,
    rally: Vec<PlanItem>,
    plan_layer: map::Layer,
    /// Vertices of the survey area, in the form of an inclusion fence polygon.
    survey_area: Vec<PlanItem>,
    survey: mission::Survey,
    formation: formation::Settings,
    /// System IDs of leader, follower 1 and follower 2.
    formation_vehicles: [Option<u8>; 3],
    /// Computed while the Formation tab is open.
    formation_plan: Option<Result<formation::Formation, String>>,
    /// The speed control of a formation in flight.
    formation_flight: Option<plan::FormationFlight>,
    /// The last upload: route, settings and result. The start points then come from the moving vehicles.
    formation_uploaded: Option<(Vec<PlanItem>, formation::Settings, formation::Formation)>,
    /// (vehicle, mission revision) the plan was last synced from.
    plan_rev: (Option<u8>, u64),
    plan_alt: f32,
    takeoff_alt: f32,
    confirm: Option<(Action, Instant)>,
    param_filter: String,
    /// The group that the parameter view shows; `None` shows all parameters.
    param_group: Option<String>,
    /// The parameter whose number is typed: its name, the text, and its staged change before the edit.
    param_edit: Option<(String, String, Option<f64>)>,
    /// The parameter edit was on screen in this frame.
    param_edit_drawn: bool,
    popup_was_open: bool,
    /// Values that the operator changed and did not write yet, and the vehicle (ID, generation) they belong to.
    param_changes: std::collections::BTreeMap<String, f64>,
    /// The parameter documentation of this frame, for the value names in the setup tables.
    setup_docs: Option<std::sync::Arc<crate::param_meta::MetaMap>>,
    param_changes_of: Option<(u8, u64)>,
    /// The `VehicleCtx::generation` of the Betaflight vehicle whose settings Oxide asked for without a click.
    betaflight_read_asked: Option<u64>,
    /// A parameter file beside the vehicle, before its values become changes.
    param_compare: Option<params::Comparison>,
    /// The file name and the lines of a Betaflight backup that are not settings (`aux`, `led`), to write after the
    /// comparison.
    bf_restore: Option<(String, Vec<String>)>,
    /// The parameters of the last "Write", for its outcome.
    param_batch: Vec<String>,
    /// Parameter documentation by vehicle type and firmware version.
    param_docs: std::collections::HashMap<String, crate::param_meta::Shared>,
    show_links: bool,
    /// The Vehicle GPS window.
    show_gps: bool,
    show_battery: bool,
    show_radio: bool,
    show_rc: bool,
    /// Show the voltage of one cell, not of the pack.
    cell_voltage: bool,
    /// Cells of the battery; 0: from the autopilot, else estimated.
    battery_cells: u8,
    links_tab: links::LinksTab,
    new_link: links::NewLink,
    show_offline: bool,
    offline_max_zoom: u8,
    download: Option<(Source, Arc<Download>)>,
    /// Size of the offline store, measured when the dialog needs it.
    offline_bytes: Option<(Source, u64)>,
    notice: Option<(String, Instant)>,
    setup_tab: setup::Tab,
    osd: osd::Editor,
    settings_tab: settings::Tab,
    /// Width of the view tabs, the vehicle state, the readouts and the map controls in the top bar, from the last
    /// frame.
    bar_widths: [f32; 4],
    /// The source table of the NTRIP caster, while or after it is fetched.
    mounts: Option<rtk::MountList>,
    tuning_axis: usize,
    /// The Tuning tab asked the vehicle for fast attitude messages.
    fast_rates: bool,
    rc_cal: Option<setup::RcCal>,
    /// Betaflight mode ranges that are changed and not saved, for the vehicle (system ID, generation).
    mode_edits: Option<ModeEdits>,
    /// Betaflight motor test: the propellers are off (the user says), the throttle in percent, the last send.
    motor_test: (bool, f32, Option<Instant>),
    /// Betaflight OSD: the selected element setting.
    osd_selected: Option<String>,
    shown_rc: setup::ShownRc,
    firmware_file: Option<(String, Image)>,
    /// A local Betaflight HEX file, by address.
    firmware_hex: Option<(String, std::collections::BTreeMap<u32, u8>)>,
    /// `None`: flash `firmware_file`.
    firmware_stack: Option<Stack>,
    firmware_channel: Channel,
    firmware_versions: setup::Available,
    flash: Option<Arc<Flash>>,
    measured_volts: f32,
    measured_amps: f32,
    props_off: bool,
    /// Setup, ESC: the user accepts that the motors stop and the telemetry pauses.
    esc_confirmed: bool,
    esc_edit: Vec<esc::EscEdit>,
    esc_flash: esc::EscFlash,
    /// A write that Oxide refused before the session.
    esc_error: Option<String>,
    /// Setup, ESC: the startup tune page, not the settings page.
    esc_tunes: bool,
    esc_same_tune: bool,
    /// Connections, Telemetry radios: the shown unit, values that are not written yet, and the unit whose risky
    /// write waits for a second push.
    radio_shown: Option<u8>,
    /// Connections, Telemetry radios: the settings of the unit, else its signal.
    radio_settings: bool,
    radio_edits: radio::RadioEdits,
    radio_confirm: Option<u8>,
    /// The tune preview that plays, and why the last preview, load or save failed (empty: cancelled).
    tune_preview: Option<crate::synth::Playing>,
    tune_tab_error: Option<String>,
    log_selected: BTreeSet<u16>,
    /// The vehicle whose log list the Logs tab asked for by itself.
    logs_listed_for: Option<u8>,
    erase_logs_dialog: bool,
    motor_throttle: f32,
    motor_seconds: f32,
    /// Live slider throttle of each motor in test order, in percent.
    motor_levels: Vec<f32>,
    motor_sent: Option<Instant>,
    /// The end of the last motor test, with the time the vehicle still reports armed.
    motor_until: Option<Instant>,
    /// The motor that the last test turns (throttle above zero), in test order.
    motor_running: Option<usize>,
    show_inspector: bool,
    log_view: logview::LogView,
    /// The flight review that is made on its thread.
    review: review::Pending,
    inspect_sel: Option<(u8, u8, &'static str)>,
    ntrip_config: ntrip::Config,
    ntrip_profiles: Vec<ntrip::Profile>,
    /// The name for the next save of a caster.
    ntrip_profile_name: String,
    /// The RTCM types that the caster sent since the start, to select from when the client is stopped.
    ntrip_seen: std::collections::BTreeSet<u16>,
    ntrip: Option<Ntrip>,
    base_config: rtk_base::Config,
    base: Option<Base>,
    button_actions: Vec<ButtonAction>,
    instruments: fly::Instruments,
    shown_attitude: fly::ShownAttitude,
    speech: speech::Speech,
    speech_on: bool,
    /// Each vehicle as last announced.
    speech_seen: BTreeMap<u8, speech::Seen>,
    camera: fly::Camera,
    look: theme::Look,
    distance: units::Distance,
    speed: units::Speed,
    /// As saved. A pipeline from the command line is used only for this start.
    video_config: crate::video::Config,
    #[cfg(all(debug_assertions, unix))]
    debug: Option<debug::Debug>,
}

#[derive(Clone, Copy, PartialEq)]
enum BarRows {
    One,
    /// View tabs and map controls, then the vehicle.
    Two,
    /// View tabs, then the vehicle and the map controls.
    Narrow,
}

fn look_of(s: &Settings) -> theme::Look {
    match (s.glass, s.light) {
        (true, _) => theme::Look::Glass,
        (false, true) => theme::Look::Bright,
        (false, false) => theme::Look::Dark,
    }
}

impl App {
    pub fn new(ctx: &egui::Context, manager: Manager, video_arg: Option<String>, settings: &Settings) -> Self {
        theme::install(ctx);
        theme::set_look(ctx, look_of(settings));
        units::set(settings.distance, settings.speed);
        let video = match video_arg {
            Some(arg) => Video::start(&crate::video::Config::pipeline(arg), ctx.clone()),
            None => Video::start_quietly(&settings.video, ctx.clone()),
        };
        let mut map = map::MapView::new(ctx);
        map.source = if settings.satellite {
            Source::Satellite
        } else {
            Source::Street
        };
        let mut app = Self {
            manager,
            active: None,
            keep_lost: false,
            generations: BTreeMap::new(),
            view: View::Fly,
            map,
            video,
            video_expanded: false,
            video_maximized: false,
            video_detached: false,
            messages_expanded: false,
            messages_detached: false,
            video_collapsed: settings.video_collapsed,
            video_info: settings.video_info,
            messages_collapsed: settings.messages_collapsed,
            message_times: settings.message_times,
            plan: Vec::new(),
            fence: Vec::new(),
            rally: Vec::new(),
            plan_layer: map::Layer::Mission,
            survey_area: Vec::new(),
            survey: mission::Survey::default(),
            formation: formation::Settings::default(),
            formation_vehicles: [None; 3],
            formation_plan: None,
            formation_flight: None,
            formation_uploaded: None,
            plan_rev: (None, 0),
            plan_alt: settings.plan_alt,
            takeoff_alt: settings.takeoff_alt,
            confirm: None,
            param_filter: String::new(),
            // Not a group: the view selects the first group when the parameters come.
            param_group: Some(String::new()),
            param_edit: None,
            param_edit_drawn: false,
            popup_was_open: false,
            param_changes: Default::default(),
            betaflight_read_asked: None,
            setup_docs: None,
            param_changes_of: None,
            param_compare: None,
            bf_restore: None,
            param_batch: Vec::new(),
            param_docs: Default::default(),
            show_links: false,
            show_gps: false,
            show_battery: false,
            show_radio: false,
            show_rc: false,
            cell_voltage: settings.cell_voltage,
            battery_cells: settings.battery_cells,
            links_tab: Default::default(),
            new_link: links::NewLink::default(),
            show_offline: false,
            offline_max_zoom: 18,
            download: None,
            offline_bytes: None,
            notice: None,
            setup_tab: setup::Tab::default(),
            osd: osd::Editor::default(),
            tuning_axis: 0,
            fast_rates: false,
            settings_tab: settings::Tab::default(),
            bar_widths: [0.0; 4],
            mounts: None,
            rc_cal: None,
            mode_edits: None,
            motor_test: (false, 5.0, None),
            osd_selected: None,
            shown_rc: setup::ShownRc::default(),
            firmware_file: None,
            firmware_hex: None,
            firmware_stack: Some(Stack::Px4),
            firmware_channel: Channel::Stable,
            firmware_versions: setup::Available::default(),
            flash: None,
            measured_volts: 0.0,
            measured_amps: 0.0,
            props_off: false,
            esc_confirmed: false,
            esc_edit: Vec::new(),
            esc_flash: esc::EscFlash::default(),
            esc_error: None,
            esc_tunes: false,
            esc_same_tune: false,
            radio_shown: None,
            radio_settings: false,
            radio_edits: Default::default(),
            radio_confirm: None,
            tune_preview: None,
            tune_tab_error: None,
            log_selected: BTreeSet::new(),
            logs_listed_for: None,
            erase_logs_dialog: false,
            motor_throttle: 10.0,
            motor_seconds: 2.0,
            motor_levels: Vec::new(),
            motor_sent: None,
            motor_until: None,
            motor_running: None,
            show_inspector: false,
            log_view: logview::LogView::default(),
            review: None,
            inspect_sel: None,
            ntrip_config: settings.ntrip.clone(),
            ntrip_profiles: settings.ntrip_profiles.clone(),
            ntrip_profile_name: String::new(),
            ntrip_seen: Default::default(),
            ntrip: None,
            base_config: settings.rtk_base.clone(),
            base: None,
            button_actions: settings.joystick_buttons.clone(),
            instruments: settings.instruments.clone(),
            shown_attitude: fly::ShownAttitude::default(),
            speech: speech::Speech::start(),
            speech_on: settings.speech,
            speech_seen: BTreeMap::new(),
            camera: fly::Camera::default(),
            look: look_of(settings),
            distance: settings.distance,
            speed: settings.speed,
            video_config: settings.video.clone(),
            #[cfg(all(debug_assertions, unix))]
            debug: debug::Debug::start(ctx),
        };
        if settings.ntrip_on {
            app.start_ntrip(ctx);
        }
        app.manager.send(Command::JoystickButtons(app.button_actions.clone()));
        if settings.rtk_base_on {
            app.start_base(ctx);
        }
        app
    }

    fn cmd(&self, cmd: VehicleCmd) {
        if let Some(id) = self.active {
            self.manager.send(Command::Vehicle(id, cmd));
        }
    }

    fn notify(&mut self, text: impl Into<String>) {
        self.notice = Some((text.into(), Instant::now()));
    }

    /// The top bar: view tabs, the state of the active vehicle, its readouts and the map controls. When they do not
    /// fit in one row, the vehicle goes to a second row, and in a narrow window the map controls too. The second
    /// row wraps between its groups.
    fn top_bar(&mut self, ctx: &egui::Context, s: &Shared, vc: &VehicleCtx) {
        let width = ctx.content_rect().width() - 2.0 * theme::SPACE_4;
        let rows = Self::bar_rows(self.bar_widths, width);
        let mut w = self.bar_widths;
        let group = |ui: &mut egui::Ui, add: &mut dyn FnMut(&mut egui::Ui)| ui.horizontal(add).response.rect.width();
        theme::top_bar(ctx, |ui| {
            theme::bar_row(ui, false, |ui| {
                w[0] = group(ui, &mut |ui| self.bar_views(ui));
                if rows == BarRows::One {
                    w[1] = group(ui, &mut |ui| self.bar_status(ui, s, vc));
                    w[2] = group(ui, &mut |ui| self.bar_readouts(ui, s, vc));
                }
                if rows != BarRows::Narrow {
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        w[3] = group(ui, &mut |ui| self.bar_controls(ui, s));
                    });
                }
            });
            if rows != BarRows::One {
                theme::bar_row(ui, true, |ui| {
                    let line_start = ui.cursor().min.x;
                    // Each group goes to a new line when its width from the last frame does not fit any more.
                    let fit = |ui: &mut egui::Ui, width: f32| {
                        // In a wrapping layout, available_width() is the whole row, not the rest of the line.
                        let rest = ui.max_rect().right() - ui.cursor().min.x;
                        if ui.cursor().min.x > line_start && rest < width {
                            ui.end_row();
                        }
                    };
                    w[1] = group(ui, &mut |ui| self.bar_status(ui, s, vc));
                    fit(ui, self.bar_widths[2]);
                    w[2] = group(ui, &mut |ui| self.bar_readouts(ui, s, vc));
                    if rows == BarRows::Narrow {
                        fit(ui, self.bar_widths[3]);
                        w[3] = group(ui, &mut |ui| self.bar_controls(ui, s));
                    }
                });
            }
        });
        if w != self.bar_widths {
            if Self::bar_rows(w, width) != rows {
                ctx.request_discard("the top bar changes its rows");
            }
            self.bar_widths = w;
        }
    }

    /// Speaks what changed on each vehicle since the last frame. The state is followed also while speech is off,
    /// so that switching it on does not speak old events.
    fn announce(&mut self, s: &Shared) {
        self.speech_seen.retain(|id, _| s.vehicles.contains_key(id));
        let several = s.vehicles.len() > 1;
        for (id, c) in &s.vehicles {
            let name = several.then(|| format!("Vehicle {id}"));
            if let Some(before) = self.speech_seen.get(id)
                && self.speech_on
            {
                for phrase in speech::changes(before, &c.vehicle, name.as_deref()) {
                    self.speech.say(&phrase);
                }
            }
            self.speech_seen.insert(*id, speech::Seen::of(&c.vehicle));
        }
    }

    /// Clears everything the app keeps of these vehicles: the plan copied from them, the formation that uses
    /// them, the active vehicle and the speech state.
    fn forget_vehicles(&mut self, ids: &[u8]) {
        let gone = |id: &Option<u8>| id.is_some_and(|id| ids.contains(&id));
        if gone(&self.plan_rev.0) {
            self.plan.clear();
            self.fence.clear();
            self.rally.clear();
            self.plan_rev = (None, 0);
        }
        if gone(&self.active) {
            self.active = None;
        }
        if self.formation_vehicles.iter().any(gone) {
            for v in &mut self.formation_vehicles {
                if gone(v) {
                    *v = None;
                }
            }
            self.formation_uploaded = None;
            self.formation_plan = None;
        }
        if self
            .formation_flight
            .as_ref()
            .is_some_and(|f| f.ids.iter().any(|id| ids.contains(id)))
        {
            self.formation_flight = None;
        }
        self.speech_seen.retain(|id, _| !ids.contains(id));
    }

    /// Follows the vehicles that come and go, and selects the active vehicle. When the active vehicle loses its
    /// link while disarmed, a vehicle with link takes its place. One that was armed stays selected: its last
    /// position and state must stay on screen.
    fn follow_vehicles(&mut self, s: &Shared) {
        let gone: Vec<u8> = self
            .generations
            .iter()
            .filter(|(id, g)| s.vehicles.get(id).is_none_or(|c| c.generation != **g))
            .map(|(id, _)| *id)
            .collect();
        if !gone.is_empty() {
            self.forget_vehicles(&gone);
        }
        self.generations = s.vehicles.iter().map(|(id, c)| (*id, c.generation)).collect();

        let with_link = s
            .vehicles
            .iter()
            .find(|(_, c)| c.vehicle.connected())
            .map(|(id, _)| *id);
        let current = self.active.and_then(|id| s.vehicles.get(&id));
        let replace = match current {
            None => true,
            Some(c) => !c.vehicle.connected() && !c.vehicle.armed && !self.keep_lost && with_link.is_some(),
        };
        if replace {
            self.active = with_link.or_else(|| s.vehicles.keys().next().copied());
            self.keep_lost = false;
        }
    }

    fn bar_rows([views, status, readouts, controls]: [f32; 4], width: f32) -> BarRows {
        let gaps = 3.0 * theme::SPACE_4;
        if views + status + readouts + controls + gaps <= width {
            BarRows::One
        } else if views + controls + gaps <= width {
            BarRows::Two
        } else {
            BarRows::Narrow
        }
    }

    fn bar_views(&mut self, ui: &mut egui::Ui) {
        ui.label(RichText::new("Oxide").heading());
        ui.add_space(theme::SPACE_2);
        for (view, label) in [
            (View::Fly, "Fly"),
            (View::Plan, "Plan"),
            (View::Setup, "Setup"),
            (View::Params, "Parameters"),
            (View::Settings, "Settings"),
        ] {
            ui.selectable_value(&mut self.view, view, label);
        }
    }

    fn bar_status(&mut self, ui: &mut egui::Ui, s: &Shared, vc: &VehicleCtx) {
        let v = &vc.vehicle;
        ui.separator();
        if s.vehicles.len() > 1 {
            let current = self
                .active
                .map_or("No vehicle".to_string(), |id| format!("Vehicle {id}"));
            // Vehicles with link first, then the lost ones with the time since the last heartbeat.
            let mut order: Vec<(&u8, &VehicleCtx)> = s.vehicles.iter().collect();
            order.sort_by_key(|(id, c)| (!c.vehicle.connected(), **id));
            egui::ComboBox::from_id_salt("vehicle")
                .selected_text(current)
                .width(120.0)
                .show_ui(ui, |ui| {
                    for (id, other) in order {
                        let o = &other.vehicle;
                        let mut label = RichText::new(format!("Vehicle {id} ({})", o.firmware_name()));
                        if !o.connected() {
                            let lost = o.last_heartbeat.map_or(0, |t| t.elapsed().as_secs());
                            let ago = if lost < 120 {
                                format!("{lost} s")
                            } else {
                                format!("{} min", lost / 60)
                            };
                            label = RichText::new(format!("Vehicle {id} ({}), link lost {ago}", o.firmware_name()))
                                .color(theme::muted());
                        }
                        if ui.selectable_label(self.active == Some(*id), label).clicked() {
                            self.active = Some(*id);
                            self.keep_lost = !o.connected();
                        }
                    }
                });
        }
        match (v.connected(), v.armed) {
            (false, _) if v.target.is_some() => {
                theme::chip(ui, "LINK LOST", theme::warning());
                if let Some(id) = self.active
                    && ui
                        .small_button("Remove")
                        .on_hover_text("Remove this vehicle and all that the app keeps of it")
                        .clicked()
                {
                    self.manager.send(Command::Forget(id));
                }
            }
            (false, _) => theme::chip(ui, "NO VEHICLE", theme::muted()),
            (true, true) => theme::chip(ui, "ARMED", theme::caution()),
            (true, false) => theme::chip(ui, "DISARMED", theme::engaged()),
        }
        self.formation_chip(ui);
        if v.target.is_some() {
            let modes = v.modes();
            ui.add_enabled_ui(!modes.is_empty(), |ui| {
                egui::ComboBox::from_id_salt("mode")
                    .selected_text(v.mode_name())
                    .width(140.0)
                    .show_ui(ui, |ui| {
                        for (name, mode) in modes {
                            if ui.selectable_label(*mode == v.custom_mode, *name).clicked() {
                                self.cmd(VehicleCmd::SetMode(*mode));
                            }
                        }
                    });
            });
        }
    }

    fn bar_readouts(&mut self, ui: &mut egui::Ui, s: &Shared, vc: &VehicleCtx) {
        self.bar_radio(ui, s);
        self.bar_rc(ui, vc);
        let v = &vc.vehicle;
        if v.target.is_some() {
            ui.separator();
            ui.spacing_mut().item_spacing.x = theme::SPACE_4;
            let gps_color = if v.gps_fix as u8 >= 3 {
                theme::text()
            } else {
                theme::caution()
            };
            let gps = theme::clickable_readouts(ui, self.show_gps, "Show the vehicle GPS", |ui| {
                theme::readout(ui, "GPS", theme::data(v.gps_name()).color(gps_color));
                theme::readout(ui, "Satellites", theme::data(v.satellites.to_string()));
            });
            if gps {
                self.show_gps = !self.show_gps;
            }
            let bat_color = match v.battery_pct {
                Some(p) if p < 20 => theme::warning(),
                Some(p) if p < 35 => theme::caution(),
                _ => theme::text(),
            };
            let pct = v.battery_pct.map_or("—".into(), |p| format!("{p} %"));
            let (caption, volts) = battery::voltage_readout(v, self.cell_voltage, self.battery_cells);
            let battery = theme::clickable_readouts(ui, self.show_battery, "Show the battery", |ui| {
                theme::readout(ui, "Battery", theme::data(pct).color(bat_color));
                theme::readout(ui, caption, theme::data(volts));
            });
            if battery {
                self.show_battery = !self.show_battery;
            }
            theme::readout(ui, v.firmware_name(), theme::data(v.type_name()));
            ui.spacing_mut().item_spacing.x = theme::SPACE_2;
        }
    }

    fn bar_controls(&mut self, ui: &mut egui::Ui, s: &Shared) {
        let follow = ui.add_enabled(!self.map.following(), egui::Button::new("Follow vehicle"));
        if follow
            .on_hover_text("Keep the vehicle in the centre of the map")
            .clicked()
        {
            self.map.follow_vehicle();
        }
        let imagery = match self.map.source {
            Source::Satellite => "Satellite",
            Source::Street => "Street map",
        };
        ui.menu_button(imagery, |ui| {
            ui.selectable_value(&mut self.map.source, Source::Satellite, "Satellite");
            ui.selectable_value(&mut self.map.source, Source::Street, "Street map");
            ui.separator();
            if ui.button("Offline maps…").clicked() {
                self.show_offline = true;
                ui.close();
            }
        });
        self.link_button(ui, s);
        self.rtk_chip(ui);
    }

    /// A button that sends `action` only after a second click within the confirm window. Returns true when it
    /// sent the action.
    fn action_button(&mut self, ui: &mut egui::Ui, action: Action, enabled: bool) -> bool {
        let armed = self
            .confirm
            .is_some_and(|(a, t)| a == action && t.elapsed() < CONFIRM_WINDOW);
        let size = egui::vec2(ui.available_width(), theme::COMMAND_HEIGHT);
        // The confirm text is short, so that it fits the narrow columns of the Fly command panel.
        let (button, hint) = if armed {
            let text = RichText::new("Confirm?").color(egui::Color32::BLACK);
            (
                egui::Button::new(text).fill(theme::DARK.caution),
                format!("Click again to confirm: {}", action.label()),
            )
        } else {
            (egui::Button::new(action.label()), String::new())
        };
        let response = ui.add_enabled(enabled, button.wrap().min_size(size));
        let response = if armed { response.on_hover_text(hint) } else { response };
        if !response.clicked() {
            return false;
        }
        if !armed {
            self.confirm = Some((action, Instant::now()));
            return false;
        }
        self.confirm = None;
        if matches!(action, Action::ArmFormation | Action::StartFormation) {
            for id in self.formation_vehicles.iter().flatten() {
                let cmd = if action == Action::ArmFormation {
                    VehicleCmd::Arm(true)
                } else {
                    VehicleCmd::StartMission
                };
                self.manager.send(Command::Vehicle(*id, cmd));
            }
            if action == Action::StartFormation
                && let (Some(Ok(f)), [Some(a), Some(b), Some(c)]) = (&self.formation_plan, self.formation_vehicles)
            {
                self.formation_flight = Some(plan::FormationFlight::new(
                    f.clone(),
                    [a, b, c],
                    self.formation.max_speed,
                ));
            }
            return true;
        }
        self.cmd(match action {
            Action::Arm => VehicleCmd::Arm(true),
            Action::Disarm => VehicleCmd::Arm(false),
            Action::Takeoff => VehicleCmd::Takeoff(self.takeoff_alt),
            Action::Land => VehicleCmd::Land,
            Action::ReturnHome => VehicleCmd::ReturnHome,
            Action::StartMission => VehicleCmd::StartMission,
            Action::Reboot => VehicleCmd::Reboot { bootloader: false },
            Action::ArmFormation | Action::StartFormation => return true,
        });
        true
    }

    fn notice_card(&mut self, ctx: &egui::Context) {
        let Some((text, at)) = &self.notice else {
            return;
        };
        if at.elapsed() > Duration::from_secs(6) {
            self.notice = None;
            return;
        }
        let text = text.clone();
        theme::card(ctx, "notice", Align2::CENTER_BOTTOM, [0.0, -theme::EDGE], |ui| {
            ui.label(text)
        });
        ctx.request_repaint_after(Duration::from_millis(500));
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        #[cfg(all(debug_assertions, unix))]
        self.debug_requests(&ctx);
        self.video.begin_frame();
        let shared = Arc::clone(&self.manager.shared);
        let s = shared.lock().unwrap();

        // A close stops an ESC flash at its middle: Oxide waits only a short time for the session on exit.
        if s.esc.running.is_some() && ctx.input(|i| i.viewport().close_requested()) {
            ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            self.esc_error = Some("Oxide closes only after the ESC step. Wait until it is complete.".into());
        }
        self.follow_vehicles(&s);
        self.announce(&s);
        let empty = VehicleCtx::default();
        let vc = self.active.and_then(|id| s.vehicles.get(&id)).unwrap_or(&empty);
        if let Some(n) = &self.ntrip {
            let v = &vc.vehicle;
            // The altitude of the fallback position does not change the corrections of a virtual reference station.
            let fallback = self.ntrip_config.fallback.map(|(lat, lon)| (lat, lon, 0.0));
            n.set_position(v.position.map(|(lat, lon)| (lat, lon, v.alt_amsl_m)).or(fallback));
        }

        let formation_mission = matches!(&self.formation_plan, Some(Ok(f)) if f.missions.contains(&vc.vehicle_mission));
        if (self.active, vc.mission_rev) != self.plan_rev
            && (formation_mission
                || (vc.vehicle_mission != self.plan
                    && vc.vehicle_mission == mission::expand_splines(&self.plan, mission::SPLINE_STEP_M)))
        {
            // The plan keeps the route that the vehicle missions come from: the formation route, or the spline
            // waypoints that went to PX4 as a row of waypoints.
            self.plan_rev = (self.active, vc.mission_rev);
        }
        if (self.active, vc.mission_rev) != self.plan_rev {
            self.plan = vc.vehicle_mission.clone();
            self.fence = vc.vehicle_fence.clone();
            self.rally = vc.vehicle_rally.clone();
            self.plan_rev = (self.active, vc.mission_rev);
        }
        let fast = self.view == View::Setup && self.setup_tab == setup::Tab::Tuning && vc.vehicle.connected();
        if fast != self.fast_rates {
            self.fast_rates = fast;
            // 0 µs asks for the default rate again.
            let interval = if fast { FAST_RATE_US } else { 0.0 };
            let ids: &[f32] = match vc.vehicle.firmware {
                Firmware::ArduPilot => &[194.0], // PID_TUNING
                _ => &[30.0, 83.0],              // ATTITUDE, ATTITUDE_TARGET
            };
            for id in ids {
                self.cmd(VehicleCmd::Command(
                    MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
                    [*id, interval, 0.0, 0.0, 0.0, 0.0, 0.0],
                ));
            }
        }
        self.formation_sync(&s);
        if self.confirm.is_some_and(|(_, t)| t.elapsed() >= CONFIRM_WINDOW) {
            self.confirm = None;
        }
        if self.confirm.is_some() {
            ctx.request_repaint_after(Duration::from_millis(250));
        }

        let markers: Vec<map::VehicleMarker> = s
            .vehicles
            .iter()
            .map(|(id, c)| map::VehicleMarker {
                vehicle: &c.vehicle,
                system: *id,
                active: Some(*id) == self.active,
            })
            .collect();
        let editing = self.view == View::Plan;
        let mut fly = [
            vc.vehicle_mission.clone(),
            vc.vehicle_fence.clone(),
            vc.vehicle_rally.clone(),
        ];
        let surveying = editing && self.plan_layer == map::Layer::Survey;
        let survey_lines = if surveying {
            let area: Vec<(f64, f64)> = self.survey_area.iter().map(|it| (it.lat, it.lon)).collect();
            mission::survey(&area, self.survey, self.plan_alt)
        } else {
            Vec::new()
        };
        self.formation_plan =
            (editing && self.plan_layer == map::Layer::Formation).then(|| match &self.formation_uploaded {
                // The uploaded formation stays while the vehicles fly it or still stand at its start points. After
                // a flight, the next upload starts from where the vehicles are.
                Some((plan, set, f))
                    if *plan == self.plan
                        && *set == self.formation
                        && (0..3).all(|k| {
                            let v = self.formation_vehicles[k].and_then(|id| s.vehicles.get(&id));
                            v.is_none_or(|c| {
                                c.vehicle.armed || c.vehicle.position.is_none_or(|p| formation::at_start(f, k, p))
                            })
                        }) =>
                {
                    Ok(f.clone())
                }
                _ => {
                    let start = |id: Option<u8>| id.and_then(|id| s.vehicles.get(&id)?.vehicle.position);
                    formation::plan(&self.plan, self.formation, self.formation_vehicles.map(start))
                }
            });
        let formation_paths = match &self.formation_plan {
            Some(Ok(f)) => f.paths.to_vec(),
            // A refused route still shows with the curve of the formation.
            Some(Err(_)) => {
                let (_, samples) = formation::leader_path(&self.plan, self.formation);
                vec![samples.into_iter().map(|p| (p.0, p.1)).collect()]
            }
            None => Vec::new(),
        };
        let rtk_points = self.rtk_points();
        let layers = if editing {
            map::Layers {
                mission: &mut self.plan,
                fence: &mut self.fence,
                rally: &mut self.rally,
                survey: if surveying { &mut self.survey_area } else { &mut [] },
                survey_lines: &survey_lines,
                formation: &formation_paths,
                points: &rtk_points,
            }
        } else {
            let [mission, fence, rally] = &mut fly;
            map::Layers {
                mission,
                fence,
                rally,
                survey: &mut [],
                survey_lines: &[],
                formation: &[],
                points: &rtk_points,
            }
        };
        let edit = editing.then_some(self.plan_layer);
        if let Some((lat, lon)) = self.map.show(ui, &markers, &s.traffic, layers, edit) {
            self.add_plan_item(lat, lon, vc);
        }
        if matches!(self.view, View::Params | View::Setup | View::Settings) {
            ui.painter()
                .rect_filled(ui.max_rect(), 0, egui::Color32::from_black_alpha(110));
        }

        // Escape goes back to the map, unless a text field or a list uses it.
        // egui takes the focus from a text field on Escape before this check, so the parameter edit is checked.
        if self.view != View::Fly
            && self.param_edit.is_none()
            && !self.erase_logs_dialog
            && ctx.input(|i| i.key_pressed(egui::Key::Escape))
            && !ctx.egui_wants_keyboard_input()
            && !ctx.any_popup_open()
            && !self.popup_was_open
        {
            self.view = View::Fly;
        }
        self.top_bar(&ctx, &s, vc);
        self.follow_param_owner(vc);
        match self.view {
            View::Fly => self.fly(&ctx, vc),
            View::Plan => self.plan_panel(&ctx, &s, vc),
            View::Setup => self.setup_panel(&ctx, &s, vc),
            View::Params => self.params_panel(&ctx, vc),
            View::Settings => self.settings_panel(&ctx, &s, vc),
        }
        self.video_window(&ctx);
        self.messages_window(&ctx, &vc.vehicle);
        if self.show_links {
            self.links_window(&ctx, &s, &vc.vehicle);
        }
        if self.show_gps {
            self.gps_window(&ctx, &vc.vehicle);
        }
        if self.show_battery {
            self.battery_window(&ctx, &vc.vehicle);
        }
        if self.show_radio {
            self.radio_window(&ctx, &s);
        }
        if self.show_rc {
            self.rc_window(&ctx, vc);
        }
        if self.log_view.open {
            self.log_window(&ctx, &s);
        }
        self.poll_review(&ctx);
        if self.show_inspector {
            self.inspector_window(&ctx, &s);
        }
        if self.show_offline {
            self.offline_window(&ctx);
        }
        self.notice_card(&ctx);
        // egui closes a list on Escape before the check above can see it.
        self.popup_was_open = ctx.any_popup_open();
        // An edit that is not on screen (other view, tab or vehicle) would keep Escape from the views.
        if !std::mem::take(&mut self.param_edit_drawn) {
            self.param_edit = None;
        }
    }

    /// Closes all links before the app ends, so that the serial ports are free for other programs at once.
    fn on_exit(&mut self) {
        // A running ESC read or write ends before the pass-through closes.
        self.manager.shutdown(std::time::Duration::from_secs(10));
    }

    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        let s = self.manager.shared.lock().unwrap();
        let settings = Settings {
            links: s.links.iter().filter(|l| !l.auto).map(|l| l.kind.clone()).collect(),
            autoconnect_usb: s.autoconnect_usb,
            udp_listen: s.udp_listen,
            satellite: self.map.source == Source::Satellite,
            takeoff_alt: self.takeoff_alt,
            plan_alt: self.plan_alt,
            video_collapsed: self.video_collapsed,
            video_info: self.video_info,
            messages_collapsed: self.messages_collapsed,
            message_times: self.message_times,
            ntrip: self.ntrip_config.clone(),
            ntrip_profiles: self.ntrip_profiles.clone(),
            ntrip_on: self.ntrip.is_some(),
            rtk_base: self.base_config.clone(),
            rtk_base_on: self.base.is_some(),
            joystick_buttons: self.button_actions.clone(),
            instruments: self.instruments.clone(),
            speech: self.speech_on,
            light: self.look == theme::Look::Bright,
            glass: self.look == theme::Look::Glass,
            distance: self.distance,
            speed: self.speed,
            cell_voltage: self.cell_voltage,
            battery_cells: self.battery_cells,
            video: self.video_config.clone(),
        };
        if let Ok(json) = serde_json::to_string(&settings) {
            storage.set_string(SETTINGS_KEY, json);
        }
    }
}
