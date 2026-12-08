//! Setup, ESC: experimental AM32 and BLHeli_S settings through the ArduPilot pass-through, laid out as their
//! configurators.

use eframe::egui::{self, RichText};

use super::{App, theme};
use crate::esc::{self, EscInfo, Field, Job, Kind};
use crate::manager::{Command, Shared, VehicleCtx};
use crate::vehicle::Firmware;

/// The edit of one ESC.
#[derive(Default)]
pub(super) struct EscEdit {
    /// The block as read. A new read or a write replaces it and the edit.
    base: Vec<u8>,
    block: Vec<u8>,
    selected: bool,
    /// The startup tune as RTTTL text, and why the text is not a tune.
    tune_text: String,
    tune_error: Option<String>,
}

impl EscEdit {
    fn new(settings: &[u8]) -> EscEdit {
        EscEdit {
            base: settings.to_vec(),
            block: settings.to_vec(),
            selected: esc::editable(settings).is_ok(),
            tune_text: crate::tune::decode(esc::tune(settings)),
            tune_error: None,
        }
    }

    fn discard(&mut self) {
        let selected = self.selected;
        *self = EscEdit::new(&self.base);
        self.selected = selected;
    }

    /// Puts the tune of `text` into the block, or keeps the error. The text as read gives the bytes as read: a new
    /// conversion of it can differ in its bytes, which would cause a write that changes nothing that you can hear.
    fn set_tune(&mut self, text: &str) {
        let read = esc::tune(&self.base);
        let bytes = match text == crate::tune::decode(read) {
            true => read.try_into().map_err(|_| "The settings block is short.".to_string()),
            false => crate::tune::encode(text),
        };
        self.put_tune(text, bytes);
    }

    fn put_tune(&mut self, text: &str, bytes: Result<[u8; crate::tune::LEN], String>) {
        self.tune_text = text.to_string();
        match bytes {
            Ok(bytes) => {
                self.block = esc::with_tune(&self.block, &bytes);
                self.tune_error = None;
            }
            Err(e) => self.tune_error = Some(e),
        }
    }
}

const USB: &str = "Connect the flight controller by USB. The ESC pass-through does not work through a telemetry radio.";
const DISARM: &str = "Disarm the vehicle.";

impl App {
    pub(super) fn esc_tab(&mut self, ui: &mut egui::Ui, sh: &Shared, s: &VehicleCtx) {
        ui.horizontal(|ui| {
            ui.label(RichText::new("ESC settings").strong());
            theme::chip(ui, "EXPERIMENTAL", theme::caution());
        });
        ui.label(theme::caption(
            "Reads and writes the settings of AM32, BLHeli_S and Bluejay ESCs through the flight controller. ArduPilot and Betaflight, by USB.",
        ));
        let running = sh.esc.running.is_some();
        // A Betaflight board has no MAVLink target. It is the active vehicle.
        let system = s.vehicle.target.map(|t| t.system).or(self.active);
        let connected = sh.esc.connected.is_some() && sh.esc.connected == system;
        // A write needs an open session that does nothing else.
        let ready = connected && !running;
        let mut can_connect = false;
        if !connected && !running {
            match self.esc_checks(ui, sh, s) {
                Some(r) => can_connect = r && sh.esc.connected.is_none(),
                None => return,
            }
        }
        let escs = &sh.esc.escs;
        self.sync_esc_edits(escs);
        // A mix of firmwares or settings layouts gets no change: a setting can mean another thing on each.
        let mismatch = (!escs.is_empty()).then(|| esc::mismatch(escs)).flatten();
        let can_change = ready && mismatch.is_none();
        if mismatch.is_some() {
            self.esc_edit.iter_mut().for_each(|e| e.selected = false);
        }
        let jobs: Vec<_> = escs
            .iter()
            .zip(&self.esc_edit)
            .filter(|(_, e)| e.block != e.base)
            .filter_map(|(esc, e)| esc.as_ref().ok().map(|esc| Job::edit(esc, e.block.clone())))
            .collect();
        ui.horizontal(|ui| {
            if connected {
                if ui.add_enabled(!running, egui::Button::new("Disconnect")).clicked() {
                    self.manager.send(Command::EscDisconnect);
                }
                if ui.add_enabled(ready, egui::Button::new("Read again")).clicked() {
                    self.esc_error = None;
                    self.manager.send(Command::ReadEscs);
                }
            } else if ui.add_enabled(can_connect, theme::primary("Connect")).clicked()
                && let Some(system) = system
            {
                self.esc_error = None;
                // The confirmation is for one session.
                self.esc_confirmed = false;
                self.manager.send(Command::EscConnect(system));
            }
        });
        let tune_error = self.esc_edit.iter().any(|e| e.tune_error.is_some());
        ui.horizontal(|ui| {
            if ui
                .add_enabled(
                    can_change && !jobs.is_empty() && !tune_error,
                    egui::Button::new("Write"),
                )
                .clicked()
            {
                match jobs.into_iter().collect::<Result<Vec<_>, _>>() {
                    Ok(jobs) => {
                        self.esc_error = None;
                        self.manager.send(Command::WriteEscs(jobs));
                    }
                    Err(e) => self.esc_error = Some(e),
                }
            }
            let changed = self.esc_edit.iter().any(|e| e.block != e.base);
            if ui
                .add_enabled(!running && changed, egui::Button::new("Discard changes"))
                .clicked()
            {
                self.esc_edit.iter_mut().for_each(EscEdit::discard);
            }
            ui.separator();
            let config = esc::configuration(escs);
            if ui
                .add_enabled(
                    !running && !escs.is_empty() && config.is_ok(),
                    egui::Button::new("Save configuration…"),
                )
                .on_hover_text("Saves the settings of all ESCs as they were read, in one file.")
                .clicked()
                && let Ok(file) = config
            {
                self.esc_error = save_configuration(escs, &file).err().filter(|e| !e.is_empty());
            }
            if ui
                .add_enabled(
                    can_change && !escs.is_empty(),
                    egui::Button::new("Restore configuration…"),
                )
                .on_hover_text("Writes a saved configuration to all ESCs.")
                .clicked()
            {
                match pick_backup("Restore all ESCs").and_then(|file| esc::restore_all(escs, &file)) {
                    Ok(jobs) => {
                        self.esc_error = None;
                        self.manager.send(Command::WriteEscs(jobs));
                    }
                    Err(e) => self.esc_error = (!e.is_empty()).then_some(e),
                }
            }
        });
        self.esc_status(ui, sh);
        if let Some(m) = &mismatch {
            ui.label(
                RichText::new(format!(
                    "⚠ Oxide changes no settings until all ESCs are read and have the same firmware and settings \
                     layout. {m}."
                ))
                .color(theme::caution()),
            );
            if ui.button("Open ESC firmware").clicked() {
                self.setup_tab = super::setup::Tab::EscFirmware;
            }
        }
        if connected || running {
            ui.label(theme::caption(
                "MAVLink pauses while the ESCs are connected, so the vehicle shows as lost. The ESCs load written \
                 settings at the next power cycle.",
            ));
        }
        if escs.is_empty() {
            return;
        }
        ui.add_space(theme::SPACE_4);
        let tunes = escs.iter().any(|e| e.as_ref().is_ok_and(|e| esc::tunes(&e.settings)));
        if tunes {
            ui.horizontal(|ui| {
                ui.selectable_value(&mut self.esc_tunes, false, "Settings");
                ui.selectable_value(&mut self.esc_tunes, true, "Startup tune");
            });
            ui.add_space(theme::SPACE_2);
        }
        if self.esc_tunes && tunes {
            ui.add_enabled_ui(can_change, |ui| self.esc_tune_editor(ui));
            return;
        }
        let restore = ui
            .add_enabled_ui(can_change, |ui| self.esc_cards(ui, escs, can_change))
            .inner;
        if let Some(job) = restore {
            self.manager.send(Command::WriteEscs(vec![job]));
        }
        if self.esc_edit.iter().any(|e| e.selected) {
            ui.add_enabled_ui(can_change, |ui| self.esc_groups(ui));
        } else if !escs
            .iter()
            .any(|e| e.as_ref().is_ok_and(|e| esc::editable(&e.settings).is_ok()))
        {
            esc_table(ui, escs);
        }
    }

    /// The step that runs, and the result of the last step or the refusal before it.
    fn esc_status(&self, ui: &mut egui::Ui, sh: &Shared) {
        if let Some(step) = &sh.esc.running {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label(step);
            });
        }
        match (&self.esc_error, &sh.esc.outcome) {
            (Some(e), _) | (None, Some(Err(e))) => {
                ui.label(RichText::new(format!("⚠ {e}")).color(theme::warning()));
            }
            (None, Some(Ok(text))) => {
                ui.label(RichText::new(text).color(theme::engaged()));
            }
            (None, None) => {}
        }
    }

    /// Setup, ESC firmware: flashes BLHeli_S and Bluejay files into SiLabs ESCs of the session of the ESC tab.
    pub(super) fn esc_firmware_tab(&mut self, ui: &mut egui::Ui, sh: &Shared) {
        ui.horizontal(|ui| {
            ui.label(RichText::new("ESC firmware").strong());
            theme::chip(ui, "HIGHLY EXPERIMENTAL", theme::warning());
            theme::chip(ui, "DANGEROUS", theme::warning());
        });
        ui.label(
            RichText::new(
                "⚠ A wrong or interrupted flash can make an ESC unserviceable or burn it. Flash only an ESC that you \
                 can replace, with the propellers removed. Do not disconnect the battery or USB during the flash.",
            )
            .color(theme::warning()),
        );
        ui.label(theme::caption(
            "Flashes BLHeli_S and Bluejay release files (.hex) into SiLabs ESCs (EFM8) through the flight controller. \
             Oxide flashes only a file whose layout and MCU tags agree with the ESC, saves the whole flash first and \
             never writes the bootloader. The settings go back to the defaults of the firmware. Release files: \
             github.com/bird-sanctuary/bluejay (Bluejay), github.com/bitdump/BLHeli (BLHeli_S 16.7).",
        ));
        ui.add_space(theme::SPACE_2);
        let running = sh.esc.running.is_some();
        if sh.esc.connected.is_none() && !running {
            ui.label(theme::caption("Connect the ESCs in the ESC tab first."));
            if ui.button("Open the ESC tab").clicked() {
                self.setup_tab = super::setup::Tab::Esc;
            }
            return;
        }
        let ready = sh.esc.connected.is_some() && !running;
        ui.horizontal(|ui| {
            if ui
                .add_enabled(!running, egui::Button::new("Choose a HEX file…"))
                .clicked()
            {
                match pick_hex() {
                    Ok(file) => {
                        self.esc_error = None;
                        self.esc_flash = EscFlash {
                            file: Some(file),
                            ..EscFlash::default()
                        };
                    }
                    Err(e) => self.esc_error = (!e.is_empty()).then_some(e),
                }
            }
            if let Some((name, _)) = &self.esc_flash.file {
                ui.label(theme::data(name.clone()));
            }
        });
        self.esc_status(ui, sh);
        let Some((name, text)) = self.esc_flash.file.clone() else {
            return;
        };
        ui.add_space(theme::SPACE_2);
        let mut flash = None;
        // The ESCs that do not have the firmware and settings layout of the file.
        let mut others = Vec::new();
        let confirmed = self.esc_flash.confirmed;
        egui::Grid::new("esc_firmware")
            .num_columns(4)
            .spacing(super::setup::GRID)
            .striped(true)
            .show(ui, |ui| {
                for label in ["", "Now", "The file", ""] {
                    ui.label(RichText::new(label).strong());
                }
                ui.end_row();
                for (i, esc) in sh.esc.escs.iter().enumerate() {
                    ui.label(format!("ESC {}", i + 1));
                    let Ok(esc) = esc else {
                        others.push((i + 1).to_string());
                        ui.label(theme::caption("Not read"));
                        ui.end_row();
                        continue;
                    };
                    let now = esc::version_text(&esc.settings).map_or("Unknown firmware".into(), |(f, _)| f);
                    let layout = esc.file_name.as_deref().unwrap_or("no layout tag");
                    ui.label(theme::data(format!("{now}, {layout}")));
                    let fw = self.esc_flash.parsed(esc.signature, &name, &text);
                    let check = fw.and_then(|fw| match esc.file_name.as_deref() == Some(fw.layout.as_str()) {
                        true => Ok(fw),
                        false => Err(format!("The file is for {}, the ESC is {layout}.", fw.layout)),
                    });
                    if check
                        .as_ref()
                        .map_or(true, |fw| fw.version() != esc::version_text(&esc.settings))
                    {
                        others.push((i + 1).to_string());
                    }
                    match &check {
                        Ok(fw) => ui.label(theme::data(format!("{}, {}", fw.name(), fw.layout))),
                        Err(e) => ui.label(RichText::new(format!("⚠ {e}")).color(theme::caution())),
                    };
                    let can = ready && confirmed && check.is_ok();
                    if ui
                        .add_enabled(can, theme::primary(&format!("Flash ESC {}", i + 1)))
                        .clicked()
                        && let Ok(fw) = check
                    {
                        flash = Some((i as u8, fw.clone()));
                    }
                    ui.end_row();
                }
            });
        if !others.is_empty() && sh.esc.escs.len() > 1 {
            ui.label(
                RichText::new(format!(
                    "⚠ Flash all ESCs with this file. Until all ESCs have the same firmware and settings layout, \
                     the ESC tab changes no settings. Not yet: ESC {}.",
                    others.join(", ")
                ))
                .color(theme::caution()),
            );
        }
        ui.add_space(theme::SPACE_2);
        ui.checkbox(
            &mut self.esc_flash.confirmed,
            "I accept that this flash can make the ESC unserviceable or burn it. The propellers are removed.",
        );
        if let Some((index, fw)) = flash {
            // Each flash needs its own confirmation.
            self.esc_flash.confirmed = false;
            self.esc_error = None;
            self.manager.send(Command::FlashEsc(index, Box::new(fw)));
        }
    }

    /// The conditions for a session. Returns if a session can start, or None when this vehicle has no pass-through.
    fn esc_checks(&mut self, ui: &mut egui::Ui, sh: &Shared, s: &VehicleCtx) -> Option<bool> {
        let usb = sh.on_usb(s.link);
        match s.vehicle.firmware {
            Firmware::ArduPilot => {}
            Firmware::Betaflight => {
                theme::section(ui, "Before you start");
                return Some(self.esc_confirm(ui, &[(!usb, USB), (s.vehicle.armed, DISARM)]));
            }
            _ => {
                ui.label(theme::caption("PX4 has no ESC pass-through."));
                return None;
            }
        }
        let param = |n: &str| s.params.params.get(n).map(|p| p.value);
        let enabled =
            param("SERVO_BLH_AUTO").is_some_and(|v| v != 0.0) || param("SERVO_BLH_MASK").is_some_and(|v| v != 0.0);
        theme::section(ui, "Before you start");
        let docs = self.param_docs(ui.ctx(), s).0;
        egui::Grid::new("esc_setup")
            .num_columns(2)
            .spacing(super::setup::GRID)
            .show(ui, |ui| {
                for (name, label) in [
                    ("SERVO_BLH_AUTO", "Pass-through to the motors"),
                    ("SERVO_BLH_PORT", "Port"),
                ] {
                    if s.params.params.contains_key(name) {
                        ui.label(label).on_hover_text(name);
                        self.doc_value(ui, s, docs.as_deref(), name);
                        ui.end_row();
                    }
                }
            });
        if !s.params.params.contains_key("SERVO_BLH_AUTO") && !s.params.params.contains_key("SERVO_BLH_MASK") {
            ui.label(theme::caption(
                "This firmware has no ESC pass-through: it has no SERVO_BLH parameters.",
            ));
            return None;
        }
        let problems = [
            (!usb, USB),
            (
                !enabled,
                "Set the pass-through to the motors, write it and reboot the vehicle.",
            ),
            (s.vehicle.armed, DISARM),
        ];
        Some(self.esc_confirm(ui, &problems))
    }

    /// Shows the problems and the confirmation. True when the session can start.
    fn esc_confirm(&mut self, ui: &mut egui::Ui, problems: &[(bool, &str)]) -> bool {
        for (_, text) in problems.iter().filter(|(p, _)| *p) {
            ui.label(RichText::new(format!("⚠ {text}")).color(theme::caution()));
        }
        ui.add_space(theme::SPACE_2);
        ui.checkbox(
            &mut self.esc_confirmed,
            "The propellers are removed and the battery stays connected. I accept that the motors stop and the \
             telemetry pauses until I disconnect.",
        );
        self.esc_confirmed && problems.iter().all(|(p, _)| !p)
    }

    /// Starts a new edit for each ESC whose block is new.
    fn sync_esc_edits(&mut self, escs: &[Result<EscInfo, String>]) {
        self.esc_edit.resize_with(escs.len(), EscEdit::default);
        for (edit, esc) in self.esc_edit.iter_mut().zip(escs) {
            let settings = esc.as_ref().map_or(&[][..], |e| &e.settings[..]);
            if edit.base != settings {
                *edit = EscEdit::new(settings);
            }
        }
    }

    /// One card for each ESC, as in the AM32 configurator. Returns a restore that the user started.
    fn esc_cards(&mut self, ui: &mut egui::Ui, escs: &[Result<EscInfo, String>], ready: bool) -> Option<Job> {
        let mut restore = None;
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = egui::vec2(theme::SPACE_2, theme::SPACE_2);
            for (i, (esc, edit)) in escs.iter().zip(&mut self.esc_edit).enumerate() {
                let stroke = match edit.selected {
                    true => theme::command(),
                    false => theme::hairline(),
                };
                egui::Frame::new()
                    .stroke(egui::Stroke::new(1.0, stroke))
                    .corner_radius(theme::RADIUS_CONTROL)
                    .inner_margin(theme::SPACE_2)
                    .show(ui, |ui| {
                        ui.set_width(theme::ESC_CARD);
                        ui.vertical(|ui| {
                            let title = RichText::new(format!("ESC {}", i + 1)).strong();
                            let info = match esc {
                                Ok(info) => info,
                                Err(e) => {
                                    ui.label(title);
                                    ui.label(RichText::new(format!("⚠ {e}")).color(theme::warning()));
                                    return;
                                }
                            };
                            let editable = esc::editable(&info.settings);
                            ui.add_enabled(editable.is_ok(), egui::Checkbox::new(&mut edit.selected, title));
                            ui.add(
                                egui::Label::new(theme::caption(info.file_name.clone().unwrap_or_default())).extend(),
                            );
                            if let Some((firmware, layout)) = esc::version_text(&info.settings) {
                                ui.label(theme::data(firmware));
                                ui.label(theme::caption(layout));
                            }
                            match editable {
                                Ok(()) => {
                                    for f in esc::per_esc(&info.settings) {
                                        let mut v = edit.block[f.offset];
                                        let changed = match f.kind {
                                            Kind::Switch => {
                                                let mut on = v == 1;
                                                let c = ui
                                                    .horizontal(|ui| {
                                                        ui.spacing_mut().item_spacing.x = theme::SPACE_1;
                                                        let c = help(ui.checkbox(&mut on, f.label), f).changed();
                                                        help_mark(ui, f);
                                                        c
                                                    })
                                                    .inner;
                                                v = u8::from(on);
                                                c
                                            }
                                            _ => {
                                                field_label(ui, theme::caption(f.label), f);
                                                control(ui, i, f, &mut v)
                                            }
                                        };
                                        if changed {
                                            edit.block[f.offset] = v;
                                        }
                                    }
                                }
                                Err(e) => {
                                    ui.label(theme::caption(e).color(theme::caution()));
                                }
                            }
                            if esc::has_tune(&info.settings) {
                                ui.label(theme::caption("Startup tune set"));
                            }
                            ui.horizontal(|ui| {
                                if ui.add_enabled(ready, egui::Button::new("Restore…")).clicked() {
                                    restore = Some(
                                        pick_backup(&format!("Restore ESC {}", i + 1))
                                            .and_then(|file| Job::restore(info, file)),
                                    );
                                }
                                if edit.block != edit.base {
                                    theme::chip(ui, "Changed", theme::caution());
                                }
                            });
                        });
                    });
            }
        });
        match restore? {
            Ok(job) => {
                self.esc_error = None;
                Some(job)
            }
            Err(e) => {
                self.esc_error = (!e.is_empty()).then_some(e);
                None
            }
        }
    }

    /// The startup tune of each ESC as RTTTL text, as in the AM32 configurator. Only the tune bytes of the block change.
    fn esc_tune_editor(&mut self, ui: &mut egui::Ui) {
        ui.label(theme::caption(
            "RTTTL text, for example Tune:d=8,o=5,b=140:c,e,g,2c6. Notes from D3 to D7. Empty text gives the default \
             beeps of AM32; Bluejay then plays no melody. Each ESC plays its tune at the beep volume when it starts.",
        ));
        let editable: Vec<usize> = (0..self.esc_edit.len())
            .filter(|i| esc::editable(&self.esc_edit[*i].base).is_ok() && esc::tunes(&self.esc_edit[*i].base))
            .collect();
        let Some(&first) = editable.first() else {
            ui.label(theme::caption("Oxide changes no ESC of this vehicle."));
            return;
        };
        ui.horizontal(|ui| {
            egui::ComboBox::from_id_salt("tune_preset")
                .selected_text("Preset")
                .show_ui(ui, |ui| {
                    for (name, voices) in crate::tune::presets() {
                        if ui.selectable_label(false, name).clicked() {
                            self.set_tunes(&editable, &voices);
                        }
                    }
                });
            if ui
                .button("Load…")
                .on_hover_text("Loads the tunes of all ESCs from a file.")
                .clicked()
            {
                self.tune_tab_error = load_tunes().map(|voices| self.set_tunes(&editable, &voices)).err();
            }
            if ui
                .button("Save…")
                .on_hover_text("Saves the tunes of all ESCs in a file.")
                .clicked()
            {
                let voices: Vec<&str> = editable.iter().map(|i| self.esc_edit[*i].tune_text.as_str()).collect();
                self.tune_tab_error = save_tunes(&voices).err();
            }
            if ui.button("Play all").clicked() {
                let tunes: Vec<Vec<u8>> = editable
                    .iter()
                    .map(|i| esc::tune(&self.esc_edit[*i].block).to_vec())
                    .collect();
                self.preview(&tunes);
            }
            match self.tune_preview.as_ref().map(crate::synth::Playing::left) {
                Some(left) if left.is_zero() => self.tune_preview = None,
                Some(left) => {
                    ui.ctx().request_repaint_after(left);
                    if ui.button("Stop").clicked() {
                        self.tune_preview = None;
                    }
                }
                None => {}
            }
        });
        if let Some(e) = self.tune_tab_error.as_ref().filter(|e| !e.is_empty()) {
            ui.label(RichText::new(format!("⚠ {e}")).color(theme::warning()));
        }
        if ui.checkbox(&mut self.esc_same_tune, "Same tune on all ESCs").changed() && self.esc_same_tune {
            let text = self.esc_edit[first].tune_text.clone();
            self.same_tune(&editable, &text);
        }
        for &i in &editable {
            ui.add_space(theme::SPACE_2);
            let play = ui
                .horizontal(|ui| {
                    ui.label(RichText::new(format!("ESC {}", i + 1)).strong());
                    let edit = &self.esc_edit[i];
                    if esc::tune(&edit.block) != esc::tune(&edit.base) {
                        theme::chip(ui, "Changed", theme::caution());
                    }
                    ui.small_button("Play").clicked()
                })
                .inner;
            if play {
                let tune = esc::tune(&self.esc_edit[i].block).to_vec();
                self.preview(&[tune]);
            }
            let edit = &mut self.esc_edit[i];
            let mut text = edit.tune_text.clone();
            let field = egui::TextEdit::multiline(&mut text)
                .desired_rows(2)
                .desired_width(f32::INFINITY)
                .hint_text("Default beeps")
                // 128 bytes hold about 500 characters of RTTTL. The limit stops a large paste.
                .char_limit(2000);
            let changed = ui.add_enabled(!self.esc_same_tune || i == first, field).changed();
            if let Some(e) = &edit.tune_error {
                ui.label(RichText::new(format!("⚠ {e}")).color(theme::warning()));
            }
            if changed {
                match self.esc_same_tune {
                    true => self.same_tune(&editable, &text),
                    false => self.esc_edit[i].set_tune(&text),
                }
            }
        }
    }

    /// Plays the tune blocks together on the speakers of the computer. A new preview stops the last one.
    fn preview(&mut self, tunes: &[Vec<u8>]) {
        self.tune_preview = None;
        match crate::synth::play(tunes) {
            Ok(p) => (self.tune_preview, self.tune_tab_error) = (Some(p), None),
            Err(e) => self.tune_tab_error = Some(format!("Preview: {e}")),
        }
    }

    /// Gives ESC k of `escs` voice k. With more ESCs than voices, the voices repeat.
    fn set_tunes(&mut self, escs: &[usize], voices: &[impl AsRef<str>]) {
        self.esc_same_tune = false;
        for (k, &i) in escs.iter().enumerate() {
            self.esc_edit[i].set_tune(voices[k % voices.len()].as_ref());
        }
    }

    /// Gives all `escs` the tune of `text`, with the bytes of the first ESC.
    fn same_tune(&mut self, escs: &[usize], text: &str) {
        let Some((&first, others)) = escs.split_first() else {
            return;
        };
        let source = &mut self.esc_edit[first];
        source.set_tune(text);
        let bytes = match &source.tune_error {
            Some(e) => Err(e.clone()),
            None => esc::tune(&source.block)
                .try_into()
                .map_err(|_| "The settings block is short.".to_string()),
        };
        others
            .iter()
            .for_each(|i| self.esc_edit[*i].put_tune(text, bytes.clone()));
    }

    /// The settings groups of the AM32 configurator. The controls show the first selected ESC, and an edit goes to
    /// all selected ESCs.
    fn esc_groups(&mut self, ui: &mut egui::Ui) {
        let selected: Vec<usize> = (0..self.esc_edit.len())
            .filter(|i| self.esc_edit[*i].selected)
            .collect();
        let Some(&first) = selected.first() else {
            return;
        };
        let shown = self.esc_edit[first].block.clone();
        // Only the settings that all selected ESCs have, so that an edit cannot fail at the write.
        // AM32 and BLHeli_S use the same offsets for other settings, thus the label must be the same too.
        let same = |a: &Field, b: &Field| a.offset == b.offset && a.label == b.label;
        let applies: Vec<&Field> = esc::fields(&shown)
            .filter(|o| {
                selected
                    .iter()
                    .all(|i| esc::fields(&self.esc_edit[*i].block).any(|f| same(f, o)))
            })
            .collect();
        if applies.is_empty() {
            ui.label(theme::caption(
                "The selected ESCs have no settings in common. Select only ESCs with the same firmware.",
            ));
            return;
        }
        ui.spacing_mut().slider_width = theme::SETTING_SLIDER;
        for (title, fields) in esc::groups(&shown) {
            let fields: Vec<&Field> = fields.iter().filter(|f| applies.iter().any(|a| same(a, f))).collect();
            if fields.is_empty() {
                continue;
            }
            theme::section(ui, title);
            egui::Grid::new(title)
                .num_columns(3)
                .spacing(super::setup::GRID)
                .show(ui, |ui| {
                    for f in fields {
                        let mut v = shown[f.offset];
                        let changed = selected.iter().any(|i| {
                            let e = &self.esc_edit[*i];
                            e.block[f.offset] != e.base[f.offset]
                        });
                        let label = RichText::new(f.label);
                        field_label(ui, if changed { label.color(theme::command()) } else { label }, f);
                        let edited = ui
                            .add_enabled_ui(!esc::ignored(f.offset, &shown), |ui| control(ui, usize::MAX, f, &mut v))
                            .inner;
                        let differs: Vec<String> = selected
                            .iter()
                            .filter(|i| self.esc_edit[**i].block[f.offset] != shown[f.offset])
                            .map(|i| (i + 1).to_string())
                            .collect();
                        match differs.is_empty() {
                            true => ui.label(""),
                            false => ui.label(
                                theme::caption(format!("Different on ESC {}", differs.join(", ")))
                                    .color(theme::caution()),
                            ),
                        };
                        if edited {
                            selected.iter().for_each(|i| self.esc_edit[*i].block[f.offset] = v);
                        }
                        ui.end_row();
                    }
                });
        }
    }
}

/// The control of a setting. True when the user changed the value. `id` (the ESC card) keeps the controls apart.
/// Shows the help of the setting while the pointer is on `r`, also when the control is disabled.
fn help(r: egui::Response, f: &Field) -> egui::Response {
    r.on_hover_text(f.help).on_disabled_hover_text(f.help)
}

/// A small mark after the label that shows the help of the setting.
fn help_mark(ui: &mut egui::Ui, f: &Field) {
    let mark = ui.add(egui::Label::new(theme::caption("(?)")).selectable(false));
    help(mark.on_hover_cursor(egui::CursorIcon::Help), f);
}

/// The label of a setting, with the help on the label and on the mark.
fn field_label(ui: &mut egui::Ui, label: RichText, f: &Field) {
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = theme::SPACE_1;
        help(ui.add(egui::Label::new(label).selectable(false)), f);
        help_mark(ui, f);
    });
}

fn control(ui: &mut egui::Ui, id: usize, f: &Field, v: &mut u8) -> bool {
    match f.kind {
        Kind::Switch => {
            let mut on = *v == 1;
            let changed = help(ui.checkbox(&mut on, ""), f).changed();
            if changed {
                *v = u8::from(on);
            }
            changed
        }
        Kind::Choice(options) => {
            let before = *v;
            let combo = egui::ComboBox::from_id_salt(("esc_field", id, f.offset))
                .selected_text(f.text(*v))
                .show_ui(ui, |ui| {
                    for (i, o) in options.iter().enumerate() {
                        ui.selectable_value(v, f.first + i as u8, *o);
                    }
                });
            help(combo.response, f);
            *v != before
        }
        Kind::Values(options) => {
            let before = *v;
            let combo = egui::ComboBox::from_id_salt(("esc_field", id, f.offset))
                .selected_text(f.text(*v))
                .show_ui(ui, |ui| {
                    for (raw, o) in options {
                        ui.selectable_value(v, *raw, *o);
                    }
                });
            help(combo.response, f);
            *v != before
        }
        Kind::Number { min, max, step, .. } => {
            ui.horizontal(|ui| {
                // A value out of range stays as read until the user moves the slider.
                let slider = egui::Slider::new(v, min..=max)
                    .step_by(f64::from(step))
                    .clamping(egui::SliderClamping::Edits)
                    .show_value(false);
                let changed = help(ui.add(slider), f).changed();
                ui.label(theme::data(f.text(*v)));
                changed
            })
            .inner
        }
    }
}

/// Setup, ESC firmware: the chosen file, the file as read for each chip, and the confirmation of one flash.
#[derive(Default)]
pub(super) struct EscFlash {
    /// The file name and its text.
    file: Option<(String, String)>,
    parsed: Vec<(u16, Result<esc::SilabsFirmware, String>)>,
    confirmed: bool,
}

impl EscFlash {
    fn parsed(&mut self, signature: u16, name: &str, text: &str) -> Result<&esc::SilabsFirmware, String> {
        if !self.parsed.iter().any(|(s, _)| *s == signature) {
            self.parsed.push((signature, esc::silabs_hex(name, text, signature)));
        }
        match self.parsed.iter().find(|(s, _)| *s == signature).map(|(_, r)| r) {
            Some(Ok(fw)) => Ok(fw),
            Some(Err(e)) => Err(e.clone()),
            None => Err(String::new()),
        }
    }
}

/// Asks for a firmware file. An empty error means that the user cancelled.
fn pick_hex() -> Result<(String, String), String> {
    let path = rfd::FileDialog::new()
        .set_title("Choose ESC firmware")
        .add_filter("Intel HEX", &["hex", "HEX"])
        .pick_file()
        .ok_or_else(String::new)?;
    // A release file is about 40 KB.
    if std::fs::metadata(&path).map_or(0, |m| m.len()) > 1 << 20 {
        return Err(format!("{} is too large for ESC firmware.", path.display()));
    }
    let text = std::fs::read_to_string(&path).map_err(|e| format!("Cannot read {}: {e}", path.display()))?;
    let name = path
        .file_name()
        .map_or_else(String::new, |n| n.to_string_lossy().into_owned());
    Ok((name, text))
}

/// Asks for a backup or configuration file. An empty error means that the user cancelled.
fn pick_backup(title: &str) -> Result<Vec<u8>, String> {
    let mut dialog = rfd::FileDialog::new()
        .set_title(title)
        .add_filter("ESC settings", &["bin"]);
    if let Some(dir) = esc::backup_dir() {
        dialog = dialog.set_directory(dir);
    }
    let path = dialog.pick_file().ok_or_else(String::new)?;
    std::fs::read(&path).map_err(|e| format!("Cannot read {}: {e}", path.display()))
}

/// Asks where to save the configuration of all ESCs and saves it. An empty error means that the user cancelled.
fn save_configuration(escs: &[Result<EscInfo, String>], file: &[u8]) -> Result<(), String> {
    let target = escs.iter().find_map(|e| e.as_ref().ok()?.file_name.clone());
    let secs = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    let mut dialog = rfd::FileDialog::new()
        .set_title("Save ESC configuration")
        .add_filter("ESC settings", &["bin"])
        .set_file_name(format!(
            "{}x_{}_{secs}.bin",
            escs.len(),
            target.as_deref().unwrap_or("ESC")
        ));
    if let Some(dir) = esc::backup_dir() {
        let _ = std::fs::create_dir_all(&dir);
        dialog = dialog.set_directory(dir);
    }
    let path = dialog.save_file().ok_or_else(String::new)?;
    std::fs::write(&path, file).map_err(|e| format!("Cannot save {}: {e}", path.display()))
}

/// Asks for a tune file and gives the voices of its first preset. An empty error means that the user cancelled.
fn load_tunes() -> Result<Vec<String>, String> {
    let mut dialog = rfd::FileDialog::new()
        .set_title("Load startup tunes")
        .add_filter("Startup tunes", &["txt"]);
    if let Some(dir) = esc::backup_dir() {
        dialog = dialog.set_directory(dir);
    }
    let path = dialog.pick_file().ok_or_else(String::new)?;
    let text = std::fs::read_to_string(&path).map_err(|e| format!("Cannot read {}: {e}", path.display()))?;
    match crate::tune::parse_presets(&text)
        .into_iter()
        .find(|(_, v)| !v.is_empty())
    {
        Some((_, voices)) => Ok(voices.into_iter().map(String::from).collect()),
        None => Err(format!(
            "{} has no tunes. A tune file has a [Name] line and one RTTTL line for each ESC.",
            path.display()
        )),
    }
}

/// Asks where to save the tunes of the ESCs and saves them. An empty error means that the user cancelled.
fn save_tunes(voices: &[&str]) -> Result<(), String> {
    let mut dialog = rfd::FileDialog::new()
        .set_title("Save startup tunes")
        .add_filter("Startup tunes", &["txt"])
        .set_file_name("startup_tunes.txt");
    if let Some(dir) = esc::backup_dir() {
        let _ = std::fs::create_dir_all(&dir);
        dialog = dialog.set_directory(dir);
    }
    let path = dialog.save_file().ok_or_else(String::new)?;
    let name = path.file_stem().map_or("Saved".into(), |s| s.to_string_lossy());
    std::fs::write(&path, crate::tune::preset_file(&name, voices))
        .map_err(|e| format!("Cannot save {}: {e}", path.display()))
}

/// The read-only view, for ESCs that Oxide does not change.
fn esc_table(ui: &mut egui::Ui, escs: &[Result<EscInfo, String>]) {
    theme::section(ui, "Settings");
    let decoded: Vec<_> = escs
        .iter()
        .map(|e| e.as_ref().map(|e| esc::am32_settings(&e.settings)))
        .collect();
    let labels: Vec<&str> = decoded
        .iter()
        .find_map(|d| d.as_ref().ok())
        .map(|rows| rows.iter().map(|r| r.label).collect())
        .unwrap_or_default();
    egui::Grid::new("esc_settings")
        .num_columns(escs.len() + 1)
        .spacing(super::setup::GRID)
        .striped(true)
        .show(ui, |ui| {
            ui.label("");
            for i in 0..escs.len() {
                ui.label(RichText::new(format!("ESC {}", i + 1)).strong());
            }
            ui.end_row();
            for (row, label) in labels.iter().enumerate() {
                ui.label(*label);
                for d in &decoded {
                    match d {
                        Ok(rows) => ui.label(theme::data(rows.get(row).map(|r| r.value.clone()).unwrap_or_default())),
                        Err(_) => ui.label(""),
                    };
                }
                ui.end_row();
            }
        });
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A settings block with the startup tune of ESC 2 of a Sequre 4-in-1, as read.
    fn real_block() -> Vec<u8> {
        let mut b = vec![0u8; 48];
        b[..5].copy_from_slice(&[1, 3, 19, 2, 20]);
        b.extend_from_slice(&[
            0, 122, 7, 8, 136, 130, 144, 122, 153, 114, 162, 107, 255, 0, 237, 0, 129, 61, 136, 57, 144, 53, 255, 49,
            255, 49, 102, 49, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        ]);
        b.resize(192, 0);
        b
    }

    #[test]
    fn the_tune_text_as_read_keeps_the_bytes_as_read() {
        let mut e = EscEdit::new(&real_block());
        let read = e.tune_text.clone();
        assert!(read.starts_with("Tune:d=8,o=7,b=122:"), "{read}");
        e.set_tune(&read);
        assert_eq!(e.block, e.base, "no change, no write");
        e.set_tune(&read.replace(",2d#5", ",2e5"));
        assert_ne!(esc::tune(&e.block), esc::tune(&e.base));
        assert_eq!(e.block[..48], e.base[..48]);
        e.set_tune(&read);
        assert_eq!(e.block, e.base, "back to the tune as read");
        e.set_tune("not a tune");
        assert!(e.tune_error.is_some() && e.block == e.base);
        e.discard();
        assert!(e.tune_error.is_none() && e.tune_text == read);
    }
}
