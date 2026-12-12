//! The commands of the debug socket (`crate::debug`), done on the UI thread.

use std::path::PathBuf;
use std::sync::mpsc;

use eframe::egui;

use super::App;
use crate::video::{Link, Video};

const HELP: &str = "commands: video, apply, start, stop, maximize, restore, detach [messages], attach [messages], log, view NAME, refresh, review PATH, screenshot [PATH], help";

/// The state of the debug socket in the app.
pub struct Debug {
    requests: mpsc::Receiver<crate::debug::Request>,
}

impl Debug {
    pub fn start(ctx: &egui::Context) -> Option<Self> {
        Some(Self {
            requests: crate::debug::start(ctx.clone())?,
        })
    }
}

impl App {
    pub(super) fn debug_requests(&mut self, ctx: &egui::Context) {
        let Some(debug) = self.debug.take() else { return };
        while let Ok((command, reply)) = debug.requests.try_recv() {
            let mut words = command.split_whitespace();
            let answer = match words.next().unwrap_or("help") {
                "video" => self.debug_video(),
                "apply" => {
                    self.video = Video::start_quietly(&self.video_config, ctx.clone());
                    "video started again with the saved settings (a link that asks for a password waits for Play)"
                        .into()
                }
                "start" | "stop" if (command.trim() == "start") != self.video.stopped => {
                    format!(
                        "the video is already {}",
                        if self.video.stopped { "stopped" } else { "running" }
                    )
                }
                "start" | "stop" => {
                    self.video.start_stop(ctx);
                    format!("video {}", if self.video.stopped { "stopped" } else { "started" })
                }
                "maximize" => {
                    self.video_maximized = true;
                    "video maximized".into()
                }
                "restore" => {
                    self.video_maximized = false;
                    "video restored".into()
                }
                "log" => {
                    self.log_view.open = !self.log_view.open;
                    format!(
                        "diagnostic log window {}",
                        if self.log_view.open { "open" } else { "closed" }
                    )
                }
                "view" => {
                    let view = match words.next().unwrap_or_default() {
                        "fly" => Some(super::View::Fly),
                        "plan" => Some(super::View::Plan),
                        "setup" => Some(super::View::Setup),
                        "parameters" => Some(super::View::Params),
                        "settings" => Some(super::View::Settings),
                        "hardware" => {
                            self.setup_tab = super::setup::Tab::Hardware;
                            Some(super::View::Setup)
                        }
                        "osd" => {
                            self.setup_tab = super::setup::Tab::Osd;
                            Some(super::View::Setup)
                        }
                        "radio" => {
                            self.setup_tab = super::setup::Tab::Radio;
                            Some(super::View::Setup)
                        }
                        "modes" => {
                            self.setup_tab = super::setup::Tab::FlightModes;
                            Some(super::View::Setup)
                        }
                        "tuning" => {
                            self.setup_tab = super::setup::Tab::Tuning;
                            Some(super::View::Setup)
                        }
                        "ports" => {
                            self.setup_tab = super::setup::Tab::Ports;
                            Some(super::View::Setup)
                        }
                        "firmware" => {
                            self.setup_tab = super::setup::Tab::Firmware;
                            Some(super::View::Setup)
                        }
                        "logs" => {
                            self.setup_tab = super::setup::Tab::Logs;
                            Some(super::View::Setup)
                        }
                        "vtx" => {
                            self.setup_tab = super::setup::Tab::Vtx;
                            Some(super::View::Setup)
                        }
                        "configuration" => {
                            self.setup_tab = super::setup::Tab::Configuration;
                            Some(super::View::Setup)
                        }
                        "power" => {
                            self.setup_tab = super::setup::Tab::Power;
                            Some(super::View::Setup)
                        }
                        "safety" => {
                            self.setup_tab = super::setup::Tab::Safety;
                            Some(super::View::Setup)
                        }
                        "motors" => {
                            self.setup_tab = super::setup::Tab::Motors;
                            Some(super::View::Setup)
                        }
                        _ => None,
                    };
                    match view {
                        Some(v) => {
                            self.view = v;
                            "view changed".into()
                        }
                        None => "view fly|plan|setup|parameters|settings|hardware|osd|radio|modes|tuning|ports|configuration|power|safety|motors".into(),
                    }
                }
                "refresh" => {
                    self.cmd(crate::manager::VehicleCmd::RequestParams);
                    "parameters (Betaflight: settings) requested from the active vehicle".into()
                }
                "review" => {
                    let path: String = command.trim().strip_prefix("review").unwrap_or_default().trim().into();
                    self.review(ctx, path.into());
                    "flight review started; it opens in the web browser".into()
                }
                verb @ ("detach" | "attach") => {
                    let on = verb == "detach";
                    if words.next() == Some("messages") {
                        self.messages_detached = on;
                        format!("messages {verb}ed")
                    } else {
                        self.video_detached = on;
                        format!("video {verb}ed")
                    }
                }
                "screenshot" => {
                    let path = words.next().map_or_else(
                        || crate::debug::path().with_file_name("oxide-gcs-screenshot.png"),
                        PathBuf::from,
                    );
                    ctx.request_screenshot(move |image| {
                        let [w, h] = image.size;
                        let bytes: Vec<u8> = image.pixels.iter().flat_map(|c| c.to_array()).collect();
                        let result = image::save_buffer(&path, &bytes, w as u32, h as u32, image::ColorType::Rgba8);
                        let _ = reply.send(match result {
                            Ok(()) => format!("saved {}", path.display()),
                            Err(e) => format!("{}: {e}", path.display()),
                        });
                    });
                    ctx.request_repaint();
                    continue;
                }
                _ => HELP.into(),
            };
            let _ = reply.send(answer);
        }
        self.debug = Some(debug);
    }

    fn debug_video(&self) -> String {
        let c = &self.video_config;
        let mut text = format!(
            "link: {}\nmaximized: {}\ndetached: {}\n",
            c.link.name(),
            self.video_maximized,
            self.video_detached
        );
        match c.link {
            Link::Rtp => text += &format!("port: {}\n", c.port),
            Link::OpenIpc => {
                text += &format!(
                    "adapter: {}\nchannel: {}\nwide: {}\nkey: {:?}\n",
                    c.interface, c.channel, c.wide, c.key
                );
                let sys = PathBuf::from("/sys/class/net").join(&c.interface);
                let read = |p: &str| std::fs::read_to_string(sys.join(p)).map(|s| s.trim().to_owned()).ok();
                text += &format!(
                    "adapter state: {:?}\nadapter rx packets: {:?}\n",
                    read("operstate"),
                    read("statistics/rx_packets")
                );
            }
            Link::Pipeline => text += &format!("pipeline: {}\n", c.pipeline),
        }
        text + &self.video.debug()
    }
}
