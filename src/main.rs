// No console window for release builds on Windows; debug builds keep it for logs.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

/// The shortest time between two frames that the app requests by itself (telemetry, video, animations): at most 60
/// frames per second. Without such requests, egui draws a frame only for input.
pub const FRAME: std::time::Duration = std::time::Duration::from_micros(16_667);

mod betaflight;
mod calibration;
mod comms;
#[cfg(all(debug_assertions, unix))]
mod debug;
#[cfg(target_os = "linux")]
mod desktop;
mod dfu;
mod diag;
mod esc;
mod firmware;
mod flightlog;
mod formation;
mod ftp;
mod ihex;
mod joystick;
mod logs;
mod manager;
mod mission;
mod msp;
mod ntrip;
mod param_meta;
mod params;
mod plan_file;
mod radio;
mod releases;
mod rtcm;
mod rtk_base;
mod rtl8812au;
mod rtp;
mod sensors;
mod speech;
mod synth;
mod tiles;
mod tune;
mod ui;
mod vehicle;
mod video;
mod wfb;

use eframe::egui;

const USAGE: &str = "usage: oxide-gcs [LINK...] [--video GST_SOURCE]

LINK          extra mavlink address to open, e.g. serial:/dev/ttyACM0:57600, tcpout:host:5760,
              udpout:host:14550 or udpin:0.0.0.0:14551. USB flight controllers, telemetry radios
              and UDP 14550 are connected automatically; see Connections in the app.
--video       gst-launch description producing raw video, for this start only. The video link
              is set in Application settings, Video. Only in builds with GStreamer.";

fn main() -> eframe::Result {
    let mut extra_links = Vec::new();
    let mut video_source = None;
    let mut args = std::env::args().skip(1);
    #[cfg(target_os = "linux")]
    if std::env::args().nth(1).as_deref() == Some("--wfb-rx") {
        let rest: Vec<String> = args.skip(1).collect();
        if let Err(e) = wfb::forward(&rest) {
            eprintln!("{e}");
            std::process::exit(1);
        }
        return Ok(());
    }
    #[cfg(target_os = "linux")]
    if std::env::args().nth(1).as_deref() == Some("--install-usb-rule") {
        if let Err(e) = wfb::install_usb_rule() {
            eprintln!("{e}");
            std::process::exit(1);
        }
        return Ok(());
    }
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--video" => video_source = args.next(),
            "-h" | "--help" => {
                println!("{USAGE}");
                return Ok(());
            }
            address => match comms::LinkKind::parse(address) {
                Some(kind) => extra_links.push(kind),
                None => {
                    eprintln!("not a link address: {address}\n\n{USAGE}");
                    std::process::exit(2);
                }
            },
        }
    }

    diag::init();
    log::info!("OxideGroundControl {} started", env!("CARGO_PKG_VERSION"));
    #[cfg(target_os = "linux")]
    desktop::install();

    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("OxideGroundControl")
            .with_app_id("oxide-gcs")
            .with_inner_size([1440.0, 900.0])
            .with_min_inner_size([1024.0, 640.0])
            .with_icon(eframe::icon_data::from_png_bytes(include_bytes!("../assets/icon.png")).unwrap_or_default()),
        ..Default::default()
    };
    eframe::run_native(
        "OxideGroundControl",
        options,
        Box::new(move |cc| {
            let settings = ui::Settings::load(cc.storage);
            let mut links = settings.links.clone();
            for kind in extra_links {
                if !links.contains(&kind) {
                    links.push(kind);
                }
            }
            let manager = manager::Manager::start(
                cc.egui_ctx.clone(),
                manager::LinkSettings {
                    autoconnect_usb: settings.autoconnect_usb,
                    udp_listen: settings.udp_listen,
                    manual: links,
                },
            );
            Ok(Box::new(ui::App::new(&cc.egui_ctx, manager, video_source, &settings)))
        }),
    )
}
