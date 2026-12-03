// No console window for release builds on Windows; debug builds keep it for logs.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod calibration;
mod comms;
mod firmware;
mod joystick;
mod logs;
mod manager;
mod mission;
mod ntrip;
mod params;
mod plan_file;
#[cfg(all(feature = "openh264", not(feature = "video")))]
mod rtp;
mod tiles;
mod ui;
mod vehicle;
mod video;

use eframe::egui;

const USAGE: &str = "usage: oxide-gcs [LINK...] [--video GST_SOURCE]

LINK          extra mavlink address to open, e.g. serial:/dev/ttyACM0:57600, tcpout:host:5760,
              udpout:host:14550 or udpin:0.0.0.0:14551. USB flight controllers, telemetry radios
              and UDP 14550 are connected automatically; see Connections in the app.
--video       gst-launch description producing raw video, default:
              udpsrc port=5600 ... ! rtph264depay ! decodebin
              Builds without GStreamer use only port=N of it (RTP/H.264 on UDP).";

fn main() -> eframe::Result {
    let mut extra_links = Vec::new();
    let mut video_source = video::DEFAULT_SOURCE.to_string();
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--video" => video_source = args.next().unwrap_or_default(),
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
            let video = video::Video::start(&video_source, cc.egui_ctx.clone());
            Ok(Box::new(ui::App::new(&cc.egui_ctx, manager, video, &settings)))
        }),
    )
}
