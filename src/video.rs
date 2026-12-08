//! The video of the Fly view: RTP on UDP, the OpenIPC link (WFB-ng) or a GStreamer pipeline.

use std::net::UdpSocket;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, mpsc};
use std::time::{Duration, Instant};

use eframe::egui;
use serde::{Deserialize, Serialize};

use crate::rtp::{Codec, Depacketizer};

#[derive(Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Link {
    /// RTP with H.264 or H.265, what PX4 and ArduPilot companion computers and wfb-ng send.
    #[default]
    Rtp,
    /// A Wi-Fi adapter in monitor mode receives the camera directly.
    OpenIpc,
    Pipeline,
}

#[cfg(feature = "video")]
pub const LINKS: &[Link] = &[Link::Rtp, Link::OpenIpc, Link::Pipeline];
#[cfg(not(feature = "video"))]
pub const LINKS: &[Link] = &[Link::Rtp, Link::OpenIpc];

impl Link {
    pub fn name(self) -> &'static str {
        match self {
            Link::Rtp => "RTP on UDP",
            Link::OpenIpc => "OpenIPC (WFB-ng)",
            Link::Pipeline => "GStreamer pipeline",
        }
    }
}

pub const DEFAULT_PIPELINE: &str = "udpsrc port=5600 caps=application/x-rtp,media=video,clock-rate=90000,encoding-name=H264 ! rtph264depay ! decodebin";
pub const PIPELINE_HELP: &str =
    "A gst-launch description that gives raw video, for example rtspsrc location=rtsp://host/stream ! decodebin";

#[derive(Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Config {
    pub link: Link,
    pub port: u16,
    /// The Wi-Fi adapter of the OpenIPC link: a network interface, or `usb:` and the USB port of an RTL8812AU.
    pub interface: String,
    pub channel: u16,
    /// 40 MHz, else 20 MHz.
    pub wide: bool,
    /// Path of the wfb-ng `gs.key`. Empty: the OpenIPC default key.
    pub key: String,
    /// The OpenIPC MAVLink telemetry goes to this UDP port on localhost. 0: not used.
    pub telemetry_port: u16,
    pub pipeline: String,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            link: Link::Rtp,
            port: 5600,
            interface: String::new(),
            channel: 161,
            wide: false,
            key: String::new(),
            telemetry_port: 14550,
            pipeline: DEFAULT_PIPELINE.into(),
        }
    }
}

impl Config {
    pub fn pipeline(description: String) -> Self {
        Self {
            link: Link::Pipeline,
            pipeline: description,
            ..Self::default()
        }
    }

    /// OpenIPC through a kernel driver starts a root helper with `pkexec`.
    fn asks_password(&self) -> bool {
        self.link == Link::OpenIpc
            && !self.interface.is_empty()
            && !self.interface.starts_with(crate::rtl8812au::PREFIX)
    }

    fn waiting(&self) -> String {
        match self.link {
            Link::Rtp => format!("No video on UDP {}", self.port),
            Link::OpenIpc => format!("No video from {}, channel {}", self.interface, self.channel),
            Link::Pipeline => "No video from the pipeline".into(),
        }
    }
}

/// The values of the last second.
#[derive(Default, Clone, Copy, Debug)]
pub struct Info {
    pub codec: Option<Codec>,
    /// Pictures decoded per second.
    pub fps: f32,
    /// Video payload in Mbit/s, without the RTP and WFB-ng headers. 0 for a pipeline.
    pub mbps: f32,
    /// OpenIPC: the mean signal in dBm, when the adapter gives it.
    pub signal: Option<i8>,
    /// OpenIPC: data fragments that FEC put back.
    pub recovered: u64,
    /// OpenIPC: the part of the data fragments that FEC could not put back, in percent.
    pub loss: Option<f32>,
}

#[derive(Default)]
struct Counts {
    pictures: u64,
    bytes: u64,
    packets: u64,
    recovered: u64,
    lost: u64,
}

impl Counts {
    fn of(o: &Out) -> Self {
        let wfb = o.wfb.unwrap_or_default();
        Self {
            pictures: o.pictures,
            bytes: o.rtp_bytes,
            packets: o.rtp_packets,
            recovered: wfb.recovered,
            lost: wfb.lost,
        }
    }
}

impl Info {
    /// Something to show: a stream, or the signal of an OpenIPC camera without a picture.
    pub fn any(&self) -> bool {
        self.codec.is_some() || self.signal.is_some()
    }

    fn new(before: &Counts, now: &Counts, seconds: f32, o: &Out) -> Self {
        let lost = now.lost.saturating_sub(before.lost);
        let fragments = lost + now.packets.saturating_sub(before.packets);
        Self {
            codec: o.codec,
            fps: now.pictures.saturating_sub(before.pictures) as f32 / seconds,
            mbps: now.bytes.saturating_sub(before.bytes) as f32 * 8.0 / 1e6 / seconds,
            signal: o.wfb.and_then(|w| w.signal),
            recovered: now.recovered.saturating_sub(before.recovered),
            loss: (o.wfb.is_some() && fragments > 0).then(|| lost as f32 * 100.0 / fragments as f32),
        }
    }
}

#[derive(Default)]
struct Out {
    frame: Option<egui::ColorImage>,
    error: Option<String>,
    status: Option<String>,
    rtp_packets: u64,
    rtp_bytes: u64,
    access_units: u64,
    pictures: u64,
    codec: Option<Codec>,
    wfb: Option<crate::wfb::Stats>,
    /// The width in pixels that the UI draws the video at, 0 when it does not draw it. The decoder scales the
    /// picture to it and does not copy a picture that nobody sees.
    want: u32,
    /// The size of the decoded picture, before the scale.
    native: Option<[usize; 2]>,
}

type Shared = Arc<Mutex<Out>>;

fn lock(out: &Shared) -> std::sync::MutexGuard<'_, Out> {
    out.lock().unwrap_or_else(|e| e.into_inner())
}

/// A decoder that gives no picture for this time, while it gets access units, is made again.
#[cfg(feature = "video")]
const STALL: Duration = Duration::from_secs(2);

/// How often a receiver looks for a stop request.
const POLL: Duration = Duration::from_millis(200);

pub struct Video {
    out: Shared,
    stop: Arc<AtomicBool>,
    texture: Option<egui::TextureHandle>,
    pub error: Option<String>,
    /// What the video waits for, while there is no picture.
    pub status: String,
    waiting: String,
    config: Config,
    /// Nothing receives: Start begins the link of `config`.
    pub stopped: bool,
    /// The values of the last second, for the line below the picture.
    pub info: Info,
    counted: (Instant, Counts),
    /// The largest width in pixels that this frame drew the video at.
    drawn: u32,
    #[cfg(feature = "video")]
    pipeline: Option<gst_decode::gst::Pipeline>,
}

impl Drop for Video {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        #[cfg(feature = "video")]
        if let Some(p) = &self.pipeline {
            gst_decode::stop(p);
        }
    }
}

/// The GStreamer version and the decoders that it has, for a bug report.
pub fn gstreamer_text() -> String {
    #[cfg(feature = "video")]
    {
        gst_decode::summary()
    }
    #[cfg(not(feature = "video"))]
    {
        "not in this build (openh264, H.264 only)".into()
    }
}

impl Video {
    /// Like [`Video::start`], but a link that asks for the administrator password waits for a click on Play.
    pub fn start_quietly(config: &Config, ctx: egui::Context) -> Self {
        if !config.asks_password() {
            return Self::start(config, ctx);
        }
        Self::stopped(config, "Stopped. Play asks for the administrator password.".into())
    }

    fn stopped(config: &Config, text: String) -> Self {
        let mut video = Self::new(config, text);
        video.stopped = true;
        video
    }

    /// Starts a stopped video, or stops a running one.
    pub fn start_stop(&mut self, ctx: &egui::Context) {
        *self = if self.stopped {
            Self::start(&self.config, ctx.clone())
        } else {
            log::info!("Video stopped");
            Self::stopped(&self.config, "Stopped".into())
        };
    }

    /// The link asks for the administrator password when it starts.
    pub fn asks_password(&self) -> bool {
        self.config.asks_password()
    }

    fn new(config: &Config, waiting: String) -> Self {
        Self {
            out: Shared::default(),
            stop: Arc::new(AtomicBool::new(false)),
            texture: None,
            error: None,
            status: waiting.clone(),
            waiting,
            config: config.clone(),
            stopped: false,
            info: Info::default(),
            counted: (Instant::now(), Counts::default()),
            drawn: 0,
            #[cfg(feature = "video")]
            pipeline: None,
        }
    }

    pub fn start(config: &Config, ctx: egui::Context) -> Self {
        log::info!("Video started: {}", config.waiting().replacen("No video", "receive", 1));
        let mut video = Self::new(config, config.waiting());
        if config.link == Link::Pipeline {
            #[cfg(feature = "video")]
            match gst_decode::build(&config.pipeline, gst_decode::CONVERT, video.out.clone(), ctx) {
                Ok(p) => video.pipeline = Some(p),
                Err(e) => video.fail(e),
            }
            #[cfg(not(feature = "video"))]
            video.fail("This build has no GStreamer. Select RTP on UDP or OpenIPC.".into());
            return video;
        }

        let (tx, rx) = mpsc::channel();
        let (out, stop, config, c) = (video.out.clone(), video.stop.clone(), config.clone(), ctx.clone());
        let named = |name: &str| std::thread::Builder::new().name(name.into());
        let receive = named("video-receive").spawn(move || {
            let mut depacketizer = Depacketizer::default();
            let mut rtp = |packet: &[u8]| {
                let unit = depacketizer.push(packet);
                let mut o = lock(&out);
                o.rtp_packets += 1;
                o.rtp_bytes += packet.len() as u64;
                if let Some(unit) = unit {
                    o.access_units += 1;
                    o.codec = Some(unit.0);
                    let _ = tx.send(unit);
                }
            };
            let result = match config.link {
                Link::OpenIpc => receive_openipc(&config, &stop, &out, &c, &mut rtp),
                _ => receive_udp(config.port, &stop, &mut rtp),
            };
            if let Err(e) = result {
                lock(&out).error = Some(e);
                c.request_repaint();
            }
        });
        let out = video.out.clone();
        let decode = named("video-decode").spawn(move || decode(rx, out, ctx));
        if let Err(e) = receive.and(decode) {
            video.fail(e.to_string());
        }
        video
    }

    /// An error ends the link, so Play starts it again.
    fn fail(&mut self, error: String) {
        log::warn!("Video ({}): {error}", self.config.link.name());
        self.error = Some(error);
        self.stopped = true;
    }

    /// Takes the error and the status from the receive threads.
    pub fn poll(&mut self) {
        #[cfg(feature = "video")]
        if let Some(p) = &self.pipeline
            && let Some(e) = gst_decode::bus_error(p)
        {
            gst_decode::stop(p);
            self.pipeline = None;
            self.fail(e);
        }
        let mut out = lock(&self.out);
        let error = out.error.take();
        if let Some(s) = out.status.take() {
            self.status = s;
        }
        let seconds = self.counted.0.elapsed().as_secs_f32();
        if seconds >= 1.0 {
            let now = Counts::of(&out);
            self.info = Info::new(&self.counted.1, &now, seconds, &out);
            self.counted = (Instant::now(), now);
        }
        drop(out);
        if let Some(e) = error {
            self.fail(e);
        }
    }

    /// Call at the start of each frame. A frame that did not draw the video stops the copies of the decoder, and
    /// with them the repaints for each picture.
    pub fn begin_frame(&mut self) {
        if std::mem::take(&mut self.drawn) == 0 {
            lock(&self.out).want = 0;
        }
    }

    /// The picture, to draw `width` points wide. The decoder gets the width at once: a hidden video has no
    /// repaints that would carry it.
    pub fn texture(&mut self, ctx: &egui::Context, width: f32) -> Option<&egui::TextureHandle> {
        self.drawn = self.drawn.max((width * ctx.pixels_per_point()).ceil() as u32);
        lock(&self.out).want = self.drawn;
        self.poll();
        let image = lock(&self.out).frame.take();
        if let Some(image) = image {
            match &mut self.texture {
                Some(t) => t.set(image, egui::TextureOptions::LINEAR),
                None => self.texture = Some(ctx.load_texture("video", image, egui::TextureOptions::LINEAR)),
            }
        }
        if self.status.is_empty() {
            self.status = self.waiting.clone();
        }
        self.texture.as_ref()
    }
}

impl Video {
    /// The settings of this video.
    pub fn config(&self) -> &Config {
        &self.config
    }

    /// The size of the decoded picture in pixels (the texture can be smaller).
    pub fn size(&self) -> Option<[usize; 2]> {
        lock(&self.out)
            .native
            .or_else(|| self.texture.as_ref().map(|t| t.size()))
    }

    /// The frames of the OpenIPC telemetry channel, and the packets of them that went to the telemetry port.
    pub fn telemetry(&self) -> Option<(u64, u64)> {
        let wfb = lock(&self.out).wfb?;
        Some((wfb.telemetry_frames, wfb.telemetry))
    }

    /// The state of the video for the debug socket.
    pub fn debug(&self) -> String {
        let o = lock(&self.out);
        let size = self.texture.as_ref().map(|t| t.size());
        format!(
            "status: {}\nerror: {:?}\nrtp packets: {}\naccess units: {}\ncodec: {:?}\npictures decoded: {}\n\
             texture: {size:?}\nwfb: {:?}\ninfo: {:?}",
            self.status, self.error, o.rtp_packets, o.access_units, o.codec, o.pictures, o.wfb, self.info
        )
    }
}

fn receive_openipc(
    config: &Config,
    stop: &AtomicBool,
    out: &Shared,
    ctx: &egui::Context,
    rtp: &mut dyn FnMut(&[u8]),
) -> Result<(), String> {
    let status = |s: Option<String>, stats: crate::wfb::Stats| {
        let mut o = lock(out);
        o.status = Some(s.unwrap_or_default());
        o.wfb = Some(stats);
        ctx.request_repaint();
    };
    crate::wfb::receive(config, stop, &status, rtp)
}

/// A receiver of the previous video can hold the port for one more poll.
fn bind(port: u16) -> std::io::Result<UdpSocket> {
    let mut tries = 0;
    loop {
        match UdpSocket::bind(("0.0.0.0", port)) {
            Err(e) if e.kind() == std::io::ErrorKind::AddrInUse && tries < 5 => {
                tries += 1;
                std::thread::sleep(POLL);
            }
            result => return result,
        }
    }
}

/// A separate receiver keeps the socket drained while a picture decodes.
fn receive_udp(port: u16, stop: &AtomicBool, rtp: &mut dyn FnMut(&[u8])) -> Result<(), String> {
    let result = bind(port).and_then(|socket| {
        socket.set_read_timeout(Some(POLL))?;
        let mut buf = vec![0; 65536];
        while !stop.load(Ordering::Relaxed) {
            match socket.recv(&mut buf) {
                Ok(n) => rtp(&buf[..n]),
                Err(e) if matches!(e.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut) => {}
                Err(e) => return Err(e),
            }
        }
        Ok(())
    });
    result.map_err(|e| format!("UDP port {port}: {e}"))
}

fn set_error(out: &Shared, ctx: &egui::Context, error: String) {
    lock(out).error = Some(error);
    ctx.request_repaint();
}

#[cfg(feature = "video")]
fn decode(rx: mpsc::Receiver<(Codec, Vec<u8>)>, out: Shared, ctx: egui::Context) {
    use gst_decode::gst;
    let mut current: Option<(Codec, gst::Pipeline, gstreamer_app::AppSrc)> = None;
    // The VA decoder can fail on each picture after a change of the stream (seen for 4:2:0 to 4:4:4) and only
    // warns. A decoder that gives no picture for STALL while it gets access units is made again.
    let mut check = (Instant::now(), 0u64, 0u64);
    for (codec, unit) in rx {
        if check.0.elapsed() >= STALL {
            let pictures = lock(&out).pictures;
            if check.2 >= 20
                && pictures == check.1
                && let Some((_, p, _)) = current.take()
            {
                gst_decode::stop(&p);
            }
            check = (Instant::now(), pictures, 0);
        }
        check.2 += 1;
        if current.as_ref().is_none_or(|c| c.0 != codec) {
            if let Some((_, p, _)) = current.take() {
                gst_decode::stop(&p);
            }
            match gst_decode::appsrc(codec, out.clone(), ctx.clone()) {
                Ok((p, src)) => current = Some((codec, p, src)),
                Err(e) => return set_error(&out, &ctx, e),
            }
        }
        let Some((_, pipeline, src)) = &current else { return };
        let _ = src.push_buffer(gst::Buffer::from_mut_slice(unit));
        if let Some(mut e) = gst_decode::bus_error(pipeline) {
            if codec == Codec::H265 {
                e.push_str(" H.265 needs the libav plugin of GStreamer (gst-libav).");
            }
            gst_decode::stop(pipeline);
            return set_error(&out, &ctx, e);
        }
    }
    if let Some((_, p, _)) = current {
        gst_decode::stop(&p);
    }
}

#[cfg(all(feature = "openh264", not(feature = "video")))]
fn decode(rx: mpsc::Receiver<(Codec, Vec<u8>)>, out: Shared, ctx: egui::Context) {
    use openh264::decoder::Decoder;
    use openh264::formats::YUVSource;

    let mut decoder = match Decoder::new() {
        Ok(d) => d,
        Err(e) => return set_error(&out, &ctx, e.to_string()),
    };
    for (codec, unit) in rx {
        if codec == Codec::H265 {
            return set_error(
                &out,
                &ctx,
                "The camera sends H.265. This build decodes H.264 only: set the camera codec to H.264.".into(),
            );
        }
        let Ok(Some(yuv)) = decoder.decode(&unit) else { continue };
        let (w, h) = yuv.dimensions();
        let want = {
            let mut o = lock(&out);
            o.native = Some([w, h]);
            o.pictures += 1;
            o.want
        };
        // A hidden video needs no conversion and no repaint.
        if want == 0 {
            continue;
        }
        // The conversion writes the pixels directly, outside the lock. The video is opaque.
        let mut pixels = vec![egui::Color32::BLACK; w * h];
        yuv.write_rgba8(bytemuck::cast_slice_mut(&mut pixels));
        lock(&out).frame = Some(egui::ColorImage::new([w, h], pixels));
        ctx.request_repaint_after(crate::FRAME);
    }
}

#[cfg(not(any(feature = "video", feature = "openh264")))]
fn decode(_rx: mpsc::Receiver<(Codec, Vec<u8>)>, out: Shared, ctx: egui::Context) {
    set_error(&out, &ctx, "built without video".into());
}

#[cfg(feature = "video")]
mod gst_decode {
    pub use gstreamer as gst;
    use gstreamer::prelude::*;
    use gstreamer_app as gst_app;
    use gstreamer_video as gst_video;

    use super::{Codec, Shared, lock};
    use eframe::egui;

    /// Hardware decoders of VA-API (Linux), NVIDIA, Direct3D and VideoToolbox. Each gets a rank above the libav
    /// software decoders, so decodebin selects it when its plugin is installed and the GPU has the codec.
    const HARDWARE_DECODERS: &[&str] = &[
        "vah264dec",
        "vah265dec",
        "nvh264dec",
        "nvh265dec",
        "d3d12h264dec",
        "d3d12h265dec",
        "d3d11h264dec",
        "d3d11h265dec",
        "vtdec_hw",
    ];

    fn prefer_hardware() {
        let registry = gst::Registry::get();
        for name in HARDWARE_DECODERS {
            if let Some(feature) = registry.lookup_feature(name) {
                feature.set_rank(gst::Rank::PRIMARY + 10);
            }
        }
    }

    /// The version and the video elements that are installed.
    pub fn summary() -> String {
        if let Err(e) = gst::init() {
            return format!("cannot start: {e}");
        }
        let registry = gst::Registry::get();
        let names = [
            "vah264dec",
            "vah265dec",
            "vapostproc",
            "nvh264dec",
            "nvh265dec",
            "d3d11h264dec",
            "d3d11h265dec",
            "avdec_h264",
            "avdec_h265",
            "h264parse",
            "h265parse",
            "videoconvertscale",
        ];
        let found: Vec<&str> = names
            .into_iter()
            .filter(|n| registry.lookup_feature(n).is_some())
            .collect();
        format!("{}, elements: {}", gst::version_string(), found.join(" "))
    }

    pub fn stop(p: &gst::Pipeline) {
        let _ = p.set_state(gst::State::Null);
    }

    pub fn bus_error(p: &gst::Pipeline) -> Option<String> {
        let msg = p.bus()?.pop_filtered(&[gst::MessageType::Error])?;
        match msg.view() {
            gst::MessageView::Error(e) => Some(e.error().to_string()),
            _ => None,
        }
    }

    /// Conversion to RGBA and scale on the CPU, after any decoder.
    pub const CONVERT: &str = "videoconvertscale n-threads=0";
    const RGBA: &str = "video/x-raw,format=RGBA";

    /// The output width for the width that the UI draws: a multiple of 64, so that a resize does not set new caps
    /// for each frame, and not above the decoded width. A hidden video gets the smallest picture.
    pub(super) fn scaled_width(want: u32, native: Option<u32>) -> Option<u32> {
        let width = want.max(1).next_multiple_of(64);
        match native {
            Some(n) if width >= n => None,
            _ => Some(width),
        }
    }

    /// A pipeline that decodes the Annex B access units of the depacketizer. With VA-API, the GPU also converts the
    /// picture to RGBA (`vapostproc`): a CPU conversion must read each picture back from video memory, which took
    /// 1.8 cores for 1080p60 H.265 against 0.05 cores. `vapostproc` does not accept the output of the software
    /// decoders, so decodebin, which can select one, keeps `videoconvert`.
    pub fn appsrc(codec: Codec, out: Shared, ctx: egui::Context) -> Result<(gst::Pipeline, gst_app::AppSrc), String> {
        let (media, parse, va) = match codec {
            Codec::H264 => ("video/x-h264", "h264parse", "vah264dec"),
            Codec::H265 => ("video/x-h265", "h265parse", "vah265dec"),
        };
        gst::init().map_err(|e| e.to_string())?;
        let registry = gst::Registry::get();
        let gpu = [parse, va, "vapostproc"]
            .iter()
            .all(|e| registry.lookup_feature(e).is_some());
        let (decode, convert) = if gpu {
            (format!("{parse} ! {va}"), "vapostproc")
        } else {
            ("decodebin".to_owned(), CONVERT)
        };
        let source = format!(
            "appsrc name=src is-live=true do-timestamp=true format=time \
             caps={media},stream-format=byte-stream,alignment=au ! {decode}"
        );
        let pipeline = build(&source, convert, out, ctx)?;
        let src = pipeline
            .by_name("src")
            .and_then(|s| s.downcast::<gst_app::AppSrc>().ok())
            .ok_or("appsrc missing")?;
        Ok((pipeline, src))
    }

    /// `source` is a gst-launch description ending in raw video; `convert` (to RGBA) and the sink are appended.
    pub fn build(source: &str, convert: &str, out: Shared, ctx: egui::Context) -> Result<gst::Pipeline, String> {
        gst::init().map_err(|e| e.to_string())?;
        static HARDWARE: std::sync::Once = std::sync::Once::new();
        HARDWARE.call_once(prefer_hardware);
        let desc = format!(
            "{source} ! queue max-size-buffers=2 max-size-bytes=0 max-size-time=0 leaky=downstream ! \
             {convert} name=convert ! capsfilter name=size caps={RGBA} ! appsink name=sink sync=false max-buffers=1 drop=true"
        );
        let pipeline = gst::parse::launch(&desc)
            .map_err(|e| e.to_string())?
            .downcast::<gst::Pipeline>()
            .map_err(|_| "video description is not a pipeline")?;
        let sink = pipeline
            .by_name("sink")
            .and_then(|s| s.downcast::<gst_app::AppSink>().ok())
            .ok_or("appsink missing")?;

        let size = pipeline.by_name("size").ok_or("capsfilter missing")?;
        let convert = pipeline
            .by_name("convert")
            .and_then(|c| c.static_pad("sink"))
            .ok_or("converter missing")?;
        // The width that the caps of `size` ask for; None: the decoded width.
        let mut asked: Option<Option<u32>> = None;
        sink.set_callbacks(
            gst_app::AppSinkCallbacks::builder()
                .new_sample(move |sink| {
                    let sample = sink.pull_sample().map_err(|_| gst::FlowError::Eos)?;
                    let native = convert.current_caps().and_then(|c| {
                        let s = c.structure(0)?;
                        Some([
                            s.get::<i32>("width").ok()? as usize,
                            s.get::<i32>("height").ok()? as usize,
                        ])
                    });
                    let want = {
                        let mut o = lock(&out);
                        o.native = native;
                        o.pictures += 1;
                        o.want
                    };
                    let width = scaled_width(want, native.map(|[w, _]| w as u32));
                    if asked != Some(width) {
                        asked = Some(width);
                        let caps = match width {
                            Some(w) => format!("{RGBA},width={w},pixel-aspect-ratio=1/1"),
                            None => RGBA.into(),
                        };
                        if let Ok(caps) = caps.parse::<gst::Caps>() {
                            size.set_property("caps", caps);
                        }
                    }
                    if want == 0 {
                        return Ok(gst::FlowSuccess::Ok);
                    }
                    let caps = sample.caps().ok_or(gst::FlowError::Error)?;
                    let info = gst_video::VideoInfo::from_caps(caps).map_err(|_| gst::FlowError::Error)?;
                    let buffer = sample.buffer().ok_or(gst::FlowError::Error)?;
                    let map = buffer.map_readable().map_err(|_| gst::FlowError::Error)?;

                    let (w, h) = (info.width() as usize, info.height() as usize);
                    let stride = info.stride()[0] as usize;
                    // One copy of each row, outside the lock: the receiver takes it for each packet. A loop over each
                    // pixel took 50 ms for 1080p in a debug build (20 fps). The video is opaque.
                    let mut pixels: Vec<egui::Color32> = Vec::with_capacity(w * h);
                    for row in map.chunks(stride).take(h) {
                        let row = row.get(..w * 4).ok_or(gst::FlowError::Error)?;
                        pixels.extend_from_slice(bytemuck::cast_slice(row));
                    }
                    if pixels.len() != w * h {
                        return Err(gst::FlowError::Error);
                    }
                    let image = egui::ColorImage::new([w, h], pixels);
                    lock(&out).frame = Some(image);
                    ctx.request_repaint_after(crate::FRAME);
                    Ok(gst::FlowSuccess::Ok)
                })
                .build(),
        );
        pipeline.set_state(gst::State::Playing).map_err(|e| e.to_string())?;
        Ok(pipeline)
    }
}

#[cfg(all(test, feature = "video"))]
mod tests {
    use super::gst_decode::scaled_width;

    /// The real pipeline scales on the GPU to the drawn width and copies nothing for a hidden video. Needs VA-API:
    /// `cargo test video::tests::gpu_scale_on_hardware -- --ignored`
    #[test]
    #[ignore]
    fn gpu_scale_on_hardware() {
        use super::{Shared, gst_decode, lock};
        use std::time::Duration;

        let out = Shared::default();
        let source = "videotestsrc is-live=true pattern=ball ! video/x-raw,width=1920,height=1080,framerate=60/1 ! \
                      vah265enc ! h265parse ! vah265dec";
        let pipeline = gst_decode::build(source, "vapostproc", out.clone(), eframe::egui::Context::default()).unwrap();
        let picture = |want: u32| {
            lock(&out).want = want;
            std::thread::sleep(Duration::from_millis(700));
            lock(&out).frame.take();
            std::thread::sleep(Duration::from_millis(300));
            let o = lock(&out);
            (o.frame.as_ref().map(|f| f.size), o.native)
        };
        assert_eq!(picture(640), (Some([640, 360]), Some([1920, 1080])));
        assert_eq!(picture(0).0, None);
        assert_eq!(picture(4000).0, Some([1920, 1080]));
        assert_eq!(picture(320).0, Some([320, 180]));
        gst_decode::stop(&pipeline);
    }

    #[test]
    fn scaled_width_steps() {
        assert_eq!(scaled_width(0, Some(1920)), Some(64));
        assert_eq!(scaled_width(321, Some(1920)), Some(384));
        assert_eq!(scaled_width(1900, Some(1920)), None);
        assert_eq!(scaled_width(2560, Some(1920)), None);
        assert_eq!(scaled_width(640, None), Some(640));
    }
}
