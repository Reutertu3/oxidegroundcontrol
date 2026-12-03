/// RTP/H.264 on UDP 5600, what PX4 and ArduPilot companion setups stream by default.
pub const DEFAULT_SOURCE: &str = "udpsrc port=5600 caps=application/x-rtp,media=video,clock-rate=90000,encoding-name=H264 ! rtph264depay ! decodebin";

#[cfg(feature = "video")]
pub const SOURCE_HELP: &str =
    "A gst-launch description that gives raw video, for example rtspsrc location=rtsp://host/stream ! decodebin";
#[cfg(not(feature = "video"))]
pub const SOURCE_HELP: &str = "This build receives RTP/H.264 on UDP only. Only port=N of the source is used.";

#[cfg(feature = "video")]
mod imp {
    use std::sync::{Arc, Mutex};

    use eframe::egui;
    use gstreamer as gst;
    use gstreamer::prelude::*;
    use gstreamer_app as gst_app;
    use gstreamer_video as gst_video;

    pub struct Video {
        pipeline: Option<gst::Pipeline>,
        frame: Arc<Mutex<Option<egui::ColorImage>>>,
        texture: Option<egui::TextureHandle>,
        pub error: Option<String>,
    }

    impl Video {
        /// `source` is a gst-launch description ending in raw video; conversion and the sink are appended.
        pub fn start(source: &str, ctx: egui::Context) -> Self {
            let frame = Arc::new(Mutex::new(None));
            let mut video = Self {
                pipeline: None,
                frame: frame.clone(),
                texture: None,
                error: None,
            };
            match build(source, frame, ctx) {
                Ok(p) => video.pipeline = Some(p),
                Err(e) => video.error = Some(e.to_string()),
            }
            video
        }

        pub fn texture(&mut self, ctx: &egui::Context) -> Option<&egui::TextureHandle> {
            if let Some(p) = &self.pipeline
                && let Some(bus) = p.bus()
                && let Some(msg) = bus.pop_filtered(&[gst::MessageType::Error])
                && let gst::MessageView::Error(e) = msg.view()
            {
                self.error = Some(e.error().to_string());
                let _ = p.set_state(gst::State::Null);
                self.pipeline = None;
            }
            if let Some(image) = self.frame.lock().unwrap().take() {
                match &mut self.texture {
                    Some(t) => t.set(image, egui::TextureOptions::LINEAR),
                    None => self.texture = Some(ctx.load_texture("video", image, egui::TextureOptions::LINEAR)),
                }
            }
            self.texture.as_ref()
        }
    }

    impl Drop for Video {
        fn drop(&mut self) {
            if let Some(p) = &self.pipeline {
                let _ = p.set_state(gst::State::Null);
            }
        }
    }

    fn build(
        source: &str,
        frame: Arc<Mutex<Option<egui::ColorImage>>>,
        ctx: egui::Context,
    ) -> Result<gst::Pipeline, Box<dyn std::error::Error>> {
        gst::init()?;
        let desc = format!(
            "{source} ! videoconvert ! video/x-raw,format=RGBA ! appsink name=sink sync=false max-buffers=1 drop=true"
        );
        let pipeline = gst::parse::launch(&desc)?
            .downcast::<gst::Pipeline>()
            .map_err(|_| "video description is not a pipeline")?;
        let sink = pipeline
            .by_name("sink")
            .and_then(|s| s.downcast::<gst_app::AppSink>().ok())
            .ok_or("appsink missing")?;

        sink.set_callbacks(
            gst_app::AppSinkCallbacks::builder()
                .new_sample(move |sink| {
                    let sample = sink.pull_sample().map_err(|_| gst::FlowError::Eos)?;
                    let caps = sample.caps().ok_or(gst::FlowError::Error)?;
                    let info = gst_video::VideoInfo::from_caps(caps).map_err(|_| gst::FlowError::Error)?;
                    let buffer = sample.buffer().ok_or(gst::FlowError::Error)?;
                    let map = buffer.map_readable().map_err(|_| gst::FlowError::Error)?;

                    let (w, h) = (info.width() as usize, info.height() as usize);
                    let stride = info.stride()[0] as usize;
                    let mut rgba = Vec::with_capacity(w * h * 4);
                    for row in map.chunks(stride).take(h) {
                        rgba.extend_from_slice(&row[..w * 4]);
                    }
                    *frame.lock().unwrap() = Some(egui::ColorImage::from_rgba_unmultiplied([w, h], &rgba));
                    ctx.request_repaint_after(crate::FRAME);
                    Ok(gst::FlowSuccess::Ok)
                })
                .build(),
        );
        pipeline.set_state(gst::State::Playing)?;
        Ok(pipeline)
    }
}

/// Without GStreamer: RTP/H.264 on the UDP port of the source, decoded by openh264.
#[cfg(all(feature = "openh264", not(feature = "video")))]
mod imp {
    use std::net::UdpSocket;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::{Arc, Mutex, mpsc};
    use std::time::Duration;

    use eframe::egui;
    use openh264::decoder::Decoder;
    use openh264::formats::YUVSource;

    use crate::rtp::H264Depacketizer;

    type Shared = Arc<Mutex<(Option<egui::ColorImage>, Option<String>)>>;

    /// How often the receiver looks for a stop request.
    const POLL: Duration = Duration::from_millis(200);

    /// A receiver of the previous source can hold the port for one more poll.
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

    pub struct Video {
        shared: Shared,
        stop: Arc<AtomicBool>,
        texture: Option<egui::TextureHandle>,
        pub error: Option<String>,
    }

    impl Drop for Video {
        fn drop(&mut self) {
            self.stop.store(true, Ordering::Relaxed);
        }
    }

    impl Video {
        /// Only `port=N` of `source` is used; the default is 5600.
        pub fn start(source: &str, ctx: egui::Context) -> Self {
            let port = source
                .split_whitespace()
                .find_map(|w| w.strip_prefix("port=")?.parse().ok())
                .unwrap_or(5600);
            let shared = Shared::default();
            let (tx, rx) = mpsc::channel();

            let stop = Arc::new(AtomicBool::new(false));

            let s = shared.clone();
            let c = ctx.clone();
            let halt = stop.clone();
            std::thread::spawn(move || {
                // A separate receiver keeps the socket drained while a picture decodes.
                let result = bind(port).and_then(|socket| {
                    socket.set_read_timeout(Some(POLL))?;
                    let mut rtp = H264Depacketizer::default();
                    let mut buf = vec![0; 65536];
                    while !halt.load(Ordering::Relaxed) {
                        let n = match socket.recv(&mut buf) {
                            Ok(n) => n,
                            Err(e)
                                if matches!(
                                    e.kind(),
                                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                                ) =>
                            {
                                continue;
                            }
                            Err(e) => return Err(e),
                        };
                        if let Some(unit) = rtp.push(&buf[..n])
                            && tx.send(unit).is_err()
                        {
                            return Ok(());
                        }
                    }
                    Ok(())
                });
                if let Err(e) = result {
                    s.lock().unwrap().1 = Some(format!("UDP port {port}: {e}"));
                    c.request_repaint_after(crate::FRAME);
                }
            });

            let s = shared.clone();
            std::thread::spawn(move || {
                let mut decoder = match Decoder::new() {
                    Ok(d) => d,
                    Err(e) => {
                        s.lock().unwrap().1 = Some(e.to_string());
                        return;
                    }
                };
                for unit in rx {
                    let Ok(Some(yuv)) = decoder.decode(&unit) else { continue };
                    let (w, h) = yuv.dimensions();
                    let mut rgba = vec![0; w * h * 4];
                    yuv.write_rgba8(&mut rgba);
                    s.lock().unwrap().0 = Some(egui::ColorImage::from_rgba_unmultiplied([w, h], &rgba));
                    ctx.request_repaint_after(crate::FRAME);
                }
            });

            Self {
                shared,
                stop,
                texture: None,
                error: None,
            }
        }

        pub fn texture(&mut self, ctx: &egui::Context) -> Option<&egui::TextureHandle> {
            let (image, error) = {
                let mut shared = self.shared.lock().unwrap();
                (shared.0.take(), shared.1.take())
            };
            if error.is_some() {
                self.error = error;
            }
            if let Some(image) = image {
                match &mut self.texture {
                    Some(t) => t.set(image, egui::TextureOptions::LINEAR),
                    None => self.texture = Some(ctx.load_texture("video", image, egui::TextureOptions::LINEAR)),
                }
            }
            self.texture.as_ref()
        }
    }
}

#[cfg(not(any(feature = "video", feature = "openh264")))]
mod imp {
    use eframe::egui;

    pub struct Video {
        pub error: Option<String>,
    }

    impl Video {
        pub fn start(_source: &str, _ctx: egui::Context) -> Self {
            Self {
                error: Some("built without video".into()),
            }
        }

        pub fn texture(&mut self, _ctx: &egui::Context) -> Option<&egui::TextureHandle> {
            None
        }
    }
}

pub use imp::Video;
