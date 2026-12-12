//! The flight review as one HTML file: inline SVG charts, no network access, print styles for a PDF.

use std::fmt::Write;

use super::FlightLog;
use super::review::{self, Axis, Plot};

/// Categorical colours (light, dark), in a fixed order that keeps adjacent pairs apart for colour-blind readers.
const SERIES: [(&str, &str); 8] = [
    ("#257de0", "#338ced"),
    ("#f47230", "#e76624"),
    ("#00b894", "#00a888"),
    ("#f2a600", "#d28e05"),
    ("#ee7fac", "#e24d8b"),
    ("#008a17", "#0aac23"),
    ("#6a4ce2", "#9887ef"),
    ("#ec4647", "#eb6263"),
];

const W: f64 = 960.0;
const H: f64 = 220.0;
const LEFT: f64 = 56.0;
const RIGHT: f64 = 12.0;
const TOP: f64 = 10.0;
const BOTTOM: f64 = 26.0;
/// Columns for the min-max reduction: two points each, more than a printed page can show.
const BUCKETS: usize = 700;

fn esc(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

/// 1, 2 or 5 times a power of ten, near `range / 5`.
fn tick_step(range: f64) -> f64 {
    let raw = (range / 5.0).max(1e-9);
    let p = 10f64.powf(raw.log10().floor());
    [1.0, 2.0, 5.0, 10.0]
        .into_iter()
        .map(|m| m * p)
        .find(|s| *s >= raw)
        .unwrap_or(10.0 * p)
}

/// Seconds between time ticks: steps that read well on a clock, about six in the range.
fn time_step(range: f64) -> f64 {
    const STEPS: [f64; 14] = [
        1.0, 2.0, 5.0, 10.0, 15.0, 30.0, 60.0, 120.0, 300.0, 600.0, 900.0, 1800.0, 3600.0, 7200.0,
    ];
    STEPS
        .into_iter()
        .find(|s| range / s <= 8.0)
        .unwrap_or_else(|| tick_step(range))
}

/// The tick values from `a` to `b`. At most 50: a damaged log can have a time of years or a value of 1e30, and
/// `a + step` can be `a` for a large `a`.
fn ticks(a: f64, b: f64, step: f64) -> impl Iterator<Item = f64> {
    let n = ((b - a) / step + 0.01).floor();
    let n = if n.is_finite() { n.clamp(0.0, 50.0) as usize } else { 0 };
    (0..=n).map(move |i| a + i as f64 * step)
}

fn fmt_tick(v: f64, step: f64) -> String {
    let decimals = (-step.log10().floor()).max(0.0) as usize;
    format!("{v:.decimals$}")
}

/// Keeps the lowest and the highest point of each column, in time order: the peaks stay in the chart.
fn reduce(t: &[f64], v: &[f64], x0: f64, x1: f64) -> Vec<(f64, f64)> {
    let span = (x1 - x0).max(1e-9);
    let mut out = Vec::with_capacity(BUCKETS * 2);
    let mut bucket = usize::MAX;
    let (mut lo, mut hi) = ((0.0, f64::INFINITY), (0.0, f64::NEG_INFINITY));
    let flush = |lo: (f64, f64), hi: (f64, f64), out: &mut Vec<(f64, f64)>| {
        if lo.1.is_finite() {
            let (a, b) = if lo.0 <= hi.0 { (lo, hi) } else { (hi, lo) };
            out.push(a);
            if b != a {
                out.push(b);
            }
        }
    };
    for (&x, &y) in t.iter().zip(v) {
        if !y.is_finite() || x < x0 || x > x1 {
            continue;
        }
        let b = (((x - x0) / span) * BUCKETS as f64) as usize;
        if b != bucket {
            flush(lo, hi, &mut out);
            bucket = b;
            (lo, hi) = ((x, y), (x, y));
        } else {
            if y < lo.1 {
                lo = (x, y);
            }
            if y > hi.1 {
                hi = (x, y);
            }
        }
    }
    flush(lo, hi, &mut out);
    out
}

/// Short numbers for the hover data.
fn num(v: f64) -> String {
    let s = format!("{v:.4}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" { "0".into() } else { s.into() }
}

/// A line to draw: name, colour slot, dashed, points.
type Drawn = (String, usize, bool, Vec<(f64, f64)>);

struct Chart<'a> {
    title: &'a str,
    unit: &'a str,
    axis: Axis,
    x: (f64, f64),
    lines: Vec<Drawn>,
    marks: &'a [(f64, String)],
    /// Mode bands: start, end, colour slot.
    bands: &'a [(f64, f64, usize)],
}

impl Chart<'_> {
    fn html(&self) -> String {
        let (x0, x1) = self.x;
        let pts = self.lines.iter().flat_map(|l| l.3.iter().map(|p| p.1));
        let (mut y0, mut y1) = pts.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), y| (a.min(y), b.max(y)));
        if !y0.is_finite() {
            return String::new();
        }
        if y1 - y0 < 1e-9 {
            (y0, y1) = (y0 - 1.0, y1 + 1.0);
        }
        let step = tick_step(y1 - y0);
        (y0, y1) = ((y0 / step).floor() * step, (y1 / step).ceil() * step);
        let px = |x: f64| LEFT + (x - x0) / (x1 - x0).max(1e-9) * (W - LEFT - RIGHT);
        let py = |y: f64| TOP + (y1 - y) / (y1 - y0) * (H - TOP - BOTTOM);
        let mut s = String::new();
        let _ = write!(
            s,
            r#"<figure class="chart"><figcaption>{}{}</figcaption>"#,
            esc(self.title),
            if self.unit.is_empty() {
                String::new()
            } else {
                format!(" <span class=unit>({})</span>", esc(self.unit))
            }
        );
        if self.lines.len() > 1 {
            s += "<div class=legend>";
            for (name, c, dashed, _) in &self.lines {
                let _ = write!(
                    s,
                    r#"<span><svg width=22 height=8><line x1=1 y1=4 x2=21 y2=4 class="s{c}{}"/></svg>{}</span>"#,
                    if *dashed { " dash" } else { "" },
                    esc(name)
                );
            }
            s += "</div>";
        }
        let _ = write!(
            s,
            r#"<svg class=plot viewBox="0 0 {W} {H}" preserveAspectRatio="none" data-x0="{x0}" data-x1="{x1}" data-axis="{}">"#,
            if self.axis == Axis::Hz { "Hz" } else { "s" }
        );
        for (a, b, c) in self.bands {
            let (a, b) = (px(a.max(x0)), px(b.min(x1)));
            if b > a {
                let _ = write!(
                    s,
                    r#"<rect x="{a:.1}" y="{TOP}" width="{:.1}" height="{}" class="band b{c}"/>"#,
                    b - a,
                    H - TOP - BOTTOM
                );
            }
        }
        for y in ticks(y0, y1, step) {
            let _ = write!(
                s,
                r#"<line x1="{LEFT}" x2="{}" y1="{:.1}" y2="{:.1}" class="grid"/><text x="{}" y="{:.1}" class="tick end">{}</text>"#,
                W - RIGHT,
                py(y),
                py(y),
                LEFT - 6.0,
                py(y) + 4.0,
                fmt_tick(y, step)
            );
        }
        let xstep = if self.axis == Axis::Time {
            time_step(x1 - x0)
        } else {
            tick_step(x1 - x0)
        };
        for x in ticks((x0 / xstep).ceil() * xstep, x1, xstep) {
            let label = if self.axis == Axis::Time {
                review::clock(x)
            } else {
                fmt_tick(x, xstep)
            };
            let _ = write!(
                s,
                r#"<text x="{:.1}" y="{}" class="tick mid">{label}</text>"#,
                px(x),
                H - 8.0
            );
        }
        for (mx, label) in self.marks {
            if *mx > x0 && *mx < x1 {
                let _ = write!(
                    s,
                    r#"<line x1="{0:.1}" x2="{0:.1}" y1="{TOP}" y2="{1}" class="mark"/><text x="{2:.1}" y="{3}" class="tick">{4} {5}</text>"#,
                    px(*mx),
                    H - BOTTOM,
                    px(*mx) + 4.0,
                    TOP + 12.0,
                    esc(label),
                    num(*mx)
                );
            }
        }
        let mut data = String::from("[");
        for (i, (name, c, dashed, p)) in self.lines.iter().enumerate() {
            let d: String = p
                .iter()
                .enumerate()
                .map(|(i, (x, y))| format!("{}{:.1},{:.1}", if i == 0 { "M" } else { "L" }, px(*x), py(*y)))
                .collect();
            let _ = write!(
                s,
                r#"<path d="{d}" class="line s{c}{}" vector-effect="non-scaling-stroke"/>"#,
                if *dashed { " dash" } else { "" }
            );
            let xs: Vec<String> = p.iter().map(|q| num(q.0)).collect();
            let ys: Vec<String> = p.iter().map(|q| num(q.1)).collect();
            let _ = write!(
                data,
                r#"{}{{"n":"{}","c":{c},"x":[{}],"y":[{}]}}"#,
                if i == 0 { "" } else { "," },
                esc(name).replace('\\', ""),
                xs.join(","),
                ys.join(",")
            );
        }
        data += "]";
        let _ = write!(
            s,
            r#"<line class=cross y1="{TOP}" y2="{}" x1="-10" x2="-10"/></svg><div class=tip hidden></div><script type="application/json">{data}</script></figure>"#,
            H - BOTTOM
        );
        s
    }
}

const STYLE: &str = r#"
:root{color-scheme:light dark;--bg:#fff;--fg:#191919;--muted:#666;--grid:#e6e6e6;--line:#d0d0d0;--card:#f7f7f8;
--s0:#257de0;--s1:#f47230;--s2:#00b894;--s3:#f2a600;--s4:#ee7fac;--s5:#008a17;--s6:#6a4ce2;--s7:#ec4647;
--warn:#b45309;--err:#c0262d}
@media (prefers-color-scheme:dark){:root{--bg:#191919;--fg:#efefef;--muted:#9c9c9c;--grid:#2e2e2e;--line:#444;--card:#222;
--s0:#338ced;--s1:#e76624;--s2:#00a888;--s3:#d28e05;--s4:#e24d8b;--s5:#0aac23;--s6:#9887ef;--s7:#eb6263;
--warn:#f2a600;--err:#eb6263}}
*{box-sizing:border-box}
body{margin:0 auto;max-width:1040px;padding:24px;background:var(--bg);color:var(--fg);
font:14px/1.45 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif}
h1{font-size:24px;margin:0 0 4px}h2{font-size:18px;margin:32px 0 8px;padding-top:8px;border-top:1px solid var(--line)}
.sub,.unit,.note{color:var(--muted)}.note{font-size:13px}
table{border-collapse:collapse;width:100%}td,th{text-align:left;padding:3px 8px;border-bottom:1px solid var(--grid);vertical-align:top}
th{color:var(--muted);font-weight:500}th.num{text-align:right}td.num{font-variant-numeric:tabular-nums;text-align:right}
.summary td:first-child{color:var(--muted);width:34%}
.chart{margin:16px 0;position:relative;break-inside:avoid}figcaption{font-weight:600;margin-bottom:2px}
.legend{display:flex;flex-wrap:wrap;gap:4px 16px;font-size:12px;color:var(--fg);margin:2px 0}
.legend span{display:inline-flex;align-items:center;gap:5px}
svg.plot{width:100%;height:220px;display:block;overflow:visible}
.grid{stroke:var(--grid);stroke-width:1}.tick{fill:var(--muted);font-size:11px}.end{text-anchor:end}.mid{text-anchor:middle}
.line{fill:none;stroke-width:1.5;stroke-linejoin:round}.dash{stroke-dasharray:5 3}
.mark{stroke:var(--fg);stroke-width:1;stroke-dasharray:2 3;opacity:.6}.cross{stroke:var(--muted);stroke-width:1;visibility:hidden}
svg.plot:hover .cross{visibility:visible}
.band{opacity:.10}
.s0{stroke:var(--s0)}.s1{stroke:var(--s1)}.s2{stroke:var(--s2)}.s3{stroke:var(--s3)}.s4{stroke:var(--s4)}.s5{stroke:var(--s5)}.s6{stroke:var(--s6)}.s7{stroke:var(--s7)}
.b0{fill:var(--s0)}.b1{fill:var(--s1)}.b2{fill:var(--s2)}.b3{fill:var(--s3)}.b4{fill:var(--s4)}.b5{fill:var(--s5)}.b6{fill:var(--s6)}.b7{fill:var(--s7)}.b8{fill:var(--muted)}
.legend line{stroke-width:2}
.modes{display:flex;flex-wrap:wrap;gap:4px 14px;font-size:12px}.modes i{display:inline-block;width:12px;height:12px;border-radius:2px;margin-right:5px;vertical-align:-2px;opacity:.35}
.tip{position:absolute;pointer-events:none;background:var(--bg);border:1px solid var(--line);border-radius:6px;padding:6px 8px;
font-size:12px;box-shadow:0 2px 8px rgba(0,0,0,.15);white-space:nowrap;z-index:2}
.tip b{font-weight:600}.tip i{display:inline-block;width:10px;height:2px;margin-right:6px;vertical-align:middle}
.sev3,.sev2,.sev1,.sev0{color:var(--err)}.sev4{color:var(--warn)}
.cols{columns:3 260px;column-gap:24px;font-size:12px}.cols div{break-inside:avoid;display:flex;justify-content:space-between;gap:8px;border-bottom:1px solid var(--grid)}
.cols span:last-child{font-variant-numeric:tabular-nums}
ul.find{padding-left:20px}ul.find li{margin:4px 0}
.track{width:100%;max-width:520px;height:auto;border:1px solid var(--grid);border-radius:6px}
.trackline{fill:none;stroke:var(--s0);stroke-width:2;vector-effect:non-scaling-stroke}
.toolbar{float:right}button{font:inherit;padding:4px 12px;border:1px solid var(--line);border-radius:6px;background:var(--card);color:var(--fg);cursor:pointer}
@media print{body{max-width:none;padding:0;font-size:11px}.toolbar,.tip{display:none!important}h2{break-after:avoid}
@page{size:A4;margin:12mm}}
"#;

const SCRIPT: &str = r#"
document.querySelectorAll('figure.chart').forEach(fig=>{
 const svg=fig.querySelector('svg.plot'),tip=fig.querySelector('.tip'),cross=fig.querySelector('.cross');
 const data=JSON.parse(fig.querySelector('script').textContent);if(!svg||!data.length)return;
 const x0=+svg.dataset.x0,x1=+svg.dataset.x1,hz=svg.dataset.axis==='Hz';
 const L=56,R=12,W=960;
 const fmt=v=>Math.abs(v)>=100?v.toFixed(0):Math.abs(v)>=10?v.toFixed(1):v.toFixed(2);
 const clock=s=>{s=Math.max(0,Math.round(s));const m=Math.floor(s/60);return m+':'+String(s%60).padStart(2,'0')};
 svg.addEventListener('mousemove',e=>{
  const r=svg.getBoundingClientRect(),vx=(e.clientX-r.left)/r.width*W;
  const x=x0+(vx-L)/(W-L-R)*(x1-x0);if(x<x0||x>x1){tip.hidden=true;return}
  cross.setAttribute('x1',vx);cross.setAttribute('x2',vx);
  let h='<b>'+(hz?fmt(x)+' Hz':clock(x))+'</b>';
  for(const d of data){let lo=0,hi=d.x.length-1;if(hi<0)continue;
   while(hi-lo>1){const m=(lo+hi)>>1;if(d.x[m]<=x)lo=m;else hi=m}
   const i=Math.abs(d.x[hi]-x)<Math.abs(d.x[lo]-x)?hi:lo;
   h+='<br><i style="background:var(--s'+d.c+')"></i>'+d.n+': '+fmt(d.y[i])}
  tip.innerHTML=h;tip.hidden=false;
  const fx=e.clientX-fig.getBoundingClientRect().left;
  tip.style.left=(fx>fig.clientWidth*0.6?fx-tip.offsetWidth-12:fx+12)+'px';tip.style.top=(svg.offsetTop+8)+'px'});
 svg.addEventListener('mouseleave',()=>{tip.hidden=true;cross.setAttribute('x1',-10);cross.setAttribute('x2',-10)});
});
"#;

fn chart_of(p: &Plot, x: (f64, f64), bands: &[(f64, f64, usize)]) -> String {
    // Past eight colours, lines are cut: no generated hues.
    let lines = p
        .lines
        .iter()
        .take(SERIES.len())
        .enumerate()
        .map(|(c, l)| (l.name.clone(), c, l.dashed, reduce(&l.s.t, &l.s.v, x.0, x.1)))
        .collect();
    Chart {
        title: &p.title,
        unit: &p.unit,
        axis: p.axis,
        x,
        lines,
        marks: &p.marks,
        bands: if p.axis == Axis::Time { bands } else { &[] },
    }
    .html()
}

fn track_svg(t: &review::Track) -> String {
    let (n0, n1) = t
        .north
        .iter()
        .fold((0.0f64, 0.0f64), |(a, b), v| (a.min(*v), b.max(*v)));
    let (e0, e1) = t.east.iter().fold((0.0f64, 0.0f64), |(a, b), v| (a.min(*v), b.max(*v)));
    let size = (n1 - n0).max(e1 - e0).max(10.0) * 1.1;
    let (cn, ce) = ((n0 + n1) / 2.0, (e0 + e1) / 2.0);
    // 500 units across; north up.
    let x = |e: f64| 250.0 + (e - ce) / size * 500.0;
    let y = |n: f64| 250.0 - (n - cn) / size * 500.0;
    let step = (t.north.len() / 4000).max(1);
    let d: String = (0..t.north.len())
        .step_by(step)
        .enumerate()
        .map(|(k, i)| {
            format!(
                "{}{:.1},{:.1}",
                if k == 0 { "M" } else { "L" },
                x(t.east[i]),
                y(t.north[i])
            )
        })
        .collect();
    let bar = tick_step(size / 2.0);
    format!(
        r#"<figure class=chart><figcaption>GPS track <span class=unit>(north up, from the first fix)</span></figcaption>
<svg class=track viewBox="0 0 500 500"><path d="{d}" class="trackline"/><circle cx="{:.1}" cy="{:.1}" r=5 fill="var(--s5)"/>
<circle cx="{:.1}" cy="{:.1}" r=5 fill="var(--s7)"/><line x1=16 y1=484 x2="{:.1}" y2=484 stroke="var(--fg)" stroke-width="2"/>
<text x=16 y=476 class=tick>{} m</text></svg><div class=legend><span><svg width=12 height=12><circle cx=6 cy=6 r=5 fill="var(--s5)"/></svg>Start</span>
<span><svg width=12 height=12><circle cx=6 cy=6 r=5 fill="var(--s7)"/></svg>End</span></div></figure>"#,
        x(t.east[0]),
        y(t.north[0]),
        x(*t.east.last().unwrap_or(&0.0)),
        y(*t.north.last().unwrap_or(&0.0)),
        16.0 + bar / size * 500.0,
        num(bar),
    )
}

/// The report of `log`. `name` is the file name, for the title.
pub fn render(log: &FlightLog, name: &str) -> String {
    let armed = review::armed(log);
    let plots = review::plots(log);
    let track = review::track(log, &armed);
    let modes = review::modes(log);
    let x = (0.0, log.duration.max(1.0));

    // Mode bands: one colour for each mode, in the order of the first use.
    let mut names: Vec<&str> = Vec::new();
    let mut bands = Vec::new();
    for (i, (t, m)) in modes.iter().enumerate() {
        let slot = names.iter().position(|n| n == m).unwrap_or_else(|| {
            names.push(m);
            names.len() - 1
        });
        let end = modes.get(i + 1).map_or(log.duration, |n| n.0);
        bands.push((*t, end, slot.min(8)));
    }

    let mut h = String::with_capacity(1 << 20);
    let _ = write!(
        h,
        r#"<!DOCTYPE html><html lang=en><head><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">
<title>Flight review – {}</title><style>{STYLE}</style></head><body>
<div class=toolbar><button onclick="print()">Print or save as PDF</button></div>
<h1>Flight review</h1><div class=sub>{} · {} · made by OxideGroundControl {}</div>"#,
        esc(name),
        esc(name),
        esc(log.info.get("firmware").map_or("unknown firmware", |s| s)),
        env!("CARGO_PKG_VERSION")
    );

    h += "<h2>Summary</h2><table class=summary>";
    for (k, v) in review::summary(log, &armed, &plots, track.as_ref()) {
        let _ = write!(h, "<tr><td>{}</td><td>{}</td></tr>", esc(&k), esc(&v));
    }
    h += "</table>";
    if !modes.is_empty() {
        h += "<h2>Flight modes</h2><div class=modes>";
        for (i, n) in names.iter().enumerate() {
            let _ = write!(
                h,
                r#"<span><i style="background:var(--{})"></i>{}</span>"#,
                if i < 8 { format!("s{i}") } else { "muted".into() },
                esc(n)
            );
        }
        h += "</div><table><tr><th>Time</th><th>Mode</th></tr>";
        for (t, m) in &modes {
            let _ = write!(h, "<tr><td>{}</td><td>{}</td></tr>", review::clock(*t), esc(m));
        }
        h += "</table>";
    }
    if let Some(t) = &track {
        h += &track_svg(t);
    }

    h += "<h2>Flight</h2><p class=note>Dashed lines are setpoints. The coloured bands are the flight modes. \
          Move the pointer over a chart for the values.</p>";
    for p in &plots {
        h += &chart_of(p, x, &bands);
    }

    h += "<h2>Filter review</h2>";
    match review::spectrum(log, &armed) {
        Some(s) => {
            let _ = write!(
                h,
                "<p class=note>Gyro noise spectrum while armed, from the {} at {:.0} Hz. Peaks above 25 Hz are \
                 usually the motors and the propellers; a notch filter removes them with less delay than the \
                 low-pass filter.</p>",
                esc(&s.source),
                s.rate
            );
            let mut p = Plot {
                title: "Gyro power spectral density".into(),
                unit: "dB (°/s)²/Hz".into(),
                axis: Axis::Hz,
                lines: Vec::new(),
                marks: review::filter_marks(log),
            };
            for (axis, db) in ["X (roll)", "Y (pitch)", "Z (yaw)"].iter().zip(&s.db) {
                p.lines.push(review::Line {
                    name: axis.to_string(),
                    s: super::Series {
                        t: s.hz.clone(),
                        v: db.clone(),
                    },
                    dashed: false,
                });
            }
            h += &chart_of(&p, (0.0, s.rate / 2.0), &[]);
            h += "<ul class=find>";
            for f in review::filter_findings(log, &s) {
                let _ = write!(h, "<li>{}</li>", esc(&f));
            }
            h += "</ul>";
        }
        None => {
            h += "<p class=note>The log has no gyro data at a rate for a spectrum. On ArduPilot, set \
                  INS_LOG_BAT_MASK = 1 for the batch sampler; on PX4, set SDLOG_PROFILE bit 2 (high rate) or bit 4 \
                  (raw FIFO).</p>";
        }
    }
    let fp = review::filter_params(log);
    if !fp.is_empty() {
        h += "<table><tr><th>Parameter</th><th class=num>Value</th><th>Meaning</th></tr>";
        for (n, v, what) in fp {
            let _ = write!(
                h,
                "<tr><td>{n}</td><td class=num>{}</td><td>{}</td></tr>",
                num(v),
                esc(what)
            );
        }
        h += "</table>";
    }

    // Betaflight has no EKF earth field.
    if log.format != super::Format::Blackbox {
        h += "<h2>MagFit</h2>";
        match review::magfit(log, &armed) {
            Some(f) => {
                let _ = write!(
                    h,
                    "<p class=note>Compass 1 against the earth field of the EKF ({} {}), turned into the body frame \
                 with the attitude. {} samples while armed. The fit finds a constant bias and a part that changes \
                 with the {}.</p><table><tr><th></th><th class=num>X</th><th class=num>Y</th><th class=num>Z</th></tr>",
                    num(f.earth),
                    f.unit,
                    f.samples,
                    if f.interference == "A" {
                        "battery current"
                    } else {
                        "throttle"
                    }
                );
                let row = |label: &str, v: [f64; 3]| {
                    format!(
                        "<tr><td>{label}</td><td class=num>{}</td><td class=num>{}</td><td class=num>{}</td></tr>",
                        num(v[0]),
                        num(v[1]),
                        num(v[2])
                    )
                };
                h += &row(&format!("Bias ({})", f.unit), f.bias);
                h += &row(&format!("For each {} ({})", f.interference, f.unit), f.per_unit);
                let _ = write!(
                    h,
                    "</table><p>Error (RMS): {} {u} before the fit, {} {u} after it.</p><ul class=find>",
                    num(f.rms.0),
                    num(f.rms.1),
                    u = f.unit
                );
                for s in &f.suggestions {
                    let _ = write!(h, "<li>{}</li>", esc(s));
                }
                h += "</ul>";
                let [a, b, c] = f.length;
                let p = Plot {
                    title: "Field length".into(),
                    unit: f.unit.into(),
                    axis: Axis::Time,
                    lines: vec![
                        review::Line {
                            name: "Measured".into(),
                            s: a,
                            dashed: false,
                        },
                        review::Line {
                            name: "With the fit".into(),
                            s: b,
                            dashed: false,
                        },
                        review::Line {
                            name: "Earth field (EKF)".into(),
                            s: c,
                            dashed: false,
                        },
                    ],
                    marks: Vec::new(),
                };
                h += &chart_of(&p, x, &bands);
            }
            None => {
                h += "<p class=note>No fit: the log needs compass, attitude and EKF earth field data (ArduPilot MAG, \
                  ATT, XKF2; PX4 vehicle_magnetometer, vehicle_attitude, estimator_states) and at least 100 samples \
                  while armed.</p>";
            }
        }
    }

    let _ = write!(h, "<h2>Messages ({})</h2>", log.texts.len());
    if log.texts.is_empty() {
        h += "<p class=note>No messages.</p>";
    } else {
        h += "<table><tr><th>Time</th><th>Message</th></tr>";
        for t in log.texts.iter().take(2000) {
            let _ = write!(
                h,
                "<tr class=sev{}><td>{}</td><td>{}</td></tr>",
                t.severity,
                review::clock(t.t),
                esc(&t.text)
            );
        }
        h += "</table>";
    }

    let _ = write!(
        h,
        "<h2>Parameters ({})</h2><details><summary>Show all parameters</summary><div class=cols>",
        log.params.len()
    );
    for (k, v) in &log.params {
        let _ = write!(h, "<div><span>{}</span><span>{}</span></div>", esc(k), num(*v));
    }
    let _ = write!(h, "</div></details><script>{SCRIPT}</script></body></html>");
    h
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reduce_keeps_the_peaks() {
        let t: Vec<f64> = (0..100_000).map(|i| i as f64 / 1000.0).collect();
        let mut v = vec![0.0; t.len()];
        v[54_321] = 9.0;
        let r = reduce(&t, &v, 0.0, 100.0);
        assert!(r.len() <= BUCKETS * 2 + 2);
        assert!(r.iter().any(|p| p.1 == 9.0));
        assert!(r.windows(2).all(|w| w[0].0 <= w[1].0));
    }

    #[test]
    fn ticks_are_round() {
        assert_eq!(tick_step(100.0), 20.0);
        assert_eq!(tick_step(7.0), 2.0);
        assert_eq!(time_step(1383.0), 300.0);
        assert_eq!(time_step(30.0), 5.0);
        assert_eq!(ticks(0.0, 10.0, 5.0).collect::<Vec<_>>(), [0.0, 5.0, 10.0]);
        assert!(ticks(1e17, 1e17 + 1e3, 0.5).count() <= 51);
        assert_eq!(ticks(0.0, 1e13, 7200.0).count(), 51);
        assert_eq!(ticks(0.0, f64::INFINITY, f64::INFINITY).count(), 1);
        assert_eq!(fmt_tick(0.5, 0.5), "0.5");
        assert_eq!(esc("<a&\">"), "&lt;a&amp;&quot;&gt;");
    }

    /// Cut and damaged logs give a report or an error, never a panic.
    #[test]
    fn damaged_logs_do_not_panic() {
        for data in [
            super::super::dataflash::tests::sample(),
            super::super::ulog::tests::sample(),
        ] {
            for cut in 0..data.len() {
                if let Ok(log) = FlightLog::parse(data[..cut].to_vec()) {
                    render(&log, "cut");
                }
            }
            let mut seed = 12345u32;
            for _ in 0..300 {
                let mut d = data.clone();
                for _ in 0..4 {
                    seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12345);
                    let i = (seed >> 8) as usize % d.len();
                    d[i] = (seed >> 3) as u8;
                }
                if let Ok(log) = FlightLog::parse(d) {
                    render(&log, "flipped");
                }
            }
        }
    }

    #[test]
    fn report_of_a_small_log() {
        let log = FlightLog::parse(super::super::dataflash::tests::sample()).unwrap();
        let html = render(&log, "test<1>.bin");
        assert!(html.starts_with("<!DOCTYPE html>"));
        assert!(html.contains("test&lt;1&gt;.bin"));
        assert!(html.contains("<figcaption>Roll"));
        assert!(html.contains("INS_HNTCH_ENABLE"));
        assert!(
            !html.contains("http"),
            "the report must not load anything from the network"
        );
    }
}
