use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use eframe::egui::{
    self, Align, Align2, Color32, ColorImage, CornerRadius, FontId, Layout, Pos2, Rect, RichText, Sense, Stroke,
    StrokeKind, TextureHandle, TextureOptions, pos2, vec2,
};
use serde::{Deserialize, Serialize};

use crate::device::{self, Cmd, DEMO_PORT, DeviceHandle, DeviceInfo, Event, Frame, PortEntry};
use crate::image::{Orientation, Palette, RangeSmoother, Thermal, colorize, upscale};
use crate::protocol::reg;

const SMOOTH_FACTOR: usize = 4;
const ACCENT: Color32 = Color32::from_rgb(214, 132, 58);
const ERROR: Color32 = Color32::from_rgb(222, 96, 84);

#[derive(Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Units {
    C,
    F,
    K,
}

impl Units {
    fn conv(self, c: f32) -> f32 {
        match self {
            Units::C => c,
            Units::F => c * 1.8 + 32.0,
            Units::K => c + 273.15,
        }
    }
    fn back(self, v: f32) -> f32 {
        match self {
            Units::C => v,
            Units::F => (v - 32.0) / 1.8,
            Units::K => v - 273.15,
        }
    }
    fn suffix(self) -> &'static str {
        match self {
            Units::C => "°C",
            Units::F => "°F",
            Units::K => "K",
        }
    }
    fn fmt(self, c: f32) -> String {
        format!("{:.1} {}", self.conv(c), self.suffix())
    }
}

#[derive(Clone, Serialize, Deserialize)]
#[serde(default)]
struct Settings {
    palette: Palette,
    units: Units,
    auto_range: bool,
    clip_outliers: bool,
    manual_lo: f32,
    manual_hi: f32,
    smooth: bool,
    markers: bool,
    orient: Orientation,
    last_port: Option<String>,
    auto_connect: bool,
    show_panel: bool,
    /// Network cameras, most recent first.
    net_addrs: Vec<String>,
    /// Denoiser strength: 0 off, 1 low, 2 high.
    filter: u8,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            palette: Palette::Ironbow,
            units: Units::C,
            auto_range: true,
            clip_outliers: false,
            manual_lo: 15.0,
            manual_hi: 40.0,
            smooth: false,
            markers: true,
            orient: Orientation { flip_h: true, ..Default::default() },
            last_port: None,
            auto_connect: true,
            show_panel: true,
            net_addrs: vec![device::DEFAULT_NET_ADDR.into()],
            filter: 1,
        }
    }
}

enum Conn {
    Idle,
    Connecting(DeviceHandle),
    Live(DeviceHandle),
}

impl Conn {
    fn handle(&self) -> Option<&DeviceHandle> {
        match self {
            Conn::Idle => None,
            Conn::Connecting(h) | Conn::Live(h) => Some(h),
        }
    }
}

struct Status {
    text: String,
    error: bool,
    at: Instant,
}

pub struct App {
    s: Settings,
    ports: Arc<Mutex<Vec<PortEntry>>>,
    selected: Option<String>,
    conn: Conn,
    info: Option<DeviceInfo>,
    user_disconnected: bool,
    retry_at: Option<Instant>,
    /// Automatic reconnect attempts left for a network camera.
    net_retries: u8,
    addr_input: String,
    status: Option<Status>,

    raw: Option<Frame>,
    thermal: Thermal,
    dirty: bool,
    range: (f32, f32),
    auto: RangeSmoother,
    range_at: Option<Instant>,
    tex: Option<TextureHandle>,
    tex_size: [usize; 2],
    bar: Option<(Palette, TextureHandle)>,
    pix: Vec<Color32>,
    tmp: Vec<f32>,
    up: Vec<f32>,

    rec: Option<(PathBuf, Instant)>,
    reg_addr: String,
    reg_val: String,
    out_dir: PathBuf,
}

impl App {
    pub fn new(cc: &eframe::CreationContext<'_>, demo: bool) -> Self {
        let s: Settings = cc.storage.and_then(|st| eframe::get_value(st, eframe::APP_KEY)).unwrap_or_default();
        style(&cc.egui_ctx);

        let ports = Arc::new(Mutex::new(device::scan_ports()));
        spawn_port_scanner(ports.clone(), cc.egui_ctx.clone());

        let out_dir = std::env::var_os("USERPROFILE")
            .or_else(|| std::env::var_os("HOME"))
            .map(PathBuf::from)
            .unwrap_or_default()
            .join("Pictures")
            .join("Thermview");

        let mut app = Self {
            selected: s.last_port.clone(),
            s: s.clone(),
            ports,
            conn: Conn::Idle,
            info: None,
            user_disconnected: false,
            retry_at: None,
            net_retries: if s.auto_connect && s.last_port.as_deref().is_some_and(device::is_network) { 1 } else { 0 },
            addr_input: String::new(),
            status: None,
            raw: None,
            thermal: Thermal::default(),
            dirty: false,
            range: (0.0, 1.0),
            auto: RangeSmoother::default(),
            range_at: None,
            tex: None,
            tex_size: [0, 0],
            bar: None,
            pix: Vec::new(),
            tmp: Vec::new(),
            up: Vec::new(),
            rec: None,
            reg_addr: "B1".into(),
            reg_val: String::new(),
            out_dir,
        };
        if demo {
            app.connect(DEMO_PORT.into(), &cc.egui_ctx);
        }
        app
    }

    fn set_status(&mut self, text: impl Into<String>, error: bool) {
        self.status = Some(Status { text: text.into(), error, at: Instant::now() });
    }

    fn connect(&mut self, port: String, ctx: &egui::Context) {
        self.disconnect();
        self.selected = Some(port.clone());
        self.user_disconnected = false;
        let h = DeviceHandle::open(&port, ctx.clone());
        h.shared.filter.store(self.s.filter, std::sync::atomic::Ordering::Relaxed);
        self.conn = Conn::Connecting(h);
    }

    fn disconnect(&mut self) {
        let old = std::mem::replace(&mut self.conn, Conn::Idle);
        if let Conn::Connecting(h) | Conn::Live(h) = old {
            // Closing waits for the sensor to acknowledge; keep that off the UI thread.
            std::thread::spawn(move || drop(h));
        }
        self.info = None;
        self.rec = None;
        self.raw = None;
        self.auto.reset();
    }

    fn send(&self, cmd: Cmd) {
        if let Conn::Live(h) = &self.conn {
            h.send(cmd);
        }
    }

    fn write_reg(&mut self, addr: u8, value: u8) {
        self.send(Cmd::Write(addr, value));
        if let Some(info) = &mut self.info {
            info.regs.insert(addr, value);
        }
    }

    fn handle_events(&mut self, ctx: &egui::Context) {
        let events: Vec<Event> = match self.conn.handle() {
            Some(h) => h.events.try_iter().collect(),
            None => vec![],
        };
        for ev in events {
            match ev {
                Event::Connected(info) => {
                    self.s.last_port = Some(info.port.clone());
                    if device::is_network(&info.port) {
                        self.s.net_addrs.retain(|a| a != &info.port);
                        self.s.net_addrs.insert(0, info.port.clone());
                        self.s.net_addrs.truncate(5);
                    }
                    self.info = Some(info);
                    if let Conn::Connecting(h) = std::mem::replace(&mut self.conn, Conn::Idle) {
                        self.conn = Conn::Live(h);
                    }
                    self.status = None;
                }
                Event::Failed(msg) => {
                    self.disconnect();
                    self.retry_at = Some(Instant::now() + Duration::from_secs(4));
                    self.set_status(msg, true);
                }
                Event::Lost(msg) => {
                    if self.selected.as_deref().is_some_and(device::is_network) {
                        self.net_retries = 3;
                    }
                    self.disconnect();
                    self.retry_at = Some(Instant::now() + Duration::from_millis(800));
                    self.set_status(format!("Connection lost: {msg}"), true);
                }
                Event::RegRead(a, v) => {
                    if let Some(info) = &mut self.info {
                        info.regs.insert(a, v);
                    }
                    if u8::from_str_radix(self.reg_addr.trim(), 16).ok() == Some(a) {
                        self.reg_val = format!("{v:02X}");
                    }
                }
                Event::RegWritten(a, v) => {
                    if let Some(info) = &mut self.info {
                        info.regs.insert(a, v);
                    }
                }
                Event::Timeout(what) => self.set_status(format!("No reply to {what}"), true),
                Event::NoModule => self.set_status("Camera module not detected", true),
                Event::RecordingStarted(p) => self.rec = Some((p, Instant::now())),
                Event::RecordingStopped(p, n) => {
                    self.rec = None;
                    let name = p.file_name().map(|f| f.to_string_lossy().to_string()).unwrap_or_default();
                    self.set_status(format!("Saved {n} frames to {name}"), false);
                }
                Event::RecordingError(e) => {
                    self.rec = None;
                    self.set_status(format!("Recording stopped: {e}"), true);
                }
            }
        }

        // Auto-connect to a SenXor when one is present.
        let ports = self.ports.lock().unwrap().clone();
        if let Some(sel) = &self.selected {
            let serial = sel != DEMO_PORT && !device::is_network(sel);
            if serial && !ports.iter().any(|p| &p.name == sel) && matches!(self.conn, Conn::Idle) {
                // Unplugged while idle: a replug should reconnect on its own.
                self.user_disconnected = false;
            }
        }
        let retry_ok = self.retry_at.is_none_or(|t| Instant::now() >= t);
        if matches!(self.conn, Conn::Idle) && self.s.auto_connect && !self.user_disconnected && retry_ok {
            let net = self.selected.clone().filter(|s| device::is_network(s));
            if let (Some(addr), true) = (net, self.net_retries > 0) {
                self.net_retries -= 1;
                self.connect(addr, ctx);
            } else {
                let senxor: Vec<&PortEntry> = ports.iter().filter(|p| p.senxor).collect();
                let pick = senxor
                    .iter()
                    .find(|p| Some(&p.name) == self.s.last_port.as_ref())
                    .or(senxor.first())
                    .map(|p| p.name.clone());
                if let Some(p) = pick {
                    self.connect(p, ctx);
                }
            }
        }
        if let Some(t) = self.retry_at {
            if Instant::now() < t {
                ctx.request_repaint_after(t - Instant::now());
            }
        }
    }

    fn pull_frame(&mut self) {
        if let Conn::Live(h) = &self.conn {
            if let Some(f) = h.shared.latest.lock().unwrap().take() {
                self.raw = Some(f);
                self.dirty = true;
            }
        }
    }

    fn rebuild_image(&mut self, ctx: &egui::Context) {
        if !self.dirty {
            return;
        }
        self.dirty = false;
        let Some(f) = &self.raw else { return };
        self.thermal = match &f.den {
            Some(d) => Thermal::from_dk(d, f.width, f.height, self.s.orient),
            None => Thermal::from_dk(&f.dk, f.width, f.height, self.s.orient),
        };
        let t = &self.thermal;
        let now = Instant::now();
        let dt = self.range_at.map_or(0.0, |p| (now - p).as_secs_f32());
        self.range_at = Some(now);
        let (mut lo, mut hi) = if self.s.auto_range {
            let target = if self.s.clip_outliers { t.percentile_range(0.005) } else { (t.min, t.max) };
            self.auto.update(target, dt)
        } else {
            self.auto.reset();
            (self.s.manual_lo.min(self.s.manual_hi), self.s.manual_lo.max(self.s.manual_hi))
        };
        if hi - lo < 1.0 {
            let mid = (hi + lo) * 0.5;
            lo = mid - 0.5;
            hi = mid + 0.5;
        }
        self.range = (lo, hi);

        let lut = self.s.palette.lut();
        let (size, opts) = if self.s.smooth {
            upscale(&t.c, t.w, t.h, SMOOTH_FACTOR, &mut self.tmp, &mut self.up);
            colorize(&self.up, lo, hi, lut, &mut self.pix);
            ([t.w * SMOOTH_FACTOR, t.h * SMOOTH_FACTOR], TextureOptions::LINEAR)
        } else {
            colorize(&t.c, lo, hi, lut, &mut self.pix);
            ([t.w, t.h], TextureOptions::NEAREST)
        };
        let img = ColorImage::new(size, self.pix.clone());
        self.tex_size = size;
        match &mut self.tex {
            Some(tex) => tex.set(img, opts),
            None => self.tex = Some(ctx.load_texture("thermal", img, opts)),
        }
    }

    fn colorbar(&mut self, ctx: &egui::Context) -> egui::TextureId {
        if self.bar.as_ref().is_none_or(|(p, _)| *p != self.s.palette) {
            let lut = self.s.palette.lut();
            let px: Vec<Color32> = (0..256).rev().map(|i| Color32::from_rgb(lut[i][0], lut[i][1], lut[i][2])).collect();
            let tex = ctx.load_texture("colorbar", ColorImage::new([1, 256], px), TextureOptions::LINEAR);
            self.bar = Some((self.s.palette, tex));
        }
        self.bar.as_ref().unwrap().1.id()
    }

    fn file_stem(&self) -> PathBuf {
        let _ = std::fs::create_dir_all(&self.out_dir);
        self.out_dir.join(format!("thermview_{}", chrono::Local::now().format("%Y%m%d_%H%M%S")))
    }

    fn snapshot(&mut self) {
        if self.raw.is_none() {
            return;
        }
        let stem = self.file_stem();
        let res = (|| -> std::io::Result<()> {
            // Image as shown, scaled up for viewing.
            let [w, h] = self.tex_size;
            let k = (640 / w.max(1)).max(1);
            let mut rgb = Vec::with_capacity(w * h * k * k * 3);
            for y in 0..h * k {
                for x in 0..w * k {
                    let c = self.pix[(y / k) * w + x / k];
                    rgb.extend_from_slice(&[c.r(), c.g(), c.b()]);
                }
            }
            let file = std::fs::File::create(stem.with_extension("png"))?;
            let mut enc = png::Encoder::new(std::io::BufWriter::new(file), (w * k) as u32, (h * k) as u32);
            enc.set_color(png::ColorType::Rgb);
            enc.set_depth(png::BitDepth::Eight);
            enc.write_header().map_err(std::io::Error::other)?.write_image_data(&rgb).map_err(std::io::Error::other)?;

            // Temperatures, one row per sensor row.
            let t = &self.thermal;
            let mut csv = String::with_capacity(t.c.len() * 7);
            for row in t.c.chunks(t.w) {
                let line: Vec<String> = row.iter().map(|v| format!("{v:.2}")).collect();
                csv.push_str(&line.join(","));
                csv.push('\n');
            }
            std::fs::write(stem.with_extension("csv"), csv)
        })();
        match res {
            Ok(()) => {
                let name = stem.file_name().unwrap().to_string_lossy().to_string();
                self.set_status(format!("Saved {name}.png and .csv"), false);
            }
            Err(e) => self.set_status(format!("Snapshot failed: {e}"), true),
        }
    }

    fn toggle_record(&mut self) {
        if !matches!(self.conn, Conn::Live(_)) {
            return;
        }
        if self.rec.is_some() {
            self.send(Cmd::Record(None));
        } else {
            let path = self.file_stem().with_extension("tvraw");
            self.send(Cmd::Record(Some(path)));
        }
    }

    fn shortcuts(&mut self, ctx: &egui::Context) {
        if ctx.text_edit_focused() {
            return;
        }
        let (snap, rec, pal, copy) = ctx.input(|i| {
            (
                i.key_pressed(egui::Key::S) && !i.modifiers.command,
                i.key_pressed(egui::Key::R) && !i.modifiers.command,
                i.key_pressed(egui::Key::P),
                i.modifiers.command && i.key_pressed(egui::Key::C),
            )
        });
        if snap {
            self.snapshot();
        }
        if rec {
            self.toggle_record();
        }
        if pal {
            self.s.palette = self.s.palette.next();
            self.dirty = true;
        }
        if copy && self.raw.is_some() {
            ctx.copy_image(ColorImage::new(self.tex_size, self.pix.clone()));
            self.set_status("Image copied", false);
        }
    }

    // ---------------------------------------------------------------- UI

    fn top_bar(&mut self, ui: &mut egui::Ui) {
        // Right-hand group first, so the left group only gets the space that is left.
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            ui.toggle_value(&mut self.s.show_panel, "Settings");
            let live = matches!(self.conn, Conn::Live(_));
            let rec_text = if self.rec.is_some() { RichText::new("Stop").color(ERROR) } else { RichText::new("Record") };
            if ui.add_enabled(live, egui::Button::new(rec_text).min_size(vec2(64.0, 0.0))).on_hover_text("R").clicked() {
                self.toggle_record();
            }
            if ui.add_enabled(self.raw.is_some(), egui::Button::new("Snapshot")).on_hover_text("S").clicked() {
                self.snapshot();
            }
            if let Some((_, t)) = &self.rec {
                let s = t.elapsed().as_secs();
                ui.label(RichText::new(format!("{:02}:{:02}", s / 60, s % 60)).color(ERROR).monospace());
                ui.ctx().request_repaint_after(Duration::from_millis(500));
            }
            if let (Conn::Live(h), true) = (&self.conn, ui.available_width() > 330.0) {
                ui.label(RichText::new(format!("{:.1} fps", h.shared.fps())).monospace());
            }
            ui.with_layout(Layout::left_to_right(Align::Center), |ui| self.connection_controls(ui));
        });
    }

    fn connection_controls(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        let ports = self.ports.lock().unwrap().clone();
        let label = |name: &str| -> String {
            if name == DEMO_PORT {
                return "Simulated sensor".into();
            }
            if device::is_network(name) {
                return format!("{name}  Network");
            }
            match ports.iter().find(|p| p.name == name) {
                Some(p) => format!("{}  {}", p.name, p.desc),
                None => format!("{name}  (not present)"),
            }
        };
        let selected_text = match &self.selected {
            Some(s) => label(s),
            None if ports.is_empty() => "No sensor found".into(),
            None => "Select a port".into(),
        };
        let button_w = 92.0;
        let combo_w = (ui.available_width() - button_w - 40.0).clamp(110.0, 210.0);
        let mut choice = self.selected.clone();
        let net_addrs = self.s.net_addrs.clone();
        let addr_input = &mut self.addr_input;
        egui::ComboBox::from_id_salt("port")
            .selected_text(selected_text)
            .width(combo_w)
            .truncate()
            // The address field needs clicks inside the list to keep it open.
            .close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside)
            .show_ui(ui, |ui| {
                let mut item = |ui: &mut egui::Ui, name: &str, text: String| {
                    if ui.selectable_label(choice.as_deref() == Some(name), text).clicked() {
                        choice = Some(name.to_string());
                        ui.close();
                    }
                };
                for p in &ports {
                    item(ui, &p.name, format!("{}  {}", p.name, p.desc));
                }
                item(ui, DEMO_PORT, "Simulated sensor".into());
                ui.separator();
                for a in &net_addrs {
                    item(ui, a, format!("{a}  Network"));
                }
                ui.horizontal(|ui| {
                    let edit = ui.add(
                        egui::TextEdit::singleline(addr_input).hint_text("Camera IP address").desired_width(150.0),
                    );
                    let enter = edit.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                    let valid = device::normalize_address(addr_input);
                    let clicked = ui.add_enabled(valid.is_some(), egui::Button::new("Connect")).clicked();
                    if let (Some(a), true) = (valid, clicked || enter) {
                        choice = Some(a);
                        addr_input.clear();
                        ui.close();
                    }
                });
            });
        if choice != self.selected {
            if let Some(p) = choice {
                self.retry_at = None;
                self.connect(p, &ctx);
            }
        }

        let state = match &self.conn {
            Conn::Idle => 0,
            Conn::Connecting(_) => 1,
            Conn::Live(_) => 2,
        };
        let size = vec2(button_w, 0.0);
        match state {
            0 => {
                let can = self.selected.is_some();
                if ui.add_enabled(can, egui::Button::new("Connect").min_size(size)).clicked() {
                    if let Some(p) = self.selected.clone() {
                        self.retry_at = None;
                        self.connect(p, &ctx);
                    }
                }
            }
            1 => {
                ui.add_enabled(false, egui::Button::new("Connecting").min_size(size));
            }
            _ => {
                if ui.add(egui::Button::new("Disconnect").min_size(size)).clicked() {
                    self.disconnect();
                    self.user_disconnected = true;
                }
            }
        }
        if let Some(info) = &self.info {
            let model = info.model();
            if ui.available_width() > 12.0 + model.len() as f32 * 7.5 {
                ui.label(RichText::new(model).weak());
            }
        }
    }

    fn bottom_bar(&mut self, ui: &mut egui::Ui, cursor: Option<f32>) {
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            if let Some(st) = &self.status {
                let ttl = if st.error { 12.0 } else { 5.0 };
                let age = st.at.elapsed().as_secs_f32();
                if age < ttl {
                    let color = if st.error { ERROR } else { ui.visuals().text_color() };
                    ui.add(egui::Label::new(RichText::new(&st.text).color(color)).truncate());
                    ui.ctx().request_repaint_after(Duration::from_secs_f32(ttl - age));
                }
            }
            ui.with_layout(Layout::left_to_right(Align::Center), |ui| {
                if self.raw.is_none() {
                    return;
                }
                let u = self.s.units;
                let t = &self.thermal;
                let mut items = vec![("Max", t.max), ("Min", t.min), ("Mean", t.mean), ("Center", t.at(t.w / 2, t.h / 2))];
                if let Some(c) = cursor {
                    items.push(("Cursor", c));
                }
                for (name, v) in items {
                    if ui.available_width() < 130.0 {
                        break;
                    }
                    ui.label(RichText::new(name).weak());
                    ui.label(RichText::new(u.fmt(v)).monospace());
                    ui.add_space(10.0);
                }
            });
        });
    }

    fn side_panel(&mut self, ui: &mut egui::Ui) {
        egui::ScrollArea::vertical().show(ui, |ui| {
            ui.add_space(6.0);
            let mut changed = false;
            let u = self.s.units;

            section(ui, "Image");
            egui::Grid::new("image").num_columns(2).spacing([10.0, 7.0]).show(ui, |ui| {
                ui.label("Palette");
                egui::ComboBox::from_id_salt("palette").selected_text(self.s.palette.name()).width(130.0).show_ui(ui, |ui| {
                    for p in Palette::ALL {
                        changed |= ui.selectable_value(&mut self.s.palette, p, p.name()).changed();
                    }
                });
                ui.end_row();

                ui.label("Range");
                ui.horizontal(|ui| {
                    changed |= ui.selectable_value(&mut self.s.auto_range, true, "Auto").changed();
                    if ui.selectable_value(&mut self.s.auto_range, false, "Manual").changed() {
                        // Start manual from what is on screen.
                        self.s.manual_lo = self.range.0.floor();
                        self.s.manual_hi = self.range.1.ceil();
                        changed = true;
                    }
                });
                ui.end_row();

                if self.s.auto_range {
                    ui.label("");
                    changed |= ui.checkbox(&mut self.s.clip_outliers, "Ignore outliers").changed();
                    ui.end_row();
                } else {
                    for (name, v) in [("High", &mut self.s.manual_hi), ("Low", &mut self.s.manual_lo)] {
                        ui.label(name);
                        let mut shown = u.conv(*v);
                        if ui.add(egui::DragValue::new(&mut shown).speed(0.1).fixed_decimals(1).suffix(format!(" {}", u.suffix()))).changed() {
                            *v = u.back(shown);
                            changed = true;
                        }
                        ui.end_row();
                    }
                }

                ui.label("Units");
                ui.horizontal(|ui| {
                    for (v, t) in [(Units::C, "°C"), (Units::F, "°F"), (Units::K, "K")] {
                        ui.selectable_value(&mut self.s.units, v, t);
                    }
                });
                ui.end_row();

                ui.label("Rotate");
                ui.horizontal(|ui| {
                    for r in 0..4u8 {
                        changed |= ui.selectable_value(&mut self.s.orient.rot, r, format!("{}°", r as u32 * 90)).changed();
                    }
                });
                ui.end_row();

                ui.label("Flip");
                ui.horizontal(|ui| {
                    changed |= ui.toggle_value(&mut self.s.orient.flip_h, "Horizontal").changed();
                    changed |= ui.toggle_value(&mut self.s.orient.flip_v, "Vertical").changed();
                });
                ui.end_row();

                ui.label("");
                changed |= ui.checkbox(&mut self.s.smooth, "Smooth").changed();
                ui.end_row();
                ui.label("");
                ui.checkbox(&mut self.s.markers, "Hot and cold markers");
                ui.end_row();
            });
            if changed {
                self.dirty = true;
            }

            ui.add_space(14.0);
            section(ui, "Sensor");
            let live = matches!(self.conn, Conn::Live(_));
            let info = self.info.clone().unwrap_or_default();
            let mut writes: Vec<(u8, u8)> = vec![];
            // Drag values send many updates; only the newest one per register needs to reach the sensor.
            let mut latest: Vec<(u8, u8)> = vec![];
            ui.add_enabled_ui(live, |ui| {
                egui::Grid::new("sensor").num_columns(2).spacing([10.0, 7.0]).show(ui, |ui| {
                    ui.label("Emissivity");
                    let mut e = info.get(reg::EMISSIVITY).unwrap_or(95) as f32 / 100.0;
                    if ui.add(egui::DragValue::new(&mut e).range(0.10..=1.00).speed(0.005).fixed_decimals(2)).changed() {
                        latest.push((reg::EMISSIVITY, (e * 100.0).round() as u8));
                    }
                    ui.end_row();

                    ui.label("Offset");
                    let raw = info.get(reg::OFFSET_CORR).unwrap_or(0) as i8;
                    let mut off = raw as f32 * 0.1;
                    let unit = if u == Units::F { "°F" } else { u.suffix() };
                    let scale = if u == Units::F { 1.8 } else { 1.0 };
                    let mut shown = off * scale;
                    if ui.add(egui::DragValue::new(&mut shown).range(-12.8 * scale..=12.7 * scale).speed(0.05).fixed_decimals(1).suffix(format!(" {unit}"))).changed() {
                        off = shown / scale;
                        latest.push((reg::OFFSET_CORR, ((off * 10.0).round().clamp(-128.0, 127.0) as i8) as u8));
                    }
                    ui.end_row();

                    ui.label("Frame rate");
                    let div = info.get(reg::FRAME_RATE).map(|v| (v & 0x7F).max(1)).unwrap_or(1);
                    let name = |d: u8| if d == 1 { "Full".to_string() } else { format!("1/{d}") };
                    egui::ComboBox::from_id_salt("fps").selected_text(name(div)).width(130.0).show_ui(ui, |ui| {
                        for d in [1u8, 2, 3, 4, 5, 6, 8, 10, 15, 20] {
                            if ui.selectable_label(d == div, name(d)).clicked() {
                                writes.push((reg::FRAME_RATE, d));
                            }
                        }
                    });
                    ui.end_row();

                    ui.label("Filter");
                    ui.horizontal(|ui| {
                        for (lvl, t) in [(0u8, "Off"), (1, "Low"), (2, "High")] {
                            if ui.selectable_label(self.s.filter == lvl, t).clicked() {
                                self.s.filter = lvl;
                                if let Some(h) = self.conn.handle() {
                                    h.shared.filter.store(lvl, std::sync::atomic::Ordering::Relaxed);
                                }
                            }
                        }
                    });
                    ui.end_row();

                    ui.label("Gain");
                    let g = info.get(reg::SENXOR_GAIN).unwrap_or(0) & 0x0F;
                    let gname = |g: u8| match g {
                        1 => "Auto",
                        2 => "0.25",
                        3 => "0.5",
                        _ => "1.0",
                    };
                    egui::ComboBox::from_id_salt("gain").selected_text(gname(g)).width(130.0).show_ui(ui, |ui| {
                        for v in [1u8, 0, 3, 2] {
                            if ui.selectable_label(gname(v) == gname(g), gname(v)).clicked() {
                                writes.push((reg::SENXOR_GAIN, v));
                            }
                        }
                    });
                    ui.end_row();
                });
            });
            for (a, v) in writes {
                self.write_reg(a, v);
            }
            for (a, v) in latest {
                self.send(Cmd::WriteLatest(a, v));
                if let Some(info) = &mut self.info {
                    info.regs.insert(a, v);
                }
            }

            ui.add_space(14.0);
            egui::CollapsingHeader::new("Device").default_open(false).show(ui, |ui| {
                egui::Grid::new("info").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                    let mut row = |k: &str, v: String| {
                        ui.label(RichText::new(k).weak());
                        ui.label(v);
                        ui.end_row();
                    };
                    if let Some(i) = &self.info {
                        row("Model", i.model());
                        row("Serial", i.serial().unwrap_or_else(|| "-".into()));
                        row("Firmware", i.firmware().unwrap_or_else(|| "-".into()));
                        row("Port", i.port.clone());
                    }
                    if let Some(h) = self.raw.as_ref().and_then(|f| f.header) {
                        row("Die", self.s.units.fmt(h.die_c));
                        row("Supply", format!("{:.3} V", h.vdd_v));
                        row("Frame", h.counter.to_string());
                    }
                    if let Some(h) = self.conn.handle() {
                        let bad = h.shared.bad_packets.load(std::sync::atomic::Ordering::Relaxed);
                        row("Bad packets", bad.to_string());
                    }
                });
            });

            egui::CollapsingHeader::new("Registers").default_open(false).show(ui, |ui| {
                ui.add_enabled_ui(live, |ui| {
                    egui::Grid::new("regs").num_columns(2).spacing([10.0, 7.0]).show(ui, |ui| {
                        ui.label("Address");
                        ui.add(egui::TextEdit::singleline(&mut self.reg_addr).desired_width(60.0).font(egui::TextStyle::Monospace));
                        ui.end_row();
                        ui.label("Value");
                        ui.add(egui::TextEdit::singleline(&mut self.reg_val).desired_width(60.0).font(egui::TextStyle::Monospace));
                        ui.end_row();
                    });
                    ui.horizontal(|ui| {
                        let addr = u8::from_str_radix(self.reg_addr.trim().trim_start_matches("0x"), 16).ok();
                        let val = u8::from_str_radix(self.reg_val.trim().trim_start_matches("0x"), 16).ok();
                        if ui.add_enabled(addr.is_some(), egui::Button::new("Read")).clicked() {
                            self.send(Cmd::Read(addr.unwrap()));
                        }
                        if ui.add_enabled(addr.is_some() && val.is_some(), egui::Button::new("Write")).clicked() {
                            self.write_reg(addr.unwrap(), val.unwrap());
                        }
                    });
                });
            });

            egui::CollapsingHeader::new("Files").default_open(false).show(ui, |ui| {
                ui.label(RichText::new(self.out_dir.display().to_string()).weak());
                if ui.button("Open folder").clicked() {
                    let _ = std::fs::create_dir_all(&self.out_dir);
                    open_path(&self.out_dir);
                }
                ui.checkbox(&mut self.s.auto_connect, "Connect automatically");
            });
        });
    }

    /// Draws the thermogram and returns the temperature under the cursor.
    fn viewer(&mut self, ui: &mut egui::Ui) -> Option<f32> {
        let avail = ui.available_rect_before_wrap();
        let tex_id = match &self.tex {
            Some(t) if self.raw.is_some() && matches!(self.conn, Conn::Live(_)) => t.id(),
            _ => {
                self.empty_state(ui, avail);
                return None;
            }
        };
        let bar_id = self.colorbar(ui.ctx());
        let t = &self.thermal;
        let bar_w = 64.0;
        let area = avail.shrink(12.0);
        let room = vec2((area.width() - bar_w).max(50.0), area.height().max(50.0));
        let aspect = t.w as f32 / t.h as f32;
        let size = if room.x / room.y > aspect { vec2(room.y * aspect, room.y) } else { vec2(room.x, room.x / aspect) };
        let img = Rect::from_min_size(
            pos2(area.left() + (room.x - size.x) * 0.5, area.top() + (room.y - size.y) * 0.5),
            size,
        );
        let resp = ui.allocate_rect(avail, Sense::hover());
        let painter = ui.painter_at(avail);
        painter.image(tex_id, img, Rect::from_min_max(Pos2::ZERO, pos2(1.0, 1.0)), Color32::WHITE);

        // Colour bar with range labels.
        let bar = Rect::from_min_max(pos2(img.right() + 14.0, img.top()), pos2(img.right() + 28.0, img.bottom()));
        painter.image(bar_id, bar, Rect::from_min_max(Pos2::ZERO, pos2(1.0, 1.0)), Color32::WHITE);
        painter.rect_stroke(bar, CornerRadius::ZERO, Stroke::new(1.0, Color32::from_gray(70)), StrokeKind::Outside);
        let u = self.s.units;
        let font = FontId::monospace(12.0);
        let tc = ui.visuals().text_color();
        painter.text(pos2(bar.right() + 6.0, bar.top()), Align2::LEFT_TOP, format!("{:.1}", u.conv(self.range.1)), font.clone(), tc);
        painter.text(pos2(bar.right() + 6.0, bar.bottom()), Align2::LEFT_BOTTOM, format!("{:.1}", u.conv(self.range.0)), font.clone(), tc);
        painter.text(pos2(bar.right() + 6.0, bar.center().y), Align2::LEFT_CENTER, u.suffix(), font.clone(), ui.visuals().weak_text_color());

        let to_screen = |x: usize, y: usize| {
            pos2(
                img.left() + (x as f32 + 0.5) / t.w as f32 * img.width(),
                img.top() + (y as f32 + 0.5) / t.h as f32 * img.height(),
            )
        };
        let center = to_screen(t.w / 2, t.h / 2);
        cross(&painter, center, 7.0);
        if self.s.markers {
            tag(&painter, to_screen(t.max_at.0, t.max_at.1), &u.fmt(t.max), Color32::from_rgb(255, 80, 60), img);
            tag(&painter, to_screen(t.min_at.0, t.min_at.1), &u.fmt(t.min), Color32::from_rgb(90, 170, 255), img);
        }

        let hover = resp.hover_pos().filter(|p| img.contains(*p))?;
        let x = (((hover.x - img.left()) / img.width()) * t.w as f32) as usize;
        let y = (((hover.y - img.top()) / img.height()) * t.h as f32) as usize;
        let v = t.at(x, y);
        let label = u.fmt(v);
        let galley = painter.layout_no_wrap(label, FontId::monospace(13.0), Color32::WHITE);
        let mut pos = hover + vec2(14.0, 14.0);
        if pos.x + galley.size().x + 8.0 > img.right() {
            pos.x = hover.x - 14.0 - galley.size().x - 8.0;
        }
        if pos.y + galley.size().y + 6.0 > img.bottom() {
            pos.y = hover.y - 14.0 - galley.size().y - 6.0;
        }
        let r = Rect::from_min_size(pos, galley.size() + vec2(8.0, 6.0));
        painter.rect_filled(r, CornerRadius::same(3), Color32::from_black_alpha(190));
        painter.galley(pos + vec2(4.0, 3.0), galley, Color32::WHITE);
        Some(v)
    }

    fn empty_state(&mut self, ui: &mut egui::Ui, avail: Rect) {
        let ctx = ui.ctx().clone();
        let msg = match &self.conn {
            Conn::Connecting(_) => "Connecting",
            Conn::Live(_) => "Waiting for frames",
            Conn::Idle => "No sensor connected",
        };
        let idle = matches!(self.conn, Conn::Idle);
        ui.scope_builder(egui::UiBuilder::new().max_rect(avail), |ui| {
            ui.with_layout(Layout::top_down(Align::Center), |ui| {
                ui.add_space(avail.height() * 0.42);
                ui.label(RichText::new(msg).size(16.0).weak());
                if idle {
                    ui.add_space(8.0);
                    if ui.button("Use simulated sensor").clicked() {
                        self.connect(DEMO_PORT.into(), &ctx);
                    }
                }
            });
        });
    }
}

fn section(ui: &mut egui::Ui, title: &str) {
    ui.label(RichText::new(title).strong());
    ui.add_space(2.0);
}

fn cross(p: &egui::Painter, c: Pos2, r: f32) {
    for (stroke, w) in [(Color32::from_black_alpha(160), 3.0), (Color32::WHITE, 1.2)] {
        p.line_segment([c - vec2(r, 0.0), c + vec2(r, 0.0)], Stroke::new(w, stroke));
        p.line_segment([c - vec2(0.0, r), c + vec2(0.0, r)], Stroke::new(w, stroke));
    }
}

fn tag(p: &egui::Painter, at: Pos2, text: &str, color: Color32, bounds: Rect) {
    p.circle_stroke(at, 5.0, Stroke::new(3.0, Color32::from_black_alpha(160)));
    p.circle_stroke(at, 5.0, Stroke::new(1.5, color));
    let galley = p.layout_no_wrap(text.to_string(), FontId::monospace(12.0), Color32::WHITE);
    let size = galley.size() + vec2(8.0, 4.0);
    let mut pos = at + vec2(9.0, -size.y * 0.5);
    if pos.x + size.x > bounds.right() {
        pos.x = at.x - 9.0 - size.x;
    }
    pos.y = pos.y.clamp(bounds.top(), bounds.bottom() - size.y);
    p.rect_filled(Rect::from_min_size(pos, size), CornerRadius::same(3), Color32::from_black_alpha(170));
    p.galley(pos + vec2(4.0, 2.0), galley, Color32::WHITE);
}

fn open_path(path: &std::path::Path) {
    #[cfg(windows)]
    let cmd = "explorer";
    #[cfg(target_os = "macos")]
    let cmd = "open";
    #[cfg(all(unix, not(target_os = "macos")))]
    let cmd = "xdg-open";
    let _ = std::process::Command::new(cmd).arg(path).spawn();
}

fn spawn_port_scanner(ports: Arc<Mutex<Vec<PortEntry>>>, ctx: egui::Context) {
    std::thread::Builder::new()
        .name("port-scan".into())
        .spawn(move || loop {
            std::thread::sleep(Duration::from_millis(1000));
            let now = device::scan_ports();
            let mut cur = ports.lock().unwrap();
            if *cur != now {
                *cur = now;
                drop(cur);
                ctx.request_repaint();
            }
        })
        .expect("spawn scanner");
}

fn style(ctx: &egui::Context) {
    ctx.set_theme(egui::Theme::Dark);
    ctx.all_styles_mut(|s| {
        let v = &mut s.visuals;
        v.panel_fill = Color32::from_rgb(0x23, 0x23, 0x23);
        v.window_fill = Color32::from_rgb(0x26, 0x26, 0x26);
        v.extreme_bg_color = Color32::from_rgb(0x18, 0x18, 0x18);
        v.selection.bg_fill = ACCENT.linear_multiply(0.55);
        v.selection.stroke = Stroke::new(1.0, ACCENT);
        v.window_corner_radius = CornerRadius::same(3);
        v.menu_corner_radius = CornerRadius::same(3);
        for w in [
            &mut v.widgets.noninteractive,
            &mut v.widgets.inactive,
            &mut v.widgets.hovered,
            &mut v.widgets.active,
            &mut v.widgets.open,
        ] {
            w.corner_radius = CornerRadius::same(3);
        }
        s.spacing.button_padding = vec2(10.0, 4.0);
        s.spacing.item_spacing = vec2(8.0, 6.0);
        s.spacing.interact_size.y = 24.0;
    });
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        self.handle_events(&ctx);
        self.pull_frame();
        self.rebuild_image(&ctx);
        self.shortcuts(&ctx);

        let bar_frame = egui::Frame::new().fill(Color32::from_rgb(0x1e, 0x1e, 0x1e)).inner_margin(egui::Margin::symmetric(10, 6));
        egui::Panel::top("top").frame(bar_frame).exact_size(40.0).show(ui, |ui| self.top_bar(ui));

        // Cursor value is only known after the viewer draws, so the status bar reads last frame's value.
        let cursor = ctx.data(|d| d.get_temp::<Option<f32>>(egui::Id::new("cursor_temp"))).flatten();
        egui::Panel::bottom("bottom").frame(bar_frame).exact_size(30.0).show(ui, |ui| self.bottom_bar(ui, cursor));

        if self.s.show_panel {
            egui::Panel::right("side")
                .frame(egui::Frame::new().fill(Color32::from_rgb(0x23, 0x23, 0x23)).inner_margin(egui::Margin::symmetric(12, 8)))
                .resizable(false)
                .exact_size(270.0)
                .show(ui, |ui| self.side_panel(ui));
        }

        let cursor_now = egui::CentralPanel::no_frame()
            .frame(egui::Frame::new().fill(Color32::from_rgb(0x16, 0x16, 0x16)))
            .show(ui, |ui| self.viewer(ui))
            .inner;
        if cursor_now != cursor {
            ctx.data_mut(|d| d.insert_temp(egui::Id::new("cursor_temp"), cursor_now));
            ctx.request_repaint();
        }
    }

    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        eframe::set_value(storage, eframe::APP_KEY, &self.s);
    }

    fn on_exit(&mut self, _gl: Option<&eframe::glow::Context>) {
        self.send(Cmd::Record(None));
        // Stop the stream before the process ends.
        let old = std::mem::replace(&mut self.conn, Conn::Idle);
        drop(old);
    }
}

