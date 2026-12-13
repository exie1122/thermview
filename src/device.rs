//! Device connection: one worker thread per open sensor. The worker owns the port,
//! parses the byte stream, answers the UI through channels and publishes only the
//! newest frame, so a slow UI never backs up the serial link.

use std::collections::{BTreeMap, VecDeque};
use std::fs::File;
use std::io::{self, BufWriter, Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU8, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, Sender, TryRecvError, unbounded};

use crate::demo::DemoLink;
use crate::protocol::{self as proto, FrameHeader, Packet, Parser, reg};

pub const SENXOR_VID: u16 = 0x0416;
pub const SENXOR_PIDS: &[(u16, &str)] = &[(0xB002, "EVK"), (0xB020, "XPRO"), (0x9393, "XCAM")];
pub const DEMO_PORT: &str = "demo";
/// Port of the EVK-protocol TCP server in Meridian's ESP32 bridge firmware.
pub const TCP_PORT: u16 = 3333;
/// Address of a Waveshare thermal module in access-point mode.
pub const DEFAULT_NET_ADDR: &str = "192.168.4.1:3333";

/// `host:port` targets are network cameras, everything else is a serial port.
pub fn is_network(target: &str) -> bool {
    target.rsplit_once(':').is_some_and(|(h, p)| !h.is_empty() && p.parse::<u16>().is_ok())
}

/// Turns user input like `192.168.4.1` into `192.168.4.1:3333`.
pub fn normalize_address(input: &str) -> Option<String> {
    let a = input.trim().trim_start_matches("tcp://").trim_end_matches('/');
    if a.is_empty() || a.contains(char::is_whitespace) {
        return None;
    }
    let full = if is_network(a) { a.to_string() } else { format!("{a}:{TCP_PORT}") };
    is_network(&full).then_some(full)
}

#[derive(Clone, Debug, PartialEq)]
pub struct PortEntry {
    pub name: String,
    pub desc: String,
    pub senxor: bool,
}

/// macOS lists each USB serial device twice: `/dev/cu.*` (callout) and `/dev/tty.*` (dial-in).
/// Only the callout node is for opening a connection, so the dial-in one is left out.
fn is_dialin_node(port: &str) -> bool {
    port.starts_with("/dev/tty.")
}

/// USB serial ports, SenXor devices first.
pub fn scan_ports() -> Vec<PortEntry> {
    let mut out: Vec<PortEntry> = serialport::available_ports()
        .unwrap_or_default()
        .into_iter()
        .filter_map(|p| match p.port_type {
            serialport::SerialPortType::UsbPort(u) if !is_dialin_node(&p.port_name) => {
                let kind = SENXOR_PIDS.iter().find(|x| u.vid == SENXOR_VID && x.0 == u.pid);
                Some(PortEntry {
                    desc: match kind {
                        Some((_, k)) => format!("SenXor {k}"),
                        None => u.product.unwrap_or_else(|| "USB serial".into()),
                    },
                    senxor: kind.is_some(),
                    name: p.port_name,
                })
            }
            _ => None,
        })
        .collect();
    out.sort_by(|a, b| b.senxor.cmp(&a.senxor).then_with(|| a.name.cmp(&b.name)));
    out
}

/// A frame as delivered to the UI.
#[derive(Clone)]
pub struct Frame {
    pub width: usize,
    pub height: usize,
    pub dk: Vec<u16>,
    /// `dk` after Thermview's denoiser, when it is on.
    pub den: Option<Vec<f32>>,
    pub header: Option<FrameHeader>,
}

#[derive(Clone, Debug, Default)]
pub struct DeviceInfo {
    pub port: String,
    pub regs: BTreeMap<u8, u8>,
}

impl DeviceInfo {
    pub fn get(&self, addr: u8) -> Option<u8> {
        self.regs.get(&addr).copied()
    }

    pub fn model(&self) -> String {
        let module = self.get(reg::MODULE_TYPE).and_then(|m| {
            Some(match m {
                0 => "MI0505-M240",
                19 => "MI0802-M5S",
                20 => "MI0802-M6S",
                21 => "MI0802-M7G",
                22 => "MI0802-50",
                24 => "MI0802-M230",
                28 => "MI1602-M5S",
                29 | 41 => "MI1602-M6C",
                40 => "MI1602-M5SA",
                42 => "MI1602-Z6C",
                43 => "MI1602-M5SB",
                50 => "MI0502-M6S",
                51 => "MI0502-T6S",
                52 => "MI0502-M7C",
                53 => "MI0502-M5S",
                54 => "MI0802-M7C",
                55 => "MI0802-M5SC",
                56 => "MI0802-M6SC",
                255 => "MI0801",
                _ => return None,
            })
        });
        if let Some(m) = module {
            return m.to_string();
        }
        match self.get(reg::SENXOR_TYPE) {
            Some(0 | 1) => "MI0801".into(),
            Some(4 | 5 | 8) => "MI0802".into(),
            Some(6) => "MI1602".into(),
            Some(9) => "MI0502".into(),
            Some(t) => format!("SenXor type {t}"),
            None => "SenXor".into(),
        }
    }

    pub fn firmware(&self) -> Option<String> {
        let a = self.get(reg::FW_VERSION_1)?;
        let b = self.get(reg::FW_VERSION_2)?;
        Some(format!("{}.{}.{}", a >> 4, a & 0x0F, b))
    }

    /// Firmware 4.4.8 added the STARK and min/max stabilisation filters.
    pub fn modern_fw(&self) -> bool {
        match (self.get(reg::FW_VERSION_1), self.get(reg::FW_VERSION_2)) {
            (Some(a), Some(b)) => (a >> 4, a & 0x0F, b) >= (4, 4, 8),
            _ => false,
        }
    }

    pub fn serial(&self) -> Option<String> {
        let mut s = String::new();
        for a in reg::SENXOR_ID {
            s.push_str(&format!("{:02X}", self.get(a)?));
        }
        Some(s)
    }
}

pub enum Cmd {
    Write(u8, u8),
    /// Like `Write`, but drops any queued write to the same register first.
    WriteLatest(u8, u8),
    Read(u8),
    Record(Option<PathBuf>),
    Close,
}

#[derive(Debug)]
pub enum Event {
    Connected(DeviceInfo),
    Failed(String),
    Lost(String),
    RegRead(u8, u8),
    RegWritten(u8, u8),
    Timeout(String),
    NoModule,
    RecordingStarted(PathBuf),
    RecordingStopped(PathBuf, u64),
    RecordingError(String),
}

#[derive(Default)]
pub struct Shared {
    pub latest: Mutex<Option<Frame>>,
    /// Denoiser strength set by the UI: 0 off, 1 low, 2 high.
    pub filter: AtomicU8,
    fps_bits: AtomicU32,
    pub frames: AtomicU64,
    pub bad_packets: AtomicU64,
}

impl Shared {
    pub fn fps(&self) -> f32 {
        f32::from_bits(self.fps_bits.load(Ordering::Relaxed))
    }
}

pub struct DeviceHandle {
    tx: Sender<Cmd>,
    pub events: Receiver<Event>,
    pub shared: Arc<Shared>,
    join: Option<thread::JoinHandle<()>>,
}

impl DeviceHandle {
    pub fn open(port: &str, ctx: egui::Context) -> Self {
        let (tx, cmd_rx) = unbounded();
        let (ev_tx, events) = unbounded();
        let shared = Arc::new(Shared::default());
        let s2 = shared.clone();
        let port_name = port.to_string();
        let join = thread::Builder::new()
            .name(format!("senxor-{port}"))
            .spawn(move || {
                let link: io::Result<Box<dyn Link>> = if port_name == DEMO_PORT {
                    Ok(Box::new(DemoLink::new()))
                } else if is_network(&port_name) {
                    open_tcp(&port_name)
                } else {
                    open_serial(&port_name)
                };
                match link {
                    Ok(link) => Worker::new(link, port_name, cmd_rx, ev_tx, s2, ctx).run(),
                    Err(e) => {
                        let _ = ev_tx.send(Event::Failed(port_error(&e)));
                        ctx.request_repaint();
                    }
                }
            })
            .expect("spawn worker");
        Self { tx, events, shared, join: Some(join) }
    }

    pub fn send(&self, cmd: Cmd) {
        let _ = self.tx.send(cmd);
    }
}

impl Drop for DeviceHandle {
    fn drop(&mut self) {
        let _ = self.tx.send(Cmd::Close);
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}

fn port_error(e: &io::Error) -> String {
    use io::ErrorKind as K;
    match e.kind() {
        K::PermissionDenied => "Port is in use by another program".into(),
        K::NotFound => "Port not found".into(),
        K::TimedOut | K::HostUnreachable | K::NetworkUnreachable | K::AddrNotAvailable => {
            "No camera at this address".into()
        }
        K::ConnectionRefused => "The camera refused the connection".into(),
        K::ConnectionReset | K::ConnectionAborted | K::UnexpectedEof | K::BrokenPipe => {
            "The camera closed the connection".into()
        }
        _ => e.to_string(),
    }
}

/// Byte transport: a serial port or the built-in simulator.
pub trait Link: Send {
    /// Returns 0 on timeout.
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize>;
    fn write(&mut self, data: &[u8]) -> io::Result<()>;
}

struct SerialLink(Box<dyn serialport::SerialPort>);

impl Link for SerialLink {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        match io::Read::read(&mut self.0, buf) {
            Ok(n) => Ok(n),
            Err(e) if e.kind() == io::ErrorKind::TimedOut => Ok(0),
            Err(e) => Err(e),
        }
    }

    fn write(&mut self, data: &[u8]) -> io::Result<()> {
        io::Write::write_all(&mut self.0, data)
    }
}

struct TcpLink(TcpStream);

impl Link for TcpLink {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        match self.0.read(buf) {
            Ok(0) => Err(io::ErrorKind::UnexpectedEof.into()),
            Ok(n) => Ok(n),
            Err(e) if matches!(e.kind(), io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut) => Ok(0),
            Err(e) => Err(e),
        }
    }

    fn write(&mut self, data: &[u8]) -> io::Result<()> {
        self.0.write_all(data)
    }
}

fn open_tcp(addr: &str) -> io::Result<Box<dyn Link>> {
    let mut last = io::Error::from(io::ErrorKind::AddrNotAvailable);
    for sa in addr.to_socket_addrs()? {
        match TcpStream::connect_timeout(&sa, Duration::from_millis(2500)) {
            Ok(s) => {
                // The firmware reads one command per socket read: send each at once.
                s.set_nodelay(true)?;
                s.set_read_timeout(Some(Duration::from_millis(15)))?;
                return Ok(Box::new(TcpLink(s)));
            }
            Err(e) => last = e,
        }
    }
    Err(last)
}

fn open_serial(name: &str) -> io::Result<Box<dyn Link>> {
    let port = serialport::new(name, 115_200)
        .data_bits(serialport::DataBits::Eight)
        .parity(serialport::Parity::None)
        .stop_bits(serialport::StopBits::One)
        .flow_control(serialport::FlowControl::None)
        // Reads return as soon as any data is in, this only bounds the idle wait.
        .timeout(Duration::from_millis(15))
        .open()?;
    Ok(Box::new(SerialLink(port)))
}

enum Pending {
    Write(u8, u8),
    Read(u8),
}

struct Recorder {
    path: PathBuf,
    out: BufWriter<File>,
    started: Instant,
    frames: u64,
    dims: (usize, usize),
}

impl Recorder {
    const MAGIC: &'static [u8; 8] = b"TVRAW001";

    fn create(path: PathBuf) -> io::Result<Self> {
        let out = BufWriter::with_capacity(1 << 20, File::create(&path)?);
        Ok(Self { path, out, started: Instant::now(), frames: 0, dims: (0, 0) })
    }

    fn write(&mut self, f: &Frame) -> io::Result<()> {
        if self.frames == 0 {
            self.dims = (f.width, f.height);
            self.out.write_all(Self::MAGIC)?;
            self.out.write_all(&(f.width as u16).to_le_bytes())?;
            self.out.write_all(&(f.height as u16).to_le_bytes())?;
            self.out.write_all(&[0u8; 4])?;
        } else if self.dims != (f.width, f.height) {
            return Err(io::Error::other("frame size changed"));
        }
        let t = self.started.elapsed().as_micros() as u64;
        self.out.write_all(&t.to_le_bytes())?;
        self.out.write_all(&f.header.map_or(0, |h| h.counter).to_le_bytes())?;
        self.out.write_all(&[0u8; 2])?;
        let mut bytes = Vec::with_capacity(f.dk.len() * 2);
        for v in &f.dk {
            bytes.extend_from_slice(&v.to_le_bytes());
        }
        self.out.write_all(&bytes)?;
        self.frames += 1;
        Ok(())
    }
}

struct Worker {
    link: Box<dyn Link>,
    port: String,
    parser: Parser,
    buf: Vec<u8>,
    cmds: Receiver<Cmd>,
    events: Sender<Event>,
    shared: Arc<Shared>,
    ctx: egui::Context,
    queue: VecDeque<Pending>,
    in_flight: Option<(Pending, Instant)>,
    recorder: Option<Recorder>,
    den: crate::denoise::Denoiser,
    seq: u64,
    last_frame: Option<Instant>,
    dt_avg: f32,
    no_module_sent: bool,
    restarted_at: Option<Instant>,
    last_rx: Instant,
}

const ACK_TIMEOUT: Duration = Duration::from_millis(600);

impl Worker {
    fn new(
        link: Box<dyn Link>,
        port: String,
        cmds: Receiver<Cmd>,
        events: Sender<Event>,
        shared: Arc<Shared>,
        ctx: egui::Context,
    ) -> Self {
        Self {
            link,
            port,
            parser: Parser::new(),
            buf: vec![0u8; 1 << 16],
            cmds,
            events,
            shared,
            ctx,
            queue: VecDeque::new(),
            in_flight: None,
            recorder: None,
            den: crate::denoise::Denoiser::default(),
            seq: 0,
            last_frame: None,
            dt_avg: 0.0,
            no_module_sent: false,
            restarted_at: None,
            last_rx: Instant::now(),
        }
    }

    fn emit(&self, e: Event) {
        let _ = self.events.send(e);
        self.ctx.request_repaint();
    }

    /// Send a command and wait for its reply, dropping anything else that arrives.
    fn transact(&mut self, bytes: &[u8], want: &[u8; 4], timeout: Duration) -> io::Result<Option<Packet>> {
        self.link.write(bytes)?;
        let deadline = Instant::now() + timeout;
        while Instant::now() < deadline {
            let n = self.link.read(&mut self.buf)?;
            if n > 0 {
                self.parser.push(&self.buf[..n]);
            }
            while let Some(p) = self.parser.next_packet() {
                if p.is(want) {
                    return Ok(Some(p));
                }
            }
        }
        Ok(None)
    }

    fn handshake(&mut self) -> io::Result<Result<DeviceInfo, String>> {
        // The sensor may still be streaming from a previous session: stop it first.
        let mut acked = false;
        for _ in 0..3 {
            if self.transact(&proto::cmd_wreg(reg::FRAME_MODE, proto::STREAM_STOP), b"WREG", Duration::from_millis(400))?.is_some() {
                acked = true;
                break;
            }
        }
        if !acked {
            return Ok(Err("No reply. Is this a SenXor port?".into()));
        }

        let mut list = vec![
            reg::SENXOR_TYPE,
            reg::MODULE_TYPE,
            reg::FW_VERSION_1,
            reg::FW_VERSION_2,
            reg::FRAME_RATE,
            reg::SENXOR_GAIN,
            reg::EMISSIVITY,
            reg::OFFSET_CORR,
            reg::FILTER_CONTROL,
        ];
        list.extend(reg::SENXOR_ID);

        // One round trip for everything. Fall back to single reads on old firmware.
        let mut regs = BTreeMap::new();
        match self.transact(&proto::cmd_rrse(&list), b"RRSE", Duration::from_millis(500))? {
            Some(p) => regs.extend(proto::decode_rrse(&p.data).unwrap_or_default()),
            None => {
                for &a in &list {
                    if let Some(p) = self.transact(&proto::cmd_rreg(a), b"RREG", Duration::from_millis(300))? {
                        if let Some(v) = proto::decode_rreg(&p.data) {
                            regs.insert(a, v);
                        }
                    }
                }
            }
        }

        let mut info = DeviceInfo { port: self.port.clone(), regs };
        // Read singly: the Waveshare ESP32 firmware reports 2.8.0 and answers FF for these in RRSE,
        // yet has both filters and reads them back through RREG.
        for a in [reg::STARK_CTRL, reg::MMS_CTRL] {
            if let Some(p) = self.transact(&proto::cmd_rreg(a), b"RREG", Duration::from_millis(300))? {
                if let Some(v) = proto::decode_rreg(&p.data) {
                    info.regs.insert(a, v);
                }
            }
        }

        // Thermview denoises on the PC. The module's own filters cost about 17 ms of delay per frame
        // and average over time regardless of motion, which leaves trails.
        let mut off = vec![(reg::FILTER_CONTROL, 0)];
        for a in [reg::STARK_CTRL, reg::MMS_CTRL] {
            if info.modern_fw() || info.get(a).is_some_and(|v| v != 0xFF) {
                off.push((a, 0));
            }
        }
        for (a, v) in off {
            if self.transact(&proto::cmd_wreg(a, v), b"WREG", Duration::from_millis(400))?.is_some() {
                info.regs.insert(a, v);
            }
        }

        self.transact(&proto::cmd_wreg(reg::FRAME_MODE, proto::STREAM_START), b"WREG", Duration::from_millis(400))?;
        Ok(Ok(info))
    }

    fn run(mut self) {
        match self.handshake() {
            Ok(Ok(info)) => self.emit(Event::Connected(info)),
            Ok(Err(msg)) => return self.emit(Event::Failed(msg)),
            Err(e) => return self.emit(Event::Failed(port_error(&e))),
        }
        let start = Instant::now();
        loop {
            loop {
                match self.cmds.try_recv() {
                    Ok(Cmd::Close) | Err(TryRecvError::Disconnected) => return self.shutdown(),
                    Ok(cmd) => self.on_cmd(cmd),
                    Err(TryRecvError::Empty) => break,
                }
            }
            if let Err(e) = self.pump_queue() {
                return self.lost(e);
            }
            match self.link.read(&mut self.buf) {
                Ok(0) => {
                    // Wi-Fi can vanish without a TCP reset; the stall kick below always gets a reply.
                    if self.last_rx.elapsed() > Duration::from_secs(10) {
                        return self.lost(io::Error::other("No data from the camera"));
                    }
                }
                Ok(n) => {
                    self.last_rx = Instant::now();
                    self.parser.push(&self.buf[..n]);
                    while let Some(p) = self.parser.next_packet() {
                        self.on_packet(p);
                    }
                }
                Err(e) => return self.lost(e),
            }
            self.shared.bad_packets.store(self.parser.bad_packets, Ordering::Relaxed);
            if let Some((p, t)) = &self.in_flight {
                if t.elapsed() > ACK_TIMEOUT {
                    let what = match p {
                        Pending::Write(a, _) => format!("write to 0x{a:02X}"),
                        Pending::Read(a) => format!("read of 0x{a:02X}"),
                    };
                    self.in_flight = None;
                    self.emit(Event::Timeout(what));
                }
            }
            // Stream stalled (e.g. sensor reset by a glitch): kick it once every few seconds.
            let since = self.last_frame.map_or(start.elapsed(), |t| t.elapsed());
            if since > Duration::from_secs(3) && self.restarted_at.is_none_or(|t| t.elapsed() > Duration::from_secs(3)) {
                self.restarted_at = Some(Instant::now());
                self.queue.push_back(Pending::Write(reg::FRAME_MODE, proto::STREAM_START));
            }
        }
    }

    fn on_cmd(&mut self, cmd: Cmd) {
        match cmd {
            Cmd::Write(a, v) => self.queue.push_back(Pending::Write(a, v)),
            Cmd::WriteLatest(a, v) => {
                self.queue.retain(|p| !matches!(p, Pending::Write(b, _) if *b == a));
                self.queue.push_back(Pending::Write(a, v));
            }
            Cmd::Read(a) => self.queue.push_back(Pending::Read(a)),
            Cmd::Record(Some(path)) => {
                self.stop_recording();
                match Recorder::create(path.clone()) {
                    Ok(r) => {
                        self.recorder = Some(r);
                        self.emit(Event::RecordingStarted(path));
                    }
                    Err(e) => self.emit(Event::RecordingError(e.to_string())),
                }
            }
            Cmd::Record(None) => self.stop_recording(),
            Cmd::Close => {}
        }
    }

    fn stop_recording(&mut self) {
        if let Some(mut r) = self.recorder.take() {
            let _ = r.out.flush();
            self.emit(Event::RecordingStopped(r.path, r.frames));
        }
    }

    /// One command in flight at a time: the MCU's input buffer is small.
    fn pump_queue(&mut self) -> io::Result<()> {
        if self.in_flight.is_some() {
            return Ok(());
        }
        if let Some(p) = self.queue.pop_front() {
            let bytes = match p {
                Pending::Write(a, v) => proto::cmd_wreg(a, v),
                Pending::Read(a) => proto::cmd_rreg(a),
            };
            self.link.write(&bytes)?;
            self.in_flight = Some((p, Instant::now()));
        }
        Ok(())
    }

    fn on_packet(&mut self, p: Packet) {
        match &p.cmd {
            b"GFRA" => {
                let Some(raw) = proto::decode_gfra(&p.data) else { return };
                self.seq += 1;
                let now = Instant::now();
                if let Some(t) = self.last_frame {
                    let dt = (now - t).as_secs_f32();
                    self.dt_avg = if self.dt_avg == 0.0 || dt > 2.0 { dt } else { self.dt_avg * 0.9 + dt * 0.1 };
                    self.shared.fps_bits.store((1.0 / self.dt_avg.max(1e-3)).to_bits(), Ordering::Relaxed);
                }
                self.last_frame = Some(now);
                let mut frame = Frame { width: raw.width, height: raw.height, dk: raw.dk, den: None, header: raw.header };
                let level = self.shared.filter.load(Ordering::Relaxed);
                frame.den = self.den.process(&frame.dk, frame.width, frame.height, level);
                // Recordings keep the raw frames, so they can be filtered again later.
                if let Some(r) = &mut self.recorder {
                    if let Err(e) = r.write(&frame) {
                        self.recorder = None;
                        self.emit(Event::RecordingError(e.to_string()));
                    }
                }
                self.shared.frames.store(self.seq, Ordering::Relaxed);
                *self.shared.latest.lock().unwrap() = Some(frame);
                // A zero-delay request makes egui paint twice; a tiny delay paints once, immediately.
                self.ctx.request_repaint_after(Duration::from_millis(1));
            }
            b"RREG" => {
                if let Some((Pending::Read(a), _)) = self.in_flight {
                    self.in_flight = None;
                    if let Some(v) = proto::decode_rreg(&p.data) {
                        self.emit(Event::RegRead(a, v));
                    }
                }
            }
            b"WREG" | b"WRGE" => {
                if let Some((Pending::Write(a, v), _)) = self.in_flight {
                    self.in_flight = None;
                    self.emit(Event::RegWritten(a, v));
                }
            }
            b"SERR" => {
                if !self.no_module_sent {
                    self.no_module_sent = true;
                    self.emit(Event::NoModule);
                }
            }
            _ => {}
        }
    }

    fn lost(mut self, e: io::Error) {
        self.stop_recording();
        self.emit(Event::Lost(port_error(&e)));
    }

    fn shutdown(mut self) {
        self.stop_recording();
        // Leave the sensor idle so the next session starts clean.
        let _ = self.transact(&proto::cmd_wreg(reg::FRAME_MODE, proto::STREAM_STOP), b"WREG", Duration::from_millis(150));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wait<T>(rx: &Receiver<Event>, secs: f32, mut f: impl FnMut(Event) -> Option<T>) -> T {
        let deadline = Instant::now() + Duration::from_secs_f32(secs);
        loop {
            let left = deadline.saturating_duration_since(Instant::now());
            let ev = rx.recv_timeout(left).expect("timed out waiting for event");
            if let Some(v) = f(ev) {
                return v;
            }
        }
    }

    #[test]
    fn demo_session_end_to_end() {
        let t0 = Instant::now();
        let h = DeviceHandle::open(DEMO_PORT, egui::Context::default());
        let info = wait(&h.events, 2.0, |e| if let Event::Connected(i) = e { Some(i) } else { None });
        let connect_ms = t0.elapsed().as_millis();
        assert_eq!(info.model(), "MI0802-M5S");
        assert_eq!(info.firmware().as_deref(), Some("4.5.12"));
        assert_eq!(info.serial().as_deref(), Some("241801004217"));
        assert!(connect_ms < 300, "connect took {connect_ms} ms");

        std::thread::sleep(Duration::from_millis(1200));
        let fps = h.shared.fps();
        assert!((22.0..29.0).contains(&fps), "fps {fps}");
        let f = h.shared.latest.lock().unwrap().take().expect("frame");
        assert_eq!((f.width, f.height, f.dk.len()), (80, 62, 4960));

        h.send(Cmd::Write(reg::FRAME_RATE, 2));
        wait(&h.events, 1.0, |e| matches!(e, Event::RegWritten(0xB4, 2)).then_some(()));
        std::thread::sleep(Duration::from_millis(1500));
        let fps = h.shared.fps();
        assert!((10.0..15.0).contains(&fps), "fps after divider {fps}");

        // A burst of drag updates collapses to the last value.
        for v in 50..=90u8 {
            h.send(Cmd::WriteLatest(reg::EMISSIVITY, v));
        }
        h.send(Cmd::Read(reg::EMISSIVITY));
        wait(&h.events, 1.0, |e| matches!(e, Event::RegRead(0xCA, 90)).then_some(()));
        h.send(Cmd::Write(reg::EMISSIVITY, 95));
        h.send(Cmd::Read(reg::EMISSIVITY));
        wait(&h.events, 1.0, |e| matches!(e, Event::RegRead(0xCA, 95)).then_some(()));

        let path = std::env::temp_dir().join("thermview_test.tvraw");
        h.send(Cmd::Record(Some(path.clone())));
        std::thread::sleep(Duration::from_millis(600));
        h.send(Cmd::Record(None));
        let n = wait(&h.events, 1.0, |e| if let Event::RecordingStopped(_, n) = e { Some(n) } else { None });
        let len = std::fs::metadata(&path).unwrap().len();
        assert!(n >= 4, "recorded {n}");
        assert_eq!(len, 16 + n * (12 + 4960 * 2));
        let _ = std::fs::remove_file(path);
        assert_eq!(h.shared.bad_packets.load(Ordering::Relaxed), 0);
        println!("connect {connect_ms} ms");
    }

    /// Serves a simulated ESP32 module (with its firmware quirks) on a local TCP port.
    fn fake_esp32_server() -> String {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap().to_string();
        thread::spawn(move || {
            let (mut sock, _) = listener.accept().unwrap();
            sock.set_read_timeout(Some(Duration::from_millis(1))).unwrap();
            let mut dev = DemoLink::esp32();
            let mut buf = vec![0u8; 1 << 16];
            loop {
                match sock.read(&mut buf) {
                    Ok(0) => return,
                    Ok(n) => dev.write(&buf[..n]).unwrap(),
                    Err(e) if matches!(e.kind(), io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut) => {}
                    Err(_) => return,
                }
                let n = dev.read(&mut buf).unwrap();
                if n > 0 && sock.write_all(&buf[..n]).is_err() {
                    return;
                }
            }
        });
        addr
    }

    #[test]
    fn esp32_module_over_tcp() {
        let addr = fake_esp32_server();
        assert!(is_network(&addr));
        let h = DeviceHandle::open(&addr, egui::Context::default());
        let info = wait(&h.events, 3.0, |e| match e {
            Event::Connected(i) => Some(i),
            Event::Failed(m) => panic!("failed: {m}"),
            _ => None,
        });
        assert_eq!(info.port, addr);
        assert_eq!(info.model(), "MI0802-M5S");
        std::thread::sleep(Duration::from_millis(1000));
        let fps = h.shared.fps();
        assert!((20.0..30.0).contains(&fps), "fps {fps}");
        assert!(h.shared.latest.lock().unwrap().is_some());
        h.send(Cmd::Write(reg::EMISSIVITY, 90));
        h.send(Cmd::Read(reg::EMISSIVITY));
        wait(&h.events, 1.0, |e| matches!(e, Event::RegRead(0xCA, 90)).then_some(()));
        assert_eq!(h.shared.bad_packets.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn unreachable_address_fails_fast() {
        // Nothing listens on port 9 locally: refused straight away.
        let h = DeviceHandle::open("127.0.0.1:9", egui::Context::default());
        let msg = wait(&h.events, 3.0, |e| if let Event::Failed(m) = e { Some(m) } else { None });
        assert_eq!(msg, "The camera refused the connection");
    }

    /// Run against real hardware: `THERMVIEW_PORT=COM7 cargo test --release real_camera -- --ignored --nocapture`.
    /// Register changes are restored at the end.
    #[test]
    #[ignore = "needs a connected camera"]
    fn real_camera() {
        let port = std::env::var("THERMVIEW_PORT").expect("set THERMVIEW_PORT");
        let t0 = Instant::now();
        let h = DeviceHandle::open(&port, egui::Context::default());
        let info = wait(&h.events, 5.0, |e| match e {
            Event::Connected(i) => Some(i),
            Event::Failed(m) => panic!("failed: {m}"),
            _ => None,
        });
        println!("connected in {} ms", t0.elapsed().as_millis());
        println!(
            "model {} fw {:?} serial {:?} regs {:02X?}",
            info.model(),
            info.firmware(),
            info.serial(),
            info.regs
        );
        let measure = |label: &str| {
            let n0 = h.shared.frames.load(Ordering::Relaxed);
            let t = Instant::now();
            std::thread::sleep(Duration::from_secs(4));
            let n = h.shared.frames.load(Ordering::Relaxed) - n0;
            let fps = n as f32 / t.elapsed().as_secs_f32();
            println!("{label}: {fps:.2} fps measured, {:.2} fps smoothed", h.shared.fps());
            fps
        };
        std::thread::sleep(Duration::from_millis(500));
        let fps_default = measure("default divider");
        let f = h.shared.latest.lock().unwrap().take().expect("frame");
        assert_eq!(info.get(reg::FILTER_CONTROL), Some(0), "module temporal filter left on");
        for a in [reg::STARK_CTRL, reg::MMS_CTRL] {
            assert!(matches!(info.get(a), None | Some(0) | Some(0xFF)), "module filter 0x{a:02X} left on");
        }
        let c: Vec<f32> = f.dk.iter().map(|&v| v as f32 / 10.0 - 273.15).collect();
        let (lo, hi) = c.iter().fold((f32::MAX, f32::MIN), |(a, b), &v| (a.min(v), b.max(v)));
        println!("frame {}x{} {lo:.1}..{hi:.1} C header {:?}", f.width, f.height, f.header.map(|h| (h.counter, h.vdd_v, h.die_c)));

        let div = info.get(reg::FRAME_RATE).unwrap_or(1);
        let t = Instant::now();
        h.send(Cmd::Write(reg::FRAME_RATE, 1));
        wait(&h.events, 2.0, |e| matches!(e, Event::RegWritten(0xB4, 1)).then_some(()));
        println!("register write acked in {} ms", t.elapsed().as_millis());
        let fps_full = measure("full rate");
        h.send(Cmd::Write(reg::FRAME_RATE, 2));
        wait(&h.events, 2.0, |e| matches!(e, Event::RegWritten(0xB4, 2)).then_some(()));
        let fps_half = measure("divider 2");

        let emis = info.get(reg::EMISSIVITY).unwrap_or(95);
        h.send(Cmd::Write(reg::EMISSIVITY, 90));
        h.send(Cmd::Read(reg::EMISSIVITY));
        wait(&h.events, 2.0, |e| matches!(e, Event::RegRead(0xCA, 90)).then_some(()));
        h.send(Cmd::Write(reg::EMISSIVITY, emis));
        h.send(Cmd::Write(reg::FRAME_RATE, div));
        wait(&h.events, 2.0, |e| matches!(e, Event::RegWritten(0xB4, _)).then_some(()));
        let bad = h.shared.bad_packets.load(Ordering::Relaxed);
        println!("bad packets {bad}, restored B4={div:02X} CA={emis:02X}, default {fps_default:.1} fps");
        assert_eq!(bad, 0);
        assert!(fps_full > fps_half * 1.5, "divider had no effect");
    }

    #[test]
    fn address_parsing() {
        assert_eq!(normalize_address(" 192.168.4.1 ").as_deref(), Some("192.168.4.1:3333"));
        assert_eq!(normalize_address("10.0.0.5:4000").as_deref(), Some("10.0.0.5:4000"));
        assert_eq!(normalize_address("tcp://cam.local").as_deref(), Some("cam.local:3333"));
        assert_eq!(normalize_address(""), None);
        assert!(!is_network("COM3") && !is_network(DEMO_PORT) && !is_network("/dev/ttyACM0"));
    }

    #[test]
    fn macos_dialin_nodes_hidden() {
        assert!(is_dialin_node("/dev/tty.usbmodem1234561"));
        assert!(!is_dialin_node("/dev/cu.usbmodem1234561"));
        assert!(!is_dialin_node("/dev/ttyACM0") && !is_dialin_node("/dev/ttyUSB0") && !is_dialin_node("COM3"));
    }
}
