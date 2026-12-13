//! Simulated SenXor that speaks the real wire protocol, so the full parse path
//! can be exercised without hardware.

use std::io;
use std::time::{Duration, Instant};

use crate::device::Link;
use crate::protocol::{self as proto, FrameHeader, Parser, reg};

const W: usize = 80;
const H: usize = 62;
const MAX_FPS: f32 = 25.5;

pub struct DemoLink {
    parser: Parser,
    out: Vec<u8>,
    pos: usize,
    regs: [u8; 256],
    next_frame: Instant,
    t0: Instant,
    counter: u16,
    rng: u32,
    /// Mimic the ESP32 bridge firmware: wrong frame checksums, NUL after replies.
    esp32: bool,
}

impl DemoLink {
    pub fn new() -> Self {
        let mut regs = [0u8; 256];
        regs[reg::SENXOR_TYPE as usize] = 4;
        regs[reg::MODULE_TYPE as usize] = 19;
        regs[reg::FW_VERSION_1 as usize] = 0x45;
        regs[reg::FW_VERSION_2 as usize] = 12;
        regs[reg::FRAME_RATE as usize] = 1;
        regs[reg::EMISSIVITY as usize] = 95;
        for (i, a) in reg::SENXOR_ID.iter().enumerate() {
            regs[*a as usize] = [0x24, 0x18, 0x01, 0x00, 0x42, 0x17][i];
        }
        Self {
            parser: Parser::new(),
            out: Vec::new(),
            pos: 0,
            regs,
            next_frame: Instant::now(),
            t0: Instant::now(),
            counter: 0,
            rng: 0x1234_5678,
            esp32: false,
        }
    }

    #[cfg(test)]
    pub fn esp32() -> Self {
        Self { esp32: true, ..Self::new() }
    }

    fn reply(&mut self, cmd: &[u8; 4], data: &str) {
        self.out.extend(proto::encode_reply(cmd, data));
        if self.esp32 && cmd != b"RRSE" {
            self.out.push(0);
        }
    }

    fn streaming(&self) -> bool {
        self.regs[reg::FRAME_MODE as usize] & 0x02 != 0
    }

    fn period(&self) -> Duration {
        let div = (self.regs[reg::FRAME_RATE as usize] & 0x7F).max(1) as f32;
        Duration::from_secs_f32(div / MAX_FPS)
    }

    fn noise(&mut self) -> f32 {
        self.rng ^= self.rng << 13;
        self.rng ^= self.rng >> 17;
        self.rng ^= self.rng << 5;
        (self.rng as f32 / u32::MAX as f32) - 0.5
    }

    fn render(&mut self) -> Vec<u16> {
        let t = self.t0.elapsed().as_secs_f32();
        let emis = self.regs[reg::EMISSIVITY as usize] as f32 / 100.0;
        let offset = self.regs[reg::OFFSET_CORR as usize] as i8 as f32 * 0.1;
        let (px, py) = (38.0 + 20.0 * (t * 0.31).sin(), 36.0 + 4.0 * (t * 0.53).sin());
        let mut out = Vec::with_capacity(W * H);
        for y in 0..H {
            for x in 0..W {
                let (xf, yf) = (x as f32, y as f32);
                // Room: wall gradient, cooler window top-left, warm mug, a person walking.
                let mut c = 21.5 + 1.5 * yf / H as f32;
                if x < 18 && y < 20 {
                    c = 14.0 + 0.6 * (xf * 0.4).sin();
                }
                let mug = ((xf - 73.0).powi(2) / 9.0 + (yf - 50.0).powi(2) / 16.0).sqrt();
                if mug < 1.0 {
                    c = 52.0 - 6.0 * mug;
                }
                let head = ((xf - px).powi(2) + (yf - (py - 16.0)).powi(2)).sqrt();
                let body = ((xf - px).powi(2) / 36.0 + (yf - py).powi(2) / 120.0).sqrt();
                if head < 6.0 {
                    c = c.max(35.5 - 0.15 * head);
                } else if body < 1.0 {
                    c = c.max(31.0 - 2.5 * body);
                }
                let k = (c + 273.15) * (emis / 0.95).max(0.1).powf(0.25) + offset + self.noise() * 0.25;
                out.push((k * 10.0) as u16);
            }
        }
        out
    }

    fn handle(&mut self, p: proto::Packet) {
        let data = std::str::from_utf8(&p.data).unwrap_or("");
        match &p.cmd {
            b"RREG" => {
                let a = proto::parse_hex(data.as_bytes()).unwrap_or(0) as usize;
                let v = format!("{:02X}", self.regs[a & 0xFF]);
                self.reply(b"RREG", &v);
            }
            b"WREG" if data.len() == 4 => {
                let a = proto::parse_hex(&data.as_bytes()[..2]).unwrap_or(0) as usize;
                let v = proto::parse_hex(&data.as_bytes()[2..]).unwrap_or(0) as u8;
                self.regs[a] = v;
                if a == reg::FRAME_MODE as usize && self.streaming() {
                    self.next_frame = Instant::now();
                }
                self.reply(b"WREG", "");
            }
            b"RRSE" => {
                let mut s = String::new();
                for c in data.as_bytes().chunks_exact(2) {
                    let a = proto::parse_hex(c).unwrap_or(0xFF) as usize;
                    if a == 0xFF {
                        break;
                    }
                    s.push_str(&format!("{a:02X}{:02X}", self.regs[a]));
                }
                self.reply(b"RRSE", &s);
            }
            _ => {}
        }
    }
}

impl Link for DemoLink {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        if self.pos == self.out.len() {
            self.out.clear();
            self.pos = 0;
            let now = Instant::now();
            if self.streaming() && now >= self.next_frame {
                self.next_frame += self.period();
                if self.next_frame < now {
                    self.next_frame = now + self.period();
                }
                self.counter = self.counter.wrapping_add(1);
                let px = self.render();
                let hdr = FrameHeader {
                    counter: self.counter,
                    vdd_v: 3.3,
                    die_c: 31.0 + self.noise() * 0.1,
                    timestamp: self.t0.elapsed().as_millis() as u32,
                };
                let mut f = proto::encode_gfra(W, H, &hdr, &px);
                if self.esp32 {
                    let n = f.len();
                    let sum = f[4..].iter().fold(0u16, |a, &b| a.wrapping_add(b as u16));
                    f[n - 4..].copy_from_slice(format!("{sum:04X}").as_bytes());
                }
                self.out.extend(f);
            } else {
                let wait = if self.streaming() {
                    self.next_frame.saturating_duration_since(now).min(Duration::from_millis(15))
                } else {
                    Duration::from_millis(15)
                };
                std::thread::sleep(wait);
                return Ok(0);
            }
        }
        // Hand out USB-sized pieces so partial-packet parsing is exercised.
        let n = buf.len().min(self.out.len() - self.pos).min(4096);
        buf[..n].copy_from_slice(&self.out[self.pos..self.pos + n]);
        self.pos += n;
        Ok(n)
    }

    fn write(&mut self, data: &[u8]) -> io::Result<()> {
        self.parser.push(data);
        while let Some(p) = self.parser.next_packet() {
            self.handle(p);
        }
        Ok(())
    }
}
