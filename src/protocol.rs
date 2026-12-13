//! SenXor serial protocol (USB CDC, 115200 8N1).
//!
//! Every message, in both directions, is framed as
//!
//! ```text
//! "   #" | LLLL (hex length of the rest) | CMD (4 ASCII) | data | CCCC (hex checksum)
//! ```
//!
//! The checksum is the byte sum of `LLLL + CMD + data`, truncated to 16 bits.

pub const PREFIX: &[u8; 4] = b"   #";

/// Register addresses used by the viewer.
pub mod reg {
    pub const FRAME_MODE: u8 = 0xB1;
    pub const FW_VERSION_1: u8 = 0xB2;
    pub const FW_VERSION_2: u8 = 0xB3;
    pub const FRAME_RATE: u8 = 0xB4;
    pub const SENXOR_GAIN: u8 = 0xB9;
    pub const SENXOR_TYPE: u8 = 0xBA;
    pub const MODULE_TYPE: u8 = 0xBB;
    pub const EMISSIVITY: u8 = 0xCA;
    pub const OFFSET_CORR: u8 = 0xCB;
    pub const FILTER_CONTROL: u8 = 0xD0;
    pub const STARK_CTRL: u8 = 0x20;
    pub const MMS_CTRL: u8 = 0x25;
    pub const SENXOR_ID: [u8; 6] = [0xE0, 0xE1, 0xE2, 0xE3, 0xE4, 0xE5];
}

/// FRAME_MODE values.
pub const STREAM_STOP: u8 = 0x00;
pub const STREAM_START: u8 = 0x03; // GET_SINGLE_FRAME | CONTINUOUS_STREAM, as the vendor viewer does

pub fn checksum(parts: &[&[u8]]) -> u16 {
    let mut sum: u32 = 0;
    for p in parts {
        for &b in *p {
            sum += b as u32;
        }
    }
    (sum & 0xFFFF) as u16
}

fn frame_cmd(body: &str) -> Vec<u8> {
    let len = format!("{:04X}", body.len() + 4);
    let ck = checksum(&[len.as_bytes(), body.as_bytes()]);
    format!("   #{len}{body}{ck:04X}").into_bytes()
}

pub fn cmd_rreg(addr: u8) -> Vec<u8> {
    frame_cmd(&format!("RREG{addr:02X}"))
}

pub fn cmd_wreg(addr: u8, value: u8) -> Vec<u8> {
    frame_cmd(&format!("WREG{addr:02X}{value:02X}"))
}

pub fn cmd_rrse(addrs: &[u8]) -> Vec<u8> {
    let mut body = String::from("RRSE");
    for a in addrs {
        body.push_str(&format!("{a:02X}"));
    }
    body.push_str("FF");
    frame_cmd(&body)
}

/// One decoded message.
#[derive(Debug, Clone, PartialEq)]
pub struct Packet {
    pub cmd: [u8; 4],
    pub data: Vec<u8>,
}

impl Packet {
    pub fn is(&self, cmd: &[u8; 4]) -> bool {
        &self.cmd == cmd
    }
}

fn hex_val(c: u8) -> Option<u32> {
    match c {
        b'0'..=b'9' => Some((c - b'0') as u32),
        b'A'..=b'F' => Some((c - b'A' + 10) as u32),
        b'a'..=b'f' => Some((c - b'a' + 10) as u32),
        _ => None,
    }
}

pub fn parse_hex(s: &[u8]) -> Option<u32> {
    if s.is_empty() {
        return None;
    }
    let mut v = 0u32;
    for &c in s {
        v = (v << 4) | hex_val(c)?;
    }
    Some(v)
}

/// Incremental stream parser. Feed it whatever the port returns, pull packets out.
/// Garbage and corrupt messages are skipped by re-syncing on the next prefix.
#[derive(Default)]
pub struct Parser {
    buf: Vec<u8>,
    start: usize,
    pub skipped_bytes: u64,
    pub bad_packets: u64,
    /// Frames accepted despite a wrong checksum, see `next_packet`.
    pub unchecked_frames: u64,
}

impl Parser {
    pub fn new() -> Self {
        Self { buf: Vec::with_capacity(1 << 17), ..Default::default() }
    }

    pub fn push(&mut self, data: &[u8]) {
        if self.start == self.buf.len() {
            self.buf.clear();
            self.start = 0;
        } else if self.start > (1 << 16) {
            self.buf.drain(..self.start);
            self.start = 0;
        }
        self.buf.extend_from_slice(data);
    }

    fn reject(&mut self) {
        // Drop this prefix and look for the next one.
        self.start += PREFIX.len();
        self.bad_packets += 1;
    }

    pub fn next_packet(&mut self) -> Option<Packet> {
        loop {
            let avail = &self.buf[self.start..];
            if avail.len() < 12 {
                // Need at least prefix + length + cmd before we can judge the packet.
                if avail.len() >= 4 && &avail[..4] != PREFIX {
                    self.resync();
                    continue;
                }
                return None;
            }
            if &avail[..4] != PREFIX {
                self.resync();
                continue;
            }
            let Some(len) = parse_hex(&avail[4..8]).map(|l| l as usize) else {
                self.reject();
                continue;
            };
            let cmd = &avail[8..12];
            if len < 8 || !cmd.iter().all(|c| c.is_ascii_uppercase()) {
                self.reject();
                continue;
            }
            let total = 8 + len;
            if avail.len() < total {
                return None;
            }
            let data = &avail[12..total - 4];
            let ck = parse_hex(&avail[total - 4..total]);
            if ck != Some(checksum(&[&avail[4..8], cmd, data]) as u32) {
                // Meridian's ESP32 bridge firmware (Waveshare thermal modules) sums over
                // its own checksum field, so every frame it sends fails this check.
                // Frames have fixed sizes, which is a strong enough check on its own.
                if cmd == b"GFRA" && GFRA_LAYOUTS.iter().any(|l| l.0 == data.len()) {
                    self.unchecked_frames += 1;
                } else {
                    self.reject();
                    continue;
                }
            }
            let pkt = Packet { cmd: [cmd[0], cmd[1], cmd[2], cmd[3]], data: data.to_vec() };
            self.start += total;
            return Some(pkt);
        }
    }

    fn resync(&mut self) {
        let avail = &self.buf[self.start..];
        match avail.windows(4).skip(1).position(|w| w == PREFIX) {
            Some(i) => {
                self.start += i + 1;
                self.skipped_bytes += (i + 1) as u64;
            }
            None => {
                // Keep a possible partial prefix at the tail.
                let keep = avail.len().min(3);
                let drop = avail.len() - keep;
                let drop = if drop == 0 { 1 } else { drop };
                self.start += drop;
                self.skipped_bytes += drop as u64;
            }
        }
    }
}

/// RREG reply: two hex digits.
pub fn decode_rreg(data: &[u8]) -> Option<u8> {
    parse_hex(data).filter(|_| data.len() == 2).map(|v| v as u8)
}

/// RRSE reply: (addr, value) pairs as hex, 4 chars per pair.
pub fn decode_rrse(data: &[u8]) -> Option<Vec<(u8, u8)>> {
    if data.len() % 4 != 0 {
        return None;
    }
    data.chunks_exact(4)
        .map(|c| Some((parse_hex(&c[..2])? as u8, parse_hex(&c[2..])? as u8)))
        .collect()
}

/// Frame header fields (first words of the header block).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FrameHeader {
    pub counter: u16,
    pub vdd_v: f32,
    pub die_c: f32,
    pub timestamp: u32,
}

#[derive(Debug, Clone)]
pub struct RawFrame {
    pub width: usize,
    pub height: usize,
    pub header: Option<FrameHeader>,
    /// Pixel values in deci-Kelvin, row-major.
    pub dk: Vec<u16>,
}

/// GFRA payload layouts, keyed by payload length:
/// (width, height, header byte offset, pixel byte offset)
const GFRA_LAYOUTS: &[(usize, usize, usize, Option<usize>, usize)] = &[
    // len,  w,   h,  header, pixels
    (10240, 80, 62, Some(160), 320),     // MI08xx
    (10080, 80, 62, None, 160),          // MI08xx, no header
    (39680, 160, 120, Some(960), 1280),  // MI16xx
    (39360, 160, 120, None, 960),        // MI16xx, no header
    (5200, 50, 50, Some(100), 200),      // MI05xx
];

pub fn decode_gfra(data: &[u8]) -> Option<RawFrame> {
    let &(_, w, h, hdr, px) = GFRA_LAYOUTS.iter().find(|l| l.0 == data.len())?;
    let word = |off: usize| u16::from_le_bytes([data[off], data[off + 1]]);
    let header = hdr.map(|o| FrameHeader {
        counter: word(o),
        vdd_v: word(o + 2) as f32 * 1e-4,
        die_c: word(o + 4) as f32 * 0.01 - 273.15,
        timestamp: (word(o + 8) as u32) << 16 | word(o + 6) as u32,
    });
    let dk = data[px..px + w * h * 2]
        .chunks_exact(2)
        .map(|c| u16::from_le_bytes([c[0], c[1]]))
        .collect();
    Some(RawFrame { width: w, height: h, header, dk })
}

/// Build a GFRA message (used by the demo device and tests).
pub fn encode_gfra(width: usize, height: usize, header: &FrameHeader, dk: &[u16]) -> Vec<u8> {
    let &(len, _, _, hdr, px) = GFRA_LAYOUTS
        .iter()
        .find(|l| l.1 == width && l.2 == height && l.3.is_some())
        .expect("unsupported frame size");
    let mut data = vec![0u8; len];
    let mut put = |off: usize, v: u16| data[off..off + 2].copy_from_slice(&v.to_le_bytes());
    let o = hdr.unwrap();
    put(o, header.counter);
    put(o + 2, (header.vdd_v * 1e4) as u16);
    put(o + 4, ((header.die_c + 273.15) * 100.0) as u16);
    put(o + 6, header.timestamp as u16);
    put(o + 8, (header.timestamp >> 16) as u16);
    for (i, &v) in dk.iter().enumerate() {
        put(px + i * 2, v);
    }
    let lenh = format!("{:04X}", len + 8);
    let ck = checksum(&[lenh.as_bytes(), b"GFRA", &data]);
    let mut out = Vec::with_capacity(len + 16);
    out.extend_from_slice(PREFIX);
    out.extend_from_slice(lenh.as_bytes());
    out.extend_from_slice(b"GFRA");
    out.extend_from_slice(&data);
    out.extend_from_slice(format!("{ck:04X}").as_bytes());
    out
}

/// Build a reply message with ASCII data (used by the demo device and tests).
pub fn encode_reply(cmd: &[u8; 4], data: &str) -> Vec<u8> {
    frame_cmd(&format!("{}{}", std::str::from_utf8(cmd).unwrap(), data))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn strip(v: Vec<u8>) -> String {
        String::from_utf8(v).unwrap().trim_start().to_string()
    }

    #[test]
    fn commands_match_vendor_strings() {
        // Literal command strings found in SenXorEvkViewer_2024.06.06.exe.
        assert_eq!(strip(cmd_rreg(0xB2)), "#000ARREGB20275");
        assert_eq!(strip(cmd_rreg(0xE5)), "#000ARREGE5027B");
        assert_eq!(strip(cmd_wreg(0xB1, 0x00)), "#000CWREGB10002DB");
        assert_eq!(strip(cmd_wreg(0xB1, 0x03)), "#000CWREGB10302DE");
        assert_eq!(strip(cmd_wreg(0xD1, 0x64)), "#000CWREGD16402E7");
        assert_eq!(&strip(cmd_rrse(&[0xB9, 0xCA, 0xC2, 0xCB]))[..19], "#0012RRSEB9CAC2CBFF");
        assert!(cmd_rreg(0xB2).starts_with(PREFIX));
    }

    #[test]
    fn wreg_ack_checksum() {
        // Documented device ack for WREG.
        let mut p = Parser::new();
        p.push(b"   #0008WREG01FD");
        assert_eq!(p.next_packet().unwrap().cmd, *b"WREG");
    }

    #[test]
    fn parses_split_and_noisy_stream() {
        let hdr = FrameHeader { counter: 7, vdd_v: 3.3, die_c: 30.0, timestamp: 123456 };
        let px: Vec<u16> = (0..80 * 62).map(|i| 2931 + (i % 50) as u16).collect();
        let mut stream = b"garbage##   ".to_vec();
        stream.extend(encode_reply(b"RREG", "5F"));
        stream.extend(encode_gfra(80, 62, &hdr, &px));
        stream.extend(b"   #00");
        stream.extend(encode_reply(b"RRSE", "CA5FCB00"));

        let mut p = Parser::new();
        let mut got = vec![];
        for chunk in stream.chunks(61) {
            p.push(chunk);
            while let Some(pkt) = p.next_packet() {
                got.push(pkt);
            }
        }
        assert_eq!(got.len(), 3);
        assert_eq!(decode_rreg(&got[0].data), Some(0x5F));
        let f = decode_gfra(&got[1].data).unwrap();
        assert_eq!((f.width, f.height), (80, 62));
        assert_eq!(f.dk, px);
        let h = f.header.unwrap();
        assert_eq!(h.counter, 7);
        assert_eq!(h.timestamp, 123456);
        assert!((h.die_c - 30.0).abs() < 0.02);
        assert_eq!(decode_rrse(&got[2].data), Some(vec![(0xCA, 0x5F), (0xCB, 0x00)]));
    }

    #[test]
    fn esp32_frames_with_bad_checksum_are_accepted() {
        // The ESP32 firmware sums bytes 4..end, including the checksum field itself.
        let px = vec![2981u16; 80 * 62];
        let hdr = FrameHeader { counter: 7, vdd_v: 3.3, die_c: 30.0, timestamp: 1 };
        let mut f = encode_gfra(80, 62, &hdr, &px);
        let n = f.len();
        let s = f[4..].iter().fold(0u16, |a, &b| a.wrapping_add(b as u16));
        f[n - 4..].copy_from_slice(format!("{s:04X}").as_bytes());
        let mut wreg = encode_reply(b"WREG", "");
        wreg.push(0); // the firmware also sends the C string terminator
        let mut bad_ack = encode_reply(b"RREG", "5F");
        let m = bad_ack.len();
        bad_ack[m - 1] = b'0';

        let mut p = Parser::new();
        p.push(&wreg);
        p.push(&f);
        p.push(&bad_ack);
        p.push(&f);
        assert!(p.next_packet().unwrap().is(b"WREG"));
        let a = p.next_packet().unwrap();
        assert_eq!(decode_gfra(&a.data).unwrap().header.unwrap().counter, 7);
        // A short reply with a bad checksum is still dropped.
        assert!(p.next_packet().unwrap().is(b"GFRA"));
        assert!(p.next_packet().is_none());
        assert_eq!((p.unchecked_frames, p.bad_packets), (2, 1));
    }

    #[test]
    fn corrupt_packet_is_skipped() {
        let mut bad = encode_reply(b"RREG", "5F");
        let n = bad.len();
        bad[n - 1] = b'0'; // break checksum
        let mut p = Parser::new();
        p.push(&bad);
        p.push(&encode_reply(b"RREG", "10"));
        let pkt = p.next_packet().unwrap();
        assert_eq!(decode_rreg(&pkt.data), Some(0x10));
        assert_eq!(p.bad_packets, 1);
    }

    #[test]
    fn gfra_length_matches_vendor_constant() {
        let v = encode_gfra(80, 62, &FrameHeader::default(), &vec![0; 4960]);
        assert_eq!(&v[..12], b"   #2808GFRA");
    }
}
