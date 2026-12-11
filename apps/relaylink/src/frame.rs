//! Binary frames on the app0 lane, and the demultiplexer that separates them from km.*
//! text on a shared byte stream.
//!
//! A frame is `A5 5A type len payload[len] crc8`, crc8 = poly 0x07, init 0, over
//! type, len and payload.  0xA5 is never part of km.* text (which is ASCII), so on a
//! single serial stream frames and text lines can be told apart byte by byte.

/// Frame types, FPGA to PC.
pub mod t {
    pub const HELLO: u8 = 0x01; // proto u8, fw u16, cfg_gen u32
    pub const EPTABLE: u8 = 0x02; // n u8, then n x (slot, addr, ep, kind, configured)
    pub const LAYOUT: u8 = 0x03; // slot u8, 4 x (bit offset u16, width u8): buttons x y wheel, report id u8
    pub const CONFIG: u8 = 0x04; // n x (key u8, value u32)
    pub const REPORT: u8 = 0x10; // slot u8, kind u8, seq u16, t_us u32, report bytes
    pub const ADD: u8 = 0x11; // seq u16, dx i16, dy i16, wheel i8, buttons u8, synth u8
    pub const COUNTERS: u8 = 0x20; // n_pkt u16, n_bad u8, n_repeat u8, n_nak u8, ovf u8, queue u16
    // PC to FPGA
    pub const GET: u8 = 0x30; // what u8: one of the FPGA-to-PC types above
    pub const STREAM: u8 = 0x31; // on u8
    pub const SET: u8 = 0x32; // key u8, value u32
}

pub const SYNC0: u8 = 0xA5;
pub const SYNC1: u8 = 0x5A;
/// Version of this frame format.  HELLO carries the FPGA's; app0 refuses a mismatch.
pub const PROTO: u8 = 1;

pub fn crc8(data: &[u8]) -> u8 {
    let mut c: u8 = 0;
    for &b in data {
        c ^= b;
        for _ in 0..8 {
            c = if c & 0x80 != 0 { (c << 1) ^ 0x07 } else { c << 1 };
        }
    }
    c
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Frame {
    pub kind: u8,
    pub payload: Vec<u8>,
}

pub fn encode(kind: u8, payload: &[u8]) -> Vec<u8> {
    assert!(payload.len() <= 255, "frame payload too long");
    let mut v = Vec::with_capacity(payload.len() + 5);
    v.extend_from_slice(&[SYNC0, SYNC1, kind, payload.len() as u8]);
    v.extend_from_slice(payload);
    let c = crc8(&v[2..]);
    v.push(c);
    v
}

/// What the demultiplexer hands back.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Item {
    Frame(Frame),
    /// A text line, without its CR/LF.
    Text(String),
    /// A lone control byte outside a line: MAKCU's button stream (one byte per change).
    /// 0x0A and 0x0D cannot be told from line ends; that is MAKCU's own ambiguity.
    Byte(u8),
    /// A frame whose CRC did not match; its bytes are dropped.
    BadFrame,
}

#[derive(Default)]
pub struct Demux {
    line: Vec<u8>,
    st: St,
    hdr: [u8; 2],
    body: Vec<u8>,
}

#[derive(Default, Clone, Copy, PartialEq)]
enum St {
    #[default]
    Text,
    Sync1,
    Type,
    Len,
    Body,
}

impl Demux {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn push(&mut self, bytes: &[u8], out: &mut Vec<Item>) {
        for &b in bytes {
            self.byte(b, out);
        }
    }

    /// Text received since the last line end.  The km.* prompt `>>> ` has no line end,
    /// so it never comes out as an item: a caller waiting for it looks here.
    pub fn pending(&self) -> &[u8] {
        &self.line
    }

    /// Drop that text, so a prompt is not taken for the start of the next line.
    pub fn clear_pending(&mut self) {
        self.line.clear();
    }

    fn byte(&mut self, b: u8, out: &mut Vec<Item>) {
        match self.st {
            St::Text => match b {
                SYNC0 => self.st = St::Sync1,
                b'\n' => {
                    let mut s = std::mem::take(&mut self.line);
                    if s.last() == Some(&b'\r') {
                        s.pop();
                    }
                    out.push(Item::Text(String::from_utf8_lossy(&s).into_owned()));
                }
                b'\r' => self.line.push(b),
                0x00..=0x1F if self.line.is_empty() => out.push(Item::Byte(b)),
                _ => self.line.push(b),
            },
            St::Sync1 => {
                if b == SYNC1 {
                    self.st = St::Type;
                } else {
                    // not a frame: keep both bytes as text
                    self.st = St::Text;
                    self.line.push(SYNC0);
                    self.byte(b, out);
                }
            }
            St::Type => {
                self.hdr[0] = b;
                self.st = St::Len;
            }
            St::Len => {
                self.hdr[1] = b;
                self.body.clear();
                self.st = St::Body;
            }
            St::Body => {
                if self.body.len() < self.hdr[1] as usize {
                    self.body.push(b);
                } else {
                    let mut chk = vec![self.hdr[0], self.hdr[1]];
                    chk.extend_from_slice(&self.body);
                    out.push(if crc8(&chk) == b {
                        Item::Frame(Frame { kind: self.hdr[0], payload: std::mem::take(&mut self.body) })
                    } else {
                        Item::BadFrame
                    });
                    self.st = St::Text;
                }
            }
        }
    }
}

/// Little-endian payload reader.
pub struct Rd<'a> {
    b: &'a [u8],
    i: usize,
}

impl<'a> Rd<'a> {
    pub fn new(b: &'a [u8]) -> Self {
        Rd { b, i: 0 }
    }
    pub fn left(&self) -> usize {
        self.b.len() - self.i
    }
    pub fn u8(&mut self) -> Option<u8> {
        let v = *self.b.get(self.i)?;
        self.i += 1;
        Some(v)
    }
    pub fn i8(&mut self) -> Option<i8> {
        self.u8().map(|v| v as i8)
    }
    pub fn u16(&mut self) -> Option<u16> {
        Some(u16::from_le_bytes([self.u8()?, self.u8()?]))
    }
    pub fn i16(&mut self) -> Option<i16> {
        self.u16().map(|v| v as i16)
    }
    pub fn u32(&mut self) -> Option<u32> {
        Some(u32::from_le_bytes([self.u8()?, self.u8()?, self.u8()?, self.u8()?]))
    }
    pub fn rest(&mut self) -> &'a [u8] {
        let r = &self.b[self.i..];
        self.i = self.b.len();
        r
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc8_known_value() {
        // CRC-8 (poly 0x07, init 0) of "123456789" is 0xF4.
        assert_eq!(crc8(b"123456789"), 0xF4);
    }

    #[test]
    fn frames_and_text_interleaved() {
        let mut s = Vec::new();
        s.extend_from_slice(b"km.version()\r\n");
        s.extend(encode(t::HELLO, &[1, 2, 0, 9, 0, 0, 0]));
        s.extend_from_slice(b"ok");
        s.extend(encode(t::REPORT, &[0xA5, 0x5A, 0x0A, 0x0D]));
        s.extend_from_slice(b"\r\n");
        s.push(0x03);
        let mut d = Demux::new();
        let mut out = Vec::new();
        // feed one byte at a time to check the state machine carries over
        for b in s {
            d.push(&[b], &mut out);
        }
        assert_eq!(
            out,
            vec![
                Item::Text("km.version()".into()),
                Item::Frame(Frame { kind: t::HELLO, payload: vec![1, 2, 0, 9, 0, 0, 0] }),
                Item::Frame(Frame { kind: t::REPORT, payload: vec![0xA5, 0x5A, 0x0A, 0x0D] }),
                Item::Text("ok".into()),
                Item::Byte(3),
            ]
        );
    }

    #[test]
    fn prompt_is_found_with_a_frame_behind_it() {
        // a reply, its prompt, and a frame the FPGA sent straight after; the frame's
        // last bytes arrive with the next reply
        let hello = encode(t::HELLO, &[1, 1, 0, 1, 0, 0, 0]);
        let mut s = b"km.move(1,1)\r\n>>> ".to_vec();
        s.extend_from_slice(&hello[..5]);
        let mut d = Demux::new();
        let mut out = Vec::new();
        d.push(&s, &mut out);
        assert_eq!(out, vec![Item::Text("km.move(1,1)".into())]);
        assert!(d.pending().ends_with(b">>> "));
        d.clear_pending();
        out.clear();
        d.push(&hello[5..], &mut out);
        d.push(b"km.play()\r\n0\r\n>>> ", &mut out);
        assert_eq!(
            out,
            vec![
                Item::Frame(Frame { kind: t::HELLO, payload: vec![1, 1, 0, 1, 0, 0, 0] }),
                Item::Text("km.play()".into()),
                Item::Text("0".into()),
            ]
        );
        assert_eq!(d.pending(), b">>> ");
    }

    #[test]
    fn corrupt_frame_is_reported_and_stream_recovers() {
        let mut f = encode(t::ADD, &[1, 2, 3]);
        let n = f.len();
        f[n - 2] ^= 1;
        f.extend_from_slice(b"hi\n");
        let mut d = Demux::new();
        let mut out = Vec::new();
        d.push(&f, &mut out);
        assert_eq!(out, vec![Item::BadFrame, Item::Text("hi".into())]);
    }
}
