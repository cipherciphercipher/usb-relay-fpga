//! Recording of mouse reports: one row per report the host accepted, with what the FPGA
//! added into it, so real and added movement can be separated afterwards.
//!
//! The FPGA sends an ADD frame just before the REPORT frame it was added to (same
//! sequence number).  `real = observed - added`.

use crate::frame::{t, Frame, Rd};
use crate::sync::FpgaView;
use std::io::{self, BufRead, Write};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sample {
    pub t_us: u64,
    pub seq: u16,
    pub slot: u8,
    pub buttons: u8,
    pub dx: i32,
    pub dy: i32,
    pub wheel: i32,
    pub add_dx: i32,
    pub add_dy: i32,
    pub add_wheel: i32,
    pub add_buttons: u8,
    /// The FPGA answered this poll itself (the mouse was idle).
    pub synth: bool,
}

impl Sample {
    pub fn real(&self) -> (i32, i32) {
        (self.dx - self.add_dx, self.dy - self.add_dy)
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct Added {
    seq: u16,
    dx: i32,
    dy: i32,
    wheel: i32,
    buttons: u8,
    synth: bool,
}

/// Turns ADD and REPORT frames into samples.
#[derive(Default)]
pub struct Recorder {
    pending: Option<Added>,
    last_t: Option<u32>,
    hi: u64,
    pub added_frames: u64,
    pub orphan_add: u64,
}

impl Recorder {
    pub fn handle(&mut self, f: &Frame, view: &FpgaView) -> Option<Sample> {
        let mut r = Rd::new(&f.payload);
        match f.kind {
            t::ADD => {
                let i = Added {
                    seq: r.u16()?,
                    dx: r.i16()? as i32,
                    dy: r.i16()? as i32,
                    wheel: r.i8()? as i32,
                    buttons: r.u8()?,
                    synth: r.u8()? != 0,
                };
                if self.pending.replace(i).is_some() {
                    self.orphan_add += 1;
                }
                self.added_frames += 1;
                None
            }
            t::REPORT => {
                let slot = r.u8()?;
                let kind = r.u8()?;
                let seq = r.u16()?;
                let t32 = r.u32()?;
                let bytes = r.rest();
                // the ADD belongs to this report whatever its kind: a keyboard report
                // the FPGA changed or made has one too, and it must not be left waiting
                let added = match self.pending.take() {
                    Some(i) if i.seq == seq => Some(i),
                    Some(_) => {
                        self.orphan_add += 1;
                        None
                    }
                    None => None,
                };
                if kind != 2 {
                    return None;
                }
                if let Some(l) = self.last_t {
                    if t32 < l {
                        self.hi += 1 << 32;
                    }
                }
                self.last_t = Some(t32);
                // a mouse's endpoint can carry other reports too (keys on the mouse,
                // say), each with its own Report ID: those are not movement
                let l = view.layout_for(slot);
                if l.id != 0 && bytes.first() != Some(&l.id) {
                    return None;
                }
                let m = l.decode(bytes);
                let mut s = Sample {
                    t_us: self.hi + t32 as u64,
                    seq,
                    slot,
                    buttons: m.buttons,
                    dx: m.dx,
                    dy: m.dy,
                    wheel: m.wheel,
                    ..Default::default()
                };
                if let Some(i) = added {
                    s.add_dx = i.dx;
                    s.add_dy = i.dy;
                    s.add_wheel = i.wheel;
                    s.add_buttons = i.buttons;
                    s.synth = i.synth;
                }
                Some(s)
            }
            _ => None,
        }
    }
}

pub const HEADER: &str = "t_us,seq,slot,buttons,dx,dy,wheel,add_dx,add_dy,add_wheel,add_buttons,synth";

pub fn write_row(w: &mut impl Write, s: &Sample) -> io::Result<()> {
    writeln!(
        w,
        "{},{},{},{},{},{},{},{},{},{},{},{}",
        s.t_us, s.seq, s.slot, s.buttons, s.dx, s.dy, s.wheel, s.add_dx, s.add_dy, s.add_wheel, s.add_buttons, s.synth as u8
    )
}

pub fn read_csv(path: &str) -> io::Result<Vec<Sample>> {
    let f = std::fs::File::open(path)?;
    let mut out = Vec::new();
    for (n, line) in io::BufReader::new(f).lines().enumerate() {
        let line = line?;
        if n == 0 || line.trim().is_empty() {
            continue;
        }
        let v: Vec<i64> = line.split(',').map(|x| x.trim().parse().unwrap_or(0)).collect();
        if v.len() < 12 {
            return Err(io::Error::new(io::ErrorKind::InvalidData, format!("{path}:{}: short row", n + 1)));
        }
        out.push(Sample {
            t_us: v[0] as u64,
            seq: v[1] as u16,
            slot: v[2] as u8,
            buttons: v[3] as u8,
            dx: v[4] as i32,
            dy: v[5] as i32,
            wheel: v[6] as i32,
            add_dx: v[7] as i32,
            add_dy: v[8] as i32,
            add_wheel: v[9] as i32,
            add_buttons: v[10] as u8,
            synth: v[11] != 0,
        });
    }
    Ok(out)
}

/// app1's log of what it sent: one row per km.move step.
pub const SENT_HEADER: &str = "move,step,dx,dy";

pub fn read_sent(path: &str) -> io::Result<Vec<(u32, i32, i32)>> {
    let f = std::fs::File::open(path)?;
    let mut out = Vec::new();
    for (n, line) in io::BufReader::new(f).lines().enumerate() {
        let line = line?;
        if n == 0 || line.trim().is_empty() {
            continue;
        }
        let v: Vec<i64> = line.split(',').map(|x| x.trim().parse().unwrap_or(0)).collect();
        if v.len() >= 4 {
            out.push((v[0] as u32, v[2] as i32, v[3] as i32));
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fr(kind: u8, p: &[u8]) -> Frame {
        Frame { kind, payload: p.to_vec() }
    }

    fn report(slot: u8, kind: u8, seq: u16, bytes: &[u8]) -> Frame {
        let mut p = vec![slot, kind];
        p.extend(seq.to_le_bytes());
        p.extend((seq as u32 * 1000).to_le_bytes());
        p.extend_from_slice(bytes);
        fr(t::REPORT, &p)
    }

    fn add(seq: u16, dx: i16, dy: i16) -> Frame {
        let mut p = seq.to_le_bytes().to_vec();
        p.extend(dx.to_le_bytes());
        p.extend(dy.to_le_bytes());
        p.extend([0, 0, 0]);
        fr(t::ADD, &p)
    }

    /// A view with a keyboard in slot 1 and a mouse in slot 0, whose LAYOUT frame has
    /// the payload given (none: the FPGA has no layout for it).
    fn view(layout: Option<&[u8]>) -> FpgaView {
        let mut v = FpgaView::default();
        v.handle(&fr(t::EPTABLE, &[2, 0, 1, 1, 2, 1, 1, 1, 2, 1, 1]));
        if let Some(l) = layout {
            v.handle(&fr(t::LAYOUT, l));
        }
        v.handle(&fr(t::LAYOUT, &[]));
        v
    }

    // 8 buttons, 16-bit X and Y, 8-bit wheel; no Report ID
    const PLAIN: [u8; 13] = [0, 0, 0, 8, 8, 0, 16, 24, 0, 16, 40, 0, 8];
    // the same behind a Report ID byte, ID 3
    const WITH_ID: [u8; 14] = [0, 8, 0, 8, 16, 0, 16, 32, 0, 16, 48, 0, 8, 3];

    #[test]
    fn add_is_matched_to_its_report() {
        let v = view(Some(&PLAIN));
        let mut rec = Recorder::default();
        assert_eq!(rec.handle(&add(9, 3, -2), &v), None);
        let s = rec.handle(&report(0, 2, 9, &[1, 8, 0, 0xFE, 0xFF, 0]), &v).unwrap();
        assert_eq!((s.buttons, s.dx, s.dy, s.add_dx, s.add_dy), (1, 8, -2, 3, -2));
        assert_eq!(s.real(), (5, 0));
        // the next report had nothing added
        let s = rec.handle(&report(0, 2, 10, &[0, 1, 0, 0, 0, 0]), &v).unwrap();
        assert_eq!((s.dx, s.add_dx, s.add_dy), (1, 0, 0));
        assert_eq!(rec.orphan_add, 0);
        // an ADD whose report never came is counted, and not given to another report
        rec.handle(&add(11, 4, 4), &v);
        let s = rec.handle(&report(0, 2, 12, &[0, 1, 0, 0, 0, 0]), &v).unwrap();
        assert_eq!((s.add_dx, s.add_dy), (0, 0));
        assert_eq!(rec.orphan_add, 1);
    }

    #[test]
    fn add_of_a_keyboard_report_is_not_left_unmatched() {
        let v = view(Some(&PLAIN));
        let mut rec = Recorder::default();
        // a key the FPGA added: ADD, then the keyboard's report with the same number
        rec.handle(&add(7, 0, 0), &v);
        assert_eq!(rec.handle(&report(1, 1, 7, &[0, 0, 4, 0, 0, 0, 0, 0]), &v), None);
        // the mouse report after it has nothing added and finds nothing waiting
        let s = rec.handle(&report(0, 2, 8, &[0, 5, 0, 0xFB, 0xFF, 0]), &v).unwrap();
        assert_eq!((s.dx, s.dy, s.add_dx, s.add_dy), (5, -5, 0, 0));
        assert_eq!((rec.added_frames, rec.orphan_add), (1, 0));
    }

    #[test]
    fn reports_with_another_id_are_not_movement() {
        let v = view(Some(&WITH_ID));
        let mut rec = Recorder::default();
        // the mouse's own report: ID 3, dx 5, dy -5
        let s = rec.handle(&report(0, 2, 1, &[3, 0, 5, 0, 0xFB, 0xFF, 0]), &v).unwrap();
        assert_eq!((s.buttons, s.dx, s.dy, s.wheel), (0, 5, -5, 0));
        // a key report on the same endpoint, ID 1: read as movement it would be 1257
        assert_eq!(rec.handle(&report(0, 2, 2, &[1, 0, 0xE9, 0x04, 0, 0, 0]), &v), None);
        // a layout without an ID (0, or the 13-byte frame) filters nothing
        let v = view(Some(&PLAIN));
        assert!(rec.handle(&report(0, 2, 3, &[1, 0, 0xE9, 0x04, 0, 0, 0]), &v).is_some());
    }

    #[test]
    fn mouse_without_a_layout_is_read_as_a_boot_mouse() {
        let v = view(None);
        let mut rec = Recorder::default();
        let s = rec.handle(&report(0, 2, 1, &[1, 0x05, 0xFB, 0]), &v).unwrap();
        assert_eq!((s.buttons, s.dx, s.dy, s.wheel), (1, 5, -5, 0));
    }
}
