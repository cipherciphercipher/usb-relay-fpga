//! app0's copy of the FPGA's state, kept in step with it.
//!
//! The FPGA sends HELLO when the link opens, about once a second after that, and again
//! whenever its state changes (new device enumerated, config written).  HELLO carries a
//! generation number; when it differs from the one this copy was taken at, app0 asks
//! again for the endpoint table, the report layouts and the config.  The copy counts as
//! in sync once all three have arrived for the current generation.

use crate::frame::{self, t, Frame, Rd};
use crate::report::{Field, Layout};
use std::collections::BTreeMap;

pub const KIND_NAMES: [&str; 4] = ["-", "keyboard", "mouse", "other"];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ep {
    pub slot: u8,
    pub addr: u8,
    pub ep: u8,
    pub kind: u8,
    pub configured: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counters {
    pub n_pkt: u16,
    pub n_bad: u8,
    pub n_repeat: u8,
    pub n_nak: u8,
    pub ovf: u8,
    pub queue: u16,
}

/// Config keys app0 can write (SET) and read (CONFIG).
pub mod key {
    pub const STREAM: u8 = 1; // send REPORT frames (0/1)
    pub const ADD_INPUT: u8 = 2; // adding input on (0/1)
    pub const MAX_STEP: u8 = 3; // largest added step per report, counts
    pub const SLOT: u8 = 4; // endpoint-table slot to add input to
    pub const NAMES: [(&str, u8); 4] = [("stream", STREAM), ("add_input", ADD_INPUT), ("max_step", MAX_STEP), ("slot", SLOT)];
    pub fn by_name(s: &str) -> Option<u8> {
        NAMES.iter().find(|(n, _)| *n == s).map(|(_, k)| *k).or_else(|| s.parse().ok())
    }
    pub fn name(k: u8) -> String {
        NAMES.iter().find(|(_, v)| *v == k).map(|(n, _)| n.to_string()).unwrap_or_else(|| k.to_string())
    }
}

#[derive(Default, Debug)]
pub struct FpgaView {
    pub proto: Option<u8>,
    pub fw: u16,
    pub gen: Option<u32>,
    pub eps: Vec<Ep>,
    pub layouts: BTreeMap<u8, Layout>,
    pub config: BTreeMap<u8, u32>,
    pub counters: Counters,
    got: u8, // bit 0 table, 1 layouts, 2 config, for the current generation
    lay_seen: Vec<u8>, // slots with a LAYOUT in the set that is arriving
}

/// What a frame changed, for the caller to print or act on.
#[derive(Debug, PartialEq)]
pub enum Change {
    /// A new generation: send these requests.
    Resync(Vec<Vec<u8>>),
    /// All parts arrived for the current generation.
    InSync,
    ProtoMismatch(u8),
    Other,
}

impl FpgaView {
    pub fn in_sync(&self) -> bool {
        self.gen.is_some() && self.got == 7
    }

    /// Requests to send right after opening the link.
    pub fn hello_request() -> Vec<u8> {
        frame::encode(t::GET, &[t::HELLO])
    }

    /// The layout of a slot's reports.  Without a LAYOUT frame for it the FPGA itself
    /// works with the boot layout, so that is the answer here too.
    pub fn layout_for(&self, slot: u8) -> Layout {
        self.layouts.get(&slot).copied().unwrap_or(Layout::BOOT)
    }

    pub fn mouse_slots(&self) -> impl Iterator<Item = &Ep> {
        self.eps.iter().filter(|e| e.kind == 2)
    }

    pub fn handle(&mut self, f: &Frame) -> Change {
        let was = self.in_sync();
        let mut r = Rd::new(&f.payload);
        match f.kind {
            t::HELLO => {
                let (Some(p), Some(fw), Some(g)) = (r.u8(), r.u16(), r.u32()) else { return Change::Other };
                self.proto = Some(p);
                self.fw = fw;
                if p != frame::PROTO {
                    return Change::ProtoMismatch(p);
                }
                if self.gen != Some(g) {
                    self.gen = Some(g);
                    self.got = 0;
                    return Change::Resync(vec![
                        frame::encode(t::GET, &[t::EPTABLE]),
                        frame::encode(t::GET, &[t::LAYOUT]),
                        frame::encode(t::GET, &[t::CONFIG]),
                    ]);
                }
                return Change::Other;
            }
            t::EPTABLE => {
                let n = r.u8().unwrap_or(0);
                self.eps.clear();
                for _ in 0..n {
                    let (Some(slot), Some(addr), Some(ep), Some(kind), Some(c)) = (r.u8(), r.u8(), r.u8(), r.u8(), r.u8())
                    else {
                        break;
                    };
                    self.eps.push(Ep { slot, addr, ep, kind, configured: c != 0 });
                }
                self.layouts.retain(|s, _| self.eps.iter().any(|e| e.slot == *s));
                self.got |= 1;
            }
            t::LAYOUT => {
                // one frame per mouse slot; an empty LAYOUT frame ends the set
                if r.left() == 0 {
                    // the set is complete: a slot that got no frame in it has no layout
                    // now, and one left from an earlier mouse must not be used for it
                    let seen = std::mem::take(&mut self.lay_seen);
                    self.layouts.retain(|s, _| seen.contains(s));
                    self.got |= 2;
                } else if let Some(slot) = r.u8() {
                    let mut fld = [Field { off: 0, width: 0 }; 4];
                    for x in fld.iter_mut() {
                        if let (Some(off), Some(width)) = (r.u16(), r.u8()) {
                            *x = Field { off, width };
                        }
                    }
                    // the Report ID is a later addition to the frame: without it, 0
                    let id = r.u8().unwrap_or(0);
                    self.lay_seen.push(slot);
                    self.layouts.insert(slot, Layout { buttons: fld[0], x: fld[1], y: fld[2], wheel: fld[3], id });
                }
            }
            t::CONFIG => {
                self.config.clear();
                while r.left() >= 5 {
                    let (k, v) = (r.u8().unwrap(), r.u32().unwrap());
                    self.config.insert(k, v);
                }
                self.got |= 4;
            }
            t::COUNTERS => {
                if let (Some(n_pkt), Some(n_bad), Some(n_repeat), Some(n_nak), Some(ovf), Some(queue)) =
                    (r.u16(), r.u8(), r.u8(), r.u8(), r.u8(), r.u16())
                {
                    self.counters = Counters { n_pkt, n_bad, n_repeat, n_nak, ovf, queue };
                }
            }
            _ => {}
        }
        if !was && self.in_sync() {
            Change::InSync
        } else {
            Change::Other
        }
    }

    pub fn summary(&self) -> String {
        let mut s = format!(
            "proto {} fw {:#06x} generation {} {}\n",
            self.proto.map(|p| p.to_string()).unwrap_or("?".into()),
            self.fw,
            self.gen.map(|g| g.to_string()).unwrap_or("?".into()),
            if self.in_sync() { "in sync" } else { "NOT in sync" }
        );
        s += "slot  addr  ep  kind      configured  layout (bit offset/width: buttons x y wheel)\n";
        for e in &self.eps {
            let l = self.layouts.get(&e.slot).map(|l| {
                format!(
                    "{}/{} {}/{} {}/{} {}/{}",
                    l.buttons.off, l.buttons.width, l.x.off, l.x.width, l.y.off, l.y.width, l.wheel.off, l.wheel.width
                )
            });
            s += &format!(
                "{:>4}  {:>4}  {:>2}  {:<8}  {:<10}  {}\n",
                e.slot,
                e.addr,
                e.ep,
                KIND_NAMES.get(e.kind as usize).unwrap_or(&"?"),
                if e.configured { "yes" } else { "no" },
                l.unwrap_or_default()
            );
        }
        s += "config:";
        for (k, v) in &self.config {
            s += &format!(" {}={}", key::name(*k), v);
        }
        let c = self.counters;
        s += &format!(
            "\ncounters: packets {} bad {} repeats {} naks {} overflow {} queue {}",
            c.n_pkt, c.n_bad, c.n_repeat, c.n_nak, c.ovf, c.queue
        );
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fr(kind: u8, p: &[u8]) -> Frame {
        Frame { kind, payload: p.to_vec() }
    }

    #[test]
    fn resync_on_new_generation() {
        let mut v = FpgaView::default();
        let hello = |g: u32| {
            let mut p = vec![frame::PROTO, 1, 0];
            p.extend(g.to_le_bytes());
            fr(t::HELLO, &p)
        };
        assert!(matches!(v.handle(&hello(5)), Change::Resync(r) if r.len() == 3));
        assert_eq!(v.handle(&fr(t::EPTABLE, &[1, 0, 3, 1, 2, 1])), Change::Other);
        assert_eq!(v.handle(&fr(t::LAYOUT, &[0, 0, 0, 8, 8, 0, 16, 24, 0, 16, 40, 0, 8])), Change::Other);
        assert_eq!(v.handle(&fr(t::LAYOUT, &[])), Change::Other);
        assert_eq!(v.handle(&fr(t::CONFIG, &[1, 1, 0, 0, 0])), Change::InSync);
        assert!(v.in_sync());
        assert_eq!(v.handle(&hello(5)), Change::Other);
        assert!(v.in_sync());
        assert!(matches!(v.handle(&hello(6)), Change::Resync(_)));
        assert!(!v.in_sync());
    }

    fn hello(g: u32) -> Frame {
        let mut p = vec![frame::PROTO, 1, 0];
        p.extend(g.to_le_bytes());
        fr(t::HELLO, &p)
    }

    #[test]
    fn layout_carries_the_report_id() {
        let mut v = FpgaView::default();
        // 14 bytes: the mouse's Report ID behind the four fields
        v.handle(&fr(t::LAYOUT, &[0, 8, 0, 8, 16, 0, 16, 32, 0, 16, 48, 0, 8, 3]));
        let l = v.layout_for(0);
        assert_eq!((l.id, l.x, l.wheel), (3, Field { off: 16, width: 16 }, Field { off: 48, width: 8 }));
        // 13 bytes, the frame without the ID: still read, ID 0
        v.handle(&fr(t::LAYOUT, &[1, 0, 0, 8, 8, 0, 16, 24, 0, 16, 40, 0, 8]));
        assert_eq!(v.layout_for(1), Layout::default());
    }

    #[test]
    fn no_layout_means_the_boot_layout() {
        // a mouse in the table and an empty LAYOUT set: the FPGA has no layout for it
        let mut v = FpgaView::default();
        v.handle(&hello(5));
        v.handle(&fr(t::EPTABLE, &[1, 0, 3, 1, 2, 1]));
        v.handle(&fr(t::LAYOUT, &[]));
        v.handle(&fr(t::CONFIG, &[1, 1, 0, 0, 0]));
        assert!(v.in_sync());
        assert_eq!(v.layout_for(0), Layout::BOOT);
    }

    #[test]
    fn layout_of_an_earlier_mouse_is_dropped_on_a_new_generation() {
        let mut v = FpgaView::default();
        v.handle(&hello(5));
        v.handle(&fr(t::EPTABLE, &[1, 0, 3, 1, 2, 1]));
        v.handle(&fr(t::LAYOUT, &[0, 0, 0, 8, 8, 0, 16, 24, 0, 16, 40, 0, 8]));
        v.handle(&fr(t::LAYOUT, &[]));
        assert_eq!(v.layout_for(0), Layout::default());
        // another mouse in the same slot, one the FPGA has no layout for
        v.handle(&hello(6));
        v.handle(&fr(t::EPTABLE, &[1, 0, 4, 1, 2, 1]));
        // reports keep coming while the new set is on its way: the layout in use is
        // only replaced once the set has arrived
        assert_eq!(v.layout_for(0), Layout::default());
        v.handle(&fr(t::LAYOUT, &[]));
        assert_eq!(v.layout_for(0), Layout::BOOT);
        // and a set that does name the slot keeps it
        v.handle(&hello(7));
        v.handle(&fr(t::LAYOUT, &[0, 0, 0, 8, 8, 0, 16, 24, 0, 16, 40, 0, 8, 2]));
        v.handle(&fr(t::LAYOUT, &[]));
        assert_eq!(v.layout_for(0).id, 2);
    }
}
