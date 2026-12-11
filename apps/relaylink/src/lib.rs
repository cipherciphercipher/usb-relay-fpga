//! Shared code for the two PC programs that talk to the relay.
//!
//! - `app0` (the FPGA app) keeps its view of the FPGA in sync, receives the stream of
//!   parsed reports, records them and trains a movement model from real movement.
//! - `app1` (the adding-input app) sends km.* commands, plays moves generated from the
//!   model, and checks added input against real input.
//!
//! Nothing here needs an external crate.  See docs/APPS.md for the wire format.

pub mod check;
pub mod frame;
pub mod km;
pub mod link;
pub mod motion;
pub mod record;
pub mod report;
pub mod rng;
pub mod sync;

/// Default addresses of the simulation bridge (sim/app_bridge.py): one TCP port per
/// lane, as the WinUSB design has one interface per lane.
pub const SIM_APP0: &str = "tcp:127.0.0.1:7650";
pub const SIM_APP1: &str = "tcp:127.0.0.1:7651";

/// Tiny argument helper shared by both binaries: `--name value` options and
/// positional words, in any order.
pub struct Args {
    pub pos: Vec<String>,
    opts: Vec<(String, String)>,
    flags: Vec<String>,
}

impl Args {
    /// `takes_value` lists the options that are followed by a value.
    pub fn parse(raw: impl Iterator<Item = String>, takes_value: &[&str]) -> Result<Args, String> {
        let mut pos = Vec::new();
        let mut opts = Vec::new();
        let mut flags = Vec::new();
        let mut it = raw.peekable();
        while let Some(a) = it.next() {
            if let Some(name) = a.strip_prefix("--") {
                if takes_value.contains(&name) {
                    let v = it.next().ok_or_else(|| format!("--{name} needs a value"))?;
                    opts.push((name.to_string(), v));
                } else {
                    flags.push(name.to_string());
                }
            } else {
                pos.push(a);
            }
        }
        Ok(Args { pos, opts, flags })
    }

    pub fn opt(&self, name: &str) -> Option<&str> {
        self.opts.iter().rev().find(|(n, _)| n == name).map(|(_, v)| v.as_str())
    }

    pub fn opt_or<T: std::str::FromStr>(&self, name: &str, default: T) -> Result<T, String> {
        match self.opt(name) {
            None => Ok(default),
            Some(v) => v.parse().map_err(|_| format!("bad value for --{name}: {v}")),
        }
    }

    pub fn flag(&self, name: &str) -> bool {
        self.flags.iter().any(|f| f == name)
    }

    pub fn num<T: std::str::FromStr>(&self, i: usize, what: &str) -> Result<T, String> {
        let s = self.pos.get(i).ok_or_else(|| format!("missing {what}"))?;
        s.parse().map_err(|_| format!("bad {what}: {s}"))
    }
}
