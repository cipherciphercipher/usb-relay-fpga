//! app0: the FPGA app.  Keeps a copy of the FPGA's state in sync, shows and records the
//! mouse reports the FPGA streams, and trains a movement model from a recording.
//!
//!     app0 [--link tcp:127.0.0.1:7650 | --link COM5] <command>
//!
//!     status                    sync, then print the endpoint table, layouts, config
//!     monitor [--secs N]        print reports as they arrive
//!     record FILE [--secs N]    write reports to a CSV file (default 5 s)
//!     set KEY VALUE             change a setting (stream, add_input, max_step, slot)
//!     config                    print the settings
//!     train REC.csv MODEL       learn a movement model from a recording

use relaylink::frame::{self, t, Demux, Frame, Item};
use relaylink::link::{self, Link};
use relaylink::motion::{self, Model, Which};
use relaylink::record::{self, Recorder};
use relaylink::sync::{key, Change, FpgaView};
use relaylink::{Args, SIM_APP0};
use std::io::Write;
use std::time::{Duration, Instant};

struct Session {
    link: Box<dyn Link>,
    demux: Demux,
    view: FpgaView,
    bad_frames: u64,
    resyncs: u64,
}

impl Session {
    fn open(spec: &str) -> Result<Session, String> {
        let mut link = link::open(spec).map_err(|e| format!("cannot open {spec}: {e}"))?;
        link.send(&FpgaView::hello_request()).map_err(|e| e.to_string())?;
        Ok(Session { link, demux: Demux::new(), view: FpgaView::default(), bad_frames: 0, resyncs: 0 })
    }

    fn send(&mut self, b: &[u8]) -> Result<(), String> {
        self.link.send(b).map_err(|e| format!("send: {e}"))
    }

    /// One receive round.  Every frame goes to the view first, then to `on`.
    fn pump(&mut self, on: &mut dyn FnMut(&Frame, &FpgaView)) -> Result<(), String> {
        let mut buf = [0u8; 4096];
        let n = self.link.recv(&mut buf).map_err(|e| format!("receive: {e}"))?;
        let mut items = Vec::new();
        self.demux.push(&buf[..n], &mut items);
        for it in items {
            match it {
                Item::Frame(f) => {
                    match self.view.handle(&f) {
                        Change::Resync(reqs) => {
                            self.resyncs += 1;
                            for r in reqs {
                                self.send(&r)?;
                            }
                        }
                        Change::ProtoMismatch(p) => {
                            return Err(format!("the FPGA speaks frame version {p}, this program {}", frame::PROTO))
                        }
                        _ => {}
                    }
                    on(&f, &self.view);
                }
                Item::BadFrame => self.bad_frames += 1,
                _ => {}
            }
        }
        Ok(())
    }

    fn sync(&mut self, wait: Duration) -> Result<(), String> {
        let end = Instant::now() + wait;
        while !self.view.in_sync() {
            if Instant::now() > end {
                return Err(format!("no answer from the FPGA on {} (not in sync)", self.link.describe()));
            }
            self.pump(&mut |_, _| {})?;
        }
        Ok(())
    }

    fn run_for(&mut self, d: Duration, on: &mut dyn FnMut(&Frame, &FpgaView)) -> Result<(), String> {
        let end = Instant::now() + d;
        while Instant::now() < end {
            self.pump(on)?;
        }
        Ok(())
    }
}

fn run() -> Result<(), String> {
    let args = Args::parse(std::env::args().skip(1), &["link", "secs"])?;
    let spec = args.opt("link").unwrap_or(SIM_APP0).to_string();
    let cmd = args.pos.first().map(|s| s.as_str()).unwrap_or("");
    let wait = Duration::from_secs(3);
    match cmd {
        "status" | "config" => {
            let mut s = Session::open(&spec)?;
            s.sync(wait)?;
            s.send(&frame::encode(t::GET, &[t::COUNTERS]))?;
            s.run_for(Duration::from_millis(150), &mut |_, _| {})?;
            if cmd == "status" {
                println!("{}", s.view.summary());
            } else {
                for (k, v) in &s.view.config {
                    println!("{}={}", key::name(*k), v);
                }
            }
        }
        "set" => {
            let k = args.pos.get(1).and_then(|n| key::by_name(n)).ok_or("set: KEY is one of stream, add_input, max_step, slot")?;
            let v: u32 = args.num(2, "VALUE")?;
            let mut s = Session::open(&spec)?;
            s.sync(wait)?;
            let before = s.view.gen;
            let mut p = vec![k];
            p.extend(v.to_le_bytes());
            s.send(&frame::encode(t::SET, &p))?;
            let end = Instant::now() + wait;
            while s.view.gen == before || !s.view.in_sync() {
                if Instant::now() > end {
                    return Err("the FPGA did not confirm the change".into());
                }
                s.pump(&mut |_, _| {})?;
            }
            if s.view.config.get(&k) != Some(&v) {
                return Err(format!("the FPGA kept {}={}", key::name(k), s.view.config.get(&k).copied().unwrap_or(0)));
            }
            println!("{}={} (generation {}, resynced)", key::name(k), v, s.view.gen.unwrap_or(0));
        }
        "monitor" | "record" => {
            let secs: f64 = args.opt_or("secs", 5.0)?;
            let mut out = match cmd {
                "record" => {
                    let path = args.pos.get(1).ok_or("record: missing FILE")?;
                    let mut f = std::io::BufWriter::new(std::fs::File::create(path).map_err(|e| format!("{path}: {e}"))?);
                    writeln!(f, "{}", record::HEADER).map_err(|e| e.to_string())?;
                    Some(f)
                }
                _ => None,
            };
            let mut s = Session::open(&spec)?;
            s.sync(wait)?;
            s.send(&frame::encode(t::STREAM, &[1]))?;
            let mut rec = Recorder::default();
            let (mut n, mut n_add, mut err) = (0u64, 0u64, None);
            s.run_for(Duration::from_secs_f64(secs), &mut |f, view| {
                if let Some(smp) = rec.handle(f, view) {
                    n += 1;
                    n_add += (smp.add_dx != 0 || smp.add_dy != 0) as u64;
                    match out.as_mut() {
                        Some(w) => {
                            if let Err(e) = record::write_row(w, &smp) {
                                err = Some(e.to_string());
                            }
                        }
                        None => println!(
                            "{:>10} us  slot {}  buttons {:02x}  move ({:>5},{:>5})  added ({:>5},{:>5}){}",
                            smp.t_us, smp.slot, smp.buttons, smp.dx, smp.dy, smp.add_dx, smp.add_dy,
                            if smp.synth { "  made by the FPGA" } else { "" }
                        ),
                    }
                }
            })?;
            s.send(&frame::encode(t::STREAM, &[0]))?;
            if let Some(e) = err {
                return Err(e);
            }
            if let Some(mut w) = out {
                w.flush().map_err(|e| e.to_string())?;
            }
            println!(
                "{n} reports in {secs} s, {n_add} with added movement, {} bad frames, {} resyncs, {} unmatched ADD frames",
                s.bad_frames, s.resyncs, rec.orphan_add
            );
        }
        "train" => {
            let (rec, out) = (args.pos.get(1).ok_or("train: missing REC.csv")?, args.pos.get(2).ok_or("train: missing MODEL")?);
            let samples = record::read_csv(rec).map_err(|e| format!("{rec}: {e}"))?;
            let strokes = motion::strokes(&samples, Which::Real);
            let m = Model::train(&strokes)?;
            m.save(out).map_err(|e| format!("{out}: {e}"))?;
            println!(
                "{} reports, {} strokes\nduration = {:.1} ms + {:.1} ms x log2(1 + distance), spread {:.1} ms\n\
                 peak speed at {:.0} % of the stroke, sideways bow {:.1} % of the distance",
                samples.len(), m.strokes, m.dur_a, m.dur_b, m.dur_sd, m.ttp_mean * 100.0, m.bow_mean.abs() * 100.0
            );
        }
        _ => return Err("commands: status, monitor, record FILE, set KEY VALUE, config, train REC.csv MODEL".into()),
    }
    Ok(())
}

fn main() {
    if let Err(e) = run() {
        eprintln!("app0: {e}");
        std::process::exit(1);
    }
}
