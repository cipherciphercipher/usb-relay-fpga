//! app1: the adding-input app.  Sends km.* commands to the FPGA, plays moves made from
//! a movement model, and checks what was added against a recording.
//!
//!     app1 [--link tcp:127.0.0.1:7651 | --link COM5] <command>
//!
//!     version                          ask the FPGA who it is
//!     move X Y [--ms N]                move; with --ms, spread over N milliseconds
//!     click BTN | button BTN 0|1       BTN: left right middle side1 side2 or 0..4
//!     curve X Y --model M [--log F]    one stroke from the model
//!     run --model M --count N [--seed S] [--log F]   random strokes with pauses
//!     check REC.csv --log SENT.csv     delivery, and added against real movement
//!
//! A stroke is uploaded to the FPGA's step memory and played there in real time, so its
//! timing does not depend on this PC or on the serial link.

use relaylink::check;
use relaylink::frame::{Demux, Item};
use relaylink::km;
use relaylink::link::{self, Link};
use relaylink::motion::{self, Features, Model, Which};
use relaylink::record;
use relaylink::rng::Rng;
use relaylink::{Args, SIM_APP1};
use std::io::Write;
use std::time::{Duration, Instant};

const STEP_US: u32 = 1000;

/// Longest the FPGA can be busy with one stroke: every step slot at the longest step
/// time is about 8.4 s.
const BUSY_LIMIT: Duration = Duration::from_secs(10);

struct Km {
    link: Box<dyn Link>,
    /// On a serial port the FPGA's frames for app0 come in the same byte stream as the
    /// replies; this takes them out.  Kept between commands: a frame can start behind
    /// one reply and end in front of the next.
    demux: Demux,
}

impl Km {
    fn open(spec: &str) -> Result<Km, String> {
        Km::start(link::open(spec).map_err(|e| format!("cannot open {spec}: {e}"))?)
    }

    /// Take over an open link.  Echo is turned on first: other software may have left
    /// it off, and the FPGA then sends nothing at all for a command without a value,
    /// which here would look like no answer.  km.echo(1) itself is always answered.
    fn start(link: Box<dyn Link>) -> Result<Km, String> {
        let mut k = Km { link, demux: Demux::new() };
        k.cmd(&km::echo(true))?;
        Ok(k)
    }

    /// Send one command and wait for the prompt.  Returns the value line, if any.
    fn cmd(&mut self, text: &str) -> Result<String, String> {
        self.link.send(text.as_bytes()).map_err(|e| format!("send: {e}"))?;
        let mut items = Vec::new();
        let mut buf = [0u8; 1024];
        let end = Instant::now() + Duration::from_secs(2);
        // the prompt has no line end: it is what is left behind the last whole line
        while !self.demux.pending().ends_with(b">>> ") {
            if Instant::now() > end {
                return Err(format!("no answer to {}", text.trim()));
            }
            let n = self.link.recv(&mut buf).map_err(|e| format!("receive: {e}"))?;
            self.demux.push(&buf[..n], &mut items);
        }
        self.demux.clear_pending();
        let sent = text.trim();
        let lines = items.iter().filter_map(|i| match i {
            Item::Text(l) => Some(l.trim()),
            _ => None,
        });
        let value = lines.filter(|l| !l.is_empty() && *l != sent).last().unwrap_or("").to_string();
        if value == "ERR" {
            return Err(format!("the FPGA refused {sent}"));
        }
        Ok(value)
    }

    /// Wait until the FPGA is playing nothing: no curve and no spread move.
    fn wait_idle(&mut self, limit: Duration) -> Result<(), String> {
        let end = Instant::now() + limit;
        while self.cmd(km::playing())? != "0" {
            if Instant::now() > end {
                return Err("the FPGA is still playing an earlier move".into());
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        Ok(())
    }

    /// Upload a stroke and play it; returns when the FPGA has finished.
    fn play(&mut self, steps: &[(i32, i32)]) -> Result<(), String> {
        if steps.len() > km::CURVE_STEPS {
            return Err(format!("stroke of {} steps; the FPGA holds {}", steps.len(), km::CURVE_STEPS));
        }
        // the FPGA takes km.play only while nothing is playing and otherwise drops it
        // without a word, and a curve that is playing reads the step memory the upload
        // writes: so wait first for whatever was started before (a spread move, or a
        // stroke of a program that was stopped half way)
        self.wait_idle(BUSY_LIMIT)?;
        for (i, (dx, dy)) in steps.iter().enumerate() {
            if dx.abs() > km::CURVE_MAX_D || dy.abs() > km::CURVE_MAX_D {
                return Err(format!("step {i} is ({dx}, {dy}); the largest step is {}", km::CURVE_MAX_D));
            }
            self.cmd(&km::curve(i, STEP_US, *dx, *dy))?;
        }
        self.cmd(&km::play(0, steps.len()))?;
        let end = Instant::now() + Duration::from_micros(steps.len() as u64 * STEP_US as u64) + Duration::from_secs(2);
        while self.cmd(km::playing())? != "0" {
            if Instant::now() > end {
                return Err("the FPGA is still playing long after the stroke should have ended".into());
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        Ok(())
    }
}

struct Log(Option<std::io::BufWriter<std::fs::File>>);

impl Log {
    fn open(path: Option<&str>) -> Result<Log, String> {
        let Some(p) = path else { return Ok(Log(None)) };
        let mut f = std::io::BufWriter::new(std::fs::File::create(p).map_err(|e| format!("{p}: {e}"))?);
        writeln!(f, "{}", record::SENT_HEADER).map_err(|e| e.to_string())?;
        Ok(Log(Some(f)))
    }
    fn stroke(&mut self, n: u32, steps: &[(i32, i32)]) -> Result<(), String> {
        if let Some(f) = self.0.as_mut() {
            for (k, (dx, dy)) in steps.iter().enumerate() {
                writeln!(f, "{n},{k},{dx},{dy}").map_err(|e| e.to_string())?;
            }
            f.flush().map_err(|e| e.to_string())?;
        }
        Ok(())
    }
}

/// km.move carries 16 bits a side.  The FPGA cuts a larger value down and answers as
/// usual, so the rest would be lost without a sign: refuse it here instead.
fn check_move(x: i32, y: i32) -> Result<(), String> {
    let ok = -km::MOVE_MAX..=km::MOVE_MAX;
    if !ok.contains(&x) || !ok.contains(&y) {
        return Err(format!("move: X and Y must be within -{0}..{0}", km::MOVE_MAX));
    }
    Ok(())
}

fn run() -> Result<bool, String> {
    let args = Args::parse(std::env::args().skip(1), &["link", "ms", "model", "log", "count", "seed"])?;
    let spec = args.opt("link").unwrap_or(SIM_APP1).to_string();
    let cmd = args.pos.first().map(|s| s.as_str()).unwrap_or("");
    let model = || Model::load(args.opt("model").ok_or("--model MODEL is needed")?);
    match cmd {
        "version" => println!("{}", Km::open(&spec)?.cmd(km::version())?),
        "move" => {
            let (x, y): (i32, i32) = (args.num(1, "X")?, args.num(2, "Y")?);
            check_move(x, y)?;
            let ms: u32 = args.opt_or("ms", 0)?;
            let mut k = Km::open(&spec)?;
            k.cmd(&if ms == 0 { km::mv(x, y) } else { km::mv_spread(x, y, ms) })?;
        }
        "click" | "button" => {
            let b = args.pos.get(1).and_then(|n| km::button_index(n)).ok_or("BTN: left right middle side1 side2 or 0..4")?;
            let mut k = Km::open(&spec)?;
            if cmd == "click" {
                k.cmd(&km::click(b + 1))?;
            } else {
                let down: u8 = args.num(2, "0|1")?;
                k.cmd(&km::button(b, down != 0))?;
            }
        }
        "curve" => {
            let (x, y): (i32, i32) = (args.num(1, "X")?, args.num(2, "Y")?);
            let m = model()?;
            let mut rng = match args.opt("seed") {
                Some(_) => Rng::new(args.opt_or("seed", 1u64)?),
                None => Rng::from_time(),
            };
            let steps = m.generate(x, y, STEP_US, &mut rng);
            let mut log = Log::open(args.opt("log"))?;
            let mut k = Km::open(&spec)?;
            k.play(&steps)?;
            log.stroke(0, &steps)?;
            println!("({x}, {y}) in {} steps, {} ms", steps.len(), steps.len() as u32 * STEP_US / 1000);
        }
        "run" => {
            let m = model()?;
            let count: u32 = args.opt_or("count", 10)?;
            let mut rng = Rng::new(args.opt_or("seed", 1u64)?);
            let mut log = Log::open(args.opt("log"))?;
            let mut k = Km::open(&spec)?;
            let mut total = (0i64, 0i64);
            for n in 0..count {
                let (x, y) = m.random_target(&mut rng);
                let steps = m.generate(x, y, STEP_US, &mut rng);
                k.play(&steps)?;
                log.stroke(n, &steps)?;
                total = (total.0 + x as i64, total.1 + y as i64);
                std::thread::sleep(Duration::from_millis(rng.range(150.0, 400.0) as u64));
            }
            println!("{count} strokes, total ({}, {})", total.0, total.1);
        }
        "check" => {
            let rec = args.pos.get(1).ok_or("check: missing REC.csv")?;
            let samples = record::read_csv(rec).map_err(|e| format!("{rec}: {e}"))?;
            let mut ok = true;
            if let Some(p) = args.opt("log") {
                let sent = record::read_sent(p).map_err(|e| format!("{p}: {e}"))?;
                let d = check::delivery(&sent, &samples);
                println!("{}", d.summary());
                ok = d.exact();
            }
            let feats = |w| motion::strokes(&samples, w).iter().map(|s| s.features()).collect::<Vec<Features>>();
            let like = check::compare(&feats(Which::Real), &feats(Which::Added), &["interval_spread"]);
            println!("{}", like.summary());
            return Ok(ok);
        }
        _ => return Err("commands: version, move X Y, click BTN, button BTN 0|1, curve X Y, run, check REC.csv".into()),
    }
    Ok(true)
}

fn main() {
    match run() {
        Ok(true) => {}
        Ok(false) => std::process::exit(2),
        Err(e) => {
            eprintln!("app1: {e}");
            std::process::exit(1);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use relaylink::frame::{self, t};
    use std::collections::VecDeque;
    use std::sync::{Arc, Mutex};

    /// A link with a stand-in for the FPGA's command decoder behind it: `answer` gets
    /// each command and gives back what the FPGA sends, one entry per read.
    struct Fake {
        rx: VecDeque<Vec<u8>>,
        answer: Box<dyn FnMut(&str) -> Vec<Vec<u8>> + Send>,
    }

    impl Link for Fake {
        fn send(&mut self, b: &[u8]) -> std::io::Result<()> {
            let line = String::from_utf8_lossy(b).trim().to_string();
            self.rx.extend((self.answer)(&line));
            Ok(())
        }
        fn recv(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
            match self.rx.pop_front() {
                Some(c) => {
                    buf[..c.len()].copy_from_slice(&c);
                    Ok(c.len())
                }
                None => {
                    std::thread::sleep(Duration::from_millis(1));
                    Ok(0)
                }
            }
        }
        fn describe(&self) -> String {
            "fake".into()
        }
    }

    fn fake(answer: impl FnMut(&str) -> Vec<Vec<u8>> + Send + 'static) -> Box<dyn Link> {
        Box::new(Fake { rx: VecDeque::new(), answer: Box::new(answer) })
    }

    /// The usual answer to a command without a value: its echo and the prompt.
    fn done(line: &str) -> Vec<u8> {
        format!("{line}\r\n>>> ").into_bytes()
    }

    #[test]
    fn frames_in_the_reply_stream_are_taken_out() {
        let hello = frame::encode(t::HELLO, &[1, 1, 0, 1, 0, 0, 0]);
        let mut carry = Vec::new(); // the end of a frame, sent in front of the next reply
        let mut k = Km::start(fake(move |line| {
            let mut out = std::mem::take(&mut carry);
            match line {
                // a frame in front of a reply that has no echo line
                "km.version()" => {
                    out.extend_from_slice(&hello);
                    out.extend_from_slice(b"km.MAKCU\r\n>>> ");
                }
                // refused, with a frame between the answer and the prompt
                "km.click(9)" => {
                    out.extend_from_slice(b"km.click(9)\r\nERR\r\n");
                    out.extend_from_slice(&hello);
                    out.extend_from_slice(b">>> ");
                }
                // a frame behind the prompt that the read cuts in two
                "km.move(2,2)" => {
                    out.extend(done(line));
                    out.extend_from_slice(&hello[..5]);
                    carry = hello[5..].to_vec();
                }
                "km.play()" => {
                    out.extend_from_slice(b"km.play()\r\n0\r\n>>> ");
                    out.extend_from_slice(&hello);
                }
                // a frame straight behind the prompt, in the same read
                _ => {
                    out.extend(done(line));
                    out.extend_from_slice(&hello);
                }
            }
            vec![out]
        }))
        .unwrap();
        assert_eq!(k.cmd(&km::mv(1, 1)), Ok(String::new()));
        assert_eq!(k.cmd(km::version()), Ok("km.MAKCU".to_string()));
        assert!(k.cmd(&km::click(9)).unwrap_err().contains("refused"));
        assert_eq!(k.cmd(&km::mv(2, 2)), Ok(String::new()));
        assert_eq!(k.cmd(km::playing()), Ok("0".to_string()));
    }

    #[test]
    fn echo_left_off_by_other_software_is_turned_on() {
        // the decoder's rule: with echo off a command without a value gets no answer at
        // all, a value still comes (without the echo line)
        let mut echo = false;
        let mut k = Km::start(fake(move |line| {
            if line == "km.echo(1)" {
                echo = true;
                return vec![done(line)];
            }
            if line == "km.play()" {
                let e = if echo { "km.play()\r\n" } else { "" };
                return vec![format!("{e}0\r\n>>> ").into_bytes()];
            }
            if echo { vec![done(line)] } else { Vec::new() }
        }))
        .unwrap();
        assert_eq!(k.cmd(&km::mv(5, 5)), Ok(String::new()));
        assert_eq!(k.cmd(&km::button(0, true)), Ok(String::new()));
    }

    /// The renderer as the commands see it.
    #[derive(Default)]
    struct Renderer {
        busy_polls: u32, // km.play() answers 1 this many more times
        uploads_while_busy: u32,
        played: u32,
        dropped: u32,
    }

    fn renderer_link(r: &Arc<Mutex<Renderer>>) -> Box<dyn Link> {
        let r = r.clone();
        fake(move |line| {
            let mut r = r.lock().unwrap();
            if line == "km.play()" {
                let busy = r.busy_polls > 0;
                r.busy_polls = r.busy_polls.saturating_sub(1);
                return vec![format!("km.play()\r\n{}\r\n>>> ", busy as u8).into_bytes()];
            }
            if line.starts_with("km.curve(") && r.busy_polls > 0 {
                r.uploads_while_busy += 1;
            }
            if line.starts_with("km.play(") {
                // taken only when idle; otherwise dropped, and answered all the same
                if r.busy_polls > 0 {
                    r.dropped += 1;
                } else {
                    r.played += 1;
                    r.busy_polls = 2;
                }
            }
            vec![done(line)]
        })
    }

    #[test]
    fn a_stroke_waits_for_what_is_still_playing() {
        // a spread move from an earlier command is still being played
        let r = Arc::new(Mutex::new(Renderer { busy_polls: 3, ..Default::default() }));
        let mut k = Km::start(renderer_link(&r)).unwrap();
        k.play(&[(1, 1), (2, -2), (1, 0)]).unwrap();
        // and a second stroke straight after the first
        k.play(&[(4, 4)]).unwrap();
        let r = r.lock().unwrap();
        assert_eq!((r.played, r.dropped, r.uploads_while_busy), (2, 0, 0));
    }

    #[test]
    fn a_renderer_that_never_gets_free_is_an_error() {
        let r = Arc::new(Mutex::new(Renderer { busy_polls: u32::MAX, ..Default::default() }));
        let mut k = Km::start(renderer_link(&r)).unwrap();
        assert!(k.wait_idle(Duration::from_millis(40)).unwrap_err().contains("still playing"));
        assert_eq!(r.lock().unwrap().uploads_while_busy, 0);
    }

    #[test]
    fn move_beyond_what_one_command_carries_is_refused() {
        assert_eq!(check_move(32767, -32767), Ok(()));
        assert_eq!(check_move(0, 0), Ok(()));
        for (x, y) in [(40000, 0), (0, 32768), (-32768, 0), (5, -40000), (i32::MIN, 0)] {
            assert!(check_move(x, y).unwrap_err().contains("32767"), "{x} {y}");
        }
    }
}
