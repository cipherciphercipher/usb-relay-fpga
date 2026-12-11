//! Movement model: learn how real strokes look from recorded reports, and generate
//! strokes of the same kind.
//!
//! A stroke is a run of reports with movement, ended by 30 ms without any.  Each stroke
//! is reduced to a handful of numbers (`Features`).  `Model::train` keeps what is needed
//! to make new strokes with similar numbers: how long a stroke of a given distance
//! takes, how the speed rises and falls along it, how far it bows away from the straight
//! line, and how much it wobbles.

use crate::record::Sample;
use crate::rng::Rng;
use std::f64::consts::PI;

pub const IDLE_GAP_US: u64 = 30_000;
pub const MIN_REPORTS: usize = 4;
pub const MIN_COUNTS: f64 = 5.0;
pub const BINS: usize = 32;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Which {
    /// What the mouse itself reported: observed minus added.
    Real,
    /// What the FPGA added.
    Added,
}

#[derive(Clone, Debug, Default)]
pub struct Stroke {
    /// Time of each report, microseconds.
    pub t: Vec<u64>,
    /// Movement in each report, counts.
    pub d: Vec<(i32, i32)>,
}

/// Split a recording into strokes.
pub fn strokes(samples: &[Sample], which: Which) -> Vec<Stroke> {
    let mut out = Vec::new();
    let mut cur = Stroke::default();
    let mut last = 0u64;
    let close = |cur: &mut Stroke, out: &mut Vec<Stroke>| {
        let s = std::mem::take(cur);
        let (x, y) = s.d.iter().fold((0i64, 0i64), |a, d| (a.0 + d.0 as i64, a.1 + d.1 as i64));
        if s.d.len() >= MIN_REPORTS && ((x * x + y * y) as f64).sqrt() >= MIN_COUNTS {
            out.push(s);
        }
    };
    for s in samples {
        let m = match which {
            Which::Real => s.real(),
            Which::Added => (s.add_dx, s.add_dy),
        };
        if m == (0, 0) {
            continue;
        }
        // time going back means another recording starts here (two files joined): that
        // ends the stroke as a gap does, so the times inside a stroke never go back
        if !cur.d.is_empty() && (s.t_us < last || s.t_us - last >= IDLE_GAP_US) {
            close(&mut cur, &mut out);
        }
        cur.t.push(s.t_us);
        cur.d.push(m);
        last = s.t_us;
    }
    close(&mut cur, &mut out);
    out
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Features {
    pub distance: f64,     // start to end, counts
    pub duration_ms: f64,  // first to last report
    pub peak_speed: f64,   // counts per ms
    pub mean_speed: f64,   // path length / duration
    pub time_to_peak: f64, // 0..1
    pub straightness: f64, // distance / path length, 1 = straight
    pub bow: f64,          // largest sideways deviation / distance, signed
    pub jitter: f64,       // RMS second difference of the sideways deviation, counts
    pub interval_spread: f64, // SD of the report intervals / their mean
}

pub const FEATURE_NAMES: [&str; 9] = [
    "distance", "duration_ms", "peak_speed", "mean_speed", "time_to_peak", "straightness", "bow",
    "jitter", "interval_spread",
];

impl Features {
    pub fn values(&self) -> [f64; 9] {
        [
            self.distance, self.duration_ms, self.peak_speed, self.mean_speed, self.time_to_peak,
            self.straightness, self.bow, self.jitter, self.interval_spread,
        ]
    }
}

fn mean_sd(v: &[f64]) -> (f64, f64) {
    if v.is_empty() {
        return (0.0, 0.0);
    }
    let m = v.iter().sum::<f64>() / v.len() as f64;
    let var = v.iter().map(|x| (x - m) * (x - m)).sum::<f64>() / v.len().max(2).saturating_sub(1) as f64;
    (m, var.sqrt())
}

impl Stroke {
    /// Positions after each report, starting from (0, 0) before the first.
    fn path(&self) -> Vec<(f64, f64)> {
        let mut p = Vec::with_capacity(self.d.len() + 1);
        let (mut x, mut y) = (0.0, 0.0);
        p.push((x, y));
        for d in &self.d {
            x += d.0 as f64;
            y += d.1 as f64;
            p.push((x, y));
        }
        p
    }

    /// Sideways distance of each position from the straight line start-to-end.
    fn sideways(&self) -> (Vec<f64>, f64) {
        let p = self.path();
        let (ex, ey) = *p.last().unwrap();
        let dist = (ex * ex + ey * ey).sqrt().max(1e-9);
        (p.iter().map(|&(x, y)| (x * ey - y * ex) / dist).collect(), dist)
    }

    pub fn features(&self) -> Features {
        let n = self.d.len();
        let (side, dist) = self.sideways();
        let path_len: f64 = self.d.iter().map(|d| ((d.0 * d.0 + d.1 * d.1) as f64).sqrt()).sum();
        let dur_us = (self.t[n - 1] - self.t[0]) as f64;
        let iv: Vec<f64> = self.t.windows(2).map(|w| (w[1] - w[0]) as f64).collect();
        let (iv_mean, iv_sd) = mean_sd(&iv);
        // speed of report k = its length / the interval before it (the first report uses
        // the mean interval)
        let mut peak = 0.0;
        let mut peak_t = 0.0;
        for k in 0..n {
            let dt = if k == 0 { iv_mean } else { iv[k - 1] }.max(1.0);
            let v = ((self.d[k].0 * self.d[k].0 + self.d[k].1 * self.d[k].1) as f64).sqrt() / (dt / 1000.0);
            if v > peak {
                peak = v;
                peak_t = (self.t[k] - self.t[0]) as f64;
            }
        }
        let bow = side.iter().cloned().fold(0.0f64, |a, s| if s.abs() > a.abs() { s } else { a }) / dist;
        let dd: Vec<f64> = side.windows(3).map(|w| w[2] - 2.0 * w[1] + w[0]).collect();
        let jitter = if dd.is_empty() { 0.0 } else { (dd.iter().map(|x| x * x).sum::<f64>() / dd.len() as f64).sqrt() };
        Features {
            distance: dist,
            duration_ms: dur_us / 1000.0,
            peak_speed: peak,
            mean_speed: path_len / (dur_us / 1000.0).max(1e-6),
            time_to_peak: if dur_us > 0.0 { peak_t / dur_us } else { 0.5 },
            straightness: dist / path_len.max(1e-9),
            bow,
            jitter,
            interval_spread: if iv_mean > 0.0 { iv_sd / iv_mean } else { 0.0 },
        }
    }

    /// Share of the stroke's path covered in each of `BINS` equal slices of its time.
    fn profile(&self) -> [f64; BINS] {
        let mut p = [0.0; BINS];
        let n = self.d.len();
        let dur = (self.t[n - 1] - self.t[0]).max(1) as f64;
        let mut total = 0.0;
        for k in 0..n {
            let len = ((self.d[k].0 * self.d[k].0 + self.d[k].1 * self.d[k].1) as f64).sqrt();
            let f = (self.t[k] - self.t[0]) as f64 / dur;
            let b = ((f * BINS as f64) as usize).min(BINS - 1);
            p[b] += len;
            total += len;
        }
        if total > 0.0 {
            for v in &mut p {
                *v /= total;
            }
        }
        p
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Model {
    pub strokes: usize,
    /// duration_ms = dur_a + dur_b * log2(1 + distance), residual SD dur_sd
    pub dur_a: f64,
    pub dur_b: f64,
    pub dur_sd: f64,
    pub profile: [f64; BINS],
    pub ttp_mean: f64,
    pub ttp_sd: f64,
    pub bow_mean: f64,
    pub bow_sd: f64,
    /// Mean jitter of the training strokes (what generated strokes should measure).
    pub jitter_sd: f64,
    /// Spread of the sideways noise put into each generated report.  Fitted by trial:
    /// see `calibrate`.
    pub wobble: f64,
    /// Where generated strokes put their speed peak (mean and spread, 0..1).  Fitted by
    /// trial so that the peak *measured* on generated strokes matches ttp_mean / ttp_sd.
    pub peak_mean: f64,
    pub peak_sd: f64,
    /// Stroke distances seen in training: mean and spread of ln(distance).
    pub dist_mu: f64,
    pub dist_sd: f64,
}

impl Model {
    pub fn train(strokes: &[Stroke]) -> Result<Model, String> {
        if strokes.len() < 5 {
            return Err(format!("{} strokes recorded; at least 5 are needed", strokes.len()));
        }
        let f: Vec<Features> = strokes.iter().map(|s| s.features()).collect();
        // least squares: duration against log2(1 + distance)
        let xs: Vec<f64> = f.iter().map(|v| (1.0 + v.distance).log2()).collect();
        let ys: Vec<f64> = f.iter().map(|v| v.duration_ms).collect();
        let n = xs.len() as f64;
        let (mx, my) = (xs.iter().sum::<f64>() / n, ys.iter().sum::<f64>() / n);
        let sxx: f64 = xs.iter().map(|x| (x - mx) * (x - mx)).sum();
        let sxy: f64 = xs.iter().zip(&ys).map(|(x, y)| (x - mx) * (y - my)).sum();
        let b = if sxx > 1e-9 { sxy / sxx } else { 0.0 };
        let a = my - b * mx;
        let res: Vec<f64> = xs.iter().zip(&ys).map(|(x, y)| y - (a + b * x)).collect();
        let mut profile = [0.0; BINS];
        for s in strokes {
            let p = s.profile();
            for i in 0..BINS {
                profile[i] += p[i] / strokes.len() as f64;
            }
        }
        let (ttp_mean, ttp_sd) = mean_sd(&f.iter().map(|v| v.time_to_peak).collect::<Vec<_>>());
        let (bow_mean, bow_sd) = mean_sd(&f.iter().map(|v| v.bow).collect::<Vec<_>>());
        let jit: Vec<f64> = f.iter().map(|v| v.jitter).collect();
        let jitter_sd = jit.iter().sum::<f64>() / jit.len() as f64;
        let (dist_mu, dist_sd) = mean_sd(&f.iter().map(|v| v.distance.ln()).collect::<Vec<_>>());
        let iv = {
            let mut v: Vec<u64> = strokes.iter().flat_map(|s| s.t.windows(2).map(|w| w[1] - w[0])).collect();
            v.sort();
            v.get(v.len() / 2).copied().unwrap_or(1000).clamp(100, 20_000) as u32
        };
        let targets: Vec<(i32, i32)> = strokes
            .iter()
            .map(|s| s.d.iter().fold((0, 0), |a, d| (a.0 + d.0, a.1 + d.1)))
            .collect();
        let mut m = Model {
            strokes: strokes.len(),
            dur_a: a,
            dur_b: b,
            dur_sd: mean_sd(&res).1,
            profile,
            ttp_mean,
            ttp_sd,
            bow_mean,
            bow_sd,
            jitter_sd,
            // independent noise of spread w gives a jitter of sqrt(6) * w, and rounding
            // to whole counts adds 1/12 to w squared: a first guess
            wobble: (jitter_sd * jitter_sd / 6.0 - 1.0 / 12.0).max(0.0).sqrt(),
            peak_mean: ttp_mean,
            peak_sd: ttp_sd,
            dist_mu,
            dist_sd,
        };
        m.calibrate(&targets, iv);
        Ok(m)
    }

    /// Fit the sideways noise by trial: make strokes to the training strokes' own
    /// targets, measure their jitter the same way the training strokes were measured,
    /// and correct the noise until the two agree.
    fn calibrate(&mut self, targets: &[(i32, i32)], interval_us: u32) {
        for round in 0..8 {
            let mut rng = Rng::new(0xC0FFEE + round);
            let mut sum = 0.0;
            let mut n = 0;
            let mut ttp = Vec::new();
            for rep in 0..(400 / targets.len().max(1) + 1) {
                for (i, t) in targets.iter().enumerate() {
                    let steps = self.generate(t.0, t.1, interval_us, &mut rng);
                    let s = steps_to_stroke(&steps, interval_us as u64, (rep * targets.len() + i) as u64);
                    if s.d.len() >= MIN_REPORTS {
                        let f = s.features();
                        sum += f.jitter;
                        ttp.push(f.time_to_peak);
                        n += 1;
                    }
                }
            }
            if n == 0 {
                return;
            }
            let got = sum / n as f64;
            let w2 = self.wobble * self.wobble + (self.jitter_sd * self.jitter_sd - got * got) / 6.0;
            self.wobble = w2.max(0.0).sqrt();
            let (tm, ts) = mean_sd(&ttp);
            self.peak_mean = (self.peak_mean + 0.7 * (self.ttp_mean - tm)).clamp(0.1, 0.9);
            let v = self.peak_sd * self.peak_sd + 0.7 * (self.ttp_sd * self.ttp_sd - ts * ts);
            self.peak_sd = v.max(0.0).sqrt();
        }
    }

    /// A target like the training strokes': any direction, a distance drawn from the
    /// distances seen in training.
    pub fn random_target(&self, rng: &mut Rng) -> (i32, i32) {
        loop {
            let d = (self.dist_mu + self.dist_sd * rng.normal()).exp().clamp(MIN_COUNTS, 4000.0);
            let a = rng.range(0.0, 2.0 * PI);
            let p = ((d * a.cos()).round() as i32, (d * a.sin()).round() as i32);
            if p != (0, 0) {
                return p;
            }
        }
    }

    pub fn to_text(&self) -> String {
        let mut s = String::from("# movement model, relaylink\n");
        let mut kv = |k: &str, v: f64| s.push_str(&format!("{k}={v}\n"));
        kv("strokes", self.strokes as f64);
        kv("dur_a", self.dur_a);
        kv("dur_b", self.dur_b);
        kv("dur_sd", self.dur_sd);
        kv("ttp_mean", self.ttp_mean);
        kv("ttp_sd", self.ttp_sd);
        kv("bow_mean", self.bow_mean);
        kv("bow_sd", self.bow_sd);
        kv("jitter_sd", self.jitter_sd);
        kv("wobble", self.wobble);
        kv("peak_mean", self.peak_mean);
        kv("peak_sd", self.peak_sd);
        kv("dist_mu", self.dist_mu);
        kv("dist_sd", self.dist_sd);
        s.push_str("profile=");
        s.push_str(&self.profile.iter().map(|v| v.to_string()).collect::<Vec<_>>().join(" "));
        s.push('\n');
        s
    }

    pub fn from_text(text: &str) -> Result<Model, String> {
        let mut m = Model {
            strokes: 0, dur_a: 0.0, dur_b: 0.0, dur_sd: 0.0, profile: [1.0 / BINS as f64; BINS],
            ttp_mean: 0.5, ttp_sd: 0.0, bow_mean: 0.0, bow_sd: 0.0, jitter_sd: 0.0, wobble: 0.0,
            peak_mean: 0.5, peak_sd: 0.0,
            dist_mu: 5.0, dist_sd: 0.7,
        };
        let mut seen = 0;
        for line in text.lines() {
            let line = line.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let (k, v) = line.split_once('=').ok_or_else(|| format!("bad line: {line}"))?;
            let num = |v: &str| v.trim().parse::<f64>().map_err(|_| format!("bad number in: {line}"));
            match k.trim() {
                "strokes" => m.strokes = num(v)? as usize,
                "dur_a" => m.dur_a = num(v)?,
                "dur_b" => m.dur_b = num(v)?,
                "dur_sd" => m.dur_sd = num(v)?,
                "ttp_mean" => m.ttp_mean = num(v)?,
                "ttp_sd" => m.ttp_sd = num(v)?,
                "bow_mean" => m.bow_mean = num(v)?,
                "bow_sd" => m.bow_sd = num(v)?,
                "jitter_sd" => m.jitter_sd = num(v)?,
                "wobble" => m.wobble = num(v)?,
                "peak_mean" => m.peak_mean = num(v)?,
                "peak_sd" => m.peak_sd = num(v)?,
                "dist_mu" => m.dist_mu = num(v)?,
                "dist_sd" => m.dist_sd = num(v)?,
                "profile" => {
                    let p: Vec<f64> = v.split_whitespace().map(num).collect::<Result<_, _>>()?;
                    if p.len() != BINS {
                        return Err(format!("profile has {} values, expected {BINS}", p.len()));
                    }
                    m.profile.copy_from_slice(&p);
                }
                other => return Err(format!("unknown key: {other}")),
            }
            seen += 1;
        }
        if seen < 15 {
            return Err("model file is incomplete".into());
        }
        Ok(m)
    }

    pub fn save(&self, path: &str) -> std::io::Result<()> {
        std::fs::write(path, self.to_text())
    }

    pub fn load(path: &str) -> Result<Model, String> {
        Model::from_text(&std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?)
    }

    /// Share of the path covered by time fraction `u` of the learned profile.
    fn progress(&self, u: f64) -> f64 {
        let x = u.clamp(0.0, 1.0) * BINS as f64;
        let i = (x as usize).min(BINS - 1);
        self.profile[..i].iter().sum::<f64>() + self.profile[i] * (x - i as f64)
    }

    /// One stroke from (0, 0) to (dx, dy): the movement for each report, `interval_us`
    /// apart.  The steps always sum to exactly (dx, dy).
    pub fn generate(&self, dx: i32, dy: i32, interval_us: u32, rng: &mut Rng) -> Vec<(i32, i32)> {
        if dx == 0 && dy == 0 {
            return Vec::new();
        }
        let dist = ((dx as f64).powi(2) + (dy as f64).powi(2)).sqrt();
        let dur_ms = (self.dur_a + self.dur_b * (1.0 + dist).log2() + self.dur_sd * rng.normal()).max(1.0);
        let n = ((dur_ms * 1000.0 / interval_us.max(1) as f64).round() as usize).max(2) + 1;
        // move the profile's own peak to where this stroke's peak is to be
        let peak0 = (self.profile.iter().enumerate().fold((0, 0.0), |a, (i, v)| if *v > a.1 { (i, *v) } else { a }).0
            as f64
            + 0.5)
            / BINS as f64;
        let peak = (self.peak_mean + self.peak_sd * rng.normal()).clamp(0.1, 0.9);
        let warp = |tau: f64| {
            if tau < peak { tau / peak * peak0 } else { peak0 + (tau - peak) / (1.0 - peak) * (1.0 - peak0) }
        };
        let bow = (self.bow_mean + self.bow_sd * rng.normal()) * dist;
        let (ux, uy) = (dx as f64 / dist, dy as f64 / dist);
        let (px, py) = (uy, -ux); // sideways, the sign convention of Stroke::sideways
        let mut out = Vec::with_capacity(n);
        let (mut qx, mut qy) = (0i64, 0i64);
        // wobble: independent sideways noise in each report
        let wob_sd = self.wobble;
        for k in 1..=n {
            let s = if k == n { 1.0 } else { self.progress(warp(k as f64 / n as f64)) };
            let wob = if k == n { 0.0 } else { wob_sd * rng.normal() };
            let side = bow * (PI * s).sin() + wob;
            let x = s * dx as f64 + px * side;
            let y = s * dy as f64 + py * side;
            let (rx, ry) = if k == n { (dx as i64, dy as i64) } else { (x.round() as i64, y.round() as i64) };
            out.push(((rx - qx) as i32, (ry - qy) as i32));
            qx = rx;
            qy = ry;
        }
        out
    }
}

/// Recorded-looking samples from generated steps, for tests and for checking a model
/// against itself.
pub fn steps_to_stroke(steps: &[(i32, i32)], interval_us: u64, t0: u64) -> Stroke {
    let mut s = Stroke::default();
    for (k, d) in steps.iter().enumerate() {
        if *d != (0, 0) {
            s.t.push(t0 + k as u64 * interval_us);
            s.d.push(*d);
        }
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A stand-in for a hand: smooth speed curve, a bow to one side, a little noise.
    fn hand(dx: f64, dy: f64, rng: &mut Rng, t0: u64) -> Vec<Sample> {
        let dist = (dx * dx + dy * dy).sqrt();
        let dur_ms = 60.0 + 45.0 * (1.0 + dist).log2() + 12.0 * rng.normal();
        let n = dur_ms.max(8.0) as usize;
        let bow = (0.04 + 0.03 * rng.normal()) * dist;
        let (ux, uy) = (dx / dist, dy / dist);
        let mut out = Vec::new();
        let (mut qx, mut qy) = (0i64, 0i64);
        for k in 1..=n {
            let tau = k as f64 / n as f64;
            let s = 10.0 * tau.powi(3) - 15.0 * tau.powi(4) + 6.0 * tau.powi(5);
            let side = bow * (PI * s).sin() + if k == n { 0.0 } else { 0.4 * rng.normal() };
            let (x, y) = (s * dx + uy * side, s * dy - ux * side);
            let (rx, ry) = (x.round() as i64, y.round() as i64);
            out.push(Sample { t_us: t0 + k as u64 * 1000, dx: (rx - qx) as i32, dy: (ry - qy) as i32, ..Default::default() });
            qx = rx;
            qy = ry;
        }
        out
    }

    fn recording(seed: u64, count: usize) -> Vec<Sample> {
        let mut rng = Rng::new(seed);
        let mut out = Vec::new();
        let mut t = 0u64;
        for _ in 0..count {
            let (dx, dy) = (rng.range(-600.0, 600.0), rng.range(-400.0, 400.0));
            if dx.abs() + dy.abs() < 40.0 {
                continue;
            }
            let s = hand(dx, dy, &mut rng, t);
            t = s.last().unwrap().t_us + 200_000;
            out.extend(s);
        }
        out
    }

    #[test]
    fn strokes_are_split_at_idle_gaps_and_added_is_kept_apart() {
        let mut rec = recording(1, 30);
        let real = strokes(&rec, Which::Real);
        assert!(real.len() >= 25, "{}", real.len());
        assert!(strokes(&rec, Which::Added).is_empty());
        // movement the FPGA added does not count as the mouse's own
        for s in rec.iter_mut().take(50) {
            s.dx += 3;
            s.add_dx = 3;
        }
        let again = strokes(&rec, Which::Real);
        assert_eq!(again.len(), real.len());
        assert_eq!(again[0].d, real[0].d);
    }

    #[test]
    fn time_going_back_ends_the_stroke() {
        // two recordings joined into one: the second starts its clock at 0 again
        let one = recording(1, 20);
        let mut joined = one.clone();
        joined.extend(one.iter().cloned());
        let apart = strokes(&one, Which::Real);
        let all = strokes(&joined, Which::Real);
        assert_eq!(all.len(), 2 * apart.len());
        for s in &all {
            assert!(s.t.windows(2).all(|w| w[0] <= w[1]), "{:?}", s.t);
            assert!(s.features().duration_ms < 2000.0);
        }
        let m = Model::train(&all).unwrap();
        assert!(m.dur_b > 10.0 && m.dur_b < 100.0, "{}", m.dur_b);
    }

    #[test]
    fn features_of_a_straight_even_stroke() {
        let s = Stroke { t: (0..11).map(|k| k * 1000).collect(), d: vec![(3, 4); 11] };
        let f = s.features();
        assert!((f.distance - 55.0).abs() < 1e-9);
        assert!((f.duration_ms - 10.0).abs() < 1e-9);
        assert!((f.straightness - 1.0).abs() < 1e-9);
        assert!(f.bow.abs() < 1e-9 && f.jitter < 1e-9 && f.interval_spread < 1e-9);
        assert!((f.peak_speed - 5.0).abs() < 1e-9);
    }

    #[test]
    fn model_round_trips_through_text() {
        let m = Model::train(&strokes(&recording(2, 60), Which::Real)).unwrap();
        let back = Model::from_text(&m.to_text()).unwrap();
        assert_eq!(m, back);
        assert!(Model::from_text("dur_a=1\n").is_err());
    }

    #[test]
    fn generated_strokes_end_exactly_on_target_and_look_like_the_training_set() {
        let real = strokes(&recording(3, 200), Which::Real);
        let m = Model::train(&real).unwrap();
        assert!(m.dur_b > 20.0 && m.dur_b < 70.0, "{}", m.dur_b);
        let mut rng = Rng::new(9);
        let mut made = Vec::new();
        for _ in 0..200 {
            let (dx, dy) = (rng.range(-600.0, 600.0) as i32, rng.range(-400.0, 400.0) as i32);
            if dx.abs() + dy.abs() < 40 {
                continue;
            }
            let steps = m.generate(dx, dy, 1000, &mut rng);
            let sum = steps.iter().fold((0, 0), |a, d| (a.0 + d.0, a.1 + d.1));
            assert_eq!(sum, (dx, dy));
            made.push(steps_to_stroke(&steps, 1000, 0));
        }
        // 8000 reports a second: same target, more and smaller steps
        let steps = m.generate(300, -200, 125, &mut rng);
        assert_eq!(steps.iter().fold((0, 0), |a, d| (a.0 + d.0, a.1 + d.1)), (300, -200));
        assert!(steps.len() > 400);
        let avg = |v: &[Stroke], f: fn(&Features) -> f64| v.iter().map(|s| f(&s.features())).sum::<f64>() / v.len() as f64;
        let (a, b) = (avg(&real, |f| f.duration_ms), avg(&made, |f| f.duration_ms));
        assert!((a - b).abs() < 0.15 * a, "duration {a} vs {b}");
        let (a, b) = (avg(&real, |f| f.straightness), avg(&made, |f| f.straightness));
        assert!((a - b).abs() < 0.05, "straightness {a} vs {b}");
        let (a, b) = (avg(&real, |f| f.time_to_peak), avg(&made, |f| f.time_to_peak));
        assert!((a - b).abs() < 0.12, "time to peak {a} vs {b}");
    }
}
