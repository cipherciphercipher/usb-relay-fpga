//! Checking added input against what was recorded.
//!
//! Two checks:
//!
//! - delivery: everything app1 sent arrived in the reports the PC accepted, once.  The
//!   FPGA may put two steps into one report or spread a large step over several, so the
//!   check is on the running totals, not step against step.
//! - likeness: the strokes that were added look like the strokes the hand made.  Each
//!   feature's distribution is compared with a two-sample Kolmogorov-Smirnov test.

use crate::motion::{Features, FEATURE_NAMES};
use crate::record::Sample;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Delivery {
    pub sent_steps: usize,
    pub sent: (i64, i64),
    pub added_reports: usize,
    pub added: (i64, i64),
    /// Reports the FPGA made itself because the mouse was idle.
    pub made_reports: usize,
    /// Largest distance the recorded total ever ran ahead of what had been sent so far
    /// (more than a step ahead means something was added twice).
    pub worst_ahead: f64,
}

impl Delivery {
    pub fn missing(&self) -> (i64, i64) {
        (self.sent.0 - self.added.0, self.sent.1 - self.added.1)
    }
    pub fn exact(&self) -> bool {
        self.missing() == (0, 0)
    }
    pub fn summary(&self) -> String {
        let m = self.missing();
        format!(
            "sent {} steps, total ({}, {})\nrecorded in {} reports ({} made by the FPGA), total ({}, {})\n{}",
            self.sent_steps, self.sent.0, self.sent.1, self.added_reports, self.made_reports,
            self.added.0, self.added.1,
            if self.exact() { "delivery: exact".to_string() } else { format!("delivery: NOT exact, missing ({}, {})", m.0, m.1) }
        )
    }
}

/// `sent`: app1's log, one (move number, dx, dy) per step.  `samples`: app0's recording.
pub fn delivery(sent: &[(u32, i32, i32)], samples: &[Sample]) -> Delivery {
    let mut d = Delivery { sent_steps: sent.len(), ..Default::default() };
    for s in sent {
        d.sent.0 += s.1 as i64;
        d.sent.1 += s.2 as i64;
    }
    let total = d.sent;
    for s in samples {
        if s.add_dx == 0 && s.add_dy == 0 {
            continue;
        }
        d.added_reports += 1;
        d.made_reports += s.synth as usize;
        d.added.0 += s.add_dx as i64;
        d.added.1 += s.add_dy as i64;
        // how far past the final total, along each axis
        let over = |got: i64, want: i64| if want >= 0 { (got - want).max(0) } else { (want - got).max(0) };
        let a = (over(d.added.0, total.0) as f64).hypot(over(d.added.1, total.1) as f64);
        d.worst_ahead = d.worst_ahead.max(a);
    }
    d
}

/// Two-sample Kolmogorov-Smirnov: the largest gap between the two distributions and the
/// chance of a gap at least that large if both came from the same source.
pub fn ks(a: &[f64], b: &[f64]) -> (f64, f64) {
    if a.is_empty() || b.is_empty() {
        return (1.0, 0.0);
    }
    let mut x = a.to_vec();
    let mut y = b.to_vec();
    x.sort_by(|p, q| p.partial_cmp(q).unwrap());
    y.sort_by(|p, q| p.partial_cmp(q).unwrap());
    let (mut i, mut j, mut d) = (0, 0, 0.0f64);
    while i < x.len() && j < y.len() {
        let v = x[i].min(y[j]);
        while i < x.len() && x[i] <= v {
            i += 1;
        }
        while j < y.len() && y[j] <= v {
            j += 1;
        }
        d = d.max((i as f64 / x.len() as f64 - j as f64 / y.len() as f64).abs());
    }
    let ne = (x.len() * y.len()) as f64 / (x.len() + y.len()) as f64;
    let lam = (ne.sqrt() + 0.12 + 0.11 / ne.sqrt()) * d;
    // no gap to speak of: the chance is 1, and the series below does not settle there
    // (with no gap at all its terms cancel to 0)
    if lam < 0.05 {
        return (d, 1.0);
    }
    let mut p = 0.0;
    for k in 1..=100 {
        let term = 2.0 * (-2.0 * (k * k) as f64 * lam * lam).exp();
        p += if k % 2 == 1 { term } else { -term };
        if term < 1e-12 {
            break;
        }
    }
    (d, p.clamp(0.0, 1.0))
}

#[derive(Clone, Debug)]
pub struct Likeness {
    /// (feature, D, p), one per feature.
    pub rows: Vec<(&'static str, f64, f64)>,
    pub real_strokes: usize,
    pub added_strokes: usize,
}

impl Likeness {
    pub fn worst(&self) -> (&'static str, f64, f64) {
        self.rows.iter().cloned().fold(("", 0.0, 1.0), |a, r| if r.2 < a.2 { r } else { a })
    }
    /// No feature tells the two apart at the 5 % level.
    pub fn alike(&self) -> bool {
        self.real_strokes >= 5 && self.added_strokes >= 5 && self.rows.iter().all(|r| r.2 > 0.05)
    }
    pub fn summary(&self) -> String {
        let mut s = format!("{} real strokes, {} added strokes\n", self.real_strokes, self.added_strokes);
        s.push_str("feature            D      p\n");
        for (n, d, p) in &self.rows {
            s.push_str(&format!("{n:<16} {d:6.3} {p:6.3}\n"));
        }
        let w = self.worst();
        s.push_str(&if self.alike() {
            "likeness: no feature tells added strokes from real ones (every p > 0.05)".to_string()
        } else if self.real_strokes < 5 || self.added_strokes < 5 {
            "likeness: not enough strokes to say (5 of each needed)".to_string()
        } else {
            format!("likeness: added strokes differ from real ones, most in {} (p = {:.4})", w.0, w.2)
        });
        s
    }
}

/// `skip`: features left out.  The report-interval spread belongs to the mouse and the
/// PC's polling, not to the movement.
pub fn compare(real: &[Features], added: &[Features], skip: &[&str]) -> Likeness {
    let mut rows = Vec::new();
    for (i, name) in FEATURE_NAMES.iter().enumerate() {
        if skip.contains(name) {
            continue;
        }
        let a: Vec<f64> = real.iter().map(|f| f.values()[i]).collect();
        let b: Vec<f64> = added.iter().map(|f| f.values()[i]).collect();
        let (d, p) = ks(&a, &b);
        rows.push((*name, d, p));
    }
    Likeness { rows, real_strokes: real.len(), added_strokes: added.len() }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rng::Rng;

    #[test]
    fn ks_same_and_different() {
        // same source: p below 0.05 should happen about one time in twenty
        let mut low = 0;
        for seed in 0..60 {
            let mut r = Rng::new(100 + seed);
            let a: Vec<f64> = (0..300).map(|_| r.normal()).collect();
            let b: Vec<f64> = (0..300).map(|_| r.normal()).collect();
            let c: Vec<f64> = (0..300).map(|_| r.normal() + 0.5).collect();
            low += (ks(&a, &b).1 < 0.05) as u32;
            let (d, p) = ks(&a, &c);
            assert!(d > 0.12 && p < 0.01, "{d} {p}");
            assert_eq!(ks(&a, &a).0, 0.0);
        }
        assert!(low <= 8, "{low} of 60 same-source pairs were told apart");
    }

    #[test]
    fn ks_of_equal_samples_is_certain() {
        let mut r = Rng::new(7);
        let a: Vec<f64> = (0..40).map(|_| r.normal()).collect();
        assert_eq!(ks(&a, &a), (0.0, 1.0));
        // every value the same on both sides, as for strokes along one axis
        assert_eq!(ks(&[1.0; 6], &[1.0; 9]), (0.0, 1.0));
        // a set of strokes compared with itself is not told apart on any feature
        let f: Vec<Features> = (0..8)
            .map(|k| Features { distance: 10.0 + k as f64, duration_ms: 50.0, straightness: 1.0, ..Default::default() })
            .collect();
        let like = compare(&f, &f, &[]);
        assert!(like.alike(), "{}", like.summary());
    }

    #[test]
    fn delivery_counts_totals_not_steps() {
        let sent = [(0, 5, -2), (0, 5, -2), (0, 3, 0), (1, -4, 4)];
        let rep = |add_dx, add_dy, synth| Sample { add_dx, add_dy, dx: add_dx + 1, dy: add_dy, synth, ..Default::default() };
        // two steps merged into one report, one report made by the FPGA
        let rec = [rep(10, -4, false), rep(0, 0, false), rep(3, 0, true), rep(-4, 4, false)];
        let d = delivery(&sent, &rec);
        assert!(d.exact() && d.added_reports == 3 && d.made_reports == 1, "{d:?}");
        // one report lost
        let d = delivery(&sent, &rec[..3]);
        assert_eq!(d.missing(), (-4, 4));
        // one step added twice
        let twice = [rep(10, -4, false), rep(3, 0, false), rep(3, 0, false), rep(-4, 4, false)];
        let d = delivery(&sent, &twice);
        assert_eq!(d.missing(), (-3, 0));
        assert!(d.worst_ahead > 0.0);
    }
}
