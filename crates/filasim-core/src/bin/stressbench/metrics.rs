// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! The stressbench metric contract: signed peak error with percentiles,
//! ladders with observed order / Richardson limit / GCI (Roache, NASA NPARC
//! procedure), and small statistics helpers. Kept separate on purpose — peak,
//! path-L2 and hot-spot location are DIFFERENT metrics and are never folded
//! into one number (the −2.0 % shell headline was a zero crossing).

/// Three-rung Richardson analysis, `f1` the FINEST.
#[derive(Clone, Copy, Debug)]
pub struct Richardson {
    pub f1: f64,
    pub f2: f64,
    pub f3: f64,
    pub r: f64,
    /// Observed order; NaN when convergence is oscillatory.
    pub p: f64,
    /// Richardson-extrapolated value (NaN when oscillatory).
    pub f_ext: f64,
    /// GCI on the fine pair, relative (Fs = 1.25), as a FRACTION.
    pub gci_fine: f64,
    /// GCI on the coarse pair, relative.
    pub gci_coarse: f64,
    /// GCI₃₂ / (r^p · GCI₂₁) — ≈ 1 in the asymptotic range.
    pub asym: f64,
    pub monotone: bool,
}

pub fn richardson(f1: f64, f2: f64, f3: f64, r: f64) -> Richardson {
    let e21 = f2 - f1;
    let e32 = f3 - f2;
    let ratio = e32 / e21;
    let fs = 1.25;
    if !(ratio.is_finite()) || ratio <= 0.0 {
        // Oscillatory (or exactly converged): no order, no extrapolation. The
        // uncertainty is the two-rung GCI on the FINE pair with the 3.0 safety
        // factor and a conservative assumed order of 1 (r^p − 1 = 1) — the
        // coarse rung of an oscillating ladder says nothing about the fine one.
        return Richardson {
            f1,
            f2,
            f3,
            r,
            p: f64::NAN,
            f_ext: f64::NAN,
            gci_fine: 3.0 * (f1 - f2).abs() / f1.abs().max(1e-300),
            gci_coarse: f64::NAN,
            asym: f64::NAN,
            monotone: false,
        };
    }
    let p = ratio.ln() / r.ln();
    if p <= 0.0 {
        // Monotone but DIVERGING (the differences grow): no extrapolation is
        // meaningful; report like the oscillatory case.
        return Richardson {
            f1,
            f2,
            f3,
            r,
            p,
            f_ext: f64::NAN,
            gci_fine: 3.0 * (f1 - f2).abs() / f1.abs().max(1e-300),
            gci_coarse: f64::NAN,
            asym: f64::NAN,
            monotone: false,
        };
    }
    let rp = r.powf(p);
    let f_ext = f1 + (f1 - f2) / (rp - 1.0);
    let gci_fine = fs * ((f1 - f2) / f1).abs() / (rp - 1.0);
    let gci_coarse = fs * ((f2 - f3) / f2).abs() / (rp - 1.0);
    Richardson {
        f1,
        f2,
        f3,
        r,
        p,
        f_ext,
        gci_fine,
        gci_coarse,
        asym: gci_coarse / (rp * gci_fine),
        monotone: true,
    }
}

impl Richardson {
    /// The value to quote as the reference: the extrapolated limit when
    /// monotone, else the finest rung.
    pub fn best(&self) -> f64 {
        if self.f_ext.is_finite() {
            self.f_ext
        } else {
            self.f1
        }
    }
    /// Relative uncertainty of [`best`](Self::best) as a fraction.
    pub fn uncertainty(&self) -> f64 {
        self.gci_fine
    }
}

/// Observed order and limit of a GENERAL ladder (coarse → fine, ratio r),
/// using its last three rungs. `None` when fewer than three rungs.
pub fn ladder_tail(f: &[f64], r: f64) -> Option<Richardson> {
    let k = f.len();
    (k >= 3).then(|| richardson(f[k - 1], f[k - 2], f[k - 3], r))
}

/// Sorted-copy percentile (nearest-rank on the ascending list), finite only.
pub fn percentile(v: &[f64], q: f64) -> f64 {
    let mut s: Vec<f64> = v.iter().copied().filter(|x| x.is_finite()).collect();
    if s.is_empty() {
        return f64::NAN;
    }
    s.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let i = ((s.len() as f64 * q) as usize).min(s.len() - 1);
    s[i]
}

pub fn max_finite(v: &[f64]) -> f64 {
    v.iter().copied().filter(|x| x.is_finite()).fold(f64::NAN, |m, x| if m.is_nan() || x > m { x } else { m })
}

/// Signed relative error in percent.
pub fn pct(v: f64, reference: f64) -> f64 {
    (v - reference) / reference * 100.0
}

/// RMS of a set of values (NaNs skipped).
pub fn rms(v: &[f64]) -> f64 {
    let s: Vec<f64> = v.iter().copied().filter(|x| x.is_finite()).collect();
    if s.is_empty() {
        return f64::NAN;
    }
    (s.iter().map(|x| x * x).sum::<f64>() / s.len() as f64).sqrt()
}

/// FNV-1a over the raw bits of a slice — the determinism hash.
pub fn hash_f32(v: &[f32]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for x in v {
        for b in x.to_bits().to_le_bytes() {
            h ^= b as u64;
            h = h.wrapping_mul(0x0100_0000_01b3);
        }
    }
    h
}

/// Format a Richardson row compactly for the result tables.
pub fn fmt_rich(r: &Richardson) -> String {
    if r.monotone {
        format!(
            "p={:.2} f_ext={:.4} GCI={:.3}% asym={:.3}",
            r.p,
            r.f_ext,
            100.0 * r.gci_fine,
            r.asym
        )
    } else {
        let kind = if r.p.is_finite() && r.p <= 0.0 { "DIVERGENT" } else { "OSCILLATORY" };
        format!("{kind} f1={:.5} (fine-pair GCI, Fs=3, p=1: {:.4}%)", r.f1, 100.0 * r.gci_fine)
    }
}
