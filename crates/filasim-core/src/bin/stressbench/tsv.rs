// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! The regbench TSV contract, verbatim in behaviour: `name\tvalue\tQ|I`
//! lines; `--save` writes them, `--check` FAILS on a Q row that drifted past
//! the tolerance and only reports I rows. stressbench starts with I rows only
//! — accuracy numbers graduate to Q once a method ships (report, harness §).
//!
//! Unlike regbench, `--save` MERGES into an existing file (rows from other
//! commands are kept, rows produced now are replaced), because stressbench
//! commands run separately and each owns its own row prefix.

#[derive(Clone, Copy, PartialEq)]
pub enum Kind {
    Quality,
    Info,
}

pub struct Rows {
    pub rows: Vec<(String, f64, Kind)>,
}

impl Rows {
    pub fn new() -> Self {
        Self { rows: Vec::new() }
    }
    pub fn i(&mut self, name: &str, v: f64) {
        self.rows.push((name.to_string(), v, Kind::Info));
    }
    #[allow(dead_code)]
    pub fn q(&mut self, name: &str, v: f64) {
        self.rows.push((name.to_string(), v, Kind::Quality));
    }

    pub fn save(&self, path: &str) {
        let mut merged: Vec<(String, String, String)> = Vec::new();
        if let Ok(text) = std::fs::read_to_string(path) {
            for line in text.lines() {
                if line.starts_with('#') || line.trim().is_empty() {
                    continue;
                }
                let p: Vec<&str> = line.split('\t').collect();
                if p.len() >= 3 && !self.rows.iter().any(|(n, ..)| n == p[0]) {
                    merged.push((p[0].into(), p[1].into(), p[2].into()));
                }
            }
        }
        for (n, v, k) in &self.rows {
            let k = if *k == Kind::Quality { "Q" } else { "I" };
            merged.push((n.clone(), format!("{v}"), k.into()));
        }
        merged.sort_by(|a, b| a.0.cmp(&b.0));
        let mut out = String::from("# stressbench baseline — name\\tvalue\\tQ|I\n");
        for (n, v, k) in &merged {
            out.push_str(&format!("{n}\t{v}\t{k}\n"));
        }
        std::fs::write(path, out).expect("write baseline");
        eprintln!("saved {} rows ({} total) to {path}", self.rows.len(), merged.len());
    }

    /// Exit code: 0 ok, 1 on a quality regression.
    pub fn check(&self, path: &str, tol: f64) -> i32 {
        let text = std::fs::read_to_string(path)
            .unwrap_or_else(|e| panic!("cannot read baseline {path}: {e}"));
        let mut base: Vec<(String, f64)> = Vec::new();
        for line in text.lines() {
            if line.starts_with('#') || line.trim().is_empty() {
                continue;
            }
            let p: Vec<&str> = line.split('\t').collect();
            if p.len() >= 2 {
                if let Ok(v) = p[1].parse::<f64>() {
                    base.push((p[0].to_string(), v));
                }
            }
        }
        let mut failed = 0;
        println!("{:<44} {:>14} {:>14} {:>10}  status", "metric", "baseline", "current", "rel.diff");
        for (name, cur, kind) in &self.rows {
            let Some(old) = base.iter().find(|(n, _)| n == name).map(|x| x.1) else {
                println!("{name:<44} {:>14} {cur:>14.6} {:>10}  NEW", "-", "-");
                continue;
            };
            let denom = if old.abs() > 1e-30 { old.abs() } else { 1.0 };
            let rel = (cur - old) / denom;
            let status = match kind {
                Kind::Quality if rel.abs() > tol => {
                    failed += 1;
                    "FAIL"
                }
                Kind::Quality => "ok",
                Kind::Info => "info",
            };
            println!("{name:<44} {old:>14.6} {cur:>14.6} {:>+9.3}% {status:>5}", rel * 100.0);
        }
        if failed == 0 {
            println!("PASS — all quality rows within {:.3}%", tol * 100.0);
            0
        } else {
            println!("FAIL — {failed} quality row(s) drifted past {:.3}%", tol * 100.0);
            1
        }
    }
}
