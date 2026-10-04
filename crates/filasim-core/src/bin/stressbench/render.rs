// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Stefan Hermann (CNC Kitchen) <stefan@cnckitchen.com>

//! Minimal raster output for the stressbench report: an RGB canvas, a
//! barycentric triangle filler, a 5×7 bitmap font, an FEA-style colour legend
//! and a PNG writer (zlib via the `miniz_oxide` dependency the core already
//! carries — no new crate). Every method's panel for one case is drawn on the
//! SAME colour range, so the images compare methods, not legends.

pub struct Canvas {
    pub w: usize,
    pub h: usize,
    pub px: Vec<[u8; 3]>,
}

pub const WHITE: [u8; 3] = [255, 255, 255];
pub const BLACK: [u8; 3] = [20, 20, 20];
pub const GREY: [u8; 3] = [200, 200, 200];
pub const MASK: [u8; 3] = [150, 150, 150];

impl Canvas {
    pub fn new(w: usize, h: usize) -> Self {
        Self { w, h, px: vec![WHITE; w * h] }
    }
    #[inline]
    pub fn set(&mut self, x: i64, y: i64, c: [u8; 3]) {
        if x >= 0 && y >= 0 && (x as usize) < self.w && (y as usize) < self.h {
            self.px[y as usize * self.w + x as usize] = c;
        }
    }
    pub fn rect(&mut self, x0: i64, y0: i64, x1: i64, y1: i64, c: [u8; 3]) {
        for y in y0..y1 {
            for x in x0..x1 {
                self.set(x, y, c);
            }
        }
    }
    pub fn frame(&mut self, x0: i64, y0: i64, x1: i64, y1: i64, c: [u8; 3]) {
        for x in x0..=x1 {
            self.set(x, y0, c);
            self.set(x, y1, c);
        }
        for y in y0..=y1 {
            self.set(x0, y, c);
            self.set(x1, y, c);
        }
    }
    pub fn line(&mut self, a: [f64; 2], b: [f64; 2], c: [u8; 3]) {
        let n = ((b[0] - a[0]).abs().max((b[1] - a[1]).abs()).ceil() as usize).max(1);
        for k in 0..=n {
            let t = k as f64 / n as f64;
            self.set(
                (a[0] + t * (b[0] - a[0])).round() as i64,
                (a[1] + t * (b[1] - a[1])).round() as i64,
                c,
            );
        }
    }
    /// Fill a triangle given in PIXEL coordinates with per-vertex values,
    /// interpolated barycentrically and mapped through `color`. Pixels are
    /// clipped to the rectangle `clip`.
    pub fn tri(
        &mut self,
        p: [[f64; 2]; 3],
        v: [f64; 3],
        clip: (i64, i64, i64, i64),
        color: &dyn Fn(f64) -> [u8; 3],
    ) {
        let xmin = p.iter().map(|q| q[0]).fold(f64::MAX, f64::min).floor().max(clip.0 as f64) as i64;
        let xmax = p.iter().map(|q| q[0]).fold(f64::MIN, f64::max).ceil().min(clip.2 as f64) as i64;
        let ymin = p.iter().map(|q| q[1]).fold(f64::MAX, f64::min).floor().max(clip.1 as f64) as i64;
        let ymax = p.iter().map(|q| q[1]).fold(f64::MIN, f64::max).ceil().min(clip.3 as f64) as i64;
        let d = (p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) - (p[2][0] - p[0][0]) * (p[1][1] - p[0][1]);
        if d.abs() < 1e-12 {
            return;
        }
        for y in ymin..ymax {
            for x in xmin..xmax {
                let (fx, fy) = (x as f64 + 0.5, y as f64 + 0.5);
                let l1 = ((p[1][0] - fx) * (p[2][1] - fy) - (p[2][0] - fx) * (p[1][1] - fy)) / d;
                let l2 = ((p[2][0] - fx) * (p[0][1] - fy) - (p[0][0] - fx) * (p[2][1] - fy)) / d;
                let l3 = 1.0 - l1 - l2;
                if l1 >= -1e-9 && l2 >= -1e-9 && l3 >= -1e-9 {
                    let val = l1 * v[0] + l2 * v[1] + l3 * v[2];
                    self.set(x, y, color(val));
                }
            }
        }
    }
    pub fn text(&mut self, x: i64, y: i64, s: &str, scale: i64, c: [u8; 3]) {
        let mut cx = x;
        for ch in s.chars() {
            let g = glyph(ch);
            for (row, bits) in g.iter().enumerate() {
                for col in 0..5 {
                    if bits & (0x10 >> col) != 0 {
                        for dy in 0..scale {
                            for dx in 0..scale {
                                self.set(cx + col * scale + dx, y + row as i64 * scale + dy, c);
                            }
                        }
                    }
                }
            }
            cx += 6 * scale;
        }
    }
    pub fn text_width(s: &str, scale: i64) -> i64 {
        s.chars().count() as i64 * 6 * scale
    }

    pub fn save_png(&self, path: &std::path::Path) {
        if let Some(dir) = path.parent() {
            let _ = std::fs::create_dir_all(dir);
        }
        let mut raw = Vec::with_capacity(self.h * (1 + 3 * self.w));
        for y in 0..self.h {
            raw.push(0u8); // filter: none
            for x in 0..self.w {
                raw.extend_from_slice(&self.px[y * self.w + x]);
            }
        }
        let z = miniz_oxide::deflate::compress_to_vec_zlib(&raw, 6);
        let mut out = Vec::new();
        out.extend_from_slice(&[0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A]);
        let mut ihdr = Vec::new();
        ihdr.extend_from_slice(&(self.w as u32).to_be_bytes());
        ihdr.extend_from_slice(&(self.h as u32).to_be_bytes());
        ihdr.extend_from_slice(&[8, 2, 0, 0, 0]); // 8-bit RGB
        chunk(&mut out, b"IHDR", &ihdr);
        chunk(&mut out, b"IDAT", &z);
        chunk(&mut out, b"IEND", &[]);
        std::fs::write(path, out).expect("write png");
    }
}

fn crc32(data: &[u8]) -> u32 {
    let mut c: u32 = 0xFFFF_FFFF;
    for &b in data {
        c ^= b as u32;
        for _ in 0..8 {
            c = if c & 1 != 0 { 0xEDB8_8320 ^ (c >> 1) } else { c >> 1 };
        }
    }
    !c
}

fn chunk(out: &mut Vec<u8>, kind: &[u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    let mut c = Vec::with_capacity(4 + data.len());
    c.extend_from_slice(kind);
    c.extend_from_slice(data);
    out.extend_from_slice(&c);
    out.extend_from_slice(&crc32(&c).to_be_bytes());
}

/// FEA legend colours, blue → cyan → green → yellow → red, in `bands` steps
/// (0 = continuous). Out-of-range values clamp to the end colours.
pub fn fea_color(t: f64, bands: usize) -> [u8; 3] {
    let mut t = t.clamp(0.0, 1.0);
    if bands > 0 {
        t = ((t * bands as f64).floor().min(bands as f64 - 1.0) + 0.5) / bands as f64;
    }
    const STOPS: [[f64; 3]; 5] = [
        [0.0, 0.0, 1.0],
        [0.0, 0.85, 1.0],
        [0.0, 0.85, 0.0],
        [1.0, 0.9, 0.0],
        [1.0, 0.0, 0.0],
    ];
    let x = t * 4.0;
    let i = (x.floor() as usize).min(3);
    let f = x - i as f64;
    let c: Vec<u8> = (0..3)
        .map(|k| ((STOPS[i][k] * (1.0 - f) + STOPS[i + 1][k] * f) * 255.0).round() as u8)
        .collect();
    [c[0], c[1], c[2]]
}

/// Vertical legend at (x, y) of height `h` for [lo, hi].
pub fn legend(c: &mut Canvas, x: i64, y: i64, h: i64, lo: f64, hi: f64, bands: usize, unit: &str) {
    let w = 18;
    for k in 0..h {
        let t = 1.0 - k as f64 / (h - 1) as f64;
        let col = fea_color(t, bands);
        for dx in 0..w {
            c.set(x + dx, y + k, col);
        }
    }
    c.frame(x, y, x + w, y + h, BLACK);
    let n = 6;
    for k in 0..=n {
        let t = k as f64 / n as f64;
        let v = hi - t * (hi - lo);
        let yy = y + (t * (h - 1) as f64) as i64;
        c.text(x + w + 4, yy - 3, &format!("{v:.2}"), 1, BLACK);
    }
    c.text(x, y - 12, unit, 1, BLACK);
}

/// A rectangular panel mapping a world window to pixels.
#[derive(Clone, Copy)]
pub struct Panel {
    pub x0: i64,
    pub y0: i64,
    pub w: i64,
    pub h: i64,
    /// World window: u ∈ [u0, u1] left→right, v ∈ [v0, v1] bottom→top.
    pub u0: f64,
    pub u1: f64,
    pub v0: f64,
    pub v1: f64,
}

impl Panel {
    pub fn px(&self, u: f64, v: f64) -> [f64; 2] {
        [
            self.x0 as f64 + (u - self.u0) / (self.u1 - self.u0) * self.w as f64,
            self.y0 as f64 + (self.v1 - v) / (self.v1 - self.v0) * self.h as f64,
        ]
    }
    pub fn world(&self, x: f64, y: f64) -> [f64; 2] {
        [
            self.u0 + (x - self.x0 as f64) / self.w as f64 * (self.u1 - self.u0),
            self.v1 - (y - self.y0 as f64) / self.h as f64 * (self.v1 - self.v0),
        ]
    }
    pub fn clip(&self) -> (i64, i64, i64, i64) {
        (self.x0, self.y0, self.x0 + self.w, self.y0 + self.h)
    }
    pub fn marker(&self, c: &mut Canvas, u: f64, v: f64) {
        let p = self.px(u, v);
        let (x, y) = (p[0].round() as i64, p[1].round() as i64);
        for d in -6..=6 {
            for t in [-1, 0, 1] {
                c.set(x + d, y + t, BLACK);
                c.set(x + t, y + d, BLACK);
            }
        }
        for d in -5..=5 {
            c.set(x + d, y, WHITE);
            c.set(x, y + d, WHITE);
        }
    }
}

fn glyph(ch: char) -> [u8; 7] {
    match ch.to_ascii_uppercase() {
        '0' => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
        '1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        '2' => [0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F],
        '3' => [0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E],
        '4' => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
        '5' => [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
        '6' => [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E],
        '7' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        '8' => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
        '9' => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C],
        'A' => [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'B' => [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
        'C' => [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
        'D' => [0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C],
        'E' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
        'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        'G' => [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F],
        'H' => [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'I' => [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E],
        'J' => [0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C],
        'K' => [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
        'L' => [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
        'M' => [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11],
        'N' => [0x11, 0x11, 0x19, 0x15, 0x13, 0x11, 0x11],
        'O' => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        'Q' => [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D],
        'R' => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
        'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'U' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'V' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04],
        'W' => [0x11, 0x11, 0x11, 0x15, 0x15, 0x15, 0x0A],
        'X' => [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11],
        'Y' => [0x11, 0x11, 0x11, 0x0A, 0x04, 0x04, 0x04],
        'Z' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F],
        '.' => [0, 0, 0, 0, 0, 0x0C, 0x0C],
        ',' => [0, 0, 0, 0, 0x0C, 0x04, 0x08],
        '-' => [0, 0, 0, 0x1F, 0, 0, 0],
        '+' => [0, 0x04, 0x04, 0x1F, 0x04, 0x04, 0],
        '%' => [0x18, 0x19, 0x02, 0x04, 0x08, 0x13, 0x03],
        '=' => [0, 0, 0x1F, 0, 0x1F, 0, 0],
        '(' => [0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02],
        ')' => [0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08],
        '/' => [0, 0x01, 0x02, 0x04, 0x08, 0x10, 0],
        ':' => [0, 0x0C, 0x0C, 0, 0x0C, 0x0C, 0],
        '_' => [0, 0, 0, 0, 0, 0, 0x1F],
        '<' => [0x02, 0x04, 0x08, 0x10, 0x08, 0x04, 0x02],
        '>' => [0x08, 0x04, 0x02, 0x01, 0x02, 0x04, 0x08],
        '#' => [0x0A, 0x0A, 0x1F, 0x0A, 0x1F, 0x0A, 0x0A],
        _ => [0; 7],
    }
}

/// One data series for [`line_plot`].
pub struct Series<'a> {
    pub label: &'a str,
    pub color: [u8; 3],
    pub pts: Vec<[f64; 2]>,
    /// Draw as markers instead of a polyline.
    pub dots: bool,
    pub thick: bool,
}

/// A framed x/y line plot with tick labels and a legend to the right.
#[allow(clippy::too_many_arguments)]
pub fn line_plot(c: &mut Canvas, x0: i64, y0: i64, w: i64, h: i64, xr: (f64, f64), yr: (f64, f64), series: &[Series], xlabel: &str) {
    let pl = Panel { x0, y0, w, h, u0: xr.0, u1: xr.1, v0: yr.0, v1: yr.1 };
    c.frame(x0, y0, x0 + w, y0 + h, BLACK);
    for k in 0..=4 {
        let v = yr.0 + (yr.1 - yr.0) * k as f64 / 4.0;
        let y = pl.px(xr.0, v)[1] as i64;
        c.text(x0 - 46, y - 3, &format!("{v:.1}"), 1, BLACK);
        for x in (x0..x0 + w).step_by(6) {
            c.set(x, y, GREY);
        }
        let u = xr.0 + (xr.1 - xr.0) * k as f64 / 4.0;
        let xx = pl.px(u, yr.0)[0] as i64;
        c.text(xx - 12, y0 + h + 4, &format!("{u:.2}"), 1, BLACK);
    }
    for (k, s) in series.iter().enumerate() {
        let mut prev: Option<[f64; 2]> = None;
        for p in &s.pts {
            if !p[1].is_finite() || p[0] < xr.0 || p[0] > xr.1 {
                prev = None;
                continue;
            }
            let q = pl.px(p[0], p[1].clamp(yr.0, yr.1));
            if s.dots {
                c.rect(q[0] as i64 - 2, q[1] as i64 - 2, q[0] as i64 + 3, q[1] as i64 + 3, s.color);
            } else if let Some(pq) = prev {
                c.line(pq, q, s.color);
                if s.thick {
                    c.line([pq[0], pq[1] + 1.0], [q[0], q[1] + 1.0], s.color);
                    c.line([pq[0], pq[1] - 1.0], [q[0], q[1] - 1.0], s.color);
                }
            }
            prev = Some(q);
        }
        c.rect(x0 + w + 10, y0 + 4 + 14 * k as i64, x0 + w + 22, y0 + 10 + 14 * k as i64, s.color);
        c.text(x0 + w + 26, y0 + 4 + 14 * k as i64, s.label, 1, BLACK);
    }
    c.text(x0, y0 + h + 16, xlabel, 1, BLACK);
}
