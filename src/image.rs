//! Frame processing: orientation, statistics, range, interpolation and colouring.

use serde::{Deserialize, Serialize};

#[path = "palette_data.rs"]
mod palette_data;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Palette {
    Ironbow,
    Inferno,
    Magma,
    Turbo,
    Rainbow,
    WhiteHot,
    BlackHot,
}

impl Palette {
    pub const ALL: [Palette; 7] = [
        Palette::Ironbow,
        Palette::Inferno,
        Palette::Magma,
        Palette::Turbo,
        Palette::Rainbow,
        Palette::WhiteHot,
        Palette::BlackHot,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Palette::Ironbow => "Ironbow",
            Palette::Inferno => "Inferno",
            Palette::Magma => "Magma",
            Palette::Turbo => "Turbo",
            Palette::Rainbow => "Rainbow",
            Palette::WhiteHot => "White hot",
            Palette::BlackHot => "Black hot",
        }
    }

    pub fn lut(self) -> &'static [[u8; 3]; 256] {
        match self {
            Palette::Ironbow => &palette_data::IRONBOW,
            Palette::Inferno => &palette_data::INFERNO,
            Palette::Magma => &palette_data::MAGMA,
            Palette::Turbo => &palette_data::TURBO,
            Palette::Rainbow => &palette_data::RAINBOW,
            Palette::WhiteHot => &palette_data::WHITE_HOT,
            Palette::BlackHot => &palette_data::BLACK_HOT,
        }
    }

    pub fn next(self) -> Palette {
        let i = Self::ALL.iter().position(|p| *p == self).unwrap_or(0);
        Self::ALL[(i + 1) % Self::ALL.len()]
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Orientation {
    /// Quarter turns clockwise.
    pub rot: u8,
    pub flip_h: bool,
    pub flip_v: bool,
}

/// Temperatures in °C after orientation, plus scene statistics.
#[derive(Default, Clone)]
pub struct Thermal {
    pub w: usize,
    pub h: usize,
    pub c: Vec<f32>,
    pub min: f32,
    pub max: f32,
    pub mean: f32,
    pub min_at: (usize, usize),
    pub max_at: (usize, usize),
}

impl Thermal {
    pub fn from_dk<T: Copy + Into<f32>>(dk: &[T], w: usize, h: usize, o: Orientation) -> Self {
        let rot = o.rot % 4;
        let (ow, oh) = if rot % 2 == 1 { (h, w) } else { (w, h) };
        let mut c = vec![0f32; w * h];
        for oy in 0..oh {
            for ox in 0..ow {
                // Undo flips (applied after rotation), then undo rotation.
                let fx = if o.flip_h { ow - 1 - ox } else { ox };
                let fy = if o.flip_v { oh - 1 - oy } else { oy };
                let (sx, sy) = match rot {
                    0 => (fx, fy),
                    1 => (fy, h - 1 - fx),
                    2 => (w - 1 - fx, h - 1 - fy),
                    _ => (w - 1 - fy, fx),
                };
                c[oy * ow + ox] = dk[sy * w + sx].into() * 0.1 - 273.15;
            }
        }
        let mut t = Thermal { w: ow, h: oh, c, ..Default::default() };
        t.stats();
        t
    }

    fn stats(&mut self) {
        let (mut lo, mut hi, mut sum) = (f32::MAX, f32::MIN, 0f64);
        let (mut li, mut hi_i) = (0, 0);
        for (i, &v) in self.c.iter().enumerate() {
            if v < lo {
                lo = v;
                li = i;
            }
            if v > hi {
                hi = v;
                hi_i = i;
            }
            sum += v as f64;
        }
        self.min = lo;
        self.max = hi;
        self.mean = (sum / self.c.len().max(1) as f64) as f32;
        self.min_at = (li % self.w, li / self.w);
        self.max_at = (hi_i % self.w, hi_i / self.w);
    }

    pub fn at(&self, x: usize, y: usize) -> f32 {
        self.c[y.min(self.h - 1) * self.w + x.min(self.w - 1)]
    }

    /// Range that ignores the hottest and coldest `frac` of pixels.
    pub fn percentile_range(&self, frac: f32) -> (f32, f32) {
        let mut v = self.c.clone();
        let n = v.len();
        let k = ((n as f32 * frac) as usize).min(n / 2 - 1);
        let lo = *v.select_nth_unstable_by(k, f32::total_cmp).1;
        let hi = *v.select_nth_unstable_by(n - 1 - k, f32::total_cmp).1;
        (lo, hi)
    }
}

/// Auto range that widens quickly and narrows slowly, so colours don't pump when something hot
/// moves in or out of view or a single pixel reads a little off. Widening instantly turned every
/// stray noisy pixel into a one-second pulse of the background colour.
#[derive(Default)]
pub struct RangeSmoother {
    cur: Option<(f32, f32)>,
}

impl RangeSmoother {
    /// Time constants for widening and narrowing, in seconds.
    const TAU_UP: f32 = 0.15;
    const TAU: f32 = 1.0;

    pub fn reset(&mut self) {
        self.cur = None;
    }

    /// `target` is this frame's range, `dt` the seconds since the last update.
    pub fn update(&mut self, target: (f32, f32), dt: f32) -> (f32, f32) {
        let (tl, th) = target;
        let next = match self.cur {
            None => target,
            Some((l, h)) => {
                let dt = dt.clamp(0.0, 10.0);
                let up = 1.0 - (-dt / Self::TAU_UP).exp();
                let down = 1.0 - (-dt / Self::TAU).exp();
                let l = l + (tl - l) * if tl < l { up } else { down };
                let h = h + (th - h) * if th > h { up } else { down };
                (l, h)
            }
        };
        self.cur = Some(next);
        next
    }
}

/// Separable Catmull-Rom upscale by an integer factor.
pub fn upscale(src: &[f32], w: usize, h: usize, k: usize, tmp: &mut Vec<f32>, out: &mut Vec<f32>) {
    let (ow, oh) = (w * k, h * k);
    // Weights depend only on the sub-pixel phase, so compute them once per phase.
    let phases: Vec<(isize, [f32; 4])> = (0..k)
        .map(|p| {
            let s = (p as f32 + 0.5) / k as f32 - 0.5;
            let i0 = s.floor();
            let t = s - i0;
            let (t2, t3) = (t * t, t * t * t);
            let wts = [
                0.5 * (-t3 + 2.0 * t2 - t),
                0.5 * (3.0 * t3 - 5.0 * t2 + 2.0),
                0.5 * (-3.0 * t3 + 4.0 * t2 + t),
                0.5 * (t3 - t2),
            ];
            (i0 as isize, wts)
        })
        .collect();
    let clamp = |i: isize, n: usize| i.clamp(0, n as isize - 1) as usize;

    tmp.resize(ow * h, 0.0);
    for y in 0..h {
        let row = &src[y * w..(y + 1) * w];
        for ox in 0..ow {
            let (i0, wt) = phases[ox % k];
            let base = (ox / k) as isize + i0;
            let mut acc = 0.0;
            for j in 0..4 {
                acc += wt[j] * row[clamp(base - 1 + j as isize, w)];
            }
            tmp[y * ow + ox] = acc;
        }
    }
    out.resize(ow * oh, 0.0);
    for oy in 0..oh {
        let (i0, wt) = phases[oy % k];
        let base = (oy / k) as isize + i0;
        let rows = [0, 1, 2, 3].map(|j| clamp(base - 1 + j as isize, h) * ow);
        let dst = &mut out[oy * ow..(oy + 1) * ow];
        for (ox, d) in dst.iter_mut().enumerate() {
            *d = wt[0] * tmp[rows[0] + ox] + wt[1] * tmp[rows[1] + ox] + wt[2] * tmp[rows[2] + ox] + wt[3] * tmp[rows[3] + ox];
        }
    }
}

/// Map temperatures to RGBA through a palette.
pub fn colorize(temps: &[f32], lo: f32, hi: f32, lut: &[[u8; 3]; 256], out: &mut Vec<egui::Color32>) {
    let scale = 255.0 / (hi - lo).max(1e-3);
    out.clear();
    out.extend(temps.iter().map(|&t| {
        let i = ((t - lo) * scale).clamp(0.0, 255.0) as usize;
        let [r, g, b] = lut[i];
        egui::Color32::from_rgb(r, g, b)
    }));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn range_widens_quickly_and_narrows_slowly() {
        let mut r = RangeSmoother::default();
        assert_eq!(r.update((20.0, 30.0), 0.03), (20.0, 30.0));
        // A hand at 34 C enters: the top follows within a few frames.
        let mut h = 30.0;
        for _ in 0..20 {
            h = r.update((20.0, 34.0), 0.034).1;
        }
        assert!(h > 33.9, "{h}");
        // A single stray frame only nudges it.
        let mut r2 = RangeSmoother::default();
        r2.update((20.0, 30.0), 0.03);
        let (_, h2) = r2.update((20.0, 34.0), 0.034);
        assert!(h2 < 31.0, "{h2}");
        // It leaves: the top drifts back rather than jumping.
        let (_, h) = r.update((20.0, 30.0), 0.034);
        assert!(h > 33.8 && h < 34.0, "{h}");
        let mut h = h;
        for _ in 0..30 {
            h = r.update((20.0, 30.0), 0.034).1;
        }
        // About one second later, roughly 1/e of the excess is left.
        assert!(h > 31.0 && h < 31.8, "{h}");
        for _ in 0..300 {
            h = r.update((20.0, 30.0), 0.034).1;
        }
        assert!((h - 30.0).abs() < 0.01, "{h}");
    }

    #[test]
    fn rotation_round_trip() {
        let (w, h) = (4, 3);
        let dk: Vec<u16> = (0..12).map(|i| 2732 + i * 10).collect();
        let t0 = Thermal::from_dk(&dk, w, h, Orientation::default());
        let t1 = Thermal::from_dk(&dk, w, h, Orientation { rot: 1, ..Default::default() });
        assert_eq!((t1.w, t1.h), (3, 4));
        // Top-left after a clockwise turn is the original bottom-left.
        assert_eq!(t1.at(0, 0), t0.at(0, 2));
        assert_eq!(t1.at(2, 0), t0.at(0, 0));
        let t2 = Thermal::from_dk(&dk, w, h, Orientation { rot: 2, ..Default::default() });
        assert_eq!(t2.at(0, 0), t0.at(3, 2));
        let f = Thermal::from_dk(&dk, w, h, Orientation { flip_h: true, ..Default::default() });
        assert_eq!(f.at(0, 0), t0.at(3, 0));
        assert_eq!(t0.max_at, (3, 2));
    }

    #[test]
    fn upscale_preserves_flat_field() {
        let src = vec![25.0f32; 80 * 62];
        let (mut tmp, mut out) = (vec![], vec![]);
        upscale(&src, 80, 62, 4, &mut tmp, &mut out);
        assert_eq!(out.len(), 320 * 248);
        assert!(out.iter().all(|v| (v - 25.0).abs() < 1e-4));
    }
}
