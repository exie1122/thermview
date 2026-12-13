//! Motion-adaptive denoising for SenXor frames, in deci-Kelvin.
//!
//! With the module's own filters off, each pixel carries about 3.4 K of white noise per frame
//! (MI0801 at 29 fps). Each pixel keeps a running average of its recent frames. Where the scene
//! changes by more than the noise can explain, judged over a 5x5 neighbourhood and per pixel, the
//! average restarts at once, so moving things leave no trail. Smaller changes that persist (the
//! edge of a moving object is only about 2 noise sigmas per frame) are caught by adding up the 3x3
//! evidence over a few frames (a CUSUM test). An edge-preserving blur scaled to the
//! noise each pixel still carries then smooths pixels whose average is young, i.e. things that just
//! moved, and barely touches pixels that have averaged many frames.
//!
//! Tuned on recorded frames from the user's module with a synthetic moving warm object (see
//! README): Low cuts still-scene noise from 34 dK to about 1.6 dK frame to frame, High to about
//! 0.9 dK, and neither leaves a measurable trail. The CUSUM test cut the error inside a slowly moving
//! warm object by about a quarter, most of it along the object's edges.

/// Filter strength: 0 off, 1 low, 2 high.
#[derive(Clone, Copy)]
struct Preset {
    /// Most frames a pixel averages (Low 0.8 s, High 3.3 s at 29 fps).
    wmax: f32,
    /// Blur range scale, in units of the pixel's remaining noise.
    rk: f32,
    /// Accumulated evidence, in noise sigmas beyond the allowance, that restarts a pixel.
    cusum_h: f32,
}

fn preset(level: u8) -> Option<Preset> {
    match level {
        1 => Some(Preset { wmax: 24.0, rk: 0.8, cusum_h: 3.0 }),
        2 => Some(Preset { wmax: 96.0, rk: 1.2, cusum_h: 4.0 }),
        _ => None,
    }
}

/// Motion score (in noise sigmas) below which a pixel keeps its average, and above which it restarts.
const T_LO: f32 = 2.0;
const T_HI: f32 = 4.0;
/// A single pixel this far outside its noise restarts on its own (small hot objects).
const PX_HI: f32 = 5.0;
/// Per-frame allowance of the CUSUM test, in noise sigmas of the 3x3 mean change.
const CUSUM_K: f32 = 1.0;
/// Blur window radius and spatial sigma, in pixels.
const RAD: isize = 2;
const SP: f32 = 1.5;
/// Lower bound on the noise estimate, so clean input (demo, filtered firmware) passes through.
const SIG_MIN: f32 = 0.5;

#[derive(Default)]
pub struct Denoiser {
    w: usize,
    h: usize,
    x: Vec<f32>,
    n: Vec<f32>,
    prev: Vec<f32>,
    sig: Option<f32>,
    e: Vec<f32>,
    var: Vec<f32>,
    eb: Vec<f32>,
    vb: Vec<f32>,
    g: Vec<f32>,
    tmp: Vec<f32>,
    diffs: Vec<f32>,
    e3: Vec<f32>,
    v3: Vec<f32>,
    /// CUSUM sums of the 3x3 change, upward and downward.
    cup: Vec<f32>,
    cdn: Vec<f32>,
}

impl Denoiser {
    /// Feeds one frame. Returns the denoised frame in deci-Kelvin, or None when the filter is off.
    pub fn process(&mut self, dk: &[u16], w: usize, h: usize, level: u8) -> Option<Vec<f32>> {
        self.process_with(dk, w, h, preset(level))
    }

    fn process_with(&mut self, dk: &[u16], w: usize, h: usize, p: Option<Preset>) -> Option<Vec<f32>> {
        let Some(p) = p else {
            self.w = 0;
            return None;
        };
        let len = w * h;
        if dk.len() < len || len == 0 {
            return None;
        }
        if self.w != w || self.h != h {
            self.w = w;
            self.h = h;
            self.x = dk[..len].iter().map(|&v| v as f32).collect();
            self.n = vec![1.0; len];
            self.prev = self.x.clone();
            self.sig = None;
            for v in [&mut self.e, &mut self.var, &mut self.eb, &mut self.vb, &mut self.g, &mut self.tmp, &mut self.e3, &mut self.v3] {
                v.resize(len, 0.0);
            }
            self.cup = vec![0.0; len];
            self.cdn = vec![0.0; len];
            return Some(self.spatial(p.rk));
        }

        // 1. Noise, from the median frame-to-frame change (moving areas are a minority).
        self.diffs.clear();
        self.diffs.extend(dk[..len].iter().zip(&self.prev).map(|(&z, &q)| (z as f32 - q).abs()));
        let mid = len / 2;
        let med = *self.diffs.select_nth_unstable_by(mid, |a, b| a.total_cmp(b)).1;
        let s = med * 1.4826 / std::f32::consts::SQRT_2;
        let sig = match self.sig {
            Some(old) => old * 0.95 + s * 0.05,
            None => s,
        }
        .max(SIG_MIN);
        self.sig = Some(sig);
        for (q, &z) in self.prev.iter_mut().zip(&dk[..len]) {
            *q = z as f32;
        }

        // 2. Motion score: the change from the running average, over 5x5, 3x3 and per pixel.
        let s2 = sig * sig;
        for i in 0..len {
            self.e[i] = dk[i] as f32 - self.x[i];
            self.var[i] = s2 * (1.0 + 1.0 / self.n[i]);
        }
        // Windows hold only in-bounds pixels, so edge pixels are judged on the samples they have.
        // A window's mean change over its noise is sum(e) / sqrt(sum(var)) whatever its size.
        box_sum(&self.e, w, h, 2, &mut self.tmp, &mut self.eb);
        box_sum(&self.var, w, h, 2, &mut self.tmp, &mut self.vb);
        box_sum(&self.e, w, h, 1, &mut self.tmp, &mut self.e3);
        box_sum(&self.var, w, h, 1, &mut self.tmp, &mut self.v3);

        // 3. Running average, restarted where the score says the scene changed.
        for i in 0..len {
            let k_box = self.eb[i].abs() / self.vb[i].sqrt();
            let k_px = self.e[i].abs() / self.var[i].sqrt();
            let u = self.e3[i] / self.v3[i].sqrt();
            self.cup[i] = (self.cup[i] + u - CUSUM_K).max(0.0);
            self.cdn[i] = (self.cdn[i] - u - CUSUM_K).max(0.0);
            let keep = if k_px > PX_HI || self.cup[i] > p.cusum_h || self.cdn[i] > p.cusum_h {
                0.0
            } else {
                ((T_HI - k_box) / (T_HI - T_LO)).clamp(0.0, 1.0)
            };
            if keep == 0.0 {
                self.cup[i] = 0.0;
                self.cdn[i] = 0.0;
            }
            let n = (self.n[i] * keep + 1.0).min(p.wmax);
            self.n[i] = n;
            self.x[i] += self.e[i] / n;
        }
        Some(self.spatial(p.rk))
    }

    /// Edge-preserving blur of the running averages, guided by their 3x3 mean, with the range scale
    /// set by each pixel's remaining noise.
    fn spatial(&mut self, rk: f32) -> Vec<f32> {
        let (w, h) = (self.w, self.h);
        let sig = self.sig.unwrap_or(0.0);
        box_sum(&self.x, w, h, 1, &mut self.tmp, &mut self.g);
        for i in 0..w * h {
            self.g[i] /= window_count(i % w, i / w, w, h, 1);
        }
        let mut out = vec![0f32; w * h];
        let mut wsp = [0f32; ((2 * RAD + 1) * (2 * RAD + 1)) as usize];
        for dy in -RAD..=RAD {
            for dx in -RAD..=RAD {
                wsp[((dy + RAD) * (2 * RAD + 1) + dx + RAD) as usize] = (-((dy * dy + dx * dx) as f32) / (2.0 * SP * SP)).exp();
            }
        }
        for y in 0..h {
            for x in 0..w {
                let i = y * w + x;
                let rs = (rk * sig / self.n[i].sqrt()).max(1e-3);
                let inv = 1.0 / (2.0 * rs * rs);
                let gc = self.g[i];
                let (mut num, mut den) = (0f32, 0f32);
                for dy in -RAD..=RAD {
                    let yy = y as isize + dy;
                    if yy < 0 || yy >= h as isize {
                        continue;
                    }
                    for dx in -RAD..=RAD {
                        let xx = x as isize + dx;
                        if xx < 0 || xx >= w as isize {
                            continue;
                        }
                        let j = yy as usize * w + xx as usize;
                        let d = self.g[j] - gc;
                        let wt = wsp[((dy + RAD) * (2 * RAD + 1) + dx + RAD) as usize] * (-d * d * inv).exp();
                        num += wt * self.x[j];
                        den += wt;
                    }
                }
                out[i] = num / den;
            }
        }
        out
    }
}

/// Sum over the in-bounds part of a (2r+1)^2 window.
fn box_sum(src: &[f32], w: usize, h: usize, r: isize, tmp: &mut [f32], dst: &mut [f32]) {
    for y in 0..h {
        for x in 0..w {
            let (a, b) = ((x as isize - r).max(0) as usize, (x as isize + r).min(w as isize - 1) as usize);
            tmp[y * w + x] = src[y * w + a..=y * w + b].iter().sum();
        }
    }
    for y in 0..h {
        let (a, b) = ((y as isize - r).max(0) as usize, (y as isize + r).min(h as isize - 1) as usize);
        for x in 0..w {
            dst[y * w + x] = (a..=b).map(|yy| tmp[yy * w + x]).sum();
        }
    }
}

/// Number of in-bounds pixels in the (2r+1)^2 window around (x, y).
fn window_count(x: usize, y: usize, w: usize, h: usize, r: isize) -> f32 {
    let span = |c: usize, n: usize| ((c as isize + r).min(n as isize - 1) - (c as isize - r).max(0) + 1) as f32;
    span(x, w) * span(y, h)
}

#[cfg(test)]
mod tests {
    use super::*;

    const W: usize = 80;
    const H: usize = 62;

    /// Deterministic Gaussian noise (xorshift + Box-Muller).
    struct Rng(u64);
    impl Rng {
        fn uni(&mut self) -> f32 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            ((self.0 >> 40) as f32 + 0.5) / (1u64 << 24) as f32
        }
        fn gauss(&mut self) -> f32 {
            (-2.0 * self.uni().ln()).sqrt() * (std::f32::consts::TAU * self.uni()).cos()
        }
    }

    fn scene(x: usize, y: usize) -> f32 {
        2930.0 + 40.0 * (x as f32 / W as f32) + 10.0 * ((y as f32) * 0.3).sin()
    }

    fn hot(x: usize, y: usize, cx: f32) -> f32 {
        let (dx, dy) = (x as f32 - cx, y as f32 - 31.0);
        if dx * dx + dy * dy <= 25.0 { 80.0 } else { 0.0 }
    }

    fn frame(rng: &mut Rng, cx: Option<f32>) -> (Vec<u16>, Vec<f32>) {
        let mut z = vec![0u16; W * H];
        let mut t = vec![0f32; W * H];
        for y in 0..H {
            for x in 0..W {
                let v = scene(x, y) + cx.map_or(0.0, |c| hot(x, y, c));
                t[y * W + x] = v;
                z[y * W + x] = (v + 34.0 * rng.gauss()).round() as u16;
            }
        }
        (z, t)
    }

    fn rmse(a: &[f32], b: &[f32], mask: impl Fn(usize) -> bool) -> f32 {
        let (mut s, mut n) = (0f64, 0usize);
        for i in 0..a.len() {
            if mask(i) {
                s += ((a[i] - b[i]) as f64).powi(2);
                n += 1;
            }
        }
        (s / n.max(1) as f64).sqrt() as f32
    }

    #[test]
    fn off_passes_nothing() {
        let mut d = Denoiser::default();
        assert!(d.process(&vec![2930; W * H], W, H, 0).is_none());
    }

    #[test]
    fn clean_input_is_unchanged() {
        let mut d = Denoiser::default();
        let z: Vec<u16> = (0..W * H).map(|i| 2900 + (i % W) as u16).collect();
        let mut y = vec![];
        for _ in 0..10 {
            y = d.process(&z, W, H, 2).unwrap();
        }
        let zf: Vec<f32> = z.iter().map(|&v| v as f32).collect();
        assert!(rmse(&y, &zf, |_| true) < 0.5);
    }

    #[test]
    fn still_scene_noise_drops() {
        let mut rng = Rng(0x9E3779B97F4A7C15);
        for (level, limit) in [(1u8, 8.0f32), (2, 6.0)] {
            let mut d = Denoiser::default();
            let mut errs = vec![];
            for t in 0..200 {
                let (z, truth) = frame(&mut rng, None);
                let y = d.process(&z, W, H, level).unwrap();
                if t >= 120 {
                    errs.push(rmse(&y, &truth, |_| true));
                }
            }
            let e = errs.iter().sum::<f32>() / errs.len() as f32;
            assert!(e < limit, "level {level}: still-scene error {e:.1} dK (raw is 34)");
        }
    }

    #[test]
    fn moving_object_leaves_no_trail() {
        let mut rng = Rng(12345);
        let mut d = Denoiser::default();
        let mut trail = vec![];
        let mut obj = vec![];
        for t in 0..220 {
            // Still for 120 frames, then 2 px per frame to the right.
            let cx = 15.0 + (t as f32 - 120.0).max(0.0) * 2.0;
            let (z, truth) = frame(&mut rng, Some(cx));
            let y = d.process(&z, W, H, 2).unwrap();
            if t >= 130 && cx < 70.0 {
                // Pixels the object covered 3..30 frames ago and has now left (with a 2 px margin).
                trail.push(rmse(&y, &truth, |i| {
                    let (x, yy) = ((i % W) as f32, (i / W) as f32);
                    let dy2 = (yy - 31.0).powi(2);
                    (x - cx).powi(2) + dy2 > 49.0 && x < cx - 6.0 && x > cx - 60.0 && dy2 < 16.0
                }));
                obj.push(rmse(&y, &truth, |i| hot(i % W, i / W, cx - 1.5) > 0.0 && hot(i % W, i / W, cx + 1.5) > 0.0));
            }
        }
        let tr = trail.iter().sum::<f32>() / trail.len() as f32;
        let ob = obj.iter().sum::<f32>() / obj.len() as f32;
        assert!(tr < 8.0, "trail error {tr:.1} dK");
        assert!(ob < 25.0, "moving object error {ob:.1} dK");
    }

    #[test]
    fn moving_edges_catch_up_quickly() {
        // A warm object moving 1 px per frame changes its edge pixels by only ~2 noise sigmas per
        // frame. Without the CUSUM test those pixels keep averaging in the old background.
        let band_error = |cusum_h: f32| {
            let mut rng = Rng(4242);
            let mut d = Denoiser::default();
            let p = Preset { cusum_h, ..preset(1).unwrap() };
            let mut errs = vec![];
            for t in 0..200 {
                let cx = 12.0 + (t as f32 - 100.0).max(0.0);
                let (z, truth) = frame(&mut rng, Some(cx));
                let y = d.process_with(&z, W, H, Some(p)).unwrap();
                if t >= 105 && cx < 68.0 {
                    // Inside the object, within 2.5 px of its edge.
                    errs.push(rmse(&y, &truth, |i| {
                        let r = (((i % W) as f32 - cx).powi(2) + ((i / W) as f32 - 31.0).powi(2)).sqrt();
                        r > 2.5 && r <= 5.0
                    }));
                }
            }
            errs.iter().sum::<f32>() / errs.len() as f32
        };
        let (with, without) = (band_error(preset(1).unwrap().cusum_h), band_error(f32::INFINITY));
        println!("edge band error: {with:.1} dK with CUSUM, {without:.1} dK without");
        assert!(with < without * 0.93, "{with:.1} vs {without:.1}");
    }

    #[test]
    fn edges_are_not_noisier_than_the_middle() {
        // Edge pixels have fewer neighbours, so a little more noise is expected, but they must not
        // be mistaken for motion and restart their averages (that made the corners 12x noisier).
        let mut rng = Rng(777);
        let mut d = Denoiser::default();
        let mut ys = vec![];
        for t in 0..300 {
            let (z, _) = frame(&mut rng, None);
            let y = d.process(&z, W, H, 1).unwrap();
            if t >= 100 {
                ys.push(y);
            }
        }
        let std_at = |i: usize| {
            let m = ys.iter().map(|y| y[i]).sum::<f32>() / ys.len() as f32;
            (ys.iter().map(|y| (y[i] - m).powi(2)).sum::<f32>() / ys.len() as f32).sqrt()
        };
        let middle: f32 = (20..40).map(|y| std_at(y * W + 40)).sum::<f32>() / 20.0;
        let edge: f32 = (10..70).map(|x| std_at((H - 1) * W + x)).sum::<f32>() / 60.0;
        let corners = [0, W - 1, (H - 1) * W, H * W - 1].map(std_at);
        assert!(edge < middle * 1.8, "edge {edge:.1} vs middle {middle:.1}");
        for c in corners {
            assert!(c < middle * 3.5, "corner {c:.1} vs middle {middle:.1}");
        }
    }

    /// Real frames: set THERMVIEW_DN_BIN to a file of little-endian u16 80x62 frames.
    #[test]
    #[ignore]
    fn recorded_frames() {
        let path = std::env::var("THERMVIEW_DN_BIN").expect("set THERMVIEW_DN_BIN");
        let bytes = std::fs::read(path).unwrap();
        let px: Vec<u16> = bytes.chunks_exact(2).map(|b| u16::from_le_bytes([b[0], b[1]])).collect();
        let frames: Vec<&[u16]> = px.chunks_exact(W * H).collect();
        let mut mean = vec![0f64; W * H];
        for f in &frames {
            for (m, &v) in mean.iter_mut().zip(f.iter()) {
                *m += v as f64 / frames.len() as f64;
            }
        }
        let mean: Vec<f32> = mean.iter().map(|&v| v as f32).collect();
        for level in [1u8, 2] {
            let mut d = Denoiser::default();
            let t0 = std::time::Instant::now();
            let ys: Vec<Vec<f32>> = frames.iter().map(|f| d.process(f, W, H, level).unwrap()).collect();
            let per = t0.elapsed().as_secs_f64() * 1e3 / frames.len() as f64;
            let warm = &ys[120..];
            let e = warm.iter().map(|y| rmse(y, &mean, |_| true).powi(2)).sum::<f32>() / warm.len() as f32;
            let mut tstd = vec![0f32; W * H];
            for i in 0..W * H {
                let m = warm.iter().map(|y| y[i]).sum::<f32>() / warm.len() as f32;
                tstd[i] = (warm.iter().map(|y| (y[i] - m).powi(2)).sum::<f32>() / warm.len() as f32).sqrt();
            }
            tstd.sort_by(|a, b| a.total_cmp(b));
            println!(
                "level {level}: static rmse {:.1} dK, median temporal std {:.1} dK, {per:.2} ms/frame",
                e.sqrt(),
                tstd[tstd.len() / 2]
            );
        }
    }
}
