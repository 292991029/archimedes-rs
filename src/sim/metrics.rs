//! Observation only. No signals from here feed the controllers.
use super::{median, DURATION_S, G, WORK_S};
use serde::Serialize;

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Motion {
    pub seconds: [f64; DURATION_S],
    pub gains: [f64; WORK_S / 5],
    pub multi: bool,
    pub flight: f64,
    pub swing: f64,
    pub cell: [usize; 2],
    pub gravity: bool,
    pub potential_drop: f64,
    pub off_peak: f64,
}

/// Reuse a single second of progress. Exact height order statistics need
/// work-phase samples only, selected in place without sorting the full track.
pub(super) struct History {
    hz: usize,
    window: Vec<f64>,
    seconds: [f64; DURATION_S],
    heights: Vec<f64>,
    airborne: usize,
    gravity: bool,
    max_drop: f64,
    pub off_peak: f64,
}

impl History {
    pub fn new(hz: usize) -> Self {
        Self {
            hz,
            window: Vec::with_capacity(hz),
            seconds: [0.0; DURATION_S],
            heights: Vec::with_capacity(WORK_S * hz),
            airborne: 0,
            gravity: false,
            max_drop: 0.0,
            off_peak: 0.0,
        }
    }

    pub fn progress(&mut self, tick: usize, distance: f64, drop: f64, used: f64) {
        self.window.push(distance);
        if self.window.len() == self.hz {
            self.seconds[tick / self.hz] = median(&mut self.window);
            self.window.clear();
        }
        self.max_drop = self.max_drop.max(drop);
        self.gravity |= drop > used.max(1.0);
    }

    pub fn work(&mut self, height: f64, airborne: bool) {
        self.heights.push(height);
        self.airborne += usize::from(airborne);
    }

    pub fn finish(mut self) -> Motion {
        let mut high = 0.0_f64;
        let mut gains = [0.0; WORK_S / 5];
        for (gain, segment) in gains.iter_mut().zip(self.seconds[..WORK_S].chunks_exact(5)) {
            let peak = segment.iter().copied().fold(high, f64::max);
            *gain = peak - high;
            high = peak;
        }
        let multi = gains.iter().filter(|&&d| d >= 0.1).count() >= 2
            && gains[2..].iter().any(|&d| d >= 0.1);
        let n = self.heights.len();
        debug_assert_eq!(n, WORK_S * self.hz);
        let flight = self.airborne as f64 / n as f64;
        let (lower, p95, _) = self
            .heights
            .select_nth_unstable_by(95 * (n - 1) / 100, f64::total_cmp);
        let p05 = lower
            .select_nth_unstable_by(5 * (n - 1) / 100, f64::total_cmp)
            .1;
        let swing = *p95 - *p05;
        Motion {
            seconds: self.seconds,
            gains,
            multi,
            flight,
            swing,
            cell: [
                [0., 0.05, 0.2, 0.5].iter().filter(|&&t| flight > t).count(),
                [0.03, 0.1, 0.3, 0.8].iter().filter(|&&t| swing > t).count(),
            ],
            gravity: self.gravity,
            potential_drop: self.max_drop,
            off_peak: self.off_peak,
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct CargoStats {
    pub observed_s: f64,
    pub box_contact_s: f64,
    pub box_inverted_s: f64,
    pub max_tilt_deg: f64,
    pub max_shock_g: f64,
}

/// Snapshot at power cut, then keep the same shock window through coasting.
pub(super) struct CargoMonitor {
    hz: usize,
    ticks: usize,
    contact: usize,
    inverted: usize,
    min_up: f64,
    max_dv_sq: f64,
    window: usize,
    ring: Vec<(f64, f64)>,
    cursor: usize,
}

impl CargoMonitor {
    pub fn new(hz: usize) -> Self {
        let window = ((0.02 * hz as f64).round() as usize).max(1);
        Self {
            hz,
            ticks: 0,
            contact: 0,
            inverted: 0,
            min_up: 1.,
            max_dv_sq: 0.,
            window,
            ring: Vec::with_capacity(window),
            cursor: 0,
        }
    }

    pub fn observe(&mut self, touching: bool, cos_up: f64, v: (f64, f64)) {
        self.ticks += 1;
        self.contact += usize::from(touching);
        self.inverted += usize::from(cos_up < 0.);
        self.min_up = self.min_up.min(cos_up);
        if self.ring.len() < self.window {
            self.ring.push(v);
        } else {
            let prev = self.ring[self.cursor];
            self.ring[self.cursor] = v;
            self.cursor += 1;
            if self.cursor == self.window {
                self.cursor = 0;
            }
            let dx = v.0 - prev.0;
            let dy = v.1 - prev.1;
            let dv_sq = dx * dx + dy * dy;
            if dv_sq > self.max_dv_sq {
                self.max_dv_sq = dv_sq;
            }
        }
    }

    pub fn snapshot(&self) -> CargoStats {
        CargoStats {
            observed_s: self.ticks as f64 / self.hz as f64,
            box_contact_s: self.contact as f64 / self.hz as f64,
            box_inverted_s: self.inverted as f64 / self.hz as f64,
            max_tilt_deg: self.min_up.clamp(-1., 1.).acos().to_degrees(),
            max_shock_g: self.max_dv_sq.sqrt() / (self.window as f64 / self.hz as f64 * G),
        }
    }
}
