//! Data schema and geometry helpers matching `archimedes.p15.1` (`plain.1`).
use std::fs;
use std::path::Path;

use serde::{Deserialize, Serialize};

#[cfg(test)]
mod tests;
mod validation;

pub const G: f64 = 9.81;
pub const WIDTH: f64 = 0.06;
pub const KG_M: f64 = 0.70;
pub const CARGO_L: f64 = 0.30;
pub const CARGO_H: f64 = 0.18;
pub const CARGO_KG: f64 = 1.0;
pub const BATTERY_KG: f64 = 0.25;
pub const JOULES: f64 = 50.0;
pub const COPPER: f64 = 0.05;
pub const SENSOR_KG: f64 = 0.010;
pub const SENSOR_W: f64 = 0.020;
pub const CONTROL_HZ: usize = 20;
pub const START_GAP: f64 = 0.003;
pub const MAX_TOTAL: f64 = 12.0;
pub const MATERIAL_KG: f64 = 8.40;
pub const SCHEMA_P1: &str = "archimedes.1";
pub const SCHEMA_P15: &str = "archimedes.p15.1";

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum JointKind {
    Weld,
    Pin,
    Motor,
}

impl JointKind {
    fn mass(self) -> f64 {
        match self {
            Self::Weld => 0.02,
            Self::Pin => 0.04,
            Self::Motor => 0.18,
        }
    }
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Rod {
    pub x: f64,
    pub y: f64,
    pub angle: f64,
    pub length: f64,
    pub layer: i32,
}

impl Rod {
    pub fn at(&self, u: f64) -> (f64, f64) {
        (
            self.x + u * self.length * self.angle.cos(),
            self.y + u * self.length * self.angle.sin(),
        )
    }

    pub fn rect(&self) -> Rect {
        let (cx, cy) = self.at(0.5);
        Rect {
            cx,
            cy,
            angle: self.angle,
            length: self.length,
            width: WIDTH,
            layer: self.layer,
        }
    }
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Joint {
    pub a: usize,
    pub b: usize,
    pub u: f64,
    pub v: f64,
    pub kind: JointKind,
    pub rate: f64,
    pub torque: f64,
}

impl Joint {
    pub fn anchor(&self, rods: &[Rod]) -> (f64, f64) {
        rods[self.a].at(self.u)
    }
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Cargo {
    pub host: usize,
    pub u: f64,
    pub side: i32,
}

impl Cargo {
    pub fn rect(&self, rods: &[Rod]) -> Rect {
        let host = &rods[self.host];
        let (ax, ay) = host.at(self.u);
        let nx = (host.angle + std::f64::consts::FRAC_PI_2).cos();
        let ny = (host.angle + std::f64::consts::FRAC_PI_2).sin();
        let off = (self.side as f64) * (WIDTH + CARGO_H) * 0.5;
        Rect {
            cx: ax + nx * off,
            cy: ay + ny * off,
            angle: host.angle,
            length: CARGO_L,
            width: CARGO_H,
            layer: host.layer,
        }
    }
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Genome {
    pub schema: String,
    pub rods: Vec<Rod>,
    pub joints: Vec<Joint>,
    pub cargo: Cargo,
}

#[derive(Debug, Clone, Copy, Deserialize, Serialize)]
#[serde(tag = "mode", rename_all = "lowercase", deny_unknown_fields)]
pub enum Control {
    Constant {},
    Periodic {
        second: f64,
        period: usize,
        phase: usize,
    },
    Contact {
        second: f64,
        side: usize,
    },
    Hybrid {
        second: f64,
        period: usize,
        phase: usize,
        side: usize,
    },
    Speed {
        second: f64,
    },
}

impl Control {
    pub fn has_sensor(self) -> bool {
        matches!(
            self,
            Self::Contact { .. } | Self::Hybrid { .. } | Self::Speed { .. }
        )
    }

    pub fn side(self) -> usize {
        match self {
            Self::Contact { side, .. } | Self::Hybrid { side, .. } => side,
            _ => 0,
        }
    }

    pub fn second(self) -> Option<f64> {
        match self {
            Self::Constant {} => None,
            Self::Periodic { second, .. }
            | Self::Contact { second, .. }
            | Self::Hybrid { second, .. }
            | Self::Speed { second } => Some(second),
        }
    }
}

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Input {
    schema: String,
    body: Genome,
    controls: Vec<Control>,
}

#[derive(Debug, Clone)]
pub struct Layout {
    pub groups: Vec<usize>,
    pub body_count: usize,
    pub cargo: Rect,
    pub min_y: f64,
    pub joint_masses: Vec<f64>,
    pub sensors: usize,
}

/// Only validated input can reach the solver. Both runs reuse the same immutable
/// geometry and hardware budget, while their dynamic state remains independent.
#[derive(Debug, Clone)]
pub struct Machine {
    input: Input,
    layout: Layout,
}

impl Machine {
    pub fn from_file(path: &Path) -> Result<Self, String> {
        let raw = fs::read_to_string(path).map_err(|e| format!("read {}: {e}", path.display()))?;
        Self::from_json(&raw)
    }

    pub fn from_json(raw: &str) -> Result<Self, String> {
        let trimmed = raw.strip_prefix('\u{feff}').unwrap_or(raw);
        let value: serde_json::Value =
            serde_json::from_str(trimmed).map_err(|e| format!("bad_schema: {e}"))?;
        let legacy = validation::check_shape(&value)?;
        // Decode the original text so duplicate fields are rejected by Serde.
        let input = if legacy {
            let body: Genome =
                serde_json::from_str(trimmed).map_err(|e| format!("bad_schema: {e}"))?;
            let motors = body
                .joints
                .iter()
                .filter(|j| j.kind == JointKind::Motor)
                .count();
            Input {
                schema: SCHEMA_P15.into(),
                body,
                controls: vec![Control::Constant {}; motors],
            }
        } else {
            serde_json::from_str(trimmed).map_err(|e| format!("bad_schema: {e}"))?
        };
        let layout = validation::validate(&input.body, &input.controls)?;
        Ok(Self { input, layout })
    }

    pub fn body(&self) -> &Genome {
        &self.input.body
    }

    pub fn controls(&self) -> &[Control] {
        &self.input.controls
    }

    pub fn layout(&self) -> &Layout {
        &self.layout
    }

    /// Structural complexity tuple used for LPT batch scheduling.
    pub fn complexity(&self) -> (usize, usize, usize) {
        (
            self.layout.body_count,
            self.input.body.joints.len(),
            self.input.body.rods.len(),
        )
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Rect {
    pub cx: f64,
    pub cy: f64,
    pub angle: f64,
    pub length: f64,
    pub width: f64,
    pub layer: i32,
}

impl Rect {
    pub fn corners(&self) -> [(f64, f64); 4] {
        let c = self.angle.cos();
        let s = self.angle.sin();
        let hl = self.length * 0.5;
        let hw = self.width * 0.5;
        let signs = [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)];
        let mut out = [(0.0, 0.0); 4];
        for (i, (sx, sy)) in signs.iter().enumerate() {
            let lx = sx * hl;
            let ly = sy * hw;
            out[i] = (self.cx + lx * c - ly * s, self.cy + lx * s + ly * c);
        }
        out
    }
}

/// Group welded rods into compact rigid-body indices (matches `archimedes/design.py::_groups`).
fn weld_groups(n_rods: usize, joints: &[Joint]) -> (Vec<usize>, usize) {
    let mut tags: Vec<usize> = (0..n_rods).collect();
    for j in joints {
        if j.kind == JointKind::Weld {
            let ta = tags[j.a];
            let tb = tags[j.b];
            if ta != tb {
                for t in &mut tags {
                    if *t == tb {
                        *t = ta;
                    }
                }
            }
        }
    }
    let mut remap = vec![None; n_rods];
    let mut count = 0;
    for tag in &mut tags {
        *tag = *remap[*tag].get_or_insert_with(|| {
            let id = count;
            count += 1;
            id
        });
    }
    (tags, count)
}

/// Axis-aligned bounding box of all rods and cargo box.
fn bounds(rectangles: impl Iterator<Item = Rect>) -> (f64, f64, f64, f64) {
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for r in rectangles {
        for (x, y) in r.corners() {
            min_x = min_x.min(x);
            min_y = min_y.min(y);
            max_x = max_x.max(x);
            max_y = max_y.max(y);
        }
    }
    (min_x, min_y, max_x, max_y)
}

/// Exact median of a non-empty slice (matches Python `statistics.median`).
pub fn median(values: &mut [f64]) -> f64 {
    let n = values.len();
    let (left, &mut middle, _) = values.select_nth_unstable_by(n / 2, f64::total_cmp);
    if n % 2 == 1 {
        middle
    } else {
        let lower = left
            .iter()
            .copied()
            .max_by(f64::total_cmp)
            .expect("nonempty median");
        0.5 * (lower + middle)
    }
}
