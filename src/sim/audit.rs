use super::{
    Compiled, JointKind, Machine, DEPTH_LIMIT, DRIFT_M, ENERGY_LIMIT, GAP_LIMIT, SAFE_CENTER_X,
};
use crate::physics::{MAX_SHAFT_RATE, TRAVEL_LIMIT};
use rapier2d_f64::prelude::ColliderHandle;
use serde::Serialize;

/// The failed guard, not an attribution of the physical cause. Steps count
/// integrated steps, even when a pre-step check rejects the next step.
#[derive(Debug, Clone, Serialize)]
pub struct Failure {
    pub phase: &'static str,
    pub time_s: f64,
    pub remaining_j: f64,
    pub selected: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub joint: Option<usize>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub bodies: Vec<usize>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub shapes: Vec<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub value: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub limit: Option<f64>,
}

impl Failure {
    pub(super) fn capture(
        c: &Compiled,
        machine: &Machine,
        reason: &str,
        wait: usize,
        phase: &'static str,
        selected: u64,
        drift: f64,
    ) -> Self {
        let w = &c.world;
        let elapsed = if phase == "settle" {
            w.ticks
        } else {
            w.ticks - wait
        };
        let mut failure = Self {
            phase,
            time_s: elapsed as f64 / w.hz as f64,
            remaining_j: c.cell.get(),
            selected,
            joint: None,
            bodies: vec![],
            shapes: vec![],
            value: None,
            limit: None,
        };
        let joints = &machine.body().joints;
        let reading = match reason {
            "penetration" => {
                if let Some(pair) = w.deepest {
                    failure.shapes = pair.map(|h| shape_name(c, machine, h)).into();
                }
                Some((w.max_overlap, DEPTH_LIMIT))
            }
            "anchor_gap" => {
                failure.joint = w.gap_link.and_then(|i| {
                    joints
                        .iter()
                        .enumerate()
                        .filter(|(_, j)| j.kind != JointKind::Weld)
                        .nth(i)
                        .map(|(k, _)| k)
                });
                Some((w.max_gap, GAP_LIMIT))
            }
            "shaft_rate" | "reserve" => w.failed_motor.and_then(|i| {
                failure.joint = joints
                    .iter()
                    .enumerate()
                    .filter(|(_, j)| j.kind == JointKind::Motor)
                    .nth(i)
                    .map(|(k, _)| k);
                let d = &w.drives[i];
                let rate = (w.bodies[d.b].angvel() - w.bodies[d.a].angvel()).abs();
                (reason == "shaft_rate").then_some((rate, MAX_SHAFT_RATE))
            }),
            "travel" => {
                if let Some((a, b)) = w.travel_parts {
                    failure.bodies.push(a);
                    failure.bodies.extend(b);
                }
                Some((w.max_step_ratio, TRAVEL_LIMIT))
            }
            "arithmetic" => {
                failure.bodies.extend(w.invalid_body);
                None
            }
            "energy_rise" => Some((w.peak_excursion, ENERGY_LIMIT)),
            "drift" => Some((drift, DRIFT_M)),
            "ground_edge" => {
                let x = w.bodies[c.body_handles[c.cargo_body_idx]]
                    .position()
                    .transform_point(c.cargo_local)
                    .x
                    .abs();
                Some((x, SAFE_CENTER_X))
            }
            _ => None,
        };
        if let Some((value, limit)) = reading {
            if value.is_finite() {
                failure.value = Some(value);
            }
            failure.limit = Some(limit);
        }
        failure
    }
}

/// Compound colliders are attached in input rod order within a weld group,
/// followed by the optional cargo shape.
fn shape_name(c: &Compiled, machine: &Machine, handle: ColliderHandle) -> String {
    if Some(handle) == c.world.floor_collider {
        return "floor".into();
    }
    if handle == c.cargo_collider {
        return "cargo".into();
    }
    let body = c.world.colliders[handle].user_data as usize;
    let colliders = c.world.bodies[c.body_handles[body]].colliders();
    let rods = machine
        .layout()
        .groups
        .iter()
        .enumerate()
        .filter(|(_, g)| **g == body);
    rods.zip(colliders)
        .find_map(|((rod, _), &h)| (h == handle).then(|| format!("rod:{rod}")))
        .unwrap_or_else(|| format!("body:{body}"))
}
