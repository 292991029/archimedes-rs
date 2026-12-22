//! Import invariants shared by legacy P1 and plain.1 machines.
use std::collections::{HashMap, HashSet};
use std::f64::consts::TAU;

use serde_json::Value;

use super::{
    bounds, weld_groups, Control, Genome, Joint, JointKind, Layout, Rect, Rod, KG_M, MATERIAL_KG,
    MAX_TOTAL, SCHEMA_P1, SCHEMA_P15, SENSOR_KG, WIDTH,
};

const MAX_RODS: usize = 32;
const MAX_MOTORS: usize = 6;
const MAX_RATE: f64 = 8.0;
const EPS: f64 = 1e-8;
const RANK_EPS: f64 = 1e-7;
type Point = (f64, f64);
type Check<T> = Result<T, &'static str>;

// Serde can also read structs from positional arrays. This format only admits
// named records. Bound the graph before constructing index-dependent data.
pub(super) fn check_shape(value: &Value) -> Check<bool> {
    let legacy = match value["schema"].as_str() {
        Some(SCHEMA_P1) => true,
        Some(SCHEMA_P15) => false,
        _ => return Err("bad_schema"),
    };
    let body = if legacy { value } else { &value["body"] };
    if body["schema"] != SCHEMA_P1 || !body["cargo"].is_object() {
        return Err("bad_schema");
    }
    let rods = body["rods"].as_array().ok_or("rod_count")?;
    let joints = body["joints"].as_array().ok_or("joint_count")?;
    if !(2..=MAX_RODS).contains(&rods.len()) {
        return Err("rod_count");
    }
    if !(rods.len() - 1..=2 * MAX_RODS).contains(&joints.len()) {
        return Err("joint_count");
    }
    if !rods.iter().chain(joints).all(Value::is_object) {
        return Err("bad_schema");
    }
    // A JSON enum can also be encoded as {"motor":null}. The machine format
    // allows only the string spelling of the joint kind.
    if joints
        .iter()
        .any(|j| !matches!(j["kind"].as_str(), Some("motor" | "pin" | "weld")))
    {
        return Err("joint_kind");
    }
    if !legacy {
        let controls = value["controls"].as_array().ok_or("control_schema")?;
        if controls.len() > MAX_MOTORS || !controls.iter().all(Value::is_object) {
            return Err("control_schema");
        }
        for control in controls {
            if !matches!(
                control["mode"].as_str(),
                Some("constant" | "periodic" | "contact" | "hybrid" | "speed")
            ) {
                return Err("control_mode");
            }
        }
    }
    Ok(legacy)
}

fn check_control(control: Control) -> Check<()> {
    let second = match control {
        Control::Constant {} => return Ok(()),
        Control::Speed { second } | Control::Contact { second, .. } => second,
        Control::Periodic {
            second,
            period,
            phase,
        }
        | Control::Hybrid {
            second,
            period,
            phase,
            ..
        } => {
            if !(4..=120).contains(&period) || period % 2 != 0 || phase >= period / 2 {
                return Err("clock");
            }
            second
        }
    };
    if second == 0.0 || second.abs() > MAX_RATE || !second.is_finite() {
        return Err("second_rate");
    }
    if control.side() > 1 {
        return Err("sense_side");
    }
    Ok(())
}

fn ordered(a: usize, b: usize) -> (usize, usize) {
    (a.min(b), a.max(b))
}

fn distance(a: Point, b: Point) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

pub(super) fn validate(g: &Genome, controls: &[Control]) -> Check<Layout> {
    let n = g.rods.len();
    if g.cargo.host >= n {
        return Err("cargo_host");
    }
    if !matches!(g.cargo.side, -1 | 1) || !(0.0..=1.0).contains(&g.cargo.u) {
        return Err("cargo_mount");
    }
    let mut length = 0.0;
    for r in &g.rods {
        if !matches!(r.layer, 0 | 1) {
            return Err("layer");
        }
        if !(0.18..=1.20).contains(&r.length) {
            return Err("length");
        }
        if !(r.x.abs() <= 100.0 && r.y.abs() <= 100.0 && r.angle.abs() <= TAU) {
            return Err("pose");
        }
        length += r.length;
    }
    if length > MAX_TOTAL + 1e-10 {
        return Err("material");
    }

    let mut seen = HashSet::new();
    let mut welds = HashMap::new();
    let mut hinges = Vec::new();
    let mut joint_masses = Vec::with_capacity(g.joints.len());
    let mut motors = 0;
    let mut sensors = 0;
    for j in &g.joints {
        if j.a >= n || j.b >= n {
            return Err("joint_index");
        }
        if j.a == j.b {
            return Err("self_joint");
        }
        let pair = ordered(j.a, j.b);
        if !seen.insert(pair) {
            return Err("duplicate_joint");
        }
        if !(0.0..=1.0).contains(&j.u) || !(0.0..=1.0).contains(&j.v) {
            return Err("anchor_range");
        }
        let anchor = j.anchor(&g.rods);
        if distance(anchor, g.rods[j.b].at(j.v)) > EPS {
            return Err("anchor_mismatch");
        }
        let mut mass = j.kind.mass();
        if j.kind == JointKind::Motor {
            if !(j.rate.abs() > 0.0
                && j.rate.abs() <= MAX_RATE
                && j.torque > 0.0
                && j.torque <= 4.0)
            {
                return Err("motor_range");
            }
            if motors == MAX_MOTORS {
                return Err("motor_count");
            }
            let control = *controls.get(motors).ok_or("motor_count_mismatch")?;
            check_control(control)?;
            if control.has_sensor() {
                mass += SENSOR_KG;
                sensors += 1;
            }
            motors += 1;
        } else if j.rate != 0.0 || j.torque != 0.0 {
            return Err("inactive_drive");
        }
        joint_masses.push(mass);
        if j.kind == JointKind::Weld {
            welds.insert(pair, anchor);
        } else {
            if g.rods[j.a].layer == g.rods[j.b].layer {
                return Err("same_layer_pivot");
            }
            hinges.push(j);
        }
    }
    if motors != controls.len() {
        return Err("motor_count_mismatch");
    }
    if length * KG_M + joint_masses.iter().sum::<f64>() > MATERIAL_KG + 1e-10 {
        return Err("over_budget");
    }

    let (groups, body_count) = weld_groups(n, &g.joints);
    check_motion(&g.rods, &groups, body_count, &hinges)?;
    let rods: Vec<_> = g.rods.iter().map(Rod::rect).collect();
    let cargo = g.cargo.rect(&g.rods);
    for (i, &a) in rods.iter().enumerate() {
        for (k, &b) in rods.iter().enumerate().skip(i + 1) {
            if overlap(a, b) && !welds.get(&(i, k)).is_some_and(|&p| local_weld(a, b, p)) {
                return Err("rod_overlap");
            }
        }
        if overlap(a, cargo) {
            return Err("cargo_overlap");
        }
    }
    let (min_x, min_y, max_x, max_y) = bounds(rods.into_iter().chain([cargo]));
    if (max_x - min_x).max(max_y - min_y) > 4.0 + EPS {
        return Err("span");
    }
    Ok(Layout {
        groups,
        body_count,
        cargo,
        min_y,
        joint_masses,
        sensors,
    })
}

// The four rectangle axes are the only possible separating axes. Faces may touch.
fn overlap(a: Rect, b: Rect) -> bool {
    if a.layer != b.layer {
        return false;
    }
    let (dx, dy) = (a.cx - b.cx, a.cy - b.cy);
    if dx.abs().max(dy.abs()) > 0.5 * (a.length + b.length + a.width + b.width) {
        return false;
    }
    let (s, c) = a.angle.sin_cos();
    let (v, u) = b.angle.sin_cos();
    let co = (c * u + s * v).abs();
    let si = (c * v - s * u).abs();
    2.0 * (dx * c + dy * s).abs() < a.length + b.length * co + b.width * si - EPS
        && 2.0 * (dy * c - dx * s).abs() < a.width + b.length * si + b.width * co - EPS
        && 2.0 * (dx * u + dy * v).abs() < b.length + a.length * co + a.width * si - EPS
        && 2.0 * (dy * u - dx * v).abs() < b.width + a.length * si + a.width * co - EPS
}

// Clip A against B. Every corner of the intersection must lie within the weld hub.
fn local_weld(a: Rect, b: Rect, anchor: Point) -> bool {
    let mut poly = a.corners().to_vec();
    let edges = b.corners();
    for i in 0..4 {
        let p = edges[i];
        let q = edges[(i + 1) % 4];
        let side = |v: Point| (q.0 - p.0) * (v.1 - p.1) - (q.1 - p.1) * (v.0 - p.0);
        let mut clipped = Vec::with_capacity(8);
        for (k, &v) in poly.iter().enumerate() {
            let w = poly[(k + 1) % poly.len()];
            let (dv, dw) = (side(v), side(w));
            if dv >= 0.0 {
                clipped.push(v);
            }
            if (dv >= 0.0) != (dw >= 0.0) {
                let t = dv / (dv - dw);
                clipped.push((v.0 + t * (w.0 - v.0), v.1 + t * (w.1 - v.1)));
            }
        }
        if clipped.is_empty() {
            return false;
        }
        poly = clipped;
    }
    poly.iter()
        .all(|&p| distance(anchor, p) <= 1.5 * WIDTH + EPS)
}

fn check_motion(rods: &[Rod], groups: &[usize], count: usize, hinges: &[&Joint]) -> Check<()> {
    let mut adjacent = vec![Vec::new(); count];
    let mut pairs = HashSet::new();
    for (k, j) in hinges.iter().enumerate() {
        let (a, b) = (groups[j.a], groups[j.b]);
        if a == b {
            return Err("internal_hinge");
        }
        if !pairs.insert(ordered(a, b)) {
            return Err("parallel_hinges");
        }
        adjacent[a].push((b, k, 1.0));
        adjacent[b].push((a, k, -1.0));
    }

    // Store signed paths in a spanning tree of welded bodies. A non-tree edge
    // closes one cycle with three constraints (rotation and two translations).
    let h = hinges.len();
    let mut paths = vec![vec![0.0; h]; count];
    let mut visited = vec![false; count];
    let mut tree = vec![false; h];
    let mut stack = vec![0];
    visited[0] = true;
    while let Some(a) = stack.pop() {
        for &(b, k, sign) in &adjacent[a] {
            if !visited[b] {
                visited[b] = true;
                tree[k] = true;
                paths[b] = paths[a].clone();
                paths[b][k] = sign;
                stack.push(b);
            }
        }
    }
    if visited.contains(&false) {
        return Err("disconnected");
    }
    if h == count - 1 {
        return Ok(());
    }
    let origin = rods[0].at(0.5);
    let xy: Vec<_> = hinges
        .iter()
        .map(|j| {
            let p = j.anchor(rods);
            (p.0 - origin.0, p.1 - origin.1)
        })
        .collect();
    let mut rows = Vec::new();
    for (k, j) in hinges.iter().enumerate() {
        if tree[k] {
            continue;
        }
        let a = &paths[groups[j.a]];
        let b = &paths[groups[j.b]];
        let mut signs: Vec<f64> = a.iter().zip(b).map(|(u, v)| u - v).collect();
        signs[k] = 1.0;
        let dx = signs.iter().zip(&xy).map(|(s, p)| s * p.1).collect();
        let dy = signs.iter().zip(&xy).map(|(s, p)| -s * p.0).collect();
        rows.extend([signs, dx, dy]);
    }

    // Match the reference's rank tolerance and reject any pivot whose rate
    // vanishes for every assignment of the free rates.
    let mut pivot = vec![false; h];
    let mut rank = 0;
    for (col, is_pivot) in pivot.iter_mut().enumerate() {
        if rank == rows.len() {
            break;
        }
        let mut best = rank;
        for i in rank + 1..rows.len() {
            if rows[i][col].abs() > rows[best][col].abs() {
                best = i;
            }
        }
        let coeff = rows[best][col];
        if coeff.abs() < RANK_EPS {
            continue;
        }
        rows.swap(rank, best);
        let normalized: Vec<_> = rows[rank].iter().map(|v| v / coeff).collect();
        for (i, row) in rows.iter_mut().enumerate() {
            if i != rank {
                let f = row[col];
                for (v, p) in row.iter_mut().zip(&normalized) {
                    *v -= f * p;
                }
            }
        }
        rows[rank] = normalized;
        *is_pivot = true;
        rank += 1;
    }
    if rank != rows.len() {
        return Err("singular_loop");
    }
    for row in &rows {
        if !row
            .iter()
            .zip(&pivot)
            .any(|(v, &fixed)| !fixed && v.abs() > RANK_EPS)
        {
            return Err("locked_hinge");
        }
    }
    Ok(())
}
