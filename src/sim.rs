//! `plain.1` compiler, causal 20 Hz controllers, paired ON/OFF evaluator & fragile-cargo telemetry.
use std::collections::HashMap;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;
use std::time::Instant;

use rapier2d_f64::prelude::*;
use serde::Serialize;

use crate::physics::{AbortReason, Bar, Battery, PointMass, World, EMPTY_J, FLOOR_HALF_WIDTH};
use crate::schema::{
    median, Control, JointKind, Machine, BATTERY_KG, CARGO_KG, CONTROL_HZ, COPPER, G, JOULES, KG_M,
    MAX_TOTAL, SENSOR_W, START_GAP,
};

mod audit;
mod metrics;
pub mod protocol;
mod replay;
mod settings;
#[cfg(test)]
mod tests;
use audit::Failure;
use metrics::{CargoMonitor, CargoStats, History, Motion};
use replay::{Geometry, Replay};
pub use settings::{ControlMode, Evaluation, Scene};

pub const WORK_S: usize = 20;
pub const COAST_S: usize = 2;
pub const DURATION_S: usize = WORK_S + COAST_S;
pub const SETTLE_MIN_S: usize = 1;
pub const SETTLE_MAX_S: usize = 8;
pub const QUIET_S: f64 = 0.5;
pub const KINETIC_J: f64 = 0.01;
pub const POINT_SPEED: f64 = 0.05;
pub const DRIFT_M: f64 = 0.05;
pub const GAP_LIMIT: f64 = 0.005;
pub const DEPTH_LIMIT: f64 = 0.015;
pub const ENERGY_LIMIT: f64 = 0.2;
pub const DEFAULT_SOLVES: usize = 8;
pub(super) const SAFE_CENTER_X: f64 = FLOOR_HALF_WIDTH - (MAX_TOTAL + 2.0);

#[derive(Debug, Clone, PartialEq)]
struct StartState {
    tick: usize,
    battery: f64,
    last_touch: Vec<isize>,
    last_box: isize,
    bodies: Vec<[f64; 7]>,
}

impl StartState {
    fn capture(c: &Compiled, last_touch: &[isize], last_box: isize) -> Self {
        let bodies = c
            .body_handles
            .iter()
            .map(|&handle| {
                let b = &c.world.bodies[handle];
                let p = b.translation();
                let v = b.linvel();
                let r = b.rotation();
                [p.x, p.y, r.cos(), r.sin(), v.x, v.y, b.angvel()]
            })
            .collect();
        Self {
            tick: c.world.ticks,
            battery: c.cell.get(),
            last_touch: last_touch.to_vec(),
            last_box,
            bodies,
        }
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct TrialSummary {
    pub mode: String,
    pub hz: usize,
    pub iterations: usize,
    pub reason: Option<String>,
    pub steps: usize,
    pub wait_s: f64,
    pub retained: f64,
    pub final_cargo: f64,
    pub final_com: f64,
    pub used_j: f64,
    pub positive_j: f64,
    pub heat_j: f64,
    pub sensor_j: f64,
    pub balance_error_j: f64,
    pub box_contact_s: f64,
    pub box_inverted_s: f64,
    pub box_peak_ns: f64,
    pub box_turns: f64,
    pub max_tilt_deg: f64,
    pub max_shock_g: f64,
    pub gap_m: f64,
    pub depth_m: f64,
    pub excursion_j: f64,
    pub travel_ratio: f64,
    pub switches: usize,
    pub changes: Vec<usize>,
    pub delivery: CargoStats,
    #[serde(flatten)]
    pub motion: Option<Motion>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub failure: Option<Failure>,
    #[serde(flatten)]
    pub replay: Option<Replay>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub elapsed_ms: Option<f64>,
}

#[derive(Debug, Clone, Serialize)]
pub struct Retry {
    pub iterations: usize,
    pub mode: String,
    pub steps: usize,
    pub off_steps: usize,
    pub on_steps: usize,
    pub failure: Option<Failure>,
    pub excursion_j: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct PairedSummary {
    pub scene: Scene,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub geometry: Option<Geometry>,
    pub hz: usize,
    pub iterations: usize,
    pub distance: Option<f64>,
    pub reason: Option<String>,
    pub on: Option<TrialSummary>,
    pub off: TrialSummary,
    pub energy_retries: Vec<Retry>,
    pub total_steps: usize,
    pub solver_work: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub elapsed_ms: Option<f64>,
}

struct Compiled {
    world: World,
    cell: RcBattery,
    body_handles: Vec<RigidBodyHandle>,
    motor_torques: Vec<f64>,
    cargo_body_idx: usize,
    cargo_local: Vector,
    cargo_collider: ColliderHandle,
    cargo_up: Vector,
}

type RcBattery = std::rc::Rc<Battery>;

fn compile_machine(
    machine: &Machine,
    options: &Evaluation,
    iterations: usize,
    geometry: &mut Option<Geometry>,
) -> Compiled {
    let scene = options.scene;
    let g = machine.body();
    let layout = machine.layout();
    let groups = &layout.groups;
    let n_bodies = layout.body_count;
    let rotated;
    let (rods, cargo_rect, min_y) = if let Some(theta) = scene.tilt() {
        let (s, c) = theta.sin_cos();
        rotated = g
            .rods
            .iter()
            .map(|r| crate::schema::Rod {
                x: c * r.x - s * r.y,
                y: s * r.x + c * r.y,
                angle: r.angle + theta,
                ..*r
            })
            .collect::<Vec<_>>();
        let cargo = g.cargo.rect(&rotated);
        let bottom = rotated
            .iter()
            .map(|r| r.rect())
            .chain([cargo])
            .flat_map(|r| r.corners())
            .map(|(_, y)| y)
            .fold(f64::INFINITY, f64::min);
        (&rotated, cargo, bottom)
    } else {
        (&g.rods, layout.cargo, layout.min_y)
    };
    let offset = (-cargo_rect.cx, START_GAP - min_y);

    let mut world = World::new(options.hz, G, true, false, true, iterations);
    if let Some(floor) = world.floor_collider {
        world.colliders[floor].set_friction(scene.friction());
    }
    let cell = Battery::new(JOULES);

    let mut bars: Vec<Vec<Bar>> = vec![Vec::new(); n_bodies];
    let mut points: Vec<Vec<PointMass>> = vec![Vec::new(); n_bodies];
    for (i, r) in rods.iter().enumerate() {
        let rc = r.rect();
        bars[groups[i]].push(Bar {
            length: rc.length,
            width: rc.width,
            kg_m: KG_M,
            angle: rc.angle,
            x: rc.cx,
            y: rc.cy,
            layer: rc.layer,
        });
    }
    let host_idx = g.cargo.host;
    let host_group = groups[host_idx];
    bars[host_group].push(Bar {
        length: cargo_rect.length,
        width: cargo_rect.width,
        kg_m: scene.payload() / cargo_rect.length,
        angle: cargo_rect.angle,
        x: cargo_rect.cx,
        y: cargo_rect.cy,
        layer: cargo_rect.layer,
    });
    points[host_group].push(PointMass {
        mass: BATTERY_KG,
        x: cargo_rect.cx,
        y: cargo_rect.cy,
        inertia: 0.0,
    });

    for (j, mass) in g.joints.iter().zip(&layout.joint_masses) {
        let half = mass * 0.5;
        let (ax, ay) = j.anchor(rods);
        for side in [j.a, j.b] {
            points[groups[side]].push(PointMass {
                mass: half,
                x: ax,
                y: ay,
                inertia: 0.0,
            });
        }
    }

    let mut body_handles = Vec::with_capacity(n_bodies);
    let mut centers = Vec::with_capacity(n_bodies);
    let mut cargo_collider = None;
    for i in 0..n_bodies {
        let (b_idx, center, last_col) =
            world.add_compound(&bars[i], &points[i], offset, 0.0, 0.8, false);
        body_handles.push(world.parts[b_idx].handle);
        centers.push(center);
        if i == host_group {
            cargo_collider = Some(last_col);
        }
    }

    let mut motor_torques = Vec::with_capacity(machine.controls().len());
    for j in &g.joints {
        if j.kind == JointKind::Weld {
            continue;
        }
        let a = body_handles[groups[j.a]];
        let b = body_handles[groups[j.b]];
        let (ax, ay) = j.anchor(rods);
        let j_idx = world.add_revolute_joint(a, b, (ax + offset.0, ay + offset.1), true);
        if j.kind == JointKind::Motor {
            world.add_drive(j_idx, j.rate, 0.0, cell.clone(), COPPER);
            motor_torques.push(j.torque);
        }
    }
    debug_assert_eq!(motor_torques.len(), machine.controls().len());

    let cargo_local = Vector::new(
        cargo_rect.cx - centers[host_group].0,
        cargo_rect.cy - centers[host_group].1,
    );
    let (s, c) = rods[host_idx].angle.sin_cos();
    if options.record && geometry.is_none() {
        *geometry = Some(Geometry::new(machine, rods, cargo_rect, &centers));
    }
    Compiled {
        world,
        cell,
        body_handles,
        motor_torques,
        cargo_body_idx: host_group,
        cargo_local,
        cargo_collider: cargo_collider.expect("cargo collider"),
        cargo_up: Vector::new(-s, c) * g.cargo.side as f64,
    }
}

fn advance(w: &mut World) -> Result<(), AbortReason> {
    w.step()?;
    if w.max_gap > GAP_LIMIT {
        return Err(AbortReason::AnchorGap);
    }
    if w.max_overlap > DEPTH_LIMIT {
        return Err(AbortReason::Penetration);
    }
    if w.peak_excursion > ENERGY_LIMIT {
        return Err(AbortReason::EnergyRise);
    }
    Ok(())
}

fn is_quiet(w: &World) -> bool {
    let mut ke = 0.0;
    for p in &w.parts {
        let b = &w.bodies[p.handle];
        let v = b.linvel();
        let om = b.angvel();
        let v2 = v.x * v.x + v.y * v.y;
        ke += 0.5 * (p.mass * v2 + p.moment * om * om);
        if ke > KINETIC_J || v2.sqrt() + p.radius * om.abs() > POINT_SPEED {
            return false;
        }
    }
    true
}

fn record_ground(w: &World, last: &mut [isize], box_col: ColliderHandle) -> Option<f64> {
    let mut impulse = None;
    for &(body, shape, normal) in &w.floor_contacts {
        last[body] = w.ticks as isize;
        if shape == box_col {
            impulse = Some(normal);
        }
    }
    impulse
}

#[derive(Clone, Default)]
struct SpeedSensor {
    previous: Option<Rotation>,
    slow: u8,
}

impl SpeedSensor {
    fn sample(&mut self, relative: Rotation, previous_target: f64, selected: bool) -> bool {
        let Some(previous) = self.previous.replace(relative) else {
            return false;
        };
        // At 32 rad/s and 20 Hz a shaft turns at most 1.6 rad per sample.
        // The signed shortest arc is unambiguous, even when either body crosses ±π.
        let speed = previous.angle_between(&relative) * CONTROL_HZ as f64;
        if speed / previous_target < 0.20 {
            self.slow += 1;
            if self.slow == 3 {
                self.slow = 0;
                return !selected;
            }
        } else {
            self.slow = 0;
        }
        selected
    }
}

fn contact_bits(last: &[isize], ticks: isize, window: isize) -> u64 {
    let mut mask = 0_u64;
    for (i, &t) in last.iter().enumerate() {
        if t > ticks - window && i < 64 {
            mask |= 1_u64 << i;
        }
    }
    mask
}

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
struct OffCacheKey {
    body_json: Vec<u8>,
    sensor_bits: u8,
    hz: usize,
    iterations: usize,
    scene: Scene,
    record: bool,
}

impl OffCacheKey {
    fn new(machine: &Machine, options: &Evaluation, iterations: usize) -> Self {
        let mut sensor_bits = 0_u8;
        for (j, c) in machine.controls().iter().enumerate() {
            if c.has_sensor() {
                sensor_bits |= 1_u8 << j;
            }
        }
        Self {
            body_json: serde_json::to_vec(machine.body()).expect("validated body"),
            sensor_bits,
            hz: options.hz,
            iterations,
            scene: options.scene,
            record: options.record,
        }
    }
}

#[derive(Clone)]
struct CachedOff {
    trial: TrialSummary,
    start: Option<StartState>,
    geometry: Option<Geometry>,
}

/// Thread-safe cache of unpowered (`off`) baseline trials for control-only screening,
/// diagnostics (`first`/`second`/`tape`), and certification runs.
#[derive(Default)]
pub struct OffCache {
    entries: Mutex<HashMap<OffCacheKey, CachedOff>>,
    hits: AtomicUsize,
    misses: AtomicUsize,
    saved_steps: AtomicUsize,
    saved_solver_work: AtomicUsize,
}

impl OffCache {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn hits(&self) -> usize {
        self.hits.load(Ordering::Relaxed)
    }

    pub fn misses(&self) -> usize {
        self.misses.load(Ordering::Relaxed)
    }

    pub fn saved_steps(&self) -> usize {
        self.saved_steps.load(Ordering::Relaxed)
    }

    pub fn saved_solver_work(&self) -> usize {
        self.saved_solver_work.load(Ordering::Relaxed)
    }

    pub fn len(&self) -> usize {
        self.entries.lock().expect("off cache poisoned").len()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

fn run_trial(
    machine: &Machine,
    options: &Evaluation,
    iterations: usize,
    mode: Option<ControlMode<'_>>,
    capture_tape: bool,
    start: &mut Option<StartState>,
    geometry: &mut Option<Geometry>,
) -> (TrialSummary, Option<Vec<u64>>) {
    let powered = mode.is_some();
    let hz = options.hz;
    let t_start = options.timings.then(Instant::now);
    let mut c = compile_machine(machine, options, iterations, geometry);
    let window = (hz / CONTROL_HZ) as isize;
    let n_bodies = c.body_handles.len();
    let mut last_touch = vec![-window; n_bodies];
    let mut last_box = -window;
    let mut replay = options.record.then(|| Replay::new(n_bodies));
    let mut captured_tape = (capture_tape && powered).then(|| Vec::with_capacity(WORK_S * CONTROL_HZ));

    let mut reason: Option<&'static str> = None;
    let mut phase = "settle";
    let cargo_handle = c.body_handles[c.cargo_body_idx];

    // 1. Natural settling (unpowered).
    let quiet_needed = (QUIET_S * hz as f64).round() as usize;
    let mut quiet = 0_usize;
    let mut settled = false;
    for _ in 0..(SETTLE_MAX_S * hz) {
        if let Err(e) = advance(&mut c.world) {
            reason = Some(e.as_str());
            break;
        }
        let cargo_x = c.world.bodies[cargo_handle]
            .position()
            .transform_point(c.cargo_local)
            .x;
        if cargo_x.abs() >= SAFE_CENTER_X {
            reason = Some("ground_edge");
            break;
        }
        if record_ground(&c.world, &mut last_touch, c.cargo_collider).is_some() {
            last_box = c.world.ticks as isize;
        }
        if let Some(trace) = &mut replay {
            trace.advance(&c);
        }
        if is_quiet(&c.world) {
            quiet += 1;
        } else {
            quiet = 0;
        }
        if c.world.ticks >= SETTLE_MIN_S * hz && quiet >= quiet_needed {
            settled = true;
            break;
        }
    }
    if reason.is_none() && !settled {
        reason = Some("still_moving");
    }
    let wait_ticks = c.world.ticks;
    if settled {
        let state = StartState::capture(&c, &last_touch, last_box);
        if !powered {
            *start = Some(state);
        } else if start.as_ref() != Some(&state) {
            reason = Some("unmatched_start");
        }
    }

    let total_mass: f64 = c.world.parts.iter().map(|p| p.mass).sum();

    let mut retained = 0.0;
    let mut final_cargo = 0.0;
    let mut final_com = 0.0;
    let mut sensor_spent = 0.0;
    let mut monitor = CargoMonitor::new(hz);
    let mut at_cut = None;
    let mut motion = None;
    let mut selected = 0_u64;
    let mut changes = vec![0_usize; machine.controls().len()];
    let mut max_drift = 0.0_f64;
    let mut box_peak_ns = 0.0_f64;
    let mut box_turns = 0.0;

    if reason.is_none() {
        let x0 = c.world.bodies[cargo_handle]
            .position()
            .transform_point(c.cargo_local)
            .x;
        let center0 = c.world.mass_x / total_mass;
        let potential0 = c.world.mass_y * G;
        let mut box_angle = replay::Angle::default();
        box_angle.update(*c.world.bodies[cargo_handle].rotation());
        let initial_angle = box_angle.radians();
        let first_mask = contact_bits(&last_touch, c.world.ticks as isize, window);

        let channels = machine.controls();
        let targets0: Vec<f64> = c.world.drives.iter().map(|d| d.target).collect();
        let sides: Vec<usize> = c
            .world
            .drives
            .iter()
            .zip(channels.iter())
            .map(|(d, ch)| {
                let h = if ch.side() != 0 { d.b } else { d.a };
                c.body_handles
                    .iter()
                    .position(|&bh| bh == h)
                    .expect("drive body")
            })
            .collect();
        let mut speed_sensors = vec![SpeedSensor::default(); channels.len()];
        let sensor_fee = machine.layout().sensors as f64 * SENSOR_W * c.world.dt;

        for (d, &t_max) in c.world.drives.iter_mut().zip(c.motor_torques.iter()) {
            d.torque = if powered { t_max } else { 0.0 };
        }

        let period = hz / CONTROL_HZ;
        let total_ticks = DURATION_S * hz;
        let work_ticks = WORK_S * hz;
        let mut history = History::new(hz);
        let mut landed = false;
        phase = "work";

        for tick in 0..total_ticks {
            if tick == work_ticks {
                phase = "coast";
                at_cut = Some(monitor.snapshot());
                for d in &mut c.world.drives {
                    d.torque = 0.0;
                }
            }
            let working = tick < work_ticks;
            if tick % period == 0 {
                let sample_idx = tick / period;
                let update_ctrl = mode.is_some() && working && c.cell.get() > EMPTY_J;
                let need_contacts = replay.is_some()
                    || (update_ctrl && matches!(mode, Some(ControlMode::On)));
                let contacts = need_contacts
                    .then(|| contact_bits(&last_touch, c.world.ticks as isize, window));
                if let (true, Some(ctrl_mode)) = (update_ctrl, mode) {
                    let mut next_sel = 0_u64;
                    match ctrl_mode {
                        ControlMode::First => {
                            for (j, &ch) in channels.iter().enumerate() {
                                if matches!(ch, Control::Constant {}) {
                                    continue;
                                }
                                if sample_idx > 0 && (selected & (1_u64 << j)) != 0 {
                                    changes[j] += 1;
                                }
                                c.world.drives[j].target = targets0[j];
                            }
                        }
                        ControlMode::Second => {
                            for (j, &ch) in channels.iter().enumerate() {
                                let Some(second) = ch.second() else {
                                    continue;
                                };
                                next_sel |= 1_u64 << j;
                                if sample_idx > 0 && (selected & (1_u64 << j)) == 0 {
                                    changes[j] += 1;
                                }
                                c.world.drives[j].target = second;
                            }
                        }
                        ControlMode::Tape(tape) => {
                            let mask = tape[sample_idx];
                            for (j, &ch) in channels.iter().enumerate() {
                                let Some(second) = ch.second() else {
                                    continue;
                                };
                                let was_second = (selected & (1_u64 << j)) != 0;
                                let use_second = (mask & (1_u64 << j)) != 0;
                                if use_second {
                                    next_sel |= 1_u64 << j;
                                }
                                if sample_idx > 0 && was_second != use_second {
                                    changes[j] += 1;
                                }
                                c.world.drives[j].target =
                                    if use_second { second } else { targets0[j] };
                            }
                        }
                        ControlMode::On => {
                            let contacts = contacts.unwrap();
                            let pulse = |cycle: usize, phase: usize| {
                                (sample_idx + phase) % cycle >= cycle / 2
                            };
                            for (j, &ch) in channels.iter().enumerate() {
                                let shifted = (contacts ^ first_mask) & (1 << sides[j]) != 0;
                                let was_second = selected & (1 << j) != 0;
                                let (use_second, second) = match ch {
                                    Control::Constant {} => continue,
                                    Control::Periodic {
                                        second,
                                        period,
                                        phase,
                                    } => (pulse(period, phase), second),
                                    Control::Contact { second, .. } => (shifted, second),
                                    Control::Hybrid {
                                        second,
                                        period,
                                        phase,
                                        ..
                                    } => (pulse(period, phase) ^ shifted, second),
                                    Control::Speed { second } => {
                                        let d = &c.world.drives[j];
                                        let relative = c.world.bodies[d.a].rotation().inverse()
                                            * *c.world.bodies[d.b].rotation();
                                        (
                                            speed_sensors[j].sample(relative, d.target, was_second),
                                            second,
                                        )
                                    }
                                };
                                if use_second {
                                    next_sel |= 1_u64 << j;
                                }
                                if sample_idx > 0 && was_second != use_second {
                                    changes[j] += 1;
                                }
                                c.world.drives[j].target =
                                    if use_second { second } else { targets0[j] };
                            }
                        }
                    }
                    selected = next_sel;
                }
                if working {
                    if let Some(tape) = &mut captured_tape {
                        tape.push(selected);
                    }
                }
                if let Some(trace) = &mut replay {
                    let now = c.world.ticks as isize;
                    trace.sample(
                        &c,
                        final_cargo,
                        final_com,
                        contacts.unwrap(),
                        selected,
                        last_box > now - window,
                    );
                }
            }
            if working && powered && sensor_fee > 0.0 {
                let rem = c.cell.get();
                let paid = rem.min(sensor_fee);
                c.cell.set(rem - paid);
                sensor_spent += paid;
            }
            if let Err(e) = advance(&mut c.world) {
                reason = Some(e.as_str());
                break;
            }
            let box_impulse = record_ground(&c.world, &mut last_touch, c.cargo_collider);
            if let Some(impulse) = box_impulse {
                last_box = c.world.ticks as isize;
                if working {
                    box_peak_ns = box_peak_ns.max(impulse);
                }
            }
            if let Some(trace) = &mut replay {
                trace.advance(&c);
            }
            let cargo_body = &c.world.bodies[cargo_handle];
            let cargo_rot = *cargo_body.rotation();
            let cargo_arm = cargo_rot * c.cargo_local;
            let cargo_t = cargo_body.translation();
            let cargo_x = cargo_t.x + cargo_arm.x;
            let cargo_y = cargo_t.y + cargo_arm.y;
            if cargo_x.abs() >= SAFE_CENTER_X {
                reason = Some("ground_edge");
                break;
            }
            let v = cargo_body.linvel();
            let om = cargo_body.angvel();
            let cargo_v = (v.x - om * cargo_arm.y, v.y + om * cargo_arm.x);
            let dx = cargo_x - x0;
            let dm = c.world.mass_x / total_mass - center0;
            final_cargo = dx;
            final_com = dm;
            history.progress(
                tick,
                dx.min(dm),
                potential0 - c.world.mass_y * G,
                c.cell.capacity - c.cell.get(),
            );
            if !powered {
                max_drift = max_drift.max(dx.abs()).max(dm.abs());
            }
            monitor.observe(box_impulse.is_some(), (cargo_rot * c.cargo_up).y, cargo_v);
            if working {
                box_angle.update(cargo_rot);
                history.work(cargo_y, c.world.floor_contacts.is_empty());
            } else if !c.world.floor_contacts.is_empty() {
                landed = true;
            }
        }

        box_turns = (box_angle.radians() - initial_angle) / std::f64::consts::TAU;
        if reason.is_none() {
            phase = "finish";
            if let Some(trace) = &mut replay {
                let now = c.world.ticks as isize;
                trace.sample(
                    &c,
                    final_cargo,
                    final_com,
                    contact_bits(&last_touch, now, window),
                    selected,
                    last_box > now - window,
                );
            }
            history.off_peak = max_drift;
            let complete = history.finish();
            retained = complete.seconds[WORK_S - 1].min(complete.seconds[DURATION_S - 1]);
            motion = Some(complete);
            if !landed {
                reason = Some("airborne");
            } else if !powered && max_drift > DRIFT_M {
                reason = Some("drift");
            }
        }
    }

    let positive_j: f64 = c.world.drives.iter().map(|d| d.spent).sum();
    let heat_j: f64 = c.world.drives.iter().map(|d| d.loss_spent).sum();
    let used_j = c.cell.capacity - c.cell.get();
    let balance_error = (used_j - positive_j - heat_j - sensor_spent).abs();
    if reason.is_none() {
        if !(0.0..=c.cell.capacity).contains(&c.cell.get())
            || !balance_error.is_finite()
            || balance_error > 1e-8
        {
            reason = Some("accounting");
        } else if !powered && used_j != 0.0 {
            reason = Some("idle_power");
        }
    }
    let delivery = monitor.snapshot();
    let work = at_cut.as_ref().unwrap_or(&delivery);
    let summary = TrialSummary {
        mode: mode.map_or("off", ControlMode::as_str).to_string(),
        hz,
        iterations,
        reason: reason.map(str::to_string),
        steps: c.world.ticks,
        wait_s: wait_ticks as f64 / hz as f64,
        retained,
        final_cargo,
        final_com,
        used_j,
        positive_j,
        heat_j,
        sensor_j: sensor_spent,
        balance_error_j: balance_error,
        box_contact_s: work.box_contact_s,
        box_inverted_s: work.box_inverted_s,
        box_peak_ns,
        box_turns,
        max_tilt_deg: work.max_tilt_deg,
        max_shock_g: work.max_shock_g,
        gap_m: c.world.max_gap,
        depth_m: c.world.max_overlap,
        excursion_j: c.world.peak_excursion,
        travel_ratio: c.world.max_step_ratio,
        switches: changes.iter().sum(),
        changes,
        delivery,
        motion,
        failure: reason
            .map(|r| Failure::capture(&c, machine, r, wait_ticks, phase, selected, max_drift)),
        replay,
        elapsed_ms: t_start.map(|t| t.elapsed().as_secs_f64() * 1000.0),
    };
    (summary, captured_tape)
}

pub(super) fn evaluate_detailed(
    machine: &Machine,
    options: &Evaluation,
    mode: ControlMode<'_>,
    fixed_iterations: Option<usize>,
    cache: Option<&OffCache>,
    capture_tape: bool,
) -> Result<(PairedSummary, Option<Vec<u64>>), String> {
    if let ControlMode::Tape(tape) = mode {
        let limit = 1_u64 << machine.controls().len();
        if tape.len() != WORK_S * CONTROL_HZ || tape.iter().any(|&mask| mask >= limit) {
            return Err("invalid tape".into());
        }
    }
    if let Some(its) = fixed_iterations {
        if !matches!(its, DEFAULT_SOLVES | 16 | 32) {
            return Err("invalid iterations".into());
        }
    }

    let t0 = options.timings.then(Instant::now);
    let mut energy_retries = Vec::new();
    let mut total_steps = 0;
    let mut solver_work = 0;
    let mut geometry = None;
    let schedule: &[usize] = match fixed_iterations {
        Some(16) => &[16],
        Some(32) => &[32],
        Some(_) => &[DEFAULT_SOLVES],
        None => &[DEFAULT_SOLVES, 16, 32],
    };
    let mut solves = schedule.iter().copied();
    loop {
        let iterations = solves.next().expect("at least one solver setting");
        let mut start = None;
        let off = if let Some(off_cache) = cache {
            let key = OffCacheKey::new(machine, options, iterations);
            let cached = off_cache
                .entries
                .lock()
                .expect("off cache poisoned")
                .get(&key)
                .cloned();
            if let Some(hit) = cached {
                off_cache.hits.fetch_add(1, Ordering::Relaxed);
                off_cache
                    .saved_steps
                    .fetch_add(hit.trial.steps, Ordering::Relaxed);
                off_cache
                    .saved_solver_work
                    .fetch_add(hit.trial.steps * iterations, Ordering::Relaxed);
                start = hit.start;
                if geometry.is_none() {
                    geometry = hit.geometry;
                }
                hit.trial
            } else {
                off_cache.misses.fetch_add(1, Ordering::Relaxed);
                let (trial, _) =
                    run_trial(machine, options, iterations, None, false, &mut start, &mut geometry);
                off_cache
                    .entries
                    .lock()
                    .expect("off cache poisoned")
                    .insert(
                        key,
                        CachedOff {
                            trial: trial.clone(),
                            start: start.clone(),
                            geometry: geometry.clone(),
                        },
                    );
                trial
            }
        } else {
            run_trial(machine, options, iterations, None, false, &mut start, &mut geometry).0
        };
        let (on, tape) = if off.reason.is_none() {
            let (t, tp) = run_trial(
                machine,
                options,
                iterations,
                Some(mode),
                capture_tape,
                &mut start,
                &mut geometry,
            );
            (Some(t), tp)
        } else {
            (None, None)
        };
        let on_steps = on.as_ref().map_or(0, |r| r.steps);
        let steps = off.steps + on_steps;
        total_steps += steps;
        solver_work += steps * iterations;
        let last = on.as_ref().unwrap_or(&off);
        if fixed_iterations.is_none()
            && last.reason.as_deref() == Some("energy_rise")
            && solves.len() > 0
        {
            energy_retries.push(Retry {
                iterations,
                mode: last.mode.clone(),
                steps: last.steps,
                off_steps: off.steps,
                on_steps,
                failure: last.failure.clone(),
                excursion_j: last.excursion_j,
            });
            continue;
        }
        let reason = last.reason.clone();
        let distance = on
            .as_ref()
            .filter(|_| reason.is_none())
            .map(|trial| trial.retained - off.retained.max(0.0));
        return Ok((
            PairedSummary {
                hz: options.hz,
                scene: options.scene,
                geometry,
                total_steps,
                solver_work,
                iterations,
                distance,
                reason,
                on,
                off,
                energy_retries,
                elapsed_ms: t0.map(|t| t.elapsed().as_secs_f64() * 1000.0),
            },
            tape,
        ));
    }
}

pub(super) fn evaluate(machine: &Machine, options: &Evaluation) -> PairedSummary {
    evaluate_detailed(machine, options, ControlMode::On, None, None, false)
        .expect("default on evaluation")
        .0
}
