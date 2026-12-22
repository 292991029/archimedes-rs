//! Rapier2D `f64` physics wrapper matching Archimedes P0/P0.5/plain.1 contracts.
use std::cell::Cell;
use std::collections::HashMap;
use std::rc::Rc;

use rapier2d_f64::prelude::*;

pub const G: f64 = 9.81;
pub const FRONT_GROUP: Group = Group::GROUP_1;
pub const BACK_GROUP: Group = Group::GROUP_2;
pub const FLOOR_GROUP: Group = Group::GROUP_3;
pub const TRAVEL_LIMIT: f64 = 0.5;
pub const RESPONSE_S: f64 = 0.04;
pub const SPEED_BAND: f64 = 2.0;
pub const RATE_MARGIN: f64 = 4.0;
pub const MAX_SHAFT_RATE: f64 = 32.0;
pub const EMPTY_J: f64 = 1e-12;
pub const FLOOR_HALF_WIDTH: f64 = 500.0;

// Rapier also produces speculative constraints across a gap. Count real geometry
// (with roundoff allowance) or a normal impulse actually delivered this step.
const TOUCH_EPS_M: f64 = 1e-8;
const IMPULSE_EPS_NS: f64 = 1e-10;

#[derive(Debug, Clone)]
pub enum AbortReason {
    Travel,
    ShaftRate,
    Reserve,
    AnchorGap,
    Penetration,
    EnergyRise,
    Arithmetic,
}

impl AbortReason {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Travel => "travel",
            Self::ShaftRate => "shaft_rate",
            Self::Reserve => "reserve",
            Self::AnchorGap => "anchor_gap",
            Self::Penetration => "penetration",
            Self::EnergyRise => "energy_rise",
            Self::Arithmetic => "arithmetic",
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Bar {
    pub length: f64,
    pub width: f64,
    pub kg_m: f64,
    pub angle: f64,
    pub x: f64,
    pub y: f64,
    pub layer: i32, // 0 = FRONT, 1 = BACK
}

impl Bar {
    pub fn mass(&self) -> f64 {
        self.length * self.kg_m
    }

    pub fn inertia(&self) -> f64 {
        self.mass()
            * ((self.length * self.length + self.width * self.width) / 12.0
                + self.x * self.x
                + self.y * self.y)
    }

    pub fn max_radius(&self) -> f64 {
        let c = self.angle.cos();
        let s = self.angle.sin();
        let hl = self.length * 0.5;
        let hw = self.width * 0.5;
        let mut r = 0.0_f64;
        for (sx, sy) in [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)] {
            let vx = self.x + sx * hl * c - sy * hw * s;
            let vy = self.y + sx * hl * s + sy * hw * c;
            r = r.max(vx.hypot(vy));
        }
        r
    }
}

#[derive(Debug, Clone, Copy)]
pub struct PointMass {
    pub mass: f64,
    pub x: f64,
    pub y: f64,
    pub inertia: f64,
}

impl PointMass {
    pub fn moment(&self) -> f64 {
        self.inertia + self.mass * (self.x * self.x + self.y * self.y)
    }
}

#[derive(Debug, Clone)]
pub struct Battery {
    pub capacity: f64,
    pub remaining: Cell<f64>,
}

impl Battery {
    pub fn new(joules: f64) -> Rc<Self> {
        Rc::new(Self {
            capacity: joules,
            remaining: Cell::new(joules),
        })
    }

    pub fn get(&self) -> f64 {
        self.remaining.get()
    }

    pub fn set(&self, v: f64) {
        self.remaining.set(v);
    }
}

/// Trapezoidal shaft work. Split a speed reversal at its interpolated zero.
#[inline]
pub fn work_parts(impulse: f64, before: f64, after: f64) -> (f64, f64) {
    let u = impulse * before;
    let v = impulse * after;
    if u * v < 0.0 {
        let den = 2.0 * (u - v).abs();
        (u.max(v).powi(2) / den, u.min(v).powi(2) / den)
    } else {
        let work = 0.5 * (u + v);
        (work.max(0.0), (-work).max(0.0))
    }
}

pub struct BodyMeta {
    pub handle: RigidBodyHandle,
    pub mass: f64,
    pub moment: f64,
    pub radius: f64,
    pub min_dim: f64,
    pub layer_mask: u32,
}

pub struct JointMeta {
    pub a: RigidBodyHandle,
    pub b: RigidBodyHandle,
    pub a_dynamic: bool,
    pub local_a: Vector,
    pub local_b: Vector,
    pub inv_ia: f64,
    pub inv_ib: f64,
    pub contacts_enabled: bool,
}

pub struct Drive {
    battery_slot: usize,
    pub a: RigidBodyHandle,
    pub b: RigidBodyHandle,
    pub a_dynamic: bool,
    pub inv_ia: f64,
    pub inv_ib: f64,
    pub target: f64,
    pub torque: f64,
    cell: Rc<Battery>,
    pub response_s: f64,
    pub speed_band: f64,
    pub copper_loss: f64,
    pub spent: f64,
    pub loss_spent: f64,
    pub braked: f64,
    pub peak_torque: f64,
    impulse: f64,
    before: f64,
    k_eff: f64,
    cached_decay_dt: f64,
    cached_decay_response_s: f64,
    cached_decay: f64,
}

impl Drive {
    fn new(
        j: &JointMeta,
        battery_slot: usize,
        target: f64,
        torque: f64,
        cell: Rc<Battery>,
        copper_loss: f64,
    ) -> Self {
        let k_free = j.inv_ia + j.inv_ib;
        Self {
            battery_slot,
            a: j.a,
            b: j.b,
            a_dynamic: j.a_dynamic,
            inv_ia: j.inv_ia,
            inv_ib: j.inv_ib,
            target,
            torque,
            cell,
            response_s: RESPONSE_S,
            speed_band: SPEED_BAND,
            copper_loss,
            spent: 0.0,
            loss_spent: 0.0,
            braked: 0.0,
            peak_torque: 0.0,
            impulse: 0.0,
            before: 0.0,
            k_eff: k_free,
            cached_decay_dt: 0.0,
            cached_decay_response_s: -1.0,
            cached_decay: 0.0,
        }
    }

    #[inline]
    pub fn shaft_speed(&self, bodies: &RigidBodySet) -> Result<f64, AbortReason> {
        let rate = bodies[self.b].angvel() - bodies[self.a].angvel();
        if !rate.is_finite() {
            return Err(AbortReason::Arithmetic);
        }
        if rate.abs() > MAX_SHAFT_RATE {
            return Err(AbortReason::ShaftRate);
        }
        Ok(rate)
    }

    fn apply(&mut self, bodies: &mut RigidBodySet, dt: f64, scale: f64) -> bool {
        self.impulse = 0.0;
        if self.cell.get() <= EMPTY_J || self.torque == 0.0 {
            return false;
        }
        let k_free = self.inv_ia + self.inv_ib;
        if self.k_eff <= 0.0 {
            self.k_eff = k_free;
        }
        // Torques queued by earlier drives are already stored on the bodies.
        let ta = bodies[self.a].user_torque();
        let tb = bodies[self.b].user_torque();
        let speed = (bodies[self.b].angvel() + tb * dt * self.inv_ib)
            - (bodies[self.a].angvel() + ta * dt * self.inv_ia);
        let cap = self.torque * dt * scale;
        let err = self.target - speed;
        let j_stab = if self.k_eff > 1e-12 {
            err.abs() / self.k_eff
        } else {
            cap
        };
        let mag = if self.response_s == 0.0 {
            cap.min(j_stab)
        } else {
            let kv = self.torque / self.speed_band;
            let j_dc = (kv * err * dt).abs();
            cap.min(j_dc).min(j_stab)
        };
        let impulse = if err != 0.0 { mag.copysign(err) } else { 0.0 };
        if impulse == 0.0 {
            return false;
        }
        self.impulse = impulse;
        let tau = impulse / dt;
        if self.a_dynamic {
            bodies[self.a].add_torque(-tau, true);
        }
        bodies[self.b].add_torque(tau, true);
        self.peak_torque = self.peak_torque.max(tau.abs());
        true
    }

    fn settle(&mut self, bodies: &RigidBodySet, dt: f64) -> Result<(), AbortReason> {
        let after = self.shaft_speed(bodies)?;
        if self.impulse == 0.0 {
            return Ok(());
        }
        if self.impulse.abs() > 1e-12 {
            let k_free = self.inv_ia + self.inv_ib;
            let k_obs = ((after - self.before) / self.impulse).clamp(0.0, k_free);
            if self.cached_decay_dt != dt || self.cached_decay_response_s != self.response_s {
                self.cached_decay = if self.response_s > 0.0 {
                    (-dt / self.response_s.min(0.01)).exp()
                } else {
                    0.0
                };
                self.cached_decay_dt = dt;
                self.cached_decay_response_s = self.response_s;
            }
            let decay = self.cached_decay;
            self.k_eff = if k_obs >= self.k_eff {
                k_obs
            } else {
                k_obs.max(decay * self.k_eff)
            };
        }
        let (mech_cost, braking) = work_parts(self.impulse, self.before, after);
        let ohmic = if self.copper_loss > 0.0 {
            self.copper_loss * (self.impulse / dt).powi(2) * dt
        } else {
            0.0
        };
        let total = mech_cost + ohmic;
        let rem = self.cell.get();
        if total > rem + EMPTY_J {
            return Err(AbortReason::Reserve);
        }
        self.cell.set((rem - total).max(0.0));
        self.spent += mech_cost;
        self.loss_spent += ohmic;
        self.braked += braking;
        Ok(())
    }
}

pub struct World {
    pub hz: usize,
    pub dt: f64,
    pub g: f64,
    pub diagnostic: bool,
    pub audit: bool,
    pub joint_damping: f64,
    pub ticks: usize,
    pub max_gap: f64,
    max_gap_sq: f64,
    pub max_overlap: f64,
    pub max_step_ratio: f64,
    pub peak_gain: f64,
    pub peak_energy_error: f64,
    pub peak_excursion: f64,
    /// Sum of m*x from the most recent audited step, also used by scoring.
    pub mass_x: f64,
    pub mass_y: f64,
    // Keep only the identifiers needed to explain a failed guard. Resolve
    // these to input rod/joint indices outside the simulation loop.
    pub gap_link: Option<usize>,
    pub deepest: Option<[ColliderHandle; 2]>,
    pub travel_parts: Option<(usize, Option<usize>)>,
    pub failed_motor: Option<usize>,
    pub invalid_body: Option<usize>,
    /// Active solver pairs, including speculative contacts and CCD diagnostics.
    pub contacts: usize,
    min_balance: f64,
    initial_energy: f64,
    initial_comp_energy: f64,
    pub gravity: Vector,
    pub integration: IntegrationParameters,
    pub pipeline: PhysicsPipeline,
    pub islands: IslandManager,
    pub broad_phase: BroadPhaseBvh,
    pub narrow_phase: NarrowPhase,
    pub bodies: RigidBodySet,
    pub colliders: ColliderSet,
    pub impulse_joints: ImpulseJointSet,
    pub multibody_joints: MultibodyJointSet,
    pub soft_bodies: SoftBodySet,
    pub ccd_solver: CCDSolver,
    pub static_body: RigidBodyHandle,
    pub floor_collider: Option<ColliderHandle>,
    pub parts: Vec<BodyMeta>,
    pub links: Vec<JointMeta>,
    pub drives: Vec<Drive>,
    /// Body, actual ground shape and vertical normal impulse (N s).
    pub floor_contacts: Vec<(usize, ColliderHandle, f64)>,
    body_handle_to_idx: HashMap<RigidBodyHandle, usize>,
    collision_pairs: Option<Vec<(usize, usize, f64, f64)>>,
    min_pair_dim: f64,
    torques_dirty: bool,
    kinematics: Vec<(f64, f64, f64)>,
    reserves: Vec<f64>,
}

impl World {
    pub fn new(
        hz: usize,
        gravity_y: f64,
        has_ground: bool,
        diagnostic: bool,
        audit: bool,
        iterations: usize,
    ) -> Self {
        let dt = 1.0 / hz as f64;
        let mut integration = IntegrationParameters::default();
        integration.dt = dt;
        integration.num_solver_iterations = iterations;
        integration.max_ccd_substeps = 4;
        integration.normalized_allowed_linear_error = 0.0005;

        let mut bodies = RigidBodySet::new();
        let mut colliders = ColliderSet::new();
        let static_body = bodies.insert(RigidBodyBuilder::fixed().build());
        let floor_collider = if has_ground {
            let floor = ColliderBuilder::cuboid(FLOOR_HALF_WIDTH, 0.5)
                .translation(Vector::new(0.0, -0.5))
                .friction(1.0)
                .friction_combine_rule(CoefficientCombineRule::Multiply)
                .restitution(0.0)
                .restitution_combine_rule(CoefficientCombineRule::Min)
                .collision_groups(InteractionGroups::new(
                    FLOOR_GROUP,
                    FRONT_GROUP | BACK_GROUP,
                    InteractionTestMode::And,
                ))
                .build();
            Some(colliders.insert_with_parent(floor, static_body, &mut bodies))
        } else {
            None
        };

        Self {
            hz,
            dt,
            g: gravity_y,
            diagnostic,
            audit,
            joint_damping: 0.0,
            ticks: 0,
            max_gap: 0.0,
            max_gap_sq: 0.0,
            max_overlap: 0.0,
            max_step_ratio: 0.0,
            peak_gain: 0.0,
            peak_energy_error: 0.0,
            peak_excursion: 0.0,
            mass_x: 0.0,
            mass_y: 0.0,
            gap_link: None,
            deepest: None,
            travel_parts: None,
            failed_motor: None,
            invalid_body: None,
            contacts: 0,
            min_balance: 0.0,
            initial_energy: 0.0,
            initial_comp_energy: 0.0,
            gravity: Vector::new(0.0, -gravity_y),
            integration,
            pipeline: PhysicsPipeline::new(),
            islands: IslandManager::new(),
            broad_phase: BroadPhaseBvh::new(),
            narrow_phase: NarrowPhase::new(),
            bodies,
            colliders,
            impulse_joints: ImpulseJointSet::new(),
            multibody_joints: MultibodyJointSet::new(),
            soft_bodies: SoftBodySet::new(),
            ccd_solver: CCDSolver::new(),
            static_body,
            floor_collider,
            parts: Vec::new(),
            links: Vec::new(),
            drives: Vec::new(),
            floor_contacts: Vec::new(),
            body_handle_to_idx: HashMap::new(),
            collision_pairs: None,
            min_pair_dim: f64::INFINITY,
            torques_dirty: false,
            kinematics: Vec::new(),
            reserves: Vec::new(),
        }
    }

    /// Build a compound rigid body shifted to its exact analytical center of mass.
    /// Returns `(body_idx, (cx, cy), last_collider_handle)`.
    pub fn add_compound(
        &mut self,
        bars: &[Bar],
        attachments: &[PointMass],
        pos: (f64, f64),
        angle: f64,
        mu: f64,
        ccd: bool,
    ) -> (usize, (f64, f64), ColliderHandle) {
        let mass: f64 = bars.iter().map(Bar::mass).sum::<f64>()
            + attachments.iter().map(|p| p.mass).sum::<f64>();
        let cx: f64 = (bars.iter().map(|b| b.x * b.mass()).sum::<f64>()
            + attachments.iter().map(|p| p.x * p.mass).sum::<f64>())
            / mass;
        let cy: f64 = (bars.iter().map(|b| b.y * b.mass()).sum::<f64>()
            + attachments.iter().map(|p| p.y * p.mass).sum::<f64>())
            / mass;
        let mut moment = 0.0;
        let mut radius = 0.0_f64;
        let mut min_dim = f64::INFINITY;
        let mut layer_mask = 0_u32;

        let shifted_bars: Vec<Bar> = bars
            .iter()
            .map(|b| {
                let sb = Bar {
                    x: b.x - cx,
                    y: b.y - cy,
                    ..*b
                };
                moment += sb.inertia();
                radius = radius.max(sb.max_radius());
                min_dim = min_dim.min(sb.width).min(sb.length);
                layer_mask |= if sb.layer == 0 { 1 } else { 2 };
                sb
            })
            .collect();
        for p in attachments {
            let sp = PointMass {
                x: p.x - cx,
                y: p.y - cy,
                ..*p
            };
            moment += sp.moment();
        }

        let cos_a = angle.cos();
        let sin_a = angle.sin();
        let wx = pos.0 + cx * cos_a - cy * sin_a;
        let wy = pos.1 + cx * sin_a + cy * cos_a;

        let rb = RigidBodyBuilder::dynamic()
            .translation(Vector::new(wx, wy))
            .rotation(angle)
            .additional_mass_properties(MassProperties::new(Vector::ZERO, mass, moment))
            .can_sleep(false)
            .ccd_enabled(ccd)
            .build();
        let handle = self.bodies.insert(rb);
        let body_idx = self.parts.len();
        self.body_handle_to_idx.insert(handle, body_idx);

        let mut last_col = None;
        for b in &shifted_bars {
            let grp = if b.layer == 0 {
                FRONT_GROUP
            } else {
                BACK_GROUP
            };
            let col = ColliderBuilder::cuboid(b.length * 0.5, b.width * 0.5)
                .position(Pose::new(Vector::new(b.x, b.y), b.angle))
                .user_data(body_idx as u128)
                .density(0.0)
                .friction(mu)
                .friction_combine_rule(CoefficientCombineRule::Multiply)
                .restitution(0.0)
                .restitution_combine_rule(CoefficientCombineRule::Min)
                .collision_groups(InteractionGroups::new(
                    grp,
                    grp | FLOOR_GROUP,
                    InteractionTestMode::And,
                ))
                .build();
            let ch = self
                .colliders
                .insert_with_parent(col, handle, &mut self.bodies);
            last_col = Some(ch);
        }

        self.parts.push(BodyMeta {
            handle,
            mass,
            moment,
            radius,
            min_dim,
            layer_mask,
        });
        self.collision_pairs = None;
        (body_idx, (cx, cy), last_col.expect("non-empty bars"))
    }

    pub fn add_rod(
        &mut self,
        pos: (f64, f64),
        length: f64,
        width: f64,
        kg_m: f64,
        angle: f64,
        layer: i32,
        mu: f64,
        ccd: bool,
    ) -> usize {
        let bar = Bar {
            length,
            width,
            kg_m,
            angle: 0.0,
            x: 0.0,
            y: 0.0,
            layer,
        };
        let (idx, _, _) = self.add_compound(&[bar], &[], pos, angle, mu, ccd);
        idx
    }

    pub fn add_revolute_joint(
        &mut self,
        a: RigidBodyHandle,
        b: RigidBodyHandle,
        world_anchor: (f64, f64),
        contacts_enabled: bool,
    ) -> usize {
        let anchor_w = Vector::new(world_anchor.0, world_anchor.1);
        let local_a = self.bodies[a].position().inverse_transform_point(anchor_w);
        let local_b = self.bodies[b].position().inverse_transform_point(anchor_w);
        let a_dyn = a != self.static_body && self.bodies[a].is_dynamic();
        let inv_ia = if a_dyn {
            1.0 / self
                .body_handle_to_idx
                .get(&a)
                .map(|&i| self.parts[i].moment)
                .unwrap_or(f64::INFINITY)
        } else {
            0.0
        };
        let inv_ib = 1.0 / self.parts[self.body_handle_to_idx[&b]].moment;
        let joint = RevoluteJointBuilder::new()
            .local_anchor1(local_a)
            .local_anchor2(local_b)
            .contacts_enabled(contacts_enabled)
            .build();
        self.impulse_joints.insert(a, b, joint, true);
        let idx = self.links.len();
        self.links.push(JointMeta {
            a,
            b,
            a_dynamic: a_dyn,
            local_a,
            local_b,
            inv_ia,
            inv_ib,
            contacts_enabled,
        });
        self.collision_pairs = None;
        idx
    }

    pub fn add_drive(
        &mut self,
        joint_idx: usize,
        target: f64,
        torque: f64,
        cell: Rc<Battery>,
        copper_loss: f64,
    ) -> usize {
        // Resolve shared batteries once per assembly, outside the physics loop.
        let slot = match self.drives.iter().find(|d| Rc::ptr_eq(&cell, &d.cell)) {
            Some(drive) => drive.battery_slot,
            None => {
                self.reserves.push(0.0);
                self.reserves.len() - 1
            }
        };
        let d = Drive::new(
            &self.links[joint_idx],
            slot,
            target,
            torque,
            cell,
            copper_loss,
        );
        let idx = self.drives.len();
        self.drives.push(d);
        idx
    }

    pub fn energy(&self) -> f64 {
        let mut e = 0.0;
        for p in &self.parts {
            let b = &self.bodies[p.handle];
            let v = b.linvel();
            let w = b.angvel();
            e += p.mass * (0.5 * (v.x * v.x + v.y * v.y) + self.g * b.translation().y)
                + 0.5 * p.moment * w * w;
        }
        e
    }

    // TGS applies gravity to velocity before advancing position in each substep.
    // With h = dt / n, v' = v - g h and y' = y + v' h, the free-flight
    // invariant per kg is E - g h vy / 2. CCD impacts can split a step further.
    fn gravity_shift(&self) -> f64 {
        -0.5 * self.g * self.integration.dt / self.integration.num_solver_iterations as f64
    }

    pub fn compensated_energy(&self) -> f64 {
        let shift = self.gravity_shift();
        let mut e = 0.0;
        for p in &self.parts {
            let b = &self.bodies[p.handle];
            let v = b.linvel();
            let w = b.angvel();
            e += p.mass
                * (0.5 * (v.x * v.x + v.y * v.y) + self.g * b.translation().y + shift * v.y)
                + 0.5 * p.moment * w * w;
        }
        e
    }

    fn ensure_collision_pairs(&mut self) {
        if self.collision_pairs.is_some() {
            return;
        }
        let mut exempt: Vec<(RigidBodyHandle, RigidBodyHandle)> = Vec::new();
        for l in &self.links {
            if !l.contacts_enabled && l.a_dynamic {
                exempt.push((l.a, l.b));
                exempt.push((l.b, l.a));
            }
        }
        let mut pairs = Vec::new();
        let mut min_pair_dim = f64::INFINITY;
        let n = self.parts.len();
        for i in 0..n {
            for j in (i + 1)..n {
                let pi = &self.parts[i];
                let pj = &self.parts[j];
                if (pi.layer_mask & pj.layer_mask) != 0 && !exempt.contains(&(pi.handle, pj.handle))
                {
                    let min_dim = pi.min_dim.min(pj.min_dim);
                    min_pair_dim = min_pair_dim.min(min_dim);
                    pairs.push((i, j, pi.radius + pj.radius, min_dim));
                }
            }
        }
        self.min_pair_dim = min_pair_dim;
        self.collision_pairs = Some(pairs);
    }

    fn record_drive_error(&mut self, index: usize, err: &AbortReason) {
        match err {
            AbortReason::Arithmetic => {
                let m = &self.drives[index];
                let bad_handle = if !self.bodies[m.a].angvel().is_finite() {
                    m.a
                } else {
                    m.b
                };
                self.invalid_body = self.body_handle_to_idx.get(&bad_handle).copied();
            }
            AbortReason::ShaftRate | AbortReason::Reserve => {
                self.failed_motor = Some(index);
            }
            _ => {}
        }
    }

    pub fn step(&mut self) -> Result<(), AbortReason> {
        let dt = self.dt;
        if self.ticks == 0 && self.audit {
            self.initial_energy = self.energy();
            self.initial_comp_energy = self.compensated_energy();
        }
        if self.audit {
            self.ensure_collision_pairs();
            let kin = &mut self.kinematics;
            kin.clear();
            let mut max_ratio = self.max_step_ratio;
            let mut max_speed = 0.0_f64;
            for (i, p) in self.parts.iter().enumerate() {
                let b = &self.bodies[p.handle];
                let t = b.translation();
                let v = b.linvel();
                let w = b.angvel();
                let speed = (v.x * v.x + v.y * v.y).sqrt() + w.abs() * p.radius;
                if !speed.is_finite() {
                    self.invalid_body = Some(i);
                    return Err(AbortReason::Arithmetic);
                }
                if speed > max_speed {
                    max_speed = speed;
                }
                let ratio = speed * dt / p.min_dim;
                if ratio > max_ratio {
                    max_ratio = ratio;
                    self.travel_parts = Some((i, None));
                }
                kin.push((t.x, t.y, speed));
            }
            if let Some(pairs) = &self.collision_pairs {
                if !pairs.is_empty() && ((2.0 * max_speed) * dt) / self.min_pair_dim > max_ratio {
                    for &(i, j, r_sum, min_dim) in pairs {
                        let (xi, yi, si) = kin[i];
                        let (xj, yj, sj) = kin[j];
                        let travel = (si + sj) * dt;
                        // Only pairs capable of increasing the running maximum
                        // need a bounding-circle distance check.
                        if travel > max_ratio * min_dim * (1.0 - 1e-12) {
                            let dx = xi - xj;
                            let dy = yi - yj;
                            let reach = r_sum + travel;
                            if dx * dx + dy * dy <= reach * reach {
                                let ratio = travel / min_dim;
                                if ratio > max_ratio {
                                    max_ratio = ratio;
                                    self.travel_parts = Some((i, Some(j)));
                                }
                            }
                        }
                    }
                }
            }
            self.max_step_ratio = max_ratio;
            if max_ratio > TRAVEL_LIMIT && !self.diagnostic {
                return Err(AbortReason::Travel);
            }
        }

        // Clear persistent user torques from the previous step.
        if self.torques_dirty {
            for p in &self.parts {
                if self.bodies[p.handle].user_torque() != 0.0 {
                    self.bodies[p.handle].reset_torques(true);
                }
            }
            self.torques_dirty = false;
        }

        // Reserve battery proportionally across drives sharing a cell.
        if !self.drives.is_empty() {
            self.reserves.fill(0.0);
            for index in 0..self.drives.len() {
                let speed = match self.drives[index].shaft_speed(&self.bodies) {
                    Ok(s) => s,
                    Err(e) => {
                        self.record_drive_error(index, &e);
                        return Err(e);
                    }
                };
                let m = &mut self.drives[index];
                m.before = speed;
                if m.torque == 0.0 {
                    continue;
                }
                let rate_bound =
                    (m.before.abs().max(m.target.abs()) + RATE_MARGIN).min(MAX_SHAFT_RATE);
                let need = m.torque * dt * rate_bound + m.copper_loss * m.torque * m.torque * dt;
                self.reserves[m.battery_slot] += need;
            }
            let even = self.ticks % 2 == 0;
            let nd = self.drives.len();
            for k in 0..nd {
                let idx = if even { k } else { nd - 1 - k };
                let m = &mut self.drives[idx];
                let bound = self.reserves[m.battery_slot];
                let scale = if bound > 0.0 {
                    (m.cell.get() / bound).min(1.0)
                } else {
                    0.0
                };
                self.torques_dirty |= m.apply(&mut self.bodies, dt, scale);
            }
        }

        if self.joint_damping > 0.0 {
            let c_pin = self.joint_damping;
            for l in &self.links {
                let rel = self.bodies[l.b].angvel() - self.bodies[l.a].angvel();
                if rel != 0.0 {
                    let k_free = l.inv_ia + l.inv_ib;
                    let mag = (c_pin * rel.abs() * dt).min(rel.abs() / k_free);
                    let tau = (mag / dt).copysign(-rel);
                    if l.a_dynamic {
                        self.bodies[l.a].add_torque(-tau, true);
                    }
                    self.bodies[l.b].add_torque(tau, true);
                    self.torques_dirty = true;
                }
            }
        }

        self.pipeline.step(
            self.gravity,
            &self.integration,
            &mut self.islands,
            &mut self.broad_phase,
            &mut self.narrow_phase,
            &mut self.bodies,
            &mut self.colliders,
            &mut self.impulse_joints,
            &mut self.multibody_joints,
            &mut self.soft_bodies,
            &mut self.ccd_solver,
            &(),
            &(),
        );

        // The solver already ran even if a post-step drive check fails.
        self.ticks += 1;
        for index in 0..self.drives.len() {
            if let Err(e) = self.drives[index].settle(&self.bodies, dt) {
                self.record_drive_error(index, &e);
                return Err(e);
            }
        }

        // Collect floor contacts even when audit is disabled so contact/hybrid
        // sensors, airborne telemetry, and landing checks keep working.
        self.floor_contacts.clear();
        if !self.audit {
            if let Some(floor) = self.floor_collider {
                for pair in self.narrow_phase.contact_pairs() {
                    if !pair.has_any_active_contact() {
                        continue;
                    }
                    let other = if pair.collider1 == floor {
                        pair.collider2
                    } else if pair.collider2 == floor {
                        pair.collider1
                    } else {
                        continue;
                    };
                    let mut touching = false;
                    let mut impulse_y = 0.0;
                    for manifold in pair.manifolds() {
                        for pt in &manifold.points {
                            impulse_y += pt.data.impulse * manifold.data.normal.y;
                            touching |= pt.dist <= TOUCH_EPS_M || pt.data.impulse > IMPULSE_EPS_NS;
                        }
                    }
                    if touching {
                        self.floor_contacts.push((
                            self.colliders[other].user_data as usize,
                            other,
                            impulse_y.abs(),
                        ));
                    }
                }
            }
            return Ok(());
        }

        // Joint anchor gap audit.
        for (index, l) in self.links.iter().enumerate() {
            let wa = self.bodies[l.a].position().transform_point(l.local_a);
            let wb = self.bodies[l.b].position().transform_point(l.local_b);
            let dx = wa.x - wb.x;
            let dy = wa.y - wb.y;
            let gap_sq = dx * dx + dy * dy;
            if gap_sq > self.max_gap_sq || (self.max_gap_sq == 0.0 && (dx != 0.0 || dy != 0.0)) {
                let gap = dx.hypot(dy);
                if gap > self.max_gap {
                    self.max_gap = gap;
                    self.max_gap_sq = gap_sq;
                    self.gap_link = Some(index);
                }
            }
        }

        // Audit depth and gather contact events in the same manifold pass.
        for pair in self.narrow_phase.contact_pairs() {
            if !pair.has_any_active_contact() {
                continue;
            }
            self.contacts += 1;
            let floor_other = if Some(pair.collider1) == self.floor_collider {
                Some(pair.collider2)
            } else if Some(pair.collider2) == self.floor_collider {
                Some(pair.collider1)
            } else {
                None
            };
            if let Some(other) = floor_other {
                let mut touching = false;
                let mut impulse_y = 0.0;
                for manifold in pair.manifolds() {
                    for pt in &manifold.points {
                        impulse_y += pt.data.impulse * manifold.data.normal.y;
                        if -pt.dist > self.max_overlap {
                            self.max_overlap = -pt.dist;
                            self.deepest = Some([pair.collider1, pair.collider2]);
                        }
                        touching |= pt.dist <= TOUCH_EPS_M || pt.data.impulse > IMPULSE_EPS_NS;
                    }
                }
                if touching {
                    self.floor_contacts.push((
                        self.colliders[other].user_data as usize,
                        other,
                        impulse_y.abs(),
                    ));
                }
            } else {
                for manifold in pair.manifolds() {
                    for pt in &manifold.points {
                        if -pt.dist > self.max_overlap {
                            self.max_overlap = -pt.dist;
                            self.deepest = Some([pair.collider1, pair.collider2]);
                        }
                    }
                }
            }
        }

        // Single-pass finite check + raw & compensated energy balance.
        let g = self.g;
        let shift = self.gravity_shift();
        let mut raw_e = 0.0;
        let mut comp_shift = 0.0;
        self.mass_x = 0.0;
        self.mass_y = 0.0;
        for (index, p) in self.parts.iter().enumerate() {
            let b = &self.bodies[p.handle];
            let t = b.translation();
            let v = b.linvel();
            let w = b.angvel();
            if !(t.x.is_finite()
                && t.y.is_finite()
                && b.rotation().is_finite()
                && v.x.is_finite()
                && v.y.is_finite()
                && w.is_finite())
            {
                self.invalid_body = Some(index);
                return Err(AbortReason::Arithmetic);
            }
            raw_e += p.mass * (0.5 * (v.x * v.x + v.y * v.y) + g * t.y) + 0.5 * p.moment * w * w;
            self.mass_x += t.x * p.mass;
            self.mass_y += t.y * p.mass;
            comp_shift += p.mass * (shift * v.y);
        }
        let net: f64 = self.drives.iter().map(|m| m.spent - m.braked).sum();
        let delta = raw_e - self.initial_energy;
        let bal = delta - net;
        if !bal.is_finite() {
            return Err(AbortReason::Arithmetic);
        }
        self.peak_gain = self.peak_gain.max(bal);
        self.peak_energy_error = self.peak_energy_error.max(bal.abs());
        let h = (raw_e + comp_shift - self.initial_comp_energy) - net;
        if !h.is_finite() {
            return Err(AbortReason::Arithmetic);
        }
        self.min_balance = self.min_balance.min(h);
        self.peak_excursion = self.peak_excursion.max(h - self.min_balance);
        Ok(())
    }

    pub fn run(&mut self, seconds: f64) -> Result<(), AbortReason> {
        let ticks = (seconds * self.hz as f64).round() as usize;
        for _ in 0..ticks {
            self.step()?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn proportional_reservation_is_per_battery() {
        let mut w = World::new(480, 0.0, false, false, true, 8);
        // Reserve enough for exactly one motor at full torque on the shared
        // cell. The third motor's independent supply must remain unaffected.
        let shared = Battery::new(1.25 * w.dt * (4.0 + RATE_MARGIN));
        let independent = Battery::new(1.0);
        for (i, cell) in [&shared, &independent, &shared].into_iter().enumerate() {
            let p = (2.0 * i as f64, 0.0);
            let index = w.add_rod(p, 0.8, 0.06, 1.0, 0.0, 0, 0.8, false);
            let joint = w.add_revolute_joint(w.static_body, w.parts[index].handle, p, false);
            w.add_drive(joint, 4.0, 1.25, cell.clone(), 0.0);
        }
        w.step().unwrap();
        for (drive, expected) in w.drives.iter().zip([0.625, 1.25, 0.625]) {
            assert!((drive.peak_torque - expected).abs() < 1e-12);
        }
        let spent = w.drives[0].spent + w.drives[2].spent;
        assert!((shared.capacity - shared.get() - spent).abs() < 1e-12);
        assert!((independent.capacity - independent.get() - w.drives[1].spent).abs() < 1e-12);
        for m in &mut w.drives {
            m.torque = 0.0;
        }
        let charge = shared.get();
        w.step().unwrap();
        assert_eq!(shared.get(), charge);
    }

    #[test]
    fn non_finite_shaft_speed_reports_arithmetic_not_shaft_rate() {
        let mut w = World::new(480, 0.0, false, false, true, 8);
        let idx = w.add_rod((0.0, 0.0), 0.8, 0.06, 1.0, 0.0, 0, 0.8, false);
        let joint = w.add_revolute_joint(w.static_body, w.parts[idx].handle, (0.0, 0.0), false);
        w.add_drive(joint, 2.0, 1.0, Battery::new(1.0), 0.0);
        w.bodies[w.parts[idx].handle].set_angvel(f64::NAN, true);
        let err = w.step().unwrap_err();
        assert!(matches!(err, AbortReason::Arithmetic));
        assert_eq!(w.invalid_body, Some(idx));
        assert!(w.failed_motor.is_none());
    }

    #[test]
    fn floor_contacts_work_without_audit() {
        // (a) Hovering rod inside Rapier's speculative contact band under zero gravity.
        let mut hover = World::new(480, 0.0, true, false, false, 8);
        hover.add_rod((0.0, 0.03 + 0.01), 0.8, 0.06, 0.7, 0.0, 0, 0.8, false);
        for _ in 0..48 {
            hover.step().unwrap();
            assert!(hover.floor_contacts.is_empty());
        }

        // (b) Falling rod under gravity must still populate floor_contacts when audit=false.
        let mut drop = World::new(480, G, true, false, false, 8);
        let idx = drop.add_rod((0.0, 0.03 + 0.05), 0.8, 0.06, 0.7, 0.0, 0, 0.8, false);
        let shape = drop.bodies[drop.parts[idx].handle].colliders()[0];
        let mut saw_contact = false;
        for _ in 0..120 {
            drop.step().unwrap();
            if let Some(&(body, col, impulse)) = drop.floor_contacts.first() {
                assert_eq!(body, idx);
                assert_eq!(col, shape);
                assert!(impulse > 0.0);
                saw_contact = true;
                break;
            }
        }
        assert!(saw_contact);
    }
}
