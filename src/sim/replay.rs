//! Optional 20 Hz observation stream, using the P2 frame column order.
use super::{Compiled, Machine, CONTROL_HZ, DURATION_S, WORK_S};
use crate::schema::{JointKind, Rect, Rod};
use rapier2d_f64::prelude::Rotation;
use serde::Serialize;
use std::f64::consts::TAU;

#[derive(Debug, Clone, Serialize)]
pub struct Geometry {
    rods: Vec<Shape>,
    cargo: Shape,
    joints: Vec<Anchor>,
}

#[derive(Debug, Clone, Serialize)]
struct Shape {
    body: usize,
    x: f64,
    y: f64,
    length: f64,
    width: f64,
    angle: f64,
    layer: i32,
}

#[derive(Debug, Clone, Serialize)]
struct Anchor {
    body: usize,
    x: f64,
    y: f64,
    kind: JointKind,
    rate: f64,
    torque: f64,
    a: usize,
    b: usize,
}

impl Geometry {
    pub(super) fn new(
        machine: &Machine,
        rods: &[Rod],
        cargo: Rect,
        centers: &[(f64, f64)],
    ) -> Self {
        let groups = &machine.layout().groups;
        let shape = |r: Rect, body: usize| Shape {
            body,
            x: r.cx - centers[body].0,
            y: r.cy - centers[body].1,
            length: r.length,
            width: r.width,
            angle: r.angle,
            layer: r.layer,
        };
        let joints = machine
            .body()
            .joints
            .iter()
            .map(|j| {
                let body = groups[j.a];
                let (x, y) = j.anchor(rods);
                Anchor {
                    body,
                    x: x - centers[body].0,
                    y: y - centers[body].1,
                    kind: j.kind,
                    rate: j.rate,
                    torque: j.torque,
                    a: j.a,
                    b: j.b,
                }
            })
            .collect();
        Self {
            rods: rods
                .iter()
                .zip(groups)
                .map(|(r, &b)| shape(r.rect(), b))
                .collect(),
            cargo: shape(cargo, groups[machine.body().cargo.host]),
            joints,
        }
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct Replay {
    pub frames: Vec<Vec<f64>>,
    pub tape: Vec<u64>,
    #[serde(skip)]
    angles: Vec<Angle>,
}

#[derive(Debug, Clone, Default)]
pub(super) struct Angle {
    last: Rotation,
    turns: i32,
}

impl Angle {
    // Track crossings at physics frequency. A freely rotating body can move
    // by more than half a turn between two 20 Hz display frames.
    pub(super) fn update(&mut self, next: Rotation) {
        let was_negative = self.last.sin().is_sign_negative();
        if was_negative != next.sin().is_sign_negative() && self.last.cos() + next.cos() < 0.0 {
            self.turns += if was_negative { -1 } else { 1 };
        }
        self.last = next;
    }

    pub(super) fn radians(&self) -> f64 {
        self.last.angle() + TAU * self.turns as f64
    }
}

impl Replay {
    pub(super) fn new(bodies: usize) -> Self {
        Self {
            frames: Vec::with_capacity(DURATION_S * CONTROL_HZ + 1),
            tape: Vec::with_capacity(WORK_S * CONTROL_HZ),
            angles: vec![Angle::default(); bodies],
        }
    }

    pub(super) fn advance(&mut self, c: &Compiled) {
        for (angle, &handle) in self.angles.iter_mut().zip(&c.body_handles) {
            angle.update(*c.world.bodies[handle].rotation());
        }
    }

    pub(super) fn sample(
        &mut self,
        c: &Compiled,
        dx: f64,
        dm: f64,
        contacts: u64,
        selected: u64,
        box_recent: bool,
    ) {
        let frame = self.frames.len();
        if frame < WORK_S * CONTROL_HZ {
            self.tape.push(selected);
        }
        let mut row = Vec::with_capacity(7 + self.angles.len() * 3);
        row.extend([
            frame as f64 / CONTROL_HZ as f64,
            dx,
            dm,
            c.cell.get(),
            contacts as f64,
            selected as f64,
        ]);
        for (angle, &handle) in self.angles.iter().zip(&c.body_handles) {
            let pos = c.world.bodies[handle].translation();
            row.extend([pos.x, pos.y, angle.radians()]);
        }
        row.push(u8::from(box_recent) as f64);
        self.frames.push(row);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unwrapped_in_both_directions() {
        let mut angle = Angle::default();
        for tick in (0..100).chain((-100..100).rev()) {
            let radians = tick as f64 * 0.25;
            angle.update(Rotation::new(radians));
            assert!((angle.radians() - radians).abs() < 1e-12);
        }
    }
}
