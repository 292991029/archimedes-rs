//! Standalone P0 + native CCD physics verification suite for `archimedes-rs`.
use std::path::Path;

use rapier2d_f64::prelude::*;

use crate::physics::{Battery, World, G};
use crate::schema::Machine;
use crate::Evaluation;

pub struct CheckResult {
    pub name: &'static str,
    pub passed: bool,
    pub detail: String,
}

pub fn check_rod_fall() -> CheckResult {
    let hz = 480;
    let mut w = World::new(hz, G, false, false, true, 30);
    let b = w.add_rod((0.0, 8.0), 2.0, 0.1, 1.5, 0.0, 0, 0.8, false);
    let initial = w.compensated_energy();
    w.run(1.0).unwrap();
    let energy_err = (w.compensated_energy() - initial).abs();
    let body = &w.bodies[w.parts[b].handle];
    let mass_err = (w.parts[b].mass - 3.0).abs();
    let inertia_err = (w.parts[b].moment - 3.0 * 4.01 / 12.0).abs();
    let y_err = (body.translation().y - (8.0 - 0.5 * G)).abs();
    let v_err = (body.linvel().y + G).abs();
    let passed = mass_err <= 1e-8
        && inertia_err <= 1e-8
        && v_err <= 1e-8
        && energy_err <= 1e-8
        && y_err <= G / (2.0 * hz as f64) + 1e-8;
    CheckResult {
        name: "01_rod_fall",
        passed,
        detail: format!("y_err={y_err:.4e} v_err={v_err:.3e} mass_err={mass_err:.2e} I_err={inertia_err:.2e} corrected_E_err={energy_err:.2e}"),
    }
}

pub fn check_motor_battery() -> CheckResult {
    let hz = 480;
    let mut w = World::new(hz, 0.0, false, false, true, 30);
    let a = w.add_rod((0.0, 0.0), 1.2, 0.08, 1.2, 0.0, 0, 0.8, false);
    let b = w.add_rod((0.0, 0.0), 0.7, 0.05, 1.0, 0.0, 1, 0.8, false);
    let cell = Battery::new(0.5);
    let j = w.add_revolute_joint(w.parts[a].handle, w.parts[b].handle, (0.0, 0.0), false);
    let m = w.add_drive(j, 4.0, 1.25, cell.clone(), 0.0);
    w.run(1.0).unwrap();
    let rate = w.bodies[w.parts[b].handle].angvel() - w.bodies[w.parts[a].handle].angvel();
    let bal_after_accel = cell.get();
    w.drives[m].target = 0.0;
    w.run(1.0).unwrap();
    let braked_rate =
        (w.bodies[w.parts[b].handle].angvel() - w.bodies[w.parts[a].handle].angvel()).abs();
    let refund = cell.get() - bal_after_accel;
    w.drives[m].target = -20.0;
    w.run(1.0).unwrap();
    let final_rate = w.bodies[w.parts[b].handle].angvel() - w.bodies[w.parts[a].handle].angvel();
    w.drives[m].target = 5.0;
    w.run(1.0).unwrap();
    let coast_err = ((w.bodies[w.parts[b].handle].angvel() - w.bodies[w.parts[a].handle].angvel())
        - final_rate)
        .abs();
    let ang_mom = (w.parts[a].moment * w.bodies[w.parts[a].handle].angvel()
        + w.parts[b].moment * w.bodies[w.parts[b].handle].angvel())
    .abs();
    let spent = w.drives[m].spent;
    let braked = w.drives[m].braked;
    let rem = cell.get();
    let peak_t = w.drives[m].peak_torque;
    let passed = ang_mom <= 1e-8
        && w.peak_energy_error <= 1e-8
        && refund.abs() <= 1e-8
        && braked_rate <= 1e-8
        && coast_err <= 1e-8
        && (rate - 4.0).abs() <= 1e-8
        && (spent - 0.5).abs() <= 1e-8
        && rem >= 0.0
        && rem <= 1e-12
        && peak_t <= 1.25 + 1e-8
        && braked > 0.0;
    CheckResult {
        name: "02_motor_battery",
        passed,
        detail: format!(
            "e_err={:.2e} L={ang_mom:.2e} rate={rate:.6} spent={spent:.8} rem={rem:.2e} peak_T={peak_t:.3}",
            w.peak_energy_error
        ),
    }
}

pub fn check_friction() -> CheckResult {
    let run_mu = |mu: f64| {
        let mut w = World::new(480, G, true, false, true, 30);
        let b = w.add_rod((0.0, 0.05), 1.0, 0.1, 1.0, 0.0, 0, mu, false);
        w.bodies[w.parts[b].handle].set_linvel(Vector::new(3.0, 0.0), true);
        w.run(2.0).unwrap();
        let body = &w.bodies[w.parts[b].handle];
        let expected = if mu > 0.0 { 9.0 / (2.0 * mu * G) } else { 6.0 };
        let err = (body.translation().x - expected).abs() / expected;
        (body.translation().x, body.linvel().x, err)
    };
    let (xf, vf, ef) = run_mu(0.4);
    let (x0, v0, _) = run_mu(0.0);
    let passed = ef <= 0.02 && vf.abs() <= 0.02 && (v0 - 3.0).abs() <= 1e-6;
    CheckResult {
        name: "03_friction",
        passed,
        detail: format!("mu0.4: x={xf:.4} err={ef:.4} v={vf:.3e} | mu0: x={x0:.4} v={v0:.6}"),
    }
}

pub fn check_layers() -> CheckResult {
    let run_pair = |different: bool| {
        let mut w = World::new(480, 0.0, false, false, true, 30);
        let a = w.add_rod(
            (-0.35, 0.0),
            0.4,
            0.02,
            1.0,
            std::f64::consts::FRAC_PI_2,
            0,
            0.8,
            false,
        );
        let b = w.add_rod(
            (0.35, 0.0),
            0.4,
            0.02,
            1.0,
            std::f64::consts::FRAC_PI_2,
            if different { 1 } else { 0 },
            0.8,
            false,
        );
        w.bodies[w.parts[a].handle].set_linvel(Vector::new(1.0, 0.0), true);
        w.bodies[w.parts[b].handle].set_linvel(Vector::new(-1.0, 0.0), true);
        w.run(1.0).unwrap();
        let swapped = w.bodies[w.parts[a].handle].translation().x
            > w.bodies[w.parts[b].handle].translation().x;
        (swapped, w.contacts)
    };
    let (s_same, c_same) = run_pair(false);
    let (s_diff, c_diff) = run_pair(true);
    let passed = !s_same && c_same > 0 && s_diff && c_diff == 0;
    CheckResult {
        name: "04_layers",
        passed,
        detail: format!("same=(swap={s_same}, c={c_same}) diff=(swap={s_diff}, c={c_diff})"),
    }
}

pub fn check_ccd_fast_rods() -> CheckResult {
    // 20 mm thin rods colliding head-on at 30 m/s at only 480 Hz (where Chipmunk without CCD tunneled).
    // In Rapier2D 0.36, `ccd_enabled` creates a bullet that sweeps non-bullet bodies (never other bullets).
    let mut w = World::new(480, 0.0, false, true, true, 30);
    let a = w.add_rod(
        (-0.11, 0.0),
        0.4,
        0.02,
        1.0,
        std::f64::consts::FRAC_PI_2,
        0,
        0.8,
        true,
    );
    let b = w.add_rod(
        (0.11, 0.0),
        0.4,
        0.02,
        1.0,
        std::f64::consts::FRAC_PI_2,
        0,
        0.8,
        false,
    );
    w.bodies[w.parts[a].handle].set_linvel(Vector::new(30.0, 0.0), true);
    w.bodies[w.parts[b].handle].set_linvel(Vector::new(-30.0, 0.0), true);
    w.run(1.0 / 60.0).unwrap();
    let xa = w.bodies[w.parts[a].handle].translation().x;
    let xb = w.bodies[w.parts[b].handle].translation().x;
    let swapped = xa > xb;
    let closing = w.bodies[w.parts[a].handle].linvel().x - w.bodies[w.parts[b].handle].linvel().x;
    let passed = !swapped && w.contacts > 0 && closing < 1e-3;
    CheckResult {
        name: "05_ccd_fast_rods",
        passed,
        detail: format!("480Hz CCD: swapped={swapped} xa={xa:.4} xb={xb:.4} closing={closing:.4} active_pairs={} overlap={:.4}mm", w.contacts, w.max_overlap * 1000.0),
    }
}

pub fn check_determinism() -> CheckResult {
    let fixture = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("fixtures")
        .join("p15")
        .join("roll.json");
    let m = match Machine::from_file(&fixture) {
        Ok(m) => m,
        Err(detail) => {
            return CheckResult {
                name: "06_determinism",
                passed: false,
                detail,
            }
        }
    };
    let eval = Evaluation::new(480).unwrap();
    let r1 = eval.evaluate(&m);
    let r2 = eval.evaluate(&m);
    let passed = r1.distance.is_some()
        && serde_json::to_vec(&r1).unwrap() == serde_json::to_vec(&r2).unwrap();
    CheckResult {
        name: "06_determinism",
        passed,
        detail: format!(
            "d1={:?} d2={:?} reason={:?}",
            r1.distance, r2.distance, r1.reason
        ),
    }
}

pub fn run_all() -> Vec<CheckResult> {
    vec![
        check_rod_fall(),
        check_motor_battery(),
        check_friction(),
        check_layers(),
        check_ccd_fast_rods(),
        check_determinism(),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn verify_suite_passes() {
        for c in run_all() {
            assert!(c.passed, "{} failed: {}", c.name, c.detail);
        }
    }
}
