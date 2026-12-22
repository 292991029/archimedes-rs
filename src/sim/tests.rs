use super::*;
use std::f64::consts::PI;

#[test]
fn exact_history_uses_cumulative_highs_and_lower_bins_at_boundaries() {
    // 200 work samples. Sorted indices 9 and 189 are 0 and 0.1.
    let mut h = History::new(10);
    for i in 0..220 {
        let d = [0.25, -0.5, 0.75, 0.5, -1.][i / 50];
        h.progress(i, d, if i == 219 { 1.1 } else { 1.0 }, 0.0);
        if i < 200 {
            let height = match i {
                0..=9 => 0.,
                10..=189 => 0.1,
                _ => 4.,
            };
            h.work(height, i < 10);
        }
    }
    let r = h.finish();
    assert_eq!(r.gains, [0.25, 0., 0.5, 0.]);
    assert_eq!(r.seconds[21], -1.);
    assert_eq!((r.flight, r.swing, r.cell), (0.05, 0.1, [1, 1]));
    assert!(r.multi && r.gravity);
}

#[test]
fn delivery_keeps_observing_after_power_cut() {
    let mut m = CargoMonitor::new(480);
    for _ in 0..10 {
        m.observe(false, 1., (0., 0.));
    }
    let work = m.snapshot();
    m.observe(true, -1., (1., 0.));
    let full = m.snapshot();
    assert_eq!((work.box_contact_s, work.max_shock_g), (0., 0.));
    assert_eq!(full.box_contact_s, 1. / 480.);
    assert_eq!(full.box_inverted_s, 1. / 480.);
    assert_eq!(full.max_tilt_deg, 180.);
    assert!(full.max_shock_g > 4.);
}

fn fixture(name: &str) -> Machine {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("fixtures/p15");
    Machine::from_file(&dir.join(name)).unwrap()
}

#[test]
fn perturbations_rebuild_mass_and_ground_without_moving_the_start_gap() {
    let m = fixture("roll.json");
    let mut eval = Evaluation::new(480).unwrap();
    let mut base_mass = 0.;
    for (key, load, grip, tilt) in [
        ("plain", 0., 1., 0.),
        ("light", -0.1, 1., 0.),
        ("heavy", 0.1, 1., 0.),
        ("grip-", 0., 0.9, 0.),
        ("grip+", 0., 1.1, 0.),
        ("tilt-", 0., 1., -2.),
        ("tilt+", 0., 1., 2.),
    ] {
        eval.scene = key.parse().unwrap();
        let c = compile_machine(&m, &eval, DEFAULT_SOLVES, &mut None);
        let w = &c.world;
        let mass = w.parts.iter().map(|p| p.mass).sum::<f64>();
        if key == "plain" {
            base_mass = mass;
        }
        assert!((mass - base_mass - load).abs() < 1e-12);
        assert_eq!(w.colliders[w.floor_collider.unwrap()].friction(), grip);
        let bottom = w
            .colliders
            .iter()
            .filter(|(h, _)| Some(*h) != w.floor_collider)
            .map(|(_, col)| col.compute_aabb().mins.y)
            .fold(f64::INFINITY, f64::min);
        assert!((bottom - START_GAP).abs() < 1e-10, "{key}: {bottom}");
        let theta = w.colliders[c.cargo_collider].position().rotation.angle();
        assert!(((theta - m.layout().cargo.angle).to_degrees() - tilt).abs() < 1e-10);
        let pos = w.bodies[c.body_handles[c.cargo_body_idx]]
            .position()
            .transform_point(c.cargo_local);
        assert!(pos.x.abs() < 1e-10);
    }
}

#[test]
fn recording_preserves_the_pair_and_the_last_coast_frame() {
    let m = fixture("roll.json");
    let mut eval = Evaluation::new(480).unwrap();
    let plain = eval.evaluate(&m);
    eval.record = true;
    let mut recorded = eval.evaluate(&m);
    assert!(recorded.geometry.take().is_some());
    for trial in [&mut recorded.off, recorded.on.as_mut().unwrap()] {
        let clip = trial.replay.take().unwrap();
        assert_eq!((clip.frames.len(), clip.tape.len()), (441, 400));
        assert_eq!(clip.frames[0].len(), 7 + 3 * m.layout().body_count);
        assert_eq!(clip.frames[400][0], 20.);
        let column = 8 + 3 * m.layout().groups[m.body().cargo.host];
        let turns = (clip.frames[400][column] - clip.frames[0][column]) / (2. * PI);
        assert!((trial.box_turns - turns).abs() < 1e-10);
        if trial.mode == "on" {
            assert!(trial.box_peak_ns > 0.);
        }
        assert_eq!(
            clip.frames[440][..3],
            [22., trial.final_cargo, trial.final_com]
        );
        assert_eq!(trial.delivery.observed_s, 22.);
        for (frame, &mask) in clip.frames.iter().zip(&clip.tape) {
            assert_eq!(frame[5], mask as f64);
        }
    }
    assert_eq!(
        serde_json::to_value(plain).unwrap(),
        serde_json::to_value(recorded).unwrap()
    );
}

#[test]
fn failed_off_trial_reports_source_joint_and_counts_the_failed_solver_step() {
    let r = Evaluation::new(960)
        .unwrap()
        .evaluate(&fixture("pulse.json"));
    assert_eq!(r.reason.as_deref(), Some("shaft_rate"));
    assert!(r.on.is_none() && r.distance.is_none() && r.off.motion.is_none());
    let why = r.off.failure.unwrap();
    assert_eq!((why.phase, why.joint), ("settle", Some(1)));
    assert!(why.value.unwrap() > why.limit.unwrap());
    assert_eq!(r.total_steps, r.off.steps);
    assert_eq!(r.solver_work, r.total_steps * DEFAULT_SOLVES);
    assert_eq!(why.time_s, r.off.wait_s);
}

#[test]
fn prediction_without_force_is_not_ground_contact() {
    for gap in [0.0001, 0.001, 0.003, 0.010, 0.019, 0.021] {
        let mut w = World::new(480, 0.0, true, false, true, 8);
        let i = w.add_rod((0.0, 0.03 + gap), 0.8, 0.06, 0.7, 0.0, 0, 0.8, false);
        let shape = w.bodies[w.parts[i].handle].colliders()[0];
        let mut last = [-24];
        for _ in 0..48 {
            w.step().unwrap();
            assert!(record_ground(&w, &mut last, shape).is_none(), "gap {gap}");
            assert!(w.floor_contacts.is_empty());
        }
        assert_eq!(last, [-24]);
    }
}

#[test]
fn supporting_rod_is_not_box_contact_and_history_expires() {
    let mut w = World::new(480, G, true, false, true, 8);
    let rod = Bar {
        length: 0.8,
        width: 0.06,
        kg_m: KG_M,
        angle: 0.0,
        x: 0.0,
        y: 0.0,
        layer: 0,
    };
    let cargo = Bar {
        length: 0.30,
        width: 0.18,
        y: 0.12,
        ..rod
    };
    let (i, _, box_col) = w.add_compound(&[rod, cargo], &[], (0.0, 0.033), 0.0, 0.8, false);
    let mut last = [-24];
    for _ in 0..120 {
        w.step().unwrap();
        assert!(record_ground(&w, &mut last, box_col).is_none());
    }
    assert_eq!(last, [120]);
    let rod_col = w.bodies[w.parts[i].handle].colliders()[0];
    assert!(record_ground(&w, &mut last, rod_col).unwrap() > 0.);
    w.bodies[w.parts[i].handle].set_linvel(Vector::new(0.0, 1.0), true);
    for _ in 0..30 {
        w.step().unwrap();
        record_ground(&w, &mut last, box_col);
    }
    assert!(w.floor_contacts.is_empty());
    assert_eq!(contact_bits(&last, last[0] + 23, 24), 1);
    assert_eq!(contact_bits(&last, last[0] + 24, 24), 0);
}

#[test]
fn signed_speed_survives_wrap_in_both_directions() {
    for sign in [-1.0, 1.0] {
        let mut sensor = SpeedSensor::default();
        let mut selected = false;
        for angle in [PI - 0.10, PI - 0.10, PI - 0.10, PI + 0.10] {
            selected = sensor.sample(Rotation::new(sign * angle), sign * 4.0, selected);
            assert!(!selected);
        }
        assert_eq!(sensor.slow, 0);
        for expected in [false, false, true, true, true, false] {
            selected = sensor.sample(Rotation::new(sign * (PI + 0.10)), sign * 4.0, selected);
            assert_eq!(selected, expected);
        }
    }
}

#[test]
fn free_fall_and_toss_conserve_corrected_energy() {
    for (hz, iterations, vy) in [(480, 8, 0.0), (480, 16, 4.0), (960, 32, 4.0)] {
        let mut w = World::new(hz, G, false, false, true, iterations);
        let i = w.add_rod((0.0, 8.0), 2.0, 0.1, 1.5, 0.0, 0, 0.8, false);
        w.bodies[w.parts[i].handle].set_linvel(Vector::new(0.0, vy), true);
        let start = w.compensated_energy();
        for _ in 0..hz {
            w.step().unwrap();
            assert!((w.compensated_energy() - start).abs() < 1e-8);
        }
        assert!(w.peak_excursion < 1e-8);
    }
}

#[test]
fn cargo_monitor_clamps_window_at_low_hz() {
    let mut m = CargoMonitor::new(10);
    m.observe(false, 1., (0., 0.));
    m.observe(true, 1., (1., 0.));
    let s = m.snapshot();
    assert!(s.max_shock_g.is_finite() && s.max_shock_g > 0.);
}

#[test]
fn ground_edge_failure_reports_position_and_limit() {
    let m = fixture("roll.json");
    let eval = Evaluation::new(480).unwrap();
    let mut c = compile_machine(&m, &eval, DEFAULT_SOLVES, &mut None);
    let h = c.body_handles[c.cargo_body_idx];
    let p = c.world.bodies[h].translation();
    c.world.bodies[h].set_translation(Vector::new(SAFE_CENTER_X + 1.0, p.y), true);
    let why = Failure::capture(&c, &m, "ground_edge", 0, "work", 0, 0.0);
    assert!(why.value.unwrap() > SAFE_CENTER_X);
    assert_eq!(why.limit, Some(SAFE_CENTER_X));
    assert_eq!(SAFE_CENTER_X, 486.0);
}

#[test]
fn tape_replay_matches_live_on_trial_exactly() {
    let eval = Evaluation::new(480).unwrap();
    for name in ["roll.json", "reach.json"] {
        let m = fixture(name);
        let cache = OffCache::new();
        let (live, tape) =
            evaluate_detailed(&m, &eval, ControlMode::On, None, Some(&cache), true).unwrap();
        let tape = tape.expect("captured tape");
        assert_eq!(tape.len(), WORK_S * CONTROL_HZ);
        let (replay, _) = evaluate_detailed(
            &m,
            &eval,
            ControlMode::Tape(&tape),
            Some(live.iterations),
            Some(&cache),
            false,
        )
        .unwrap();
        assert_eq!(replay.distance, live.distance, "{name}");
        let live_on = live.on.unwrap();
        let replay_on = replay.on.unwrap();
        assert_eq!(replay_on.mode, "tape");
        assert_eq!(replay_on.used_j, live_on.used_j, "{name}");
        assert_eq!(replay_on.switches, live_on.switches, "{name}");
        assert_eq!(replay_on.motion, live_on.motion, "{name}");
        assert_eq!(cache.hits(), 1, "{name}");
    }
}

#[test]
fn off_cache_distinguishes_sensor_mass_and_matches_uncached() {
    let base = fixture("roll.json");
    let constant = Machine::from_json(
        &serde_json::json!({
            "schema": "archimedes.p15.1",
            "body": base.body(),
            "controls": [{"mode": "constant"}],
        })
        .to_string(),
    )
    .unwrap();
    let periodic = Machine::from_json(
        &serde_json::json!({
            "schema": "archimedes.p15.1",
            "body": base.body(),
            "controls": [{"mode": "periodic", "second": -2.0, "period": 16, "phase": 0}],
        })
        .to_string(),
    )
    .unwrap();
    let eval = Evaluation::new(480).unwrap();
    let cache = OffCache::new();
    let r_const = eval.evaluate_cached(&constant, &cache);
    let r_periodic = eval.evaluate_cached(&periodic, &cache);
    let r_periodic_uncached = eval.evaluate(&periodic);
    assert_eq!(cache.misses(), 1);
    assert_eq!(cache.hits(), 1);
    assert_eq!(
        serde_json::to_value(&r_periodic).unwrap(),
        serde_json::to_value(&r_periodic_uncached).unwrap()
    );
    assert_eq!(r_const.off.wait_s, r_periodic.off.wait_s);

    // `base` has a speed sensor (+0.010 kg), so its OFF cache key must miss.
    let _r_sensored = eval.evaluate_cached(&base, &cache);
    assert_eq!(cache.misses(), 2);
    assert_eq!(cache.hits(), 1);
}

#[test]
fn certify_confirms_roll_and_verifies_diagnostics() {
    let m = fixture("roll.json");
    let report = protocol::certify(
        &m,
        protocol::CertifyOptions {
            robust: false,
            diagnostics: true,
            timings: false,
        },
    );
    assert_eq!(report.verdict.status, "confirmed");
    assert!(report.verdict.official.is_some());
    assert_eq!(report.trials.len(), 3);
    assert_eq!(
        report.trials.iter().map(|p| p.hz).collect::<Vec<_>>(),
        vec![480, 960, 1920]
    );
    let diag = report.diagnostics.unwrap();
    assert!(diag.replay_exact);
    assert!(report.cache_hits >= 3);
}

#[test]
fn lpt_batch_preserves_order_and_matches_single() {
    let machines: Vec<Machine> = ["roll.json", "reach.json", "swing.json", "touch.json"]
        .into_iter()
        .map(fixture)
        .collect();
    let eval = Evaluation::new(480).unwrap();
    let batch = eval.evaluate_batch(&machines);
    assert_eq!(batch.len(), machines.len());
    for (m, pair) in machines.iter().zip(&batch) {
        let single = eval.evaluate(m);
        assert_eq!(
            serde_json::to_value(pair).unwrap(),
            serde_json::to_value(single).unwrap()
        );
    }
}
