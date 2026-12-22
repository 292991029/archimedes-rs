//! Three-rate certification, single-factor holdout robustness, and causal diagnostics.
use std::time::Instant;

use rayon::prelude::*;
use serde::Serialize;

use super::{evaluate_detailed, ControlMode, Evaluation, OffCache, PairedSummary, Scene};
use crate::schema::{median, Control, Machine};

pub const RATES: [usize; 3] = [480, 960, 1920];
pub const HOLDOUT_SCENES: [Scene; 6] = [
    Scene::TiltMinus,
    Scene::TiltPlus,
    Scene::GripMinus,
    Scene::GripPlus,
    Scene::Light,
    Scene::Heavy,
];
pub const ADVANCE_M: f64 = 0.05;
pub const MAX_RELATIVE_SPREAD: f64 = 0.05;

#[derive(Clone, Copy, Debug, Default)]
pub struct CertifyOptions {
    pub robust: bool,
    pub diagnostics: bool,
    pub timings: bool,
}

#[derive(Debug, Clone, Serialize)]
pub struct Verdict {
    pub status: &'static str,
    pub official: Option<f64>,
    pub spread: Option<f64>,
    pub tolerance: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub robust: Option<bool>,
}

#[derive(Debug, Clone, Serialize)]
pub struct HoldoutReport {
    pub scene: Scene,
    pub pair: PairedSummary,
    pub passed: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub replay: Option<PairedSummary>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub difference: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub changed_commands: Option<usize>,
}

#[derive(Debug, Clone, Serialize)]
pub struct DiagnosticChecks {
    pub first: PairedSummary,
    pub second: PairedSummary,
    pub tape: PairedSummary,
    pub replay_exact: bool,
}

#[derive(Debug, Clone, Serialize)]
pub struct CertifyReport {
    pub verdict: Verdict,
    pub trials: Vec<PairedSummary>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub holdout: Vec<HoldoutReport>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub diagnostics: Option<DiagnosticChecks>,
    pub total_steps: usize,
    pub solver_work: usize,
    pub cache_hits: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub elapsed_ms: Option<f64>,
}

/// Classify paired evaluations according to `plain.1` (`archimedes/p15/rules.py::certify`).
pub fn classify(pairs: &[PairedSummary]) -> Verdict {
    let mut values = Vec::with_capacity(pairs.len());
    for p in pairs {
        match p.distance {
            Some(d) => values.push(d),
            None => {
                return Verdict {
                    status: "unrated",
                    official: None,
                    spread: None,
                    tolerance: None,
                    robust: None,
                };
            }
        }
    }
    if pairs.len() != RATES.len()
        || pairs[0].hz != RATES[0]
        || pairs[1].hz != RATES[1]
        || pairs[2].hz != RATES[2]
    {
        return Verdict {
            status: "preview",
            official: None,
            spread: None,
            tolerance: None,
            robust: None,
        };
    }
    let min_d = values.iter().copied().fold(f64::INFINITY, f64::min);
    let max_d = values.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let spread = max_d - min_d;
    let med = median(&mut values.clone());
    let tolerance = ADVANCE_M.max(MAX_RELATIVE_SPREAD * med.abs());
    let (status, official) = if max_d <= ADVANCE_M {
        ("short", None)
    } else if min_d <= ADVANCE_M || spread > tolerance {
        ("sensitive", None)
    } else {
        ("confirmed", Some(min_d))
    };
    Verdict {
        status,
        official,
        spread: Some(spread),
        tolerance: Some(tolerance),
        robust: None,
    }
}

pub fn certify(machine: &Machine, opts: CertifyOptions) -> CertifyReport {
    let t0 = opts.timings.then(Instant::now);
    let cache = OffCache::new();
    let has_non_constant = machine
        .controls()
        .iter()
        .any(|c| !matches!(c, Control::Constant {}));
    let want_480_tape = opts.diagnostics && has_non_constant;
    let want_960_tape = opts.robust && opts.diagnostics && has_non_constant && machine.layout().sensors > 0;

    // Schedule heaviest frequency (1920 Hz) first while returning results in [480, 960, 1920] order.
    let rate_order = [2_usize, 1, 0];
    let raw_rates: Vec<(usize, PairedSummary, Option<Vec<u64>>)> = rate_order
        .par_iter()
        .map(|&idx| {
            let hz = RATES[idx];
            let mut eval = Evaluation::new(hz).expect("valid certification rate");
            eval.timings = opts.timings;
            let capture = (hz == 480 && want_480_tape) || (hz == 960 && want_960_tape);
            let (pair, tape) =
                evaluate_detailed(machine, &eval, ControlMode::On, None, Some(&cache), capture)
                    .expect("valid on evaluation");
            (idx, pair, tape)
        })
        .collect();

    let mut trials_slot: [Option<PairedSummary>; 3] = [None, None, None];
    let mut tapes: [Option<Vec<u64>>; 3] = [None, None, None];
    for (idx, pair, tape) in raw_rates {
        trials_slot[idx] = Some(pair);
        tapes[idx] = tape;
    }
    let trials: Vec<PairedSummary> = trials_slot
        .into_iter()
        .map(|p| p.expect("all rates evaluated"))
        .collect();

    let mut raw_steps: usize = trials.iter().map(|p| p.total_steps).sum();
    let mut raw_work: usize = trials.iter().map(|p| p.solver_work).sum();
    let mut verdict = classify(&trials);

    let diagnostics = if want_480_tape && trials[0].distance.is_some() {
        tapes[0].as_deref().map(|tape_480| {
            let mut eval = Evaluation::new(480).expect("valid rate");
            eval.timings = opts.timings;
            let base_its = trials[0].iterations;
            let modes = [
                (ControlMode::First, None),
                (ControlMode::Second, None),
                (ControlMode::Tape(tape_480), Some(base_its)),
            ];
            let results: Vec<PairedSummary> = modes
                .par_iter()
                .map(|&(mode, fixed_its)| {
                    evaluate_detailed(machine, &eval, mode, fixed_its, Some(&cache), false)
                        .expect("valid diagnostic mode")
                        .0
                })
                .collect();
            let mut it = results.into_iter();
            let first = it.next().unwrap();
            let second = it.next().unwrap();
            let tape = it.next().unwrap();
            raw_steps += first.total_steps + second.total_steps + tape.total_steps;
            raw_work += first.solver_work + second.solver_work + tape.solver_work;
            let replay_exact = tape.distance == trials[0].distance
                && tape.on.as_ref().map(|t| (t.used_j, &t.motion))
                    == trials[0].on.as_ref().map(|t| (t.used_j, &t.motion));
            DiagnosticChecks {
                first,
                second,
                tape,
                replay_exact,
            }
        })
    } else {
        None
    };

    let holdout = if opts.robust {
        let ref_960 = trials[1].distance;
        let ref_tape_960 = if want_960_tape && ref_960.is_some() {
            tapes[1].as_deref()
        } else {
            None
        };
        let reports: Vec<HoldoutReport> = HOLDOUT_SCENES
            .par_iter()
            .map(|&scene| {
                let mut eval = Evaluation::new(960).expect("valid rate");
                eval.scene = scene;
                eval.timings = opts.timings;
                let (pair, live_tape) = evaluate_detailed(
                    machine,
                    &eval,
                    ControlMode::On,
                    None,
                    Some(&cache),
                    ref_tape_960.is_some(),
                )
                .expect("valid holdout evaluation");
                let passed = pair
                    .distance
                    .zip(ref_960)
                    .is_some_and(|(d, r)| d > ADVANCE_M && d >= 0.80 * r);
                let (replay, difference, changed_commands) = if let Some(rtape) = ref_tape_960 {
                    let (rp, _) = evaluate_detailed(
                        machine,
                        &eval,
                        ControlMode::Tape(rtape),
                        Some(pair.iterations),
                        Some(&cache),
                        false,
                    )
                    .expect("valid holdout replay");
                    let diff = pair.distance.zip(rp.distance).map(|(d, f)| d - f);
                    let changed = if pair.distance.is_some() && rp.distance.is_some() {
                        live_tape.as_ref().map(|lt| {
                            lt.iter()
                                .zip(rtape.iter())
                                .filter(|(a, b)| a != b)
                                .count()
                        })
                    } else {
                        None
                    };
                    (Some(rp), diff, changed)
                } else {
                    (None, None, None)
                };
                HoldoutReport {
                    scene,
                    pair,
                    passed,
                    replay,
                    difference,
                    changed_commands,
                }
            })
            .collect();
        for h in &reports {
            raw_steps += h.pair.total_steps;
            raw_work += h.pair.solver_work;
            if let Some(rp) = &h.replay {
                raw_steps += rp.total_steps;
                raw_work += rp.solver_work;
            }
        }
        let pass_count = reports.iter().filter(|h| h.passed).count();
        verdict.robust = Some(verdict.status == "confirmed" && pass_count >= 5);
        reports
    } else {
        Vec::new()
    };

    let total_steps = raw_steps.saturating_sub(cache.saved_steps());
    let solver_work = raw_work.saturating_sub(cache.saved_solver_work());
    CertifyReport {
        verdict,
        trials,
        holdout,
        diagnostics,
        total_steps,
        solver_work,
        cache_hits: cache.hits(),
        elapsed_ms: t0.map(|t| t.elapsed().as_secs_f64() * 1000.0),
    }
}
