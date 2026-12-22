//! Validated machines can be reused across evaluations. Each pair owns its own
//! simulation state. Parallel evaluation preserves the caller's input order.
pub mod bench;
mod physics;
mod schema;
mod sim;

use rayon::prelude::*;
pub use schema::Machine;
pub use sim::protocol::{
    certify, CertifyOptions, CertifyReport, DiagnosticChecks, HoldoutReport, Verdict,
    HOLDOUT_SCENES, RATES,
};
pub use sim::{ControlMode, Evaluation, OffCache, PairedSummary, Scene, TrialSummary};

fn eval_batch_lpt(
    machines: &[Machine],
    eval_fn: impl Fn(&Machine) -> PairedSummary + Sync + Send,
) -> Vec<PairedSummary> {
    if machines.len() <= 2 {
        return machines.par_iter().map(eval_fn).collect();
    }
    let mut order: Vec<usize> = (0..machines.len()).collect();
    order.sort_by(|&a, &b| machines[b].complexity().cmp(&machines[a].complexity()));
    let evaluated: Vec<(usize, PairedSummary)> = order
        .par_iter()
        .map(|&idx| (idx, eval_fn(&machines[idx])))
        .collect();
    let mut out: Vec<Option<PairedSummary>> = vec![None; machines.len()];
    for (idx, pair) in evaluated {
        out[idx] = Some(pair);
    }
    out.into_iter()
        .map(|p| p.expect("all slots evaluated"))
        .collect()
}

impl Evaluation {
    pub fn evaluate(&self, machine: &Machine) -> PairedSummary {
        sim::evaluate(machine, self)
    }

    pub fn evaluate_cached(&self, machine: &Machine, cache: &OffCache) -> PairedSummary {
        sim::evaluate_detailed(machine, self, ControlMode::On, None, Some(cache), false)
            .expect("default on evaluation")
            .0
    }

    pub fn evaluate_with_mode(
        &self,
        machine: &Machine,
        mode: ControlMode<'_>,
        fixed_iterations: Option<usize>,
        cache: Option<&OffCache>,
    ) -> Result<PairedSummary, String> {
        sim::evaluate_detailed(machine, self, mode, fixed_iterations, cache, false)
            .map(|(pair, _)| pair)
    }

    pub fn evaluate_batch(&self, machines: &[Machine]) -> Vec<PairedSummary> {
        eval_batch_lpt(machines, |m| self.evaluate(m))
    }

    pub fn evaluate_batch_cached(
        &self,
        machines: &[Machine],
        cache: &OffCache,
    ) -> Vec<PairedSummary> {
        eval_batch_lpt(machines, |m| self.evaluate_cached(m, cache))
    }
}
