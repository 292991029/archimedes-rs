mod batch;

use std::env;
use std::fs;
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::process;
use std::sync::OnceLock;
use std::time::Instant;

use rayon::prelude::*;

use archimedes_rs::{bench, certify, CertifyOptions, Evaluation, Machine, Scene};

#[derive(Debug)]
struct Options {
    eval: Evaluation,
    runs: usize,
    threads: Option<usize>,
    robust: bool,
    diagnostics: bool,
    batch: batch::BatchOptions,
}

fn options(args: &[String], cmd: &str) -> Result<Options, String> {
    let mut hz = None;
    let mut runs = None;
    let mut threads = None;
    let mut scene = None;
    let mut record = false;
    let mut robust = false;
    let mut diagnostics = false;
    let mut cache_capacity = None;
    let mut stats_json = false;
    let mut args = args.iter();
    while let Some(key) = args.next() {
        let mut value = || {
            args.next()
                .ok_or_else(|| format!("missing value after {key}"))
        };
        let number = |s: &str| {
            s.parse::<usize>()
                .ok()
                .filter(|&n| n > 0)
                .ok_or_else(|| format!("expected a positive integer after {key}"))
        };
        match key.as_str() {
            "--hz" if cmd != "certify" && hz.is_none() => hz = Some(number(value()?)?),
            "--runs" if cmd == "bench" && runs.is_none() => runs = Some(number(value()?)?),
            "--threads" if matches!(cmd, "batch" | "bench" | "certify") && threads.is_none() => {
                let n = number(value()?)?;
                if n > rayon::max_num_threads() {
                    return Err("thread count exceeds Rayon limit".into());
                }
                threads = Some(n);
            }
            "--scene" if matches!(cmd, "run" | "batch") && scene.is_none() => {
                scene = Some(value()?.parse::<Scene>()?);
            }
            "--record" if matches!(cmd, "run" | "batch") && !record => record = true,
            "--cache" if cmd == "batch" && cache_capacity.is_none() => {
                cache_capacity = Some(number(value()?)?);
            }
            "--stats-json" if cmd == "batch" && !stats_json => stats_json = true,
            "--robust" if cmd == "certify" && !robust => robust = true,
            "--diagnostics" if cmd == "certify" && !diagnostics => diagnostics = true,
            _ => return Err(format!("unknown or repeated option {key}")),
        }
    }
    let mut eval = Evaluation::new(hz.unwrap_or(480))?;
    eval.record = record;
    eval.scene = scene.unwrap_or_default();
    eval.timings = matches!(cmd, "run" | "compare");
    Ok(Options {
        eval,
        runs: runs.unwrap_or(64),
        threads,
        robust,
        diagnostics,
        batch: batch::BatchOptions {
            cache_capacity: cache_capacity.unwrap_or(0),
            stats_json,
        },
    })
}

fn cmd_verify() -> i32 {
    let results = bench::run_all();
    let mut ok = true;
    for r in &results {
        println!(
            "{} {:<18} {}",
            if r.passed { "PASS" } else { "FAIL" },
            r.name,
            r.detail
        );
        ok &= r.passed;
    }
    if ok {
        0
    } else {
        1
    }
}

fn cmd_run(path: &Path, eval: &Evaluation) -> Result<i32, String> {
    let m = Machine::from_file(path)?;
    let r = eval.evaluate(&m);
    let mut out = BufWriter::new(io::stdout().lock());
    if eval.record {
        serde_json::to_writer(&mut out, &r)
    } else {
        serde_json::to_writer_pretty(&mut out, &r)
    }
    .map_err(|e| e.to_string())?;
    out.write_all(b"\n")
        .and_then(|_| out.flush())
        .map_err(|e| e.to_string())?;
    Ok(i32::from(r.distance.is_none()))
}

fn json_files(dir: &Path) -> Result<Vec<PathBuf>, String> {
    let mut files: Vec<PathBuf> = match fs::read_dir(dir) {
        Ok(rd) => rd
            .map(|entry| entry.map(|e| e.path()))
            .collect::<Result<_, _>>()
            .map_err(|e| format!("error reading directory entry: {e}"))?,
        Err(e) => return Err(format!("error reading {}: {e}", dir.display())),
    };
    files.retain(|p| {
        p.is_file()
            && p.extension()
                .is_some_and(|s| s.eq_ignore_ascii_case("json"))
    });
    if files.is_empty() {
        return Err(format!("no JSON files in {}", dir.display()));
    }
    files.sort();
    Ok(files)
}

fn cmd_compare(dir: &Path, eval: &Evaluation) -> Result<i32, String> {
    let mut code = 0;
    let files = json_files(dir)?;
    println!(
        "{:<10} {:>10} {:>8} {:>7} {:>8} {:>8} {:>9} {:>8} {:>12}",
        "fixture", "distance", "used_J", "wait_s", "box_cnt", "box_inv", "shock_g", "ms", "status"
    );
    for p in files {
        let name = p.file_stem().unwrap_or_default().to_string_lossy();
        let m = match Machine::from_file(&p) {
            Ok(m) => m,
            Err(e) => {
                println!("{name:<10} ERR: {e}");
                code = 2;
                continue;
            }
        };
        let r = eval.evaluate(&m);
        if r.distance.is_none() {
            code = code.max(1);
        }
        let d_str = r
            .distance
            .map(|v| format!("{v:+.4}"))
            .unwrap_or_else(|| "—".into());
        let (used, wait, cnt, inv, shock) = match &r.on {
            Some(on) => (
                format!("{:.3}", on.used_j),
                format!("{:.2}", on.wait_s),
                format!("{:.2}", on.box_contact_s),
                format!("{:.2}", on.box_inverted_s),
                format!("{:.2}", on.max_shock_g),
            ),
            None => (
                "—".into(),
                format!("{:.2}", r.off.wait_s),
                "—".into(),
                "—".into(),
                "—".into(),
            ),
        };
        let status = r.reason.as_deref().unwrap_or("OK");
        println!(
            "{name:<10} {d_str:>10} {used:>8} {wait:>7} {cnt:>8} {inv:>8} {shock:>9} {:>8.1} {status:>12}",
            r.elapsed_ms.unwrap()
        );
    }
    Ok(code)
}

fn cmd_bench(path: &Path, runs: usize, eval: &Evaluation) -> i32 {
    let hz = eval.hz();
    let m = match Machine::from_file(path) {
        Ok(m) => m,
        Err(e) => {
            eprintln!("error: {e}");
            return 2;
        }
    };
    let t0 = Instant::now();
    // Keep one reference, even for long runs. An early abort isn't a completed pair.
    let sample = OnceLock::new();
    let (valid, consistent) = (0..runs)
        .into_par_iter()
        .map(|_| {
            let result = eval.evaluate(&m);
            if let Some(d) = result.distance {
                let summary = serde_json::to_vec(&result).expect("serializable result");
                let reference = sample.get_or_init(|| (d, summary.clone()));
                (1_usize, reference.1 == summary)
            } else {
                (0, false)
            }
        })
        .reduce(|| (0, true), |a, b| (a.0 + b.0, a.1 && b.1));
    let wall_s = t0.elapsed().as_secs_f64();
    let evals_s = valid as f64 / wall_s.max(f64::EPSILON);
    let d0 = sample.get().map(|key| key.0);
    let deterministic = if valid != runs || runs < 2 {
        "unverified"
    } else if consistent {
        "true"
    } else {
        "false"
    };
    println!(
        "runs={runs} valid={valid} failed={} hz={hz} threads={} wall={wall_s:.3}s throughput={evals_s:.2} paired/s deterministic={deterministic} sample_d={d0:?}",
        runs - valid, rayon::current_num_threads()
    );
    if valid == runs && consistent {
        0
    } else {
        1
    }
}

fn cmd_certify(path: &Path, opts: &Options) -> Result<i32, String> {
    let m = Machine::from_file(path)?;
    let report = certify(
        &m,
        CertifyOptions {
            robust: opts.robust,
            diagnostics: opts.diagnostics,
            timings: true,
        },
    );
    let mut out = BufWriter::new(io::stdout().lock());
    serde_json::to_writer_pretty(&mut out, &report).map_err(|e| e.to_string())?;
    out.write_all(b"\n")
        .and_then(|_| out.flush())
        .map_err(|e| e.to_string())?;
    let ok = report.verdict.status == "confirmed"
        && (!opts.robust || report.verdict.robust == Some(true));
    Ok(i32::from(!ok))
}

fn execute() -> Result<i32, String> {
    let args: Vec<String> = env::args().collect();
    match args.get(1).map(String::as_str) {
        Some("verify") if args.len() == 2 => Ok(cmd_verify()),
        Some(cmd @ ("run" | "compare" | "bench" | "batch" | "certify")) if args.len() >= 3 => {
            let path = Path::new(&args[2]);
            let opts = options(&args[3..], cmd)?;
            if let Some(n) = opts.threads {
                rayon::ThreadPoolBuilder::new().num_threads(n).build_global()
                    .map_err(|e| format!("thread pool: {e}"))?;
            }
            match cmd {
                "bench" => Ok(cmd_bench(path, opts.runs, &opts.eval)),
                "batch" => batch::run(path, &opts.eval, opts.batch),
                "certify" => cmd_certify(path, &opts),
                "compare" => cmd_compare(path, &opts.eval),
                _ => cmd_run(path, &opts.eval),
            }
        }
        _ => Err("usage: archimedes-rs <verify | run <file> [--scene plain] [--record] | certify <file> [--robust] [--diagnostics] [--threads N] | batch <dir|-> [--scene plain] [--record] [--threads N] [--cache N] [--stats-json] | compare <dir> | bench <file> [--runs 64] [--threads N]> [--hz 480]".into()),
    }
}

fn main() {
    let code = execute().unwrap_or_else(|e| {
        eprintln!("error: {e}");
        2
    });
    process::exit(code);
}

#[cfg(test)]
mod tests {
    use super::options;

    #[test]
    fn invalid_flags_do_not_change_the_requested_experiment() {
        let parse = |args: &[&str]| {
            options(
                &args.iter().map(|s| s.to_string()).collect::<Vec<_>>(),
                "bench",
            )
            .map(|o| (o.eval.hz(), o.runs))
        };
        assert_eq!(parse(&[]).unwrap(), (480, 64));
        assert_eq!(parse(&["--runs", "2", "--hz", "960"]).unwrap(), (960, 2));
        assert!(parse(&["--runs", "0"]).is_err());
        assert!(parse(&["--hz", "481"]).is_err());
        assert!(parse(&["--hz", "abc"]).is_err());
        assert!(parse(&["--hz"]).is_err());
        assert!(parse(&["--hz", "480", "--hz", "960"]).is_err());
        assert!(parse(&["--threads", "0"]).is_err());
        assert!(parse(&["--record"]).is_err());
        assert!(options(&["--scene".into(), "random".into()], "run").is_err());
        assert!(options(&["--record".into(), "--record".into()], "batch").is_err());
        let o = options(
            &["--record".into(), "--scene".into(), "tilt+".into()],
            "batch",
        )
        .unwrap();
        assert!(o.eval.record && !o.eval.timings);
        assert_eq!(o.eval.scene, super::Scene::TiltPlus);
    }

    #[test]
    fn json_files_skips_directories_with_json_extension() {
        let root = std::env::temp_dir().join(format!("archimedes_json_files_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let nested_dir = root.join("subdir.json");
        let real_file = root.join("machine.json");
        std::fs::create_dir_all(&nested_dir).unwrap();
        std::fs::write(&real_file, "{}").unwrap();
        let files = super::json_files(&root).unwrap();
        let _ = std::fs::remove_dir_all(&root);
        assert_eq!(files, vec![real_file]);
    }

    #[test]
    fn certify_and_batch_flags_parse_strictly() {
        let cert = options(
            &[
                "--robust".into(),
                "--diagnostics".into(),
                "--threads".into(),
                "2".into(),
            ],
            "certify",
        )
        .unwrap();
        assert!(cert.robust && cert.diagnostics && cert.threads == Some(2));
        assert!(options(&["--hz".into(), "480".into()], "certify").is_err());

        let batch = options(
            &["--cache".into(), "64".into(), "--stats-json".into()],
            "batch",
        )
        .unwrap();
        assert_eq!(batch.batch.cache_capacity, 64);
        assert!(batch.batch.stats_json);
        assert!(options(&["--cache".into(), "0".into()], "batch").is_err());
    }
}
