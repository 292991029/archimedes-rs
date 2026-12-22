//! Ordered JSON Lines output with bounded buffering, independent of thread count.
use archimedes_rs::{Evaluation, Machine, PairedSummary};
use serde::Serialize;
use std::collections::{HashMap, VecDeque};
use std::io::{self, BufRead, BufWriter, Write};
use std::path::Path;
use std::time::Instant;

// Fixed boundaries keep reuse and output identical across different pool sizes.
const BLOCK: usize = 32;
pub(super) const MAX_LINE_BYTES: usize = 4 * 1024 * 1024;

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct BatchOptions {
    pub cache_capacity: usize,
    pub stats_json: bool,
}

#[derive(Serialize)]
struct Row<'a> {
    index: usize,
    file: Option<&'a str>,
    reused_from: Option<usize>,
    error: Option<&'a str>,
    result: Option<&'a PairedSummary>,
}

#[derive(Default)]
struct Stats {
    requests: usize,
    errors: usize,
    evaluated: usize,
    valid: usize,
    solver_work: usize,
}

impl Stats {
    fn code(&self) -> i32 {
        if self.errors != 0 {
            2
        } else {
            i32::from(self.valid != self.evaluated)
        }
    }
}

type Input = (Option<String>, Result<Machine, String>);

enum SlotEntry {
    Error(String),
    Cached(usize, PairedSummary),
    Block(usize, usize),
}

fn read_bounded_line(
    reader: &mut impl BufRead,
    buf: &mut Vec<u8>,
    limit: usize,
) -> io::Result<Option<bool>> {
    buf.clear();
    let mut read_any = false;
    let mut oversized = false;
    loop {
        let avail = reader.fill_buf()?;
        if avail.is_empty() {
            return Ok(read_any.then_some(!oversized));
        }
        read_any = true;
        if let Some(pos) = avail.iter().position(|&b| b == b'\n') {
            let chunk = &avail[..pos];
            if !oversized && buf.len().saturating_add(chunk.len()) <= limit {
                buf.extend_from_slice(chunk);
            } else {
                oversized = true;
            }
            reader.consume(pos + 1);
            return Ok(Some(!oversized));
        }
        let n = avail.len();
        if !oversized && buf.len().saturating_add(n) <= limit {
            buf.extend_from_slice(avail);
        } else {
            oversized = true;
        }
        reader.consume(n);
    }
}

fn stdin_lines(mut reader: impl BufRead, limit: usize) -> impl Iterator<Item = io::Result<Input>> {
    let mut buf = Vec::new();
    std::iter::from_fn(move || match read_bounded_line(&mut reader, &mut buf, limit) {
        Ok(None) => None,
        Ok(Some(false)) => Some(Ok((None, Err(format!("line exceeds {limit} bytes"))))),
        Ok(Some(true)) => {
            let machine = std::str::from_utf8(&buf)
                .map_err(|e| e.to_string())
                .and_then(Machine::from_json);
            Some(Ok((None, machine)))
        }
        Err(e) => Some(Err(e)),
    })
}

fn process(
    mut inputs: impl Iterator<Item = io::Result<Input>>,
    eval: &Evaluation,
    opts: BatchOptions,
    mut out: impl Write,
) -> io::Result<Stats> {
    let mut stats = Stats::default();
    let mut global_cache: HashMap<Vec<u8>, (usize, PairedSummary)> = HashMap::new();
    let mut global_order: VecDeque<Vec<u8>> = VecDeque::new();
    let use_global = opts.cache_capacity > 0;
    loop {
        let mut machines = Vec::new();
        let mut block_meta: Vec<(usize, Vec<u8>)> = Vec::new();
        let mut seen = HashMap::new();
        let mut slots = Vec::with_capacity(BLOCK);
        for input in inputs.by_ref().take(BLOCK) {
            let (file, machine) = input?;
            let index = stats.requests;
            stats.requests += 1;
            let entry = match machine {
                Ok(m) => {
                    // Use the complete validated design, including controllers.
                    // The solver, scene and frequency are constant for the command.
                    let key =
                        serde_json::to_vec(&(m.body(), m.controls())).expect("validated machine");
                    if use_global {
                        if let Some((first, cached)) = global_cache.get(&key) {
                            SlotEntry::Cached(*first, cached.clone())
                        } else if let Some(&(first, slot)) = seen.get(&key) {
                            SlotEntry::Block(first, slot)
                        } else {
                            let slot = machines.len();
                            machines.push(m);
                            block_meta.push((index, key.clone()));
                            seen.insert(key, (index, slot));
                            SlotEntry::Block(index, slot)
                        }
                    } else {
                        let (first, slot) = *seen.entry(key).or_insert_with(|| {
                            machines.push(m);
                            (index, machines.len() - 1)
                        });
                        SlotEntry::Block(first, slot)
                    }
                }
                Err(e) => SlotEntry::Error(e),
            };
            slots.push((index, file, entry));
        }
        if slots.is_empty() {
            return Ok(stats);
        }
        let pairs = eval.evaluate_batch(&machines);
        stats.evaluated += pairs.len();
        for pair in &pairs {
            stats.valid += usize::from(pair.distance.is_some());
            stats.solver_work += pair.solver_work;
        }
        if use_global {
            for ((first, key), pair) in block_meta.into_iter().zip(pairs.iter()) {
                global_order.push_back(key.clone());
                global_cache.insert(key, (first, pair.clone()));
                while global_cache.len() > opts.cache_capacity {
                    if let Some(evicted) = global_order.pop_front() {
                        global_cache.remove(&evicted);
                    }
                }
            }
        }
        for (index, file, entry) in &slots {
            let mut row = Row {
                index: *index,
                file: file.as_deref(),
                reused_from: None,
                error: None,
                result: None,
            };
            match entry {
                SlotEntry::Block(first, slot) => {
                    row.reused_from = (first != index).then_some(*first);
                    row.result = Some(&pairs[*slot]);
                }
                SlotEntry::Cached(first, pair) => {
                    row.reused_from = Some(*first);
                    row.result = Some(pair);
                }
                SlotEntry::Error(e) => {
                    stats.errors += 1;
                    row.error = Some(e);
                }
            }
            serde_json::to_writer(&mut out, &row)?;
            out.write_all(b"\n")?;
        }
        out.flush()?;
    }
}

pub(super) fn run(path: &Path, eval: &Evaluation, opts: BatchOptions) -> Result<i32, String> {
    let start = Instant::now();
    let out = BufWriter::new(io::stdout().lock());
    let stats = if path == Path::new("-") {
        process(stdin_lines(io::stdin().lock(), MAX_LINE_BYTES), eval, opts, out)
    } else {
        let files = super::json_files(path)?.into_iter().map(|p| {
            let file = p.file_name().map(|s| s.to_string_lossy().into_owned());
            Ok((file, Machine::from_file(&p)))
        });
        process(files, eval, opts, out)
    }
    .map_err(|e| format!("batch I/O: {e}"))?;
    if stats.requests == 0 {
        return Err("empty batch".into());
    }
    let secs = start.elapsed().as_secs_f64();
    let reused = stats.requests - stats.errors - stats.evaluated;
    let failed = stats.evaluated - stats.valid;
    let valid_per_s = stats.valid as f64 / secs.max(f64::EPSILON);
    if opts.stats_json {
        let summary = serde_json::json!({
            "requests": stats.requests,
            "input_errors": stats.errors,
            "reused": reused,
            "evaluated": stats.evaluated,
            "valid": stats.valid,
            "failed": failed,
            "solver_work": stats.solver_work,
            "threads": rayon::current_num_threads(),
            "wall_s": secs,
            "valid_per_s": valid_per_s,
        });
        eprintln!("{summary}");
    } else {
        eprintln!(
            "requests={} input_errors={} reused={} evaluated={} valid={} failed={} solver_work={} threads={} wall={secs:.3}s valid_per_s={valid_per_s:.2}",
            stats.requests, stats.errors, reused, stats.evaluated, stats.valid, failed,
            stats.solver_work, rayon::current_num_threads()
        );
    }
    Ok(stats.code())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn invalid_and_duplicate_slots_do_not_reorder_or_drop_results() {
        let file = Path::new(env!("CARGO_MANIFEST_DIR")).join("fixtures/p15/roll.json");
        let m = Machine::from_file(&file).unwrap();
        // Keep the rod and joint arrays identical and only change the control.
        let raw = serde_json::json!({"schema":"archimedes.p15.1","body":m.body(),"controls":[{"mode":"constant"}]});
        let changed = Machine::from_json(&raw.to_string()).unwrap();
        let inputs = [Ok(m.clone()), Machine::from_json("{}"), Ok(m), Ok(changed)];
        let mut output = Vec::new();
        let eval = Evaluation::new(480).unwrap();
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(2)
            .build()
            .unwrap();
        let stats = pool
            .install(|| {
                process(
                    inputs.into_iter().map(|v| Ok((None, v))),
                    &eval,
                    BatchOptions::default(),
                    &mut output,
                )
            })
            .unwrap();
        let rows: Vec<serde_json::Value> = output
            .lines()
            .map(|l| serde_json::from_str(&l.unwrap()).unwrap())
            .collect();
        assert_eq!(
            (stats.code(), stats.requests, stats.errors, stats.evaluated),
            (2, 4, 1, 2)
        );
        assert_eq!(rows.len(), 4);
        for (i, row) in rows.iter().enumerate() {
            assert_eq!(row["index"], i);
            assert!(row["result"].get("elapsed_ms").is_none());
        }
        assert!(rows[1]["error"].is_string() && rows[1]["result"].is_null());
        assert_eq!(rows[2]["reused_from"], 0);
        assert_eq!(rows[2]["result"], rows[0]["result"]);
        assert!(rows[3]["reused_from"].is_null() && rows[3]["result"].is_object());
    }

    #[test]
    fn cross_block_cache_reuses_across_block_boundaries() {
        let file = Path::new(env!("CARGO_MANIFEST_DIR")).join("fixtures/p15/roll.json");
        let m = Machine::from_file(&file).unwrap();
        let eval = Evaluation::new(480).unwrap();
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(2)
            .build()
            .unwrap();
        let count = BLOCK + 1;
        let run_case = |cap: usize| {
            let mut output = Vec::new();
            let stats = pool
                .install(|| {
                    process(
                        (0..count).map(|_| Ok((None, Ok(m.clone())))),
                        &eval,
                        BatchOptions {
                            cache_capacity: cap,
                            stats_json: false,
                        },
                        &mut output,
                    )
                })
                .unwrap();
            let rows: Vec<serde_json::Value> = output
                .lines()
                .map(|l| serde_json::from_str(&l.unwrap()).unwrap())
                .collect();
            (stats, rows)
        };
        let (uncached, rows_uncached) = run_case(0);
        assert_eq!(uncached.evaluated, 2);
        assert!(rows_uncached[BLOCK]["reused_from"].is_null());

        let (cached, rows_cached) = run_case(16);
        assert_eq!(cached.evaluated, 1);
        assert_eq!(rows_cached[BLOCK]["reused_from"], 0);
        assert_eq!(rows_cached[BLOCK]["result"], rows_cached[0]["result"]);
    }

    #[test]
    fn oversized_stdin_line_reports_error_and_continues() {
        let file = Path::new(env!("CARGO_MANIFEST_DIR")).join("fixtures/p15/roll.json");
        let compact = serde_json::to_string(
            &serde_json::from_str::<serde_json::Value>(&std::fs::read_to_string(&file).unwrap())
                .unwrap(),
        )
        .unwrap();
        let limit = compact.len() + 16;
        let mut data = vec![b'x'; limit + 10];
        data.push(b'\n');
        data.extend_from_slice(compact.as_bytes());
        data.push(b'\n');

        let mut output = Vec::new();
        let eval = Evaluation::new(480).unwrap();
        let stats = process(
            stdin_lines(io::Cursor::new(data), limit),
            &eval,
            BatchOptions::default(),
            &mut output,
        )
        .unwrap();
        let rows: Vec<serde_json::Value> = output
            .lines()
            .map(|l| serde_json::from_str(&l.unwrap()).unwrap())
            .collect();
        assert_eq!((stats.requests, stats.errors, stats.evaluated), (2, 1, 1));
        assert!(rows[0]["error"]
            .as_str()
            .unwrap()
            .contains("line exceeds"));
        assert!(rows[0]["result"].is_null());
        assert!(rows[1]["error"].is_null() && rows[1]["result"].is_object());
    }
}
