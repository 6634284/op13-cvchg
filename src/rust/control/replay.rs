// SPDX-License-Identifier: GPL-2.0-only
// Real-device CSV offline replay harness for `ControlEngine::step_tick()`.
// - In-repo sanitized trace test runs in CI with zero external data or PII.
// - Local corpus replay automatically discovers and replays all `.csv`/`.csv.gz` recordings
//   under `.local/issue/` (gitignored) when present on the maintainer's workstation.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use crate::control::engine::{ControlEngine, ControlOut, StartupObs, TickEvent, TickObs};
use crate::control::sim::policy_and_config_for_model;
use crate::sys::BatteryLog;

#[derive(Clone, Debug)]
struct CsvRecord {
    epoch_s: f64,
    soc: i64,
    vbat_mv: i64,
    ibat_ma: i64,
    temp01: i64,
    vbus_mv: i64,
    chgtype: i64,
    recorded_target_ma: i64,
    note: String,
}

#[derive(Clone, Debug)]
struct ParsedCsv {
    series_hint: Option<u8>,
    rows: Vec<CsvRecord>,
}

fn read_csv_text(path: &Path) -> Option<String> {
    if path.extension().and_then(|e| e.to_str()) == Some("gz") {
        let out = Command::new("gzip").arg("-dc").arg(path).output().ok()?;
        if !out.status.success() {
            return None;
        }
        Some(String::from_utf8_lossy(&out.stdout).into_owned())
    } else {
        fs::read_to_string(path).ok()
    }
}

fn parse_csv_str(content: &str) -> ParsedCsv {
    let mut series_hint = None;
    let mut rows = Vec::new();
    for (idx, raw) in content.lines().enumerate() {
        let line = raw.trim();
        if line.is_empty() || (idx == 0 && line.starts_with("epoch,")) {
            continue;
        }
        if line.contains(",init,") {
            if line.contains("series=1S") {
                series_hint = Some(1);
            } else if line.contains("series=2S") {
                series_hint = Some(2);
            }
            continue;
        }
        let cols: Vec<&str> = line.splitn(9, ',').collect();
        if cols.len() < 9 {
            continue;
        }
        let Ok(epoch_s) = cols[0].parse::<f64>() else {
            continue;
        };
        let (Ok(soc), Ok(vbat_mv), Ok(ibat_ma), Ok(temp01), Ok(vbus_mv), Ok(chgtype), Ok(rec_tgt)) = (
            cols[1].parse::<i64>(),
            cols[2].parse::<i64>(),
            cols[3].parse::<i64>(),
            cols[4].parse::<i64>(),
            cols[5].parse::<i64>(),
            cols[6].parse::<i64>(),
            cols[7].parse::<i64>(),
        ) else {
            continue;
        };
        rows.push(CsvRecord {
            epoch_s,
            soc,
            vbat_mv,
            ibat_ma,
            temp01,
            vbus_mv,
            chgtype,
            recorded_target_ma: rec_tgt,
            note: cols[8].to_string(),
        });
    }
    ParsedCsv { series_hint, rows }
}

/// Companion-log metadata extracted (if `cvchg.log` / `cvchg.log.1` sits alongside the CSV).
#[derive(Clone, Debug, Default)]
struct CompanionMeta {
    model: Option<String>,
    thermal_target: Option<i64>,
    ufcs_power_mw: Option<i64>,
    pps_power_mw: Option<i64>,
}

fn parse_kv_i64(line: &str, key: &str) -> Option<i64> {
    let pos = line.find(key)?;
    let rest = &line[pos + key.len()..];
    let tok = rest.split_whitespace().next()?;
    tok.parse::<i64>().ok()
}

fn scan_companion_logs(csv_path: &Path) -> CompanionMeta {
    let mut meta = CompanionMeta::default();
    let Some(dir) = csv_path.parent() else {
        return meta;
    };
    for name in &["cvchg.log", "cvchg.log.1"] {
        let lp = dir.join(name);
        let Ok(txt) = fs::read_to_string(&lp) else {
            continue;
        };
        for line in txt.lines() {
            if meta.model.is_none() && line.contains("profile=") {
                if let Some(pos) = line.find("profile=") {
                    let rest = &line[pos + 8..];
                    let model_tok = rest.split([' ', ')']).next().unwrap_or("");
                    if !model_tok.is_empty() {
                        meta.model = Some(model_tok.to_string());
                    }
                }
            }
            if meta.thermal_target.is_none() && line.contains("thermal_tgt=") {
                meta.thermal_target = parse_kv_i64(line, "thermal_tgt=");
            }
            if line.contains("CAP proto=15 power=") && meta.ufcs_power_mw.is_none() {
                meta.ufcs_power_mw = parse_kv_i64(line, "power=");
            }
            if line.contains("CAP proto=8 power=") && meta.pps_power_mw.is_none() {
                meta.pps_power_mw = parse_kv_i64(line, "power=");
            }
        }
    }
    meta
}

fn infer_power_mw(rows: &[CsvRecord], proto: i64, meta: &CompanionMeta, cap_max_ma: i64) -> i64 {
    let max_ma = rows
        .iter()
        .filter(|r| r.chgtype == proto)
        .map(|r| r.recorded_target_ma.max(r.ibat_ma))
        .max()
        .unwrap_or(5000);
    if proto == 8 {
        if let Some(mw) = meta.pps_power_mw {
            if mw / 11 + 500 >= max_ma {
                return mw;
            }
        }
        return 55_000;
    }
    if proto == 15 {
        if let Some(mw) = meta.ufcs_power_mw {
            // Only reuse companion log CAP when it matches this CSV's recorded current envelope
            // (a single cvchg.log may span both 33W and 100W UFCS sessions in the same directory).
            if mw / 11 + 500 >= max_ma {
                return mw;
            }
        }
        let est_w = (max_ma * 11 + 999) / 1000;
        let tier_w = if est_w <= 35 {
            33
        } else if est_w <= 46 {
            44
        } else if est_w <= 60 {
            55
        } else if est_w <= 85 {
            80
        } else if est_w <= 105 {
            100
        } else if est_w <= 125 {
            120
        } else {
            150
        };
        return (tier_w * 1000).min((cap_max_ma * 11).max(33_000));
    }
    0
}

#[derive(Clone, Debug, Default)]
struct ReplaySummary {
    rows: usize,
    engaged_rows: usize,
    max_target_ma: i64,
    failsafe_events: usize,
    failsafe_latches: usize,
    failsafe_breaker: bool,
    hard_red_events: usize,
    emerg_events: usize,
    timer_resets: usize,
    high_r_latched: bool,
    soft_cap_locked: bool,
    terminated: bool,
    high_temp_releases: usize,
    low_temp_holds: usize,
    mean_abs_target_diff_ma: Option<i64>,
    final_phase: &'static str,
}

fn replay_csv_records(
    parsed: &ParsedCsv,
    model: &str,
    meta: &CompanionMeta,
    led_on_override: bool,
) -> ReplaySummary {
    let (policy, mut cfg, caps) = policy_and_config_for_model(model);
    if let Some(tt) = meta.thermal_target {
        cfg.thermal_target = tt;
    }
    if let Some(s) = parsed.series_hint {
        cfg.cell_series = s;
    }
    let (mut engine, _) = ControlEngine::new(cfg, policy.clone(), caps, true);

    let mut sum = ReplaySummary {
        rows: parsed.rows.len(),
        ..Default::default()
    };
    if parsed.rows.is_empty() {
        sum.final_phase = engine.phase_name();
        return sum;
    }

    let first_epoch = parsed.rows[0].epoch_s;
    let _ = engine.init_session(&StartupObs {
        now_ms: 1000,
        dry_run: false,
        init_temp: Some(parsed.rows[0].temp01),
        ht_hold_exists: false,
        plc_on: false,
        plc_status: "0".to_string(),
        warm_stat: None,
    });

    let ufcs_mw = infer_power_mw(&parsed.rows, 15, meta, policy.cap_max.0);
    let pps_mw = infer_power_mw(&parsed.rows, 8, meta, policy.pps_cap_max.0);

    let mut last_now_ms: u64 = 1000;
    let mut diff_sum: i64 = 0;
    let mut diff_cnt: i64 = 0;

    for (idx, row) in parsed.rows.iter().enumerate() {
        let rel_ms = ((row.epoch_s - first_epoch).max(0.0) * 1000.0).round() as u64 + 1000;
        let now_ms = if idx == 0 {
            rel_ms
        } else {
            rel_ms.max(last_now_ms + 100)
        };
        last_now_ms = now_ms;

        let wired_online = if row.note == "PROTO_LOST" || (row.chgtype == 0 && row.vbus_mv < 2000) {
            0
        } else {
            1
        };
        let batt = BatteryLog {
            vbat_mv: row.vbat_mv,
            ibat_ma: row.ibat_ma,
            discharging: row.ibat_ma == 0 && row.vbus_mv < 5500,
            ui_soc: row.soc,
            batt_temp: row.temp01,
            wired_online,
            charge_type: row.chgtype,
            wired_vbus_mv: row.vbus_mv,
            led_on: led_on_override,
            ..Default::default()
        };
        let power_mw = match row.chgtype {
            15 => ufcs_mw,
            8 => pps_mw,
            _ => 0,
        };
        let obs = TickObs {
            now_ms,
            usb_online: Some(true),
            batt: Some(batt),
            adapter_power: power_mw,
            cpa_power: power_mw,
            adapter_imax: 0,
            warm_stat: None,
            cvchg_loaded: true,
            plc_on: row.note == "PLC_BYPASS",
            plc_status: if row.note == "PLC_BYPASS" {
                "2".to_string()
            } else {
                "0".to_string()
            },
            ht_hold_exists: engine.is_high_temp_hold(),
            kernel_safety: Default::default(),
            health: None,
        };

        let pre_eff_cap = engine.effective_cap_ma();
        let out = engine.step_tick(&obs);
        let eff_cap = pre_eff_cap.max(engine.effective_cap_ma());
        if let ControlOut::Active { bus_ma, .. } = out.hw.control {
            assert!(bus_ma >= 0, "negative target in replay: {}", bus_ma);
            if eff_cap > 0 {
                assert!(
                    bus_ma <= eff_cap,
                    "replay target {} exceeded effective_cap {}",
                    bus_ma,
                    eff_cap
                );
            }
        }
        let mut need_finish_tr = false;

        for ev in &out.events {
            match ev {
                TickEvent::Csv(r) => match r.note.as_str() {
                    "FAILSAFE" => sum.failsafe_events += 1,
                    "FAILSAFE_BREAKER" => sum.failsafe_breaker = true,
                    "HARD_RED" => sum.hard_red_events += 1,
                    "EMERG" => sum.emerg_events += 1,
                    "HIGH_TEMP_RELEASE" => sum.high_temp_releases += 1,
                    "LOW_TEMP_HOLD" | "LOW_TEMP_RELEASE" => sum.low_temp_holds += 1,
                    "SOFT_CAP_LOCK" => sum.soft_cap_locked = true,
                    "HIGH_R_MODE" => sum.high_r_latched = true,
                    _ => {}
                },
                TickEvent::Log(msg) => {
                    if msg.starts_with("FAILSAFE latch ") {
                        sum.failsafe_latches += 1;
                    } else if msg.starts_with("TERMINATE") {
                        sum.terminated = true;
                    }
                }
                TickEvent::TimerReset(_) => {
                    sum.timer_resets += 1;
                    need_finish_tr = true;
                }
                TickEvent::RearmGauge(_) => {}
            }
        }

        if need_finish_tr {
            let next_row = parsed.rows.get(idx + 1).unwrap_or(row);
            let post_b = BatteryLog {
                vbat_mv: next_row.vbat_mv,
                ibat_ma: next_row.ibat_ma,
                discharging: false,
                ui_soc: next_row.soc,
                batt_temp: next_row.temp01,
                wired_online: 1,
                charge_type: next_row.chgtype,
                wired_vbus_mv: next_row.vbus_mv,
                led_on: led_on_override,
                ..Default::default()
            };
            let _ = engine.finish_timer_reset(Some(post_b), now_ms + 3000, true, 2000, 3, true);
        }

        if let Some(a) = engine.active() {
            sum.engaged_rows += 1;
            sum.max_target_ma = sum.max_target_ma.max(a.target.0);
            if row.recorded_target_ma > 0 && row.note.starts_with("adj=") {
                diff_sum += (a.target.0 - row.recorded_target_ma).abs();
                diff_cnt += 1;
            }
            if a.pid.dcir.high_r_mode {
                sum.high_r_latched = true;
            }
            if a.pid.ratchet.locked {
                sum.soft_cap_locked = true;
            }
        }
    }

    if diff_cnt > 0 {
        sum.mean_abs_target_diff_ma = Some(diff_sum / diff_cnt);
    }
    sum.final_phase = engine.phase_name();
    sum
}

fn collect_csv_files(dir: &Path, out: &mut Vec<PathBuf>) {
    let Ok(entries) = fs::read_dir(dir) else {
        return;
    };
    let mut paths: Vec<PathBuf> = entries.flatten().map(|e| e.path()).collect();
    paths.sort();
    for p in paths {
        if p.is_dir() {
            collect_csv_files(&p, out);
        } else if let Some(name) = p.file_name().and_then(|n| n.to_str()) {
            if name.ends_with(".csv") || name.ends_with(".csv.gz") {
                out.push(p);
            }
        }
    }
}

/// Deterministic in-repo synthetic CSV replay test (runs in CI without `.local/issue/`).
#[test]
fn replay_synthetic_csv_trace_end_to_end() {
    let csv = "\
epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note
1700000000.0,init,,,,,,,start series=2S
1700000001.0,60,4150,1800,340,8600,15,2000,adj=1 err=410 int=0
1700000002.0,60,4180,2400,341,8700,15,2500,adj=1 err=380 int=100
1700000003.0,60,4220,3000,342,8800,15,3000,adj=1 err=340 int=200
1700000004.0,61,4260,3600,343,8900,15,3500,adj=1 err=300 int=200
1700000005.0,61,4300,4200,344,9000,15,4000,adj=1 err=260 int=200
1700000006.0,62,4555,2200,350,9100,15,2200,adj=0 err=5 int=0
1700000007.0,99,4558,1050,350,9100,15,1500,adj=0 err=2 int=0
1700000008.0,100,4559,1020,350,9100,15,1500,adj=0 err=1 int=0
1700000009.0,100,4559,1000,350,9100,15,1500,adj=0 err=1 int=0
1700000010.0,100,4559,980,350,9100,15,1500,adj=0 err=1 int=0
1700000011.0,100,4559,960,350,9100,15,1500,adj=0 err=1 int=0
1700000012.0,100,4559,950,350,9100,15,1500,adj=0 err=1 int=0
";
    let parsed = parse_csv_str(csv);
    assert_eq!(parsed.series_hint, Some(2));
    assert_eq!(parsed.rows.len(), 12);
    let meta = CompanionMeta {
        model: Some("PJZ110".to_string()),
        thermal_target: Some(450),
        ufcs_power_mw: Some(100_000),
        pps_power_mw: None,
    };
    let rep = replay_csv_records(&parsed, "PJZ110", &meta, false);
    assert!(rep.engaged_rows >= 6, "expected engaged rows, got {:?}", rep);
    assert_eq!(rep.failsafe_events, 0);
    assert!(rep.terminated, "100% low-current tail must trigger TERMINATE, got {:?}", rep);
    assert_eq!(rep.final_phase, "done_full");
}

/// Automatically replays every real-device `.csv`/`.csv.gz` under `.local/issue/` when present locally.
/// Gracefully no-ops in CI where `.local/` is gitignored and absent.
#[test]
fn replay_local_issue_corpus_when_present() {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(".local/issue");
    if !root.is_dir() {
        return;
    }
    let mut csv_files = Vec::new();
    collect_csv_files(&root, &mut csv_files);
    assert!(
        !csv_files.is_empty(),
        "expected real CSV files under {}",
        root.display()
    );

    let mut replayed_count = 0usize;
    let mut total_rows = 0usize;

    for path in &csv_files {
        let Some(text) = read_csv_text(path) else {
            continue;
        };
        let parsed = parse_csv_str(&text);
        if parsed.rows.is_empty() {
            continue;
        }
        let meta = scan_companion_logs(path);
        let model = meta.model.as_deref().unwrap_or("PJZ110");
        let rep = replay_csv_records(&parsed, model, &meta, false);

        replayed_count += 1;
        total_rows += rep.rows;

        let rel = path
            .strip_prefix(&root)
            .unwrap_or(path)
            .display()
            .to_string();
        eprintln!(
            "[REPLAY] {:<52} model={:<7} rows={:4} eng={:4} max_tgt={:5} fs={}/{} hr={} em={} tr={} hiR={} lock={} term={} diff={:?} phase={}",
            rel.chars().take(52).collect::<String>(),
            model,
            rep.rows,
            rep.engaged_rows,
            rep.max_target_ma,
            rep.failsafe_events,
            rep.failsafe_latches,
            rep.hard_red_events,
            rep.emerg_events,
            rep.timer_resets,
            u8::from(rep.high_r_latched),
            u8::from(rep.soft_cap_locked),
            u8::from(rep.terminated),
            rep.mean_abs_target_diff_ma,
            rep.final_phase
        );

        // Tier-1 PJZ110 real-device baseline parity checks:
        // zero FAILSAFE, zero false HIGH_R_MODE on healthy OP13 pack!
        if rel.starts_with("pjz110_tier1_baseline_20261221/")
            || rel.starts_with("pjz110_step3_verify_20261221/")
        {
            assert_eq!(
                rep.failsafe_events, 0,
                "Tier-1 healthy baseline {} must have 0 FAILSAFE in replay",
                rel
            );
            assert!(
                !rep.high_r_latched,
                "Tier-1 healthy OP13 baseline {} must not false-positive HIGH_R_MODE",
                rel
            );
            assert!(
                rep.engaged_rows > 0,
                "Tier-1 baseline {} must engage during replay",
                rel
            );
            // Verify high-load 55W PPS screen-on replay (`led_on=true`) avoids 1200mA stall!
            if rel.ends_with("cvchg-run-1797779940.csv.gz") {
                let rep_screen = replay_csv_records(&parsed, model, &meta, true);
                assert_eq!(rep_screen.failsafe_events, 0);
                assert!(rep_screen.max_target_ma >= 4500);
            }
        }
    }

    assert!(replayed_count >= 1, "must replay at least one real CSV");
    assert!(total_rows > 1000, "expected substantial real corpus ticks, got {}", total_rows);
    eprintln!(
        "[REPLAY SUMMARY] replayed={} real CSV sessions, total_ticks={}",
        replayed_count, total_rows
    );
}
