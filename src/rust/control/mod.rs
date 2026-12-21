// SPDX-License-Identifier: GPL-2.0-only
// Constant-voltage & Velocity-PI thermal charging controller orchestrator (multi-device).
// Architecture inspired by mingzun09/op13-cvchg (GPL-2.0-only).

pub mod arbiter;
pub mod pid;
pub mod thermal;
pub mod thresholds;

use std::fs::{self, File, OpenOptions};
use std::io::Write;
use std::path::PathBuf;
use std::process::Command;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::Duration;

use crate::config::{load_config_and_policy, Config};
use crate::device::{DevicePolicy, PlatformCaps, ProtoDisableMode};
use crate::power::cap_for_proto_with_imax;
use crate::sys::{
    classify_module_argv, clear_all_forces, clear_control_forces, clear_kernel_hooks, cv_set,
    epoch_secs, epoch_secs_f64, find_cmd, format_hms, ht_hold_clear, ht_hold_exists,
    ht_hold_is_active, ht_hold_set, is_valid_cell_vbat_mv, mmi_restore, now_ms, parse_kernel_bool,
    pid_alive, plc_bypass_status, read_adapter_imax, read_battery_log, read_num_val,
    read_proc_argv, read_trimmed, set_disable_node, shell_temp_inject_active,
    shell_temp_inject_clear, shell_temp_inject_set, sync_plc_force_buck, sync_protocol_disables,
    vset, write_atomic, BatteryLog, SysEnv, MODULE_VERSION,
};
use crate::units::{BusMa, CellMa, CellMv, Temp01C};

pub use arbiter::{StageBVotes, TwoStageArbiter, VoteSource};
#[cfg(test)]
pub use arbiter::{CandidateKind, StageACandidate};
pub use pid::{
    compute_pps_envelope_with_ctx, GaugeTracker, PidState, PidStepContext, PpsEnvContext,
    COOL_TEMP_MAX_01C, LOW_TEMP_HOLD_01C, LOW_TEMP_RESUME_01C, PPS_PRE_WARN_HIGH_R_MARGIN_MV,
    PPS_PRE_WARN_MARGIN_MV,
};
#[cfg(test)]
pub use pid::{
    compute_pps_envelope, HARD_RED_LOCK_EPISODES, HARD_RED_REPEAT_WINDOW_MS, HIGH_R_COARSE_CAP_MA,
    HIGH_SOC_GENTLE_COARSE_CAP_MA, PPS_HOLD_MAX_MS, PPS_RAMP_SETTLE_MS, WIDE_R_MIN_DI_MA,
    WIDE_R_MOHM_THRESH,
};
pub use thermal::ThermalState;
#[cfg(test)]
pub use thermal::thermal_anti_windup_margin;
pub use thresholds::{
    compute_eff_thresholds_full, effective_temp_bounds, eval_timer_reset_throttle, file_meta_sig,
    high_v_mv, is_ladder_available, need_ladder_hook, parse_warm_stat, read_effective_temp_bounds,
    read_kernel_safety, should_conservative_engage, EffThresholds, FullTermOutcome,
    FullTermTracker, KernelSafetyShadowTracker, SustainedPeakTracker, TempBounds,
};
#[cfg(test)]
pub use thresholds::{
    compute_eff_thresholds, compute_eff_thresholds_with_ladder, effective_temp_bounds_for_proto,
    ibat_to_ibus_ma, parse_kernel_safety_votes, timer_reset_floor, timer_reset_peak_drop_req,
    PPS_SAFE_CLAMP_NO_LADDER_MV,
};

static STOP_REQUESTED: AtomicBool = AtomicBool::new(false);

#[cfg(target_os = "linux")]
const SIG_IGN: usize = 1;

#[cfg(target_os = "linux")]
extern "C" {
    fn signal(sig: i32, handler: usize) -> usize;
}

#[cfg(target_os = "linux")]
extern "C" fn handle_signal(_sig: i32) {
    STOP_REQUESTED.store(true, Ordering::SeqCst);
}

#[cfg(target_os = "linux")]
fn install_signal_handlers() {
    STOP_REQUESTED.store(false, Ordering::SeqCst);
    unsafe {
        signal(1, SIG_IGN); // SIGHUP
        signal(13, SIG_IGN); // SIGPIPE
        signal(2, handle_signal as *const () as usize); // SIGINT
        signal(15, handle_signal as *const () as usize); // SIGTERM
    }
}

#[cfg(not(target_os = "linux"))]
fn install_signal_handlers() {
    STOP_REQUESTED.store(false, Ordering::SeqCst);
}

fn sleep_interruptible(ms: u64) {
    let mut rem = ms;
    while rem > 0 && !STOP_REQUESTED.load(Ordering::Relaxed) {
        let step = rem.min(200);
        thread::sleep(Duration::from_millis(step));
        rem -= step;
    }
}

/// Session-scoped FAILSAFE circuit breaker: after 2 full FAILSAFE latches within one plug-in session,
/// stop re-engaging and hand over to stock charging until physical unplug.
pub const FAILSAFE_MAX_TRIPS: u8 = 2;
/// Derate ratio (%) applied to the pre-trip bus current after the 1st FAILSAFE recovery.
pub const FAILSAFE_RECOVER_DERATE_PCT: i64 = 80;

/// Pure helper computing the monotonically tightening session OVP cap after a FAILSAFE latch.
pub fn compute_failsafe_derate_cap(
    trip_ibus: i64,
    target_current: i64,
    derate_floor_ma: i64,
    cap_current: i64,
    prev_ovp_cap: Option<BusMa>,
) -> BusMa {
    let base = if trip_ibus > 0 {
        trip_ibus
    } else {
        target_current
    };
    let floor = derate_floor_ma.max(500);
    let mut next = (base * FAILSAFE_RECOVER_DERATE_PCT / 100).max(floor);
    if cap_current > 0 {
        next = next.min(cap_current);
    }
    if let Some(prev) = prev_ovp_cap {
        next = next.min(prev.0);
    }
    BusMa(next.max(300))
}

/// Pure helper to constrain `target_current` after a TIMER_RESET renegotiation so tick 1
/// never slams straight back to pre-pulse high current before the adapter stabilizes.
pub fn post_timer_reset_target(
    prev_target: BusMa,
    post_ibus: BusMa,
    discharging: bool,
    ramp_coarse_ma: i64,
    cap_current: BusMa,
    ceiling: BusMa,
) -> BusMa {
    let reclamp = if !discharging && post_ibus.0 > 0 {
        (post_ibus.0 + ramp_coarse_ma.max(500)).max(2000)
    } else {
        2000
    };
    let mut t = prev_target.0.min(reclamp);
    if cap_current.0 > 0 {
        t = t.min(cap_current.0);
    }
    if ceiling.0 > 0 {
        t = t.min(ceiling.0);
    }
    let floor = if cap_current.0 > 0 {
        500.min(cap_current.0)
    } else {
        500
    };
    BusMa(t.max(floor).max(0))
}

struct InstanceLock {
    dir: PathBuf,
    pid: u32,
}

impl InstanceLock {
    fn acquire(dir: PathBuf, mod_dir: &str) -> Option<Self> {
        let my_pid = std::process::id();
        if let Some(p) = dir.parent() {
            let _ = fs::create_dir_all(p);
        }
        let pid_file = dir.join("pid");
        if fs::create_dir(&dir).is_err() {
            let mut lp = String::new();
            for _ in 0..4 {
                if let Some(v) = read_trimmed(&pid_file) {
                    if !v.is_empty() {
                        lp = v;
                        break;
                    }
                }
                thread::sleep(Duration::from_millis(300));
            }
            if let Ok(other_pid) = lp.parse::<u32>() {
                if pid_alive(other_pid) {
                    let is_run = read_proc_argv(other_pid)
                        .and_then(|argv| classify_module_argv(mod_dir, &argv))
                        == Some("run");
                    if is_run {
                        log_line(&format!("ALREADY_RUNNING pid={}, exit", other_pid));
                        return None;
                    }
                    log_line(&format!(
                        "STALE_LOCK pid={} alive but not cvchg (pid reused) -> reclaim",
                        other_pid
                    ));
                } else {
                    log_line(&format!("STALE_LOCK pid={} dead -> reclaim", other_pid));
                }
            }
            let stale = PathBuf::from(format!("{}.stale.{}", dir.display(), my_pid));
            if fs::rename(&dir, &stale).is_ok() {
                let _ = fs::remove_dir_all(&stale);
            }
            if fs::create_dir(&dir).is_err() {
                log_line("LOCK_FAIL, exit");
                return None;
            }
        }
        let _ = fs::write(&pid_file, format!("{}\n", my_pid));
        thread::sleep(Duration::from_millis(300));
        if read_trimmed(&pid_file).as_deref() != Some(&my_pid.to_string()) {
            let winner = read_trimmed(&pid_file).unwrap_or_default();
            log_line(&format!("LOCK_LOST to pid={}, exit", winner));
            return None;
        }
        Some(Self { dir, pid: my_pid })
    }
}

impl Drop for InstanceLock {
    fn drop(&mut self) {
        let pid_file = self.dir.join("pid");
        if read_trimmed(&pid_file).as_deref() == Some(&self.pid.to_string()) {
            let _ = fs::remove_dir_all(&self.dir);
        }
    }
}

fn log_line(msg: &str) {
    println!("[{}] {}", format_hms(), msg);
}

pub(crate) struct Controller {
    env: SysEnv,
    cfg: Config,
    conf_meta: Option<(i64, i64, u64)>,
    log_csv: PathBuf,
    csv_file: Option<File>,
    policy: DevicePolicy,
    caps: PlatformCaps,
    thermal: ThermalState,
    gauge: GaugeTracker,
    pid: PidState,
    eff: EffThresholds,

    target_current: i64,
    last_written_ma: i64,
    last_win_voter: Option<VoteSource>,
    engaged: bool,
    active_proto: i64,
    full_term: FullTermTracker,
    dropped_to_5v: bool,
    ceiling: i64,
    proto_lost_hits: i64,
    saw_high_v: bool,
    done_full: bool,
    fetch_fail: i64,
    drop_count: i64,
    drop_limit_logged: bool,
    last_drop_ms: u64,
    drop_soc_ref: i64,
    drop_temp_ref: i64,
    drop_lo_since_ms: u64,
    gate_log_ms: u64,
    last_timer_reset_ms: u64,
    timer_reset_count: i64,
    peak_tracker: SustainedPeakTracker,
    throttle_hits: i64,
    renegotiate_until_ms: u64,
    vooc_temp_disabled: bool,
    cap_current: i64,
    cap_valid: bool,
    cap_logged: i64,
    cv_only: bool,
    cv_unlock_hits: i64,
    high_soc_ramp: bool,
    failsafe_hits: i64,
    failsafe_latched: bool,
    failsafe_since_ms: u64,
    failsafe_last_hit_ms: u64,
    failsafe_trip_count: u8,
    failsafe_trip_ibus: i64,
    session_ovp_cap_ma: Option<BusMa>,
    session_conservative_pps: bool,
    failsafe_breaker_logged: bool,
    preserve_chg_disable: bool,
    clean_unplug_exit: bool,
    zero_ibat_hits: i64,
    write_fail: bool,
    last_chgtype: i64,

    ufcs_boot: u8,
    vooc_boot: u8,
    pps_boot: u8,
    ufcs_last: u8,
    vooc_last: u8,
    pps_last: u8,
    bypass_buck_last: u8,
    fv_last: i64,
    gauge_last: i64,
    ladder_mv_last: i64,
    cell_series_cfg_last: u8,

    proto_safety_logged: bool,
    high_temp_hold: bool,
    high_temp_logged: bool,
    low_temp_hold: bool,
    low_temp_logged: bool,
    plc_hold: bool,
    plc_clear_hits: i64,
    plc_timeout_hits: i64,

    full_hook_on: bool,
    ladder_hook_on: bool,
    warm_hook_on: bool,
    pdo_hook_on: bool,
    shell_inject_on: bool,
    shell_inject_val_last: i64,
    ladder_dead: bool,
    ladder_fail_logged: bool,
    ladder_health_ms: u64,
    force_check_ms: u64,

    batt: BatteryLog,
    adapter_power: i64,
    cpa_power: i64,

    safety_shadow: KernelSafetyShadowTracker,
    last_thermal_line: String,
    last_state_line: String,
    cleanup_done: bool,
}

impl Controller {
    pub(crate) fn new(env: SysEnv) -> Self {
        let _ = fs::create_dir_all(&env.log_dir);
        let _ = fs::create_dir_all(env.mod_dir.join("logs"));
        let log_csv = env.log_dir.join(format!("cvchg-run-{}.csv", epoch_secs()));
        let conf_meta = file_meta_sig(&env.conf_path);
        let (mut cfg, policy) = load_config_and_policy(&env);
        let caps = PlatformCaps::probe(&env);
        if let Some(warn) = cfg.above_device_fv_warning(&policy) {
            log_line(&warn);
        }
        let mut proto_safety_logged = false;
        if !cfg.enforce_protocol_safety() {
            log_line("ALL_PROTOCOLS_DISABLED fail-closed -> PPS_ENABLE=1");
            proto_safety_logged = true;
        }
        let ladder_avail = is_ladder_available(&env, &cfg, false);
        let eff = compute_eff_thresholds_full(&cfg, 15, ladder_avail, policy.pps_no_ladder_clamp.0);
        let ufcs_last = cfg.ufcs_enable;
        let vooc_last = cfg.vooc_enable;
        let pps_last = cfg.pps_enable;
        let bypass_buck_last = cfg.bypass_force_buck;
        let fv_last = cfg.fv_target;
        let gauge_last = cfg.gauge_rate;
        let cell_series_cfg_last = cfg.cell_series;

        Self {
            env,
            cfg,
            conf_meta,
            log_csv,
            csv_file: None,
            policy,
            caps,
            thermal: ThermalState::default(),
            gauge: GaugeTracker::default(),
            pid: PidState::default(),
            eff,
            target_current: 0,
            last_written_ma: -1,
            last_win_voter: None,
            engaged: false,
            active_proto: 0,
            full_term: FullTermTracker::default(),
            dropped_to_5v: false,
            ceiling: 0,
            proto_lost_hits: 0,
            saw_high_v: false,
            done_full: false,
            fetch_fail: 0,
            drop_count: 0,
            drop_limit_logged: false,
            last_drop_ms: 0,
            drop_soc_ref: 0,
            drop_temp_ref: 0,
            drop_lo_since_ms: 0,
            gate_log_ms: 0,
            last_timer_reset_ms: 0,
            timer_reset_count: 0,
            peak_tracker: SustainedPeakTracker::default(),
            throttle_hits: 0,
            renegotiate_until_ms: 0,
            vooc_temp_disabled: false,
            cap_current: 0,
            cap_valid: false,
            cap_logged: 0,
            cv_only: false,
            cv_unlock_hits: 0,
            high_soc_ramp: false,
            failsafe_hits: 0,
            failsafe_latched: false,
            failsafe_since_ms: 0,
            failsafe_last_hit_ms: 0,
            failsafe_trip_count: 0,
            failsafe_trip_ibus: 0,
            session_ovp_cap_ma: None,
            session_conservative_pps: false,
            failsafe_breaker_logged: false,
            preserve_chg_disable: false,
            clean_unplug_exit: false,
            zero_ibat_hits: 0,
            write_fail: false,
            last_chgtype: 0,
            ufcs_boot: ufcs_last,
            vooc_boot: vooc_last,
            pps_boot: pps_last,
            ufcs_last,
            vooc_last,
            pps_last,
            bypass_buck_last,
            fv_last,
            gauge_last,
            ladder_mv_last: 0,
            cell_series_cfg_last,
            proto_safety_logged,
            high_temp_hold: false,
            high_temp_logged: false,
            low_temp_hold: false,
            low_temp_logged: false,
            plc_hold: false,
            plc_clear_hits: 0,
            plc_timeout_hits: 0,
            full_hook_on: false,
            ladder_hook_on: false,
            warm_hook_on: false,
            pdo_hook_on: false,
            shell_inject_on: false,
            shell_inject_val_last: 0,
            ladder_dead: false,
            ladder_fail_logged: false,
            ladder_health_ms: 0,
            force_check_ms: 0,
            batt: BatteryLog::default(),
            adapter_power: 0,
            cpa_power: 0,
            safety_shadow: KernelSafetyShadowTracker::default(),
            last_thermal_line: String::new(),
            last_state_line: String::new(),
            cleanup_done: false,
        }
    }

    fn temp_bounds(&self) -> TempBounds {
        let proto = if self.batt.charge_type == 8 || self.batt.charge_type == 15 {
            Some(self.batt.charge_type)
        } else {
            None
        };
        read_effective_temp_bounds(&self.env, &self.cfg, &self.policy, proto)
    }

    fn refresh_eff(&mut self) {
        let chgtype = if self.batt.charge_type == 8 || self.batt.charge_type == 15 {
            self.batt.charge_type
        } else {
            15
        };
        let ladder_avail = is_ladder_available(&self.env, &self.cfg, self.ladder_dead);
        self.eff = compute_eff_thresholds_full(
            &self.cfg,
            chgtype,
            ladder_avail,
            self.policy.pps_no_ladder_clamp.0,
        );
    }

    fn compress_old_csvs(&self) {
        let gzip_cmd = find_cmd("gzip");
        if let Ok(entries) = fs::read_dir(&self.env.log_dir) {
            for entry in entries.flatten() {
                let p = entry.path();
                if p == self.log_csv || !p.is_file() {
                    continue;
                }
                let name = p.file_name().and_then(|s| s.to_str()).unwrap_or("");
                if name.starts_with("cvchg-run-") && name.ends_with(".csv") {
                    let line_count = fs::read_to_string(&p)
                        .map(|s| s.lines().count())
                        .unwrap_or(0);
                    if line_count <= 2 {
                        let _ = fs::remove_file(&p);
                    } else {
                        let _ = Command::new(&gzip_cmd).arg("-9").arg(&p).status();
                    }
                }
            }
        }
    }

    fn open_csv_handle(&mut self) {
        self.csv_file = OpenOptions::new()
            .create(true)
            .append(true)
            .open(&self.log_csv)
            .ok();
    }

    fn csv_row(&mut self, note: &str) {
        let line = format!(
            "{},{},{},{},{},{},{},{},{}\n",
            epoch_secs_f64(),
            self.batt.ui_soc,
            self.batt.vbat_mv,
            self.batt.ibat_ma,
            self.batt.batt_temp,
            self.batt.wired_vbus_mv,
            self.batt.charge_type,
            self.target_current,
            note
        );
        if self.csv_file.is_none() {
            self.open_csv_handle();
        }
        if let Some(ref mut f) = self.csv_file {
            if f.write_all(line.as_bytes()).is_ok() {
                return;
            }
        }
        self.open_csv_handle();
        if let Some(ref mut f) = self.csv_file {
            let _ = f.write_all(line.as_bytes());
        }
    }

    fn write_thermal_file(&mut self) {
        let pred = if self.thermal.init {
            self.thermal.pred
        } else {
            self.batt.batt_temp
        };
        let line = format!(
            "{} {} {} {}",
            self.batt.batt_temp, pred, self.thermal.ith_cur, self.thermal.ceil
        );
        let path = self.env.thermal_file();
        if line == self.last_thermal_line && path.is_file() {
            return;
        }
        if write_atomic(&path, &format!("{}\n", line), 0o644, false).is_ok() {
            self.last_thermal_line = line;
        }
    }

    fn write_state_file(&mut self) {
        let phase = if self.failsafe_latched {
            "failsafe"
        } else if !self.engaged && self.failsafe_trip_count >= FAILSAFE_MAX_TRIPS {
            "failsafe_latched"
        } else if self.high_temp_hold {
            "high_temp"
        } else if self.low_temp_hold {
            "low_temp"
        } else if self.plc_hold {
            "bypass"
        } else if self.done_full {
            "done_full"
        } else if self.engaged {
            if self.cv_only {
                "cv_only"
            } else {
                "engaged"
            }
        } else if self.drop_count > 0 && self.drop_count >= self.cfg.max_reengage {
            "drop_latched"
        } else {
            "idle"
        };

        let (ceil_v, pred_v) = if self.engaged {
            let c = if self.ceiling > 0 {
                self.ceiling
            } else {
                self.thermal.ceil
            };
            let p = if self.thermal.init {
                self.thermal.pred
            } else {
                self.batt.batt_temp
            };
            (c, p)
        } else {
            (0, 0)
        };

        let csv_base = if self.log_csv.is_file() {
            self.log_csv
                .file_name()
                .and_then(|s| s.to_str())
                .unwrap_or("")
                .to_string()
        } else {
            String::new()
        };

        let proto_replug_mask = u8::from(self.cfg.ufcs_enable != self.ufcs_boot)
            | (u8::from(self.cfg.vooc_enable != self.vooc_boot) << 1)
            | (u8::from(self.cfg.pps_enable != self.pps_boot) << 2);

        let reported_target = if self.engaged { self.target_current } else { 0 };
        let sig = format!(
            "{}|{}|{}|{}|{}|{}|{}|{}|{}|{}",
            phase,
            u8::from(self.engaged),
            u8::from(self.cv_only),
            reported_target,
            ceil_v,
            pred_v,
            self.timer_reset_count,
            self.drop_count,
            proto_replug_mask,
            csv_base
        );
        let path = self.env.state_file();
        if sig == self.last_state_line && path.is_file() {
            return;
        }
        let body = format!(
            "PHASE={}\nENGAGED={}\nCV_ONLY={}\nTARGET_MA={}\nCEILING_MA={}\nTHERMAL_PRED={}\nTIMER_COUNT={}\nDROP_COUNT={}\nPROTO_REPLUG_MASK={}\nCSV_FILE={}\n",
            phase,
            u8::from(self.engaged),
            u8::from(self.cv_only),
            reported_target,
            ceil_v,
            pred_v,
            self.timer_reset_count,
            self.drop_count,
            proto_replug_mask,
            csv_base
        );
        if write_atomic(&path, &body, 0o644, false).is_ok() {
            self.last_state_line = sig;
        }
    }

    /// Only re-read and re-parse `cvchg.conf` when file metadata (mtime, nsec, size) changes.
    /// Hot-reloads `self.policy` and recomputes `self.eff` whenever `CELL_SERIES` changes.
    pub(crate) fn reload_conf_if_changed(&mut self) {
        let cur_meta = file_meta_sig(&self.env.conf_path);
        if cur_meta == self.conf_meta {
            return;
        }
        self.conf_meta = cur_meta;
        let (cfg, new_policy) = load_config_and_policy(&self.env);
        let series_changed = cfg.cell_series != self.cell_series_cfg_last
            || new_policy.cell_series != self.policy.cell_series;
        self.cfg = cfg;
        if series_changed {
            self.cell_series_cfg_last = self.cfg.cell_series;
            self.policy = new_policy;
            self.peak_tracker.reset();
            if self.batt.vbat_mv > 0 {
                let v_high = self.v_high_ok();
                self.gauge.resync_baseline_sample(
                    CellMv(self.batt.vbat_mv),
                    CellMa(self.batt.ibat_ma),
                    self.policy.cell_series,
                    v_high,
                    now_ms(),
                );
            }
            log_line(&format!(
                "CELL_SERIES hot-reloaded cfg={} -> {} (source={})",
                self.cfg.cell_series,
                self.policy.cell_series.as_str(),
                self.policy.cell_series_source
            ));
        }
        if let Some(warn) = self.cfg.above_device_fv_warning(&self.policy) {
            log_line(&warn);
        }
        if !self.cfg.enforce_protocol_safety() {
            if !self.proto_safety_logged {
                log_line("ALL_PROTOCOLS_DISABLED fail-closed -> PPS_ENABLE=1");
                self.proto_safety_logged = true;
            }
        } else {
            self.proto_safety_logged = false;
        }
        self.refresh_eff();
    }

    fn check_nodes(&mut self) -> bool {
        self.caps = PlatformCaps::probe(&self.env);
        if let Err(reason) = self.caps.check_support(&self.env.vot_dir) {
            log_line(&format!("NODE_CHECK unsupported: {}", reason));
            return false;
        }
        let mut ok = true;
        let check_pair = |v: &str, ok_ref: &mut bool| {
            let fa = self.env.vot_dir.join(v).join("force_active");
            let fv = self.env.vot_dir.join(v).join("force_val");
            if !fa.exists() {
                log_line(&format!("NODE_MISSING {}/force_active", v));
                *ok_ref = false;
            }
            if !fv.exists() {
                log_line(&format!("NODE_MISSING {}/force_val", v));
                *ok_ref = false;
            }
        };
        for &v in &["FV_MAX", "COOL_DOWN", "CHG_DISABLE"] {
            check_pair(v, &mut ok);
        }
        let mut proto_rw_ok = false;
        for &v in &["UFCS_CURR", "PPS_CURR"] {
            if self.env.vot_dir.join(v).is_dir() {
                let mut pair_ok = true;
                check_pair(v, &mut pair_ok);
                if pair_ok {
                    proto_rw_ok = true;
                } else {
                    ok = false;
                }
            }
        }
        if !proto_rw_ok {
            log_line("NODE_MISSING UFCS_CURR|PPS_CURR force_active/force_val");
            ok = false;
        }
        ok
    }

    fn fetch(&mut self) -> bool {
        let b = match read_battery_log(&self.env) {
            Some(b) => b,
            None => return false,
        };
        if !is_valid_cell_vbat_mv(b.vbat_mv) {
            log_line(&format!(
                "ABNORMAL_VBAT vbat_mv={} (expected single-cell 2500..5200mV)",
                b.vbat_mv
            ));
            return false;
        }
        if !(-200..=800).contains(&b.batt_temp)
            || !(0..=100).contains(&b.ui_soc)
            || (b.wired_online != 0 && b.wired_online != 1)
        {
            return false;
        }
        self.batt = b;
        self.adapter_power = read_num_val(&self.env.adp_file);
        self.cpa_power = read_num_val(&self.env.cpa_file);
        true
    }

    fn update_cap(&mut self) -> bool {
        let aimax = if self.batt.charge_type == 15 {
            read_adapter_imax(&self.env)
        } else {
            0
        };
        match cap_for_proto_with_imax(
            self.batt.charge_type,
            self.adapter_power,
            self.cpa_power,
            self.cfg.cap_max,
            self.cfg.pps_cap_max,
            aimax,
        ) {
            Some(pc) => {
                self.cap_current = pc.cap_ma;
                if self.cap_current != self.cap_logged {
                    log_line(&format!(
                        "CAP proto={} power={} mW -> {} mA (cap_max={} pps_cap={})",
                        self.batt.charge_type,
                        pc.power_mw,
                        self.cap_current,
                        self.cfg.cap_max,
                        self.cfg.pps_cap_max
                    ));
                    self.cap_logged = self.cap_current;
                }
                self.cap_valid = true;
                true
            }
            None => {
                self.cap_current = 0;
                self.cap_valid = false;
                false
            }
        }
    }

    fn v_high_ok(&self) -> bool {
        self.batt.wired_vbus_mv > high_v_mv(self.batt.charge_type)
    }

    fn ibat_ibus(&self) -> BusMa {
        self.policy
            .cell_series
            .cell_to_bus(CellMa(self.batt.ibat_ma), self.v_high_ok())
    }

    fn effective_cap_ma(&self) -> i64 {
        match self.session_ovp_cap_ma {
            Some(ovp) if self.cap_current > 0 => self.cap_current.min(ovp.0),
            Some(ovp) => ovp.0,
            None => self.cap_current,
        }
    }

    fn record_failsafe_latch(&mut self) -> BusMa {
        self.failsafe_latched = true;
        self.failsafe_trip_count = self.failsafe_trip_count.saturating_add(1);
        let next_cap = compute_failsafe_derate_cap(
            self.failsafe_trip_ibus,
            self.target_current,
            self.cfg.derate_floor_ma,
            self.cap_current,
            self.session_ovp_cap_ma,
        );
        self.session_ovp_cap_ma = Some(next_cap);
        self.session_conservative_pps = true;
        next_cap
    }

    fn apply_protocol_switches(&self) {
        let _ = sync_protocol_disables(
            &self.env,
            self.cfg.ufcs_enable,
            self.cfg.vooc_enable,
            self.cfg.pps_enable,
        );
        let _ = sync_plc_force_buck(&self.env, self.cfg.bypass_force_buck == 1);
    }

    fn restore_vooc_temp_disable(&mut self) {
        if self.vooc_temp_disabled {
            self.vooc_temp_disabled = false;
            if !self.high_temp_hold {
                self.apply_protocol_switches();
            } else {
                let _ = set_disable_node(&self.env, "VOOC_DISABLE", 0);
            }
        }
    }

    fn apply_forces(&mut self) {
        let vot = &self.env.vot_dir;
        if !vset(&self.env, &vot.join("COOL_DOWN/force_val"), "0") {
            self.write_fail = true;
        }
        if !vset(&self.env, &vot.join("COOL_DOWN/force_active"), "1") {
            self.write_fail = true;
        }
        if !vset(
            &self.env,
            &vot.join("FV_MAX/force_val"),
            &self.cfg.fv_target.to_string(),
        ) {
            self.write_fail = true;
        }
        if !vset(&self.env, &vot.join("FV_MAX/force_active"), "1") {
            self.write_fail = true;
        }
        if self.caps.has_gauge_update {
            if !vset(
                &self.env,
                &vot.join("GAUGE_UPDATE/force_val"),
                &self.cfg.gauge_rate.to_string(),
            ) {
                self.write_fail = true;
            }
            if !vset(&self.env, &vot.join("GAUGE_UPDATE/force_active"), "1") {
                self.write_fail = true;
            }
        }
        self.apply_protocol_switches();
    }

    fn ladder_health(&mut self) {
        let p = self.env.cvchg_param_dir.join("puc_stat");
        let raw = match read_trimmed(&p) {
            Some(s) => s,
            None => return,
        };
        let parts: Vec<&str> = raw.split_whitespace().collect();
        if parts.len() < 4 {
            return;
        }
        let kp = parts[2];
        let poison = parts[3];
        if kp == "1" && poison == "0" {
            self.ladder_dead = false;
            return;
        }
        if !self.ladder_hook_on {
            return;
        }
        if kp == "0" {
            log_line(&format!(
                "LADDER_HOOK_DEAD kprobe_ok=0 puc_stat=[{}] -> off",
                raw
            ));
            self.csv_row("LADDER_NOHOOK");
            let _ = cv_set(&self.env, "ladder_hook", "0");
            self.ladder_hook_on = false;
            self.ladder_dead = true;
        } else if poison == "1" {
            log_line(&format!(
                "LADDER_HOOK_DEAD poisoned=1 puc_stat=[{}] -> off",
                raw
            ));
            self.csv_row("LADDER_DEAD");
            let _ = cv_set(&self.env, "ladder_hook", "0");
            self.ladder_hook_on = false;
            self.ladder_dead = true;
        }
    }

    fn sync_kernel_hooks(&mut self) {
        let tb = self.temp_bounds();
        let allow = self.engaged
            && !self.high_temp_hold
            && !self.low_temp_hold
            && !self.plc_hold
            && !self.failsafe_latched
            && self.batt.batt_temp >= LOW_TEMP_HOLD_01C
            && self.batt.batt_temp < tb.full_hook_max.0
            && self.caps.supports_proto(self.batt.charge_type);

        let warm_allow = self.batt.wired_online == 1
            && !self.high_temp_hold
            && !self.low_temp_hold
            && !self.plc_hold
            && !self.failsafe_latched
            && !self.done_full
            && self.batt.charge_type != 14
            && self.batt.batt_temp >= LOW_TEMP_HOLD_01C
            && self.batt.batt_temp < tb.engage_max.0
            && self.batt.batt_temp < tb.full_hook_max.0;

        // full_hook
        let fh_path = self.env.cvchg_param_dir.join("full_hook");
        if fh_path.exists() {
            let cur_fh = parse_kernel_bool(&read_trimmed(&fh_path).unwrap_or_default());
            if allow && self.cfg.full_hook_enable == 1 {
                if (!self.full_hook_on || !cur_fh) && cv_set(&self.env, "full_hook", "1") {
                    self.full_hook_on = true;
                    log_line(&format!(
                        "FULL_HOOK on type={} max_temp={} (kernel full-vote suppressed)",
                        self.batt.charge_type, tb.full_hook_max.0
                    ));
                }
            } else if self.full_hook_on || cur_fh {
                let _ = cv_set(&self.env, "full_hook", "0");
                self.full_hook_on = false;
                log_line(&format!(
                    "FULL_HOOK off engaged={} temp={} type={} fs={} cfg={}",
                    u8::from(self.engaged),
                    self.batt.batt_temp,
                    self.batt.charge_type,
                    u8::from(self.failsafe_latched),
                    self.cfg.full_hook_enable
                ));
            }
        } else {
            self.full_hook_on = false;
        }

        // ladder_hook & ladder_vbat (policy-driven gate, zero >=4500mV hardcoding)
        let lh_path = self.env.cvchg_param_dir.join("ladder_hook");
        if lh_path.exists() {
            let cur_lh = parse_kernel_bool(&read_trimmed(&lh_path).unwrap_or_default());
            let ladder_avail = is_ladder_available(&self.env, &self.cfg, self.ladder_dead);
            let want_ladder = allow
                && ladder_avail
                && need_ladder_hook(self.eff.setpoint_mv(), &self.policy, self.batt.charge_type);
            if want_ladder {
                let lmv = self.eff.ladder_mv;
                if lmv != self.ladder_mv_last
                    && cv_set(&self.env, "ladder_vbat", &lmv.to_string())
                {
                    self.ladder_mv_last = lmv;
                    if self.ladder_hook_on {
                        log_line(&format!("LADDER_MV={} hot-applied", lmv));
                    }
                }
                if !self.ladder_hook_on || !cur_lh {
                    if cv_set(&self.env, "ladder_vbat", &lmv.to_string())
                        && cv_set(&self.env, "ladder_hook", "1")
                    {
                        self.ladder_mv_last = lmv;
                        self.ladder_hook_on = true;
                        self.ladder_fail_logged = false;
                        log_line(&format!(
                            "LADDER_HOOK on type={} last_level={} setpoint={} clamp={}",
                            self.batt.charge_type,
                            lmv,
                            self.eff.setpoint,
                            self.policy
                                .no_ladder_clamp_for_proto(self.batt.charge_type)
                                .0
                        ));
                        self.ladder_health();
                    } else if !self.ladder_fail_logged {
                        self.ladder_fail_logged = true;
                        log_line(&format!(
                            "LADDER_HOOK on FAILED type={}",
                            self.batt.charge_type
                        ));
                    }
                }
            } else if self.ladder_hook_on || cur_lh {
                let _ = cv_set(&self.env, "ladder_hook", "0");
                self.ladder_hook_on = false;
                log_line(&format!(
                    "LADDER_HOOK off engaged={} temp={} type={} fs={} cfg={} sp={} dead={}",
                    u8::from(self.engaged),
                    self.batt.batt_temp,
                    self.batt.charge_type,
                    u8::from(self.failsafe_latched),
                    self.cfg.ladder_hook_enable,
                    self.eff.setpoint,
                    u8::from(self.ladder_dead)
                ));
            }
        } else {
            self.ladder_hook_on = false;
        }

        // warm_hook
        let wh_path = self.env.cvchg_param_dir.join("warm_hook");
        if wh_path.exists() {
            let cur_wh = parse_kernel_bool(&read_trimmed(&wh_path).unwrap_or_default());
            if warm_allow {
                if (!self.warm_hook_on || !cur_wh) && cv_set(&self.env, "warm_hook", "1") {
                    self.warm_hook_on = true;
                    log_line(&format!(
                        "WARM_HOOK on type={} temp={} target={}",
                        self.batt.charge_type, self.batt.batt_temp, tb.engage_max.0
                    ));
                }
            } else if self.warm_hook_on || cur_wh {
                let _ = cv_set(&self.env, "warm_hook", "0");
                self.warm_hook_on = false;
                log_line(&format!(
                    "WARM_HOOK off online={} temp={} type={} fs={} full={}",
                    self.batt.wired_online,
                    self.batt.batt_temp,
                    self.batt.charge_type,
                    u8::from(self.failsafe_latched),
                    u8::from(self.done_full)
                ));
            }
        } else {
            self.warm_hook_on = false;
        }

        // pdo_hook (UFCS only)
        let ph_path = self.env.cvchg_param_dir.join("pdo_hook");
        if ph_path.exists() {
            let cur_ph = parse_kernel_bool(&read_trimmed(&ph_path).unwrap_or_default());
            if allow && self.batt.charge_type == 15 {
                if (!self.pdo_hook_on || !cur_ph) && cv_set(&self.env, "pdo_hook", "1") {
                    self.pdo_hook_on = true;
                    log_line(&format!(
                        "PDO_HOOK on type={} (ADSP ufcs_power_ready timeout auto-recovery)",
                        self.batt.charge_type
                    ));
                }
            } else if self.pdo_hook_on || cur_ph {
                let _ = cv_set(&self.env, "pdo_hook", "0");
                self.pdo_hook_on = false;
                log_line(&format!(
                    "PDO_HOOK off engaged={} temp={} type={} fs={}",
                    u8::from(self.engaged),
                    self.batt.batt_temp,
                    self.batt.charge_type,
                    u8::from(self.failsafe_latched)
                ));
            }
        } else {
            self.pdo_hook_on = false;
        }

        // shell_back injection
        if warm_allow && self.cfg.shell_temp_inject == 1 && self.caps.has_shell_back_tz {
            if !self.shell_inject_on
                || self.cfg.shell_temp_inject_val != self.shell_inject_val_last
                || !shell_temp_inject_active(&self.env)
            {
                if let Some(tz) = shell_temp_inject_set(&self.env, self.cfg.shell_temp_inject_val)
                {
                    self.shell_inject_on = true;
                    self.shell_inject_val_last = self.cfg.shell_temp_inject_val;
                    log_line(&format!(
                        "SHELL_INJECT on val={} tz={} (shell_back emul_temp)",
                        self.cfg.shell_temp_inject_val,
                        tz.display()
                    ));
                }
            }
        } else if self.shell_inject_on || self.env.shell_inject_file().is_file() {
            shell_temp_inject_clear(&self.env);
            self.shell_inject_on = false;
            self.shell_inject_val_last = 0;
            log_line(&format!(
                "SHELL_INJECT off cfg={} online={} temp={} type={} fs={} full={}",
                self.cfg.shell_temp_inject,
                self.batt.wired_online,
                self.batt.batt_temp,
                self.batt.charge_type,
                u8::from(self.failsafe_latched),
                u8::from(self.done_full)
            ));
        }
    }

    fn release_forces(&mut self, mode: &str, clear_proto_disables: bool) {
        clear_kernel_hooks(&self.env);
        shell_temp_inject_clear(&self.env);
        self.full_hook_on = false;
        self.ladder_hook_on = false;
        self.warm_hook_on = false;
        self.pdo_hook_on = false;
        self.shell_inject_on = false;
        self.shell_inject_val_last = 0;
        self.force_check_ms = 0;
        self.ladder_mv_last = 0;
        self.ladder_fail_logged = false;

        log_line(&format!(
            "RELEASE_ALL forces (mode={} proto_dis={})",
            mode,
            if clear_proto_disables { "clear" } else { "keep" }
        ));
        let keep_chg = mode == "keep_chg_disable";
        if clear_proto_disables {
            clear_all_forces(&self.env, keep_chg);
        } else {
            clear_control_forces(&self.env, keep_chg);
        }
        let _ = fs::remove_file(self.env.thermal_file());
        self.last_thermal_line.clear();

        self.engaged = false;
        self.cv_only = false;
        self.cv_unlock_hits = 0;
        self.high_soc_ramp = false;
        self.full_term.reset();
        self.drop_lo_since_ms = 0;
        self.pid.reset_for_proto_switch(0);
        self.failsafe_hits = 0;
        self.failsafe_since_ms = 0;
        self.failsafe_last_hit_ms = 0;
        self.failsafe_trip_ibus = 0;
        if mode != "keep_chg_disable" {
            self.failsafe_latched = false;
        }
        self.zero_ibat_hits = 0;
        self.write_fail = false;
        self.gauge.reset();
        self.last_chgtype = 0;
        self.active_proto = 0;
        self.drop_limit_logged = false;
        self.saw_high_v = false;
        self.peak_tracker.reset();
        self.throttle_hits = 0;
        self.renegotiate_until_ms = 0;
        self.last_written_ma = -1;
        self.last_win_voter = None;
        self.safety_shadow.reset();
        self.thermal.hist.clear();
        self.thermal.hist_last_ms = 0;
        self.thermal.pred = 0;

        if mode == "keep_thermal" {
            self.dropped_to_5v = true;
        } else {
            self.thermal.clear_all();
            self.dropped_to_5v = false;
            self.target_current = 0;
            self.ceiling = 0;
        }
    }

    fn release_all(&mut self, mode: &str) {
        self.release_forces(mode, true);
    }

    fn release_and_sync_proto(&mut self, mode: &str) {
        if self.high_temp_hold {
            self.release_forces(mode, true);
        } else {
            self.release_forces(mode, false);
            self.apply_protocol_switches();
        }
    }

    fn write_current(&mut self, mut val_ma: i64, force_wr: bool) -> bool {
        if val_ma < 0 {
            val_ma = 0;
        }
        let eff_cap = self.effective_cap_ma();
        if eff_cap > 0 && val_ma > eff_cap {
            val_ma = eff_cap;
        }
        // UFCS hardware/ADSP steps in 50mA increments: quantize & deduplicate to avoid ADSP race.
        if self.batt.charge_type == 15 && val_ma > 0 {
            let mut min_u = if self.cv_only { 300 } else { 500 };
            if eff_cap > 0 && min_u > eff_cap {
                min_u = eff_cap;
            }
            val_ma = (val_ma / 50) * 50;
            if val_ma < min_u {
                val_ma = min_u;
            }
            if !force_wr && val_ma == self.last_written_ma {
                if self.env.dry_run {
                    return true;
                }
                if read_trimmed(&self.env.vot_dir.join("UFCS_CURR/force_active")).as_deref()
                    == Some("1")
                {
                    return true;
                }
            }
        }
        let val = val_ma / self.cfg.votable_div.max(1);
        let val_s = val.to_string();
        let node = match self.batt.charge_type {
            8 => "PPS_CURR",
            15 => "UFCS_CURR",
            other => {
                log_line(&format!("WRITE unsupported chgtype={}", other));
                return false;
            }
        };
        let ok = vset(
            &self.env,
            &self.env.vot_dir.join(node).join("force_val"),
            &val_s,
        ) && vset(
            &self.env,
            &self.env.vot_dir.join(node).join("force_active"),
            "1",
        );
        if !ok {
            log_line(&format!(
                "WRITE_FAIL chgtype={} val={}",
                self.batt.charge_type, val
            ));
            self.write_fail = true;
            return false;
        }
        self.last_written_ma = val_ma;
        true
    }

    fn note_win_voter(&mut self, win_voter: VoteSource, target: BusMa, wrote: bool) {
        if self.last_win_voter != Some(win_voter) {
            self.last_win_voter = Some(win_voter);
            if wrote {
                log_line(&format!(
                    "ARBITER win={} target={}mA cap={} ceiling={}",
                    win_voter.as_str(),
                    target.0,
                    self.cap_current,
                    self.ceiling
                ));
            }
        }
    }

    fn rearm_active_forces(&mut self, now_t: u64) {
        if self.env.dry_run
            || !self.engaged
            || self.failsafe_latched
            || self.high_temp_hold
            || self.low_temp_hold
        {
            return;
        }
        if self.force_check_ms != 0 && now_t.saturating_sub(self.force_check_ms) < 5000 {
            return;
        }
        self.force_check_ms = now_t;
        let cnode = match self.batt.charge_type {
            8 => "PPS_CURR",
            15 => "UFCS_CURR",
            _ => return,
        };
        let fa_c = read_trimmed(&self.env.vot_dir.join(cnode).join("force_active"))
            .unwrap_or_default();
        let fa_cd = read_trimmed(&self.env.vot_dir.join("COOL_DOWN/force_active"))
            .unwrap_or_default();
        let fa_fv =
            read_trimmed(&self.env.vot_dir.join("FV_MAX/force_active")).unwrap_or_default();
        if fa_c != "1" || fa_cd != "1" || fa_fv != "1" {
            log_line(&format!(
                "FORCE_REARM {}={} COOL_DOWN={} FV_MAX={} -> re-apply target={}",
                cnode,
                if fa_c.is_empty() { "?" } else { &fa_c },
                if fa_cd.is_empty() { "?" } else { &fa_cd },
                if fa_fv.is_empty() { "?" } else { &fa_fv },
                self.target_current
            ));
            self.apply_forces();
            self.last_written_ma = -1;
            let _ = self.write_current(self.target_current, true);
        }
    }

    fn set_cv_only(&mut self) {
        if self.cv_only {
            if self.batt.ui_soc < self.cfg.soc_cv_only
                && self.batt.vbat_mv < self.eff.setpoint - 30
            {
                self.cv_unlock_hits += 1;
                if self.cv_unlock_hits >= 10 {
                    self.cv_only = false;
                    self.cv_unlock_hits = 0;
                    log_line(&format!(
                        "CV_UNLATCH soc={} < {} vbat={} < {} -> resume raise",
                        self.batt.ui_soc,
                        self.cfg.soc_cv_only,
                        self.batt.vbat_mv,
                        self.eff.setpoint - 30
                    ));
                }
            } else {
                self.cv_unlock_hits = 0;
            }
            return;
        }
        if self.batt.vbat_mv >= self.eff.vbat_cv_only {
            self.high_soc_ramp = false;
        } else if self.batt.ui_soc >= self.cfg.soc_cv_only {
            if !self.engaged && self.batt.vbat_mv < self.eff.stop {
                if !self.high_soc_ramp {
                    self.high_soc_ramp = true;
                    log_line(&format!(
                        "HIGH_SOC_GENTLE_RAMP soc={} vbat={} < stop={} -> defer CV_ONLY until stop zone",
                        self.batt.ui_soc, self.batt.vbat_mv, self.eff.stop
                    ));
                }
                return;
            }
            if self.high_soc_ramp {
                if self.batt.vbat_mv < self.eff.stop {
                    return;
                }
                self.high_soc_ramp = false;
            }
        } else {
            self.high_soc_ramp = false;
            return;
        }
        {
            self.cv_only = true;
            if !self.pid.soft_cap_locked && self.batt.ui_soc >= self.cfg.soc_cv_only {
                self.pid.soft_cap_ma = None;
                self.pid.soft_cap_stable_hits = 0;
            }
            if self.engaged {
                let ibat_ibus = self.ibat_ibus().0;
                let pre_warn = self.eff.warn
                    - if self.pid.high_r_mode {
                        PPS_PRE_WARN_HIGH_R_MARGIN_MV
                    } else {
                        PPS_PRE_WARN_MARGIN_MV
                    };
                let allow_ibat_clamp = self.batt.vbat_mv >= self.eff.warn
                    || (!self.batt.led_on && self.batt.vbat_mv >= pre_warn);
                if allow_ibat_clamp
                    && !self.batt.discharging
                    && ibat_ibus > 0
                    && self.target_current > ibat_ibus
                {
                    self.target_current = ibat_ibus;
                }
                let eff_cap = self.effective_cap_ma();
                if eff_cap > 0 && self.target_current > eff_cap {
                    self.target_current = eff_cap;
                }
                if self.target_current < 300 && self.batt.vbat_mv < self.eff.setpoint {
                    self.target_current = 300;
                }
                let _ = self.write_current(self.target_current, false);
                log_line(&format!(
                    "CV_ONLY soc={} vbat={} target={} (no raise)",
                    self.batt.ui_soc, self.batt.vbat_mv, self.target_current
                ));
            } else {
                log_line(&format!(
                    "CV_ONLY soc={} vbat={} (no raise; initial target follows)",
                    self.batt.ui_soc, self.batt.vbat_mv
                ));
            }
            self.csv_row("CV_ONLY");
        }
    }

    fn run_thermal_step(&mut self, now_t: u64) -> i64 {
        let v_high = self.v_high_ok();
        let ibat_ibus = self
            .policy
            .cell_series
            .cell_to_bus(CellMa(self.batt.ibat_ma), v_high);
        let bypass_anti_windup =
            self.batt.led_on && self.last_win_voter == Some(VoteSource::Thermal);
        let eff_cap = self.effective_cap_ma();
        let ceil = self.thermal.step_typed(
            Temp01C(self.batt.batt_temp),
            BusMa(eff_cap),
            BusMa(self.cfg.derate_floor_ma),
            Temp01C(self.cfg.thermal_target),
            now_t,
            self.cv_only,
            self.batt.discharging,
            v_high,
            ibat_ibus,
            bypass_anti_windup,
        );
        self.write_thermal_file();
        ceil.0
    }

    fn set_initial_target(&mut self, now_t: u64) {
        let ceiling_init = self.run_thermal_step(now_t);
        self.ceiling = ceiling_init;
        // Unified `v_high_ok()` (`>`), eliminating `>=` divergence.
        let high_bus = self.v_high_ok();
        let ibat_ibus = self
            .policy
            .cell_series
            .cell_to_bus(CellMa(self.batt.ibat_ma), high_bus)
            .0;
        if high_bus && !self.batt.discharging && ibat_ibus > 0 {
            self.target_current = ibat_ibus;
        } else {
            self.target_current = 0;
        }
        if !self.cv_only {
            if self.high_soc_ramp {
                if self.target_current < 1200 {
                    self.target_current = 1200;
                }
            } else if self.batt.charge_type == 8 {
                // Relative PPS high-voltage initial gate: `eff.setpoint - 250` (4300mV on OP13, 4210mV on OP12).
                if self.batt.vbat_mv >= self.eff.setpoint - 250 || self.batt.ui_soc >= 75 {
                    let pps_init = (ibat_ibus + 500).clamp(1200, 2000);
                    if self.target_current < pps_init {
                        self.target_current = pps_init;
                    }
                } else if self.target_current < 1500 {
                    self.target_current = 1500;
                }
            } else if self.target_current < 2000 {
                self.target_current = 2000;
            }
        } else if self.target_current < 300 && self.batt.vbat_mv < self.eff.setpoint {
            self.target_current = 300;
        }
        if let Some(ks) = read_kernel_safety(&self.env, self.batt.charge_type).vote {
            self.target_current = self.target_current.min(ks.limit.0.max(0));
        }
        let eff_cap = self.effective_cap_ma();
        self.target_current = self
            .target_current
            .min(eff_cap)
            .min(ceiling_init)
            .max(0);
    }

    /// Handle direct protocol transition (`8 <-> 15` or exiting to another protocol):
    /// clears old `*_CURR`, resets protocol-scoped PID/gauge/peak/soft-ratchet state, and
    /// re-initializes `target_current` cleanly for the new protocol if engaged.
    pub(crate) fn handle_proto_switch(&mut self, now: u64) -> bool {
        let prev = self.last_chgtype;
        let next = self.batt.charge_type;
        if prev == 8 {
            if !vset(
                &self.env,
                &self.env.vot_dir.join("PPS_CURR/force_active"),
                "0",
            ) || !vset(&self.env, &self.env.vot_dir.join("PPS_CURR/force_val"), "0")
            {
                self.write_fail = true;
            }
        } else if prev == 15
            && (!vset(
                &self.env,
                &self.env.vot_dir.join("UFCS_CURR/force_active"),
                "0",
            ) || !vset(
                &self.env,
                &self.env.vot_dir.join("UFCS_CURR/force_val"),
                "0",
            ))
        {
            self.write_fail = true;
        }
        log_line(&format!(
            "PROTO_SWITCH {} -> {}; old CURR cleared & protocol state reset",
            prev, next
        ));
        self.last_chgtype = next;
        self.drop_lo_since_ms = 0;
        self.high_soc_ramp = false;
        self.session_ovp_cap_ma = None;
        self.session_conservative_pps = false;
        self.last_written_ma = -1;
        self.last_win_voter = None;
        self.pid.reset_for_proto_switch(now);
        self.gauge.slow_mode = false;
        self.peak_tracker.reset();
        self.throttle_hits = 0;
        self.full_term.reset();
        self.safety_shadow.reset();

        if self.engaged {
            self.active_proto = next;
            if self.caps.supports_proto(next) && self.cap_valid {
                self.refresh_eff();
                self.set_initial_target(now);
                return self.write_current(self.target_current, false);
            }
        }
        true
    }

    fn timer_reset(&mut self, reason: &str) -> bool {
        log_line(&format!(
            "TIMER_RESET #{} start reason={} type={} soc={} temp={} vbat={} ibat={} peak_ibus={} tgt={} vbus={}",
            self.timer_reset_count + 1,
            reason,
            self.batt.charge_type,
            self.batt.ui_soc,
            self.batt.batt_temp,
            self.batt.vbat_mv,
            self.batt.ibat_ma,
            self.peak_tracker.peak_ibus.0,
            self.target_current,
            self.batt.wired_vbus_mv
        ));
        self.csv_row("TIMER_START");

        // Disable pdo_hook prior to intentional MMI disconnect pulse; sync_kernel_hooks() re-enables it afterward.
        if self.pdo_hook_on || self.env.cvchg_param_dir.join("pdo_hook").exists() {
            let _ = cv_set(&self.env, "pdo_hook", "0");
            self.pdo_hook_on = false;
        }

        let _ = vset(
            &self.env,
            &self.env.vot_dir.join("UFCS_CURR/force_active"),
            "0",
        );
        let _ = vset(
            &self.env,
            &self.env.vot_dir.join("UFCS_CURR/force_val"),
            "0",
        );
        self.last_written_ma = -1;

        if self.cfg.vooc_enable == 1 {
            let caps = PlatformCaps::probe_votables(&self.env);
            if caps.disable_mode_for("VOOC_DISABLE") == ProtoDisableMode::StockOnlySkip {
                log_line("TIMER_RESET WARN VOOC_DISABLE missing (StockOnlySkip, continuing reset)");
            } else {
                self.vooc_temp_disabled = true;
                if set_disable_node(&self.env, "VOOC_DISABLE", 1) {
                    log_line("TIMER_RESET temp VOOC_DISABLE=1 (guard against SVOOC takeover)");
                } else {
                    log_line(
                        "TIMER_RESET temp VOOC_DISABLE=1 partial/failed (will restore on exit)",
                    );
                }
            }
        }

        if !vset(&self.env, &self.env.mmi_file, "0") {
            log_line("TIMER_RESET write0 failed");
            self.last_timer_reset_ms = now_ms();
            let _ = mmi_restore(&self.env);
            self.restore_vooc_temp_disable();
            self.thermal
                .reset_window(self.batt.batt_temp, self.last_timer_reset_ms);
            return false;
        }

        let pulse_ms = self.cfg.timer_reset_pulse_ms.clamp(1000, 5000) as u64;
        if !self.env.dry_run {
            sleep_interruptible(pulse_ms);
        }

        if !mmi_restore(&self.env) {
            log_line("TIMER_RESET write1 failed -> retry");
            if !mmi_restore(&self.env) {
                log_line("TIMER_RESET write1 retry failed -> write_fail");
                self.restore_vooc_temp_disable();
                self.write_fail = true;
                return false;
            }
        }

        self.timer_reset_count += 1;
        self.last_timer_reset_ms = now_ms();
        self.saw_high_v = false;
        self.renegotiate_until_ms = self.last_timer_reset_ms.saturating_add(15_000);
        let mut poll = 0;
        let mut renego_ok = false;

        if !self.env.dry_run {
            while poll < 12 && !STOP_REQUESTED.load(Ordering::Relaxed) {
                sleep_interruptible(1000);
                poll += 1;
                if self.fetch() {
                    if self.batt.wired_online == 0 {
                        self.renegotiate_until_ms = 0;
                        break;
                    }
                    if self.batt.charge_type == 14 {
                        self.renegotiate_until_ms = 0;
                        break;
                    }
                    if self.caps.supports_proto(self.batt.charge_type) && self.v_high_ok() {
                        renego_ok = true;
                        self.saw_high_v = true;
                        self.renegotiate_until_ms = 0;
                        break;
                    }
                }
            }
        } else {
            renego_ok = true;
            self.renegotiate_until_ms = 0;
        }

        self.restore_vooc_temp_disable();

        let now_end = now_ms();
        if !renego_ok && self.batt.wired_online == 1 && self.batt.charge_type != 14 {
            self.renegotiate_until_ms = now_end.saturating_add(8000);
        } else {
            self.renegotiate_until_ms = 0;
        }
        self.last_timer_reset_ms = now_end;
        self.peak_tracker.reset();
        self.throttle_hits = 0;
        self.thermal.reset_window(self.batt.batt_temp, now_end);
        let v_high = self.v_high_ok();
        let post_ibus = self
            .policy
            .cell_series
            .cell_to_bus(CellMa(self.batt.ibat_ma), v_high);
        self.gauge.resync_baseline_sample(
            CellMv(self.batt.vbat_mv),
            CellMa(self.batt.ibat_ma),
            self.policy.cell_series,
            v_high,
            now_end,
        );
        self.pid
            .reset_after_timer_reset(&self.eff, self.batt.vbat_mv, now_end);
        let eff_cap = self.effective_cap_ma();
        self.target_current = post_timer_reset_target(
            BusMa(self.target_current),
            post_ibus,
            self.batt.discharging,
            self.cfg.ramp_coarse_ma,
            BusMa(eff_cap),
            BusMa(self.ceiling),
        )
        .0;

        let ramp_tag = if renego_ok && self.batt.wired_vbus_mv < 8000 {
            " (ramping)"
        } else {
            ""
        };
        log_line(&format!(
            "TIMER_RESET done pulse={:.3}s poll={}s renego={} count={} vbus={} ibat={} post_tgt={} type={}{}",
            pulse_ms as f64 / 1000.0,
            poll,
            u8::from(renego_ok),
            self.timer_reset_count,
            self.batt.wired_vbus_mv,
            self.batt.ibat_ma,
            self.target_current,
            self.batt.charge_type,
            ramp_tag
        ));
        self.csv_row("TIMER_DONE");
        true
    }

    fn observe_kernel_safety(&mut self) -> Option<BusMa> {
        if !self.engaged || !self.caps.supports_proto(self.batt.charge_type) {
            return None;
        }
        let res = read_kernel_safety(&self.env, self.batt.charge_type);
        for line in self
            .safety_shadow
            .observe(self.batt.charge_type, &res, BusMa(self.target_current))
        {
            log_line(&line);
        }
        res.vote.map(|v| BusMa(v.limit.0.max(0)))
    }

    fn cleanup(&mut self) {
        clear_kernel_hooks(&self.env);
        shell_temp_inject_clear(&self.env);
        self.full_hook_on = false;
        self.ladder_hook_on = false;
        self.warm_hook_on = false;
        self.pdo_hook_on = false;
        self.shell_inject_on = false;
        self.shell_inject_val_last = 0;
        if self.cleanup_done {
            return;
        }
        self.cleanup_done = true;
        self.csv_file = None;
        log_line("CLEANUP");
        self.restore_vooc_temp_disable();
        if self.preserve_chg_disable {
            self.release_all("keep_chg_disable");
        } else if self.clean_unplug_exit && !self.high_temp_hold {
            // Normal unplug exit: clear control nodes only so service's post-exit sync causes zero 1->0->1 glitch.
            self.release_forces("full", false);
        } else {
            self.release_all("full");
        }
        let _ = fs::remove_file(self.env.thermal_file());
        let _ = fs::remove_file(self.env.state_file());
        self.last_thermal_line.clear();
        self.last_state_line.clear();
    }

    fn run_loop(&mut self) -> i32 {
        if !self.check_nodes() {
            log_line("NODE_CHECK failed -> exit");
            return 1;
        }
        self.compress_old_csvs();

        let tb_init = self.temp_bounds();
        log_line(&format!(
            "cvchg {} (Rust / {} {} soc={} kmi={} profile={}) start DRY_RUN={} thermal_tgt={} floor={} setpoint={} pps_sp={} pps_clamp={} fv={} red={} failsafe={} hold={} max_temp={} resume_temp={} cv_soc={} cv_vbat={} ufcs={} vooc={} pps={} bypass_buck={} ladder={}/+{}mv full_hook={} cap_max={} pps_cap={} div={}",
            MODULE_VERSION,
            self.policy.model,
            self.policy.cell_series.as_str(),
            self.policy.soc_vendor.as_str(),
            self.policy.kmi_key,
            self.policy.profile_label,
            u8::from(self.env.dry_run),
            self.cfg.thermal_target,
            self.cfg.derate_floor_ma,
            self.cfg.setpoint,
            self.cfg.pps_setpoint,
            self.policy.pps_no_ladder_clamp.0,
            self.cfg.fv_target,
            self.cfg.hard_red,
            self.cfg.failsafe,
            self.cfg.failsafe_hold_ticks,
            tb_init.engage_max.0,
            tb_init.engage_resume.0,
            self.cfg.soc_cv_only,
            self.cfg.vbat_cv_only,
            self.cfg.ufcs_enable,
            self.cfg.vooc_enable,
            self.cfg.pps_enable,
            self.cfg.bypass_force_buck,
            self.cfg.ladder_hook_enable,
            self.cfg.ladder_mv_margin,
            self.cfg.full_hook_enable,
            self.cfg.cap_max,
            self.cfg.pps_cap_max,
            self.cfg.votable_div
        ));

        let _ = fs::write(
            &self.log_csv,
            format!(
                "epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n{},init,,,,,,,start series={}\n",
                epoch_secs_f64(),
                self.policy.cell_series.as_str()
            ),
        );
        self.open_csv_handle();

        let init_temp = read_battery_log(&self.env).map(|b| b.batt_temp);
        let ht_active = ht_hold_is_active(
            &self.env,
            init_temp,
            tb_init.engage_max.0,
            tb_init.engage_resume.0,
        );
        log_line("STARTUP_CLEANUP stale forces");
        if ht_active {
            self.high_temp_hold = true;
            self.high_temp_logged = true;
            if let Some(t) = init_temp {
                if t >= tb_init.engage_max.0 {
                    ht_hold_set(&self.env);
                }
            }
            self.release_all("full");
            let _ = sync_plc_force_buck(&self.env, false);
            log_line(&format!(
                "STARTUP_HIGH_TEMP_HOLD temp={} max={} resume={} -> stock (protocol switches deferred)",
                init_temp.map(|v| v.to_string()).unwrap_or_else(|| "NA".into()),
                tb_init.engage_max.0,
                tb_init.engage_resume.0
            ));
        } else if ht_hold_exists(&self.env) {
            ht_hold_clear(&self.env);
            self.release_and_sync_proto("full");
            log_line(&format!(
                "HIGH_TEMP_RESUME_STARTUP temp={} <= {} ufcs={} vooc={} pps={}",
                init_temp.map(|v| v.to_string()).unwrap_or_else(|| "NA".into()),
                tb_init.engage_resume.0,
                self.cfg.ufcs_enable,
                self.cfg.vooc_enable,
                self.cfg.pps_enable
            ));
        } else {
            self.release_and_sync_proto("full");
            log_line(&format!(
                "PROTO_SWITCHES ufcs={} vooc={} pps={} bypass_buck={} (replug required after proto change)",
                self.cfg.ufcs_enable,
                self.cfg.vooc_enable,
                self.cfg.pps_enable,
                self.cfg.bypass_force_buck
            ));
        }

        if !self.high_temp_hold {
            let (plc_on, plc_st) = plc_bypass_status(&self.env);
            if plc_on {
                self.plc_hold = true;
                self.plc_clear_hits = 0;
                self.plc_timeout_hits = 0;
                log_line(&format!(
                    "STARTUP_PLC_BYPASS_HOLD status={} -> defer engage to stock",
                    if plc_st.is_empty() { "NA" } else { &plc_st }
                ));
            }
        }

        let now0 = now_ms();
        self.ladder_health_ms = now0;
        self.last_drop_ms = now0;
        self.write_state_file();

        let mut tick: u64 = 0;
        while !STOP_REQUESTED.load(Ordering::Relaxed) {
            tick += 1;
            let tlog = tick <= 5 || tick % 10 == 0;
            if tlog {
                let onl = read_trimmed(&self.env.usb_online_file).unwrap_or_else(|| "NA".into());
                log_line(&format!("TICK {} phase=loop_enter online={}", tick, onl));
            }

            self.reload_conf_if_changed();
            if self.cfg.ufcs_enable != self.ufcs_last
                || self.cfg.vooc_enable != self.vooc_last
                || self.cfg.pps_enable != self.pps_last
            {
                self.ufcs_last = self.cfg.ufcs_enable;
                self.vooc_last = self.cfg.vooc_enable;
                self.pps_last = self.cfg.pps_enable;
                if !self.high_temp_hold {
                    self.apply_protocol_switches();
                    log_line(&format!(
                        "PROTO_SWITCHES changed ufcs={} vooc={} pps={} -> replug required",
                        self.cfg.ufcs_enable, self.cfg.vooc_enable, self.cfg.pps_enable
                    ));
                } else {
                    log_line(&format!(
                        "PROTO_SWITCHES changed ufcs={} vooc={} pps={} during high_temp_hold (deferred)",
                        self.cfg.ufcs_enable, self.cfg.vooc_enable, self.cfg.pps_enable
                    ));
                }
            }
            if self.cfg.bypass_force_buck != self.bypass_buck_last {
                self.bypass_buck_last = self.cfg.bypass_force_buck;
                if !self.high_temp_hold {
                    let _ = sync_plc_force_buck(&self.env, self.cfg.bypass_force_buck == 1);
                    log_line(&format!(
                        "BYPASS_FORCE_BUCK={} hot-applied",
                        self.cfg.bypass_force_buck
                    ));
                } else {
                    log_line(&format!(
                        "BYPASS_FORCE_BUCK={} changed during high_temp_hold (deferred)",
                        self.cfg.bypass_force_buck
                    ));
                }
            }
            if self.cfg.fv_target != self.fv_last {
                self.fv_last = self.cfg.fv_target;
                if self.engaged {
                    if !vset(
                        &self.env,
                        &self.env.vot_dir.join("FV_MAX/force_val"),
                        &self.cfg.fv_target.to_string(),
                    ) || !vset(&self.env, &self.env.vot_dir.join("FV_MAX/force_active"), "1")
                    {
                        self.write_fail = true;
                    }
                    log_line(&format!("FV_TARGET={} hot-applied", self.cfg.fv_target));
                }
            }
            if self.cfg.gauge_rate != self.gauge_last {
                self.gauge_last = self.cfg.gauge_rate;
                if self.engaged && self.caps.has_gauge_update {
                    if !vset(
                        &self.env,
                        &self.env.vot_dir.join("GAUGE_UPDATE/force_val"),
                        &self.cfg.gauge_rate.to_string(),
                    ) || !vset(
                        &self.env,
                        &self.env.vot_dir.join("GAUGE_UPDATE/force_active"),
                        "1",
                    ) {
                        self.write_fail = true;
                    }
                    log_line(&format!("GAUGE_RATE={} hot-applied", self.cfg.gauge_rate));
                }
            }

            if !self.fetch() {
                self.fetch_fail += 1;
                log_line(&format!("FETCH_FAIL x{}", self.fetch_fail));
                if self.fetch_fail >= 3 {
                    let usb_on = read_trimmed(&self.env.usb_online_file).unwrap_or_default();
                    if self.failsafe_latched && usb_on == "1" {
                        log_line("FETCH_FAIL x3 (failsafe_latched=1 online=1) -> release keep_chg_disable & exit");
                        self.preserve_chg_disable = true;
                        self.release_all("keep_chg_disable");
                    } else {
                        log_line("FETCH_FAIL x3 -> release all & exit");
                        self.release_all("full");
                    }
                    return 1;
                }
                self.write_state_file();
                sleep_interruptible(2000);
                continue;
            }
            self.fetch_fail = 0;

            if tlog {
                log_line(&format!(
                    "TICK {} phase=fetched type={} temp={} soc={} ibat={} vbat={}",
                    tick,
                    self.batt.charge_type,
                    self.batt.batt_temp,
                    self.batt.ui_soc,
                    self.batt.ibat_ma,
                    self.batt.vbat_mv
                ));
            }

            self.update_cap();
            self.refresh_eff();

            if self.write_fail {
                let usb_on = read_trimmed(&self.env.usb_online_file).unwrap_or_default();
                if self.failsafe_latched && usb_on == "1" {
                    log_line("WRITE_FAIL (failsafe_latched=1 online=1) -> release keep_chg_disable & exit");
                    self.preserve_chg_disable = true;
                    self.release_all("keep_chg_disable");
                } else {
                    log_line("WRITE_FAIL -> release/exit");
                    self.release_all("full");
                }
                return 1;
            }

            let now = now_ms();
            let v_high_sample = self.v_high_ok();
            self.gauge.update_sample(
                CellMv(self.batt.vbat_mv),
                CellMa(self.batt.ibat_ma),
                self.policy.cell_series,
                v_high_sample,
                now,
            );

            // Re-arm GAUGE_UPDATE if refresh degraded to >= 3.5s
            if self.engaged
                && self.caps.has_gauge_update
                && !self.failsafe_latched
                && self.batt.wired_online == 1
                && self.caps.supports_proto(self.batt.charge_type)
                && self.gauge.slow_mode
                && (self.gauge.engage_ms == 0 || now.saturating_sub(self.gauge.engage_ms) >= 6000)
                && (self.gauge.rearm_ms == 0 || now.saturating_sub(self.gauge.rearm_ms) >= 15_000)
            {
                let _ = vset(
                    &self.env,
                    &self.env.vot_dir.join("GAUGE_UPDATE/force_active"),
                    "0",
                );
                if !vset(
                    &self.env,
                    &self.env.vot_dir.join("GAUGE_UPDATE/force_val"),
                    &self.cfg.gauge_rate.to_string(),
                ) || !vset(
                    &self.env,
                    &self.env.vot_dir.join("GAUGE_UPDATE/force_active"),
                    "1",
                ) {
                    self.write_fail = true;
                }
                self.gauge.rearm_ms = now;
                log_line(&format!(
                    "GAUGE_REARM age={}ms dt={}ms slow=1 -> GAUGE_UPDATE={}",
                    now.saturating_sub(self.gauge.change_ms),
                    self.gauge.dt_ms,
                    self.cfg.gauge_rate
                ));
            }

            // 60s heartbeat + kernel hook health check
            if now.saturating_sub(self.ladder_health_ms) >= 60_000 {
                self.ladder_health_ms = now;
                let ps = read_trimmed(&self.env.cvchg_param_dir.join("puc_stat"))
                    .unwrap_or_default();
                let ws = read_trimmed(&self.env.cvchg_param_dir.join("warm_stat"))
                    .unwrap_or_default();
                let pds = read_trimmed(&self.env.cvchg_param_dir.join("pdo_stat"))
                    .unwrap_or_default();
                log_line(&format!(
                    "HEALTH tick hook_on={} full_on={} warm_on={} pdo_on={} sh_inj={} plc={} type={} temp={} soc={} puc_stat=[{}] warm_stat=[{}] pdo_stat=[{}]",
                    u8::from(self.ladder_hook_on),
                    u8::from(self.full_hook_on),
                    u8::from(self.warm_hook_on),
                    u8::from(self.pdo_hook_on),
                    u8::from(self.shell_inject_on),
                    u8::from(self.plc_hold),
                    self.batt.charge_type,
                    self.batt.batt_temp,
                    self.batt.ui_soc,
                    ps,
                    ws,
                    pds
                ));
                self.ladder_health();
            }

            // Unplug vs protocol drop
            if self.batt.wired_online != 1 {
                let usb_on = read_trimmed(&self.env.usb_online_file).unwrap_or_default();
                if usb_on.is_empty() || usb_on == "0" {
                    self.clean_unplug_exit = true;
                    if self.engaged {
                        self.release_forces("full", self.high_temp_hold);
                    }
                    log_line(&format!(
                        "unplugged (usb_online={}), exit",
                        if usb_on.is_empty() { "NA" } else { &usb_on }
                    ));
                    return 0;
                }
                if self.failsafe_latched {
                    self.sync_kernel_hooks();
                    if !vset(&self.env, &self.env.vot_dir.join("CHG_DISABLE/force_val"), "1")
                        || !vset(
                            &self.env,
                            &self.env.vot_dir.join("CHG_DISABLE/force_active"),
                            "1",
                        )
                    {
                        self.write_fail = true;
                    }
                    self.csv_row("FAILSAFE_HOLD");
                    self.write_state_file();
                    sleep_interruptible(1000);
                    continue;
                }
                let (plc_on, plc_st) = plc_bypass_status(&self.env);
                if plc_on {
                    self.plc_clear_hits = 0;
                    self.plc_timeout_hits = 0;
                    if !self.plc_hold || self.engaged {
                        log_line(&format!(
                            "PLC_BYPASS_HOLD status={} online=0 type={} -> release to stock",
                            if plc_st.is_empty() { "NA" } else { &plc_st },
                            self.batt.charge_type
                        ));
                        self.csv_row("PLC_BYPASS");
                        self.release_and_sync_proto("full");
                        self.plc_hold = true;
                    } else {
                        self.sync_kernel_hooks();
                    }
                    self.write_state_file();
                    sleep_interruptible(2000);
                    continue;
                }
                if self.engaged {
                    self.release_and_sync_proto("full");
                    self.proto_lost_hits += 1;
                    log_line(&format!(
                        "PROTO_LOST type={} vbat={} ibat={} usb_online=1 hits={} -> wait re-negotiate (not exit)",
                        self.batt.charge_type, self.batt.vbat_mv, self.batt.ibat_ma, self.proto_lost_hits
                    ));
                    self.csv_row("PROTO_LOST");
                } else {
                    self.sync_kernel_hooks();
                }
                self.write_state_file();
                sleep_interruptible(2000);
                continue;
            }

            // ---- Highest priority safety: FAILSAFE latch / live over-voltage / HIGH_TEMP ----
            if self.failsafe_latched {
                self.sync_kernel_hooks();
                if self.batt.vbat_mv < self.cfg.failsafe_recover_mv {
                    if vset(
                        &self.env,
                        &self.env.vot_dir.join("CHG_DISABLE/force_active"),
                        "0",
                    ) && vset(&self.env, &self.env.vot_dir.join("CHG_DISABLE/force_val"), "0")
                    {
                        log_line(&format!(
                            "FAILSAFE recover vbat={} trip={}/{} next_cap={}mA -> {}",
                            self.batt.vbat_mv,
                            self.failsafe_trip_count,
                            FAILSAFE_MAX_TRIPS,
                            self.session_ovp_cap_ma.map(|c| c.0).unwrap_or(0),
                            if self.failsafe_trip_count >= FAILSAFE_MAX_TRIPS {
                                "handover to stock (breaker)"
                            } else {
                                "release & re-engage with derated cap"
                            }
                        ));
                        self.csv_row("FAILSAFE_RECOVER");
                        self.failsafe_latched = false;
                        self.failsafe_hits = 0;
                        self.failsafe_since_ms = 0;
                        self.failsafe_last_hit_ms = 0;
                        self.release_and_sync_proto("full");
                        self.pid.last_ms = now_ms();
                        self.write_state_file();
                        sleep_interruptible(2000);
                        continue;
                    } else {
                        log_line("FAILSAFE recover write failed -> write_fail");
                        self.write_fail = true;
                        continue;
                    }
                } else {
                    if !vset(&self.env, &self.env.vot_dir.join("CHG_DISABLE/force_val"), "1")
                        || !vset(
                            &self.env,
                            &self.env.vot_dir.join("CHG_DISABLE/force_active"),
                            "1",
                        )
                    {
                        self.write_fail = true;
                    }
                    self.csv_row("FAILSAFE_HOLD");
                    self.write_state_file();
                    sleep_interruptible(1000);
                    continue;
                }
            }

            if self.engaged && self.batt.vbat_mv >= self.cfg.failsafe {
                let ibat_ibus = self.ibat_ibus().0;
                if self.failsafe_hits == 0 {
                    self.failsafe_trip_ibus = if !self.batt.discharging && ibat_ibus > 0 {
                        ibat_ibus
                    } else {
                        self.target_current
                    };
                }
                if self.batt.charge_type == 8 {
                    if self.failsafe_hits == 0 || self.gauge.fresh {
                        let fs_tgt = if !self.batt.discharging && ibat_ibus > 0 {
                            (ibat_ibus - 600).max(300)
                        } else {
                            self.cfg.derate_floor_ma.max(300)
                        };
                        if self.target_current > fs_tgt {
                            self.target_current = fs_tgt;
                        }
                    }
                } else {
                    let mut fs_tgt = self.cfg.derate_floor_ma;
                    if !self.batt.discharging && ibat_ibus > 600 {
                        fs_tgt = fs_tgt.min(ibat_ibus - 600);
                    }
                    fs_tgt = fs_tgt.max(300);
                    if self.target_current > fs_tgt {
                        self.target_current = fs_tgt;
                    }
                }
                let eff_cap = self.effective_cap_ma();
                if eff_cap > 0 && self.target_current > eff_cap {
                    self.target_current = eff_cap;
                }
                if self.caps.supports_proto(self.batt.charge_type) {
                    let _ = self.write_current(self.target_current, false);
                }
                let permanent_cv = self.cv_only && self.batt.ui_soc >= self.cfg.soc_cv_only;
                self.cv_only = true;
                if self.pid.latch_hard_red_soft_cap(
                    BusMa(self.target_current),
                    permanent_cv,
                    now,
                ) {
                    log_line(&format!(
                        "SOFT_CAP_LOCKED cap={}mA episodes={} (via FAILSAFE) -> hold platform",
                        self.pid.soft_cap_ma.map(|c| c.0).unwrap_or(self.target_current),
                        self.pid.hard_red_episodes
                    ));
                    self.csv_row("SOFT_CAP_LOCK");
                }

                let fs_instant = (self.cfg.failsafe + 25).min(4610);
                let mut fs_counted = false;
                if self.batt.vbat_mv >= fs_instant {
                    self.failsafe_hits = self.cfg.failsafe_hold_ticks;
                    if self.failsafe_since_ms == 0 {
                        self.failsafe_since_ms = now;
                    }
                    self.failsafe_last_hit_ms = now;
                    fs_counted = true;
                } else if self.failsafe_hits == 0 {
                    self.failsafe_hits = 1;
                    self.failsafe_since_ms = now;
                    self.failsafe_last_hit_ms = now;
                    fs_counted = true;
                } else {
                    let step_ms = now.saturating_sub(self.failsafe_last_hit_ms);
                    let elapsed_ms = now.saturating_sub(self.failsafe_since_ms);
                    let min_step = (self.cfg.gauge_rate as u64).max(800);
                    if (self.gauge.fresh && step_ms >= 500)
                        || (step_ms >= min_step && elapsed_ms >= 1500)
                    {
                        self.failsafe_hits += 1;
                        self.failsafe_last_hit_ms = now;
                        fs_counted = true;
                    }
                }

                if fs_counted {
                    log_line(&format!(
                        "FAILSAFE vbat={} hits={}/{} fresh={} target={}",
                        self.batt.vbat_mv,
                        self.failsafe_hits,
                        self.cfg.failsafe_hold_ticks,
                        u8::from(self.gauge.fresh),
                        self.target_current
                    ));
                    self.csv_row("FAILSAFE");
                }
                if self.failsafe_hits >= self.cfg.failsafe_hold_ticks && !self.failsafe_latched {
                    let next_cap = self.record_failsafe_latch();
                    self.sync_kernel_hooks();
                    if !vset(&self.env, &self.env.vot_dir.join("CHG_DISABLE/force_val"), "1")
                        || !vset(
                            &self.env,
                            &self.env.vot_dir.join("CHG_DISABLE/force_active"),
                            "1",
                        )
                    {
                        self.write_fail = true;
                    }
                    log_line(&format!(
                        "FAILSAFE latch {} >= {} (trip={}/{} next_cap={}mA) -> CHG_DISABLE (no release)",
                        self.failsafe_hits,
                        self.cfg.failsafe_hold_ticks,
                        self.failsafe_trip_count,
                        FAILSAFE_MAX_TRIPS,
                        next_cap.0
                    ));
                }
                self.write_state_file();
                sleep_interruptible(500);
                continue;
            } else {
                self.failsafe_hits = 0;
                self.failsafe_since_ms = 0;
                self.failsafe_last_hit_ms = 0;
                self.failsafe_trip_ibus = 0;
            }

            // High-temp fallback to stock (single unified entry `effective_temp_bounds`)
            let tb = self.temp_bounds();
            if self.batt.batt_temp >= tb.engage_max.0 {
                if self.engaged {
                    log_line(&format!(
                        "HIGH_TEMP_RELEASE temp={} >= {} (proto={}) -> stock",
                        self.batt.batt_temp, tb.engage_max.0, self.active_proto
                    ));
                    self.csv_row("HIGH_TEMP_RELEASE");
                    self.high_temp_logged = false;
                }
                if !self.high_temp_logged {
                    if !self.engaged {
                        log_line(&format!(
                            "HIGH_TEMP_HOLD temp={} >= {} -> wait <= {}",
                            self.batt.batt_temp, tb.engage_max.0, tb.engage_resume.0
                        ));
                        self.csv_row("HIGH_TEMP_HOLD");
                    }
                    self.release_all("full");
                    let _ = sync_plc_force_buck(&self.env, false);
                    ht_hold_set(&self.env);
                    self.high_temp_logged = true;
                } else if !ht_hold_exists(&self.env) {
                    log_line(&format!(
                        "HIGH_TEMP_HOLD temp={} >= {} -> wait <= {} (re-hold)",
                        self.batt.batt_temp, tb.engage_max.0, tb.engage_resume.0
                    ));
                    self.csv_row("HIGH_TEMP_HOLD");
                    self.release_all("full");
                    let _ = sync_plc_force_buck(&self.env, false);
                    ht_hold_set(&self.env);
                } else {
                    clear_kernel_hooks(&self.env);
                    shell_temp_inject_clear(&self.env);
                    self.full_hook_on = false;
                    self.ladder_hook_on = false;
                    self.warm_hook_on = false;
                    self.pdo_hook_on = false;
                    self.shell_inject_on = false;
                    self.shell_inject_val_last = 0;
                }
                self.high_temp_hold = true;
                self.write_state_file();
                sleep_interruptible(5000);
                continue;
            } else if self.high_temp_hold {
                if self.batt.batt_temp <= tb.engage_resume.0 {
                    ht_hold_clear(&self.env);
                    self.high_temp_hold = false;
                    self.high_temp_logged = false;
                    self.apply_protocol_switches();
                    log_line(&format!(
                        "HIGH_TEMP_RESUME temp={} <= {} ufcs={} vooc={} pps={}",
                        self.batt.batt_temp,
                        tb.engage_resume.0,
                        self.cfg.ufcs_enable,
                        self.cfg.vooc_enable,
                        self.cfg.pps_enable
                    ));
                } else {
                    if self.engaged {
                        self.release_all("full");
                    } else {
                        clear_kernel_hooks(&self.env);
                        shell_temp_inject_clear(&self.env);
                        self.full_hook_on = false;
                        self.ladder_hook_on = false;
                        self.warm_hook_on = false;
                        self.pdo_hook_on = false;
                        self.shell_inject_on = false;
                        self.shell_inject_val_last = 0;
                    }
                    self.write_state_file();
                    sleep_interruptible(5000);
                    continue;
                }
            }

            // Low-temp fallback to stock (<15.0C hold, >=17.0C resume; guards cold-cell high-IR OVP & lithium plating)
            if self.batt.batt_temp < LOW_TEMP_HOLD_01C {
                if self.engaged {
                    log_line(&format!(
                        "LOW_TEMP_RELEASE temp={} < {} (proto={}) -> stock",
                        self.batt.batt_temp, LOW_TEMP_HOLD_01C, self.active_proto
                    ));
                    self.csv_row("LOW_TEMP_RELEASE");
                    self.low_temp_logged = false;
                }
                if !self.low_temp_logged {
                    if !self.engaged {
                        log_line(&format!(
                            "LOW_TEMP_HOLD temp={} < {} -> wait >= {}",
                            self.batt.batt_temp, LOW_TEMP_HOLD_01C, LOW_TEMP_RESUME_01C
                        ));
                        self.csv_row("LOW_TEMP_HOLD");
                    }
                    self.release_and_sync_proto("full");
                    self.low_temp_logged = true;
                } else {
                    clear_kernel_hooks(&self.env);
                    shell_temp_inject_clear(&self.env);
                    self.full_hook_on = false;
                    self.ladder_hook_on = false;
                    self.warm_hook_on = false;
                    self.pdo_hook_on = false;
                    self.shell_inject_on = false;
                    self.shell_inject_val_last = 0;
                }
                self.low_temp_hold = true;
                self.write_state_file();
                sleep_interruptible(5000);
                continue;
            } else if self.low_temp_hold {
                if self.batt.batt_temp >= LOW_TEMP_RESUME_01C {
                    self.low_temp_hold = false;
                    self.low_temp_logged = false;
                    log_line(&format!(
                        "LOW_TEMP_RESUME temp={} >= {} -> re-allow engage",
                        self.batt.batt_temp, LOW_TEMP_RESUME_01C
                    ));
                    self.csv_row("LOW_TEMP_RESUME");
                } else {
                    if self.engaged {
                        self.release_and_sync_proto("full");
                    } else {
                        clear_kernel_hooks(&self.env);
                        shell_temp_inject_clear(&self.env);
                        self.full_hook_on = false;
                        self.ladder_hook_on = false;
                        self.warm_hook_on = false;
                        self.pdo_hook_on = false;
                        self.shell_inject_on = false;
                        self.shell_inject_val_last = 0;
                    }
                    self.write_state_file();
                    sleep_interruptible(5000);
                    continue;
                }
            }

            // ColorOS PLC bypass charging yield
            let (plc_on, plc_st) = plc_bypass_status(&self.env);
            if plc_on {
                self.plc_clear_hits = 0;
                self.plc_timeout_hits = 0;
                if !self.plc_hold || self.engaged {
                    log_line(&format!(
                        "PLC_BYPASS_HOLD status={} type={} soc={} temp={} vbat={} -> release to stock",
                        if plc_st.is_empty() { "NA" } else { &plc_st },
                        self.batt.charge_type,
                        self.batt.ui_soc,
                        self.batt.batt_temp,
                        self.batt.vbat_mv
                    ));
                    self.csv_row("PLC_BYPASS");
                    self.release_and_sync_proto("full");
                    self.plc_hold = true;
                } else {
                    self.sync_kernel_hooks();
                }
                self.write_state_file();
                sleep_interruptible(2000);
                continue;
            } else if self.plc_hold {
                if plc_st == "5" {
                    self.plc_clear_hits = 0;
                    self.plc_timeout_hits += 1;
                    if self.plc_timeout_hits < 4 {
                        self.sync_kernel_hooks();
                        self.write_state_file();
                        sleep_interruptible(2000);
                        continue;
                    }
                    self.plc_hold = false;
                    self.plc_timeout_hits = 0;
                    log_line("PLC_BYPASS_RESUME status=5(timeout_expired) -> re-allow engage");
                    self.csv_row("PLC_RESUME");
                } else {
                    self.plc_timeout_hits = 0;
                    self.plc_clear_hits += 1;
                    if self.plc_clear_hits < 2 {
                        self.sync_kernel_hooks();
                        self.write_state_file();
                        sleep_interruptible(2000);
                        continue;
                    }
                    self.plc_hold = false;
                    self.plc_clear_hits = 0;
                    log_line(&format!(
                        "PLC_BYPASS_RESUME status={} -> re-allow engage",
                        if plc_st.is_empty() { "NA" } else { &plc_st }
                    ));
                    self.csv_row("PLC_RESUME");
                }
            }

            // Sync kernel hooks + shell_back
            self.sync_kernel_hooks();

            // Done full state: auto-resume when SOC < TERM_SOC - 5
            if self.done_full {
                let res_soc = self.cfg.term_soc - 5;
                if self.batt.ui_soc < res_soc {
                    self.done_full = false;
                    self.full_term.reset();
                    log_line(&format!(
                        "DONE_FULL_RESUME soc={} < {} (TERM_SOC={}) -> re-allow engage",
                        self.batt.ui_soc, res_soc, self.cfg.term_soc
                    ));
                } else {
                    self.write_state_file();
                    sleep_interruptible(5000);
                    continue;
                }
            }

            // Renegotiation grace window
            if self.engaged && self.renegotiate_until_ms != 0 {
                if now >= self.renegotiate_until_ms || self.batt.charge_type == 14 {
                    self.renegotiate_until_ms = 0;
                } else if self.caps.supports_proto(self.batt.charge_type) && self.cap_valid {
                    // ready
                } else {
                    self.write_state_file();
                    sleep_interruptible(1000);
                    continue;
                }
            }

            // Protocol switch handling (complete protocol-state reset + fresh initial target)
            if self.last_chgtype == 0 {
                self.last_chgtype = self.batt.charge_type;
            } else if self.batt.charge_type != self.last_chgtype
                && !self.handle_proto_switch(now)
            {
                continue;
            }

            // drop_count recovery
            if self.drop_count > 0 {
                if self.drop_temp_ref - self.batt.batt_temp >= 30
                    || self.batt.ui_soc - self.drop_soc_ref >= 10
                {
                    log_line(&format!(
                        "DROP_RESET drop_count={} -> 0 (temp={} ref_t={} soc={} ref_soc={})",
                        self.drop_count,
                        self.batt.batt_temp,
                        self.drop_temp_ref,
                        self.batt.ui_soc,
                        self.drop_soc_ref
                    ));
                    self.drop_count = 0;
                    self.drop_limit_logged = false;
                    self.drop_soc_ref = self.batt.ui_soc;
                    self.drop_temp_ref = self.batt.batt_temp;
                    self.last_drop_ms = now;
                } else if now.saturating_sub(self.last_drop_ms) >= 300_000 {
                    self.drop_count -= 1;
                    self.drop_limit_logged = false;
                    self.last_drop_ms = now;
                    log_line(&format!(
                        "DROP_DECAY drop_count={} (no drop for 5min)",
                        self.drop_count
                    ));
                }
            } else {
                self.drop_soc_ref = self.batt.ui_soc;
                self.drop_temp_ref = self.batt.batt_temp;
            }

            // Protocol filter (respect PlatformCaps so single-protocol trimmed devices never mis-engage)
            if !self.caps.supports_proto(self.batt.charge_type) {
                if self.engaged {
                    log_line(&format!(
                        "unsupported protocol type={} -> release",
                        self.batt.charge_type
                    ));
                    self.release_and_sync_proto("full");
                }
                self.write_state_file();
                sleep_interruptible(5000);
                continue;
            }
            if !self.cap_valid {
                if self.engaged {
                    log_line("cap invalid -> release");
                    self.release_and_sync_proto("full");
                }
                self.write_state_file();
                sleep_interruptible(1000);
                continue;
            }

            // Engage transition
            if !self.engaged {
                if self.failsafe_trip_count >= FAILSAFE_MAX_TRIPS {
                    if !self.failsafe_breaker_logged {
                        log_line(&format!(
                            "FAILSAFE_BREAKER trips={} >= {} -> stock handover until unplug",
                            self.failsafe_trip_count, FAILSAFE_MAX_TRIPS
                        ));
                        self.csv_row("FAILSAFE_BREAKER");
                        self.failsafe_breaker_logged = true;
                    }
                    self.write_state_file();
                    sleep_interruptible(5000);
                    continue;
                }
                if !self.v_high_ok() {
                    self.write_state_file();
                    sleep_interruptible(2000);
                    continue;
                }
                if self.drop_count > 0 && self.drop_count >= self.cfg.max_reengage {
                    if !self.drop_limit_logged {
                        log_line(&format!(
                            "drop limit reached {} >= {}, no engage",
                            self.drop_count, self.cfg.max_reengage
                        ));
                        self.drop_limit_logged = true;
                    }
                    self.write_state_file();
                    sleep_interruptible(5000);
                    continue;
                }
                self.apply_forces();
                if self.write_fail {
                    continue;
                }
                self.set_cv_only();
                self.set_initial_target(now);
                let now_eng = now_ms();
                self.pid.reset_for_proto_switch(now_eng);
                if self.session_conservative_pps {
                    self.pid.high_r_mode = true;
                }
                self.last_written_ma = -1;
                self.last_win_voter = None;
                if !self.write_current(self.target_current, false) {
                    continue;
                }
                self.engaged = true;
                self.active_proto = self.batt.charge_type;
                self.full_term.reset();
                self.saw_high_v = false;
                self.failsafe_hits = 0;
                self.failsafe_since_ms = 0;
                self.failsafe_last_hit_ms = 0;
                self.drop_lo_since_ms = 0;
                self.ladder_dead = false;
                self.peak_tracker.reset();
                self.throttle_hits = 0;
                self.last_timer_reset_ms = now_eng;
                self.gauge.engage_ms = now_eng;
                self.gauge.rearm_ms = 0;
                self.gauge.stale = false;
                self.gauge.slow_mode = false;
                self.safety_shadow.reset();
                if should_conservative_engage(
                    &self.eff,
                    self.batt.vbat_mv,
                    self.batt.ibat_ma,
                    self.batt.ui_soc,
                    self.batt.discharging,
                ) {
                    self.gauge.fresh = false;
                    self.gauge.seen_fresh = false;
                } else {
                    self.gauge.seen_fresh = true;
                }
                if self.dropped_to_5v {
                    self.dropped_to_5v = false;
                    self.thermal.reset_window(self.batt.batt_temp, now_eng);
                    log_line(&format!(
                        "RE-ENGAGE drop={} max={} type={} soc={} vbat={} ith={} target={}",
                        self.drop_count,
                        self.cfg.max_reengage,
                        self.batt.charge_type,
                        self.batt.ui_soc,
                        self.batt.vbat_mv,
                        self.thermal.ith_cur,
                        self.target_current
                    ));
                    self.csv_row("REENGAGE");
                } else {
                    let eff_cap = self.effective_cap_ma();
                    log_line(&format!(
                        "ENGAGE type={} soc={} vbat={} ibat={} cap={} sp={} cv={} target={}{}",
                        self.batt.charge_type,
                        self.batt.ui_soc,
                        self.batt.vbat_mv,
                        self.batt.ibat_ma,
                        eff_cap,
                        self.eff.setpoint,
                        u8::from(self.cv_only),
                        self.target_current,
                        if self.session_ovp_cap_ma.is_some() {
                            " (ovp_derated)"
                        } else {
                            ""
                        }
                    ));
                }
                self.sync_kernel_hooks();
            }

            // Active OEM hardware/connector thermal safety voters (promoted from shadow soak to Stage B)
            let kernel_safety = self.observe_kernel_safety();

            self.set_cv_only();
            if self.batt.vbat_mv >= self.eff.warn {
                self.pid.seen_warn_vbat = true;
            }
            self.rearm_active_forces(now);
            if self.cv_only && self.batt.ibat_ma <= 10 {
                self.zero_ibat_hits += 1;
                if self.zero_ibat_hits >= 10 {
                    log_line(&format!(
                        "CV_ZERO ibat={} vbat={} target={}",
                        self.batt.ibat_ma, self.batt.vbat_mv, self.target_current
                    ));
                    self.zero_ibat_hits = 0;
                }
            } else {
                self.zero_ibat_hits = 0;
            }

            let ibat_ibus = self.ibat_ibus();
            if self.engaged
                && self.batt.charge_type == 15
                && !self.batt.discharging
                && self.v_high_ok()
            {
                self.peak_tracker.observe(ibat_ibus);
            }

            // On-demand UFCS Timer Reset + 180min fallback (relative thresholds + anti-glitch sustained peak)
            let now_tr = now_ms();
            if self.cfg.timer_reset_enable == 1
                && self.engaged
                && self.batt.wired_online == 1
                && !self.done_full
                && !self.cv_only
                && !self.failsafe_latched
                && !self.batt.discharging
                && self.batt.charge_type == 15
                && self.v_high_ok()
                && self.batt.vbat_mv <= self.eff.setpoint - self.cfg.timer_reset_vbat_margin
                && self.batt.ui_soc < self.cfg.timer_reset_soc
                && self.timer_reset_count < self.cfg.timer_reset_max
                && self.batt.batt_temp < tb.engage_max.0 - 20
                && (self.thermal.drop_ms == 0
                    || now_tr.saturating_sub(self.thermal.drop_ms) >= 30_000)
            {
                let tr_elapsed = now_tr.saturating_sub(self.last_timer_reset_ms);
                let tr_min_ms = ((self.cfg.timer_reset_interval as u64) * 850).max(30_000);
                if tr_elapsed >= 10_800_000 {
                    let _ = self.timer_reset("timeout180m");
                    self.pid.last_ms = now_ms();
                    self.write_state_file();
                    continue;
                } else if tr_elapsed >= tr_min_ms
                    && eval_timer_reset_throttle(
                        BusMa(self.effective_cap_ma()),
                        BusMa(self.target_current),
                        BusMa(self.ceiling),
                        self.peak_tracker.peak_ibus,
                        ibat_ibus,
                    )
                {
                    self.throttle_hits += 1;
                    if self.throttle_hits >= 3 {
                        let _ = self.timer_reset("adapter_throttle");
                        self.pid.last_ms = now_ms();
                        self.write_state_file();
                        continue;
                    }
                } else {
                    self.throttle_hits = 0;
                }
            } else {
                self.throttle_hits = 0;
            }

            if self.v_high_ok() {
                self.saw_high_v = true;
            }

            let now_th = now_ms();
            self.ceiling = self.run_thermal_step(now_th);

            // HARD_RED emergency current cut (Stage A OverVoltCut -> Stage B Min-Vote + soft ratchet / repeat lock)
            if self.batt.vbat_mv >= self.eff.hard_red {
                let eff_cap = self.effective_cap_ma();
                let cand = TwoStageArbiter::build_hard_red_cut(
                    self.batt.charge_type,
                    self.batt.discharging,
                    ibat_ibus,
                    BusMa(self.target_current),
                    BusMa(self.last_written_ma),
                );
                let dec = TwoStageArbiter::arbitrate(
                    cand,
                    StageBVotes {
                        cap: Some(BusMa(eff_cap.max(300))),
                        thermal: Some(BusMa(self.ceiling.max(300))),
                        pps_env: None,
                        kernel_safety,
                    },
                    BusMa(self.last_written_ma),
                );
                self.target_current = if dec.win_voter == VoteSource::KernelSafety {
                    dec.target.0.max(0)
                } else {
                    dec.target.0.max(300).min(eff_cap.max(300))
                };
                if !self.write_current(self.target_current, false) {
                    continue;
                }
                let permanent_cv = self.cv_only && self.batt.ui_soc >= self.cfg.soc_cv_only;
                let locked_now = self.pid.latch_hard_red_soft_cap(
                    BusMa(self.target_current),
                    permanent_cv,
                    now_th,
                );
                self.note_win_voter(dec.win_voter, BusMa(self.target_current), true);
                log_line(&format!(
                    "HARD_RED vbat={} red={} ibat={} -> target={} win={} ep={} lock={} (raise frozen)",
                    self.batt.vbat_mv,
                    self.eff.hard_red,
                    self.batt.ibat_ma,
                    self.target_current,
                    dec.win_voter.as_str(),
                    self.pid.hard_red_episodes,
                    u8::from(self.pid.soft_cap_locked)
                ));
                self.csv_row("HARD_RED");
                if locked_now {
                    log_line(&format!(
                        "SOFT_CAP_LOCKED cap={}mA episodes={} -> hold platform until unplug/proto_switch",
                        self.pid.soft_cap_ma.map(|c| c.0).unwrap_or(self.target_current),
                        self.pid.hard_red_episodes
                    ));
                    self.csv_row("SOFT_CAP_LOCK");
                }
                self.write_state_file();
                sleep_interruptible(500);
                continue;
            }
            if self.pid.freeze_raise && self.batt.vbat_mv < self.eff.warn {
                self.pid.freeze_raise = false;
                log_line(&format!("unfreeze raise, vbat={}", self.batt.vbat_mv));
            }

            // BUS_DROP time-debounced detection (>= 3500ms low VBUS)
            let mut drop_now = false;
            if self.renegotiate_until_ms == 0 || now_th >= self.renegotiate_until_ms {
                self.renegotiate_until_ms = 0;
                let check_drop = (!self.cv_only && self.target_current > 1200)
                    || (self.cv_only && self.target_current > 2000);
                let drop_lo = check_drop
                    && if self.batt.charge_type == 8 {
                        self.batt.wired_vbus_mv < 5500
                    } else {
                        self.batt.wired_vbus_mv < 6000 && self.saw_high_v
                    };
                if drop_lo {
                    if self.drop_lo_since_ms == 0 {
                        self.drop_lo_since_ms = now_th;
                    } else if now_th.saturating_sub(self.drop_lo_since_ms) >= 3500 {
                        drop_now = true;
                    }
                } else {
                    self.drop_lo_since_ms = 0;
                }
            } else {
                self.drop_lo_since_ms = 0;
                if self.gate_log_ms == 0 || now_th.saturating_sub(self.gate_log_ms) >= 60_000 {
                    self.gate_log_ms = now_th;
                    log_line(&format!(
                        "DROP_GATE closed now={} until={} vbus={}",
                        now_th, self.renegotiate_until_ms, self.batt.wired_vbus_mv
                    ));
                }
            }
            if drop_now && !self.dropped_to_5v {
                self.drop_lo_since_ms = 0;
                self.drop_count += 1;
                self.last_drop_ms = now_th;
                self.drop_soc_ref = self.batt.ui_soc;
                self.drop_temp_ref = self.batt.batt_temp;
                log_line(&format!(
                    "BUS_DROP high->5V at type={} soc={} temp={} vbus={} count={} -> RELEASE_ALL(keep_thermal)",
                    self.batt.charge_type,
                    self.batt.ui_soc,
                    self.batt.batt_temp,
                    self.batt.wired_vbus_mv,
                    self.drop_count
                ));
                self.csv_row("BUS_DROP");
                self.release_and_sync_proto("keep_thermal");
                self.write_state_file();
                sleep_interruptible(2000);
                continue;
            }

            // Dual-condition gentle full-charge termination (Scheme A unified ibat_ibus + 30s CV tail fallback)
            match self.full_term.step(
                &self.cfg,
                &self.eff,
                self.cv_only,
                self.batt.ui_soc,
                self.batt.discharging,
                CellMv(self.batt.vbat_mv),
                ibat_ibus,
                now_th,
            ) {
                FullTermOutcome::Primary => {
                    log_line(&format!(
                        "TERMINATE soc={} ibat={} ibat_ibus={} term_curr={} -> release to stock",
                        self.batt.ui_soc, self.batt.ibat_ma, ibat_ibus.0, self.cfg.term_curr
                    ));
                    self.done_full = true;
                    self.release_and_sync_proto("full");
                    self.write_state_file();
                    continue;
                }
                FullTermOutcome::TailFallback { duration_ms } => {
                    log_line(&format!(
                        "TERMINATE_TAIL soc={} vbat={} ibat_ibus={} dur={}ms -> gentle handover to stock buck",
                        self.batt.ui_soc, self.batt.vbat_mv, ibat_ibus.0, duration_ms
                    ));
                    self.done_full = true;
                    self.release_and_sync_proto("full");
                    self.write_state_file();
                    continue;
                }
                FullTermOutcome::None => {}
            }

            if let Some(ks) = kernel_safety {
                if self.target_current > ks.0 {
                    self.target_current = ks.0.min(self.ceiling);
                    if !self.write_current(self.target_current, false) {
                        continue;
                    }
                    self.note_win_voter(
                        VoteSource::KernelSafety,
                        BusMa(self.target_current),
                        true,
                    );
                }
            }
            if self.target_current > self.ceiling {
                self.target_current = self.ceiling;
                if !self.write_current(self.target_current, false) {
                    continue;
                }
                self.note_win_voter(VoteSource::Thermal, BusMa(self.target_current), true);
                log_line(&format!(
                    "THERMAL t={} pred={} tgt={} ith={} ceiling={} target={}",
                    self.batt.batt_temp,
                    self.thermal.pred,
                    self.cfg.thermal_target,
                    self.thermal.ith_cur,
                    self.ceiling,
                    self.target_current
                ));
            }

            // EMERG over-volt_max step-down (Stage A OverVoltCut -> Stage B Min-Vote + soft ratchet)
            let now_pid = now_ms();
            let dt_ms = now_pid.saturating_sub(self.pid.last_ms).max(1) as i64;
            self.pid.last_ms = now_pid;
            let error = self.eff.setpoint - self.batt.vbat_mv;

            if self.batt.vbat_mv > self.eff.volt_max {
                let eff_cap = self.effective_cap_ma();
                let exceed = self.batt.vbat_mv - self.eff.volt_max;
                let (step_pct, cand) = TwoStageArbiter::build_emerg_cut(
                    self.batt.charge_type,
                    self.batt.discharging,
                    exceed,
                    ibat_ibus,
                    BusMa(self.target_current),
                    BusMa(self.last_written_ma),
                );
                let dec = TwoStageArbiter::arbitrate(
                    cand,
                    StageBVotes {
                        cap: Some(BusMa(eff_cap.max(300))),
                        thermal: Some(BusMa(self.ceiling.max(300))),
                        pps_env: None,
                        kernel_safety,
                    },
                    BusMa(self.last_written_ma),
                );
                self.target_current = if dec.win_voter == VoteSource::KernelSafety {
                    dec.target.0.max(0)
                } else {
                    dec.target.0.max(300)
                };
                let permanent_cv = self.cv_only && self.batt.ui_soc >= self.cfg.soc_cv_only;
                self.pid
                    .latch_overvolt_soft_cap(BusMa(self.target_current), permanent_cv);
                if !self.write_current(self.target_current, false) {
                    continue;
                }
                self.note_win_voter(dec.win_voter, BusMa(self.target_current), true);
                log_line(&format!(
                    "EMERG vbat={} vmax={} exceed={} mV step={} percent -> {} win={}",
                    self.batt.vbat_mv,
                    self.eff.volt_max,
                    exceed,
                    step_pct,
                    self.target_current,
                    dec.win_voter.as_str()
                ));
                self.csv_row("EMERG");
                self.write_state_file();
                sleep_interruptible(500);
                continue;
            }

            let v_high = self.v_high_ok();
            let cool_mode = self.batt.batt_temp < COOL_TEMP_MAX_01C;
            let was_ir_hold = self.pid.ir_drop_hold;
            let was_high_r = self.pid.high_r_mode;
            self.pid.observe_dynamics(
                &self.eff,
                &self.gauge,
                self.policy.cell_series.as_u8(),
                self.batt.vbat_mv,
                v_high,
                self.batt.led_on,
            );

            let pps_env = compute_pps_envelope_with_ctx(
                &self.eff,
                &self.gauge,
                self.batt.charge_type,
                self.batt.vbat_mv,
                ibat_ibus.0,
                self.batt.ui_soc,
                self.batt.discharging,
                v_high,
                PpsEnvContext {
                    led_on: self.batt.led_on,
                    cool_mode,
                    high_r_mode: self.pid.high_r_mode,
                    ir_drop_hold: self.pid.ir_drop_hold,
                    target_current: self.target_current,
                },
            );

            let eff_cap = self.effective_cap_ma();
            let out = self.pid.step_with_ctx(
                &self.cfg,
                &self.eff,
                &self.gauge,
                self.batt.charge_type,
                self.policy.cell_series.as_u8(),
                self.batt.vbat_mv,
                ibat_ibus.0,
                self.batt.ui_soc,
                self.batt.discharging,
                v_high,
                self.cv_only,
                eff_cap,
                self.ceiling,
                dt_ms,
                pps_env,
                self.target_current,
                self.last_written_ma,
                PidStepContext {
                    led_on: self.batt.led_on,
                    cool_mode,
                    kernel_safety,
                },
            );
            if !was_ir_hold && self.pid.ir_drop_hold {
                log_line(&format!(
                    "IR_DROP_HOLD vbat={} dv={} ibat={} di_ibus={} vbus={} -> coarse paused until >= {}",
                    self.batt.vbat_mv,
                    self.gauge.dv_mv,
                    self.batt.ibat_ma,
                    self.gauge.effective_di_ibus(self.policy.cell_series.as_u8(), v_high),
                    self.batt.wired_vbus_mv,
                    self.eff.warn
                ));
            }
            if !was_high_r && self.pid.high_r_mode {
                log_line(&format!(
                    "HIGH_R_MODE r_mohm={} vbat={} dv={} di_cell={} temp={} -> conservative ramp & early PPS buffer",
                    self.pid.last_r_mohm,
                    self.batt.vbat_mv,
                    self.gauge.dv_mv,
                    self.gauge.di_ma,
                    self.batt.batt_temp
                ));
                self.csv_row("HIGH_R_MODE");
            }
            self.target_current = out.target_current;
            if out.should_write && !self.write_current(self.target_current, false) {
                continue;
            }
            self.note_win_voter(out.win_voter, BusMa(self.target_current), out.should_write);
            self.write_state_file();
            self.csv_row(&format!(
                "adj={} err={} int={}",
                out.adjust, error, self.pid.integral
            ));

            let sleep_ms = if self.batt.vbat_mv >= self.eff.stop {
                200
            } else if self.batt.vbat_mv >= self.eff.warn {
                500
            } else {
                1000
            };
            sleep_interruptible(sleep_ms);
        }

        0
    }

    #[cfg(test)]
    pub(crate) fn test_policy(&self) -> &DevicePolicy {
        &self.policy
    }

    #[cfg(test)]
    pub(crate) fn test_eff(&self) -> EffThresholds {
        self.eff
    }

    #[cfg(test)]
    pub(crate) fn test_state_mut(
        &mut self,
    ) -> (
        &mut BatteryLog,
        &mut PidState,
        &mut GaugeTracker,
        &mut i64,
        &mut i64,
        &mut i64,
        &mut bool,
        &mut bool,
    ) {
        (
            &mut self.batt,
            &mut self.pid,
            &mut self.gauge,
            &mut self.target_current,
            &mut self.cap_current,
            &mut self.last_chgtype,
            &mut self.engaged,
            &mut self.cap_valid,
        )
    }

    #[cfg(test)]
    pub(crate) fn test_set_cv_only(&mut self) -> (bool, i64) {
        self.set_cv_only();
        (self.cv_only, self.target_current)
    }

    #[cfg(test)]
    pub(crate) fn test_set_initial_target(&mut self, now_t: u64) -> i64 {
        self.set_initial_target(now_t);
        self.target_current
    }

    #[cfg(test)]
    pub(crate) fn test_high_soc_ramp(&self) -> bool {
        self.high_soc_ramp
    }

    #[cfg(test)]
    pub(crate) fn test_write_state_file(&mut self) {
        self.write_state_file();
    }

    #[cfg(test)]
    pub(crate) fn test_record_failsafe_latch(&mut self, trip_ibus: i64) -> BusMa {
        self.failsafe_trip_ibus = trip_ibus;
        self.record_failsafe_latch()
    }

    #[cfg(test)]
    pub(crate) fn test_simulate_failsafe_recover(&mut self) {
        self.failsafe_latched = false;
        self.release_and_sync_proto("full");
    }

    #[cfg(test)]
    pub(crate) fn test_failsafe_memory(&self) -> (u8, Option<BusMa>, bool, i64) {
        (
            self.failsafe_trip_count,
            self.session_ovp_cap_ma,
            self.session_conservative_pps,
            self.effective_cap_ma(),
        )
    }

    #[cfg(test)]
    pub(crate) fn test_disarm_cleanup(&mut self) {
        self.cleanup_done = true;
    }
}

impl Drop for Controller {
    fn drop(&mut self) {
        self.cleanup();
    }
}

pub fn run_controller(env: SysEnv) -> i32 {
    install_signal_handlers();
    let md = env.mod_dir.to_string_lossy().into_owned();
    let _lock = match InstanceLock::acquire(env.cvchg_lock_dir(), &md) {
        Some(l) => l,
        None => return 42,
    };
    let mut ctl = Controller::new(env);
    let rc = match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| ctl.run_loop())) {
        Ok(code) => code,
        Err(payload) => {
            let msg = if let Some(s) = payload.downcast_ref::<&str>() {
                (*s).to_string()
            } else if let Some(s) = payload.downcast_ref::<String>() {
                s.clone()
            } else {
                "unknown panic".to_string()
            };
            log_line(&format!("CONTROLLER_PANIC: {} -> emergency cleanup", msg));
            1
        }
    };
    ctl.cleanup();
    rc
}
