// SPDX-License-Identifier: GPL-2.0-only
// Thin I/O shell for the charging controller: samples sysfs into `TickObs`, delegates all
// decision logic to the pure `ControlEngine::step_tick()`, and executes emitted `TickAction`s.
// Architecture inspired by mingzun09/op13-cvchg (GPL-2.0-only).

pub mod arbiter;
pub mod engine;
pub mod pid;
#[cfg(test)]
mod replay;
#[cfg(test)]
mod sim;
pub mod thermal;
pub mod thresholds;

use std::fs::{self, File, OpenOptions};
use std::io::Write;
use std::path::PathBuf;
use std::process::Command;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::Duration;

use crate::config::load_config_and_policy;
use crate::device::{PlatformCaps, ProtoDisableMode};
use crate::sys::{
    classify_module_argv, clear_all_forces, clear_control_forces, clear_kernel_hooks, cv_set,
    cvchg_loaded, epoch_secs, epoch_secs_f64, find_cmd, format_hms, ht_hold_clear, ht_hold_exists,
    ht_hold_set, is_valid_cell_vbat_mv, mmi_restore, now_ms, parse_kernel_bool, pid_alive,
    plc_bypass_status, read_adapter_imax, read_battery_log, read_num_val, read_proc_argv,
    read_trimmed, set_disable_node, shell_temp_inject_active, shell_temp_inject_clear,
    shell_temp_inject_set, sync_plc_force_buck, sync_protocol_disables, vset, write_atomic,
    BatteryLog, SysEnv,
};
#[cfg(test)]
use crate::units::BusMa;

#[cfg(test)]
pub use arbiter::{CandidateKind, StageACandidate, StageBVotes, TwoStageArbiter, VoteSource};
pub use engine::{
    ControlEngine, CsvRowData, HealthSample, HookIntent, ReleaseMode, StartupObs, TickAction,
    TickObs,
};
#[cfg(test)]
pub use engine::{compute_failsafe_derate_cap, post_timer_reset_target, FAILSAFE_MAX_TRIPS};
#[cfg(test)]
pub use pid::{
    compute_pps_envelope, compute_pps_envelope_with_ctx, GaugeTracker, PidState, PidStepContext,
    PpsEnvContext, COOL_TEMP_MAX_01C, HARD_RED_LOCK_EPISODES, HARD_RED_REPEAT_WINDOW_MS,
    HIGH_R_COARSE_CAP_MA, HIGH_SOC_GENTLE_COARSE_CAP_MA, LOW_TEMP_HOLD_01C, LOW_TEMP_RESUME_01C,
    PPS_HOLD_MAX_MS, PPS_PRE_WARN_HIGH_R_MARGIN_MV, PPS_PRE_WARN_MARGIN_MV, PPS_RAMP_SETTLE_MS,
    WIDE_R_MIN_DI_MA, WIDE_R_MOHM_THRESH,
};
#[cfg(test)]
pub use thermal::{thermal_anti_windup_margin, ThermalState};
pub use thresholds::{
    effective_temp_bounds, file_meta_sig, parse_warm_stat, read_effective_temp_bounds,
    read_kernel_safety, read_warm_stat,
};
#[cfg(test)]
pub use thresholds::{
    compute_eff_thresholds, compute_eff_thresholds_full, compute_eff_thresholds_with_ladder,
    effective_temp_bounds_for_proto, eval_timer_reset_throttle, ibat_to_ibus_ma, need_ladder_hook,
    parse_kernel_safety_votes, should_conservative_engage, timer_reset_floor,
    timer_reset_peak_drop_req, EffThresholds, FullTermOutcome, FullTermTracker,
    KernelSafetyShadowTracker, SustainedPeakTracker, PPS_SAFE_CLAMP_NO_LADDER_MV,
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
    engine: ControlEngine,
    conf_meta: Option<(i64, i64, u64)>,
    log_csv: PathBuf,
    csv_file: Option<File>,

    // Hardware I/O state mirrored exclusively by the thin shell
    vooc_temp_disabled: bool,
    full_hook_on: bool,
    ladder_hook_on: bool,
    warm_hook_on: bool,
    pdo_hook_on: bool,
    shell_inject_on: bool,
    shell_inject_val_last: i64,
    ladder_mv_last: i64,
    ladder_fail_logged: bool,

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
        let (cfg, policy) = load_config_and_policy(&env);
        let caps = PlatformCaps::probe(&env);
        let loaded = cvchg_loaded(&env);
        let (engine, init_logs) = ControlEngine::new(cfg, policy, caps, loaded);
        for line in init_logs {
            log_line(&line);
        }

        Self {
            env,
            engine,
            conf_meta,
            log_csv,
            csv_file: None,
            vooc_temp_disabled: false,
            full_hook_on: false,
            ladder_hook_on: false,
            warm_hook_on: false,
            pdo_hook_on: false,
            shell_inject_on: false,
            shell_inject_val_last: 0,
            ladder_mv_last: 0,
            ladder_fail_logged: false,
            last_thermal_line: String::new(),
            last_state_line: String::new(),
            cleanup_done: false,
        }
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

    fn write_csv_row(&mut self, row: &CsvRowData) {
        let line = format!(
            "{},{},{},{},{},{},{},{},{}\n",
            epoch_secs_f64(),
            row.soc,
            row.vbat_mv,
            row.ibat_ma,
            row.temp01,
            row.vbus_mv,
            row.chgtype,
            row.target_ma,
            row.note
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
        let ts = self.engine.thermal_snapshot();
        let line = format!("{} {} {} {}", ts.temp01, ts.pred, ts.ith_cur, ts.ceil);
        let path = self.env.thermal_file();
        if line == self.last_thermal_line && path.is_file() {
            return;
        }
        if write_atomic(&path, &format!("{}\n", line), 0o644, false).is_ok() {
            self.last_thermal_line = line;
        }
    }

    fn write_state_file(&mut self) {
        let st = self.engine.state_snapshot();
        let csv_base = if self.log_csv.is_file() {
            self.log_csv
                .file_name()
                .and_then(|s| s.to_str())
                .unwrap_or("")
                .to_string()
        } else {
            String::new()
        };
        let sig = format!(
            "{}|{}|{}|{}|{}|{}|{}|{}|{}|{}",
            st.phase,
            u8::from(st.engaged),
            u8::from(st.cv_only),
            st.target_ma,
            st.ceiling_ma,
            st.thermal_pred,
            st.timer_count,
            st.drop_count,
            st.proto_replug_mask,
            csv_base
        );
        let path = self.env.state_file();
        if sig == self.last_state_line && path.is_file() {
            return;
        }
        let body = format!(
            "PHASE={}\nENGAGED={}\nCV_ONLY={}\nTARGET_MA={}\nCEILING_MA={}\nTHERMAL_PRED={}\nTIMER_COUNT={}\nDROP_COUNT={}\nPROTO_REPLUG_MASK={}\nCSV_FILE={}\n",
            st.phase,
            u8::from(st.engaged),
            u8::from(st.cv_only),
            st.target_ma,
            st.ceiling_ma,
            st.thermal_pred,
            st.timer_count,
            st.drop_count,
            st.proto_replug_mask,
            csv_base
        );
        if write_atomic(&path, &body, 0o644, false).is_ok() {
            self.last_state_line = sig;
        }
    }

    pub(crate) fn reload_conf_if_changed(&mut self) {
        let cur_meta = file_meta_sig(&self.env.conf_path);
        if cur_meta == self.conf_meta {
            return;
        }
        self.conf_meta = cur_meta;
        let (cfg, new_policy) = load_config_and_policy(&self.env);
        let loaded = cvchg_loaded(&self.env);
        let actions = self
            .engine
            .apply_config_update(cfg, new_policy, now_ms(), loaded);
        self.execute_actions(actions);
    }

    fn check_nodes(&mut self) -> bool {
        self.engine.caps = PlatformCaps::probe(&self.env);
        if let Err(reason) = self.engine.caps.check_support(&self.env.vot_dir) {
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

    fn fetch_valid_batt(&self) -> Option<BatteryLog> {
        let b = read_battery_log(&self.env)?;
        if !is_valid_cell_vbat_mv(b.vbat_mv) {
            log_line(&format!(
                "ABNORMAL_VBAT vbat_mv={} (expected single-cell 2500..5200mV)",
                b.vbat_mv
            ));
            return None;
        }
        if !(-200..=800).contains(&b.batt_temp)
            || !(0..=100).contains(&b.ui_soc)
            || (b.wired_online != 0 && b.wired_online != 1)
        {
            return None;
        }
        Some(b)
    }

    fn read_usb_online(&self) -> Option<bool> {
        match read_trimmed(&self.env.usb_online_file).as_deref() {
            Some("1") => Some(true),
            Some("0") => Some(false),
            _ => None,
        }
    }

    fn sample_tick_obs(&self) -> TickObs {
        let usb_online = self.read_usb_online();
        let batt = self.fetch_valid_batt();
        let now = now_ms();
        let (adapter_power, cpa_power, adapter_imax, kernel_safety) = if let Some(ref b) = batt {
            let adp = read_num_val(&self.env.adp_file);
            let cpa = read_num_val(&self.env.cpa_file);
            let aimax = if b.charge_type == 15 {
                read_adapter_imax(&self.env)
            } else {
                0
            };
            let ks = if self.engine.caps.supports_proto(b.charge_type) {
                read_kernel_safety(&self.env, b.charge_type)
            } else {
                Default::default()
            };
            (adp, cpa, aimax, ks)
        } else {
            (0, 0, 0, Default::default())
        };
        let (plc_on, plc_status) = plc_bypass_status(&self.env);
        let health = if self.engine.needs_health_check(now) {
            Some(HealthSample {
                puc_stat: read_trimmed(&self.env.cvchg_param_dir.join("puc_stat")),
                warm_stat_raw: read_trimmed(&self.env.cvchg_param_dir.join("warm_stat")),
                pdo_stat: read_trimmed(&self.env.cvchg_param_dir.join("pdo_stat")),
                ladder_hook_on: self.ladder_hook_on,
                full_hook_on: self.full_hook_on,
                warm_hook_on: self.warm_hook_on,
                pdo_hook_on: self.pdo_hook_on,
                shell_inject_on: self.shell_inject_on,
            })
        } else {
            None
        };
        TickObs {
            now_ms: now,
            dry_run: self.env.dry_run,
            usb_online,
            batt,
            adapter_power,
            cpa_power,
            adapter_imax,
            warm_stat: read_warm_stat(&self.env),
            cvchg_loaded: cvchg_loaded(&self.env),
            plc_on,
            plc_status,
            ht_hold_exists: ht_hold_exists(&self.env),
            kernel_safety,
            health,
        }
    }

    fn apply_protocol_switches(&self) {
        let _ = sync_protocol_disables(
            &self.env,
            self.engine.cfg.ufcs_enable,
            self.engine.cfg.vooc_enable,
            self.engine.cfg.pps_enable,
        );
        let _ = sync_plc_force_buck(&self.env, self.engine.cfg.bypass_force_buck == 1);
    }

    fn restore_vooc_temp_disable(&mut self) {
        if self.vooc_temp_disabled {
            self.vooc_temp_disabled = false;
            if !self.engine.high_temp_hold {
                self.apply_protocol_switches();
            } else {
                let _ = set_disable_node(&self.env, "VOOC_DISABLE", 0);
            }
        }
    }

    fn clear_hooks_and_shell_io(&mut self) {
        clear_kernel_hooks(&self.env);
        shell_temp_inject_clear(&self.env);
        self.full_hook_on = false;
        self.ladder_hook_on = false;
        self.warm_hook_on = false;
        self.pdo_hook_on = false;
        self.shell_inject_on = false;
        self.shell_inject_val_last = 0;
    }

    fn apply_forces_io(&mut self) -> bool {
        let vot = &self.env.vot_dir;
        let mut ok = true;
        if !vset(&self.env, &vot.join("COOL_DOWN/force_val"), "0") {
            ok = false;
        }
        if !vset(&self.env, &vot.join("COOL_DOWN/force_active"), "1") {
            ok = false;
        }
        if !vset(
            &self.env,
            &vot.join("FV_MAX/force_val"),
            &self.engine.cfg.fv_target.to_string(),
        ) {
            ok = false;
        }
        if !vset(&self.env, &vot.join("FV_MAX/force_active"), "1") {
            ok = false;
        }
        if self.engine.caps.has_gauge_update {
            if !vset(
                &self.env,
                &vot.join("GAUGE_UPDATE/force_val"),
                &self.engine.cfg.gauge_rate.to_string(),
            ) {
                ok = false;
            }
            if !vset(&self.env, &vot.join("GAUGE_UPDATE/force_active"), "1") {
                ok = false;
            }
        }
        self.apply_protocol_switches();
        if !ok {
            self.engine.mark_write_fail();
        }
        ok
    }

    fn write_current_io(&mut self, proto: i64, val_ma: i64, force_wr: bool, ufcs_dedup: bool) -> bool {
        if proto == 15 && ufcs_dedup && !force_wr {
            if self.env.dry_run {
                return true;
            }
            if read_trimmed(&self.env.vot_dir.join("UFCS_CURR/force_active")).as_deref()
                == Some("1")
            {
                return true;
            }
        }
        let val = val_ma / self.engine.cfg.votable_div.max(1);
        let val_s = val.to_string();
        let node = match proto {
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
            log_line(&format!("WRITE_FAIL chgtype={} val={}", proto, val));
            self.engine.mark_write_fail();
            return false;
        }
        true
    }

    fn release_forces_io(&mut self, mode: ReleaseMode, clear_proto_disables: bool, sync_proto: bool) {
        self.clear_hooks_and_shell_io();
        self.ladder_mv_last = 0;
        self.ladder_fail_logged = false;

        log_line(&format!(
            "RELEASE_ALL forces (mode={} proto_dis={})",
            mode.as_str(),
            if clear_proto_disables { "clear" } else { "keep" }
        ));
        let keep_chg = mode == ReleaseMode::KeepChgDisable;
        if clear_proto_disables {
            clear_all_forces(&self.env, keep_chg);
        } else {
            clear_control_forces(&self.env, keep_chg);
        }
        let _ = fs::remove_file(self.env.thermal_file());
        self.last_thermal_line.clear();
        if sync_proto {
            self.apply_protocol_switches();
        }
    }

    fn sync_kernel_hooks_io(&mut self, hi: &HookIntent) {
        // full_hook
        let fh_path = self.env.cvchg_param_dir.join("full_hook");
        if fh_path.exists() {
            let cur_fh = parse_kernel_bool(&read_trimmed(&fh_path).unwrap_or_default());
            if hi.want_full {
                if (!self.full_hook_on || !cur_fh) && cv_set(&self.env, "full_hook", "1") {
                    self.full_hook_on = true;
                    log_line(&format!(
                        "FULL_HOOK on type={} max_temp={} (kernel full-vote suppressed)",
                        hi.charge_type, hi.temp_bounds.full_hook_max.0
                    ));
                }
            } else if self.full_hook_on || cur_fh {
                let _ = cv_set(&self.env, "full_hook", "0");
                self.full_hook_on = false;
                log_line(&format!(
                    "FULL_HOOK off engaged={} temp={} type={} fs={} cfg={}",
                    u8::from(hi.engaged),
                    hi.batt_temp,
                    hi.charge_type,
                    u8::from(hi.failsafe_latched),
                    hi.cfg_full_hook_enable
                ));
            }
        } else {
            self.full_hook_on = false;
        }

        // ladder_hook & ladder_vbat
        let lh_path = self.env.cvchg_param_dir.join("ladder_hook");
        if lh_path.exists() {
            let cur_lh = parse_kernel_bool(&read_trimmed(&lh_path).unwrap_or_default());
            if hi.want_ladder {
                let lmv = hi.ladder_mv;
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
                            hi.charge_type, lmv, hi.eff_setpoint, hi.no_ladder_clamp_mv
                        ));
                        if let Some(ps) = read_trimmed(&self.env.cvchg_param_dir.join("puc_stat")) {
                            let h_acts = self.engine.apply_ladder_health(&ps, self.ladder_hook_on);
                            self.execute_actions(h_acts);
                        }
                    } else if !self.ladder_fail_logged {
                        self.ladder_fail_logged = true;
                        log_line(&format!("LADDER_HOOK on FAILED type={}", hi.charge_type));
                    }
                }
            } else if self.ladder_hook_on || cur_lh {
                let _ = cv_set(&self.env, "ladder_hook", "0");
                self.ladder_hook_on = false;
                log_line(&format!(
                    "LADDER_HOOK off engaged={} temp={} type={} fs={} cfg={} sp={} dead={}",
                    u8::from(hi.engaged),
                    hi.batt_temp,
                    hi.charge_type,
                    u8::from(hi.failsafe_latched),
                    hi.cfg_ladder_hook_enable,
                    hi.eff_setpoint,
                    u8::from(hi.ladder_dead)
                ));
            }
        } else {
            self.ladder_hook_on = false;
        }

        // warm_hook
        let wh_path = self.env.cvchg_param_dir.join("warm_hook");
        if wh_path.exists() {
            let cur_wh = parse_kernel_bool(&read_trimmed(&wh_path).unwrap_or_default());
            if hi.want_warm {
                if (!self.warm_hook_on || !cur_wh) && cv_set(&self.env, "warm_hook", "1") {
                    self.warm_hook_on = true;
                    log_line(&format!(
                        "WARM_HOOK on type={} temp={} target={}",
                        hi.charge_type, hi.batt_temp, hi.temp_bounds.engage_max.0
                    ));
                }
            } else if self.warm_hook_on || cur_wh {
                let _ = cv_set(&self.env, "warm_hook", "0");
                self.warm_hook_on = false;
                log_line(&format!(
                    "WARM_HOOK off online={} temp={} type={} fs={} full={}",
                    hi.wired_online,
                    hi.batt_temp,
                    hi.charge_type,
                    u8::from(hi.failsafe_latched),
                    u8::from(hi.done_full)
                ));
            }
        } else {
            self.warm_hook_on = false;
        }

        // pdo_hook (UFCS only)
        let ph_path = self.env.cvchg_param_dir.join("pdo_hook");
        if ph_path.exists() {
            let cur_ph = parse_kernel_bool(&read_trimmed(&ph_path).unwrap_or_default());
            if hi.want_pdo {
                if (!self.pdo_hook_on || !cur_ph) && cv_set(&self.env, "pdo_hook", "1") {
                    self.pdo_hook_on = true;
                    log_line(&format!(
                        "PDO_HOOK on type={} (ADSP ufcs_power_ready timeout auto-recovery)",
                        hi.charge_type
                    ));
                }
            } else if self.pdo_hook_on || cur_ph {
                let _ = cv_set(&self.env, "pdo_hook", "0");
                self.pdo_hook_on = false;
                log_line(&format!(
                    "PDO_HOOK off engaged={} temp={} type={} fs={}",
                    u8::from(hi.engaged),
                    hi.batt_temp,
                    hi.charge_type,
                    u8::from(hi.failsafe_latched)
                ));
            }
        } else {
            self.pdo_hook_on = false;
        }

        // shell_back injection
        if hi.want_shell_inject {
            if !self.shell_inject_on
                || hi.shell_inject_val != self.shell_inject_val_last
                || !shell_temp_inject_active(&self.env)
            {
                if let Some(tz) = shell_temp_inject_set(&self.env, hi.shell_inject_val) {
                    self.shell_inject_on = true;
                    self.shell_inject_val_last = hi.shell_inject_val;
                    log_line(&format!(
                        "SHELL_INJECT on val={} tz={} (shell_back emul_temp)",
                        hi.shell_inject_val,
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
                hi.cfg_shell_temp_inject,
                hi.wired_online,
                hi.batt_temp,
                hi.charge_type,
                u8::from(hi.failsafe_latched),
                u8::from(hi.done_full)
            ));
        }
    }

    fn run_timer_reset_io(&mut self, reason: &str) {
        log_line(&format!(
            "TIMER_RESET #{} start reason={} type={} soc={} temp={} vbat={} ibat={} peak_ibus={} tgt={} vbus={}",
            self.engine.timer_reset_count + 1,
            reason,
            self.engine.batt.charge_type,
            self.engine.batt.ui_soc,
            self.engine.batt.batt_temp,
            self.engine.batt.vbat_mv,
            self.engine.batt.ibat_ma,
            self.engine.peak_tracker.peak_ibus.0,
            self.engine.target_current,
            self.engine.batt.wired_vbus_mv
        ));
        self.write_csv_row(&CsvRowData {
            soc: self.engine.batt.ui_soc,
            vbat_mv: self.engine.batt.vbat_mv,
            ibat_ma: self.engine.batt.ibat_ma,
            temp01: self.engine.batt.batt_temp,
            vbus_mv: self.engine.batt.wired_vbus_mv,
            chgtype: self.engine.batt.charge_type,
            target_ma: self.engine.target_current,
            note: "TIMER_START".to_string(),
        });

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
        self.engine.last_written_ma = -1;

        if self.engine.cfg.vooc_enable == 1 {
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
            self.engine.last_timer_reset_ms = now_ms();
            let _ = mmi_restore(&self.env);
            self.restore_vooc_temp_disable();
            self.engine
                .thermal
                .reset_window(self.engine.batt.batt_temp, self.engine.last_timer_reset_ms);
            self.engine.pid.last_ms = now_ms();
            self.write_state_file();
            return;
        }

        let pulse_ms = self.engine.cfg.timer_reset_pulse_ms.clamp(1000, 5000) as u64;
        if !self.env.dry_run {
            sleep_interruptible(pulse_ms);
        }

        if !mmi_restore(&self.env) {
            log_line("TIMER_RESET write1 failed -> retry");
            if !mmi_restore(&self.env) {
                log_line("TIMER_RESET write1 retry failed -> write_fail");
                self.restore_vooc_temp_disable();
                self.engine.mark_write_fail();
                self.write_state_file();
                return;
            }
        }

        let mut poll = 0u32;
        let mut renego_ok = false;
        let mut latest_batt: Option<BatteryLog> = None;

        if !self.env.dry_run {
            while poll < 12 && !STOP_REQUESTED.load(Ordering::Relaxed) {
                sleep_interruptible(1000);
                poll += 1;
                if let Some(b) = self.fetch_valid_batt() {
                    let online = b.wired_online;
                    let ct = b.charge_type;
                    let vbus = b.wired_vbus_mv;
                    latest_batt = Some(b);
                    if online == 0 || ct == 14 {
                        break;
                    }
                    if self.engine.caps.supports_proto(ct)
                        && vbus > thresholds::high_v_mv(ct)
                    {
                        renego_ok = true;
                        break;
                    }
                }
            }
        } else {
            renego_ok = true;
        }

        self.restore_vooc_temp_disable();

        let now_end = now_ms();
        let loaded = cvchg_loaded(&self.env);
        let done_actions =
            self.engine
                .finish_timer_reset(latest_batt, now_end, renego_ok, pulse_ms, poll, loaded);
        self.execute_actions(done_actions);
    }

    fn execute_actions(&mut self, actions: Vec<TickAction>) {
        for act in actions {
            match act {
                TickAction::Log(msg) => log_line(&msg),
                TickAction::CsvRow(row) => self.write_csv_row(&row),
                TickAction::ApplyForces => {
                    if !self.apply_forces_io() {
                        break;
                    }
                }
                TickAction::WriteCurrent {
                    proto,
                    ma,
                    force,
                    ufcs_dedup,
                } => {
                    if !self.write_current_io(proto, ma, force, ufcs_dedup) {
                        break;
                    }
                }
                TickAction::ClearProtoCurr(prev) => {
                    let node = match prev {
                        8 => "PPS_CURR",
                        15 => "UFCS_CURR",
                        _ => continue,
                    };
                    if !vset(
                        &self.env,
                        &self.env.vot_dir.join(node).join("force_active"),
                        "0",
                    ) || !vset(
                        &self.env,
                        &self.env.vot_dir.join(node).join("force_val"),
                        "0",
                    ) {
                        self.engine.mark_write_fail();
                    }
                }
                TickAction::Release {
                    mode,
                    clear_proto_disables,
                    sync_proto,
                } => self.release_forces_io(mode, clear_proto_disables, sync_proto),
                TickAction::SyncProtoSwitches => self.apply_protocol_switches(),
                TickAction::SyncPlcForceBuck(on) => {
                    let _ = sync_plc_force_buck(&self.env, on);
                }
                TickAction::SetHtHold(on) => {
                    if on {
                        ht_hold_set(&self.env);
                    } else {
                        ht_hold_clear(&self.env);
                    }
                }
                TickAction::SetChgDisable => {
                    if !vset(&self.env, &self.env.vot_dir.join("CHG_DISABLE/force_val"), "1")
                        || !vset(
                            &self.env,
                            &self.env.vot_dir.join("CHG_DISABLE/force_active"),
                            "1",
                        )
                    {
                        self.engine.mark_write_fail();
                    }
                }
                TickAction::ClearChgDisable => {
                    if !vset(
                        &self.env,
                        &self.env.vot_dir.join("CHG_DISABLE/force_active"),
                        "0",
                    ) || !vset(&self.env, &self.env.vot_dir.join("CHG_DISABLE/force_val"), "0")
                    {
                        log_line("FAILSAFE recover write failed -> write_fail");
                        self.engine.on_clear_chg_disable_failed();
                        break;
                    }
                }
                TickAction::RearmGaugeUpdate(rate) => {
                    let _ = vset(
                        &self.env,
                        &self.env.vot_dir.join("GAUGE_UPDATE/force_active"),
                        "0",
                    );
                    if !vset(
                        &self.env,
                        &self.env.vot_dir.join("GAUGE_UPDATE/force_val"),
                        &rate.to_string(),
                    ) || !vset(
                        &self.env,
                        &self.env.vot_dir.join("GAUGE_UPDATE/force_active"),
                        "1",
                    ) {
                        self.engine.mark_write_fail();
                    }
                }
                TickAction::CheckAndRearmForces { proto, target_ma } => {
                    let cnode = match proto {
                        8 => "PPS_CURR",
                        15 => "UFCS_CURR",
                        _ => continue,
                    };
                    let fa_c = read_trimmed(&self.env.vot_dir.join(cnode).join("force_active"))
                        .unwrap_or_default();
                    let fa_cd = read_trimmed(&self.env.vot_dir.join("COOL_DOWN/force_active"))
                        .unwrap_or_default();
                    let fa_fv = read_trimmed(&self.env.vot_dir.join("FV_MAX/force_active"))
                        .unwrap_or_default();
                    if fa_c != "1" || fa_cd != "1" || fa_fv != "1" {
                        log_line(&format!(
                            "FORCE_REARM {}={} COOL_DOWN={} FV_MAX={} -> re-apply target={}",
                            cnode,
                            if fa_c.is_empty() { "?" } else { &fa_c },
                            if fa_cd.is_empty() { "?" } else { &fa_cd },
                            if fa_fv.is_empty() { "?" } else { &fa_fv },
                            target_ma
                        ));
                        self.apply_forces_io();
                        self.engine.last_written_ma = -1;
                        let _ = self.write_current_io(proto, target_ma, true, false);
                    }
                }
                TickAction::SyncKernelHooks(hi) => self.sync_kernel_hooks_io(&hi),
                TickAction::ClearKernelHooksAndShell => self.clear_hooks_and_shell_io(),
                TickAction::DisableLadderHook => {
                    let _ = cv_set(&self.env, "ladder_hook", "0");
                    self.ladder_hook_on = false;
                }
                TickAction::HotApplyFvTarget(fv) => {
                    if !vset(
                        &self.env,
                        &self.env.vot_dir.join("FV_MAX/force_val"),
                        &fv.to_string(),
                    ) || !vset(&self.env, &self.env.vot_dir.join("FV_MAX/force_active"), "1")
                    {
                        self.engine.mark_write_fail();
                    }
                }
                TickAction::HotApplyGaugeRate(rate) => {
                    if !vset(
                        &self.env,
                        &self.env.vot_dir.join("GAUGE_UPDATE/force_val"),
                        &rate.to_string(),
                    ) || !vset(
                        &self.env,
                        &self.env.vot_dir.join("GAUGE_UPDATE/force_active"),
                        "1",
                    ) {
                        self.engine.mark_write_fail();
                    }
                }
                TickAction::WriteThermalFile => self.write_thermal_file(),
                TickAction::WriteStateFile => self.write_state_file(),
                TickAction::TimerReset { reason } => {
                    self.run_timer_reset_io(reason);
                    break;
                }
            }
        }
    }

    fn cleanup(&mut self) {
        self.clear_hooks_and_shell_io();
        if self.cleanup_done {
            return;
        }
        self.cleanup_done = true;
        self.csv_file = None;
        log_line("CLEANUP");
        self.restore_vooc_temp_disable();
        if self.engine.preserve_chg_disable {
            self.release_forces_io(ReleaseMode::KeepChgDisable, true, false);
            self.engine.reset_state_for_release(ReleaseMode::KeepChgDisable);
        } else if self.engine.clean_unplug_exit && !self.engine.high_temp_hold {
            // Normal unplug exit: clear control nodes only so service's post-exit sync causes zero 1->0->1 glitch.
            self.release_forces_io(ReleaseMode::Full, false, false);
            self.engine.reset_state_for_release(ReleaseMode::Full);
        } else {
            self.release_forces_io(ReleaseMode::Full, true, false);
            self.engine.reset_state_for_release(ReleaseMode::Full);
        }
        let _ = fs::remove_file(self.env.thermal_file());
        let _ = fs::remove_file(self.env.state_file());
        self.last_thermal_line.clear();
        self.last_state_line.clear();
    }

    /// Thin I/O orchestrator loop: samples sysfs -> invokes pure `ControlEngine::step_tick()` ->
    /// executes emitted `TickAction`s -> sleeps `outcome.sleep_ms`.
    fn run_loop(&mut self) -> i32 {
        if !self.check_nodes() {
            log_line("NODE_CHECK failed -> exit");
            return 1;
        }
        self.compress_old_csvs();

        let _ = fs::write(
            &self.log_csv,
            format!(
                "epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n{},init,,,,,,,start series={}\n",
                epoch_secs_f64(),
                self.engine.policy.cell_series.as_str()
            ),
        );
        self.open_csv_handle();

        let (plc_on, plc_status) = plc_bypass_status(&self.env);
        let startup = StartupObs {
            now_ms: now_ms(),
            dry_run: self.env.dry_run,
            init_temp: read_battery_log(&self.env).map(|b| b.batt_temp),
            ht_hold_exists: ht_hold_exists(&self.env),
            plc_on,
            plc_status,
            warm_stat: read_warm_stat(&self.env),
        };
        let init_actions = self.engine.init_session(&startup);
        self.execute_actions(init_actions);

        while !STOP_REQUESTED.load(Ordering::Relaxed) {
            self.reload_conf_if_changed();
            let obs = self.sample_tick_obs();
            let outcome = self.engine.step_tick(&obs);
            self.execute_actions(outcome.actions);
            if let Some(code) = outcome.exit_code {
                return code;
            }
            if outcome.sleep_ms > 0 {
                sleep_interruptible(outcome.sleep_ms);
            }
        }

        0
    }

    // ---- Compatibility helpers for existing unit tests in src/rust/main.rs ----

    #[cfg(test)]
    pub(crate) fn handle_proto_switch(&mut self, now: u64) -> bool {
        let loaded = cvchg_loaded(&self.env);
        let ks = read_kernel_safety(&self.env, self.engine.batt.charge_type)
            .vote
            .map(|v| BusMa(v.limit.0.max(0)));
        let mut actions = Vec::new();
        let ok = self
            .engine
            .handle_proto_switch(&mut actions, now, loaded, ks);
        self.execute_actions(actions);
        ok && !self.engine.write_fail
    }

    #[cfg(test)]
    pub(crate) fn test_policy(&self) -> &crate::device::DevicePolicy {
        &self.engine.policy
    }

    #[cfg(test)]
    pub(crate) fn test_eff(&self) -> EffThresholds {
        self.engine.eff
    }

    #[cfg(test)]
    #[allow(clippy::type_complexity)]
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
            &mut self.engine.batt,
            &mut self.engine.pid,
            &mut self.engine.gauge,
            &mut self.engine.target_current,
            &mut self.engine.cap_current,
            &mut self.engine.last_chgtype,
            &mut self.engine.engaged,
            &mut self.engine.cap_valid,
        )
    }

    #[cfg(test)]
    pub(crate) fn test_set_cv_only(&mut self) -> (bool, i64) {
        let mut actions = Vec::new();
        self.engine.set_cv_only(&mut actions);
        self.execute_actions(actions);
        (self.engine.cv_only, self.engine.target_current)
    }

    #[cfg(test)]
    pub(crate) fn test_set_initial_target(&mut self, now_t: u64) -> i64 {
        let ks = read_kernel_safety(&self.env, self.engine.batt.charge_type)
            .vote
            .map(|v| BusMa(v.limit.0.max(0)));
        let mut actions = Vec::new();
        self.engine.set_initial_target(&mut actions, now_t, ks);
        self.execute_actions(actions);
        self.engine.target_current
    }

    #[cfg(test)]
    pub(crate) fn test_high_soc_ramp(&self) -> bool {
        self.engine.high_soc_ramp
    }

    #[cfg(test)]
    pub(crate) fn test_write_state_file(&mut self) {
        self.write_state_file();
    }

    #[cfg(test)]
    pub(crate) fn test_record_failsafe_latch(&mut self, trip_ibus: i64) -> BusMa {
        self.engine.failsafe_trip_ibus = trip_ibus;
        self.engine.record_failsafe_latch()
    }

    #[cfg(test)]
    pub(crate) fn test_simulate_failsafe_recover(&mut self) {
        self.engine.failsafe_latched = false;
        self.release_forces_io(ReleaseMode::Full, false, true);
        self.engine.reset_state_for_release(ReleaseMode::Full);
    }

    #[cfg(test)]
    pub(crate) fn test_failsafe_memory(&self) -> (u8, Option<BusMa>, bool, i64) {
        (
            self.engine.failsafe_trip_count,
            self.engine.session_ovp_cap_ma,
            self.engine.session_conservative_pps,
            self.engine.effective_cap_ma(),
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
