// SPDX-License-Identifier: GPL-2.0-only
// Thin declarative I/O shell: samples sysfs into `TickObs`, runs pure `ControlEngine::step_tick()`,
// and reconciles `DesiredHw` idempotently against Oplus votables, kernel hooks & state files.
// Architecture inspired by mingzun09/op13-cvchg (GPL-2.0-only).

pub mod arbiter;
pub mod engine;
pub mod pid;
pub mod proto;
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
    classify_module_argv, clear_all_forces, clear_control_forces, clear_kernel_hooks_opts, cv_set,
    cvchg_loaded, epoch_secs, epoch_secs_f64, find_cmd, format_hms, ht_hold_clear, ht_hold_exists,
    ht_hold_set, is_valid_cell_vbat_mv, mmi_restore, now_ms, parse_kernel_bool, pid_alive,
    plc_bypass_status, read_adapter_imax, read_battery_log, read_num_val, read_proc_argv,
    read_trimmed, set_disable_node, shell_temp_inject_active, shell_temp_inject_clear,
    shell_temp_inject_set, sync_plc_force_buck, sync_protocol_disables, vset, write_atomic,
    BatteryLog, SysEnv,
};
use crate::units::BusMa;

#[cfg(test)]
pub use arbiter::{CandidateKind, StageACandidate, StageBVotes, TwoStageArbiter, VoteSource};
pub use engine::{
    ControlEngine, ControlOut, CsvRowData, DesiredHooks, DesiredHw, HealthSample, StartupObs,
    TickEvent, TickObs, TickOutput, SHELL_GATE_ON_01C, SHELL_GATE_SVOOC_ON_01C,
};
#[cfg(test)]
pub use engine::{
    compute_failsafe_derate_cap, post_timer_reset_target, ChargePhase, CvStage,
    ADSP_VOOC_RATCHET_SOC, FAILSAFE_MAX_TRIPS, SHELL_GATE_OFF_01C, SHELL_GATE_SVOOC_OFF_01C,
};
#[cfg(test)]
pub use pid::{
    cp_vbus_headroom_bounds, is_cp_vbus_in_11v_band, GaugeTracker, HwTripDetector, HwTripObs,
    PidState, RegInput, COOL_TEMP_MAX_01C, HARD_RED_LOCK_EPISODES, HARD_RED_REPEAT_WINDOW_MS,
    HIGH_R_COARSE_CAP_MA, HIGH_SOC_GENTLE_COARSE_CAP_MA, LOW_TEMP_HOLD_01C, LOW_TEMP_RESUME_01C,
    WIDE_R_MIN_DI_MA, WIDE_R_MOHM_THRESH,
};
pub use proto::CurrentActuator;
#[cfg(test)]
pub use proto::{
    compute_pps_envelope, FastProto, PpsEnvContext, PpsEnvInput, PpsVbusFloorGuard,
    TimerResetStrategy, PPS_FLOOR_RELIEF_OFFSET_CELL_MA, PPS_HOLD_MAX_MS,
    PPS_KERNEL_DEADBAND_CELL_MA, PPS_PRE_WARN_HIGH_R_MARGIN_MV, PPS_PRE_WARN_MARGIN_MV,
    PPS_RAMP_SETTLE_MS, PPS_STOP_BRAKE_CELL_MA, PPS_VBUS_FLOOR_DROP_RESET_MV,
    PPS_VBUS_FLOOR_HOLD_MS, PPS_VBUS_FLOOR_MARGIN_MV,
};
use proto::TimerResetStrategy as TrStrategy;
#[cfg(test)]
pub use thermal::{thermal_anti_windup_margin, TfgGuardState, ThermalInput, ThermalState};
pub use thresholds::{
    effective_temp_bounds_with_svooc, file_meta_sig, parse_svooc_stat, parse_warm_stat,
    read_effective_temp_bounds, read_kernel_safety, read_svooc_stat, read_tfg_stat,
    read_warm_stat, timer_reset_poll_should_break,
};
#[cfg(test)]
pub use thresholds::{
    compute_eff_thresholds, compute_eff_thresholds_full, compute_eff_thresholds_with_ladder,
    effective_temp_bounds, effective_temp_bounds_for_proto, eval_timer_reset_throttle,
    ibat_to_ibus_ma, need_ladder_hook, parse_kernel_safety_votes, parse_tfg_stat,
    should_conservative_engage, timer_reset_floor, timer_reset_peak_drop_req, EffThresholds,
    FullTermOutcome, FullTermSample, FullTermTracker, KernelSafetyShadowTracker,
    SustainedPeakTracker, PPS_SAFE_CLAMP_NO_LADDER_MV, SUSTAINED_PEAK_WINDOW_MS,
};

use proto::FastProto as ActiveProto;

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

fn install_signal_handlers() {
    STOP_REQUESTED.store(false, Ordering::SeqCst);
    #[cfg(target_os = "linux")]
    unsafe {
        signal(1, SIG_IGN);
        signal(13, SIG_IGN);
        signal(2, handle_signal as *const () as usize);
        signal(15, handle_signal as *const () as usize);
    }
}

/// Outcome of one post-reset Timer Reset renegotiation poll frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum TimerResetPoll {
    Continue,
    Renegotiated,
    CompetingProto,
}

/// Pure predicate for Stage 2 of AP-SVOOC `VOOC_DISABLE` soft exit:
/// ensures `oplus_vooc_fastchg_exit` AND 3.0s delayed `oplus_vooc_check_charger_out_work`
/// have both completed (`charge_type != 14 && vbus < 6000 mV`).
pub(crate) const fn svooc_tr_exit_ready(ct: i64, vbus: i64) -> bool {
    ct != ActiveProto::Svooc.chgtype() && vbus < 6000
}

/// Pure symmetric evaluator for post-reset polling (renegotiation & competing CPA crosstalk).
/// - UFCS (`MmiPulse`): crosstalk is SVOOC(`14`); renegotiated when supported non-crosstalk fast proto > 6500mV.
/// - SVOOC (`VoocDisableCycle`): crosstalk is UFCS(`15`) or PPS(`8`); renegotiated when `ct==14 && vbus>7000 && ap_seen>pre_ap_seen`.
pub(crate) fn eval_timer_reset_poll(
    tr_proto: ActiveProto,
    ct: i64,
    vbus: i64,
    ap_seen: i64,
    pre_ap_seen: i64,
    caps: &PlatformCaps,
) -> TimerResetPoll {
    if tr_proto.is_tr_crosstalk(ct) {
        return TimerResetPoll::CompetingProto;
    }
    let target_ok = match tr_proto.timer_reset_strategy() {
        TrStrategy::MmiPulse => ActiveProto::from_chgtype(ct).is_some_and(|p| {
            !tr_proto.is_tr_crosstalk(ct)
                && caps.supports_proto(ct)
                && vbus > p.tr_renegotiate_min_vbus_mv()
        }),
        TrStrategy::VoocDisableCycle => {
            ct == tr_proto.chgtype()
                && vbus > tr_proto.tr_renegotiate_min_vbus_mv()
                && ap_seen > pre_ap_seen
        }
        TrStrategy::None => false,
    };
    if target_ok {
        TimerResetPoll::Renegotiated
    } else {
        TimerResetPoll::Continue
    }
}

/// Check whether a `KernelParam` current actuator (e.g. `svooc_ibus_ma`) still holds
/// the value previously committed (`last_hw_ma`). Comparing against `last_hw_ma` rather
/// than the newly computed `bus_ma` avoids false `FORCE_REARM` logs whenever target steps
/// change on a 5-second watchdog boundary before the new value is written.
pub(crate) fn kernel_param_integrity_ok(last_hw_ma: i64, observed: Option<&str>) -> bool {
    if last_hw_ma <= 0 {
        return true;
    }
    let exp = last_hw_ma.to_string();
    observed == Some(exp.as_str())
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
                if let Some(v) = read_trimmed(&pid_file).filter(|s| !s.is_empty()) {
                    lp = v;
                    break;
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
                    log_line(&format!("STALE_LOCK pid={} alive but not cvchg (pid reused) -> reclaim", other_pid));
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
            log_line(&format!("LOCK_LOST to pid={}, exit", read_trimmed(&pid_file).unwrap_or_default()));
            return None;
        }
        Some(Self { dir, pid: my_pid })
    }
}

impl Drop for InstanceLock {
    fn drop(&mut self) {
        if read_trimmed(&self.dir.join("pid")).as_deref() == Some(&self.pid.to_string()) {
            let _ = fs::remove_dir_all(&self.dir);
        }
    }
}

fn log_line(msg: &str) {
    println!("[{}] {}", format_hms(), msg);
}

fn set_vot_pair(env: &SysEnv, node: &str, val: &str, active: &str) -> bool {
    let dir = env.vot_dir.join(node);
    vset(env, &dir.join("force_val"), val) && vset(env, &dir.join("force_active"), active)
}

fn clear_vot_pair(env: &SysEnv, node: &str) -> bool {
    let dir = env.vot_dir.join(node);
    vset(env, &dir.join("force_active"), "0") && vset(env, &dir.join("force_val"), "0")
}

fn vot_force_active_is_on(env: &SysEnv, node: &str) -> bool {
    read_trimmed(&env.vot_dir.join(node).join("force_active")).as_deref() == Some("1")
}

fn sync_bool_hook(env: &SysEnv, name: &str, want: bool, cached: &mut bool, tag: &str) {
    let path = env.cvchg_param_dir.join(name);
    if !path.exists() {
        *cached = false;
        return;
    }
    let cur = parse_kernel_bool(&read_trimmed(&path).unwrap_or_default());
    if want {
        if (!*cached || !cur) && cv_set(env, name, "1") {
            *cached = true;
            log_line(&format!("{} on", tag));
        }
    } else if *cached || cur {
        let _ = cv_set(env, name, "0");
        *cached = false;
        log_line(&format!("{} off", tag));
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum ReconcilerMode {
    #[default]
    Released,
    Active(ActiveProto),
    AdspAssist,
}

/// Idempotent hardware reconciler translating declarative `DesiredHw` into minimal sysfs writes.
#[derive(Default)]
struct HwReconciler {
    initialized: bool,
    mode: ReconcilerMode,
    forces_applied: bool,
    chg_disabled: bool,
    last_hw_ma: i64,
    last_fv: i64,
    last_gauge: i64,
    last_proto_switches: Option<(u8, u8, u8, u8)>,
    last_force_check_ms: u64,
    full_on: bool,
    ladder_on: bool,
    warm_on: bool,
    pdo_on: bool,
    svooc_full_on: bool,
    svooc_warm_on: bool,
    svooc_init_cap_ma: i64,
    shell_inject_val: Option<i64>,
    ladder_mv_last: i64,
    ladder_fail_logged: bool,
    warm_target_last: i64,
}

impl HwReconciler {
    fn sync_proto_switches(&mut self, env: &SysEnv, want: (u8, u8, u8, u8), force: bool) {
        if force || self.last_proto_switches != Some(want) {
            let _ = sync_protocol_disables(env, want.0, want.1, want.2);
            let _ = sync_plc_force_buck(env, want.3 == 1);
            self.last_proto_switches = Some(want);
        }
    }

    fn write_votable_curr(
        &mut self,
        env: &SysEnv,
        engine: &mut ControlEngine,
        node: &str,
        bus_ma: i64,
        force_write: bool,
        skip_if_unchanged_active: bool,
    ) -> bool {
        let skip = skip_if_unchanged_active
            && !force_write
            && bus_ma == self.last_hw_ma
            && (env.dry_run || vot_force_active_is_on(env, node));
        if !skip && (force_write || bus_ma != self.last_hw_ma) {
            let val = bus_ma / engine.cfg.votable_div.max(1);
            if !set_vot_pair(env, node, &val.to_string(), "1") {
                log_line(&format!("WRITE_FAIL {} val={}", node, val));
                engine.mark_write_fail();
                return false;
            }
            self.last_hw_ma = bus_ma;
        }
        true
    }

    fn clear_hooks(&mut self, env: &SysEnv, keep_svooc_init: bool) {
        clear_kernel_hooks_opts(env, keep_svooc_init);
        if !keep_svooc_init {
            self.svooc_init_cap_ma = 0;
        }
        shell_temp_inject_clear(env);
        self.full_on = false;
        self.ladder_on = false;
        self.warm_on = false;
        self.pdo_on = false;
        self.svooc_full_on = false;
        self.svooc_warm_on = false;
        self.shell_inject_val = None;
    }

    fn sync_hooks(&mut self, env: &SysEnv, h: DesiredHooks, engine: &mut ControlEngine) {
        sync_bool_hook(env, "full_hook", h.full, &mut self.full_on, "FULL_HOOK");

        let lh_path = env.cvchg_param_dir.join("ladder_hook");
        if lh_path.exists() {
            let cur_lh = parse_kernel_bool(&read_trimmed(&lh_path).unwrap_or_default());
            if h.ladder {
                if h.ladder_mv != self.ladder_mv_last
                    && cv_set(env, "ladder_vbat", &h.ladder_mv.to_string())
                {
                    self.ladder_mv_last = h.ladder_mv;
                    if self.ladder_on {
                        log_line(&format!("LADDER_MV={} hot-applied", h.ladder_mv));
                    }
                }
                if !self.ladder_on || !cur_lh {
                    if cv_set(env, "ladder_vbat", &h.ladder_mv.to_string())
                        && cv_set(env, "ladder_hook", "1")
                    {
                        self.ladder_mv_last = h.ladder_mv;
                        self.ladder_on = true;
                        self.ladder_fail_logged = false;
                        log_line(&format!("LADDER_HOOK on last_level={}", h.ladder_mv));
                        if let Some(ps) = read_trimmed(&env.cvchg_param_dir.join("puc_stat")) {
                            for ev in engine.apply_ladder_health(&ps, true) {
                                if let TickEvent::Log(m) = ev {
                                    log_line(&m);
                                }
                            }
                            if engine.active().is_some_and(|a| a.ladder_dead) {
                                let _ = cv_set(env, "ladder_hook", "0");
                                self.ladder_on = false;
                            }
                        }
                    } else if !self.ladder_fail_logged {
                        self.ladder_fail_logged = true;
                        log_line("LADDER_HOOK on FAILED");
                    }
                }
            } else if self.ladder_on || cur_lh {
                let _ = cv_set(env, "ladder_hook", "0");
                self.ladder_on = false;
                log_line("LADDER_HOOK off");
            }
        } else {
            self.ladder_on = false;
        }

        let warm_target_path = env.cvchg_param_dir.join("warm_target_temp");
        if warm_target_path.exists() {
            let warm_target = engine.policy.warm_target_temp.0;
            if self.warm_target_last != warm_target
                || read_num_val(&warm_target_path) != warm_target
            {
                if cv_set(env, "warm_target_temp", &warm_target.to_string()) {
                    self.warm_target_last = warm_target;
                    log_line(&format!("WARM_TARGET_TEMP={}", warm_target));
                }
            }
        }
        sync_bool_hook(env, "warm_hook", h.warm, &mut self.warm_on, "WARM_HOOK");
        sync_bool_hook(env, "pdo_hook", h.pdo, &mut self.pdo_on, "PDO_HOOK");
        sync_bool_hook(
            env,
            "svooc_full_hook",
            h.svooc_full,
            &mut self.svooc_full_on,
            "SVOOC_FULL_HOOK",
        );
        sync_bool_hook(
            env,
            "svooc_warm_hook",
            h.svooc_warm,
            &mut self.svooc_warm_on,
            "SVOOC_WARM_HOOK",
        );

        let sv_init_path = env.cvchg_param_dir.join("svooc_init_cap_ma");
        if sv_init_path.exists() {
            let cur_init = read_num_val(&sv_init_path);
            if cur_init == h.svooc_init_cap_ma {
                self.svooc_init_cap_ma = h.svooc_init_cap_ma;
            } else if (!env.dry_run || h.svooc_init_cap_ma != self.svooc_init_cap_ma)
                && cv_set(env, "svooc_init_cap_ma", &h.svooc_init_cap_ma.to_string())
            {
                self.svooc_init_cap_ma = h.svooc_init_cap_ma;
                log_line(&format!("SVOOC_INIT_CAP {}", h.svooc_init_cap_ma));
            }
        } else {
            self.svooc_init_cap_ma = 0;
        }

        if let Some(val) = h.shell_inject_val {
            if self.shell_inject_val != Some(val) || !shell_temp_inject_active(env) {
                if let Some(tz) = shell_temp_inject_set(env, val) {
                    self.shell_inject_val = Some(val);
                    log_line(&format!("SHELL_INJECT on val={} tz={}", val, tz.display()));
                }
            }
        } else if self.shell_inject_val.is_some() || env.shell_inject_file().is_file() {
            shell_temp_inject_clear(env);
            self.shell_inject_val = None;
            log_line("SHELL_INJECT off");
        }
    }

    fn reconcile(&mut self, env: &SysEnv, engine: &mut ControlEngine, hw: DesiredHw, now_t: u64) {
        // 1. CHG_DISABLE hardware safety latch (highest priority)
        if hw.chg_disable {
            if !set_vot_pair(env, "CHG_DISABLE", "1", "1") {
                // Fail-closed: never release *_CURR when CHG_DISABLE assertion failed.
                self.clear_hooks(env, false);
                engine.mark_write_fail();
                return;
            }
            self.chg_disabled = true;
        } else if self.chg_disabled {
            if !clear_vot_pair(env, "CHG_DISABLE") {
                log_line("FAILSAFE recover write failed -> write_fail");
                engine.on_clear_chg_disable_failed();
                return;
            }
            self.chg_disabled = false;
        }

        // 2. High-temp hold marker file
        if hw.ht_hold {
            if !ht_hold_exists(env) {
                ht_hold_set(env);
            }
        } else if ht_hold_exists(env) {
            ht_hold_clear(env);
        }

        let want_switches = (
            engine.cfg.ufcs_enable,
            engine.cfg.vooc_enable,
            engine.cfg.pps_enable,
            engine.cfg.bypass_force_buck,
        );

        // 3. Active control vs released to stock
        match hw.control {
            ControlOut::Released { clear_proto_disables } => {
                let need_release = !self.initialized
                    || self.forces_applied
                    || self.mode != ReconcilerMode::Released
                    || (clear_proto_disables && self.last_proto_switches.is_some());
                if need_release {
                    self.clear_hooks(env, hw.hooks.svooc_init_cap_ma > 0);
                    self.ladder_mv_last = 0;
                    self.ladder_fail_logged = false;
                    log_line(&format!(
                        "RELEASE_ALL forces (proto_dis={})",
                        if clear_proto_disables { "clear" } else { "keep" }
                    ));
                    if clear_proto_disables {
                        clear_all_forces(env, self.chg_disabled);
                        self.last_proto_switches = None;
                    } else {
                        clear_control_forces(env, self.chg_disabled);
                    }
                    let _ = fs::remove_file(env.thermal_file());
                    self.mode = ReconcilerMode::Released;
                    self.forces_applied = false;
                    self.last_hw_ma = -1;
                    self.last_force_check_ms = 0;
                }
                if hw.apply_proto_switches {
                    self.sync_proto_switches(env, want_switches, need_release);
                } else {
                    let _ = sync_plc_force_buck(env, false);
                }
            }
            ControlOut::AdspAssist { vooc_curr_ma } => {
                // Transitioning from Active UFCS/PPS/AP-SVOOC: clear FV_MAX/GAUGE_UPDATE & active curr first
                if matches!(self.mode, ReconcilerMode::Active(_)) || self.forces_applied {
                    self.clear_hooks(env, false);
                    clear_control_forces(env, self.chg_disabled);
                    self.mode = ReconcilerMode::Released;
                    self.forces_applied = false;
                    self.last_hw_ma = -1;
                    self.last_force_check_ms = 0;
                }
                if !env.dry_run
                    && self.mode == ReconcilerMode::AdspAssist
                    && now_t.saturating_sub(self.last_force_check_ms) >= 5000
                {
                    self.last_force_check_ms = now_t;
                    if !vot_force_active_is_on(env, "COOL_DOWN")
                        || !vot_force_active_is_on(env, "VOOC_CURR")
                    {
                        self.mode = ReconcilerMode::Released;
                        self.last_hw_ma = -1;
                    }
                }
                let entering = self.mode != ReconcilerMode::AdspAssist;
                if entering {
                    if !set_vot_pair(env, "COOL_DOWN", "0", "1") {
                        engine.mark_write_fail();
                        return;
                    }
                    self.mode = ReconcilerMode::AdspAssist;
                    self.last_force_check_ms = now_t;
                }
                self.sync_proto_switches(env, want_switches, entering);
                if !self.write_votable_curr(env, engine, "VOOC_CURR", vooc_curr_ma, entering, false)
                {
                    return;
                }
            }
            ControlOut::Active { proto, bus_ma, mut force_write } => {
                if self.mode == ReconcilerMode::AdspAssist {
                    let _ = clear_vot_pair(env, "VOOC_CURR");
                    self.mode = ReconcilerMode::Released;
                    self.last_hw_ma = -1;
                    force_write = true;
                }
                let act = proto.current_actuator();
                // Direct protocol switch: clear previous protocol's current actuator first
                if let ReconcilerMode::Active(prev) = self.mode {
                    if prev != proto {
                        match prev.current_actuator() {
                            CurrentActuator::KernelParam(param) => {
                                let _ = cv_set(env, param, "0");
                            }
                            CurrentActuator::Votable(node) => {
                                if !clear_vot_pair(env, node) {
                                    engine.mark_write_fail();
                                }
                            }
                        }
                        self.last_hw_ma = -1;
                        force_write = true;
                    }
                }
                // Periodic 5s hardware integrity watchdog
                if !env.dry_run
                    && self.forces_applied
                    && now_t.saturating_sub(self.last_force_check_ms) >= 5000
                {
                    self.last_force_check_ms = now_t;
                    let curr_ok = match act {
                        CurrentActuator::KernelParam(param) => kernel_param_integrity_ok(
                            self.last_hw_ma,
                            read_trimmed(&env.cvchg_param_dir.join(param)).as_deref(),
                        ),
                        CurrentActuator::Votable(node) => vot_force_active_is_on(env, node),
                    };
                    if !curr_ok
                        || !vot_force_active_is_on(env, "COOL_DOWN")
                        || !vot_force_active_is_on(env, "FV_MAX")
                    {
                        log_line(&format!(
                            "FORCE_REARM {} -> re-apply target={}",
                            act.name(),
                            bus_ma
                        ));
                        self.forces_applied = false;
                        self.last_hw_ma = -1;
                        force_write = true;
                    }
                }

                // Apply or hot-update COOL_DOWN / FV_MAX / GAUGE_UPDATE / protocol switches
                let entering = !self.forces_applied;
                if entering {
                    let mut ok = set_vot_pair(env, "COOL_DOWN", "0", "1")
                        && set_vot_pair(env, "FV_MAX", &hw.fv_target.to_string(), "1");
                    if engine.caps.has_gauge_update {
                        ok &= set_vot_pair(env, "GAUGE_UPDATE", &hw.gauge_rate.to_string(), "1");
                    }
                    self.sync_proto_switches(env, want_switches, true);
                    if !ok {
                        engine.mark_write_fail();
                        return;
                    }
                    self.forces_applied = true;
                    self.last_fv = hw.fv_target;
                    self.last_gauge = hw.gauge_rate;
                    self.last_force_check_ms = now_t;
                } else {
                    if hw.fv_target != self.last_fv {
                        if set_vot_pair(env, "FV_MAX", &hw.fv_target.to_string(), "1") {
                            self.last_fv = hw.fv_target;
                            log_line(&format!("FV_TARGET={} hot-applied", hw.fv_target));
                        } else {
                            engine.mark_write_fail();
                        }
                    }
                    if engine.caps.has_gauge_update && hw.gauge_rate != self.last_gauge {
                        if set_vot_pair(env, "GAUGE_UPDATE", &hw.gauge_rate.to_string(), "1") {
                            self.last_gauge = hw.gauge_rate;
                            log_line(&format!("GAUGE_RATE={} hot-applied", hw.gauge_rate));
                        } else {
                            engine.mark_write_fail();
                        }
                    }
                    self.sync_proto_switches(env, want_switches, false);
                }

                // Write quantized bus current via protocol's declared `CurrentActuator`
                match act {
                    CurrentActuator::KernelParam(param) => {
                        if bus_ma < proto.min_active_bus_ma() {
                            let _ = cv_set(env, param, "0");
                            self.last_hw_ma = -1;
                        } else if force_write || bus_ma != self.last_hw_ma {
                            if !cv_set(env, param, &bus_ma.to_string()) {
                                log_line(&format!(
                                    "WRITE_FAIL chgtype={} {}={}",
                                    proto.chgtype(),
                                    param,
                                    bus_ma
                                ));
                                engine.mark_write_fail();
                                return;
                            }
                            self.last_hw_ma = bus_ma;
                        }
                    }
                    CurrentActuator::Votable(node) => {
                        if !self.write_votable_curr(
                            env,
                            engine,
                            node,
                            bus_ma,
                            force_write,
                            proto == ActiveProto::Ufcs,
                        ) {
                            return;
                        }
                    }
                }
                self.mode = ReconcilerMode::Active(proto);
            }
        }

        // 4. Kernel hooks & shell_back injection
        self.sync_hooks(env, hw.hooks, engine);
        self.initialized = true;
    }
}

pub(crate) struct Controller {
    env: SysEnv,
    pub(crate) engine: ControlEngine,
    rec: HwReconciler,
    conf_meta: Option<(i64, i64, u64)>,
    log_csv: PathBuf,
    csv_file: Option<File>,
    /// All `*_DISABLE` votables temporarily forced to `1` during an active Timer Reset cycle
    /// (UFCS holds `VOOC_DISABLE`; SVOOC holds `UFCS_DISABLE`, `PPS_DISABLE`, `VOOC_DISABLE`).
    /// Restored atomically on cycle completion, early return, unplug, SIGTERM, and panic cleanup.
    pub(crate) temp_disabled_nodes: Vec<&'static str>,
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
        let (engine, init_logs) = ControlEngine::new(cfg, policy, caps, cvchg_loaded(&env));
        for line in init_logs {
            log_line(&line);
        }
        Self {
            env,
            engine,
            rec: HwReconciler { last_hw_ma: -1, ..HwReconciler::default() },
            conf_meta,
            log_csv,
            csv_file: None,
            temp_disabled_nodes: Vec::new(),
            last_thermal_line: String::new(),
            last_state_line: String::new(),
            cleanup_done: false,
        }
    }

    fn compress_old_csvs(&self) {
        let gzip_cmd = find_cmd("gzip");
        let Ok(entries) = fs::read_dir(&self.env.log_dir) else { return };
        for entry in entries.flatten() {
            let p = entry.path();
            let name = p.file_name().and_then(|s| s.to_str()).unwrap_or("");
            if p != self.log_csv && p.is_file() && name.starts_with("cvchg-run-") && name.ends_with(".csv") {
                let n = fs::read_to_string(&p).map_or(0, |s| s.lines().count());
                if n <= 2 {
                    let _ = fs::remove_file(&p);
                } else {
                    let _ = Command::new(&gzip_cmd).arg("-9").arg(&p).status();
                }
            }
        }
    }

    fn write_csv_row(&mut self, r: &CsvRowData) {
        let line = format!(
            "{},{},{},{},{},{},{},{},{}\n",
            epoch_secs_f64(), r.soc, r.vbat_mv, r.ibat_ma, r.temp01, r.vbus_mv, r.chgtype, r.target_ma, r.note
        );
        if self.csv_file.is_none() {
            self.csv_file = OpenOptions::new().create(true).append(true).open(&self.log_csv).ok();
        }
        if let Some(ref mut f) = self.csv_file {
            if f.write_all(line.as_bytes()).is_ok() {
                return;
            }
        }
        self.csv_file = OpenOptions::new().create(true).append(true).open(&self.log_csv).ok();
        if let Some(ref mut f) = self.csv_file {
            let _ = f.write_all(line.as_bytes());
        }
    }

    fn write_thermal_file(&mut self) {
        let ts = self.engine.thermal_snapshot();
        let line = format!("{} {} {} {}", ts.temp01, ts.pred, ts.ith_cur, ts.ceil);
        let path = self.env.thermal_file();
        if (line != self.last_thermal_line || !path.is_file())
            && write_atomic(&path, &format!("{}\n", line), 0o644, false).is_ok()
        {
            self.last_thermal_line = line;
        }
    }

    pub(crate) fn write_state_file(&mut self) {
        let st = self.engine.state_snapshot();
        let csv_base = if self.log_csv.is_file() {
            self.log_csv.file_name().and_then(|s| s.to_str()).unwrap_or("")
        } else {
            ""
        };
        let body = format!(
            "PHASE={}\nENGAGED={}\nCV_ONLY={}\nTARGET_MA={}\nCEILING_MA={}\nTHERMAL_PRED={}\nTIMER_COUNT={}\nDROP_COUNT={}\nPROTO_REPLUG_MASK={}\nCSV_FILE={}\n",
            st.phase, u8::from(st.engaged), u8::from(st.cv_only), st.target_ma,
            st.ceiling_ma, st.thermal_pred, st.timer_count, st.drop_count, st.proto_replug_mask, csv_base
        );
        let path = self.env.state_file();
        if (body != self.last_state_line || !path.is_file())
            && write_atomic(&path, &body, 0o644, false).is_ok()
        {
            self.last_state_line = body;
        }
    }

    pub(crate) fn reload_conf_if_changed(&mut self) {
        let cur_meta = file_meta_sig(&self.env.conf_path);
        if cur_meta == self.conf_meta {
            return;
        }
        self.conf_meta = cur_meta;
        let (cfg, new_policy) = load_config_and_policy(&self.env);
        let events = self.engine.apply_config_update(cfg, new_policy, now_ms(), cvchg_loaded(&self.env));
        self.handle_events(events);
    }

    pub(crate) fn check_nodes(&mut self) -> bool {
        self.engine.caps = PlatformCaps::probe(&self.env);
        if let Err(reason) = self.engine.caps.check_support(&self.env.vot_dir) {
            log_line(&format!("NODE_CHECK unsupported: {}", reason));
            return false;
        }
        let has_pair = |v: &str| {
            let ok = self.env.vot_dir.join(v).join("force_active").exists()
                && self.env.vot_dir.join(v).join("force_val").exists();
            if !ok {
                log_line(&format!("NODE_MISSING {}/force_{{active,val}}", v));
            }
            ok
        };
        let core_ok = ["FV_MAX", "COOL_DOWN", "CHG_DISABLE"].iter().all(|v| has_pair(v));
        let (any_vot_proto, all_vot_proto_valid) = ["UFCS_CURR", "PPS_CURR"]
            .iter()
            .filter(|v| self.env.vot_dir.join(v).is_dir())
            .fold((false, true), |(any, all), v| {
                let p = has_pair(v);
                (any || p, all && p)
            });
        // Aligned with `PlatformCaps::is_supported()`: allow AP-VOOCPHY-only devices without UFCS/PPS votables.
        core_ok && (any_vot_proto || self.engine.caps.has_ap_voocphy) && all_vot_proto_valid
    }

    fn fetch_valid_batt(&self) -> Option<BatteryLog> {
        let b = read_battery_log(&self.env)?;
        if !is_valid_cell_vbat_mv(b.vbat_mv) {
            log_line(&format!("ABNORMAL_VBAT vbat_mv={} (expected single-cell 2500..5200mV)", b.vbat_mv));
            return None;
        }
        ((-200..=800).contains(&b.batt_temp)
            && (0..=100).contains(&b.ui_soc)
            && (b.wired_online == 0 || b.wired_online == 1))
            .then_some(b)
    }

    fn sample_tick_obs(&self) -> TickObs {
        let usb_online = match read_trimmed(&self.env.usb_online_file).as_deref() {
            Some("1") => Some(true),
            Some("0") => Some(false),
            _ => None,
        };
        let batt = self.fetch_valid_batt();
        let now = now_ms();
        let (adp, cpa, aimax, ks) = batt.as_ref().map_or((0, 0, 0, Default::default()), |b| {
            (
                read_num_val(&self.env.adp_file),
                read_num_val(&self.env.cpa_file),
                if b.charge_type == 15 { read_adapter_imax(&self.env) } else { 0 },
                if ActiveProto::from_chgtype(b.charge_type).is_some() {
                    read_kernel_safety(&self.env, b.charge_type)
                } else {
                    Default::default()
                },
            )
        });
        let (plc_on, plc_status) = plc_bypass_status(&self.env);
        let health = self.engine.needs_health_check(now).then(|| HealthSample {
            puc_stat: read_trimmed(&self.env.cvchg_param_dir.join("puc_stat")),
            warm_stat_raw: read_trimmed(&self.env.cvchg_param_dir.join("warm_stat")),
            pdo_stat: read_trimmed(&self.env.cvchg_param_dir.join("pdo_stat")),
            svooc_stat_raw: read_trimmed(&self.env.cvchg_param_dir.join("svooc_stat")),
            ladder_hook_on: self.rec.ladder_on,
            full_hook_on: self.rec.full_on,
            warm_hook_on: self.rec.warm_on,
            pdo_hook_on: self.rec.pdo_on,
            svooc_full_on: self.rec.svooc_full_on,
            svooc_warm_on: self.rec.svooc_warm_on,
            svooc_init_cap_ma: read_num_val(&self.env.cvchg_param_dir.join("svooc_init_cap_ma")),
            shell_inject_on: self.rec.shell_inject_val.is_some(),
        });
        TickObs {
            now_ms: now,
            usb_online,
            batt,
            adapter_power: adp,
            cpa_power: cpa,
            adapter_imax: aimax,
            warm_stat: read_warm_stat(&self.env),
            svooc_stat: read_svooc_stat(&self.env),
            tfg_stat: read_tfg_stat(&self.env),
            cvchg_loaded: cvchg_loaded(&self.env),
            plc_on,
            plc_status,
            ht_hold_exists: ht_hold_exists(&self.env),
            kernel_safety: ks,
            health,
        }
    }

    pub(crate) fn temp_isolate_disable_node(&mut self, node: &'static str) -> bool {
        if PlatformCaps::probe_votables(&self.env).disable_mode_for(node)
            == ProtoDisableMode::StockOnlySkip
        {
            log_line(&format!(
                "TIMER_RESET WARN {} missing (StockOnlySkip)",
                node
            ));
            return false;
        }
        // Track before writing so cleanup still restores even if a partial write fails readback.
        if !self.temp_disabled_nodes.contains(&node) {
            self.temp_disabled_nodes.push(node);
        }
        set_disable_node(&self.env, node, 1)
    }

    pub(crate) fn release_single_temp_disable(&mut self, node: &'static str) -> bool {
        let ok = set_disable_node(&self.env, node, 0);
        if ok {
            self.temp_disabled_nodes.retain(|&n| n != node);
        }
        ok
    }

    pub(crate) fn isolate_competing_proto_for_tr(&mut self, tr_proto: ActiveProto) {
        for &comp in tr_proto.tr_isolate_protos() {
            let enabled = match comp {
                ActiveProto::Ufcs => self.engine.cfg.ufcs_enable == 1,
                ActiveProto::Svooc => self.engine.cfg.vooc_enable == 1,
                ActiveProto::Pps => self.engine.cfg.pps_enable == 1,
            };
            if !enabled {
                continue;
            }
            let _ = self.temp_isolate_disable_node(comp.disable_node());
        }
    }

    pub(crate) fn restore_temp_proto_disable(&mut self) -> bool {
        if self.temp_disabled_nodes.is_empty() {
            return true;
        }
        let nodes = std::mem::take(&mut self.temp_disabled_nodes);
        if !self.engine.is_high_temp_hold() {
            if sync_protocol_disables(
                &self.env,
                self.engine.cfg.ufcs_enable,
                self.engine.cfg.vooc_enable,
                self.engine.cfg.pps_enable,
            ) {
                true
            } else {
                // Retain tracked nodes so subsequent retries / cleanup / Drop keep trying.
                log_line(&format!(
                    "TIMER_RESET WARN restore sync_protocol_disables failed -> retain {:?}",
                    nodes
                ));
                self.temp_disabled_nodes = nodes;
                false
            }
        } else {
            for node in nodes {
                if !set_disable_node(&self.env, node, 0) {
                    self.temp_disabled_nodes.push(node);
                }
            }
            if !self.temp_disabled_nodes.is_empty() {
                log_line(&format!(
                    "TIMER_RESET WARN HT restore failed -> retain {:?}",
                    self.temp_disabled_nodes
                ));
                return false;
            }
            true
        }
    }

    fn log_timer_reset_start(&mut self, reason: &str) {
        let peak_ibus = self.engine.active().map_or(0, |a| a.peak_tracker.peak_ibus.0);
        let tgt = self.engine.target_ma();
        log_line(&format!(
            "TIMER_RESET #{} start reason={} type={} soc={} temp={} vbat={} ibat={} peak_ibus={} tgt={} vbus={}",
            self.engine.session.timer_reset_count + 1, reason, self.engine.batt.charge_type,
            self.engine.batt.ui_soc, self.engine.batt.batt_temp, self.engine.batt.vbat_mv,
            self.engine.batt.ibat_ma, peak_ibus, tgt, self.engine.batt.wired_vbus_mv
        ));
        self.write_csv_row(&CsvRowData {
            soc: self.engine.batt.ui_soc,
            vbat_mv: self.engine.batt.vbat_mv,
            ibat_ma: self.engine.batt.ibat_ma,
            temp01: self.engine.batt.batt_temp,
            vbus_mv: self.engine.batt.wired_vbus_mv,
            chgtype: self.engine.batt.charge_type,
            target_ma: tgt,
            note: "TIMER_START".to_string(),
        });
    }

    fn read_usb_online_opt(&self) -> Option<bool> {
        match read_trimmed(&self.env.usb_online_file).as_deref() {
            Some("1") => Some(true),
            Some("0") => Some(false),
            _ => None,
        }
    }

    fn run_timer_reset_io(&mut self, reason: &str) {
        let tr_proto = self
            .engine
            .active()
            .map(|a| a.proto)
            .or_else(|| ActiveProto::from_chgtype(self.engine.batt.charge_type))
            .unwrap_or(ActiveProto::Ufcs);
        match tr_proto.timer_reset_strategy() {
            TrStrategy::MmiPulse => self.run_ufcs_mmi_timer_reset_io(tr_proto, reason),
            TrStrategy::VoocDisableCycle => self.run_svooc_disable_timer_reset_io(tr_proto, reason),
            TrStrategy::None => {}
        }
    }

    fn run_ufcs_mmi_timer_reset_io(&mut self, tr_proto: ActiveProto, reason: &str) {
        self.log_timer_reset_start(reason);

        if let CurrentActuator::Votable(node) = tr_proto.current_actuator() {
            if self.rec.pdo_on || self.env.cvchg_param_dir.join("pdo_hook").exists() {
                let _ = cv_set(&self.env, "pdo_hook", "0");
                self.rec.pdo_on = false;
            }
            let _ = clear_vot_pair(&self.env, node);
        }
        self.rec.last_hw_ma = -1;
        if let Some(a) = self.engine.active_mut() {
            a.last_written = BusMa(-1);
        }

        // Temporarily isolate competing SVOOC during MMI pulse.
        self.isolate_competing_proto_for_tr(tr_proto);

        if !vset(&self.env, &self.env.mmi_file, "0") {
            log_line("TIMER_RESET write0 failed");
            let t = now_ms();
            if let Some(a) = self.engine.active_mut() {
                a.last_timer_reset_ms = t;
                a.pid.last_ms = t;
            }
            let _ = mmi_restore(&self.env);
            self.restore_temp_proto_disable();
            self.engine.session.thermal.reset_window(self.engine.batt.batt_temp, t);
            return;
        }

        let pulse_ms = self.engine.cfg.timer_reset_pulse_ms.clamp(1000, 5000) as u64;
        if !self.env.dry_run {
            sleep_interruptible(pulse_ms);
        }
        if !mmi_restore(&self.env) && !mmi_restore(&self.env) {
            log_line("TIMER_RESET write1 retry failed -> write_fail");
            self.restore_temp_proto_disable();
            self.engine.mark_write_fail();
            return;
        }

        let (mut poll, mut renego_ok, mut latest_batt) = (0u32, self.env.dry_run, None);
        let mut offline_hits = 0u32;
        if !self.env.dry_run {
            while poll < 12 && !STOP_REQUESTED.load(Ordering::Relaxed) {
                sleep_interruptible(1000);
                poll += 1;
                let usb_onl = self.read_usb_online_opt();
                if let Some(b) = self.fetch_valid_batt() {
                    let (onl, ct, vbus) = (b.wired_online, b.charge_type, b.wired_vbus_mv);
                    latest_batt = Some(b);
                    if timer_reset_poll_should_break(usb_onl, onl, &mut offline_hits) {
                        break;
                    }
                    if onl == 0 {
                        continue;
                    }
                    match eval_timer_reset_poll(tr_proto, ct, vbus, 0, 0, &self.engine.caps) {
                        TimerResetPoll::CompetingProto => break,
                        TimerResetPoll::Renegotiated => {
                            renego_ok = true;
                            break;
                        }
                        TimerResetPoll::Continue => {}
                    }
                } else if timer_reset_poll_should_break(usb_onl, 0, &mut offline_hits) {
                    break;
                }
            }
        }

        self.restore_temp_proto_disable();
        let done_ev = self.engine.finish_timer_reset(
            latest_batt, now_ms(), renego_ok, pulse_ms, poll, cvchg_loaded(&self.env),
        );
        self.handle_events(done_ev);
    }

    /// Stage 2 helper: poll until AP-VOOCPHY exits and 3.0s `check_charger_out_work` completes.
    pub(crate) fn wait_svooc_soft_exit(&self, budget_ms: u64, step_ms: u64, settle_ms: u64) -> (bool, Option<BatteryLog>) {
        if self.env.dry_run {
            return (true, None);
        }
        let mut exit_ok = false;
        let mut latest_batt = None;
        let mut offline_hits = 0u32;
        let exit_start = now_ms();
        while now_ms().saturating_sub(exit_start) < budget_ms
            && !STOP_REQUESTED.load(Ordering::Relaxed)
        {
            sleep_interruptible(step_ms);
            let usb_onl = self.read_usb_online_opt();
            if let Some(b) = self.fetch_valid_batt() {
                let (onl, ct, vbus) = (b.wired_online, b.charge_type, b.wired_vbus_mv);
                latest_batt = Some(b);
                if timer_reset_poll_should_break(usb_onl, onl, &mut offline_hits) {
                    break;
                }
                if onl == 1 && svooc_tr_exit_ready(ct, vbus) {
                    exit_ok = true;
                    break;
                }
            } else if timer_reset_poll_should_break(usb_onl, 0, &mut offline_hits) {
                break;
            }
        }
        if exit_ok && !STOP_REQUESTED.load(Ordering::Relaxed) {
            sleep_interruptible(settle_ms);
            if self.read_usb_online_opt() == Some(false) {
                exit_ok = false;
            }
        }
        (exit_ok, latest_batt)
    }

    /// Stage 3 helper: poll until a fresh SVOOC session (`ap_seen > pre_ap_seen`) reaches >7V,
    /// or abort immediately on UFCS/PPS crosstalk or unplug.
    pub(crate) fn poll_svooc_renegotiation(
        &self,
        tr_proto: ActiveProto,
        pre_ap_seen: i64,
        budget_ms: u64,
        step_ms: u64,
    ) -> (bool, u64, Option<BatteryLog>) {
        if self.env.dry_run {
            return (true, 0, None);
        }
        let mut renego_ok = false;
        let mut poll_ms = 0u64;
        let mut latest_batt = None;
        let mut offline_hits = 0u32;
        let renego_start = now_ms();
        while poll_ms < budget_ms && !STOP_REQUESTED.load(Ordering::Relaxed) {
            sleep_interruptible(step_ms);
            poll_ms = now_ms().saturating_sub(renego_start);
            let usb_onl = self.read_usb_online_opt();
            if let Some(b) = self.fetch_valid_batt() {
                let (onl, ct, vbus) = (b.wired_online, b.charge_type, b.wired_vbus_mv);
                latest_batt = Some(b);
                if timer_reset_poll_should_break(usb_onl, onl, &mut offline_hits) {
                    break;
                }
                if onl == 0 {
                    continue;
                }
                let ap_seen = read_svooc_stat(&self.env).map_or(0, |s| s.ap_seen);
                match eval_timer_reset_poll(
                    tr_proto,
                    ct,
                    vbus,
                    ap_seen,
                    pre_ap_seen,
                    &self.engine.caps,
                ) {
                    TimerResetPoll::CompetingProto => break,
                    TimerResetPoll::Renegotiated => {
                        renego_ok = true;
                        break;
                    }
                    TimerResetPoll::Continue => {}
                }
            } else if timer_reset_poll_should_break(usb_onl, 0, &mut offline_hits) {
                break;
            }
        }
        (renego_ok, poll_ms, latest_batt)
    }

    /// 4-stage AP-SVOOC soft Timer Reset (`VOOC_DISABLE=1 -> 0`): never touches `mmi_chg`.
    /// Stage 1: release `svooc_ibus_ma`/`svooc_full_hook` (keep `svooc_init_cap_ma`), isolate `UFCS_DISABLE` + `PPS_DISABLE`.
    /// Stage 2: force `VOOC_DISABLE=1` and wait for `ct != 14 && vbus < 6000` (covers 3.0s `check_charger_out_work`) + 500ms settle (8000ms cap).
    /// Stage 3: sample `pre_ap_seen` AFTER exit settles, release only `VOOC_DISABLE`, and poll up to 12s for `ct == 14 && vbus > 7000 && ap_seen > pre_ap_seen`.
    /// Stage 4: restore competing disables and commit outcome (`renego=0` exits to `Idle` if dropped, or keeps `Active` if still HV `ct==14`, and latches session).
    pub(crate) fn run_svooc_disable_timer_reset_io(&mut self, tr_proto: ActiveProto, reason: &str) {
        if PlatformCaps::probe_votables(&self.env).disable_mode_for(tr_proto.disable_node())
            == ProtoDisableMode::StockOnlySkip
        {
            log_line("TIMER_RESET SKIP VOOC_DISABLE missing (StockOnlySkip)");
            self.engine.latch_svooc_tr_unavailable();
            return;
        }

        self.log_timer_reset_start(reason);
        let t_start = now_ms();

        // Stage 1: prepare & isolate competing protocols (preserve `svooc_init_cap_ma` for re-handshake unlock).
        if let CurrentActuator::KernelParam(param) = tr_proto.current_actuator() {
            let _ = cv_set(&self.env, param, "0");
        }
        let _ = cv_set(&self.env, "svooc_full_hook", "0");
        self.rec.svooc_full_on = false;
        self.rec.last_hw_ma = -1;
        if let Some(a) = self.engine.active_mut() {
            a.last_written = BusMa(-1);
        }
        self.isolate_competing_proto_for_tr(tr_proto);

        // Stage 2: closed-loop soft exit via `VOOC_DISABLE=1`.
        // Transient lock/write failure mirrors UFCS `write0 failed`: do NOT latch session or bump count.
        if !self.temp_isolate_disable_node(tr_proto.disable_node()) {
            log_line("TIMER_RESET SVOOC VOOC_DISABLE=1 failed (transient) -> keep Active");
            let t = now_ms();
            if let Some(a) = self.engine.active_mut() {
                a.last_timer_reset_ms = t;
                a.pid.last_ms = t;
            }
            self.restore_temp_proto_disable();
            self.engine.session.thermal.reset_window(self.engine.batt.batt_temp, t);
            return;
        }

        let (exit_ok, exit_batt) = self.wait_svooc_soft_exit(8000, 250, 500);
        let exit_ms = now_ms().saturating_sub(t_start);
        log_line(&format!(
            "TIMER_RESET svooc_exit ok={} ms={} ct={} vbus={}",
            u8::from(exit_ok),
            exit_ms,
            exit_batt.map_or(self.engine.batt.charge_type, |b| b.charge_type),
            exit_batt.map_or(self.engine.batt.wired_vbus_mv, |b| b.wired_vbus_mv)
        ));
        if !exit_ok {
            self.restore_temp_proto_disable();
            let done_ev = self.engine.finish_timer_reset(
                exit_batt,
                now_ms(),
                false,
                exit_ms,
                (exit_ms / 1000) as u32,
                cvchg_loaded(&self.env),
            );
            self.handle_events(done_ev);
            return;
        }

        // Sample `pre_ap_seen` only after old session exit + settle so tail frames cannot forge re-handshake.
        let pre_ap_seen = read_svooc_stat(&self.env).map_or(0, |s| s.ap_seen);

        // Stage 3: release only `VOOC_DISABLE` (keep `UFCS_DISABLE` / `PPS_DISABLE` held against CPA race).
        if !self.release_single_temp_disable(tr_proto.disable_node())
            && !self.release_single_temp_disable(tr_proto.disable_node())
        {
            log_line("TIMER_RESET SVOOC VOOC_DISABLE=0 retry failed -> write_fail");
            self.restore_temp_proto_disable();
            self.engine.mark_write_fail();
            return;
        }

        let (renego_ok, poll_ms, poll_batt) =
            self.poll_svooc_renegotiation(tr_proto, pre_ap_seen, 12_000, 500);
        let latest_batt = poll_batt.or(exit_batt);

        // Stage 4: restore competing protocol disables and commit outcome (including Stage 4 verifier / latch).
        self.restore_temp_proto_disable();
        let total_ms = now_ms().saturating_sub(t_start);
        let done_ev = self.engine.finish_timer_reset(
            latest_batt,
            now_ms(),
            renego_ok,
            total_ms,
            (poll_ms / 1000) as u32,
            cvchg_loaded(&self.env),
        );
        self.handle_events(done_ev);
    }

    fn handle_events(&mut self, events: Vec<TickEvent>) {
        for ev in events {
            match ev {
                TickEvent::Log(m) => log_line(&m),
                TickEvent::Csv(r) => self.write_csv_row(&r),
                TickEvent::RearmGauge(rate) => {
                    let _ = vset(&self.env, &self.env.vot_dir.join("GAUGE_UPDATE/force_active"), "0");
                    if !set_vot_pair(&self.env, "GAUGE_UPDATE", &rate.to_string(), "1") {
                        self.engine.mark_write_fail();
                    }
                }
                TickEvent::TimerReset(reason) => {
                    self.run_timer_reset_io(reason);
                    break;
                }
            }
        }
    }

    pub(crate) fn apply_tick_output(&mut self, out: TickOutput) {
        let now_t = now_ms();
        self.rec.reconcile(&self.env, &mut self.engine, out.hw, now_t);
        self.handle_events(out.events);
        if self.engine.is_engaged() || self.engine.is_adsp_assist() {
            self.write_thermal_file();
        }
        self.write_state_file();
    }

    fn cleanup(&mut self) {
        self.rec.clear_hooks(&self.env, false);
        if self.cleanup_done {
            return;
        }
        self.cleanup_done = true;
        self.csv_file = None;
        log_line("CLEANUP");
        self.restore_temp_proto_disable();
        if self.engine.preserve_chg_disable {
            clear_all_forces(&self.env, true);
        } else if self.engine.clean_unplug_exit && !self.engine.is_high_temp_hold() {
            clear_control_forces(&self.env, false);
        } else {
            clear_all_forces(&self.env, false);
        }
        let _ = fs::remove_file(self.env.thermal_file());
        let _ = fs::remove_file(self.env.state_file());
        self.last_thermal_line.clear();
        self.last_state_line.clear();
    }

    /// Per-tick housekeeping invoked at the top of `run_loop()`: hot-reloads changed config,
    /// then retries any protocol-disable nodes left pending after a transient restore failure.
    pub(crate) fn run_tick_housekeeping(&mut self) {
        self.reload_conf_if_changed();
        if !self.temp_disabled_nodes.is_empty() {
            let _ = self.restore_temp_proto_disable();
        }
    }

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
                epoch_secs_f64(), self.engine.policy.cell_series.as_str()
            ),
        );

        let (plc_on, plc_status) = plc_bypass_status(&self.env);
        let (init_hw, init_ev) = self.engine.init_session(&StartupObs {
            now_ms: now_ms(),
            dry_run: self.env.dry_run,
            cvchg_loaded: cvchg_loaded(&self.env),
            init_temp: read_battery_log(&self.env).map(|b| b.batt_temp),
            ht_hold_exists: ht_hold_exists(&self.env),
            plc_on,
            plc_status,
            warm_stat: read_warm_stat(&self.env),
            svooc_stat: read_svooc_stat(&self.env),
        });
        self.rec.reconcile(&self.env, &mut self.engine, init_hw, now_ms());
        self.handle_events(init_ev);
        self.write_state_file();

        while !STOP_REQUESTED.load(Ordering::Relaxed) {
            self.run_tick_housekeeping();
            let obs = self.sample_tick_obs();
            let out = self.engine.step_tick(&obs);
            let (exit_code, sleep_ms) = (out.exit_code, out.sleep_ms);
            self.apply_tick_output(out);
            if let Some(code) = exit_code {
                return code;
            }
            if sleep_ms > 0 {
                sleep_interruptible(sleep_ms);
            }
        }
        0
    }

    #[cfg(test)]
    pub(crate) fn disarm_cleanup_for_test(&mut self) {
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
    let Some(_lock) = InstanceLock::acquire(env.cvchg_lock_dir(), &md) else {
        return 42;
    };
    let mut ctl = Controller::new(env);
    let rc = match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| ctl.run_loop())) {
        Ok(code) => code,
        Err(payload) => {
            let msg = payload
                .downcast_ref::<&str>()
                .map(|s| (*s).to_string())
                .or_else(|| payload.downcast_ref::<String>().cloned())
                .unwrap_or_else(|| "unknown panic".to_string());
            log_line(&format!("CONTROLLER_PANIC: {} -> emergency cleanup", msg));
            1
        }
    };
    ctl.cleanup();
    rc
}
