// SPDX-License-Identifier: GPL-2.0-only
// Pure, deterministic charging control state machine (`ControlEngine::step_tick`).
// Strictly isolated from filesystem, sysfs, monotonic clocks, sleeps, and stdout I/O
// so the exact production decision loop can run verbatim inside closed-loop RC physics
// simulations and real-device CSV offline replays.

use crate::config::Config;
use crate::control::arbiter::{StageBVotes, TwoStageArbiter, VoteSource};
use crate::control::pid::{
    compute_pps_envelope_with_ctx, GaugeTracker, PidState, PidStepContext, PpsEnvContext,
    COOL_TEMP_MAX_01C, LOW_TEMP_HOLD_01C, LOW_TEMP_RESUME_01C, PPS_PRE_WARN_HIGH_R_MARGIN_MV,
    PPS_PRE_WARN_MARGIN_MV,
};
use crate::control::thermal::ThermalState;
use crate::control::thresholds::{
    compute_eff_thresholds_full, effective_temp_bounds_for_proto, eval_timer_reset_throttle,
    high_v_mv, need_ladder_hook, should_conservative_engage, EffThresholds, FullTermOutcome,
    FullTermTracker, KernelSafetyParseResult, KernelSafetyShadowTracker, SustainedPeakTracker,
    TempBounds, WarmStat,
};
use crate::device::{DevicePolicy, PlatformCaps};
use crate::power::cap_for_proto_with_imax;
use crate::sys::{is_valid_cell_vbat_mv, BatteryLog, MODULE_VERSION};
use crate::units::{BusMa, CellMa, CellMv, Temp01C};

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

/// Pure equivalent of `sys::ht_hold_is_active` using pre-sampled `ht_hold_exists` and `temp`.
pub const fn is_ht_hold_active(
    ht_hold_exists: bool,
    temp: Option<i64>,
    max_t: i64,
    res_t: i64,
) -> bool {
    match temp {
        Some(tv) => {
            if tv >= max_t {
                true
            } else {
                ht_hold_exists && tv > res_t
            }
        }
        None => ht_hold_exists,
    }
}

/// Startup environment snapshot injected into `ControlEngine::init_session`.
#[derive(Clone, Debug, Default)]
pub struct StartupObs {
    pub now_ms: u64,
    pub dry_run: bool,
    pub init_temp: Option<i64>,
    pub ht_hold_exists: bool,
    pub plc_on: bool,
    pub plc_status: String,
    pub warm_stat: Option<WarmStat>,
}

/// Optional 60s kernel hook telemetry sampled only when `ControlEngine::needs_health_check` is true.
#[derive(Clone, Debug, Default)]
pub struct HealthSample {
    pub puc_stat: Option<String>,
    pub warm_stat_raw: Option<String>,
    pub pdo_stat: Option<String>,
    pub ladder_hook_on: bool,
    pub full_hook_on: bool,
    pub warm_hook_on: bool,
    pub pdo_hook_on: bool,
    pub shell_inject_on: bool,
}

/// Complete, pure per-tick observation snapshot injected into `ControlEngine::step_tick`.
#[derive(Clone, Debug)]
pub struct TickObs {
    pub now_ms: u64,
    pub dry_run: bool,
    /// `Some(true)` = `"1"`, `Some(false)` = `"0"`, `None` = empty/unavailable.
    pub usb_online: Option<bool>,
    /// `None` indicates fetch failure or out-of-range sensor reading.
    pub batt: Option<BatteryLog>,
    pub adapter_power: i64,
    pub cpa_power: i64,
    pub adapter_imax: i64,
    pub warm_stat: Option<WarmStat>,
    pub cvchg_loaded: bool,
    pub plc_on: bool,
    pub plc_status: String,
    pub ht_hold_exists: bool,
    pub kernel_safety: KernelSafetyParseResult,
    pub health: Option<HealthSample>,
}

impl Default for TickObs {
    fn default() -> Self {
        Self {
            now_ms: 0,
            dry_run: false,
            usb_online: Some(true),
            batt: None,
            adapter_power: 0,
            cpa_power: 0,
            adapter_imax: 0,
            warm_stat: None,
            cvchg_loaded: true,
            plc_on: false,
            plc_status: String::new(),
            ht_hold_exists: false,
            kernel_safety: KernelSafetyParseResult::default(),
            health: None,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReleaseMode {
    Full,
    KeepThermal,
    KeepChgDisable,
}

impl ReleaseMode {
    pub const fn as_str(self) -> &'static str {
        match self {
            ReleaseMode::Full => "full",
            ReleaseMode::KeepThermal => "keep_thermal",
            ReleaseMode::KeepChgDisable => "keep_chg_disable",
        }
    }
}

/// Snapshot captured at the exact moment a CSV row is emitted inside `step_tick`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CsvRowData {
    pub soc: i64,
    pub vbat_mv: i64,
    pub ibat_ma: i64,
    pub temp01: i64,
    pub vbus_mv: i64,
    pub chgtype: i64,
    pub target_ma: i64,
    pub note: String,
}

/// Desired state of kernel module hooks & `shell_back` thermal injection computed purely by `ControlEngine`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HookIntent {
    pub allow: bool,
    pub warm_allow: bool,
    pub want_full: bool,
    pub want_ladder: bool,
    pub ladder_mv: i64,
    pub want_warm: bool,
    pub want_pdo: bool,
    pub want_shell_inject: bool,
    pub shell_inject_val: i64,
    pub temp_bounds: TempBounds,
    pub engaged: bool,
    pub batt_temp: i64,
    pub charge_type: i64,
    pub wired_online: i64,
    pub failsafe_latched: bool,
    pub done_full: bool,
    pub cfg_full_hook_enable: u8,
    pub cfg_ladder_hook_enable: u8,
    pub cfg_shell_temp_inject: u8,
    pub eff_setpoint: i64,
    pub ladder_dead: bool,
    pub no_ladder_clamp_mv: i64,
}

/// Side-effect commands returned by `ControlEngine` for the thin I/O shell (or simulator/replay) to execute.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TickAction {
    Log(String),
    CsvRow(CsvRowData),
    ApplyForces,
    WriteCurrent {
        proto: i64,
        ma: i64,
        force: bool,
        ufcs_dedup: bool,
    },
    ClearProtoCurr(i64),
    Release {
        mode: ReleaseMode,
        clear_proto_disables: bool,
        sync_proto: bool,
    },
    SyncProtoSwitches,
    SyncPlcForceBuck(bool),
    SetHtHold(bool),
    SetChgDisable,
    ClearChgDisable,
    RearmGaugeUpdate(i64),
    CheckAndRearmForces {
        proto: i64,
        target_ma: i64,
    },
    SyncKernelHooks(HookIntent),
    ClearKernelHooksAndShell,
    DisableLadderHook,
    HotApplyFvTarget(i64),
    HotApplyGaugeRate(i64),
    WriteThermalFile,
    WriteStateFile,
    TimerReset {
        reason: &'static str,
    },
}

/// Complete return value of one deterministic `ControlEngine::step_tick` invocation.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TickOutcome {
    pub actions: Vec<TickAction>,
    pub sleep_ms: u64,
    pub exit_code: Option<i32>,
}

impl TickOutcome {
    #[inline]
    fn sleep(actions: Vec<TickAction>, sleep_ms: u64) -> Self {
        Self {
            actions,
            sleep_ms,
            exit_code: None,
        }
    }

    #[inline]
    fn exit(actions: Vec<TickAction>, code: i32) -> Self {
        Self {
            actions,
            sleep_ms: 0,
            exit_code: Some(code),
        }
    }
}

/// Snapshot used by `Controller::write_state_file()` and external observers (sim/replay/tests).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StateSnapshot {
    pub phase: &'static str,
    pub engaged: bool,
    pub cv_only: bool,
    pub target_ma: i64,
    pub ceiling_ma: i64,
    pub thermal_pred: i64,
    pub timer_count: i64,
    pub drop_count: i64,
    pub proto_replug_mask: u8,
}

/// Snapshot used by `Controller::write_thermal_file()`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ThermalSnapshot {
    pub temp01: i64,
    pub pred: i64,
    pub ith_cur: i64,
    pub ceil: i64,
}

/// Pure, I/O-free charging controller state machine.
pub struct ControlEngine {
    pub(crate) cfg: Config,
    pub(crate) policy: DevicePolicy,
    pub(crate) caps: PlatformCaps,
    pub(crate) thermal: ThermalState,
    pub(crate) gauge: GaugeTracker,
    pub(crate) pid: PidState,
    pub(crate) eff: EffThresholds,

    pub(crate) tick: u64,
    pub(crate) target_current: i64,
    pub(crate) last_written_ma: i64,
    pub(crate) last_win_voter: Option<VoteSource>,
    pub(crate) engaged: bool,
    pub(crate) active_proto: i64,
    pub(crate) full_term: FullTermTracker,
    pub(crate) dropped_to_5v: bool,
    pub(crate) ceiling: i64,
    pub(crate) proto_lost_hits: i64,
    pub(crate) saw_high_v: bool,
    pub(crate) done_full: bool,
    pub(crate) fetch_fail: i64,
    pub(crate) drop_count: i64,
    pub(crate) drop_limit_logged: bool,
    pub(crate) last_drop_ms: u64,
    pub(crate) drop_soc_ref: i64,
    pub(crate) drop_temp_ref: i64,
    pub(crate) drop_lo_since_ms: u64,
    pub(crate) gate_log_ms: u64,
    pub(crate) last_timer_reset_ms: u64,
    pub(crate) timer_reset_count: i64,
    pub(crate) peak_tracker: SustainedPeakTracker,
    pub(crate) throttle_hits: i64,
    pub(crate) renegotiate_until_ms: u64,
    pub(crate) cap_current: i64,
    pub(crate) cap_valid: bool,
    pub(crate) cap_logged: i64,
    pub(crate) cv_only: bool,
    pub(crate) cv_unlock_hits: i64,
    pub(crate) high_soc_ramp: bool,
    pub(crate) failsafe_hits: i64,
    pub(crate) failsafe_latched: bool,
    pub(crate) failsafe_since_ms: u64,
    pub(crate) failsafe_last_hit_ms: u64,
    pub(crate) failsafe_trip_count: u8,
    pub(crate) failsafe_trip_ibus: i64,
    pub(crate) session_ovp_cap_ma: Option<BusMa>,
    pub(crate) session_conservative_pps: bool,
    pub(crate) failsafe_breaker_logged: bool,
    pub(crate) preserve_chg_disable: bool,
    pub(crate) clean_unplug_exit: bool,
    pub(crate) zero_ibat_hits: i64,
    pub(crate) write_fail: bool,
    pub(crate) last_chgtype: i64,

    pub(crate) ufcs_boot: u8,
    pub(crate) vooc_boot: u8,
    pub(crate) pps_boot: u8,
    pub(crate) ufcs_last: u8,
    pub(crate) vooc_last: u8,
    pub(crate) pps_last: u8,
    pub(crate) bypass_buck_last: u8,
    pub(crate) fv_last: i64,
    pub(crate) gauge_last: i64,
    pub(crate) cell_series_cfg_last: u8,

    pub(crate) proto_safety_logged: bool,
    pub(crate) high_temp_hold: bool,
    pub(crate) high_temp_logged: bool,
    pub(crate) low_temp_hold: bool,
    pub(crate) low_temp_logged: bool,
    pub(crate) plc_hold: bool,
    pub(crate) plc_clear_hits: i64,
    pub(crate) plc_timeout_hits: i64,

    pub(crate) ladder_dead: bool,
    pub(crate) ladder_health_ms: u64,
    pub(crate) force_check_ms: u64,

    pub(crate) batt: BatteryLog,
    pub(crate) adapter_power: i64,
    pub(crate) cpa_power: i64,

    pub(crate) safety_shadow: KernelSafetyShadowTracker,
}

impl ControlEngine {
    pub fn new(
        mut cfg: Config,
        policy: DevicePolicy,
        caps: PlatformCaps,
        cvchg_loaded: bool,
    ) -> (Self, Vec<String>) {
        let mut init_logs = Vec::new();
        if let Some(warn) = cfg.above_device_fv_warning(&policy) {
            init_logs.push(warn);
        }
        let mut proto_safety_logged = false;
        if !cfg.enforce_protocol_safety() {
            init_logs.push("ALL_PROTOCOLS_DISABLED fail-closed -> PPS_ENABLE=1".to_string());
            proto_safety_logged = true;
        }
        let ladder_avail = cvchg_loaded && cfg.ladder_hook_enable == 1;
        let eff = compute_eff_thresholds_full(&cfg, 15, ladder_avail, policy.pps_no_ladder_clamp.0);
        let ufcs_last = cfg.ufcs_enable;
        let vooc_last = cfg.vooc_enable;
        let pps_last = cfg.pps_enable;
        let bypass_buck_last = cfg.bypass_force_buck;
        let fv_last = cfg.fv_target;
        let gauge_last = cfg.gauge_rate;
        let cell_series_cfg_last = cfg.cell_series;

        let engine = Self {
            cfg,
            policy,
            caps,
            thermal: ThermalState::default(),
            gauge: GaugeTracker::default(),
            pid: PidState::default(),
            eff,
            tick: 0,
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
            cell_series_cfg_last,
            proto_safety_logged,
            high_temp_hold: false,
            high_temp_logged: false,
            low_temp_hold: false,
            low_temp_logged: false,
            plc_hold: false,
            plc_clear_hits: 0,
            plc_timeout_hits: 0,
            ladder_dead: false,
            ladder_health_ms: 0,
            force_check_ms: 0,
            batt: BatteryLog::default(),
            adapter_power: 0,
            cpa_power: 0,
            safety_shadow: KernelSafetyShadowTracker::default(),
        };
        (engine, init_logs)
    }

    #[inline]
    pub fn is_ladder_avail(&self, cvchg_loaded: bool) -> bool {
        cvchg_loaded && self.cfg.ladder_hook_enable == 1 && !self.ladder_dead
    }

    pub fn temp_bounds(&self, warm_stat: Option<&WarmStat>) -> TempBounds {
        let proto = if self.batt.charge_type == 8 || self.batt.charge_type == 15 {
            Some(self.batt.charge_type)
        } else {
            None
        };
        effective_temp_bounds_for_proto(&self.cfg, &self.policy, warm_stat, proto)
    }

    pub fn refresh_eff(&mut self, cvchg_loaded: bool) {
        let chgtype = if self.batt.charge_type == 8 || self.batt.charge_type == 15 {
            self.batt.charge_type
        } else {
            15
        };
        let ladder_avail = self.is_ladder_avail(cvchg_loaded);
        self.eff = compute_eff_thresholds_full(
            &self.cfg,
            chgtype,
            ladder_avail,
            self.policy.pps_no_ladder_clamp.0,
        );
    }

    pub fn needs_health_check(&self, now_ms: u64) -> bool {
        now_ms.saturating_sub(self.ladder_health_ms) >= 60_000
    }

    pub fn phase_name(&self) -> &'static str {
        if self.failsafe_latched {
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
        }
    }

    pub fn state_snapshot(&self) -> StateSnapshot {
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
        let proto_replug_mask = u8::from(self.cfg.ufcs_enable != self.ufcs_boot)
            | (u8::from(self.cfg.vooc_enable != self.vooc_boot) << 1)
            | (u8::from(self.cfg.pps_enable != self.pps_boot) << 2);
        StateSnapshot {
            phase: self.phase_name(),
            engaged: self.engaged,
            cv_only: self.cv_only,
            target_ma: if self.engaged { self.target_current } else { 0 },
            ceiling_ma: ceil_v,
            thermal_pred: pred_v,
            timer_count: self.timer_reset_count,
            drop_count: self.drop_count,
            proto_replug_mask,
        }
    }

    pub fn thermal_snapshot(&self) -> ThermalSnapshot {
        let pred = if self.thermal.init {
            self.thermal.pred
        } else {
            self.batt.batt_temp
        };
        ThermalSnapshot {
            temp01: self.batt.batt_temp,
            pred,
            ith_cur: self.thermal.ith_cur,
            ceil: self.thermal.ceil,
        }
    }

    pub fn mark_write_fail(&mut self) {
        self.write_fail = true;
    }

    pub fn on_clear_chg_disable_failed(&mut self) {
        self.failsafe_latched = true;
        self.write_fail = true;
    }

    pub fn v_high_ok(&self) -> bool {
        self.batt.wired_vbus_mv > high_v_mv(self.batt.charge_type)
    }

    pub fn ibat_ibus(&self) -> BusMa {
        self.policy
            .cell_series
            .cell_to_bus(CellMa(self.batt.ibat_ma), self.v_high_ok())
    }

    pub fn effective_cap_ma(&self) -> i64 {
        match self.session_ovp_cap_ma {
            Some(ovp) if self.cap_current > 0 => self.cap_current.min(ovp.0),
            Some(ovp) => ovp.0,
            None => self.cap_current,
        }
    }

    pub(crate) fn record_failsafe_latch(&mut self) -> BusMa {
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

    fn csv_snapshot(&self, note: &str) -> CsvRowData {
        CsvRowData {
            soc: self.batt.ui_soc,
            vbat_mv: self.batt.vbat_mv,
            ibat_ma: self.batt.ibat_ma,
            temp01: self.batt.batt_temp,
            vbus_mv: self.batt.wired_vbus_mv,
            chgtype: self.batt.charge_type,
            target_ma: self.target_current,
            note: note.to_string(),
        }
    }

    fn push_csv(&self, actions: &mut Vec<TickAction>, note: &str) {
        actions.push(TickAction::CsvRow(self.csv_snapshot(note)));
    }

    fn push_log(actions: &mut Vec<TickAction>, msg: String) {
        actions.push(TickAction::Log(msg));
    }

    fn build_hook_intent(&self, warm_stat: Option<&WarmStat>, cvchg_loaded: bool) -> HookIntent {
        let tb = self.temp_bounds(warm_stat);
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

        let ladder_avail = self.is_ladder_avail(cvchg_loaded);
        let want_ladder = allow
            && ladder_avail
            && need_ladder_hook(self.eff.setpoint_mv(), &self.policy, self.batt.charge_type);

        HookIntent {
            allow,
            warm_allow,
            want_full: allow && self.cfg.full_hook_enable == 1,
            want_ladder,
            ladder_mv: self.eff.ladder_mv,
            want_warm: warm_allow,
            want_pdo: allow && self.batt.charge_type == 15,
            want_shell_inject: warm_allow
                && self.cfg.shell_temp_inject == 1
                && self.caps.has_shell_back_tz,
            shell_inject_val: self.cfg.shell_temp_inject_val,
            temp_bounds: tb,
            engaged: self.engaged,
            batt_temp: self.batt.batt_temp,
            charge_type: self.batt.charge_type,
            wired_online: self.batt.wired_online,
            failsafe_latched: self.failsafe_latched,
            done_full: self.done_full,
            cfg_full_hook_enable: self.cfg.full_hook_enable,
            cfg_ladder_hook_enable: self.cfg.ladder_hook_enable,
            cfg_shell_temp_inject: self.cfg.shell_temp_inject,
            eff_setpoint: self.eff.setpoint,
            ladder_dead: self.ladder_dead,
            no_ladder_clamp_mv: self
                .policy
                .no_ladder_clamp_for_proto(self.batt.charge_type)
                .0,
        }
    }

    /// Evaluate `puc_stat` kernel health string; disables `ladder_hook` if poisoned or kprobe dead.
    pub fn apply_ladder_health(&mut self, puc_stat: &str, ladder_hook_on: bool) -> Vec<TickAction> {
        let mut actions = Vec::new();
        let parts: Vec<&str> = puc_stat.split_whitespace().collect();
        if parts.len() < 4 {
            return actions;
        }
        let kp = parts[2];
        let poison = parts[3];
        if kp == "1" && poison == "0" {
            self.ladder_dead = false;
            return actions;
        }
        if !ladder_hook_on {
            return actions;
        }
        if kp == "0" {
            Self::push_log(
                &mut actions,
                format!(
                    "LADDER_HOOK_DEAD kprobe_ok=0 puc_stat=[{}] -> off",
                    puc_stat
                ),
            );
            self.push_csv(&mut actions, "LADDER_NOHOOK");
            actions.push(TickAction::DisableLadderHook);
            self.ladder_dead = true;
        } else if poison == "1" {
            Self::push_log(
                &mut actions,
                format!(
                    "LADDER_HOOK_DEAD poisoned=1 puc_stat=[{}] -> off",
                    puc_stat
                ),
            );
            self.push_csv(&mut actions, "LADDER_DEAD");
            actions.push(TickAction::DisableLadderHook);
            self.ladder_dead = true;
        }
        actions
    }

    pub(crate) fn reset_state_for_release(&mut self, mode: ReleaseMode) {
        self.force_check_ms = 0;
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
        if mode != ReleaseMode::KeepChgDisable {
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

        if mode == ReleaseMode::KeepThermal {
            self.dropped_to_5v = true;
        } else {
            self.thermal.clear_all();
            self.dropped_to_5v = false;
            self.target_current = 0;
            self.ceiling = 0;
        }
    }

    fn emit_release(
        &mut self,
        actions: &mut Vec<TickAction>,
        mode: ReleaseMode,
        clear_proto_disables: bool,
        sync_proto: bool,
    ) {
        actions.push(TickAction::Release {
            mode,
            clear_proto_disables,
            sync_proto,
        });
        self.reset_state_for_release(mode);
    }

    fn emit_release_all(&mut self, actions: &mut Vec<TickAction>, mode: ReleaseMode) {
        self.emit_release(actions, mode, true, false);
    }

    fn emit_release_and_sync_proto(&mut self, actions: &mut Vec<TickAction>, mode: ReleaseMode) {
        if self.high_temp_hold {
            self.emit_release(actions, mode, true, false);
        } else {
            self.emit_release(actions, mode, false, true);
        }
    }

    fn emit_write_current(
        &mut self,
        actions: &mut Vec<TickAction>,
        mut val_ma: i64,
        force_wr: bool,
    ) -> bool {
        if val_ma < 0 {
            val_ma = 0;
        }
        let eff_cap = self.effective_cap_ma();
        if eff_cap > 0 && val_ma > eff_cap {
            val_ma = eff_cap;
        }
        let mut ufcs_dedup = false;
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
                ufcs_dedup = true;
            }
        }
        let proto = self.batt.charge_type;
        if proto != 8 && proto != 15 {
            Self::push_log(actions, format!("WRITE unsupported chgtype={}", proto));
            return false;
        }
        self.last_written_ma = val_ma;
        actions.push(TickAction::WriteCurrent {
            proto,
            ma: val_ma,
            force: force_wr,
            ufcs_dedup,
        });
        true
    }

    fn note_win_voter(
        &mut self,
        actions: &mut Vec<TickAction>,
        win_voter: VoteSource,
        target: BusMa,
        wrote: bool,
    ) {
        if self.last_win_voter != Some(win_voter) {
            self.last_win_voter = Some(win_voter);
            if wrote {
                Self::push_log(
                    actions,
                    format!(
                        "ARBITER win={} target={}mA cap={} ceiling={}",
                        win_voter.as_str(),
                        target.0,
                        self.cap_current,
                        self.ceiling
                    ),
                );
            }
        }
    }

    fn run_thermal_step(&mut self, actions: &mut Vec<TickAction>, now_t: u64) -> i64 {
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
        actions.push(TickAction::WriteThermalFile);
        ceil.0
    }

    pub(crate) fn set_cv_only(&mut self, actions: &mut Vec<TickAction>) {
        if self.cv_only {
            if self.batt.ui_soc < self.cfg.soc_cv_only
                && self.batt.vbat_mv < self.eff.setpoint - 30
            {
                self.cv_unlock_hits += 1;
                if self.cv_unlock_hits >= 10 {
                    self.cv_only = false;
                    self.cv_unlock_hits = 0;
                    Self::push_log(
                        actions,
                        format!(
                            "CV_UNLATCH soc={} < {} vbat={} < {} -> resume raise",
                            self.batt.ui_soc,
                            self.cfg.soc_cv_only,
                            self.batt.vbat_mv,
                            self.eff.setpoint - 30
                        ),
                    );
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
                    Self::push_log(
                        actions,
                        format!(
                            "HIGH_SOC_GENTLE_RAMP soc={} vbat={} < stop={} -> defer CV_ONLY until stop zone",
                            self.batt.ui_soc, self.batt.vbat_mv, self.eff.stop
                        ),
                    );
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
            let _ = self.emit_write_current(actions, self.target_current, false);
            Self::push_log(
                actions,
                format!(
                    "CV_ONLY soc={} vbat={} target={} (no raise)",
                    self.batt.ui_soc, self.batt.vbat_mv, self.target_current
                ),
            );
        } else {
            Self::push_log(
                actions,
                format!(
                    "CV_ONLY soc={} vbat={} (no raise; initial target follows)",
                    self.batt.ui_soc, self.batt.vbat_mv
                ),
            );
        }
        self.push_csv(actions, "CV_ONLY");
    }

    pub(crate) fn set_initial_target(
        &mut self,
        actions: &mut Vec<TickAction>,
        now_t: u64,
        kernel_safety_limit: Option<BusMa>,
    ) {
        let ceiling_init = self.run_thermal_step(actions, now_t);
        self.ceiling = ceiling_init;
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
        if let Some(ks) = kernel_safety_limit {
            self.target_current = self.target_current.min(ks.0.max(0));
        }
        let eff_cap = self.effective_cap_ma();
        self.target_current = self
            .target_current
            .min(eff_cap)
            .min(ceiling_init)
            .max(0);
    }

    pub(crate) fn handle_proto_switch(
        &mut self,
        actions: &mut Vec<TickAction>,
        now: u64,
        cvchg_loaded: bool,
        kernel_safety_limit: Option<BusMa>,
    ) -> bool {
        let prev = self.last_chgtype;
        let next = self.batt.charge_type;
        if prev == 8 || prev == 15 {
            actions.push(TickAction::ClearProtoCurr(prev));
        }
        Self::push_log(
            actions,
            format!(
                "PROTO_SWITCH {} -> {}; old CURR cleared & protocol state reset",
                prev, next
            ),
        );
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
                self.refresh_eff(cvchg_loaded);
                self.set_initial_target(actions, now, kernel_safety_limit);
                return self.emit_write_current(actions, self.target_current, false);
            }
        }
        true
    }

    fn update_cap(&mut self, actions: &mut Vec<TickAction>, adapter_imax: i64) -> bool {
        let aimax = if self.batt.charge_type == 15 {
            adapter_imax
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
                    Self::push_log(
                        actions,
                        format!(
                            "CAP proto={} power={} mW -> {} mA (cap_max={} pps_cap={})",
                            self.batt.charge_type,
                            pc.power_mw,
                            self.cap_current,
                            self.cfg.cap_max,
                            self.cfg.pps_cap_max
                        ),
                    );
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

    fn observe_kernel_safety(
        &mut self,
        actions: &mut Vec<TickAction>,
        res: &KernelSafetyParseResult,
    ) -> Option<BusMa> {
        if !self.engaged || !self.caps.supports_proto(self.batt.charge_type) {
            return None;
        }
        for line in self
            .safety_shadow
            .observe(self.batt.charge_type, res, BusMa(self.target_current))
        {
            Self::push_log(actions, line);
        }
        res.vote.as_ref().map(|v| BusMa(v.limit.0.max(0)))
    }

    /// Pure hot-reload handler invoked whenever `cvchg.conf` changes on disk (or in tests/sim).
    pub fn apply_config_update(
        &mut self,
        cfg: Config,
        new_policy: DevicePolicy,
        now_ms: u64,
        cvchg_loaded: bool,
    ) -> Vec<TickAction> {
        let mut actions = Vec::new();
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
                    now_ms,
                );
            }
            Self::push_log(
                &mut actions,
                format!(
                    "CELL_SERIES hot-reloaded cfg={} -> {} (source={})",
                    self.cfg.cell_series,
                    self.policy.cell_series.as_str(),
                    self.policy.cell_series_source
                ),
            );
        }
        if let Some(warn) = self.cfg.above_device_fv_warning(&self.policy) {
            Self::push_log(&mut actions, warn);
        }
        if !self.cfg.enforce_protocol_safety() {
            if !self.proto_safety_logged {
                Self::push_log(
                    &mut actions,
                    "ALL_PROTOCOLS_DISABLED fail-closed -> PPS_ENABLE=1".to_string(),
                );
                self.proto_safety_logged = true;
            }
        } else {
            self.proto_safety_logged = false;
        }
        self.refresh_eff(cvchg_loaded);
        self.emit_hot_config_actions(&mut actions);
        actions
    }

    fn emit_hot_config_actions(&mut self, actions: &mut Vec<TickAction>) {
        if self.cfg.ufcs_enable != self.ufcs_last
            || self.cfg.vooc_enable != self.vooc_last
            || self.cfg.pps_enable != self.pps_last
        {
            self.ufcs_last = self.cfg.ufcs_enable;
            self.vooc_last = self.cfg.vooc_enable;
            self.pps_last = self.cfg.pps_enable;
            if !self.high_temp_hold {
                actions.push(TickAction::SyncProtoSwitches);
                Self::push_log(
                    actions,
                    format!(
                        "PROTO_SWITCHES changed ufcs={} vooc={} pps={} -> replug required",
                        self.cfg.ufcs_enable, self.cfg.vooc_enable, self.cfg.pps_enable
                    ),
                );
            } else {
                Self::push_log(
                    actions,
                    format!(
                        "PROTO_SWITCHES changed ufcs={} vooc={} pps={} during high_temp_hold (deferred)",
                        self.cfg.ufcs_enable, self.cfg.vooc_enable, self.cfg.pps_enable
                    ),
                );
            }
        }
        if self.cfg.bypass_force_buck != self.bypass_buck_last {
            self.bypass_buck_last = self.cfg.bypass_force_buck;
            if !self.high_temp_hold {
                actions.push(TickAction::SyncPlcForceBuck(
                    self.cfg.bypass_force_buck == 1,
                ));
                Self::push_log(
                    actions,
                    format!("BYPASS_FORCE_BUCK={} hot-applied", self.cfg.bypass_force_buck),
                );
            } else {
                Self::push_log(
                    actions,
                    format!(
                        "BYPASS_FORCE_BUCK={} changed during high_temp_hold (deferred)",
                        self.cfg.bypass_force_buck
                    ),
                );
            }
        }
        if self.cfg.fv_target != self.fv_last {
            self.fv_last = self.cfg.fv_target;
            if self.engaged {
                actions.push(TickAction::HotApplyFvTarget(self.cfg.fv_target));
                Self::push_log(actions, format!("FV_TARGET={} hot-applied", self.cfg.fv_target));
            }
        }
        if self.cfg.gauge_rate != self.gauge_last {
            self.gauge_last = self.cfg.gauge_rate;
            if self.engaged && self.caps.has_gauge_update {
                actions.push(TickAction::HotApplyGaugeRate(self.cfg.gauge_rate));
                Self::push_log(actions, format!("GAUGE_RATE={} hot-applied", self.cfg.gauge_rate));
            }
        }
    }

    /// Pure startup state initialization (replaces the pre-loop startup block in `run_loop`).
    pub fn init_session(&mut self, obs: &StartupObs) -> Vec<TickAction> {
        let mut actions = Vec::new();
        let tb_init = self.temp_bounds(obs.warm_stat.as_ref());
        Self::push_log(
            &mut actions,
            format!(
                "cvchg {} (Rust / {} {} soc={} kmi={} profile={}) start DRY_RUN={} thermal_tgt={} floor={} setpoint={} pps_sp={} pps_clamp={} fv={} red={} failsafe={} hold={} max_temp={} resume_temp={} cv_soc={} cv_vbat={} ufcs={} vooc={} pps={} bypass_buck={} ladder={}/+{}mv full_hook={} cap_max={} pps_cap={} div={}",
                MODULE_VERSION,
                self.policy.model,
                self.policy.cell_series.as_str(),
                self.policy.soc_vendor.as_str(),
                self.policy.kmi_key,
                self.policy.profile_label,
                u8::from(obs.dry_run),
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
            ),
        );

        let ht_active = is_ht_hold_active(
            obs.ht_hold_exists,
            obs.init_temp,
            tb_init.engage_max.0,
            tb_init.engage_resume.0,
        );
        Self::push_log(&mut actions, "STARTUP_CLEANUP stale forces".to_string());
        if ht_active {
            self.high_temp_hold = true;
            self.high_temp_logged = true;
            if let Some(t) = obs.init_temp {
                if t >= tb_init.engage_max.0 {
                    actions.push(TickAction::SetHtHold(true));
                }
            }
            self.emit_release_all(&mut actions, ReleaseMode::Full);
            actions.push(TickAction::SyncPlcForceBuck(false));
            Self::push_log(
                &mut actions,
                format!(
                    "STARTUP_HIGH_TEMP_HOLD temp={} max={} resume={} -> stock (protocol switches deferred)",
                    obs.init_temp
                        .map(|v| v.to_string())
                        .unwrap_or_else(|| "NA".into()),
                    tb_init.engage_max.0,
                    tb_init.engage_resume.0
                ),
            );
        } else if obs.ht_hold_exists {
            actions.push(TickAction::SetHtHold(false));
            self.emit_release_and_sync_proto(&mut actions, ReleaseMode::Full);
            Self::push_log(
                &mut actions,
                format!(
                    "HIGH_TEMP_RESUME_STARTUP temp={} <= {} ufcs={} vooc={} pps={}",
                    obs.init_temp
                        .map(|v| v.to_string())
                        .unwrap_or_else(|| "NA".into()),
                    tb_init.engage_resume.0,
                    self.cfg.ufcs_enable,
                    self.cfg.vooc_enable,
                    self.cfg.pps_enable
                ),
            );
        } else {
            self.emit_release_and_sync_proto(&mut actions, ReleaseMode::Full);
            Self::push_log(
                &mut actions,
                format!(
                    "PROTO_SWITCHES ufcs={} vooc={} pps={} bypass_buck={} (replug required after proto change)",
                    self.cfg.ufcs_enable,
                    self.cfg.vooc_enable,
                    self.cfg.pps_enable,
                    self.cfg.bypass_force_buck
                ),
            );
        }

        if !self.high_temp_hold && obs.plc_on {
            self.plc_hold = true;
            self.plc_clear_hits = 0;
            self.plc_timeout_hits = 0;
            Self::push_log(
                &mut actions,
                format!(
                    "STARTUP_PLC_BYPASS_HOLD status={} -> defer engage to stock",
                    if obs.plc_status.is_empty() {
                        "NA"
                    } else {
                        &obs.plc_status
                    }
                ),
            );
        }

        self.ladder_health_ms = obs.now_ms;
        self.last_drop_ms = obs.now_ms;
        actions.push(TickAction::WriteStateFile);
        actions
    }

    /// Pure post-TIMER_RESET state completion shared identically by real hardware, simulator, and CSV replay.
    pub fn finish_timer_reset(
        &mut self,
        post_batt: Option<BatteryLog>,
        post_now_ms: u64,
        renego_ok: bool,
        pulse_ms: u64,
        poll: u32,
        cvchg_loaded: bool,
    ) -> Vec<TickAction> {
        let mut actions = Vec::new();
        if let Some(b) = post_batt {
            self.batt = b;
            self.refresh_eff(cvchg_loaded);
        }
        self.timer_reset_count += 1;
        self.saw_high_v = renego_ok;
        if !renego_ok && self.batt.wired_online == 1 && self.batt.charge_type != 14 {
            self.renegotiate_until_ms = post_now_ms.saturating_add(8000);
        } else {
            self.renegotiate_until_ms = 0;
        }
        self.last_timer_reset_ms = post_now_ms;
        self.last_written_ma = -1;
        self.peak_tracker.reset();
        self.throttle_hits = 0;
        self.thermal.reset_window(self.batt.batt_temp, post_now_ms);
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
            post_now_ms,
        );
        self.pid
            .reset_after_timer_reset(&self.eff, self.batt.vbat_mv, post_now_ms);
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
        Self::push_log(
            &mut actions,
            format!(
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
            ),
        );
        self.push_csv(&mut actions, "TIMER_DONE");
        actions.push(TickAction::WriteStateFile);
        actions
    }

    /// Execute one pure, deterministic control-loop tick from `TickObs`, returning all side effects,
    /// desired sleep interval, and optional exit code.
    pub fn step_tick(&mut self, obs: &TickObs) -> TickOutcome {
        let mut actions = Vec::new();
        self.tick += 1;
        let tlog = self.tick <= 5 || self.tick % 10 == 0;
        let usb_on_str = match obs.usb_online {
            Some(true) => "1",
            Some(false) => "0",
            None => "NA",
        };
        if tlog {
            Self::push_log(
                &mut actions,
                format!("TICK {} phase=loop_enter online={}", self.tick, usb_on_str),
            );
        }

        self.emit_hot_config_actions(&mut actions);

        if let Some(early) = self.step_ingest_and_housekeeping(obs, tlog, &mut actions) {
            return early;
        }
        if self.batt.wired_online != 1 {
            return self.step_offline(obs, usb_on_str, actions);
        }
        if let Some(early) = self.step_failsafe_guard(obs, &mut actions) {
            return early;
        }

        let tb = self.temp_bounds(obs.warm_stat.as_ref());
        if let Some(early) = self.step_temp_and_plc_guards(obs, tb, &mut actions) {
            return early;
        }

        let hi_pre = self.build_hook_intent(obs.warm_stat.as_ref(), obs.cvchg_loaded);
        actions.push(TickAction::SyncKernelHooks(hi_pre));

        if let Some(early) = self.step_session_gates_and_engage(obs, &mut actions) {
            return early;
        }
        self.step_active_control(obs, tb, actions)
    }

    fn step_ingest_and_housekeeping(
        &mut self,
        obs: &TickObs,
        tlog: bool,
        actions: &mut Vec<TickAction>,
    ) -> Option<TickOutcome> {
        let valid_batt = obs.batt.as_ref().filter(|b| {
            is_valid_cell_vbat_mv(b.vbat_mv)
                && (-200..=800).contains(&b.batt_temp)
                && (0..=100).contains(&b.ui_soc)
                && (b.wired_online == 0 || b.wired_online == 1)
        });
        let Some(b) = valid_batt else {
            self.fetch_fail += 1;
            Self::push_log(actions, format!("FETCH_FAIL x{}", self.fetch_fail));
            if self.fetch_fail >= 3 {
                if self.failsafe_latched && obs.usb_online == Some(true) {
                    Self::push_log(
                        actions,
                        "FETCH_FAIL x3 (failsafe_latched=1 online=1) -> release keep_chg_disable & exit"
                            .to_string(),
                    );
                    self.preserve_chg_disable = true;
                    self.emit_release_all(actions, ReleaseMode::KeepChgDisable);
                } else {
                    Self::push_log(actions, "FETCH_FAIL x3 -> release all & exit".to_string());
                    self.emit_release_all(actions, ReleaseMode::Full);
                }
                return Some(TickOutcome::exit(std::mem::take(actions), 1));
            }
            actions.push(TickAction::WriteStateFile);
            return Some(TickOutcome::sleep(std::mem::take(actions), 2000));
        };
        self.fetch_fail = 0;
        self.batt = b.clone();
        self.adapter_power = obs.adapter_power;
        self.cpa_power = obs.cpa_power;

        if tlog {
            Self::push_log(
                actions,
                format!(
                    "TICK {} phase=fetched type={} temp={} soc={} ibat={} vbat={}",
                    self.tick,
                    self.batt.charge_type,
                    self.batt.batt_temp,
                    self.batt.ui_soc,
                    self.batt.ibat_ma,
                    self.batt.vbat_mv
                ),
            );
        }

        self.update_cap(actions, obs.adapter_imax);
        self.refresh_eff(obs.cvchg_loaded);

        if self.write_fail {
            if self.failsafe_latched && obs.usb_online == Some(true) {
                Self::push_log(
                    actions,
                    "WRITE_FAIL (failsafe_latched=1 online=1) -> release keep_chg_disable & exit"
                        .to_string(),
                );
                self.preserve_chg_disable = true;
                self.emit_release_all(actions, ReleaseMode::KeepChgDisable);
            } else {
                Self::push_log(actions, "WRITE_FAIL -> release/exit".to_string());
                self.emit_release_all(actions, ReleaseMode::Full);
            }
            return Some(TickOutcome::exit(std::mem::take(actions), 1));
        }

        let now = obs.now_ms;
        let v_high_sample = self.v_high_ok();
        self.gauge.update_sample(
            CellMv(self.batt.vbat_mv),
            CellMa(self.batt.ibat_ma),
            self.policy.cell_series,
            v_high_sample,
            now,
        );

        if self.engaged
            && self.caps.has_gauge_update
            && !self.failsafe_latched
            && self.batt.wired_online == 1
            && self.caps.supports_proto(self.batt.charge_type)
            && self.gauge.slow_mode
            && (self.gauge.engage_ms == 0 || now.saturating_sub(self.gauge.engage_ms) >= 6000)
            && (self.gauge.rearm_ms == 0 || now.saturating_sub(self.gauge.rearm_ms) >= 15_000)
        {
            actions.push(TickAction::RearmGaugeUpdate(self.cfg.gauge_rate));
            self.gauge.rearm_ms = now;
            Self::push_log(
                actions,
                format!(
                    "GAUGE_REARM age={}ms dt={}ms slow=1 -> GAUGE_UPDATE={}",
                    now.saturating_sub(self.gauge.change_ms),
                    self.gauge.dt_ms,
                    self.cfg.gauge_rate
                ),
            );
        }

        if now.saturating_sub(self.ladder_health_ms) >= 60_000 {
            self.ladder_health_ms = now;
            if let Some(ref hs) = obs.health {
                let ps = hs.puc_stat.as_deref().unwrap_or("");
                let ws = hs.warm_stat_raw.as_deref().unwrap_or("");
                let pds = hs.pdo_stat.as_deref().unwrap_or("");
                Self::push_log(
                    actions,
                    format!(
                        "HEALTH tick hook_on={} full_on={} warm_on={} pdo_on={} sh_inj={} plc={} type={} temp={} soc={} puc_stat=[{}] warm_stat=[{}] pdo_stat=[{}]",
                        u8::from(hs.ladder_hook_on),
                        u8::from(hs.full_hook_on),
                        u8::from(hs.warm_hook_on),
                        u8::from(hs.pdo_hook_on),
                        u8::from(hs.shell_inject_on),
                        u8::from(self.plc_hold),
                        self.batt.charge_type,
                        self.batt.batt_temp,
                        self.batt.ui_soc,
                        ps,
                        ws,
                        pds
                    ),
                );
                if let Some(ref ps_s) = hs.puc_stat {
                    let h_acts = self.apply_ladder_health(ps_s, hs.ladder_hook_on);
                    actions.extend(h_acts);
                }
            }
        }
        None
    }

    fn step_offline(
        &mut self,
        obs: &TickObs,
        usb_on_str: &str,
        mut actions: Vec<TickAction>,
    ) -> TickOutcome {
        if obs.usb_online != Some(true) {
            self.clean_unplug_exit = true;
            if self.engaged {
                self.emit_release(&mut actions, ReleaseMode::Full, self.high_temp_hold, false);
            }
            Self::push_log(
                &mut actions,
                format!("unplugged (usb_online={}), exit", usb_on_str),
            );
            return TickOutcome::exit(actions, 0);
        }
        if self.failsafe_latched {
            let hi = self.build_hook_intent(obs.warm_stat.as_ref(), obs.cvchg_loaded);
            actions.push(TickAction::SyncKernelHooks(hi));
            actions.push(TickAction::SetChgDisable);
            self.push_csv(&mut actions, "FAILSAFE_HOLD");
            actions.push(TickAction::WriteStateFile);
            return TickOutcome::sleep(actions, 1000);
        }
        if obs.plc_on {
            self.plc_clear_hits = 0;
            self.plc_timeout_hits = 0;
            if !self.plc_hold || self.engaged {
                Self::push_log(
                    &mut actions,
                    format!(
                        "PLC_BYPASS_HOLD status={} online=0 type={} -> release to stock",
                        if obs.plc_status.is_empty() { "NA" } else { &obs.plc_status },
                        self.batt.charge_type
                    ),
                );
                self.push_csv(&mut actions, "PLC_BYPASS");
                self.emit_release_and_sync_proto(&mut actions, ReleaseMode::Full);
                self.plc_hold = true;
            } else {
                let hi = self.build_hook_intent(obs.warm_stat.as_ref(), obs.cvchg_loaded);
                actions.push(TickAction::SyncKernelHooks(hi));
            }
            actions.push(TickAction::WriteStateFile);
            return TickOutcome::sleep(actions, 2000);
        }
        if self.engaged {
            self.emit_release_and_sync_proto(&mut actions, ReleaseMode::Full);
            self.proto_lost_hits += 1;
            Self::push_log(
                &mut actions,
                format!(
                    "PROTO_LOST type={} vbat={} ibat={} usb_online=1 hits={} -> wait re-negotiate (not exit)",
                    self.batt.charge_type,
                    self.batt.vbat_mv,
                    self.batt.ibat_ma,
                    self.proto_lost_hits
                ),
            );
            self.push_csv(&mut actions, "PROTO_LOST");
        } else {
            let hi = self.build_hook_intent(obs.warm_stat.as_ref(), obs.cvchg_loaded);
            actions.push(TickAction::SyncKernelHooks(hi));
        }
        actions.push(TickAction::WriteStateFile);
        TickOutcome::sleep(actions, 2000)
    }

    fn step_failsafe_guard(
        &mut self,
        obs: &TickObs,
        actions: &mut Vec<TickAction>,
    ) -> Option<TickOutcome> {
        let now = obs.now_ms;
        if self.failsafe_latched {
            let hi = self.build_hook_intent(obs.warm_stat.as_ref(), obs.cvchg_loaded);
            actions.push(TickAction::SyncKernelHooks(hi));
            if self.batt.vbat_mv < self.cfg.failsafe_recover_mv {
                actions.push(TickAction::ClearChgDisable);
                Self::push_log(
                    actions,
                    format!(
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
                    ),
                );
                self.push_csv(actions, "FAILSAFE_RECOVER");
                self.failsafe_latched = false;
                self.failsafe_hits = 0;
                self.failsafe_since_ms = 0;
                self.failsafe_last_hit_ms = 0;
                self.emit_release_and_sync_proto(actions, ReleaseMode::Full);
                self.pid.last_ms = now;
                actions.push(TickAction::WriteStateFile);
                return Some(TickOutcome::sleep(std::mem::take(actions), 2000));
            }
            actions.push(TickAction::SetChgDisable);
            self.push_csv(actions, "FAILSAFE_HOLD");
            actions.push(TickAction::WriteStateFile);
            return Some(TickOutcome::sleep(std::mem::take(actions), 1000));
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
                let _ = self.emit_write_current(actions, self.target_current, false);
            }
            let permanent_cv = self.cv_only && self.batt.ui_soc >= self.cfg.soc_cv_only;
            self.cv_only = true;
            if self
                .pid
                .latch_hard_red_soft_cap(BusMa(self.target_current), permanent_cv, now)
            {
                Self::push_log(
                    actions,
                    format!(
                        "SOFT_CAP_LOCKED cap={}mA episodes={} (via FAILSAFE) -> hold platform",
                        self.pid
                            .soft_cap_ma
                            .map(|c| c.0)
                            .unwrap_or(self.target_current),
                        self.pid.hard_red_episodes
                    ),
                );
                self.push_csv(actions, "SOFT_CAP_LOCK");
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
                Self::push_log(
                    actions,
                    format!(
                        "FAILSAFE vbat={} hits={}/{} fresh={} target={}",
                        self.batt.vbat_mv,
                        self.failsafe_hits,
                        self.cfg.failsafe_hold_ticks,
                        u8::from(self.gauge.fresh),
                        self.target_current
                    ),
                );
                self.push_csv(actions, "FAILSAFE");
            }
            if self.failsafe_hits >= self.cfg.failsafe_hold_ticks && !self.failsafe_latched {
                let next_cap = self.record_failsafe_latch();
                let hi = self.build_hook_intent(obs.warm_stat.as_ref(), obs.cvchg_loaded);
                actions.push(TickAction::SyncKernelHooks(hi));
                actions.push(TickAction::SetChgDisable);
                Self::push_log(
                    actions,
                    format!(
                        "FAILSAFE latch {} >= {} (trip={}/{} next_cap={}mA) -> CHG_DISABLE (no release)",
                        self.failsafe_hits,
                        self.cfg.failsafe_hold_ticks,
                        self.failsafe_trip_count,
                        FAILSAFE_MAX_TRIPS,
                        next_cap.0
                    ),
                );
            }
            actions.push(TickAction::WriteStateFile);
            return Some(TickOutcome::sleep(std::mem::take(actions), 500));
        }

        self.failsafe_hits = 0;
        self.failsafe_since_ms = 0;
        self.failsafe_last_hit_ms = 0;
        self.failsafe_trip_ibus = 0;
        None
    }

    fn step_temp_and_plc_guards(
        &mut self,
        obs: &TickObs,
        tb: TempBounds,
        actions: &mut Vec<TickAction>,
    ) -> Option<TickOutcome> {
        // High-temp fallback to stock (single unified entry `effective_temp_bounds`)
        if self.batt.batt_temp >= tb.engage_max.0 {
            if self.engaged {
                Self::push_log(
                    actions,
                    format!(
                        "HIGH_TEMP_RELEASE temp={} >= {} (proto={}) -> stock",
                        self.batt.batt_temp, tb.engage_max.0, self.active_proto
                    ),
                );
                self.push_csv(actions, "HIGH_TEMP_RELEASE");
                self.high_temp_logged = false;
            }
            if !self.high_temp_logged || !obs.ht_hold_exists {
                let tag = if !self.high_temp_logged { "" } else { " (re-hold)" };
                if !self.engaged || self.high_temp_logged {
                    Self::push_log(
                        actions,
                        format!(
                            "HIGH_TEMP_HOLD temp={} >= {} -> wait <= {}{}",
                            self.batt.batt_temp, tb.engage_max.0, tb.engage_resume.0, tag
                        ),
                    );
                    self.push_csv(actions, "HIGH_TEMP_HOLD");
                }
                self.emit_release_all(actions, ReleaseMode::Full);
                actions.push(TickAction::SyncPlcForceBuck(false));
                actions.push(TickAction::SetHtHold(true));
                self.high_temp_logged = true;
            } else {
                actions.push(TickAction::ClearKernelHooksAndShell);
            }
            self.high_temp_hold = true;
            actions.push(TickAction::WriteStateFile);
            return Some(TickOutcome::sleep(std::mem::take(actions), 5000));
        } else if self.high_temp_hold {
            if self.batt.batt_temp <= tb.engage_resume.0 {
                actions.push(TickAction::SetHtHold(false));
                self.high_temp_hold = false;
                self.high_temp_logged = false;
                actions.push(TickAction::SyncProtoSwitches);
                Self::push_log(
                    actions,
                    format!(
                        "HIGH_TEMP_RESUME temp={} <= {} ufcs={} vooc={} pps={}",
                        self.batt.batt_temp,
                        tb.engage_resume.0,
                        self.cfg.ufcs_enable,
                        self.cfg.vooc_enable,
                        self.cfg.pps_enable
                    ),
                );
            } else {
                if self.engaged {
                    self.emit_release_all(actions, ReleaseMode::Full);
                } else {
                    actions.push(TickAction::ClearKernelHooksAndShell);
                }
                actions.push(TickAction::WriteStateFile);
                return Some(TickOutcome::sleep(std::mem::take(actions), 5000));
            }
        }

        // Low-temp fallback to stock (<15.0C hold, >=17.0C resume)
        if self.batt.batt_temp < LOW_TEMP_HOLD_01C {
            if self.engaged {
                Self::push_log(
                    actions,
                    format!(
                        "LOW_TEMP_RELEASE temp={} < {} (proto={}) -> stock",
                        self.batt.batt_temp, LOW_TEMP_HOLD_01C, self.active_proto
                    ),
                );
                self.push_csv(actions, "LOW_TEMP_RELEASE");
                self.low_temp_logged = false;
            }
            if !self.low_temp_logged {
                if !self.engaged {
                    Self::push_log(
                        actions,
                        format!(
                            "LOW_TEMP_HOLD temp={} < {} -> wait >= {}",
                            self.batt.batt_temp, LOW_TEMP_HOLD_01C, LOW_TEMP_RESUME_01C
                        ),
                    );
                    self.push_csv(actions, "LOW_TEMP_HOLD");
                }
                self.emit_release_and_sync_proto(actions, ReleaseMode::Full);
                self.low_temp_logged = true;
            } else {
                actions.push(TickAction::ClearKernelHooksAndShell);
            }
            self.low_temp_hold = true;
            actions.push(TickAction::WriteStateFile);
            return Some(TickOutcome::sleep(std::mem::take(actions), 5000));
        } else if self.low_temp_hold {
            if self.batt.batt_temp >= LOW_TEMP_RESUME_01C {
                self.low_temp_hold = false;
                self.low_temp_logged = false;
                Self::push_log(
                    actions,
                    format!(
                        "LOW_TEMP_RESUME temp={} >= {} -> re-allow engage",
                        self.batt.batt_temp, LOW_TEMP_RESUME_01C
                    ),
                );
                self.push_csv(actions, "LOW_TEMP_RESUME");
            } else {
                if self.engaged {
                    self.emit_release_and_sync_proto(actions, ReleaseMode::Full);
                } else {
                    actions.push(TickAction::ClearKernelHooksAndShell);
                }
                actions.push(TickAction::WriteStateFile);
                return Some(TickOutcome::sleep(std::mem::take(actions), 5000));
            }
        }

        // ColorOS PLC bypass charging yield
        if obs.plc_on {
            self.plc_clear_hits = 0;
            self.plc_timeout_hits = 0;
            if !self.plc_hold || self.engaged {
                Self::push_log(
                    actions,
                    format!(
                        "PLC_BYPASS_HOLD status={} type={} soc={} temp={} vbat={} -> release to stock",
                        if obs.plc_status.is_empty() { "NA" } else { &obs.plc_status },
                        self.batt.charge_type,
                        self.batt.ui_soc,
                        self.batt.batt_temp,
                        self.batt.vbat_mv
                    ),
                );
                self.push_csv(actions, "PLC_BYPASS");
                self.emit_release_and_sync_proto(actions, ReleaseMode::Full);
                self.plc_hold = true;
            } else {
                let hi = self.build_hook_intent(obs.warm_stat.as_ref(), obs.cvchg_loaded);
                actions.push(TickAction::SyncKernelHooks(hi));
            }
            actions.push(TickAction::WriteStateFile);
            return Some(TickOutcome::sleep(std::mem::take(actions), 2000));
        } else if self.plc_hold {
            let (ready, msg) = if obs.plc_status == "5" {
                self.plc_clear_hits = 0;
                self.plc_timeout_hits += 1;
                (
                    self.plc_timeout_hits >= 4,
                    "PLC_BYPASS_RESUME status=5(timeout_expired) -> re-allow engage".to_string(),
                )
            } else {
                self.plc_timeout_hits = 0;
                self.plc_clear_hits += 1;
                (
                    self.plc_clear_hits >= 2,
                    format!(
                        "PLC_BYPASS_RESUME status={} -> re-allow engage",
                        if obs.plc_status.is_empty() { "NA" } else { &obs.plc_status }
                    ),
                )
            };
            if !ready {
                let hi = self.build_hook_intent(obs.warm_stat.as_ref(), obs.cvchg_loaded);
                actions.push(TickAction::SyncKernelHooks(hi));
                actions.push(TickAction::WriteStateFile);
                return Some(TickOutcome::sleep(std::mem::take(actions), 2000));
            }
            self.plc_hold = false;
            self.plc_clear_hits = 0;
            self.plc_timeout_hits = 0;
            Self::push_log(actions, msg);
            self.push_csv(actions, "PLC_RESUME");
        }
        None
    }

    fn step_session_gates_and_engage(
        &mut self,
        obs: &TickObs,
        actions: &mut Vec<TickAction>,
    ) -> Option<TickOutcome> {
        let now = obs.now_ms;

        if self.done_full {
            let res_soc = self.cfg.term_soc - 5;
            if self.batt.ui_soc < res_soc {
                self.done_full = false;
                self.full_term.reset();
                Self::push_log(
                    actions,
                    format!(
                        "DONE_FULL_RESUME soc={} < {} (TERM_SOC={}) -> re-allow engage",
                        self.batt.ui_soc, res_soc, self.cfg.term_soc
                    ),
                );
            } else {
                actions.push(TickAction::WriteStateFile);
                return Some(TickOutcome::sleep(std::mem::take(actions), 5000));
            }
        }

        if self.engaged && self.renegotiate_until_ms != 0 {
            if now >= self.renegotiate_until_ms || self.batt.charge_type == 14 {
                self.renegotiate_until_ms = 0;
            } else if !(self.caps.supports_proto(self.batt.charge_type) && self.cap_valid) {
                actions.push(TickAction::WriteStateFile);
                return Some(TickOutcome::sleep(std::mem::take(actions), 1000));
            }
        }

        let ks_limit_raw = obs.kernel_safety.vote.as_ref().map(|v| BusMa(v.limit.0.max(0)));

        if self.last_chgtype == 0 {
            self.last_chgtype = self.batt.charge_type;
        } else if self.batt.charge_type != self.last_chgtype
            && !self.handle_proto_switch(actions, now, obs.cvchg_loaded, ks_limit_raw)
        {
            return Some(TickOutcome::sleep(std::mem::take(actions), 0));
        }

        if self.drop_count > 0 {
            if self.drop_temp_ref - self.batt.batt_temp >= 30
                || self.batt.ui_soc - self.drop_soc_ref >= 10
            {
                Self::push_log(
                    actions,
                    format!(
                        "DROP_RECOVERY reset drop_count={}->0 (temp {}->{}, soc {}->{})",
                        self.drop_count,
                        self.drop_temp_ref,
                        self.batt.batt_temp,
                        self.drop_soc_ref,
                        self.batt.ui_soc
                    ),
                );
                self.drop_count = 0;
                self.drop_limit_logged = false;
                self.drop_soc_ref = self.batt.ui_soc;
                self.drop_temp_ref = self.batt.batt_temp;
                self.last_drop_ms = now;
            } else if now.saturating_sub(self.last_drop_ms) >= 300_000 {
                self.drop_count -= 1;
                self.drop_limit_logged = false;
                self.last_drop_ms = now;
                Self::push_log(
                    actions,
                    format!("DROP_DECAY drop_count={} (no drop for 5min)", self.drop_count),
                );
            }
        } else {
            self.drop_soc_ref = self.batt.ui_soc;
            self.drop_temp_ref = self.batt.batt_temp;
        }

        if !self.caps.supports_proto(self.batt.charge_type) {
            if self.engaged {
                Self::push_log(
                    actions,
                    format!("unsupported protocol type={} -> release", self.batt.charge_type),
                );
                self.emit_release_and_sync_proto(actions, ReleaseMode::Full);
            }
            actions.push(TickAction::WriteStateFile);
            return Some(TickOutcome::sleep(std::mem::take(actions), 5000));
        }
        if !self.cap_valid {
            if self.engaged {
                Self::push_log(actions, "cap invalid -> release".to_string());
                self.emit_release_and_sync_proto(actions, ReleaseMode::Full);
            }
            actions.push(TickAction::WriteStateFile);
            return Some(TickOutcome::sleep(std::mem::take(actions), 1000));
        }

        if !self.engaged {
            if self.failsafe_trip_count >= FAILSAFE_MAX_TRIPS {
                if !self.failsafe_breaker_logged {
                    Self::push_log(
                        actions,
                        format!(
                            "FAILSAFE_BREAKER trips={} >= {} -> stock handover until unplug",
                            self.failsafe_trip_count, FAILSAFE_MAX_TRIPS
                        ),
                    );
                    self.push_csv(actions, "FAILSAFE_BREAKER");
                    self.failsafe_breaker_logged = true;
                }
                actions.push(TickAction::WriteStateFile);
                return Some(TickOutcome::sleep(std::mem::take(actions), 5000));
            }
            if !self.v_high_ok() {
                actions.push(TickAction::WriteStateFile);
                return Some(TickOutcome::sleep(std::mem::take(actions), 2000));
            }
            if self.drop_count > 0 && self.drop_count >= self.cfg.max_reengage {
                if !self.drop_limit_logged {
                    Self::push_log(
                        actions,
                        format!(
                            "drop limit reached {} >= {}, no engage",
                            self.drop_count, self.cfg.max_reengage
                        ),
                    );
                    self.drop_limit_logged = true;
                }
                actions.push(TickAction::WriteStateFile);
                return Some(TickOutcome::sleep(std::mem::take(actions), 5000));
            }

            actions.push(TickAction::ApplyForces);
            self.set_cv_only(actions);
            self.set_initial_target(actions, now, ks_limit_raw);
            self.pid.reset_for_proto_switch(now);
            if self.session_conservative_pps {
                self.pid.high_r_mode = true;
            }
            self.last_written_ma = -1;
            self.last_win_voter = None;
            if !self.emit_write_current(actions, self.target_current, false) {
                return Some(TickOutcome::sleep(std::mem::take(actions), 0));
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
            self.last_timer_reset_ms = now;
            self.gauge.engage_ms = now;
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
                self.thermal.reset_window(self.batt.batt_temp, now);
                Self::push_log(
                    actions,
                    format!(
                        "RE-ENGAGE drop={} max={} type={} soc={} vbat={} ith={} target={}",
                        self.drop_count,
                        self.cfg.max_reengage,
                        self.batt.charge_type,
                        self.batt.ui_soc,
                        self.batt.vbat_mv,
                        self.thermal.ith_cur,
                        self.target_current
                    ),
                );
                self.push_csv(actions, "REENGAGE");
            } else {
                let eff_cap = self.effective_cap_ma();
                Self::push_log(
                    actions,
                    format!(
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
                    ),
                );
            }
            let hi_eng = self.build_hook_intent(obs.warm_stat.as_ref(), obs.cvchg_loaded);
            actions.push(TickAction::SyncKernelHooks(hi_eng));
        }
        None
    }

    fn step_active_control(
        &mut self,
        obs: &TickObs,
        tb: TempBounds,
        mut actions: Vec<TickAction>,
    ) -> TickOutcome {
        let now = obs.now_ms;
        let kernel_safety = self.observe_kernel_safety(&mut actions, &obs.kernel_safety);

        self.set_cv_only(&mut actions);
        if self.batt.vbat_mv >= self.eff.warn {
            self.pid.seen_warn_vbat = true;
        }

        if !obs.dry_run
            && self.engaged
            && !self.failsafe_latched
            && !self.high_temp_hold
            && !self.low_temp_hold
            && (self.force_check_ms == 0 || now.saturating_sub(self.force_check_ms) >= 5000)
        {
            self.force_check_ms = now;
            if self.batt.charge_type == 8 || self.batt.charge_type == 15 {
                actions.push(TickAction::CheckAndRearmForces {
                    proto: self.batt.charge_type,
                    target_ma: self.target_current,
                });
            }
        }

        if self.cv_only && self.batt.ibat_ma <= 10 {
            self.zero_ibat_hits += 1;
            if self.zero_ibat_hits >= 10 {
                Self::push_log(
                    &mut actions,
                    format!(
                        "CV_ZERO ibat={} vbat={} target={}",
                        self.batt.ibat_ma, self.batt.vbat_mv, self.target_current
                    ),
                );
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

        // On-demand UFCS Timer Reset + 180min fallback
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
            && (self.thermal.drop_ms == 0 || now.saturating_sub(self.thermal.drop_ms) >= 30_000)
        {
            let tr_elapsed = now.saturating_sub(self.last_timer_reset_ms);
            let tr_min_ms = ((self.cfg.timer_reset_interval as u64) * 850).max(30_000);
            if tr_elapsed >= 10_800_000 {
                actions.push(TickAction::TimerReset {
                    reason: "timeout180m",
                });
                return TickOutcome::sleep(actions, 0);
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
                    actions.push(TickAction::TimerReset {
                        reason: "adapter_throttle",
                    });
                    return TickOutcome::sleep(actions, 0);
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

        self.ceiling = self.run_thermal_step(&mut actions, now);

        // HARD_RED emergency cut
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
            if !self.emit_write_current(&mut actions, self.target_current, false) {
                return TickOutcome::sleep(actions, 0);
            }
            let permanent_cv = self.cv_only && self.batt.ui_soc >= self.cfg.soc_cv_only;
            let locked_now =
                self.pid
                    .latch_hard_red_soft_cap(BusMa(self.target_current), permanent_cv, now);
            self.note_win_voter(&mut actions, dec.win_voter, BusMa(self.target_current), true);
            Self::push_log(
                &mut actions,
                format!(
                    "HARD_RED vbat={} red={} ibat={} -> target={} win={} ep={} lock={} (raise frozen)",
                    self.batt.vbat_mv,
                    self.eff.hard_red,
                    self.batt.ibat_ma,
                    self.target_current,
                    dec.win_voter.as_str(),
                    self.pid.hard_red_episodes,
                    u8::from(self.pid.soft_cap_locked)
                ),
            );
            self.push_csv(&mut actions, "HARD_RED");
            if locked_now {
                Self::push_log(
                    &mut actions,
                    format!(
                        "SOFT_CAP_LOCKED cap={}mA episodes={} -> hold platform until unplug/proto_switch",
                        self.pid
                            .soft_cap_ma
                            .map(|c| c.0)
                            .unwrap_or(self.target_current),
                        self.pid.hard_red_episodes
                    ),
                );
                self.push_csv(&mut actions, "SOFT_CAP_LOCK");
            }
            actions.push(TickAction::WriteStateFile);
            return TickOutcome::sleep(actions, 500);
        }
        if self.pid.freeze_raise && self.batt.vbat_mv < self.eff.warn {
            self.pid.freeze_raise = false;
            Self::push_log(&mut actions, format!("unfreeze raise, vbat={}", self.batt.vbat_mv));
        }

        // BUS_DROP time-debounced detection (>= 3500ms low VBUS)
        let mut drop_now = false;
        if self.renegotiate_until_ms == 0 || now >= self.renegotiate_until_ms {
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
                    self.drop_lo_since_ms = now;
                } else if now.saturating_sub(self.drop_lo_since_ms) >= 3500 {
                    drop_now = true;
                }
            } else {
                self.drop_lo_since_ms = 0;
            }
        } else {
            self.drop_lo_since_ms = 0;
            if self.gate_log_ms == 0 || now.saturating_sub(self.gate_log_ms) >= 60_000 {
                self.gate_log_ms = now;
                Self::push_log(
                    &mut actions,
                    format!(
                        "DROP_GATE closed now={} until={} vbus={}",
                        now, self.renegotiate_until_ms, self.batt.wired_vbus_mv
                    ),
                );
            }
        }
        if drop_now && !self.dropped_to_5v {
            self.drop_lo_since_ms = 0;
            self.drop_count += 1;
            self.last_drop_ms = now;
            self.drop_soc_ref = self.batt.ui_soc;
            self.drop_temp_ref = self.batt.batt_temp;
            Self::push_log(
                &mut actions,
                format!(
                    "BUS_DROP high->5V at type={} soc={} temp={} vbus={} count={} -> RELEASE_ALL(keep_thermal)",
                    self.batt.charge_type,
                    self.batt.ui_soc,
                    self.batt.batt_temp,
                    self.batt.wired_vbus_mv,
                    self.drop_count
                ),
            );
            self.push_csv(&mut actions, "BUS_DROP");
            self.emit_release_and_sync_proto(&mut actions, ReleaseMode::KeepThermal);
            actions.push(TickAction::WriteStateFile);
            return TickOutcome::sleep(actions, 2000);
        }

        // Dual-condition gentle full-charge termination
        match self.full_term.step(
            &self.cfg,
            &self.eff,
            self.cv_only,
            self.batt.ui_soc,
            self.batt.discharging,
            CellMv(self.batt.vbat_mv),
            ibat_ibus,
            now,
        ) {
            FullTermOutcome::Primary => {
                Self::push_log(
                    &mut actions,
                    format!(
                        "TERMINATE soc={} ibat={} ibat_ibus={} term_curr={} -> release to stock",
                        self.batt.ui_soc, self.batt.ibat_ma, ibat_ibus.0, self.cfg.term_curr
                    ),
                );
                self.done_full = true;
                self.emit_release_and_sync_proto(&mut actions, ReleaseMode::Full);
                actions.push(TickAction::WriteStateFile);
                return TickOutcome::sleep(actions, 0);
            }
            FullTermOutcome::TailFallback { duration_ms } => {
                Self::push_log(
                    &mut actions,
                    format!(
                        "TERMINATE_TAIL soc={} vbat={} ibat_ibus={} dur={}ms -> gentle handover to stock buck",
                        self.batt.ui_soc, self.batt.vbat_mv, ibat_ibus.0, duration_ms
                    ),
                );
                self.done_full = true;
                self.emit_release_and_sync_proto(&mut actions, ReleaseMode::Full);
                actions.push(TickAction::WriteStateFile);
                return TickOutcome::sleep(actions, 0);
            }
            FullTermOutcome::None => {}
        }

        if let Some(ks) = kernel_safety {
            if self.target_current > ks.0 {
                self.target_current = ks.0.min(self.ceiling);
                if !self.emit_write_current(&mut actions, self.target_current, false) {
                    return TickOutcome::sleep(actions, 0);
                }
                self.note_win_voter(
                    &mut actions,
                    VoteSource::KernelSafety,
                    BusMa(self.target_current),
                    true,
                );
            }
        }
        if self.target_current > self.ceiling {
            self.target_current = self.ceiling;
            if !self.emit_write_current(&mut actions, self.target_current, false) {
                return TickOutcome::sleep(actions, 0);
            }
            self.note_win_voter(
                &mut actions,
                VoteSource::Thermal,
                BusMa(self.target_current),
                true,
            );
            Self::push_log(
                &mut actions,
                format!(
                    "THERMAL t={} pred={} tgt={} ith={} ceiling={} target={}",
                    self.batt.batt_temp,
                    self.thermal.pred,
                    self.cfg.thermal_target,
                    self.thermal.ith_cur,
                    self.ceiling,
                    self.target_current
                ),
            );
        }

        // EMERG over-volt_max step-down
        let dt_ms = now.saturating_sub(self.pid.last_ms).max(1) as i64;
        self.pid.last_ms = now;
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
            if !self.emit_write_current(&mut actions, self.target_current, false) {
                return TickOutcome::sleep(actions, 0);
            }
            self.note_win_voter(&mut actions, dec.win_voter, BusMa(self.target_current), true);
            Self::push_log(
                &mut actions,
                format!(
                    "EMERG vbat={} vmax={} exceed={} mV step={} percent -> {} win={}",
                    self.batt.vbat_mv,
                    self.eff.volt_max,
                    exceed,
                    step_pct,
                    self.target_current,
                    dec.win_voter.as_str()
                ),
            );
            self.push_csv(&mut actions, "EMERG");
            actions.push(TickAction::WriteStateFile);
            return TickOutcome::sleep(actions, 500);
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
            Self::push_log(
                &mut actions,
                format!(
                    "IR_DROP_HOLD vbat={} dv={} ibat={} di_ibus={} vbus={} -> coarse paused until >= {}",
                    self.batt.vbat_mv,
                    self.gauge.dv_mv,
                    self.batt.ibat_ma,
                    self.gauge
                        .effective_di_ibus(self.policy.cell_series.as_u8(), v_high),
                    self.batt.wired_vbus_mv,
                    self.eff.warn
                ),
            );
        }
        if !was_high_r && self.pid.high_r_mode {
            Self::push_log(
                &mut actions,
                format!(
                    "HIGH_R_MODE r_mohm={} vbat={} dv={} di_cell={} temp={} -> conservative ramp & early PPS buffer",
                    self.pid.last_r_mohm,
                    self.batt.vbat_mv,
                    self.gauge.dv_mv,
                    self.gauge.di_ma,
                    self.batt.batt_temp
                ),
            );
            self.push_csv(&mut actions, "HIGH_R_MODE");
        }
        self.target_current = out.target_current;
        if out.should_write && !self.emit_write_current(&mut actions, self.target_current, false) {
            return TickOutcome::sleep(actions, 0);
        }
        self.note_win_voter(
            &mut actions,
            out.win_voter,
            BusMa(self.target_current),
            out.should_write,
        );
        actions.push(TickAction::WriteStateFile);
        self.push_csv(
            &mut actions,
            &format!("adj={} err={} int={}", out.adjust, error, self.pid.integral),
        );

        let sleep_ms = if self.batt.vbat_mv >= self.eff.stop {
            200
        } else if self.batt.vbat_mv >= self.eff.warn {
            500
        } else {
            1000
        };
        TickOutcome::sleep(actions, sleep_ms)
    }
}
