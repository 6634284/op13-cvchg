// SPDX-License-Identifier: GPL-2.0-only
// Constant-voltage & Velocity-PI thermal charging controller for OnePlus 13 (PJZ110).
// Architecture inspired by mingzun09/op13-cvchg (GPL-2.0-only).

use std::collections::VecDeque;
use std::fs::{self, File, OpenOptions};
use std::io::Write;
use std::os::unix::fs::MetadataExt;
use std::path::PathBuf;
use std::process::Command;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::Duration;

use crate::config::{load_config_and_policy, Config};
use crate::device::{
    resolve_device, DevicePolicy, PlatformCaps, ProtoDisableMode, ResolvedDevice,
};
use crate::power::cap_for_proto_scaled;
use crate::sys::{
    classify_module_argv, clear_all_forces, clear_control_forces, clear_kernel_hooks, cv_set,
    cvchg_loaded, epoch_secs, epoch_secs_f64, find_cmd, format_hms, ht_hold_clear, ht_hold_exists,
    ht_hold_is_active, ht_hold_set, is_valid_cell_vbat_mv, mmi_restore, now_ms, parse_kernel_bool,
    pid_alive, plc_bypass_status, read_adapter_imax, read_battery_log, read_num_val,
    read_proc_argv, read_trimmed, set_disable_node, shell_temp_inject_active,
    shell_temp_inject_clear, shell_temp_inject_set, sync_plc_force_buck, sync_protocol_disables,
    vset, write_atomic, BatteryLog, SysEnv, MODULE_VERSION,
};

const INTEGRAL_CLAMP: i64 = 200;
const MAX_STEP_EMERG_PCT: i64 = 8;
/// OnePlus 13 third-party PPS DT last level is 4500mV; without ladder_hook clamp safely to 4480mV.
pub const PPS_SAFE_CLAMP_NO_LADDER_MV: i64 = 4480;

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

#[derive(Clone, Copy, Debug)]
pub struct EffThresholds {
    pub setpoint: i64,
    pub warn: i64,
    pub stop: i64,
    pub volt_max: i64,
    pub hard_red: i64,
    pub vbat_cv_only: i64,
    pub ladder_mv: i64,
}

pub fn compute_eff_thresholds_full(
    cfg: &Config,
    chgtype: i64,
    ladder_available: bool,
    pps_no_ladder_clamp_mv: i64,
) -> EffThresholds {
    let (sp, warn, stop, vmax, hred, vcv) = if chgtype == 8 {
        let mut sp = cfg.pps_setpoint.min(cfg.setpoint);
        if !ladder_available && sp > pps_no_ladder_clamp_mv {
            sp = pps_no_ladder_clamp_mv;
        }
        let warn = (sp - 55).min(cfg.warn_zone).max(4200);
        let stop = (sp - 20).min(cfg.stop_zone).max(warn + 1);
        let vmax = (sp + 5).min(cfg.volt_max);
        let hred = (sp + 10).min(cfg.hard_red);
        let vcv = cfg.vbat_cv_only.min(sp);
        (sp, warn, stop, vmax, hred, vcv)
    } else {
        (
            cfg.setpoint,
            cfg.warn_zone,
            cfg.stop_zone,
            cfg.volt_max,
            cfg.hard_red,
            cfg.vbat_cv_only,
        )
    };

    let mut ladder_mv = sp + cfg.ladder_mv_margin;
    let fs_guard = cfg.failsafe - 5;
    if ladder_mv > fs_guard {
        ladder_mv = if fs_guard >= sp { fs_guard } else { sp };
    }
    ladder_mv = ladder_mv.clamp(4400, 4590);

    EffThresholds {
        setpoint: sp,
        warn,
        stop,
        volt_max: vmax,
        hard_red: hred,
        vbat_cv_only: vcv,
        ladder_mv,
    }
}

pub fn compute_eff_thresholds_with_ladder(
    cfg: &Config,
    chgtype: i64,
    ladder_available: bool,
) -> EffThresholds {
    compute_eff_thresholds_full(cfg, chgtype, ladder_available, PPS_SAFE_CLAMP_NO_LADDER_MV)
}

pub fn compute_eff_thresholds(cfg: &Config, chgtype: i64) -> EffThresholds {
    compute_eff_thresholds_with_ladder(cfg, chgtype, true)
}

pub fn high_v_mv(chgtype: i64) -> i64 {
    match chgtype {
        8 => 5500,
        15 => 6500,
        _ => 5000,
    }
}

/// Convert cell-side charging current (`ibat_ma`, or its single-frame delta) into the
/// 11V bus-current (IBUS) scale used by `UFCS_CURR` / `PPS_CURR` votables.
/// On 2S packs (`VBUS ~ 2*Vbat`, 1:1 CP), `Ibus ~= Ibat`.
/// On 1S packs under high-voltage 2:1 CP (`v_high_ok == true`), `Ibat ~= 2*Ibus`.
pub fn ibat_to_ibus_ma(ibat_ma: i64, cell_series: u8, v_high_ok: bool) -> i64 {
    if cell_series == 1 && v_high_ok {
        ibat_ma / 2
    } else {
        ibat_ma
    }
}

/// Critically damped Velocity-PI thermal closed-loop outer controller.
#[derive(Clone, Debug, Default)]
pub struct ThermalState {
    pub init: bool,
    pub ith_cur: i64,
    pub ceil: i64,
    pub pred: i64,
    pub hist: VecDeque<(u64, i64)>,
    pub hist_last_ms: u64,
    pub last_ms: u64,
    pub drop_ms: u64,
}

impl ThermalState {
    pub fn reset_window(&mut self, temp: i64, now_t: u64) {
        self.last_ms = now_t;
        self.hist.clear();
        self.hist.push_back((now_t, temp));
        self.hist_last_ms = now_t;
        self.pred = temp;
    }

    pub fn clear_all(&mut self) {
        self.init = false;
        self.ith_cur = 0;
        self.ceil = 0;
        self.pred = 0;
        self.hist.clear();
        self.hist_last_ms = 0;
        self.last_ms = 0;
        self.drop_ms = 0;
    }

    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &mut self,
        t: i64,
        cap: i64,
        floor: i64,
        target: i64,
        now_t: u64,
        cv_only: bool,
        discharging: bool,
        v_high_ok: bool,
        ibat_ma: i64,
    ) -> i64 {
        if cap <= 0 {
            self.ceil = 0;
            self.pred = t;
            return 0;
        }
        if cap < floor {
            self.ceil = cap;
            self.pred = t;
            return cap;
        }

        if !self.init {
            self.ith_cur = cap;
            self.reset_window(t, now_t);
            self.init = true;
        } else if self.hist.is_empty() {
            self.reset_window(t, now_t);
        }

        // 30s sliding window sampled every 5s
        if now_t.saturating_sub(self.hist_last_ms) >= 5000 {
            self.hist.push_back((now_t, t));
            self.hist_last_ms = now_t;
        }
        while let Some(&(ts_e, _)) = self.hist.front() {
            if now_t.saturating_sub(ts_e) > 30_000 {
                self.hist.pop_front();
            } else {
                break;
            }
        }
        if self.hist.is_empty() {
            self.hist.push_back((now_t, t));
        }

        let (ref_ts, ref_t) = self.hist[0];
        let span_ms = now_t.saturating_sub(ref_ts);
        let mut slope60 = if span_ms >= 15_000 {
            let denom = span_ms.max(20_000) as i64;
            (t - ref_t) * 60_000 / denom
        } else {
            0
        };
        slope60 = slope60.clamp(-30, 40);

        let pred_add = (slope60 * 25 / 60).clamp(0, 8);
        self.pred = t + pred_add;

        let dt_ms = now_t.saturating_sub(self.last_ms).min(5000) as i64;
        self.last_ms = now_t;

        const UP_MAX_S: i64 = 22;
        const DN_MAX_S: i64 = 120;

        if dt_ms > 0 {
            let err = t - target;
            let rate_ma_s = if err >= -8 || self.ith_cur < cap {
                // Asymmetric deadzone [-4, +1] (target - 0.4C .. target + 0.1C)
                let eff_err = if err >= 2 {
                    err - 1
                } else if err <= -5 {
                    err + 4
                } else {
                    0
                };

                let slope_term = if slope60 > 0 {
                    if err < -6 {
                        0
                    } else if err < -2 {
                        5 * slope60 / 2
                    } else {
                        5 * slope60
                    }
                } else {
                    10 * slope60
                };

                // Soft current scaling [0.5x .. 1.8x] matching Joule heat I^2*R
                let scale10 = (self.ith_cur * 10 / 5000).clamp(5, 18);
                let mut raw_rate = -(slope_term + 2 * eff_err) * scale10 / 10;

                // Strict raise gating + anti-windup
                if raw_rate > 0
                    && (err > -3
                        || span_ms < 15_000
                        || slope60 > 0
                        || cv_only
                        || discharging
                        || !v_high_ok
                        || ibat_ma < self.ith_cur - 600)
                {
                    raw_rate = 0;
                }

                // Severe overheat floor: >= +1.5C above target and not cooling
                if err >= 15 && slope60 >= 0 && raw_rate > -80 {
                    raw_rate = -80;
                }

                raw_rate.clamp(-DN_MAX_S, UP_MAX_S)
            } else {
                0
            };

            let delta = rate_ma_s * dt_ms / 1000;
            if delta < 0 {
                self.drop_ms = now_t;
            }
            self.ith_cur += delta;
        }

        self.ith_cur = self.ith_cur.clamp(floor, cap);
        self.ceil = self.ith_cur;
        self.ceil
    }
}

#[derive(Clone, Debug, Default)]
pub struct GaugeTracker {
    pub last_vbat: i64,
    pub last_ibat: i64,
    pub change_ms: u64,
    pub dv_mv: i64,
    pub di_ma: i64,
    pub dt_ms: u64,
    pub fresh: bool,
    pub seen_fresh: bool,
    pub stale: bool,
    pub slow_mode: bool,
    pub rearm_ms: u64,
    pub engage_ms: u64,
}

impl GaugeTracker {
    pub fn reset(&mut self) {
        self.last_vbat = 0;
        self.last_ibat = -1;
        self.change_ms = 0;
        self.dv_mv = 0;
        self.di_ma = 0;
        self.dt_ms = 1000;
        self.fresh = false;
        self.seen_fresh = false;
        self.stale = false;
        self.slow_mode = false;
        self.rearm_ms = 0;
        self.engage_ms = 0;
    }

    /// Re-anchor baseline after an intentional interruption (e.g. TIMER_RESET)
    /// without clearing `seen_fresh` or triggering false `slow_mode` / IR-drop deltas.
    pub fn resync_baseline(&mut self, vbat_mv: i64, ibat_ma: i64, now_t: u64) {
        self.last_vbat = vbat_mv;
        self.last_ibat = ibat_ma;
        self.change_ms = now_t;
        self.dv_mv = 0;
        self.di_ma = 0;
        self.dt_ms = 1000;
        self.fresh = false;
        self.stale = false;
    }

    pub fn update(&mut self, vbat_mv: i64, ibat_ma: i64, now_t: u64) {
        if self.change_ms == 0 {
            self.last_vbat = vbat_mv;
            self.last_ibat = ibat_ma;
            self.change_ms = now_t;
            self.dv_mv = 0;
            self.di_ma = 0;
            self.dt_ms = 1000;
            self.fresh = false;
            self.seen_fresh = false;
            self.stale = false;
            self.slow_mode = false;
            return;
        }
        if vbat_mv != self.last_vbat || ibat_ma != self.last_ibat {
            let dt = now_t.saturating_sub(self.change_ms).clamp(100, 60_000);
            self.dv_mv = vbat_mv - self.last_vbat;
            self.di_ma = ibat_ma - self.last_ibat;
            self.dt_ms = dt;
            self.last_vbat = vbat_mv;
            self.last_ibat = ibat_ma;
            self.change_ms = now_t;
            self.fresh = true;
            self.seen_fresh = true;
            self.stale = false;
            if self.engage_ms == 0 || now_t.saturating_sub(self.engage_ms) >= 6000 {
                if dt >= 3500 {
                    self.slow_mode = true;
                } else if dt <= 2200 {
                    self.slow_mode = false;
                }
            }
        } else {
            self.fresh = false;
            let age = now_t.saturating_sub(self.change_ms);
            self.stale = age >= 2500;
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct PidOutput {
    pub adjust: i64,
    pub should_write: bool,
    pub target_current: i64,
}

#[derive(Clone, Debug, Default)]
pub struct PidState {
    pub integral: i64,
    pub last_error: i64,
    pub last_ms: u64,
    pub warn_tick: i64,
    pub freeze_raise: bool,
    pub seen_warn_vbat: bool,
    pub ir_drop_hold: bool,
}

impl PidState {
    /// Re-sync IR-drop tracking and error baseline after an intentional TIMER_RESET pulse.
    pub fn reset_after_timer_reset(&mut self, eff: &EffThresholds, vbat_mv: i64, now_t: u64) {
        self.last_error = eff.setpoint - vbat_mv;
        self.last_ms = now_t;
        self.seen_warn_vbat = vbat_mv >= eff.warn;
        self.ir_drop_hold = false;
    }

    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &mut self,
        cfg: &Config,
        eff: &EffThresholds,
        gauge: &GaugeTracker,
        chgtype: i64,
        cell_series: u8,
        vbat_mv: i64,
        ibat_ibus_ma: i64,
        soc: i64,
        discharging: bool,
        v_high_ok: bool,
        cv_only: bool,
        cap_current: i64,
        ceiling: i64,
        dt_ms: i64,
        pps_env: i64,
        mut target_current: i64,
        last_written_ma: i64,
    ) -> PidOutput {
        let dt_ms = dt_ms.max(1);
        let error = eff.setpoint - vbat_mv;

        // Track whether this session has reached the high-voltage knee (eff.warn).
        // If voltage subsequently collapses below eff.warn on a transient VBUS sag or
        // sudden single-frame IR drop (dv <= -60mV with IBUS-scaled di <= -400mA), pause
        // coarse +500mA steps and re-enable KD braking until vbat climbs back to eff.warn.
        let di_ibus = ibat_to_ibus_ma(gauge.di_ma, cell_series, v_high_ok);
        if vbat_mv >= eff.warn {
            self.seen_warn_vbat = true;
            self.ir_drop_hold = false;
        } else if self.seen_warn_vbat
            && (!v_high_ok || (gauge.fresh && gauge.dv_mv <= -60 && di_ibus <= -400))
        {
            self.ir_drop_hold = true;
        }

        let pps_db = chgtype == 8
            && !discharging
            && v_high_ok
            && gauge.seen_fresh
            && vbat_mv < eff.stop
            && target_current < ibat_ibus_ma + 220
            && (!gauge.slow_mode || vbat_mv < eff.warn);

        if error > 0 && !self.freeze_raise && v_high_ok && (!gauge.stale || pps_db) {
            self.integral += error * dt_ms / 1000;
        } else if error < 0 {
            if self.integral > 0 {
                self.integral /= 4;
            }
            let mut int_step = error * dt_ms / 1000;
            if int_step == 0 {
                int_step = -1;
            }
            self.integral += int_step;
        } else if error == 0 {
            self.integral = self.integral * 3 / 4;
        }
        self.integral = self.integral.clamp(-INTEGRAL_CLAMP, INTEGRAL_CLAMP);

        let mut deriv_dt = dt_ms;
        if gauge.fresh && (gauge.dt_ms as i64) > deriv_dt {
            deriv_dt = (gauge.dt_ms as i64).min(10_000);
        }
        let deriv = (error - self.last_error) * 10_000 / deriv_dt;
        self.last_error = error;

        // Below WARN_ZONE (including one-step upward extrapolation), ignore negative KD
        // braking caused by normal battery IR voltage rise during initial ramp.
        // Keep full KD braking active during IR-drop collapse recovery.
        let suppress_neg_deriv =
            !self.ir_drop_hold && vbat_mv < eff.warn && vbat_mv + gauge.dv_mv.max(0) < eff.warn;
        let eff_deriv = if suppress_neg_deriv && deriv < 0 {
            0
        } else {
            deriv
        };
        let p = cfg.kp * error + cfg.ki * self.integral + cfg.kd * eff_deriv;
        let mut adjust = if p > 0 {
            1
        } else if p < 0 {
            -1
        } else {
            0
        };

        if vbat_mv > eff.setpoint && adjust > 0 {
            adjust = 0;
        }
        if vbat_mv < eff.setpoint
            && adjust < 0
            && (vbat_mv < eff.stop
                || !gauge.fresh
                || gauge.dv_mv < 8
                || vbat_mv + gauge.dv_mv < eff.setpoint)
        {
            adjust = 0;
        }
        if adjust > 0 {
            if !v_high_ok {
                adjust = 0;
            }
            if vbat_mv >= eff.stop {
                adjust = 0;
            }
            if vbat_mv >= eff.warn && !self.freeze_raise {
                self.warn_tick = (self.warn_tick + 1) % 2;
                if self.warn_tick == 1 {
                    adjust = 0;
                }
            }
            if gauge.stale && !pps_db {
                adjust = 0;
            }
            if self.freeze_raise || cv_only {
                adjust = 0;
            }
        }

        let mut should_write = false;
        let clamp_target = |mut t: i64| -> i64 {
            if t > ceiling {
                t = ceiling;
            }
            if t > cap_current {
                t = cap_current;
            }
            if pps_env > 0 && t > pps_env {
                t = pps_env;
            }
            t.max(0)
        };

        let pps_low_v_fast = chgtype == 8
            && !discharging
            && !cv_only
            && cfg.ramp_coarse_ma > 0
            && !gauge.slow_mode
            && vbat_mv < eff.setpoint - 220
            && soc < 75;
        let pps_mid_v_hold = chgtype == 8
            && !discharging
            && !cv_only
            && cfg.ramp_coarse_ma > 0
            && !gauge.slow_mode
            && !pps_low_v_fast
            && vbat_mv < eff.warn;
        let pps_hyst = if chgtype == 8 && vbat_mv < eff.warn && !gauge.slow_mode && !self.ir_drop_hold {
            150
        } else {
            0
        };
        let pps_hold_floor = if pps_low_v_fast {
            ibat_ibus_ma + 450
        } else if pps_mid_v_hold {
            ibat_ibus_ma + 250
        } else {
            i64::MAX
        };
        let pps_hold = adjust > 0
            && pps_env > 0
            && target_current <= pps_env + pps_hyst
            && (((pps_low_v_fast || pps_mid_v_hold) && target_current >= pps_hold_floor)
                || (pps_hyst > 0 && target_current >= pps_env));

        if cv_only && target_current < 300 && vbat_mv < eff.setpoint && adjust == 0 {
            target_current = clamp_target(300);
            should_write = target_current != last_written_ma;
        } else if pps_hold {
            // Keep PPS_CURR steady while the kernel steps VBUS +40mV/500ms
            // (now_curr == target_curr gate), while still honoring thermal/cap ceilings.
            target_current = target_current.min(ceiling).min(cap_current).max(0);
            should_write = last_written_ma < 0 || target_current != last_written_ma;
        } else if adjust != 0 {
            let mut coarse_ok = false;
            let mut coarse_step = cfg.ramp_coarse_ma;
            if adjust > 0
                && coarse_step > 0
                && !self.ir_drop_hold
                && gauge.seen_fresh
                && !gauge.stale
                && cap_current > 0
                && target_current < cap_current * cfg.ramp_coarse_below_pct / 100
            {
                if chgtype == 8 {
                    if gauge.slow_mode {
                        if gauge.fresh && vbat_mv < eff.warn {
                            coarse_step = coarse_step.min(150);
                            coarse_ok = true;
                        }
                    } else if vbat_mv < eff.setpoint - 220 && soc < 75 {
                        coarse_step = (coarse_step * 2).min(1000);
                        coarse_ok = true;
                    } else if vbat_mv < eff.warn {
                        coarse_step = coarse_step.min(250);
                        coarse_ok = true;
                    }
                } else if vbat_mv < eff.setpoint - 120 {
                    coarse_ok = true;
                } else if vbat_mv < eff.warn {
                    coarse_step = (coarse_step / 2).max(100);
                    coarse_ok = true;
                }
            }

            let mut next_curr = if coarse_ok {
                target_current + coarse_step
            } else {
                target_current * (100 + adjust) / 100
            };
            if adjust > 0 && next_curr <= target_current {
                next_curr = target_current + 1;
            }
            if adjust < 0 && next_curr >= target_current && target_current > 0 {
                next_curr = target_current - 1;
            }
            target_current = next_curr;
            if !cv_only && target_current < 500 {
                target_current = 500;
            } else if cv_only && target_current < 300 && vbat_mv < eff.setpoint {
                target_current = 300;
            }
            target_current = clamp_target(target_current);
            should_write = target_current != last_written_ma;
        } else if pps_env > 0 && target_current > pps_env + pps_hyst {
            target_current = clamp_target(pps_env);
            should_write = target_current != last_written_ma;
        } else if last_written_ma < 0 {
            target_current = clamp_target(target_current);
            should_write = true;
        }

        PidOutput {
            adjust,
            should_write,
            target_current,
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub fn compute_pps_envelope(
    eff: &EffThresholds,
    gauge: &GaugeTracker,
    chgtype: i64,
    vbat_mv: i64,
    ibat_ma: i64,
    soc: i64,
    discharging: bool,
    v_high_ok: bool,
) -> i64 {
    if chgtype != 8 || discharging || !v_high_ok {
        return 0;
    }
    if vbat_mv >= eff.stop
        && ibat_ma >= 300
        && gauge.fresh
        && gauge.dv_mv >= 10
        && vbat_mv + gauge.dv_mv >= eff.setpoint
    {
        return (ibat_ma - 250).max(500);
    }
    if gauge.slow_mode && vbat_mv >= eff.warn {
        if ibat_ma >= 300 {
            return ibat_ma + 100;
        }
        return 0;
    }
    if vbat_mv >= eff.stop {
        if ibat_ma >= 300 {
            return (ibat_ma + 100).max(500);
        }
        return 0;
    }
    if vbat_mv >= eff.warn {
        if ibat_ma >= 300 {
            return ibat_ma + 250;
        }
        return 0;
    }
    let mut env = if gauge.slow_mode {
        ibat_ma + 300
    } else if vbat_mv < eff.setpoint - 220 && soc < 75 {
        ibat_ma + 1000
    } else {
        ibat_ma + 500
    };
    let min_floor = if vbat_mv >= eff.setpoint - 250 || soc >= 75 {
        1200
    } else {
        1500
    };
    if env < min_floor {
        env = min_floor;
    }
    env
}

/// High-risk ENGAGE gate: clear gauge freshness when starting at high voltage/SOC or zero/negative current.
pub fn should_conservative_engage(
    eff: &EffThresholds,
    vbat_mv: i64,
    ibat_ma: i64,
    soc: i64,
    discharging: bool,
) -> bool {
    ibat_ma <= 0 || discharging || vbat_mv >= eff.setpoint - 220 || soc >= 75
}

/// File metadata fingerprint `(mtime_sec, mtime_nsec, size)` for zero-cost config hot-reload.
pub fn file_meta_sig(path: &std::path::Path) -> Option<(i64, i64, u64)> {
    let m = fs::metadata(path).ok()?;
    Some((m.mtime(), m.mtime_nsec(), m.len()))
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

struct Controller {
    env: SysEnv,
    cfg: Config,
    conf_meta: Option<(i64, i64, u64)>,
    log_csv: PathBuf,
    csv_file: Option<File>,
    dev: ResolvedDevice,
    thermal: ThermalState,
    gauge: GaugeTracker,
    pid: PidState,
    eff: EffThresholds,

    target_current: i64,
    last_written_ma: i64,
    engaged: bool,
    active_proto: i64,
    term_hits: i64,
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
    adapter_peak_ibat: i64,
    throttle_hits: i64,
    renegotiate_until_ms: u64,
    vooc_temp_disabled: bool,
    cap_current: i64,
    cap_valid: bool,
    cap_logged: i64,
    cv_only: bool,
    cv_unlock_hits: i64,
    failsafe_hits: i64,
    failsafe_latched: bool,
    failsafe_since_ms: u64,
    failsafe_last_hit_ms: u64,
    preserve_chg_disable: bool,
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

    proto_safety_logged: bool,
    high_temp_hold: bool,
    high_temp_logged: bool,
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

    last_thermal_line: String,
    last_state_line: String,
    cleanup_done: bool,
}

impl Controller {
    fn new(env: SysEnv) -> Self {
        let _ = fs::create_dir_all(&env.log_dir);
        let _ = fs::create_dir_all(env.mod_dir.join("logs"));
        let log_csv = env.log_dir.join(format!("cvchg-run-{}.csv", epoch_secs()));
        let conf_meta = file_meta_sig(&env.conf_path);
        let (mut cfg, policy) = load_config_and_policy(&env);
        let dev = resolve_device(&env, cfg.cell_series);
        if let Some(warn) = cfg.above_device_fv_warning(&policy) {
            log_line(&warn);
        }
        let mut proto_safety_logged = false;
        if !cfg.enforce_protocol_safety() {
            log_line("ALL_PROTOCOLS_DISABLED fail-closed -> PPS_ENABLE=1");
            proto_safety_logged = true;
        }
        let eff = compute_eff_thresholds(&cfg, 15);
        let ufcs_last = cfg.ufcs_enable;
        let vooc_last = cfg.vooc_enable;
        let pps_last = cfg.pps_enable;
        let bypass_buck_last = cfg.bypass_force_buck;
        let fv_last = cfg.fv_target;
        let gauge_last = cfg.gauge_rate;

        Self {
            env,
            cfg,
            conf_meta,
            log_csv,
            csv_file: None,
            dev,
            thermal: ThermalState::default(),
            gauge: GaugeTracker::default(),
            pid: PidState::default(),
            eff,
            target_current: 0,
            last_written_ma: -1,
            engaged: false,
            active_proto: 0,
            term_hits: 0,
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
            adapter_peak_ibat: 0,
            throttle_hits: 0,
            renegotiate_until_ms: 0,
            vooc_temp_disabled: false,
            cap_current: 0,
            cap_valid: false,
            cap_logged: 0,
            cv_only: false,
            cv_unlock_hits: 0,
            failsafe_hits: 0,
            failsafe_latched: false,
            failsafe_since_ms: 0,
            failsafe_last_hit_ms: 0,
            preserve_chg_disable: false,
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
            proto_safety_logged,
            high_temp_hold: false,
            high_temp_logged: false,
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
                    // Prune old 1-row unengaged CSVs (header + at most 1 init line) instead of archiving.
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
        // Fallback reopen once if underlying fd was invalidated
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
        } else if self.high_temp_hold {
            "high_temp"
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

        let sig = format!(
            "{}|{}|{}|{}|{}|{}|{}|{}|{}|{}",
            phase,
            u8::from(self.engaged),
            u8::from(self.cv_only),
            self.target_current,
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
            self.target_current,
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

    /// Only re-read and re-parse cvchg.conf when file metadata (mtime, nsec, size) changes.
    fn reload_conf_if_changed(&mut self) {
        let cur_meta = file_meta_sig(&self.env.conf_path);
        if cur_meta == self.conf_meta {
            return;
        }
        self.conf_meta = cur_meta;
        let policy = DevicePolicy::from_resolved(&self.dev);
        self.cfg = Config::parse_file_for(&self.env.conf_path, &policy);
        if let Some(warn) = self.cfg.above_device_fv_warning(&policy) {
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
    }

    fn check_nodes(&self) -> bool {
        let caps = PlatformCaps::probe_votables(&self.env);
        if let Err(reason) = caps.check_support(&self.env.vot_dir) {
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
        match cap_for_proto_scaled(
            self.batt.charge_type,
            self.adapter_power,
            self.cpa_power,
            self.cfg.cap_max,
            self.cfg.pps_cap_max,
            aimax,
            (self.dev.current_scale_num, self.dev.current_scale_den),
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

    fn ibat_ibus_ma(&self) -> i64 {
        ibat_to_ibus_ma(self.batt.ibat_ma, self.dev.cell_series, self.v_high_ok())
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
        let allow = self.engaged
            && !self.high_temp_hold
            && !self.plc_hold
            && !self.failsafe_latched
            && self.batt.batt_temp < self.cfg.full_hook_max_temp
            && (self.batt.charge_type == 8 || self.batt.charge_type == 15);

        let warm_allow = self.batt.wired_online == 1
            && !self.high_temp_hold
            && !self.plc_hold
            && !self.failsafe_latched
            && !self.done_full
            && self.batt.charge_type != 14
            && self.batt.batt_temp < self.cfg.engage_max_temp
            && self.batt.batt_temp < self.cfg.full_hook_max_temp;

        // full_hook
        let fh_path = self.env.cvchg_param_dir.join("full_hook");
        if fh_path.exists() {
            let cur_fh = parse_kernel_bool(&read_trimmed(&fh_path).unwrap_or_default());
            if allow && self.cfg.full_hook_enable == 1 {
                if (!self.full_hook_on || !cur_fh) && cv_set(&self.env, "full_hook", "1") {
                    self.full_hook_on = true;
                    log_line(&format!(
                        "FULL_HOOK on type={} max_temp={} (kernel full-vote suppressed)",
                        self.batt.charge_type, self.cfg.full_hook_max_temp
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

        // ladder_hook & ladder_vbat
        let lh_path = self.env.cvchg_param_dir.join("ladder_hook");
        if lh_path.exists() {
            let cur_lh = parse_kernel_bool(&read_trimmed(&lh_path).unwrap_or_default());
            if allow
                && self.cfg.ladder_hook_enable == 1
                && self.eff.setpoint >= 4500
                && !self.ladder_dead
            {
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
                            "LADDER_HOOK on type={} last_level={} setpoint={}",
                            self.batt.charge_type, lmv, self.eff.setpoint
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
                        "WARM_HOOK on type={} temp={} (UFCS/PPS WARM 44.0->50.0C)",
                        self.batt.charge_type, self.batt.batt_temp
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
        if warm_allow && self.cfg.shell_temp_inject == 1 {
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
        self.term_hits = 0;
        self.drop_lo_since_ms = 0;
        self.pid.freeze_raise = false;
        self.pid.integral = 0;
        self.pid.last_error = 0;
        self.pid.seen_warn_vbat = false;
        self.pid.ir_drop_hold = false;
        self.failsafe_hits = 0;
        self.failsafe_since_ms = 0;
        self.failsafe_last_hit_ms = 0;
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
        self.adapter_peak_ibat = 0;
        self.throttle_hits = 0;
        self.renegotiate_until_ms = 0;
        self.last_written_ma = -1;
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
        if self.cap_current > 0 && val_ma > self.cap_current {
            val_ma = self.cap_current;
        }
        // UFCS hardware/ADSP steps in 50mA increments: quantize & deduplicate to avoid ADSP race.
        if self.batt.charge_type == 15 && val_ma > 0 {
            let mut min_u = if self.cv_only { 300 } else { 500 };
            if self.cap_current > 0 && min_u > self.cap_current {
                min_u = self.cap_current;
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

    fn rearm_active_forces(&mut self, now_t: u64) {
        if self.env.dry_run || !self.engaged || self.failsafe_latched || self.high_temp_hold {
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
        if self.batt.ui_soc >= self.cfg.soc_cv_only || self.batt.vbat_mv >= self.eff.vbat_cv_only {
            self.cv_only = true;
            if self.engaged {
                let ibat_ibus = self.ibat_ibus_ma();
                if !self.batt.discharging
                    && ibat_ibus > 0
                    && self.target_current > ibat_ibus
                {
                    self.target_current = ibat_ibus;
                }
                if self.target_current > self.cap_current {
                    self.target_current = self.cap_current;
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
        let ibat_ibus = ibat_to_ibus_ma(self.batt.ibat_ma, self.dev.cell_series, v_high);
        let ceil = self.thermal.step(
            self.batt.batt_temp,
            self.cap_current,
            self.cfg.derate_floor_ma,
            self.cfg.thermal_target,
            now_t,
            self.cv_only,
            self.batt.discharging,
            v_high,
            ibat_ibus,
        );
        self.write_thermal_file();
        ceil
    }

    fn set_initial_target(&mut self, now_t: u64) {
        let ceiling_init = self.run_thermal_step(now_t);
        self.ceiling = ceiling_init;
        let hi_v = high_v_mv(self.batt.charge_type);
        let high_bus = self.batt.wired_vbus_mv >= hi_v;
        let ibat_ibus = ibat_to_ibus_ma(self.batt.ibat_ma, self.dev.cell_series, high_bus);
        if high_bus && !self.batt.discharging && ibat_ibus > 0 {
            self.target_current = ibat_ibus;
        } else {
            self.target_current = 0;
        }
        if !self.cv_only {
            if self.batt.charge_type == 8 {
                if self.batt.vbat_mv >= 4300 || self.batt.ui_soc >= 75 {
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
        self.target_current = self
            .target_current
            .min(self.cap_current)
            .min(ceiling_init)
            .max(0);
    }

    fn timer_reset(&mut self, reason: &str) -> bool {
        log_line(&format!(
            "TIMER_RESET #{} start reason={} type={} soc={} temp={} vbat={} ibat={} peak={} tgt={} vbus={}",
            self.timer_reset_count + 1,
            reason,
            self.batt.charge_type,
            self.batt.ui_soc,
            self.batt.batt_temp,
            self.batt.vbat_mv,
            self.batt.ibat_ma,
            self.adapter_peak_ibat,
            self.target_current,
            self.batt.wired_vbus_mv
        ));
        self.csv_row("TIMER_START");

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
                    if (self.batt.charge_type == 8 || self.batt.charge_type == 15)
                        && self.v_high_ok()
                    {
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
        self.adapter_peak_ibat = 0;
        self.throttle_hits = 0;
        self.thermal.reset_window(self.batt.batt_temp, now_end);
        self.gauge
            .resync_baseline(self.batt.vbat_mv, self.batt.ibat_ma, now_end);
        self.pid
            .reset_after_timer_reset(&self.eff, self.batt.vbat_mv, now_end);

        let ramp_tag = if renego_ok && self.batt.wired_vbus_mv < 8000 {
            " (ramping)"
        } else {
            ""
        };
        log_line(&format!(
            "TIMER_RESET done pulse={:.3}s poll={}s renego={} count={} vbus={} ibat={} type={}{}",
            pulse_ms as f64 / 1000.0,
            poll,
            u8::from(renego_ok),
            self.timer_reset_count,
            self.batt.wired_vbus_mv,
            self.batt.ibat_ma,
            self.batt.charge_type,
            ramp_tag
        ));
        self.csv_row("TIMER_DONE");
        true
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

        log_line(&format!(
            "cvchg {} (Rust / {} {}S soc={} kmi={} profile={}) start DRY_RUN={} thermal_tgt={} floor={} setpoint={} pps_sp={} pps_clamp={} fv={} red={} failsafe={} hold={} max_temp={} resume_temp={} cv_soc={} cv_vbat={} ufcs={} vooc={} pps={} bypass_buck={} ladder={}/+{}mv full_hook={} cap_max={} pps_cap={} div={}",
            MODULE_VERSION,
            self.dev.model,
            self.dev.cell_series,
            self.dev.soc_vendor.as_str(),
            self.dev.kmi_key,
            self.dev.profile_label,
            u8::from(self.env.dry_run),
            self.cfg.thermal_target,
            self.cfg.derate_floor_ma,
            self.cfg.setpoint,
            self.cfg.pps_setpoint,
            self.dev.pps_no_ladder_clamp_mv,
            self.cfg.fv_target,
            self.cfg.hard_red,
            self.cfg.failsafe,
            self.cfg.failsafe_hold_ticks,
            self.cfg.engage_max_temp,
            self.cfg.engage_resume_temp,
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
                "epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n{},init,,,,,,,,start\n",
                epoch_secs_f64()
            ),
        );
        self.open_csv_handle();

        let init_temp = read_battery_log(&self.env).map(|b| b.batt_temp);
        let ht_active = ht_hold_is_active(
            &self.env,
            init_temp,
            self.cfg.engage_max_temp,
            self.cfg.engage_resume_temp,
        );
        log_line("STARTUP_CLEANUP stale forces");
        if ht_active {
            self.high_temp_hold = true;
            self.high_temp_logged = true;
            if let Some(t) = init_temp {
                if t >= self.cfg.engage_max_temp {
                    ht_hold_set(&self.env);
                }
            }
            self.release_all("full");
            let _ = sync_plc_force_buck(&self.env, false);
            log_line(&format!(
                "STARTUP_HIGH_TEMP_HOLD temp={} max={} resume={} -> stock (protocol switches deferred)",
                init_temp.map(|v| v.to_string()).unwrap_or_else(|| "NA".into()),
                self.cfg.engage_max_temp,
                self.cfg.engage_resume_temp
            ));
        } else if ht_hold_exists(&self.env) {
            ht_hold_clear(&self.env);
            self.release_and_sync_proto("full");
            log_line(&format!(
                "HIGH_TEMP_RESUME_STARTUP temp={} <= {} ufcs={} vooc={} pps={}",
                init_temp.map(|v| v.to_string()).unwrap_or_else(|| "NA".into()),
                self.cfg.engage_resume_temp,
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
                if self.engaged {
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
            let ladder_available = cvchg_loaded(&self.env)
                && self.cfg.ladder_hook_enable == 1
                && !self.ladder_dead;
            self.eff = compute_eff_thresholds_full(
                &self.cfg,
                self.batt.charge_type,
                ladder_available,
                self.dev.pps_no_ladder_clamp_mv,
            );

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
            self.gauge
                .update(self.batt.vbat_mv, self.batt.ibat_ma, now);

            // Re-arm GAUGE_UPDATE if refresh degraded to >= 3.5s
            if self.engaged
                && !self.failsafe_latched
                && self.batt.wired_online == 1
                && (self.batt.charge_type == 8 || self.batt.charge_type == 15)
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
                    if self.engaged {
                        self.release_all("full");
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
                            "FAILSAFE recover vbat={} -> release & re-engage after high-V",
                            self.batt.vbat_mv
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
                let ibat_ibus = self.ibat_ibus_ma();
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
                if self.cap_current > 0 && self.target_current > self.cap_current {
                    self.target_current = self.cap_current;
                }
                if self.batt.charge_type == 8 || self.batt.charge_type == 15 {
                    let _ = self.write_current(self.target_current, false);
                }
                self.pid.integral = 0;
                self.pid.freeze_raise = true;
                self.cv_only = true;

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
                    self.failsafe_latched = true;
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
                        "FAILSAFE latch {} >= {} -> CHG_DISABLE (no release)",
                        self.failsafe_hits, self.cfg.failsafe_hold_ticks
                    ));
                }
                self.write_state_file();
                sleep_interruptible(500);
                continue;
            } else {
                self.failsafe_hits = 0;
                self.failsafe_since_ms = 0;
                self.failsafe_last_hit_ms = 0;
            }

            // High-temp fallback to stock
            if self.batt.batt_temp >= self.cfg.engage_max_temp {
                if self.engaged {
                    log_line(&format!(
                        "HIGH_TEMP_RELEASE temp={} >= {} (proto={}) -> stock",
                        self.batt.batt_temp, self.cfg.engage_max_temp, self.active_proto
                    ));
                    self.csv_row("HIGH_TEMP_RELEASE");
                    self.high_temp_logged = false;
                }
                if !self.high_temp_logged {
                    if !self.engaged {
                        log_line(&format!(
                            "HIGH_TEMP_HOLD temp={} >= {} -> wait <= {}",
                            self.batt.batt_temp,
                            self.cfg.engage_max_temp,
                            self.cfg.engage_resume_temp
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
                        self.batt.batt_temp,
                        self.cfg.engage_max_temp,
                        self.cfg.engage_resume_temp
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
                if self.batt.batt_temp <= self.cfg.engage_resume_temp {
                    ht_hold_clear(&self.env);
                    self.high_temp_hold = false;
                    self.high_temp_logged = false;
                    self.apply_protocol_switches();
                    log_line(&format!(
                        "HIGH_TEMP_RESUME temp={} <= {} ufcs={} vooc={} pps={}",
                        self.batt.batt_temp,
                        self.cfg.engage_resume_temp,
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
                    self.term_hits = 0;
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
                } else if (self.batt.charge_type == 8 || self.batt.charge_type == 15)
                    && self.cap_valid
                {
                    // ready
                } else {
                    self.write_state_file();
                    sleep_interruptible(1000);
                    continue;
                }
            }

            // Protocol switch handling
            if self.last_chgtype == 0 {
                self.last_chgtype = self.batt.charge_type;
            } else if self.batt.charge_type != self.last_chgtype {
                if self.last_chgtype == 8 {
                    if !vset(&self.env, &self.env.vot_dir.join("PPS_CURR/force_active"), "0")
                        || !vset(&self.env, &self.env.vot_dir.join("PPS_CURR/force_val"), "0")
                    {
                        self.write_fail = true;
                    }
                } else if self.last_chgtype == 15
                    && (!vset(
                        &self.env,
                        &self.env.vot_dir.join("UFCS_CURR/force_active"),
                        "0",
                    ) || !vset(&self.env, &self.env.vot_dir.join("UFCS_CURR/force_val"), "0"))
                {
                    self.write_fail = true;
                }
                log_line(&format!(
                    "PROTO_SWITCH {} -> {}; old CURR cleared",
                    self.last_chgtype, self.batt.charge_type
                ));
                self.last_chgtype = self.batt.charge_type;
                self.drop_lo_since_ms = 0;
                self.last_written_ma = -1;
                if self.engaged {
                    self.active_proto = self.batt.charge_type;
                    if (self.batt.charge_type == 8 || self.batt.charge_type == 15)
                        && self.cap_valid
                    {
                        if self.target_current > self.cap_current {
                            self.target_current = self.cap_current;
                        }
                        if !self.write_current(self.target_current, false) {
                            continue;
                        }
                    }
                }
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

            // Protocol filter (only engage PPS=8 & UFCS=15)
            if self.batt.charge_type != 8 && self.batt.charge_type != 15 {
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
                self.pid.integral = 0;
                self.pid.last_error = 0;
                self.pid.seen_warn_vbat = false;
                self.pid.ir_drop_hold = false;
                let now_eng = now_ms();
                self.pid.last_ms = now_eng;
                self.last_written_ma = -1;
                if !self.write_current(self.target_current, false) {
                    continue;
                }
                self.engaged = true;
                self.active_proto = self.batt.charge_type;
                self.term_hits = 0;
                self.saw_high_v = false;
                self.pid.freeze_raise = false;
                self.failsafe_hits = 0;
                self.failsafe_since_ms = 0;
                self.failsafe_last_hit_ms = 0;
                self.drop_lo_since_ms = 0;
                self.ladder_dead = false;
                self.adapter_peak_ibat = 0;
                self.throttle_hits = 0;
                self.last_timer_reset_ms = now_eng;
                self.gauge.engage_ms = now_eng;
                self.gauge.rearm_ms = 0;
                self.gauge.stale = false;
                self.gauge.slow_mode = false;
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
                    // Low-V/low-SOC with positive current: allow coarse ramp on tick-1 ENGAGE
                    // (stale >= 2.5s still gates raise if gauge stops updating).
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
                    log_line(&format!(
                        "ENGAGE type={} soc={} vbat={} ibat={} cap={} sp={} cv={} target={}",
                        self.batt.charge_type,
                        self.batt.ui_soc,
                        self.batt.vbat_mv,
                        self.batt.ibat_ma,
                        self.cap_current,
                        self.eff.setpoint,
                        u8::from(self.cv_only),
                        self.target_current
                    ));
                }
                self.sync_kernel_hooks();
            }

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

            let ibat_ibus = self.ibat_ibus_ma();
            if self.engaged
                && self.batt.charge_type == 15
                && !self.batt.discharging
                && self.v_high_ok()
                && ibat_ibus > self.adapter_peak_ibat
            {
                self.adapter_peak_ibat = ibat_ibus;
            }

            // On-demand UFCS Timer Reset + 180min fallback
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
                && self.batt.vbat_mv < self.eff.setpoint - self.cfg.timer_reset_vbat_margin
                && self.batt.ui_soc < self.cfg.timer_reset_soc
                && self.timer_reset_count < self.cfg.timer_reset_max
                && self.batt.batt_temp < self.cfg.engage_max_temp - 20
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
                    && self.target_current >= 5800
                    && self.ceiling >= 5800
                    && ibat_ibus >= 2000
                    && self.target_current - ibat_ibus >= 1200
                    && self.adapter_peak_ibat >= self.target_current - 800
                    && self.adapter_peak_ibat - ibat_ibus >= 1000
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

            // HARD_RED emergency current cut
            if self.batt.vbat_mv >= self.eff.hard_red {
                let mut red_base = self.target_current;
                if !self.batt.discharging && ibat_ibus > 0 && red_base > ibat_ibus {
                    red_base = ibat_ibus;
                }
                let mut next_curr = red_base * (100 - MAX_STEP_EMERG_PCT) / 100;
                if self.batt.charge_type == 8
                    && !self.batt.discharging
                    && ibat_ibus > 550
                {
                    next_curr = next_curr.min(ibat_ibus - 250);
                } else if self.batt.charge_type == 15 && self.last_written_ma >= 350 {
                    next_curr = next_curr.min(self.last_written_ma - 50);
                }
                if next_curr >= self.target_current && self.target_current > 0 {
                    next_curr = self.target_current - 1;
                }
                self.target_current = next_curr.min(self.ceiling).min(self.cap_current).max(300);
                if !self.write_current(self.target_current, false) {
                    continue;
                }
                self.pid.integral = 0;
                self.pid.freeze_raise = true;
                log_line(&format!(
                    "HARD_RED vbat={} red={} ibat={} -> target={} (raise frozen)",
                    self.batt.vbat_mv, self.eff.hard_red, self.batt.ibat_ma, self.target_current
                ));
                self.csv_row("HARD_RED");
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

            // Full-charge termination
            if self.batt.ui_soc >= self.cfg.term_soc
                && !self.batt.discharging
                && self.batt.ibat_ma <= self.cfg.term_curr
            {
                self.term_hits += 1;
                if self.term_hits >= self.cfg.term_count {
                    log_line(&format!(
                        "TERMINATE soc={} ibat={} -> release all",
                        self.batt.ui_soc, self.batt.ibat_ma
                    ));
                    self.done_full = true;
                    self.release_and_sync_proto("full");
                    self.write_state_file();
                    continue;
                }
            } else {
                self.term_hits = 0;
            }

            if self.target_current > self.ceiling {
                self.target_current = self.ceiling;
                if !self.write_current(self.target_current, false) {
                    continue;
                }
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

            // EMERG over-volt_max step-down
            let now_pid = now_ms();
            let dt_ms = now_pid.saturating_sub(self.pid.last_ms).max(1) as i64;
            self.pid.last_ms = now_pid;
            let error = self.eff.setpoint - self.batt.vbat_mv;

            if self.batt.vbat_mv > self.eff.volt_max {
                let exceed = self.batt.vbat_mv - self.eff.volt_max;
                let step_pct = (1 + exceed / 3).clamp(1, 8);
                let mut em_base = self.target_current;
                if !self.batt.discharging && ibat_ibus > 0 && em_base > ibat_ibus {
                    em_base = ibat_ibus;
                }
                let mut next_curr = em_base * (100 - step_pct) / 100;
                if self.batt.charge_type == 8
                    && !self.batt.discharging
                    && ibat_ibus > 550
                    && exceed >= 3
                {
                    next_curr = next_curr.min(ibat_ibus - 250);
                } else if self.batt.charge_type == 15 && self.last_written_ma >= 350 {
                    next_curr = next_curr.min(self.last_written_ma - 50);
                }
                if next_curr >= self.target_current && self.target_current > 0 {
                    next_curr = self.target_current - 1;
                }
                self.target_current = next_curr.max(300);
                self.pid.integral = 0;
                self.pid.freeze_raise = true;
                if !self.write_current(self.target_current, false) {
                    continue;
                }
                log_line(&format!(
                    "EMERG vbat={} vmax={} exceed={} mV step={} percent -> {}",
                    self.batt.vbat_mv, self.eff.volt_max, exceed, step_pct, self.target_current
                ));
                self.csv_row("EMERG");
                self.write_state_file();
                sleep_interruptible(500);
                continue;
            }

            let v_high = self.v_high_ok();
            let pps_env = compute_pps_envelope(
                &self.eff,
                &self.gauge,
                self.batt.charge_type,
                self.batt.vbat_mv,
                ibat_ibus,
                self.batt.ui_soc,
                self.batt.discharging,
                v_high,
            );

            let was_ir_hold = self.pid.ir_drop_hold;
            let out = self.pid.step(
                &self.cfg,
                &self.eff,
                &self.gauge,
                self.batt.charge_type,
                self.dev.cell_series,
                self.batt.vbat_mv,
                ibat_ibus,
                self.batt.ui_soc,
                self.batt.discharging,
                v_high,
                self.cv_only,
                self.cap_current,
                self.ceiling,
                dt_ms,
                pps_env,
                self.target_current,
                self.last_written_ma,
            );
            if !was_ir_hold && self.pid.ir_drop_hold {
                log_line(&format!(
                    "IR_DROP_HOLD vbat={} dv={} ibat={} di={} vbus={} -> coarse paused until >= {}",
                    self.batt.vbat_mv,
                    self.gauge.dv_mv,
                    self.batt.ibat_ma,
                    self.gauge.di_ma,
                    self.batt.wired_vbus_mv,
                    self.eff.warn
                ));
            }
            self.target_current = out.target_current;
            if out.should_write && !self.write_current(self.target_current, false) {
                continue;
            }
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
