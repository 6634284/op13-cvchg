// SPDX-License-Identifier: GPL-2.0-only
// Gauge freshness & single-tick IBUS delta tracker, Stage A PID / CV deadband / soft ratchet
// candidate generator, and PPS ±40mV-step-aware current envelope.

use crate::config::Config;
use crate::control::arbiter::{
    CandidateKind, StageACandidate, StageBVotes, TwoStageArbiter, VoteSource,
};
use crate::control::thresholds::{ibat_to_ibus_ma, EffThresholds};
use crate::units::{BusMa, CellMa, CellMv, CellSeries};

const INTEGRAL_CLAMP: i64 = 200;
/// Steady-state CV deadband width (mV): suppresses +1% jitter raises in `[eff.setpoint - 5, eff.setpoint]`.
pub const CV_DEADBAND_MV: i64 = 5;

#[derive(Clone, Debug, Default)]
pub struct GaugeTracker {
    pub last_vbat: i64,
    pub last_ibat: i64,
    /// Per-tick 11V bus-scaled current computed with THAT tick's `v_high_ok` (prevents 5V<->11V `di` distortion).
    pub last_ibus: BusMa,
    pub change_ms: u64,
    pub dv_mv: i64,
    pub di_ma: i64,
    pub di_ibus: i64,
    pub has_ibus_sample: bool,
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
        self.last_ibus = BusMa(0);
        self.change_ms = 0;
        self.dv_mv = 0;
        self.di_ma = 0;
        self.di_ibus = 0;
        self.has_ibus_sample = false;
        self.dt_ms = 1000;
        self.fresh = false;
        self.seen_fresh = false;
        self.stale = false;
        self.slow_mode = false;
        self.rearm_ms = 0;
        self.engage_ms = 0;
    }

    /// Re-anchor baseline with strongly typed units after an intentional interruption (e.g. TIMER_RESET)
    /// without clearing `seen_fresh` or triggering false `slow_mode` / IR-drop deltas.
    pub fn resync_baseline_sample(
        &mut self,
        vbat: CellMv,
        ibat: CellMa,
        series: CellSeries,
        v_high_ok: bool,
        now_t: u64,
    ) {
        self.last_vbat = vbat.0;
        self.last_ibat = ibat.0;
        self.last_ibus = series.cell_to_bus(ibat, v_high_ok);
        self.has_ibus_sample = true;
        self.change_ms = now_t;
        self.dv_mv = 0;
        self.di_ma = 0;
        self.di_ibus = 0;
        self.dt_ms = 1000;
        self.fresh = false;
        self.stale = false;
    }

    /// Legacy test-compatible helper (assumes 2S / 1:1 IBUS).
    #[cfg(test)]
    pub fn resync_baseline(&mut self, vbat_mv: i64, ibat_ma: i64, now_t: u64) {
        self.last_vbat = vbat_mv;
        self.last_ibat = ibat_ma;
        self.last_ibus = BusMa(ibat_ma);
        self.has_ibus_sample = false;
        self.change_ms = now_t;
        self.dv_mv = 0;
        self.di_ma = 0;
        self.di_ibus = 0;
        self.dt_ms = 1000;
        self.fresh = false;
        self.stale = false;
    }

    /// Primary typed sample update: converts each tick's `ibat` to `BusMa` using THAT tick's `v_high_ok`,
    /// so `di_ibus = cur_ibus - last_ibus` stays accurate across 5V <-> 11V CP regime switches on 1S packs.
    pub fn update_sample(
        &mut self,
        vbat: CellMv,
        ibat: CellMa,
        series: CellSeries,
        v_high_ok: bool,
        now_t: u64,
    ) {
        let cur_ibus = series.cell_to_bus(ibat, v_high_ok);
        if self.change_ms == 0 {
            self.last_vbat = vbat.0;
            self.last_ibat = ibat.0;
            self.last_ibus = cur_ibus;
            self.has_ibus_sample = true;
            self.change_ms = now_t;
            self.dv_mv = 0;
            self.di_ma = 0;
            self.di_ibus = 0;
            self.dt_ms = 1000;
            self.fresh = false;
            self.seen_fresh = false;
            self.stale = false;
            self.slow_mode = false;
            return;
        }
        if vbat.0 != self.last_vbat || ibat.0 != self.last_ibat {
            let dt = now_t.saturating_sub(self.change_ms).clamp(100, 60_000);
            self.dv_mv = vbat.0 - self.last_vbat;
            self.di_ma = ibat.0 - self.last_ibat;
            self.di_ibus = cur_ibus.0 - self.last_ibus.0;
            self.dt_ms = dt;
            self.last_vbat = vbat.0;
            self.last_ibat = ibat.0;
            self.last_ibus = cur_ibus;
            self.has_ibus_sample = true;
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

    /// Legacy test-compatible update without topology/VBUS regime context.
    #[cfg(test)]
    pub fn update(&mut self, vbat_mv: i64, ibat_ma: i64, now_t: u64) {
        self.update_sample(CellMv(vbat_mv), CellMa(ibat_ma), CellSeries::S2, true, now_t);
        self.has_ibus_sample = false;
    }

    /// Return single-frame IBUS delta (uses per-sample `di_ibus` whenever `update_sample` was used).
    pub const fn effective_di_ibus(&self, cell_series: u8, v_high_ok: bool) -> i64 {
        if self.has_ibus_sample {
            self.di_ibus
        } else {
            ibat_to_ibus_ma(self.di_ma, cell_series, v_high_ok)
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PidOutput {
    pub adjust: i64,
    pub should_write: bool,
    pub target_current: i64,
    pub win_voter: VoteSource,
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
    /// Tiered soft ratchet: temporary raise cap set on low/mid-SOC `EMERG` / `HARD_RED`
    /// and smoothly lifted once voltage drops below `eff.warn` with fresh stable frames.
    pub soft_cap_ma: Option<BusMa>,
    pub soft_cap_stable_hits: u8,
}

impl PidState {
    /// Full protocol-state reset on `PROTO_SWITCH` (8 <-> 15) or fresh ENGAGE.
    pub fn reset_for_proto_switch(&mut self, now_t: u64) {
        self.integral = 0;
        self.last_error = 0;
        self.last_ms = now_t;
        self.warn_tick = 0;
        self.freeze_raise = false;
        self.seen_warn_vbat = false;
        self.ir_drop_hold = false;
        self.soft_cap_ma = None;
        self.soft_cap_stable_hits = 0;
    }

    /// Re-sync IR-drop tracking, clear integral & soft ratchet, and anchor error after TIMER_RESET.
    pub fn reset_after_timer_reset(&mut self, eff: &EffThresholds, vbat_mv: i64, now_t: u64) {
        self.integral = 0;
        self.last_error = eff.setpoint - vbat_mv;
        self.last_ms = now_t;
        self.seen_warn_vbat = vbat_mv >= eff.warn;
        self.ir_drop_hold = false;
        self.soft_cap_ma = None;
        self.soft_cap_stable_hits = 0;
    }

    /// Latch a temporary soft ratchet ceiling on low/mid-SOC `EMERG` or `HARD_RED` cutbacks.
    pub fn latch_overvolt_soft_cap(&mut self, cut_target: BusMa, cv_only: bool) {
        self.integral = 0;
        self.freeze_raise = true;
        if cv_only {
            self.soft_cap_ma = None;
            self.soft_cap_stable_hits = 0;
            return;
        }
        let next = match self.soft_cap_ma {
            Some(prev) => BusMa(prev.0.min(cut_target.0)),
            None => cut_target,
        };
        self.soft_cap_ma = Some(next);
        self.soft_cap_stable_hits = 0;
    }

    /// Gently release the temporary soft ratchet once voltage has safely recovered below `eff.warn`
    /// with consecutive fresh frames (never permanently locks power on a single transient spike).
    #[allow(clippy::too_many_arguments)]
    fn update_soft_cap(
        &mut self,
        eff: &EffThresholds,
        gauge: &GaugeTracker,
        vbat_mv: i64,
        discharging: bool,
        v_high_ok: bool,
        cv_only: bool,
        cap_current: i64,
    ) {
        let Some(cur_sc) = self.soft_cap_ma else {
            return;
        };
        if cv_only {
            self.soft_cap_ma = None;
            self.soft_cap_stable_hits = 0;
            return;
        }
        if vbat_mv >= eff.stop {
            self.soft_cap_stable_hits = 0;
            return;
        }
        if vbat_mv < eff.warn && v_high_ok && !discharging && gauge.fresh {
            self.soft_cap_stable_hits = self.soft_cap_stable_hits.saturating_add(1);
            if self.soft_cap_stable_hits >= 2 {
                let lift_step = (cap_current * 5 / 100).clamp(150, 400);
                let next_sc = cur_sc.0.saturating_add(lift_step);
                if cap_current <= 0 || next_sc >= cap_current {
                    self.soft_cap_ma = None;
                    self.soft_cap_stable_hits = 0;
                } else {
                    self.soft_cap_ma = Some(BusMa(next_sc));
                }
            }
        }
    }

    /// Stage A stateful candidate generator (`PpsHold > PidStep`).
    /// Updates PID integral, IR-drop collapse latch, CV deadband, and soft ratchet, returning
    /// a `StageACandidate` to be arbitrated against Stage B upper-bound votes.
    #[allow(clippy::too_many_arguments)]
    pub fn generate_stage_a_candidate(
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
        dt_ms: i64,
        pps_env: i64,
        target_current: i64,
        last_written_ma: i64,
    ) -> StageACandidate {
        let dt_ms = dt_ms.max(1);
        let error = eff.setpoint - vbat_mv;

        // Track whether this session has reached the high-voltage knee (eff.warn).
        // Uses single-sample `gauge.effective_di_ibus()` so 1S 5V<->11V transitions cannot distort `di_ibus`.
        let di_ibus = gauge.effective_di_ibus(cell_series, v_high_ok);
        if vbat_mv >= eff.warn {
            self.seen_warn_vbat = true;
            self.ir_drop_hold = false;
        } else if self.seen_warn_vbat
            && (!v_high_ok || (gauge.fresh && gauge.dv_mv <= -60 && di_ibus <= -400))
        {
            self.ir_drop_hold = true;
        }

        // Update tiered soft ratchet recovery when below eff.warn with fresh frames.
        self.update_soft_cap(
            eff,
            gauge,
            vbat_mv,
            discharging,
            v_high_ok,
            cv_only,
            cap_current,
        );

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
            // Constant-voltage steady-state deadband [eff.setpoint - 5mV, eff.setpoint]:
            // suppress pointless +1% micro-raises without affecting down-steps or EMERG/HARD_RED.
            if vbat_mv >= eff.setpoint - CV_DEADBAND_MV {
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
        let pps_hyst =
            if chgtype == 8 && vbat_mv < eff.warn && !gauge.slow_mode && !self.ir_drop_hold {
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
            return StageACandidate {
                kind: CandidateKind::PidStep,
                target: BusMa(300),
                adjust,
                wants_write: true,
                force_write: false,
            };
        }

        if pps_hold {
            // Keep PPS_CURR steady while the kernel steps VBUS +40mV/500ms
            // (now_curr == target_curr gate); Stage B still enforces Cap/Thermal/KernelSafety.
            return StageACandidate {
                kind: CandidateKind::PpsHold,
                target: BusMa(target_current.max(0)),
                adjust,
                wants_write: true,
                force_write: last_written_ma < 0,
            };
        }

        if adjust != 0 {
            let mut coarse_ok = false;
            let mut coarse_step = cfg.ramp_coarse_ma;
            if adjust > 0
                && coarse_step > 0
                && !self.ir_drop_hold
                && self.soft_cap_ma.is_none()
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
            if adjust > 0 {
                if let Some(sc) = self.soft_cap_ma {
                    next_curr = next_curr.min(sc.0.max(target_current));
                }
            }
            if !cv_only && next_curr < 500 {
                next_curr = 500;
            } else if cv_only && next_curr < 300 && vbat_mv < eff.setpoint {
                next_curr = 300;
            }
            return StageACandidate {
                kind: CandidateKind::PidStep,
                target: BusMa(next_curr.max(0)),
                adjust,
                wants_write: true,
                force_write: false,
            };
        }

        if pps_env > 0 && target_current > pps_env + pps_hyst {
            return StageACandidate {
                kind: CandidateKind::PidStep,
                target: BusMa(pps_env.max(0)),
                adjust,
                wants_write: true,
                force_write: false,
            };
        }

        if last_written_ma < 0 {
            return StageACandidate {
                kind: CandidateKind::PidStep,
                target: BusMa(target_current.max(0)),
                adjust,
                wants_write: true,
                force_write: true,
            };
        }

        // Steady hold (adjust == 0, within PPS hysteresis band if PPS):
        // use PpsHold when pps_env > 0 so Stage B does not pull down inside the hysteresis band,
        // while still applying Cap/Thermal/KernelSafety immediately if they drop below target_current.
        let kind = if pps_env > 0 {
            CandidateKind::PpsHold
        } else {
            CandidateKind::PidStep
        };
        StageACandidate {
            kind,
            target: BusMa(target_current.max(0)),
            adjust,
            wants_write: false,
            force_write: false,
        }
    }

    /// Execute Stage A candidate generation + Stage B Min-Vote arbitration in one cohesive step.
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
        target_current: i64,
        last_written_ma: i64,
    ) -> PidOutput {
        let cand = self.generate_stage_a_candidate(
            cfg,
            eff,
            gauge,
            chgtype,
            cell_series,
            vbat_mv,
            ibat_ibus_ma,
            soc,
            discharging,
            v_high_ok,
            cv_only,
            cap_current,
            dt_ms,
            pps_env,
            target_current,
            last_written_ma,
        );
        let votes = StageBVotes {
            cap: Some(BusMa(cap_current)),
            thermal: Some(BusMa(ceiling)),
            pps_env: if pps_env > 0 {
                Some(BusMa(pps_env))
            } else {
                None
            },
            // Shadow-only in Phase 3: OEM safety voters are logged via KernelSafetyShadowTracker,
            // never injected into Stage B until real-device validation confirms zero false positives.
            kernel_safety: None,
        };
        let dec = TwoStageArbiter::arbitrate(cand, votes, BusMa(last_written_ma));
        PidOutput {
            adjust: dec.adjust,
            should_write: dec.should_write,
            target_current: dec.target.0,
            win_voter: dec.win_voter,
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub fn compute_pps_envelope(
    eff: &EffThresholds,
    gauge: &GaugeTracker,
    chgtype: i64,
    vbat_mv: i64,
    ibat_ibus_ma: i64,
    soc: i64,
    discharging: bool,
    v_high_ok: bool,
) -> i64 {
    if chgtype != 8 || discharging || !v_high_ok {
        return 0;
    }
    if vbat_mv >= eff.stop
        && ibat_ibus_ma >= 300
        && gauge.fresh
        && gauge.dv_mv >= 10
        && vbat_mv + gauge.dv_mv >= eff.setpoint
    {
        return (ibat_ibus_ma - 250).max(500);
    }
    if gauge.slow_mode && vbat_mv >= eff.warn {
        if ibat_ibus_ma >= 300 {
            return ibat_ibus_ma + 100;
        }
        return 0;
    }
    if vbat_mv >= eff.stop {
        if ibat_ibus_ma >= 300 {
            return (ibat_ibus_ma + 100).max(500);
        }
        return 0;
    }
    if vbat_mv >= eff.warn {
        if ibat_ibus_ma >= 300 {
            return ibat_ibus_ma + 250;
        }
        return 0;
    }
    let mut env = if gauge.slow_mode {
        ibat_ibus_ma + 300
    } else if vbat_mv < eff.setpoint - 220 && soc < 75 {
        ibat_ibus_ma + 1000
    } else {
        ibat_ibus_ma + 500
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
