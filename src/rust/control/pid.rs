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

/// Low-temperature handover to stock (< 15.0°C) and hysteresis resume (>= 17.0°C).
pub const LOW_TEMP_HOLD_01C: i64 = 150;
pub const LOW_TEMP_RESUME_01C: i64 = 170;
/// Cool-battery conservative ramp ceiling (< 22.0°C): caps coarse step & retains PPS envelope.
pub const COOL_TEMP_MAX_01C: i64 = 220;

/// Online single-cell internal resistance thresholds (mΩ) & sampling guards.
pub const HIGH_R_MOHM_THRESH: i64 = 100;
pub const HIGH_R_CLEAR_MOHM: i64 = 85;
pub const HIGH_R_MIN_DI_MA: i64 = 500;
pub const HIGH_R_MIN_VBAT_MV: i64 = 4200;
pub const HIGH_R_MAX_DT_MS: u64 = 2500;
pub const HIGH_R_HIT_WINDOW_MS: u64 = 15_000;
pub const HIGH_R_CONSEC_HITS: u8 = 2;
pub const HIGH_R_COARSE_CAP_MA: i64 = 150;
/// Wide-window cross-frame DCIR estimation (catches steady 200-350mA/s PPS ramps on aging cells
/// without false positives on healthy 35-65mOhm cells).
pub const WIDE_R_MIN_ANCHOR_IBAT_MA: i64 = 300;
pub const WIDE_R_MIN_DI_MA: i64 = 1500;
pub const WIDE_R_MIN_SPAN_MS: u64 = 2000;
pub const WIDE_R_MAX_SPAN_MS: u64 = 15_000;
pub const WIDE_R_MIN_VBAT_MV: i64 = 4250;
pub const WIDE_R_MOHM_THRESH: i64 = 90;
/// Repeat HARD_RED episode tracking: >= 2 distinct episodes within 120s locks `soft_cap_ma`.
pub const HARD_RED_REPEAT_WINDOW_MS: u64 = 120_000;
pub const HARD_RED_LOCK_EPISODES: u8 = 2;
/// Gentle coarse-step cap (mA) during deferred high-SOC plug-in ramp (`soc >= soc_cv_only` below `eff.warn`).
pub const HIGH_SOC_GENTLE_COARSE_CAP_MA: i64 = 100;
/// Fast voltage-rise lookahead brake threshold (mV/frame) when 2-step projection reaches `eff.warn`.
pub const SLOPE_BRAKE_DV_MV: i64 = 30;

/// Scheme C+ PPS voltage-margin layering below `eff.warn` and bounded hold timers.
pub const PPS_PRE_WARN_MARGIN_MV: i64 = 60;
pub const PPS_PRE_WARN_HIGH_R_MARGIN_MV: i64 = 120;
pub const PPS_PRE_WARN_TIGHT_MARGIN_MV: i64 = 30;
pub const PPS_HOLD_MAX_MS: u64 = 2500;
pub const PPS_RAMP_SETTLE_MS: u64 = 2000;

/// Runtime context for Scheme C+ PPS envelope evaluation.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PpsEnvContext {
    pub led_on: bool,
    pub cool_mode: bool,
    pub high_r_mode: bool,
    pub ir_drop_hold: bool,
    pub target_current: i64,
}

/// Runtime context for Scheme C+ Stage A PID step + Stage B OEM safety vote.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PidStepContext {
    pub led_on: bool,
    pub cool_mode: bool,
    pub kernel_safety: Option<BusMa>,
}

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
    /// When `soft_cap_locked` is true (repeat `HARD_RED` episodes), the cap stays latched for the session.
    pub soft_cap_ma: Option<BusMa>,
    pub soft_cap_stable_hits: u8,
    pub soft_cap_locked: bool,
    pub hard_red_episodes: u8,
    pub hard_red_in_episode: bool,
    pub hard_red_last_episode_ms: u64,
    /// Online high-internal-resistance session latch (single-frame `>= 100 mΩ` x2 or wide-window `>= 90 mΩ`).
    pub high_r_mode: bool,
    pub high_r_hits: u8,
    pub high_r_last_hit_ms: u64,
    pub last_r_mohm: i64,
    pub last_r_obs_ms: u64,
    /// Wide-window cross-frame DCIR anchor (monotonic charging ramp segment within 15s).
    pub wide_r_anchor_vbat: i64,
    pub wide_r_anchor_ibat: i64,
    pub wide_r_anchor_ms: u64,
    pub last_wide_r_obs_ms: u64,
    /// Bounded timer for envelope-band `PpsHold` (releases after `PPS_HOLD_MAX_MS` to prevent shunt deadlock).
    pub pps_hold_elapsed_ms: u64,
    /// Time-bounded settle hold after Zone-1 open-CC PPS raises (honors kernel `now_curr == target_curr` gate).
    pub pps_ramp_hold_ms: u64,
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
        self.soft_cap_locked = false;
        self.hard_red_episodes = 0;
        self.hard_red_in_episode = false;
        self.hard_red_last_episode_ms = 0;
        self.high_r_mode = false;
        self.high_r_hits = 0;
        self.high_r_last_hit_ms = 0;
        self.last_r_mohm = 0;
        self.last_r_obs_ms = 0;
        self.wide_r_anchor_vbat = 0;
        self.wide_r_anchor_ibat = 0;
        self.wide_r_anchor_ms = 0;
        self.last_wide_r_obs_ms = 0;
        self.pps_hold_elapsed_ms = 0;
        self.pps_ramp_hold_ms = 0;
    }

    /// Re-sync IR-drop tracking, clear integral & unlocked soft ratchet, and anchor error after TIMER_RESET.
    /// Preserves `high_r_mode` and locked `soft_cap_ma` since the physical battery pack has not changed.
    pub fn reset_after_timer_reset(&mut self, eff: &EffThresholds, vbat_mv: i64, now_t: u64) {
        self.integral = 0;
        self.last_error = eff.setpoint - vbat_mv;
        self.last_ms = now_t;
        self.seen_warn_vbat = vbat_mv >= eff.warn;
        self.ir_drop_hold = false;
        if !self.soft_cap_locked {
            self.soft_cap_ma = None;
        }
        self.soft_cap_stable_hits = 0;
        self.hard_red_in_episode = false;
        self.high_r_last_hit_ms = 0;
        self.last_r_obs_ms = 0;
        self.wide_r_anchor_vbat = 0;
        self.wide_r_anchor_ibat = 0;
        self.wide_r_anchor_ms = 0;
        self.last_wide_r_obs_ms = 0;
        self.pps_hold_elapsed_ms = 0;
        self.pps_ramp_hold_ms = 0;
    }

    /// Observe per-tick IR-drop collapse and online single-cell internal resistance (`dv / di_cell`).
    /// Idempotent per `gauge.change_ms` so callers may invoke it prior to `compute_pps_envelope_with_ctx`.
    pub fn observe_dynamics(
        &mut self,
        eff: &EffThresholds,
        gauge: &GaugeTracker,
        cell_series: u8,
        vbat_mv: i64,
        v_high_ok: bool,
        led_on: bool,
    ) {
        // Track whether this session has reached the high-voltage knee (eff.warn).
        // Uses single-sample `gauge.effective_di_ibus()` so 1S 5V<->11V transitions cannot distort `di_ibus`.
        // True bus sag (`!v_high_ok`) always latches `ir_drop_hold`; high-VBUS single-frame current/voltage
        // drops only latch when screen is off (`!led_on`) so GPU/3DMark heavy load shunt is never misclassified.
        let di_ibus = gauge.effective_di_ibus(cell_series, v_high_ok);
        if vbat_mv >= eff.warn {
            self.seen_warn_vbat = true;
            self.ir_drop_hold = false;
        } else if self.seen_warn_vbat
            && (!v_high_ok || (!led_on && gauge.fresh && gauge.dv_mv <= -60 && di_ibus <= -400))
        {
            self.ir_drop_hold = true;
        }

        // Re-arm HARD_RED episode detector once voltage has genuinely recovered below eff.warn.
        if vbat_mv < eff.warn && gauge.fresh {
            self.hard_red_in_episode = false;
        }

        // Online single-cell DCIR estimation on fresh short-interval high-voltage transitions
        // (valid for both 1S and 2S because `gauge.di_ma` is always single-cell current in mA;
        // gated to `vbat >= 4200 mV`, `|di| >= 500 mA`, and 2 hits within 15s to prevent low-V load false positives).
        if gauge.fresh
            && v_high_ok
            && vbat_mv >= HIGH_R_MIN_VBAT_MV
            && gauge.change_ms != self.last_r_obs_ms
            && gauge.dt_ms <= HIGH_R_MAX_DT_MS
            && gauge.di_ma.abs() >= HIGH_R_MIN_DI_MA
            && ((gauge.dv_mv > 0 && gauge.di_ma > 0) || (gauge.dv_mv < 0 && gauge.di_ma < 0))
        {
            self.last_r_obs_ms = gauge.change_ms;
            let r_mohm = (gauge.dv_mv.abs() * 1000) / gauge.di_ma.abs();
            self.last_r_mohm = r_mohm;
            if r_mohm >= HIGH_R_MOHM_THRESH {
                if self.high_r_hits > 0
                    && self.high_r_last_hit_ms > 0
                    && gauge.change_ms.saturating_sub(self.high_r_last_hit_ms)
                        <= HIGH_R_HIT_WINDOW_MS
                {
                    self.high_r_hits = self.high_r_hits.saturating_add(1);
                } else {
                    self.high_r_hits = 1;
                }
                self.high_r_last_hit_ms = gauge.change_ms;
                if self.high_r_hits >= HIGH_R_CONSEC_HITS {
                    self.high_r_mode = true;
                }
            } else if r_mohm < HIGH_R_CLEAR_MOHM {
                self.high_r_hits = 0;
                self.high_r_last_hit_ms = 0;
            }
        }

        // Wide-window cross-frame DCIR estimation (2s..15s, ΔI_cell >= 1500mA, vbat >= 4250mV):
        // catches aging high-IR cells during smooth 200-350mA/s PPS ramps where single-frame |di| < 500mA.
        if gauge.fresh && gauge.change_ms != self.last_wide_r_obs_ms {
            self.last_wide_r_obs_ms = gauge.change_ms;
            let cur_ibat = gauge.last_ibat;
            if !v_high_ok || cur_ibat < WIDE_R_MIN_ANCHOR_IBAT_MA {
                self.wide_r_anchor_ms = 0;
                self.wide_r_anchor_vbat = 0;
                self.wide_r_anchor_ibat = 0;
            } else if self.wide_r_anchor_ms == 0
                || gauge.di_ma < 0
                || cur_ibat < self.wide_r_anchor_ibat
                || gauge.change_ms.saturating_sub(self.wide_r_anchor_ms) > WIDE_R_MAX_SPAN_MS
            {
                self.wide_r_anchor_ms = gauge.change_ms;
                self.wide_r_anchor_vbat = vbat_mv;
                self.wide_r_anchor_ibat = cur_ibat;
            } else {
                let di = cur_ibat - self.wide_r_anchor_ibat;
                let dv = vbat_mv - self.wide_r_anchor_vbat;
                let span = gauge.change_ms.saturating_sub(self.wide_r_anchor_ms);
                if di >= WIDE_R_MIN_DI_MA
                    && span >= WIDE_R_MIN_SPAN_MS
                    && vbat_mv >= WIDE_R_MIN_VBAT_MV
                    && dv > 0
                {
                    let r_mohm = (dv * 1000) / di;
                    self.last_r_mohm = r_mohm;
                    if r_mohm >= WIDE_R_MOHM_THRESH {
                        self.high_r_mode = true;
                    }
                    self.wide_r_anchor_ms = gauge.change_ms;
                    self.wide_r_anchor_vbat = vbat_mv;
                    self.wide_r_anchor_ibat = cur_ibat;
                }
            }
        }
    }

    /// Latch a temporary soft ratchet ceiling on `EMERG` or `HARD_RED` cutbacks.
    /// When `soft_cap_locked` is true (repeat `HARD_RED`), monotonically tightens even during `permanent_cv`.
    pub fn latch_overvolt_soft_cap(&mut self, cut_target: BusMa, permanent_cv: bool) {
        self.integral = 0;
        self.freeze_raise = true;
        if permanent_cv && !self.soft_cap_locked {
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

    /// Track distinct `HARD_RED` (or live `FAILSAFE`) overvolt episodes and lock `soft_cap_ma`
    /// once `>= HARD_RED_LOCK_EPISODES` occur within `HARD_RED_REPEAT_WINDOW_MS`.
    /// Returns `true` when `soft_cap_locked` newly transitions `false -> true`.
    pub fn latch_hard_red_soft_cap(
        &mut self,
        cut_target: BusMa,
        permanent_cv: bool,
        now_t: u64,
    ) -> bool {
        let was_locked = self.soft_cap_locked;
        if !self.hard_red_in_episode {
            self.hard_red_in_episode = true;
            if self.hard_red_episodes > 0
                && self.hard_red_last_episode_ms > 0
                && now_t.saturating_sub(self.hard_red_last_episode_ms) <= HARD_RED_REPEAT_WINDOW_MS
            {
                self.hard_red_episodes = self.hard_red_episodes.saturating_add(1);
            } else {
                self.hard_red_episodes = 1;
            }
            if self.hard_red_episodes >= HARD_RED_LOCK_EPISODES {
                self.soft_cap_locked = true;
            }
        }
        if now_t > 0 {
            self.hard_red_last_episode_ms = now_t;
        }
        self.latch_overvolt_soft_cap(cut_target, permanent_cv);
        !was_locked && self.soft_cap_locked
    }

    /// Gently release an unlocked soft ratchet once voltage has safely recovered below `eff.warn`
    /// with consecutive fresh frames (never permanently locks power on a single transient spike,
    /// while locked repeat-`HARD_RED` caps hold steady until unplug or protocol switch).
    #[allow(clippy::too_many_arguments)]
    fn update_soft_cap(
        &mut self,
        eff: &EffThresholds,
        gauge: &GaugeTracker,
        vbat_mv: i64,
        discharging: bool,
        v_high_ok: bool,
        cv_only: bool,
        permanent_cv: bool,
        cap_current: i64,
    ) {
        let Some(cur_sc) = self.soft_cap_ma else {
            return;
        };
        if self.soft_cap_locked {
            self.soft_cap_stable_hits = 0;
            return;
        }
        if permanent_cv {
            self.soft_cap_ma = None;
            self.soft_cap_stable_hits = 0;
            return;
        }
        if cv_only {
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

    /// Stage A stateful candidate generator (`PpsHold > PidStep`) with Scheme C+ context.
    /// Updates PID integral, IR-drop collapse latch, online high-R latch, slope brake, CV deadband,
    /// bounded PPS holds, and soft ratchet, returning a `StageACandidate` for Stage B arbitration.
    #[allow(clippy::too_many_arguments)]
    pub fn generate_stage_a_candidate_with_ctx(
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
        ctx: PidStepContext,
    ) -> StageACandidate {
        let dt_ms = dt_ms.max(1);
        let error = eff.setpoint - vbat_mv;

        self.observe_dynamics(eff, gauge, cell_series, vbat_mv, v_high_ok, ctx.led_on);

        // Update tiered soft ratchet recovery when below eff.warn with fresh frames.
        let permanent_cv = cv_only && soc >= cfg.soc_cv_only;
        self.update_soft_cap(
            eff,
            gauge,
            vbat_mv,
            discharging,
            v_high_ok,
            cv_only,
            permanent_cv,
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

        // Lookahead slope brake: if a fresh >=30mV spike projects into `eff.warn` on the next frame,
        // pause aggressive coarse stepping and re-enable full negative KD braking.
        let slope_brake = gauge.fresh
            && gauge.dv_mv >= SLOPE_BRAKE_DV_MV
            && vbat_mv + gauge.dv_mv >= eff.warn;

        // Below WARN_ZONE (including one-step upward extrapolation), ignore negative KD
        // braking caused by normal battery IR voltage rise during initial ramp.
        // Keep full KD braking active during IR-drop recovery, cool battery, high-R cell, or slope brake.
        let suppress_neg_deriv = !self.ir_drop_hold
            && !ctx.cool_mode
            && !self.high_r_mode
            && !slope_brake
            && vbat_mv < eff.warn
            && vbat_mv + gauge.dv_mv.max(0) < eff.warn;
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
        let raw_pps_hold = adjust > 0
            && pps_env > 0
            && target_current <= pps_env + pps_hyst
            && (((pps_low_v_fast || pps_mid_v_hold) && target_current >= pps_hold_floor)
                || (pps_hyst > 0 && target_current >= pps_env));

        if cv_only && target_current < 300 && vbat_mv < eff.setpoint && adjust == 0 {
            self.pps_hold_elapsed_ms = 0;
            self.pps_ramp_hold_ms = 0;
            return StageACandidate {
                kind: CandidateKind::PidStep,
                target: BusMa(300),
                adjust,
                wants_write: true,
                force_write: false,
            };
        }

        // Bounded envelope-band PpsHold (Zone 2 / cool_mode / high_r_mode):
        // releases after `PPS_HOLD_MAX_MS` so heavy load shunt can never stall PPS_CURR indefinitely.
        if raw_pps_hold {
            self.pps_ramp_hold_ms = 0;
            if self.pps_hold_elapsed_ms < PPS_HOLD_MAX_MS {
                self.pps_hold_elapsed_ms = self.pps_hold_elapsed_ms.saturating_add(dt_ms as u64);
                return StageACandidate {
                    kind: CandidateKind::PpsHold,
                    target: BusMa(target_current.max(0)),
                    adjust,
                    wants_write: true,
                    force_write: last_written_ma < 0,
                };
            }
            self.pps_hold_elapsed_ms = 0;
        } else {
            self.pps_hold_elapsed_ms = 0;
        }

        // Zone-1 open-CC time-bounded ramp settle hold (`pps_env == 0`):
        // after each PPS raise write, keep PPS_CURR quiet for `PPS_RAMP_SETTLE_MS` (2s) so the
        // kernel's `now_curr == target_curr` +40mV/500ms VBUS stepper completes cleanly regardless
        // of how much current is shunted by the screen/system load.
        let pps_zone1_settle_eligible = chgtype == 8
            && pps_env == 0
            && !discharging
            && !cv_only
            && !gauge.slow_mode
            && !self.ir_drop_hold
            && vbat_mv < eff.warn
            && adjust > 0
            && last_written_ma >= 0
            && target_current == last_written_ma;
        if pps_zone1_settle_eligible && self.pps_ramp_hold_ms > 0 {
            let next_hold = self.pps_ramp_hold_ms.saturating_add(dt_ms as u64);
            if next_hold < PPS_RAMP_SETTLE_MS {
                self.pps_ramp_hold_ms = next_hold;
                return StageACandidate {
                    kind: CandidateKind::PpsHold,
                    target: BusMa(target_current.max(0)),
                    adjust,
                    wants_write: true,
                    force_write: false,
                };
            }
            self.pps_ramp_hold_ms = 0;
        } else if adjust <= 0 || chgtype != 8 || vbat_mv >= eff.warn || pps_env > 0 {
            self.pps_ramp_hold_ms = 0;
        }

        if adjust != 0 {
            let mut coarse_ok = false;
            let mut coarse_step = cfg.ramp_coarse_ma;
            if adjust > 0
                && coarse_step > 0
                && !self.ir_drop_hold
                && !slope_brake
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
                if coarse_ok && (ctx.cool_mode || self.high_r_mode) {
                    coarse_step = coarse_step.min(HIGH_R_COARSE_CAP_MA);
                }
                if coarse_ok && soc >= cfg.soc_cv_only {
                    coarse_step = coarse_step.min(HIGH_SOC_GENTLE_COARSE_CAP_MA);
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
            if chgtype == 8
                && pps_env == 0
                && adjust > 0
                && next_curr > target_current
                && (cap_current <= 0 || target_current < cap_current)
                && !discharging
                && !cv_only
                && !gauge.slow_mode
                && !self.ir_drop_hold
                && vbat_mv < eff.warn
            {
                self.pps_ramp_hold_ms = 1;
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

    /// Execute Stage A candidate generation + Stage B Min-Vote arbitration with Scheme C+ context.
    #[allow(clippy::too_many_arguments)]
    pub fn step_with_ctx(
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
        ctx: PidStepContext,
    ) -> PidOutput {
        let cand = self.generate_stage_a_candidate_with_ctx(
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
            ctx,
        );
        let votes = StageBVotes {
            cap: Some(BusMa(cap_current)),
            thermal: Some(BusMa(ceiling)),
            pps_env: if pps_env > 0 {
                Some(BusMa(pps_env))
            } else {
                None
            },
            // Active OEM hardware/connector safety voter promoted from shadow soak.
            kernel_safety: ctx.kernel_safety,
        };
        let dec = TwoStageArbiter::arbitrate(cand, votes, BusMa(last_written_ma));
        PidOutput {
            adjust: dec.adjust,
            should_write: dec.should_write,
            target_current: dec.target.0,
            win_voter: dec.win_voter,
        }
    }

    /// Compatibility wrapper using default `PidStepContext` (room-temp, screen-off).
    #[cfg(test)]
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
        self.step_with_ctx(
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
            ceiling,
            dt_ms,
            pps_env,
            target_current,
            last_written_ma,
            PidStepContext::default(),
        )
    }
}

/// Scheme C+ PPS current envelope with voltage-margin layering:
/// - Zone 3 (`vbat >= eff.warn`): strict overvoltage protection (`ibat + 250 / + 100 / - 250`).
/// - Conservative sub-warn fallback (`slow_mode` / `cool_mode` / `ir_drop_hold`): gentle tracking envelope.
/// - Zone 1 (`vbat < eff.warn - margin`): open CC ramp (`0`) immune to screen-on shunt deadlock.
/// - Zone 2 (`pre_warn <= vbat < eff.warn`): non-pullback freeze under screen-on/mid-buffer load,
///   smoothly converging before `eff.warn` when screen-off or when voltage rises fast / cell is high-R.
#[allow(clippy::too_many_arguments)]
pub fn compute_pps_envelope_with_ctx(
    eff: &EffThresholds,
    gauge: &GaugeTracker,
    chgtype: i64,
    vbat_mv: i64,
    ibat_ibus_ma: i64,
    soc: i64,
    discharging: bool,
    v_high_ok: bool,
    ctx: PpsEnvContext,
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

    let min_floor = if vbat_mv >= eff.setpoint - 250 || soc >= 75 {
        1200
    } else {
        1500
    };

    if gauge.slow_mode {
        return (ibat_ibus_ma + 300).max(min_floor);
    }
    if ctx.cool_mode {
        return (ibat_ibus_ma + 500).max(min_floor);
    }

    let base_env = (ibat_ibus_ma + 500).max(min_floor);
    let rising_fast = gauge.fresh
        && (gauge.dv_mv >= 25 || (gauge.dv_mv >= 15 && vbat_mv + gauge.dv_mv >= eff.warn));
    if ctx.ir_drop_hold {
        // Decoupled from `cool_mode`: screen-off or fast rebound keeps tight `base_env`,
        // while screen-on heavy load freezes at `target_current` (never slashing down to 1200 mA).
        if !ctx.led_on || rising_fast {
            return base_env;
        }
        return ctx.target_current.max(base_env);
    }

    let pre_warn_margin = if ctx.high_r_mode {
        PPS_PRE_WARN_HIGH_R_MARGIN_MV
    } else {
        PPS_PRE_WARN_MARGIN_MV
    };
    let pre_warn = eff.warn - pre_warn_margin;
    if vbat_mv < pre_warn {
        return 0;
    }

    if ctx.high_r_mode || rising_fast {
        return base_env;
    }

    let tight_zone = !ctx.led_on && vbat_mv >= eff.warn - PPS_PRE_WARN_TIGHT_MARGIN_MV;
    if !tight_zone && ctx.target_current > base_env {
        return ctx.target_current;
    }
    base_env
}

/// Compatibility wrapper using default `PpsEnvContext`.
#[cfg(test)]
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
    compute_pps_envelope_with_ctx(
        eff,
        gauge,
        chgtype,
        vbat_mv,
        ibat_ibus_ma,
        soc,
        discharging,
        v_high_ok,
        PpsEnvContext::default(),
    )
}
