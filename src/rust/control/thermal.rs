// SPDX-License-Identifier: GPL-2.0-only
// Critically damped Velocity-PI thermal closed-loop outer controller.

use std::collections::VecDeque;

use crate::units::{BusMa, Temp01C};

/// Approved relative anti-windup margin: `(cap * 12 / 100).clamp(300, 600)`.
/// Keeps 600mA on 100W/55W chargers while scaling down to 360mA on 3A PPS / 33W adapters.
pub const fn thermal_anti_windup_margin(cap: BusMa) -> i64 {
    let raw = cap.0 * 12 / 100;
    if raw < 300 {
        300
    } else if raw > 600 {
        600
    } else {
        raw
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
    pub fn step_typed(
        &mut self,
        t: Temp01C,
        cap: BusMa,
        floor: BusMa,
        target: Temp01C,
        now_t: u64,
        cv_only: bool,
        discharging: bool,
        v_high_ok: bool,
        ibat_ibus: BusMa,
        bypass_anti_windup: bool,
    ) -> BusMa {
        let out = self.step_with_bypass(
            t.0,
            cap.0,
            floor.0,
            target.0,
            now_t,
            cv_only,
            discharging,
            v_high_ok,
            ibat_ibus.0,
            bypass_anti_windup,
        );
        BusMa(out)
    }

    #[cfg(test)]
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
        ibat_ibus_ma: i64,
    ) -> i64 {
        self.step_with_bypass(
            t,
            cap,
            floor,
            target,
            now_t,
            cv_only,
            discharging,
            v_high_ok,
            ibat_ibus_ma,
            false,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn step_with_bypass(
        &mut self,
        t: i64,
        cap: i64,
        floor: i64,
        target: i64,
        now_t: u64,
        cv_only: bool,
        discharging: bool,
        v_high_ok: bool,
        ibat_ibus_ma: i64,
        bypass_anti_windup: bool,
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
        let anti_windup_margin = thermal_anti_windup_margin(BusMa(cap));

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

                // Strict raise gating + relative anti-windup (bypassed when screen-on shunt
                // depresses ibat_ibus while Thermal itself is the active limiting voter).
                if raw_rate > 0
                    && (err > -3
                        || span_ms < 15_000
                        || slope60 > 0
                        || cv_only
                        || discharging
                        || !v_high_ok
                        || (!bypass_anti_windup
                            && ibat_ibus_ma < self.ith_cur - anti_windup_margin))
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
