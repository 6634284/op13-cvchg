// SPDX-License-Identifier: GPL-2.0-only
// Critically damped Velocity-PI thermal closed-loop outer controller.

use std::collections::VecDeque;

use crate::units::{BusMa, Temp01C};

/// Relative anti-windup margin: `(cap * 12 / 100).clamp(300, 600)`.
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

/// Strongly typed single-tick input to `ThermalState::step`.
#[derive(Clone, Copy, Debug)]
pub struct ThermalInput {
    pub temp: Temp01C,
    pub cap: BusMa,
    pub floor: BusMa,
    pub target: Temp01C,
    pub now_ms: u64,
    pub cv_only: bool,
    pub discharging: bool,
    pub v_high_ok: bool,
    pub ibat_ibus: BusMa,
    pub bypass_anti_windup: bool,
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
        *self = Self::default();
    }

    pub fn step(&mut self, inp: ThermalInput) -> BusMa {
        let t = inp.temp.0;
        let cap = inp.cap.0;
        let floor = inp.floor.0;
        let target = inp.target.0;
        let now_t = inp.now_ms;

        if cap <= 0 {
            self.ceil = 0;
            self.pred = t;
            return BusMa(0);
        }
        if cap < floor {
            self.ceil = cap;
            self.pred = t;
            return BusMa(cap);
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
        let slope60 = if span_ms >= 15_000 {
            let denom = span_ms.max(20_000) as i64;
            ((t - ref_t) * 60_000 / denom).clamp(-30, 40)
        } else {
            0
        };

        self.pred = t + (slope60 * 25 / 60).clamp(0, 8);

        let dt_ms = now_t.saturating_sub(self.last_ms).min(5000) as i64;
        self.last_ms = now_t;

        const UP_MAX_S: i64 = 22;
        const DN_MAX_S: i64 = 120;
        let anti_windup_margin = thermal_anti_windup_margin(inp.cap);

        if dt_ms > 0 {
            let err = t - target;
            let rate_ma_s = if err >= -8 || self.ith_cur < cap {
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
                let scale10 = (self.ith_cur * 10 / 5000).clamp(5, 18);
                let mut raw_rate = -(slope_term + 2 * eff_err) * scale10 / 10;

                if raw_rate > 0
                    && (err > -3
                        || span_ms < 15_000
                        || slope60 > 0
                        || inp.cv_only
                        || inp.discharging
                        || !inp.v_high_ok
                        || (!inp.bypass_anti_windup
                            && inp.ibat_ibus.0 < self.ith_cur - anti_windup_margin))
                {
                    raw_rate = 0;
                }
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
        BusMa(self.ceil)
    }
}
