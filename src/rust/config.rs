// SPDX-License-Identifier: GPL-2.0-only
// Configuration parsing, strict validation, atomic synced comment-preserving updates & OnePlus 13 defaults.
// Architecture inspired by mingzun09/op13-cvchg (GPL-2.0-only).

use std::collections::HashMap;
use std::fs;
use std::path::Path;

use crate::device::{resolve_device, ResolvedDevice};
use crate::sys::{parse_u64_strict, write_atomic, DirLock, SysEnv, UFCS_CAP_MAX};

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ConfError {
    pub code: &'static str,
    pub detail: String,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Config {
    pub thermal_target: i64,
    pub derate_floor_ma: i64,
    pub shell_temp_inject: u8,
    pub shell_temp_inject_val: i64,
    pub bypass_force_buck: u8,
    pub engage_max_temp: i64,
    pub engage_resume_temp: i64,
    pub ufcs_enable: u8,
    pub vooc_enable: u8,
    pub pps_enable: u8,
    pub cap_max: i64,
    pub pps_cap_max: i64,
    pub soc_cv_only: i64,
    pub vbat_cv_only: i64,
    pub setpoint: i64,
    pub pps_setpoint: i64,
    pub volt_max: i64,
    pub warn_zone: i64,
    pub stop_zone: i64,
    pub hard_red: i64,
    pub failsafe: i64,
    pub full_hook_enable: u8,
    pub full_hook_max_temp: i64,
    pub ladder_hook_enable: u8,
    pub ladder_mv_margin: i64,
    pub failsafe_hold_ticks: i64,
    pub failsafe_recover_mv: i64,
    pub fv_target: i64,
    pub timer_reset_enable: u8,
    pub timer_reset_interval: i64,
    pub timer_reset_soc: i64,
    pub timer_reset_max: i64,
    pub timer_reset_pulse_ms: i64,
    pub timer_reset_vbat_margin: i64,
    pub max_reengage: i64,
    pub kp: i64,
    pub ki: i64,
    pub kd: i64,
    pub term_curr: i64,
    pub ramp_coarse_ma: i64,
    pub ramp_coarse_below_pct: i64,
    pub term_soc: i64,
    pub term_count: i64,
    pub gauge_rate: i64,
    pub votable_div: i64,
    /// Optional battery series override: 0 = auto (profile/sysfs), 1 = 1S, 2 = 2S.
    pub cell_series: u8,
}

impl Default for Config {
    fn default() -> Self {
        let default_div = std::env::var("VOTABLE_DIV")
            .ok()
            .and_then(|s| parse_u64_strict(&s))
            .map(|v| v as i64)
            .filter(|&v| (1..=10).contains(&v))
            .unwrap_or(1);
        Self {
            thermal_target: 450,
            derate_floor_ma: 910,
            shell_temp_inject: 0,
            shell_temp_inject_val: 360,
            bypass_force_buck: 0,
            engage_max_temp: 500,
            engage_resume_temp: 480,
            ufcs_enable: 1,
            vooc_enable: 1,
            pps_enable: 1,
            cap_max: UFCS_CAP_MAX,
            pps_cap_max: 5000,
            soc_cv_only: 85,
            vbat_cv_only: 4560,
            setpoint: 4560,
            pps_setpoint: 4550,
            volt_max: 4565,
            warn_zone: 4500,
            stop_zone: 4530,
            hard_red: 4570,
            failsafe: 4575,
            full_hook_enable: 1,
            full_hook_max_temp: 500,
            ladder_hook_enable: 1,
            ladder_mv_margin: 15,
            failsafe_hold_ticks: 3,
            failsafe_recover_mv: 4200,
            fv_target: 4560,
            timer_reset_enable: 1,
            timer_reset_interval: 180,
            timer_reset_soc: 80,
            timer_reset_max: 8,
            timer_reset_pulse_ms: 2000,
            timer_reset_vbat_margin: 50,
            max_reengage: 3,
            kp: 2,
            ki: 1,
            kd: 6,
            term_curr: 1100,
            ramp_coarse_ma: 500,
            ramp_coarse_below_pct: 100,
            term_soc: 100,
            term_count: 3,
            gauge_rate: 1000,
            votable_div: default_div,
            cell_series: 0,
        }
    }
}

impl Config {
    pub fn set_var(&mut self, key: &str, val: &str) -> Result<(), ConfError> {
        let parse_bool = |v: &str| -> Result<u8, ConfError> {
            match v {
                "0" => Ok(0),
                "1" => Ok(1),
                _ => Err(ConfError {
                    code: "invalid_value",
                    detail: key.to_string(),
                }),
            }
        };
        let parse_num = |v: &str| -> Result<i64, ConfError> {
            if v.len() > 9 {
                return Err(ConfError {
                    code: "invalid_value",
                    detail: key.to_string(),
                });
            }
            parse_u64_strict(v)
                .map(|n| n as i64)
                .ok_or_else(|| ConfError {
                    code: "invalid_value",
                    detail: key.to_string(),
                })
        };

        match key {
            "UFCS_ENABLE" => self.ufcs_enable = parse_bool(val)?,
            "VOOC_ENABLE" => self.vooc_enable = parse_bool(val)?,
            "PPS_ENABLE" => self.pps_enable = parse_bool(val)?,
            "TIMER_RESET_ENABLE" => self.timer_reset_enable = parse_bool(val)?,
            "FULL_HOOK_ENABLE" => self.full_hook_enable = parse_bool(val)?,
            "LADDER_HOOK_ENABLE" => self.ladder_hook_enable = parse_bool(val)?,
            "SHELL_TEMP_INJECT" => self.shell_temp_inject = parse_bool(val)?,
            "BYPASS_FORCE_BUCK" => self.bypass_force_buck = parse_bool(val)?,
            "THERMAL_TARGET" => self.thermal_target = parse_num(val)?,
            "DERATE_FLOOR_MA" => self.derate_floor_ma = parse_num(val)?,
            "SHELL_TEMP_INJECT_VAL" => self.shell_temp_inject_val = parse_num(val)?,
            "ENGAGE_MAX_TEMP" => self.engage_max_temp = parse_num(val)?,
            "ENGAGE_RESUME_TEMP" => self.engage_resume_temp = parse_num(val)?,
            "CAP_MAX" => self.cap_max = parse_num(val)?,
            "PPS_CAP_MAX" => self.pps_cap_max = parse_num(val)?,
            "SOC_CV_ONLY" => self.soc_cv_only = parse_num(val)?,
            "VBAT_CV_ONLY" => self.vbat_cv_only = parse_num(val)?,
            "SETPOINT" => self.setpoint = parse_num(val)?,
            "PPS_SETPOINT" => self.pps_setpoint = parse_num(val)?,
            "VOLT_MAX" => self.volt_max = parse_num(val)?,
            "WARN_ZONE" => self.warn_zone = parse_num(val)?,
            "STOP_ZONE" => self.stop_zone = parse_num(val)?,
            "HARD_RED" => self.hard_red = parse_num(val)?,
            "FAILSAFE" => self.failsafe = parse_num(val)?,
            "FAILSAFE_HOLD_TICKS" => self.failsafe_hold_ticks = parse_num(val)?,
            "FAILSAFE_RECOVER_MV" => self.failsafe_recover_mv = parse_num(val)?,
            "FV_TARGET" => self.fv_target = parse_num(val)?,
            "FULL_HOOK_MAX_TEMP" => self.full_hook_max_temp = parse_num(val)?,
            "LADDER_MV_MARGIN" => self.ladder_mv_margin = parse_num(val)?,
            "TIMER_RESET_INTERVAL" => self.timer_reset_interval = parse_num(val)?,
            "TIMER_RESET_SOC" => self.timer_reset_soc = parse_num(val)?,
            "TIMER_RESET_MAX" => self.timer_reset_max = parse_num(val)?,
            "TIMER_RESET_PULSE_MS" => self.timer_reset_pulse_ms = parse_num(val)?,
            "TIMER_RESET_VBAT_MARGIN" => self.timer_reset_vbat_margin = parse_num(val)?,
            "MAX_REENGAGE" => self.max_reengage = parse_num(val)?,
            "KP" => self.kp = parse_num(val)?,
            "KI" => self.ki = parse_num(val)?,
            "KD" => self.kd = parse_num(val)?,
            "TERM_CURR" => self.term_curr = parse_num(val)?,
            "TERM_SOC" => self.term_soc = parse_num(val)?,
            "RAMP_COARSE_MA" => self.ramp_coarse_ma = parse_num(val)?,
            "RAMP_COARSE_BELOW_PCT" => self.ramp_coarse_below_pct = parse_num(val)?,
            "TERM_COUNT" => self.term_count = parse_num(val)?,
            "GAUGE_RATE" => self.gauge_rate = parse_num(val)?,
            "VOTABLE_DIV" => self.votable_div = parse_num(val)?,
            "CELL_SERIES" => {
                let n = parse_num(val)?;
                if !(0..=2).contains(&n) {
                    return Err(ConfError {
                        code: "invalid_value",
                        detail: key.to_string(),
                    });
                }
                self.cell_series = n as u8;
            }
            _ => {
                return Err(ConfError {
                    code: "unknown_key",
                    detail: key.to_string(),
                });
            }
        }
        Ok(())
    }

    pub fn parse_file(path: &Path) -> Self {
        let mut cfg = Self::default();
        if let Ok(content) = fs::read_to_string(path) {
            for raw in content.lines() {
                let line = raw.split('#').next().unwrap_or("").trim();
                if line.is_empty() {
                    continue;
                }
                if let Some(eq) = line.find('=') {
                    let k = line[..eq].trim();
                    let v = line[eq + 1..].trim();
                    if !k.is_empty() {
                        let _ = cfg.set_var(k, v);
                    }
                }
            }
        }
        cfg.sanitize();
        cfg
    }

    /// Fallback clamping for hand-edited cvchg.conf (aligned with OnePlus 13 PJZ110 baseline).
    pub fn sanitize(&mut self) {
        if !(300..=500).contains(&self.thermal_target) {
            self.thermal_target = 450;
        }
        if !(300..=2000).contains(&self.derate_floor_ma) {
            self.derate_floor_ma = 910;
        }
        if self.shell_temp_inject > 1 {
            self.shell_temp_inject = 0;
        }
        if !(350..=450).contains(&self.shell_temp_inject_val) {
            self.shell_temp_inject_val = 360;
        }
        if self.bypass_force_buck > 1 {
            self.bypass_force_buck = 0;
        }
        if self.engage_max_temp > 500 || self.engage_max_temp < 350 {
            self.engage_max_temp = 500;
        }
        if self.engage_resume_temp < 300 || self.engage_resume_temp >= self.engage_max_temp {
            self.engage_resume_temp = self.engage_max_temp - 20;
        }
        if !(500..=UFCS_CAP_MAX).contains(&self.cap_max) {
            self.cap_max = UFCS_CAP_MAX;
        }
        if !(500..=5000).contains(&self.pps_cap_max) {
            self.pps_cap_max = 5000;
        }
        if self.soc_cv_only > 100 {
            self.soc_cv_only = 85;
        }
        if !(4000..=4600).contains(&self.vbat_cv_only) {
            self.vbat_cv_only = 4560;
        }
        if !(4300..=4585).contains(&self.setpoint) {
            self.setpoint = 4560;
        }
        if !(4200..=4590).contains(&self.pps_setpoint) {
            self.pps_setpoint = 4550;
        }
        if self.volt_max < self.setpoint || self.volt_max > 4600 {
            self.volt_max = (self.setpoint + 5).min(4600);
        }
        if self.stop_zone < 4201 || self.stop_zone >= self.setpoint {
            self.stop_zone = self.setpoint - 30;
        }
        if self.warn_zone < 4200 || self.warn_zone >= self.stop_zone {
            self.warn_zone = (self.stop_zone - 30).max(4200);
        }
        if self.failsafe_recover_mv < 3800 || self.failsafe_recover_mv > self.warn_zone {
            self.failsafe_recover_mv = 4200;
        }
        if self.hard_red <= self.setpoint || self.hard_red > 4595 {
            self.hard_red = self.setpoint + 10;
        }
        if self.failsafe <= self.hard_red || self.failsafe > 4600 {
            self.failsafe = self.hard_red + 5;
        }
        if !(1..=10).contains(&self.failsafe_hold_ticks) {
            self.failsafe_hold_ticks = 3;
        }
        if !(4000..=4600).contains(&self.fv_target) {
            self.fv_target = self.setpoint;
        }
        if !(0..=40).contains(&self.ladder_mv_margin) {
            self.ladder_mv_margin = 15;
        }
        if !(300..=500).contains(&self.full_hook_max_temp) {
            self.full_hook_max_temp = 500;
        }
        if !(0..=2000).contains(&self.ramp_coarse_ma) {
            self.ramp_coarse_ma = 500;
        }
        if !(0..=100).contains(&self.ramp_coarse_below_pct) {
            self.ramp_coarse_below_pct = 100;
        }
        if self.fv_target < self.setpoint {
            self.fv_target = self.setpoint;
        }
        // Without ladder_hook, third-party PPS DT last level on OnePlus 13 is 4500mV -> safe clamp 4480mV.
        if self.ladder_hook_enable != 1 && self.pps_setpoint > 4490 {
            self.pps_setpoint = 4480;
        }
        if !(30..=3600).contains(&self.timer_reset_interval) {
            self.timer_reset_interval = 180;
        }
        if !(1..=100).contains(&self.timer_reset_soc) {
            self.timer_reset_soc = 80;
        }
        if !(0..=20).contains(&self.timer_reset_max) {
            self.timer_reset_max = 8;
        }
        if !(1000..=5000).contains(&self.timer_reset_pulse_ms) {
            self.timer_reset_pulse_ms = 2000;
        }
        if !(0..=200).contains(&self.timer_reset_vbat_margin) {
            self.timer_reset_vbat_margin = 50;
        }
        if self.max_reengage > 10 {
            self.max_reengage = 3;
        }
        if self.kp > 100 {
            self.kp = 2;
        }
        if self.ki > 100 {
            self.ki = 1;
        }
        if self.kd > 100 {
            self.kd = 6;
        }
        if !(100..=3000).contains(&self.term_curr) {
            self.term_curr = 1100;
        }
        if !(90..=100).contains(&self.term_soc) {
            self.term_soc = 100;
        }
        if !(1..=10).contains(&self.term_count) {
            self.term_count = 3;
        }
        if !(100..=1000).contains(&self.gauge_rate) {
            self.gauge_rate = 1000;
        }
        if !(1..=10).contains(&self.votable_div) {
            self.votable_div = 1;
        }
        if self.cell_series > 2 {
            self.cell_series = 0;
        }
    }

    /// Fail-closed guard: prevents disabling all 3 fast-charge protocols simultaneously.
    /// Returns true if safe as-is, false if forced PPS_ENABLE=1.
    pub fn enforce_protocol_safety(&mut self) -> bool {
        if self.ufcs_enable == 0 && self.vooc_enable == 0 && self.pps_enable == 0 {
            self.pps_enable = 1;
            return false;
        }
        true
    }

    /// Strict validation without mutating (used by WebUI set_conf).
    pub fn validate(&self) -> Result<(), ConfError> {
        let err = |code: &'static str, detail: &str| {
            Err(ConfError {
                code,
                detail: detail.to_string(),
            })
        };
        if self.ufcs_enable > 1 {
            return err("invalid_value", "UFCS_ENABLE");
        }
        if self.vooc_enable > 1 {
            return err("invalid_value", "VOOC_ENABLE");
        }
        if self.pps_enable > 1 {
            return err("invalid_value", "PPS_ENABLE");
        }
        if self.ufcs_enable == 0 && self.vooc_enable == 0 && self.pps_enable == 0 {
            return err(
                "all_protocols_disabled",
                "UFCS_ENABLE,VOOC_ENABLE,PPS_ENABLE",
            );
        }
        if self.timer_reset_enable > 1 {
            return err("invalid_value", "TIMER_RESET_ENABLE");
        }
        if self.full_hook_enable > 1 {
            return err("invalid_value", "FULL_HOOK_ENABLE");
        }
        if self.ladder_hook_enable > 1 {
            return err("invalid_value", "LADDER_HOOK_ENABLE");
        }
        if self.shell_temp_inject > 1 {
            return err("invalid_value", "SHELL_TEMP_INJECT");
        }
        if self.bypass_force_buck > 1 {
            return err("invalid_value", "BYPASS_FORCE_BUCK");
        }
        if !(300..=500).contains(&self.thermal_target) {
            return err("invalid_value", "THERMAL_TARGET");
        }
        if !(300..=2000).contains(&self.derate_floor_ma) {
            return err("invalid_value", "DERATE_FLOOR_MA");
        }
        if !(350..=450).contains(&self.shell_temp_inject_val) {
            return err("invalid_value", "SHELL_TEMP_INJECT_VAL");
        }
        if !(350..=500).contains(&self.engage_max_temp)
            || self.engage_resume_temp < 300
            || self.engage_resume_temp >= self.engage_max_temp
        {
            return err("invalid_temp_bounds", "ENGAGE_TEMP");
        }
        if !(300..=500).contains(&self.full_hook_max_temp) {
            return err("invalid_value", "FULL_HOOK_MAX_TEMP");
        }
        if !(500..=UFCS_CAP_MAX).contains(&self.cap_max) {
            return err("invalid_value", "CAP_MAX");
        }
        if !(500..=5000).contains(&self.pps_cap_max) {
            return err("invalid_value", "PPS_CAP_MAX");
        }
        if self.soc_cv_only > 100 || !(4000..=4600).contains(&self.vbat_cv_only) {
            return err("invalid_value", "CV_ONLY");
        }
        if !(4300..=4585).contains(&self.setpoint) {
            return err("invalid_value", "SETPOINT");
        }
        if !(4200..=4590).contains(&self.pps_setpoint) {
            return err("invalid_value", "PPS_SETPOINT");
        }
        if self.ladder_hook_enable != 1 && self.pps_setpoint > 4490 {
            return err("pps_sp_needs_ladder", "PPS_SETPOINT");
        }
        if self.volt_max < self.setpoint || self.volt_max > 4600 {
            return err("invalid_value", "VOLT_MAX");
        }
        if self.stop_zone < 4201 || self.stop_zone >= self.setpoint {
            return err("invalid_value", "STOP_ZONE");
        }
        if self.warn_zone < 4200 || self.warn_zone >= self.stop_zone {
            return err("invalid_value", "WARN_ZONE");
        }
        if self.hard_red <= self.setpoint || self.hard_red > 4595 {
            return err("invalid_value", "HARD_RED");
        }
        if self.failsafe <= self.hard_red || self.failsafe > 4600 {
            return err("invalid_value", "FAILSAFE");
        }
        if !(1..=10).contains(&self.failsafe_hold_ticks) {
            return err("invalid_value", "FAILSAFE_HOLD_TICKS");
        }
        if self.failsafe_recover_mv < 3800 || self.failsafe_recover_mv > self.warn_zone {
            return err("invalid_value", "FAILSAFE_RECOVER_MV");
        }
        if !(0..=40).contains(&self.ladder_mv_margin) {
            return err("invalid_value", "LADDER_MV_MARGIN");
        }
        if !(4000..=4600).contains(&self.fv_target) {
            return err("invalid_value", "FV_TARGET");
        }
        if self.fv_target < self.setpoint {
            return err("fv_lt_setpoint", "FV_TARGET");
        }
        if !(30..=3600).contains(&self.timer_reset_interval)
            || !(1..=100).contains(&self.timer_reset_soc)
            || !(0..=20).contains(&self.timer_reset_max)
            || !(1000..=5000).contains(&self.timer_reset_pulse_ms)
            || !(0..=200).contains(&self.timer_reset_vbat_margin)
        {
            return err("invalid_value", "TIMER_RESET");
        }
        if self.max_reengage > 10 {
            return err("invalid_value", "MAX_REENGAGE");
        }
        if self.kp > 100 || self.ki > 100 || self.kd > 100 {
            return err("invalid_value", "PID");
        }
        if !(100..=3000).contains(&self.term_curr)
            || !(90..=100).contains(&self.term_soc)
            || !(1..=10).contains(&self.term_count)
        {
            return err("invalid_value", "TERM");
        }
        if !(0..=2000).contains(&self.ramp_coarse_ma) {
            return err("invalid_value", "RAMP_COARSE_MA");
        }
        if !(0..=100).contains(&self.ramp_coarse_below_pct) {
            return err("invalid_value", "RAMP_COARSE_BELOW_PCT");
        }
        if !(100..=1000).contains(&self.gauge_rate) || !(1..=10).contains(&self.votable_div) {
            return err("invalid_value", "LOWLEVEL");
        }
        if self.cell_series > 2 {
            return err("invalid_value", "CELL_SERIES");
        }
        Ok(())
    }

    pub fn emit_cfg_kv(&self) -> String {
        let mut s = String::with_capacity(1024);
        let pairs: [(&str, i64); 46] = [
            ("CFG_THERMAL_TARGET", self.thermal_target),
            ("CFG_DERATE_FLOOR_MA", self.derate_floor_ma),
            ("CFG_SHELL_TEMP_INJECT", self.shell_temp_inject as i64),
            ("CFG_SHELL_TEMP_INJECT_VAL", self.shell_temp_inject_val),
            ("CFG_BYPASS_FORCE_BUCK", self.bypass_force_buck as i64),
            ("CFG_ENGAGE_MAX_TEMP", self.engage_max_temp),
            ("CFG_ENGAGE_RESUME_TEMP", self.engage_resume_temp),
            ("CFG_UFCS_ENABLE", self.ufcs_enable as i64),
            ("CFG_VOOC_ENABLE", self.vooc_enable as i64),
            ("CFG_PPS_ENABLE", self.pps_enable as i64),
            ("CFG_FULL_HOOK_ENABLE", self.full_hook_enable as i64),
            ("CFG_LADDER_HOOK_ENABLE", self.ladder_hook_enable as i64),
            ("CFG_CAP_MAX", self.cap_max),
            ("CFG_PPS_CAP_MAX", self.pps_cap_max),
            ("CFG_SOC_CV_ONLY", self.soc_cv_only),
            ("CFG_VBAT_CV_ONLY", self.vbat_cv_only),
            ("CFG_SETPOINT", self.setpoint),
            ("CFG_PPS_SETPOINT", self.pps_setpoint),
            ("CFG_VOLT_MAX", self.volt_max),
            ("CFG_WARN_ZONE", self.warn_zone),
            ("CFG_STOP_ZONE", self.stop_zone),
            ("CFG_HARD_RED", self.hard_red),
            ("CFG_FAILSAFE", self.failsafe),
            ("CFG_FAILSAFE_HOLD_TICKS", self.failsafe_hold_ticks),
            ("CFG_FAILSAFE_RECOVER_MV", self.failsafe_recover_mv),
            ("CFG_FV_TARGET", self.fv_target),
            ("CFG_TIMER_RESET_ENABLE", self.timer_reset_enable as i64),
            ("CFG_TIMER_RESET_INTERVAL", self.timer_reset_interval),
            ("CFG_TIMER_RESET_SOC", self.timer_reset_soc),
            ("CFG_TIMER_RESET_MAX", self.timer_reset_max),
            ("CFG_TIMER_RESET_PULSE_MS", self.timer_reset_pulse_ms),
            ("CFG_TIMER_RESET_VBAT_MARGIN", self.timer_reset_vbat_margin),
            ("CFG_MAX_REENGAGE", self.max_reengage),
            ("CFG_KP", self.kp),
            ("CFG_KI", self.ki),
            ("CFG_KD", self.kd),
            ("CFG_TERM_CURR", self.term_curr),
            ("CFG_TERM_SOC", self.term_soc),
            ("CFG_TERM_COUNT", self.term_count),
            ("CFG_FULL_HOOK_MAX_TEMP", self.full_hook_max_temp),
            ("CFG_LADDER_MV_MARGIN", self.ladder_mv_margin),
            ("CFG_RAMP_COARSE_MA", self.ramp_coarse_ma),
            ("CFG_RAMP_COARSE_BELOW_PCT", self.ramp_coarse_below_pct),
            ("CFG_GAUGE_RATE", self.gauge_rate),
            ("CFG_VOTABLE_DIV", self.votable_div),
            ("CFG_CELL_SERIES", self.cell_series as i64),
        ];
        for (k, v) in pairs {
            s.push_str(k);
            s.push('=');
            s.push_str(&v.to_string());
            s.push('\n');
        }
        s
    }
}

fn is_upper_ident(s: &str) -> bool {
    let mut chars = s.chars();
    match chars.next() {
        Some(c) if c.is_ascii_uppercase() => {}
        _ => return false,
    }
    chars.all(|c| c.is_ascii_uppercase() || c.is_ascii_digit() || c == '_')
}

/// Atomic synced comment-preserving in-place updater for cvchg.conf.
/// Caller holds or acquires conf_lock; if `already_locked` is false, acquires lock internally.
pub fn conf_update_keys(env: &SysEnv, pairs: &[String], already_locked: bool) -> bool {
    if pairs.is_empty() {
        return true;
    }
    let _lock = if already_locked {
        None
    } else {
        match DirLock::acquire(env.conf_lock_dir(), 40) {
            Some(l) => Some(l),
            None => return false,
        }
    };

    let mut order: Vec<String> = Vec::new();
    let mut upd: HashMap<String, String> = HashMap::new();
    let mut cmt: HashMap<String, String> = HashMap::new();

    for arg in pairs {
        if let Some(spec) = arg.strip_prefix('!') {
            if let Some(eq) = spec.find('=') {
                let k = spec[..eq].to_string();
                let v = spec[eq + 1..].to_string();
                upd.remove(&k);
                cmt.insert(k, v);
            }
        } else if let Some(eq) = arg.find('=') {
            let k = arg[..eq].to_string();
            let v = arg[eq + 1..].to_string();
            if !upd.contains_key(&k) {
                order.push(k.clone());
            }
            cmt.remove(&k);
            upd.insert(k, v);
        }
    }

    let existing = fs::read_to_string(&env.conf_path).unwrap_or_default();
    let lines: Vec<String> = existing
        .lines()
        .map(|l| l.strip_suffix('\r').unwrap_or(l).to_string())
        .collect();

    let mut line_key: Vec<Option<String>> = vec![None; lines.len()];
    let mut line_act: Vec<bool> = vec![false; lines.len()];
    let mut act_idx: HashMap<String, usize> = HashMap::new();
    let mut cmt_idx: HashMap<String, usize> = HashMap::new();

    for (i, raw) in lines.iter().enumerate() {
        let s = raw.trim_start();
        if let Some(after_hash) = s.strip_prefix('#') {
            let rest = after_hash.trim_start();
            if let Some(eq) = rest.find('=') {
                let k = rest[..eq].trim();
                if is_upper_ident(k) {
                    line_key[i] = Some(k.to_string());
                    line_act[i] = false;
                    cmt_idx.entry(k.to_string()).or_insert(i);
                }
            }
        } else if let Some(eq) = s.find('=') {
            let k = s[..eq].trim();
            if is_upper_ident(k) {
                line_key[i] = Some(k.to_string());
                line_act[i] = true;
                act_idx.insert(k.to_string(), i);
            }
        }
    }

    let mut target: HashMap<String, usize> = HashMap::new();
    for k in upd.keys().chain(cmt.keys()) {
        if let Some(&idx) = act_idx.get(k) {
            target.insert(k.clone(), idx);
        } else if let Some(&idx) = cmt_idx.get(k) {
            target.insert(k.clone(), idx);
        }
    }

    let mut out = String::with_capacity(existing.len() + 256);
    let mut emitted: HashMap<String, bool> = HashMap::new();
    for (i, raw) in lines.iter().enumerate() {
        if let Some(ref k) = line_key[i] {
            if let Some(val) = upd.get(k) {
                if target.get(k).copied() == Some(i) {
                    out.push_str(k);
                    out.push('=');
                    out.push_str(val);
                    out.push('\n');
                    emitted.insert(k.clone(), true);
                } else if line_act[i] {
                    out.push_str("# ");
                    out.push_str(raw);
                    out.push('\n');
                } else {
                    out.push_str(raw);
                    out.push('\n');
                }
                continue;
            }
            if let Some(val) = cmt.get(k) {
                if target.get(k).copied() == Some(i) || line_act[i] {
                    out.push_str("# ");
                    out.push_str(k);
                    out.push('=');
                    out.push_str(val);
                    out.push('\n');
                } else {
                    out.push_str(raw);
                    out.push('\n');
                }
                continue;
            }
        }
        out.push_str(raw);
        out.push('\n');
    }

    for k in &order {
        if let Some(val) = upd.get(k) {
            if !emitted.contains_key(k) {
                out.push_str(k);
                out.push('=');
                out.push_str(val);
                out.push('\n');
            }
        }
    }

    if out.is_empty() {
        return false;
    }
    write_atomic(&env.conf_path, &out, 0o644, true).is_ok()
}

pub const DEFAULT_CONF_TEXT: &str = r#"# cvchg 配置（一加 13 / PJZ110 Rust 统一恒压充电控制器）
# 说明：仅接管 UFCS(15) 与 PPS(8) 恒压/闭环温控调流；SVOOC(14) 激活时旁路交还原厂控制。
# 修改后通常 1~2s 热重载生效（通过 WebUI 保存自动同步）；
# 协议开关（UFCS_ENABLE / VOOC_ENABLE / PPS_ENABLE）切换后需物理重新拔插充电器生效，三者不可全关。

THERMAL_TARGET=450
UFCS_ENABLE=1
VOOC_ENABLE=1
PPS_ENABLE=1
SOC_CV_ONLY=85
VBAT_CV_ONLY=4560
FAILSAFE_HOLD_TICKS=3

# ---- 智能温控（闭环）：将充电中的电池温度稳定在 THERMAL_TARGET ----
# 按滑动窗口归一化温升速率计算预测温度，温和提前收放电流上限（不交出控制权）。
# THERMAL_TARGET=450   # 目标温度（0.1°C；450=45.0°C；范围 300..500）
# DERATE_FLOOR_MA=910  # 温控允许的最低电流上限（mA；范围 300..2000）

# ---- 壳温注入（可选，默认关闭；仅写 shell_back/emul_temp，高温/拔线/退出自动写 0 还原）----
# 规避高目标温下壳温高出电芯 1~2°C 撞破 50°C WARM 门槛掉 5V；下限 350 满足内核 |壳温-电芯温|<=14.9°C 校验。
# SHELL_TEMP_INJECT=0
# SHELL_TEMP_INJECT_VAL=360  # 注入壳温（0.1°C；360=36.0°C；范围 350..450）

# ---- 系统旁路供电增强（可选，默认关闭；仅影响 ColorOS 旁路充电，不影响正常快充）----
# 1=向 PLC_FORCE_BUCK 投票强制旁路走 5V Buck 0W 真断充（避免三方 UFCS/PPS 在 <=95% 电量走 CP 策略继续慢充）；
# 代价：旁路期间输入功率上限约 5V/2A(10W)，高负载游戏可能小幅掉电。
# BYPASS_FORCE_BUCK=0

# ---- 50°C 高温退回原厂（滞回窗口；单位 0.1°C）----
# ENGAGE_MAX_TEMP=500
# ENGAGE_RESUME_TEMP=480

# ---- 协议电流上限 & 重接管（CAP_MAX 全局 500..13700；PPS<=PPS_CAP_MAX）----
# UFCS 依 ADAPTER_IMAX_VOTER 与实测功率动态封顶（100W 头约 9100 mA，150W 头可达 13636 mA）。
# CAP_MAX=13700
# PPS_CAP_MAX=5000
# MAX_REENGAGE=3

# ---- 恒压目标与过压保护（单芯 mV；一加 13 为 2S 双电芯，整包功率 = 2 * 单芯）----
# SETPOINT=4560
# PPS_SETPOINT=4550      # 三方 PPS 目标（开启 LADDER_HOOK_ENABLE=1 时可达 4560，默认 4550 留足过压裕量；关闭时须 <=4490）
# VOLT_MAX=4565
# WARN_ZONE=4500
# STOP_ZONE=4530
# HARD_RED=4570
# FAILSAFE=4575
# FAILSAFE_RECOVER_MV=4200
# FV_TARGET=4560         # FV_MAX 写入值（必须 >= SETPOINT）

# ---- 内核钩子（需加载 cvchg.ko；仅 ENGAGE 接管期、非高温、非 failsafe 时由控制器热同步置 1）----
# FULL_HOOK_ENABLE=1     # 1=接管期拦截内核 CHG_FULL_VOTER/CHG_FULL_COOL_VOTER/CHG_FULL_WARM_VOTER 满充票
# FULL_HOOK_MAX_TEMP=500 # 钩子温度安全阀（0.1°C；>=此值立即关钩子，范围 300..500）
# LADDER_HOOK_ENABLE=1   # 1=接管期改写三方 PPS/UFCS 阶梯曲线末档 target_vbat
# LADDER_MV_MARGIN=15    # 阶梯末档 = min(eff_setpoint + margin, FAILSAFE-5)（PPS 默认 4565mV / UFCS 4570mV，钳在 4400..4590）

# ---- Timer Reset 按需伪插拔（仅 UFCS 有效，禁止对 PPS 触发）----
# 触发前先撤 UFCS_CURR 并临时置 VOOC_DISABLE=1（结束后恢复），防双协议头切 SVOOC。
# TIMER_RESET_ENABLE=1
# TIMER_RESET_INTERVAL=180
# TIMER_RESET_SOC=80
# TIMER_RESET_MAX=8
# TIMER_RESET_PULSE_MS=2000
# TIMER_RESET_VBAT_MARGIN=50

# ---- 起始粗调爬升 ----
# 目标电流低于 cap 的 RAMP_COARSE_BELOW_PCT% 且端压低于预警区时走粗调爬升（远低压全速 RAMP_COARSE_MA，接近预警区自动收半步）。
# RAMP_COARSE_MA=500
# RAMP_COARSE_BELOW_PCT=100

# ---- 进阶控制参数（PID / 满充终止 / 底层频率）----
# KP=2
# KI=1
# KD=6
# TERM_CURR=1100
# TERM_SOC=100
# TERM_COUNT=3
# GAUGE_RATE=1000
# VOTABLE_DIV=1
# CELL_SERIES=0          # 0=自动探测(推荐), 1=单电芯(1S), 2=双电芯(2S)
"#;

/// Build an auto-calibrated initial configuration text for the active device.
/// Calibrated 2S devices (e.g. OnePlus 13 / OnePlus 15 / GT8) emit the exact proven 4560mV baseline;
/// 1S or unknown Oplus devices automatically derive conservative single-cell voltage guardrails
/// from their profile or runtime factory `fv_mv` so Si/C cells are never over-voltaged.
pub fn render_default_conf_for_device(dev: &ResolvedDevice) -> String {
    if let Some(p) = dev.profile {
        if p.calibrated
            && p.setpoint_mv == 4560
            && p.pps_setpoint_mv == 4550
            && p.pps_cap_max_ma == 5000
        {
            return DEFAULT_CONF_TEXT.to_string();
        }
        let sp = p.setpoint_mv.clamp(4350, 4560);
        let pps_sp = p.pps_setpoint_mv.min(sp).clamp(4300, 4550);
        let warn = (sp - 60).max(4200);
        let stop = (sp - 30).max(warn + 1);
        let vmax = p.volt_max_mv.max(sp + 5).min(4585);
        let hred = p.hard_red_mv.max(vmax + 5).min(4595);
        let fs = p.failsafe_mv.max(hred + 5).min(4600);
        let pps_cap = p.pps_cap_max_ma.clamp(500, 5000);
        return format!(
            "# cvchg 自动标定配置（{} / {}S / profile={}）\n\
             THERMAL_TARGET=450\n\
             UFCS_ENABLE=1\n\
             VOOC_ENABLE=1\n\
             PPS_ENABLE=1\n\
             PPS_CAP_MAX={pps_cap}\n\
             SOC_CV_ONLY=85\n\
             VBAT_CV_ONLY={sp}\n\
             SETPOINT={sp}\n\
             PPS_SETPOINT={pps_sp}\n\
             FV_TARGET={sp}\n\
             WARN_ZONE={warn}\n\
             STOP_ZONE={stop}\n\
             VOLT_MAX={vmax}\n\
             HARD_RED={hred}\n\
             FAILSAFE={fs}\n\
             FAILSAFE_HOLD_TICKS=3\n\
             CELL_SERIES=0\n",
            dev.model, dev.cell_series, dev.profile_label
        );
    }

    if let Some(fv) = dev.factory_fv_mv {
        let sp = fv.clamp(4350, 4560);
        if sp < 4560 {
            let pps_sp = (sp - 10).max(4300);
            let warn = (sp - 60).max(4200);
            let stop = (sp - 30).max(warn + 1);
            let vmax = (sp + 5).min(4585);
            let hred = (sp + 10).min(4595);
            let fs = (sp + 15).min(4600);
            return format!(
                "# cvchg 自动标定配置（{} / {}S / 原厂 FV={}mV）\n\
                 THERMAL_TARGET=450\n\
                 UFCS_ENABLE=1\n\
                 VOOC_ENABLE=1\n\
                 PPS_ENABLE=1\n\
                 SOC_CV_ONLY=85\n\
                 VBAT_CV_ONLY={sp}\n\
                 SETPOINT={sp}\n\
                 PPS_SETPOINT={pps_sp}\n\
                 FV_TARGET={sp}\n\
                 WARN_ZONE={warn}\n\
                 STOP_ZONE={stop}\n\
                 VOLT_MAX={vmax}\n\
                 HARD_RED={hred}\n\
                 FAILSAFE={fs}\n\
                 FAILSAFE_HOLD_TICKS=3\n\
                 CELL_SERIES=0\n",
                dev.model, dev.cell_series, fv
            );
        }
    }

    DEFAULT_CONF_TEXT.to_string()
}

pub fn conf_write_default_for_device(
    env: &SysEnv,
    dev: &ResolvedDevice,
    already_locked: bool,
) -> bool {
    let _lock = if already_locked {
        None
    } else {
        match DirLock::acquire(env.conf_lock_dir(), 40) {
            Some(l) => Some(l),
            None => return false,
        }
    };
    let content = render_default_conf_for_device(dev);
    write_atomic(&env.conf_path, &content, 0o644, true).is_ok()
}

pub fn conf_write_default(env: &SysEnv, already_locked: bool) -> bool {
    let dev = resolve_device(env, 0);
    conf_write_default_for_device(env, &dev, already_locked)
}
