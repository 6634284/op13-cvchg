// SPDX-License-Identifier: GPL-2.0-only
// Power-to-current cap calculation for UFCS(15) and PPS(8) on OnePlus 13 (PJZ110).
// Architecture inspired by mingzun09/op13-cvchg (GPL-2.0-only).

use crate::sys::{read_adapter_imax, SysEnv, UFCS_CAP_MAX};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ProtoCap {
    pub max_cap_ma: i64,
    pub power_mw: i64,
    pub cap_ma: i64,
}

/// Strictly monotonic 11V-bus current lookup table from adapter power (mW).
pub fn cap_from_power(mw: i64) -> i64 {
    if mw <= 0 {
        return 0;
    }
    let w = (mw + 500) / 1000;
    match w {
        18 => 1636,
        20 => 1818,
        25 => 2272,
        30 => 2727,
        33 => 3000,
        40 => 3636,
        44 => 4000,
        45 => 4090,
        50 => 4545,
        55 => 5000,
        65 => 5909,
        67 => 6090,
        75 => 6818,
        80 => 7300,
        88 => 8000,
        100 => 9100,
        120 => 10909,
        150 => 13636,
        _ => mw / 11,
    }
}

pub fn proto_max_cap(chgtype: i64, cap_max: i64, pps_cap_max: i64) -> i64 {
    let mut m = if cap_max > 0 { cap_max } else { UFCS_CAP_MAX };
    let pps_m = if pps_cap_max > 0 { pps_cap_max } else { 5000 };
    match chgtype {
        8 => {
            m = m.min(pps_m);
        }
        15 => {
            m = m.min(UFCS_CAP_MAX);
        }
        _ => {}
    }
    m
}

/// Compute effective current cap for the active protocol with optional topology scaling.
/// Guardrail for UFCS(15): clamps by ADAPTER_IMAX_VOTER (<=100W: any positive vote;
/// above 100W: votes >9100 mA to avoid stale 100W DT caps pinning 120W/150W adapters)
/// and hard-caps at UFCS_CAP_MAX (13700 mA).
pub fn cap_for_proto_scaled(
    chgtype: i64,
    adp_mw: i64,
    cpa_mw: i64,
    cap_max: i64,
    pps_cap_max: i64,
    adapter_imax: i64,
    scale: (i64, i64),
) -> Option<ProtoCap> {
    let max_cap_ma = proto_max_cap(chgtype, cap_max, pps_cap_max);
    if adp_mw <= 0 || cpa_mw <= 0 {
        return None;
    }
    let power_mw = adp_mw.min(cpa_mw);
    let mut cap = cap_from_power(power_mw);
    let (scale_num, scale_den) = scale;
    if scale_num > 0 && scale_den > 0 && scale_num != scale_den {
        cap = cap.saturating_mul(scale_num) / scale_den;
    }
    if cap > max_cap_ma {
        cap = max_cap_ma;
    }
    if chgtype == 15 {
        if power_mw <= 100_000 {
            if adapter_imax > 0 && cap > adapter_imax {
                cap = adapter_imax;
            }
        } else if adapter_imax > 9100 && cap > adapter_imax {
            cap = adapter_imax;
        }
        if cap > UFCS_CAP_MAX {
            cap = UFCS_CAP_MAX;
        }
    }
    if cap > 0 {
        Some(ProtoCap {
            max_cap_ma,
            power_mw,
            cap_ma: cap,
        })
    } else {
        None
    }
}

pub fn cap_for_proto_with_imax(
    chgtype: i64,
    adp_mw: i64,
    cpa_mw: i64,
    cap_max: i64,
    pps_cap_max: i64,
    adapter_imax: i64,
) -> Option<ProtoCap> {
    cap_for_proto_scaled(
        chgtype,
        adp_mw,
        cpa_mw,
        cap_max,
        pps_cap_max,
        adapter_imax,
        (1, 1),
    )
}

pub fn cap_for_proto(
    env: &SysEnv,
    chgtype: i64,
    adp_mw: i64,
    cpa_mw: i64,
    cap_max: i64,
    pps_cap_max: i64,
) -> Option<ProtoCap> {
    let aimax = if chgtype == 15 {
        read_adapter_imax(env)
    } else {
        0
    };
    cap_for_proto_with_imax(chgtype, adp_mw, cpa_mw, cap_max, pps_cap_max, aimax)
}
