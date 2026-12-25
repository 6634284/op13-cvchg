// SPDX-License-Identifier: GPL-2.0-only
// Power-to-current cap calculation for UFCS(15), PPS(8), and SVOOC(14).
// Architecture inspired by mingzun09/op13-cvchg (GPL-2.0-only).

use crate::sys::{
    read_adapter_imax, SysEnv, PPS_CAP_MAX_LIMIT, SVOOC_CAP_MAX_LIMIT, UFCS_CAP_MAX_LIMIT,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ProtoCap {
    pub max_cap_ma: i64,
    pub power_mw: i64,
    pub cap_ma: i64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ProtoCapReq {
    pub chgtype: i64,
    pub adp_mw: i64,
    pub cpa_mw: i64,
    pub ufcs_cap_max: i64,
    pub pps_cap_max: i64,
    pub svooc_cap_max: i64,
    pub adapter_imax: i64,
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

pub fn proto_max_cap_full(
    chgtype: i64,
    ufcs_cap_max: i64,
    pps_cap_max: i64,
    svooc_cap_max: i64,
) -> i64 {
    let mut m = if ufcs_cap_max > 0 {
        ufcs_cap_max
    } else {
        UFCS_CAP_MAX_LIMIT
    };
    match chgtype {
        8 => {
            let pps_m = if pps_cap_max > 0 {
                pps_cap_max
            } else {
                m.min(PPS_CAP_MAX_LIMIT)
            };
            m = pps_m.min(PPS_CAP_MAX_LIMIT);
        }
        15 => {
            m = m.min(UFCS_CAP_MAX_LIMIT);
        }
        14 => {
            let sv_m = if svooc_cap_max > 0 {
                svooc_cap_max
            } else {
                m
            };
            m = sv_m.min(SVOOC_CAP_MAX_LIMIT);
        }
        _ => {}
    }
    m
}

/// Desired kernel `svooc_init_cap_ma` (0 = disabled; 300..=12700 mA quantized to 100 mA wire steps).
/// Single source of truth shared by `service.rs`, `webui.rs`, and `control/engine.rs`.
pub const fn desired_svooc_init_cap_ma(
    svooc_cv_enable: u8,
    vooc_enable: u8,
    has_ap_voocphy: bool,
    svooc_cap_max: i64,
    policy_svooc_cap_ma: i64,
) -> i64 {
    if svooc_cv_enable == 1 && vooc_enable == 1 && has_ap_voocphy {
        let raw = if svooc_cap_max > 0 {
            svooc_cap_max
        } else {
            policy_svooc_cap_ma
        };
        let clamped = if raw > SVOOC_CAP_MAX_LIMIT {
            SVOOC_CAP_MAX_LIMIT
        } else {
            raw
        };
        if clamped >= 300 {
            (clamped / 100) * 100
        } else {
            0
        }
    } else {
        0
    }
}

/// Compute effective 11V-bus current cap for the active protocol (UFCS/PPS/SVOOC).
/// Guardrail for UFCS(15): clamps by ADAPTER_IMAX_VOTER (<=100W: any positive vote;
/// above 100W: votes >9100 mA to avoid stale 100W DT caps pinning native 120W/150W devices)
/// and hard-caps at UFCS_CAP_MAX_LIMIT (13700 mA).
/// Guardrail for PPS(8): uses `pps_cap_max` (decoupled from device profile & low-UFCS `ufcs_cap_max`),
/// hard-caps at `PPS_CAP_MAX_LIMIT` (6000 mA; falling back to `ufcs_cap_max.min(6000)` only when `pps_cap_max <= 0`).
/// Guardrail for SVOOC(14): uses `svooc_cap_max` (decoupled from low-UFCS `ufcs_cap_max`),
/// hard-caps at SVOOC_CAP_MAX_LIMIT (12700 mA), and quantizes to 100 mA wire steps.
pub fn cap_for_proto_req(req: ProtoCapReq) -> Option<ProtoCap> {
    cap_for_proto_req_with_cap(req, None)
}

/// Compute a protocol current cap using the measured bus voltage instead of the nominal 11V mapping.
pub fn cap_for_proto_req_with_vbus(req: ProtoCapReq, vbus_mv: i64) -> Option<ProtoCap> {
    let measured_vbus = (6_500..=10_500).contains(&vbus_mv).then_some(vbus_mv);
    cap_for_proto_req_with_cap(req, measured_vbus)
}

fn cap_for_proto_req_with_cap(req: ProtoCapReq, vbus_mv: Option<i64>) -> Option<ProtoCap> {
    let max_cap_ma = proto_max_cap_full(
        req.chgtype,
        req.ufcs_cap_max,
        req.pps_cap_max,
        req.svooc_cap_max,
    );
    if req.adp_mw <= 0 || req.cpa_mw <= 0 {
        return None;
    }
    let power_mw = req.adp_mw.min(req.cpa_mw);
    let mut cap = vbus_mv.map_or_else(
        || cap_from_power(power_mw),
        |vbus| power_mw.saturating_mul(1000) / vbus,
    );
    if cap > max_cap_ma {
        cap = max_cap_ma;
    }
    if req.chgtype == 15 {
        if power_mw <= 100_000 {
            if req.adapter_imax > 0 && cap > req.adapter_imax {
                cap = req.adapter_imax;
            }
        } else if req.adapter_imax > 9100 && cap > req.adapter_imax {
            cap = req.adapter_imax;
        }
        if cap > UFCS_CAP_MAX_LIMIT {
            cap = UFCS_CAP_MAX_LIMIT;
        }
    } else if req.chgtype == 14 {
        if cap > SVOOC_CAP_MAX_LIMIT {
            cap = SVOOC_CAP_MAX_LIMIT;
        }
        if cap >= 300 {
            cap = (cap / 100) * 100;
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

#[cfg(test)]
pub fn cap_for_proto_with_imax(
    chgtype: i64,
    adp_mw: i64,
    cpa_mw: i64,
    ufcs_cap_max: i64,
    pps_cap_max: i64,
    adapter_imax: i64,
) -> Option<ProtoCap> {
    cap_for_proto_req(ProtoCapReq {
        chgtype,
        adp_mw,
        cpa_mw,
        ufcs_cap_max,
        pps_cap_max,
        svooc_cap_max: 0,
        adapter_imax,
    })
}

pub fn cap_for_proto(
    env: &SysEnv,
    chgtype: i64,
    adp_mw: i64,
    cpa_mw: i64,
    ufcs_cap_max: i64,
    pps_cap_max: i64,
    svooc_cap_max: i64,
) -> Option<ProtoCap> {
    let adapter_imax = if chgtype == 15 {
        read_adapter_imax(env)
    } else {
        0
    };
    cap_for_proto_req(ProtoCapReq {
        chgtype,
        adp_mw,
        cpa_mw,
        ufcs_cap_max,
        pps_cap_max,
        svooc_cap_max,
        adapter_imax,
    })
}
