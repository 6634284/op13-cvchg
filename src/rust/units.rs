// SPDX-License-Identifier: GPL-2.0-only
// Zero-cost strongly typed physical units to prevent 1S/2S cell vs 11V bus current mix-ups.

/// Single-cell battery voltage in millivolts (mV).
#[repr(transparent)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct CellMv(pub i64);

/// Battery cell-side current magnitude in milliamps (mA, `battery_log.ibat_ma`).
#[repr(transparent)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct CellMa(pub i64);

/// 11V charge-pump bus current in milliamps (mA, `UFCS_CURR` / `PPS_CURR` / CAP / CEILING).
#[repr(transparent)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct BusMa(pub i64);

/// Temperature in tenths of a degree Celsius (`450` = `45.0°C`).
#[repr(transparent)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct Temp01C(pub i64);

/// Battery cell series topology (`1S` = single-cell 2:1 charge pump, `2S` = dual-cell 1:1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CellSeries {
    S1 = 1,
    S2 = 2,
}

#[allow(dead_code)]
impl CellMv {
    pub const fn raw(self) -> i64 {
        self.0
    }
}

#[allow(dead_code)]
impl CellMa {
    pub const fn raw(self) -> i64 {
        self.0
    }
}

#[allow(dead_code)]
impl BusMa {
    pub const fn raw(self) -> i64 {
        self.0
    }
}

#[allow(dead_code)]
impl Temp01C {
    pub const fn raw(self) -> i64 {
        self.0
    }
}

impl CellSeries {
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            1 => Some(CellSeries::S1),
            2 => Some(CellSeries::S2),
            _ => None,
        }
    }

    pub const fn as_u8(self) -> u8 {
        self as u8
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            CellSeries::S1 => "1S",
            CellSeries::S2 => "2S",
        }
    }

    /// Convert single-tick cell-side current to 11V bus IBUS scale.
    /// Must be applied per-sample (never to cross-regime current deltas).
    #[allow(dead_code)]
    pub const fn cell_to_bus(self, cell: CellMa, high_v_cp: bool) -> BusMa {
        match (self, high_v_cp) {
            (CellSeries::S1, true) => BusMa(cell.0 / 2),
            _ => BusMa(cell.0),
        }
    }

    /// Compute total battery pack power in milliwatts (mW).
    #[allow(dead_code)]
    pub const fn pack_mw(self, vbat: CellMv, cell: CellMa) -> i64 {
        (self as i64) * vbat.0 * cell.0 / 1000
    }
}
