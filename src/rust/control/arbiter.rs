// SPDX-License-Identifier: GPL-2.0-only
// Two-stage multi-constraint Min-Vote arbiter inspired by Oplus Votable MIN aggregation.
//
// Stage A (stateful candidate generator): produces a single `StageACandidate` with priority
//   OverVoltCut (HARD_RED / EMERG) > PpsHold > PidStep
// Stage B (stateless upper-bound arbiter): applies `min(Candidate, Cap, Thermal, PpsEnv?, KernelSafety?)`
//   with deterministic tie-break attribution:
//   KernelSafety > Cap > Thermal > PpsEnv > OverVoltCut > Candidate

use crate::units::BusMa;

pub const MAX_STEP_EMERG_PCT: i64 = 8;

/// Deterministic tie-break attribution order (highest to lowest):
/// `KernelSafety > Cap > Thermal > PpsEnv > OverVoltCut > Candidate`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VoteSource {
    KernelSafety,
    Cap,
    Thermal,
    PpsEnv,
    OverVoltCut,
    Candidate,
}

impl VoteSource {
    pub const fn as_str(self) -> &'static str {
        match self {
            VoteSource::KernelSafety => "KERNEL_SAFETY",
            VoteSource::Cap => "CAP",
            VoteSource::Thermal => "THERMAL",
            VoteSource::PpsEnv => "PPS_ENV",
            VoteSource::OverVoltCut => "OVERVOLT_CUT",
            VoteSource::Candidate => "CANDIDATE",
        }
    }
}

/// Stage A candidate origin, ranked by strict priority: `OverVoltCut > PpsHold > PidStep`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CandidateKind {
    OverVoltCut,
    PpsHold,
    PidStep,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StageACandidate {
    pub kind: CandidateKind,
    pub target: BusMa,
    pub adjust: i64,
    pub wants_write: bool,
    pub force_write: bool,
}

/// Stateless upper-bound constraint votes evaluated in Stage B.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StageBVotes {
    pub cap: Option<BusMa>,
    pub thermal: Option<BusMa>,
    pub pps_env: Option<BusMa>,
    /// Reserved for active OEM hardware safety vote after Phase 3 shadow soak (`None` in shadow mode).
    pub kernel_safety: Option<BusMa>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ArbiterDecision {
    pub target: BusMa,
    pub adjust: i64,
    pub should_write: bool,
    pub win_voter: VoteSource,
}

pub struct TwoStageArbiter;

impl TwoStageArbiter {
    /// Combine a Stage A stateful candidate with Stage B stateless upper-bound votes.
    ///
    /// When `candidate.kind` is `PpsHold` or `OverVoltCut`, `votes.pps_env` is intentionally
    /// excluded so PPS hysteresis hold windows and emergency cutbacks are not pulled backward
    /// by the PPS envelope band, while `Cap`, `Thermal`, and `KernelSafety` remain strictly enforced.
    pub fn arbitrate(
        candidate: StageACandidate,
        votes: StageBVotes,
        last_written: BusMa,
    ) -> ArbiterDecision {
        let apply_pps_env = candidate.kind == CandidateKind::PidStep;
        let mut min_val = candidate.target.0.max(0);

        if let Some(v) = votes.cap {
            min_val = min_val.min(v.0.max(0));
        }
        if let Some(v) = votes.thermal {
            min_val = min_val.min(v.0.max(0));
        }
        if apply_pps_env {
            if let Some(v) = votes.pps_env {
                min_val = min_val.min(v.0.max(0));
            }
        }
        if let Some(v) = votes.kernel_safety {
            min_val = min_val.min(v.0.max(0));
        }

        // Strict tie-break attribution: KernelSafety > Cap > Thermal > PpsEnv > OverVoltCut > Candidate
        let win_voter = if votes.kernel_safety.is_some_and(|v| v.0.max(0) == min_val) {
            VoteSource::KernelSafety
        } else if votes.cap.is_some_and(|v| v.0.max(0) == min_val) {
            VoteSource::Cap
        } else if votes.thermal.is_some_and(|v| v.0.max(0) == min_val) {
            VoteSource::Thermal
        } else if apply_pps_env && votes.pps_env.is_some_and(|v| v.0.max(0) == min_val) {
            VoteSource::PpsEnv
        } else if candidate.kind == CandidateKind::OverVoltCut {
            VoteSource::OverVoltCut
        } else {
            VoteSource::Candidate
        };

        let should_write = if candidate.force_write || last_written.0 < 0 {
            true
        } else if min_val != last_written.0 {
            candidate.wants_write || min_val < last_written.0
        } else {
            false
        };

        ArbiterDecision {
            target: BusMa(min_val),
            adjust: candidate.adjust,
            should_write,
            win_voter,
        }
    }

    /// Stage A OverVoltCut generator for `HARD_RED` (`vbat >= eff.hard_red`).
    pub fn build_hard_red_cut(
        chgtype: i64,
        discharging: bool,
        ibat_ibus: BusMa,
        target_current: BusMa,
        last_written: BusMa,
    ) -> StageACandidate {
        let mut red_base = target_current.0;
        if !discharging && ibat_ibus.0 > 0 && red_base > ibat_ibus.0 {
            red_base = ibat_ibus.0;
        }
        let mut next_curr = red_base * (100 - MAX_STEP_EMERG_PCT) / 100;
        if chgtype == 8 && !discharging && ibat_ibus.0 > 550 {
            next_curr = next_curr.min(ibat_ibus.0 - 250);
        } else if chgtype == 15 && last_written.0 >= 350 {
            next_curr = next_curr.min(last_written.0 - 50);
        }
        if next_curr >= target_current.0 && target_current.0 > 0 {
            next_curr = target_current.0 - 1;
        }
        StageACandidate {
            kind: CandidateKind::OverVoltCut,
            target: BusMa(next_curr.max(300)),
            adjust: -1,
            wants_write: true,
            force_write: true,
        }
    }

    /// Stage A OverVoltCut generator for `EMERG` (`vbat > eff.volt_max`).
    pub fn build_emerg_cut(
        chgtype: i64,
        discharging: bool,
        exceed_mv: i64,
        ibat_ibus: BusMa,
        target_current: BusMa,
        last_written: BusMa,
    ) -> (i64, StageACandidate) {
        let step_pct = (1 + exceed_mv / 3).clamp(1, MAX_STEP_EMERG_PCT);
        let mut em_base = target_current.0;
        if !discharging && ibat_ibus.0 > 0 && em_base > ibat_ibus.0 {
            em_base = ibat_ibus.0;
        }
        let mut next_curr = em_base * (100 - step_pct) / 100;
        if chgtype == 8 && !discharging && ibat_ibus.0 > 550 && exceed_mv >= 3 {
            next_curr = next_curr.min(ibat_ibus.0 - 250);
        } else if chgtype == 15 && last_written.0 >= 350 {
            next_curr = next_curr.min(last_written.0 - 50);
        }
        if next_curr >= target_current.0 && target_current.0 > 0 {
            next_curr = target_current.0 - 1;
        }
        (
            step_pct,
            StageACandidate {
                kind: CandidateKind::OverVoltCut,
                target: BusMa(next_curr.max(300)),
                adjust: -1,
                wants_write: true,
                force_write: true,
            },
        )
    }
}
