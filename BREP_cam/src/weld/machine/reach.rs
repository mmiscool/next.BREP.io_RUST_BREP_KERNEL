//! Static inverse-kinematics review of the torch pose at each rotating crown.
use super::kinematics::{bounded_turn, rotation_delta};
use super::{
    Finding, FindingKind, KinematicError, MotionSource, Phase, PhaseReport, PoseTolerance, Profile,
    Role, WeldMachine,
};
use crate::cancel::Cancelled;
use crate::{RigidTransform, Runner};
use serde::{Deserialize, Serialize};

pub(super) const REACH_DECLARATION: &str =
    "Crown reach covers the stationary deposition posture.";

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum CrownBranch {
    SetupSeed,
    Continued,
    AlternatePosture,
    BranchFlip,
    RestartedAfterRefusal,
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(
    tag = "status",
    rename_all = "camelCase",
    rename_all_fields = "camelCase"
)]
pub enum CrownReach {
    Reachable {
        axes: Vec<f64>,
        position_error_mm: f64,
        orientation_error_deg: f64,
        branch: CrownBranch,
        #[serde(skip_serializing_if = "Option::is_none")]
        condition_number: Option<f64>,
        #[serde(skip_serializing_if = "Option::is_none")]
        condition_limit: Option<f64>,
    },
    Unreachable,
    Unverified,
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(
    tag = "kind",
    rename_all = "camelCase",
    rename_all_fields = "camelCase"
)]
pub enum CrownReachError {
    InvalidSeed {
        error: KinematicError,
    },
    Kinematics {
        error: KinematicError,
    },
    Singularity {
        /// Null denotes a Jacobian whose condition is unbounded at working precision.
        condition_number: Option<f64>,
        condition_limit: f64,
    },
}

impl std::fmt::Display for CrownReachError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidSeed { error } => write!(f, "invalid setup seed · {error}"),
            Self::Kinematics {
                error: KinematicError::Unresolved,
            } => f.write_str("seeded solves did not converge within the TCP tolerance"),
            Self::Kinematics { error } => write!(f, "{error}"),
            Self::Singularity {
                condition_number: Some(number),
                condition_limit,
            } => write!(
                f,
                "arm singularity · condition number {number:.4e} exceeds {condition_limit:.4e}"
            ),
            Self::Singularity {
                condition_number: None,
                condition_limit,
            } => write!(
                f,
                "arm condition is unbounded at working precision · limit {condition_limit:.4e}"
            ),
        }
    }
}

struct Candidate {
    axes: Vec<f64>,
    distance: f64,
    position_error_mm: f64,
    orientation_error_deg: f64,
    condition_number: Option<f64>,
    positive_determinant: Option<bool>,
}

struct Search<'a> {
    machine: &'a WeldMachine,
    target: RigidTransform,
    reference: &'a [f64],
    tolerance: PoseTolerance,
    condition_limit: f64,
}

impl Search<'_> {
    fn solve(&self, seed: &[f64]) -> Result<Candidate, CrownReachError> {
        let kinematics = |error| CrownReachError::Kinematics { error };
        let mut axes = self
            .machine
            .solve_pose_checked(self.target, seed, self.tolerance)
            .map_err(kinematics)?;
        let articulated = matches!(self.machine.profile, Profile::Articulated { .. });
        if articulated {
            for ((axis, reference), limit) in axes
                .iter_mut()
                .zip(self.reference)
                .zip(self.machine.limits())
            {
                *axis = bounded_turn(*axis, *reference, limit).map_err(kinematics)?;
            }
        }
        let frame = self.machine.forward_checked(&axes).map_err(kinematics)?;
        if !self.tolerance.matches(frame.tcp, self.target) {
            return Err(kinematics(KinematicError::Unresolved));
        }
        let (condition_number, positive_determinant) = if articulated {
            let (number, sign) = self.machine.arm_condition(&frame);
            if !number.is_some_and(|value| value <= self.condition_limit) {
                return Err(CrownReachError::Singularity {
                    condition_number: number,
                    condition_limit: self.condition_limit,
                });
            }
            (number, Some(sign))
        } else {
            (None, None)
        };
        Ok(Candidate {
            distance: axes
                .iter()
                .zip(self.reference)
                .fold(0_f64, |length, (&a, &b)| length.hypot(a - b)),
            axes,
            position_error_mm: frame.tcp.translation.distance(self.target.translation),
            orientation_error_deg: rotation_delta(frame.tcp, self.target).length().to_degrees(),
            condition_number,
            positive_determinant,
        })
    }

    fn candidates(
        &self,
        declared_seed: &[f64],
        runner: &Runner<'_>,
    ) -> Result<Result<(Candidate, bool), CrownReachError>, Cancelled> {
        let first = self.solve(self.reference);
        let articulated = matches!(self.machine.profile, Profile::Articulated { .. });
        if !articulated
            || matches!(
                first,
                Err(CrownReachError::Kinematics {
                    error: KinematicError::OutsideReach | KinematicError::Invalid(_)
                })
            )
        {
            return Ok(first.map(|candidate| (candidate, false)));
        }

        let mut seeds = Vec::new();
        if declared_seed != self.reference {
            seeds.push(declared_seed.to_vec());
        }
        // A bounded multi-start search. Offset individual rotary joints to
        // sample alternate arm configurations without assuming a vendor's
        // shoulder, elbow or wrist angle convention.
        let limits = self.machine.limits();
        for (index, axis) in limits.iter().enumerate() {
            for offset in [-180., -90., 90., 180.] {
                let mut seed = self.reference.to_vec();
                seed[index] = (seed[index] + offset).clamp(axis.min, axis.max);
                if seed != self.reference && !seeds.contains(&seed) {
                    seeds.push(seed);
                }
            }
        }
        // Also sample a paired half-turn about the last three joints. This
        // seeds the other solution of a conventional spherical wrist, but
        // the general solver must still verify all six coordinates.
        let mut wrist = self.reference.to_vec();
        for index in [3, 5] {
            wrist[index] = bounded_turn(wrist[index] + 180., wrist[index], limits[index])
                .unwrap_or(wrist[index]);
        }
        wrist[4] = (-wrist[4]).clamp(limits[4].min, limits[4].max);
        if wrist != self.reference && !seeds.contains(&wrist) {
            seeds.push(wrist);
        }

        let mut reason = first.as_ref().err().cloned();
        let mut alternative: Option<Candidate> = None;
        for seed in seeds {
            runner.token().check()?;
            match self.solve(&seed) {
                Ok(candidate)
                    if alternative
                        .as_ref()
                        .is_none_or(|current| candidate.distance < current.distance) =>
                {
                    alternative = Some(candidate);
                }
                Err(error @ CrownReachError::Singularity { .. }) => {
                    // Retain a measured conditioning finding if no seed finds a valid posture.
                    if !matches!(reason, Some(CrownReachError::Singularity { .. })) {
                        reason = Some(error);
                    }
                }
                _ => {}
            }
        }
        Ok(match (first, alternative) {
            (Ok(first), Some(best)) if best.distance < first.distance => {
                let distinct = best
                    .axes
                    .iter()
                    .zip(&first.axes)
                    .any(|(&a, &b)| (a - b).abs() > self.tolerance.orientation_deg);
                Ok((best, distinct))
            }
            (Ok(first), _) => Ok((first, false)),
            (Err(_), Some(best)) => Ok((best, true)),
            (Err(first), None) => Err(reason.unwrap_or(first)),
        })
    }
}

pub(super) fn check(
    machine: &WeldMachine,
    phase: &Phase,
    report: &mut PhaseReport,
    runner: &mut Runner<'_>,
) -> Result<(), Cancelled> {
    let Some(positioner) = report.positioner.as_mut() else {
        return Ok(());
    };
    let seed = machine.forward_checked(&phase.start);
    let condition_limit = report.limits.pose.singularity_margin.recip().min(f64::MAX);
    let mut previous: Option<Candidate> = None;

    for (index, (pass, reviewed)) in phase
        .positioner_passes
        .iter()
        .zip(&mut positioner.passes)
        .enumerate()
    {
        runner.work(
            1,
            "weld-positioner-crown-reach",
            index as u64,
            phase.positioner_passes.len() as u64,
        )?;
        let source = MotionSource {
            weld: pass.weld.clone(),
            role: Role::Deposit,
            leg: index,
            from_weld: None,
        };
        let mut finding = |detail| {
            report.findings.push(Finding {
                detail,
                source: Some(source.clone()),
                fraction: 0.,
                tip_in_base: Some(pass.crown.translation),
            })
        };
        let result = if let Err(error) = &seed {
            Err(CrownReachError::InvalidSeed {
                error: error.clone(),
            })
        } else {
            let reference = previous
                .as_ref()
                .map_or(phase.start.as_slice(), |candidate| &candidate.axes);
            let search = Search {
                machine,
                target: pass.crown,
                reference,
                tolerance: report.limits.pose,
                condition_limit,
            };
            search.candidates(&phase.start, runner)?
        };
        let outcome = match result {
            Ok((candidate, alternate)) => {
                let branch = match &previous {
                    Some(old) if old.positive_determinant != candidate.positive_determinant => {
                        finding(FindingKind::CrownBranchFlip {
                            pass: pass.key.clone(),
                        });
                        CrownBranch::BranchFlip
                    }
                    Some(_) if alternate => CrownBranch::AlternatePosture,
                    Some(_) => CrownBranch::Continued,
                    None if index == 0 => CrownBranch::SetupSeed,
                    None => CrownBranch::RestartedAfterRefusal,
                };
                let reach = CrownReach::Reachable {
                    axes: candidate.axes.clone(),
                    position_error_mm: candidate.position_error_mm,
                    orientation_error_deg: candidate.orientation_error_deg,
                    branch,
                    condition_number: candidate.condition_number,
                    condition_limit: candidate.condition_number.map(|_| condition_limit),
                };
                previous = Some(candidate);
                reach
            }
            Err(error) => {
                previous = None;
                let unreachable = matches!(
                    &error,
                    CrownReachError::Kinematics {
                        error: KinematicError::OutsideReach | KinematicError::Orientation,
                    }
                ) || matches!(
                    (&machine.profile, &error),
                    (
                        Profile::Gantry { .. },
                        CrownReachError::Kinematics {
                            error: KinematicError::AxisLimit(_)
                        }
                    )
                );
                if unreachable {
                    finding(FindingKind::CrownUnreachable {
                        pass: pass.key.clone(),
                        error,
                    });
                    CrownReach::Unreachable
                } else {
                    finding(FindingKind::CrownReachUnverified {
                        pass: pass.key.clone(),
                        error,
                    });
                    CrownReach::Unverified
                }
            }
        };
        reviewed.crown_reach = Some(outcome);
    }
    Ok(())
}
