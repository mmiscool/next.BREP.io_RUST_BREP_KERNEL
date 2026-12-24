//! Continuous clearance of a stationary torch against the indexed stock mesh.
use super::check::{invalid_obstacles, open_obstacles, validated_links};
use super::clearance::{shape_radius, Contact, MeshClearance};
use super::{
    positioner_pose, Finding, FindingKind, MotionSource, PhaseReport, PositionerPass,
    PositionerPassReview, Role, Status, WeldMachine,
};
use crate::cancel::Cancelled;
use crate::model::{Link, LinkSolid, Point3, RotaryAxis};
use crate::{MeshSnapshot, Runner, Tolerance, TreeIndex, TreeOptions};
use serde::{Deserialize, Serialize};

const MIN_STEP_DEG: f64 = 0.01;

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct CrownClearance {
    pub status: Status,
    pub intervals_tested: usize,
    pub intervals_clear: usize,
    pub min_step_deg: f64,
}

struct Check<'a> {
    axis: &'a RotaryAxis,
    direction: Point3,
    torch: Vec<&'a LinkSolid>,
    stock: MeshClearance<'a>,
    complete_geometry: bool,
    margin: f64,
}

pub(super) fn check(
    machine: &WeldMachine,
    solids: &[LinkSolid],
    mesh: &MeshSnapshot,
    missing: &[String],
    passes: &[PositionerPass],
    report: &mut PhaseReport,
    runner: &mut Runner<'_>,
) -> Result<(), Cancelled> {
    let first = &passes[0];
    if let Err(reason) = validated_links(machine, solids) {
        report
            .findings
            .push(finding(first, 0, 0., FindingKind::InvalidInput { reason }));
        return Ok(());
    }
    if invalid_obstacles(mesh) {
        report.findings.push(finding(
            first,
            0,
            0.,
            FindingKind::InvalidInput {
                reason: "invalid rotating stock tessellation".into(),
            },
        ));
        return Ok(());
    }
    let torch: Vec<_> = solids
        .iter()
        .filter(|solid| solid.link == Link::Tool)
        .collect();
    let open = open_obstacles(mesh, runner)?;
    let mut missing = missing.to_vec();
    missing.extend(
        open.iter()
            .map(|name| format!("{name}: rotating stock tessellation is open")),
    );
    if torch.is_empty() {
        missing.push("torch body and nozzle at the crown".into());
    }
    if mesh.is_empty() {
        missing.push("modeled rotating stock at the crown".into());
    }
    for name in &missing {
        report.findings.push(finding(
            first,
            0,
            0.,
            FindingKind::MissingGeometry { name: name.clone() },
        ));
    }
    let axis = machine.positioner.as_ref().expect("verified positioner");
    let check = Check {
        axis,
        direction: axis
            .direction
            .normalized()
            .expect("verified positioner direction"),
        torch,
        stock: MeshClearance {
            mesh,
            index: TreeIndex::build_with_runner(mesh, TreeOptions::default(), runner)?,
            open,
        },
        complete_geometry: missing.is_empty(),
        margin: machine.clearance_mm + Tolerance::default().distance_eps,
    };
    let positioner = report
        .positioner
        .as_mut()
        .expect("verified positioner passes");
    for (i, (pass, reviewed)) in passes.iter().zip(&mut positioner.passes).enumerate() {
        runner.stage(
            "weld-crown-clearance",
            &pass.key,
            i as u64,
            passes.len() as u64,
        )?;
        let remaining = report.limits.max_intervals - report.intervals_tested;
        let (summary, problem) = check.pass(pass, reviewed, i, remaining, runner)?;
        report.intervals_tested += summary.intervals_tested;
        report.intervals_clear += summary.intervals_clear;
        reviewed.crown_clearance = Some(summary);
        report.findings.extend(problem);
    }
    Ok(())
}

impl Check<'_> {
    fn pass(
        &self,
        pass: &PositionerPass,
        reviewed: &PositionerPassReview,
        index: usize,
        budget: usize,
        runner: &mut Runner<'_>,
    ) -> Result<(CrownClearance, Option<Finding>), Cancelled> {
        let mut summary = CrownClearance {
            status: Status::Unverified,
            intervals_tested: 0,
            intervals_clear: 0,
            min_step_deg: MIN_STEP_DEG,
        };
        if self.torch.is_empty() || self.stock.mesh.is_empty() {
            return Ok((summary, None));
        }
        let radial = pass
            .crown
            .translation
            .sub(self.axis.origin)
            .cross(self.direction)
            .length();
        let radii: Vec<_> = self
            .torch
            .iter()
            .map(|solid| radial + shape_radius(&solid.shape))
            .collect();
        if pass.crown.validate().is_err()
            || !pass.crown.translation.length_squared().is_finite()
            || radii.iter().any(|r| !(2. * r + self.margin).is_finite())
        {
            summary.status = Status::Blocked;
            return Ok((
                summary,
                Some(finding(
                    pass,
                    index,
                    0.,
                    FindingKind::InvalidInput {
                        reason: format!(
                            "{}: the crown pose or torch bounds exceed the numeric range",
                            pass.key
                        ),
                    },
                )),
            ));
        }
        let sweep = reviewed.end_deg - reviewed.start_deg;
        let mut pending = vec![[0.0, 1.0], [0.0, 0.0]];
        let mut unresolved = None;
        while let Some([from, to]) = pending.pop() {
            if summary.intervals_tested == budget {
                return Ok((
                    summary,
                    Some(unresolved.unwrap_or_else(|| {
                        finding(pass, index, from, FindingKind::BudgetExceeded)
                    })),
                ));
            }
            summary.intervals_tested += 1;
            runner.work(
                1,
                "weld-crown-interval",
                summary.intervals_tested as u64,
                budget as u64,
            )?;
            let fraction = (from + to) * 0.5;
            let span = sweep.abs() * (to - from);
            let angle = reviewed.start_deg + sweep * fraction;
            let stock = positioner_pose(self.axis, angle.rem_euclid(360.))
                .expect("finite verified positioner angle");
            let relative = pass.crown.then(&stock.inverse());
            // Any point at radius r moves by at most 2r sin(span / 4)
            // from its midpoint position, including across a full turn.
            let scale = 2. * (span * 0.25).to_radians().sin();
            let mut candidate: Option<Contact> = None;
            for (&solid, radius) in self.torch.iter().zip(&radii) {
                if let Some(contact) =
                    self.stock
                        .check_shape(solid, relative, scale * radius, self.margin, runner)?
                {
                    if let Some(point) = contact.point {
                        summary.status = Status::Blocked;
                        return Ok((
                            summary,
                            Some(finding(
                                pass,
                                index,
                                fraction,
                                FindingKind::RotatingStockCollision {
                                    pass: pass.key.clone(),
                                    torch: contact.link,
                                    stock: contact.obstacle,
                                    angle_deg: angle,
                                    point_in_base: stock.apply_point(point),
                                    point_at_zero_in_base: point,
                                },
                            )),
                        ));
                    }
                    candidate.get_or_insert(contact);
                }
            }
            match candidate {
                None => summary.intervals_clear += 1,
                Some(_) if span > MIN_STEP_DEG => {
                    pending.push([fraction, to]);
                    pending.push([from, fraction]);
                }
                Some(contact) if unresolved.is_none() => {
                    unresolved = Some(finding(
                        pass,
                        index,
                        fraction,
                        FindingKind::RotatingStockClearanceUnverified {
                            pass: pass.key.clone(),
                            torch: contact.link,
                            stock: contact.obstacle,
                        },
                    ));
                }
                Some(_) => {}
            }
        }
        if unresolved.is_none() && self.complete_geometry {
            summary.status = Status::Checked;
        }
        Ok((summary, unresolved))
    }
}

fn finding(pass: &PositionerPass, index: usize, fraction: f64, detail: FindingKind) -> Finding {
    Finding {
        detail,
        source: Some(MotionSource {
            weld: pass.weld.clone(),
            leg: index,
            role: Role::Deposit,
            from_weld: None,
        }),
        fraction,
        tip_in_base: None,
    }
}
