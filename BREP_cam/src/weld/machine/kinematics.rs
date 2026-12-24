use super::{AxisLimits, Profile, WeldMachine};
use crate::model::{Point3, RigidTransform};
use serde::{Deserialize, Serialize};
use std::fmt;

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct PoseTolerance {
    pub position_mm: f64,
    pub orientation_deg: f64,
    /// Minimum singular value of the arm Jacobian with its linear rows scaled
    /// by nominal reach. The rotary coordinates of the Jacobian are radians.
    pub singularity_margin: f64,
}

impl Default for PoseTolerance {
    fn default() -> Self {
        Self {
            position_mm: 0.01,
            orientation_deg: 0.05,
            singularity_margin: 1e-4,
        }
    }
}

impl PoseTolerance {
    pub(super) fn validate(self) -> Result<(), KinematicError> {
        if !self.position_mm.is_finite()
            || self.position_mm <= 0.0
            || !self.orientation_deg.is_finite()
            || !(0.0 < self.orientation_deg && self.orientation_deg < 180.0)
            || !self.singularity_margin.is_finite()
            || !(0.0 < self.singularity_margin && self.singularity_margin < 1.0)
        {
            return Err(KinematicError::Invalid(
                "invalid pose or singularity tolerance".into(),
            ));
        }
        Ok(())
    }

    pub(super) fn matches(self, from: RigidTransform, to: RigidTransform) -> bool {
        from.translation.distance(to.translation) <= self.position_mm
            && rotation_delta(from, to).length().to_degrees() <= self.orientation_deg
    }
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", content = "detail", rename_all = "camelCase")]
pub enum KinematicError {
    Invalid(String),
    AxisLimit(String),
    OutsideReach,
    Orientation,
    Singularity { margin: f64 },
    Unresolved,
}

impl fmt::Display for KinematicError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Invalid(reason) => f.write_str(reason),
            Self::AxisLimit(axis) => write!(f, "axis {axis} exceeds its declared position limit"),
            Self::OutsideReach => {
                f.write_str("torch tip is outside the articulated arm's reach bound")
            }
            Self::Orientation => {
                f.write_str("requested torch orientation is outside the gantry head's motion")
            }
            Self::Singularity { margin } => write!(
                f,
                "arm configuration is within the singularity margin ({margin:.3e})"
            ),
            Self::Unresolved => {
                f.write_str("no continuous arm solution found within the pose tolerances")
            }
        }
    }
}

/// Link transforms map link-local coordinates into machine-base coordinates.
/// The TCP transform maps the complete torch frame into that same base.
#[derive(Clone, Debug, PartialEq)]
pub struct Frame {
    pub links: Vec<RigidTransform>,
    pub tcp: RigidTransform,
}

impl WeldMachine {
    pub fn forward(&self, coordinates: &[f64]) -> Result<Frame, KinematicError> {
        self.validate().map_err(KinematicError::Invalid)?;
        self.forward_checked(coordinates)
    }

    pub(super) fn forward_checked(&self, coordinates: &[f64]) -> Result<Frame, KinematicError> {
        let limits = self.limits();
        if limits.len() != coordinates.len() {
            return Err(KinematicError::Invalid(format!(
                "expected {} machine coordinates",
                limits.len()
            )));
        }
        for (axis, &value) in limits.into_iter().zip(coordinates) {
            if !axis.contains(value) {
                return Err(KinematicError::AxisLimit(axis.name.clone()));
            }
        }
        Ok(self.forward_raw(coordinates))
    }

    fn forward_raw(&self, coordinates: &[f64]) -> Frame {
        let mut links = Vec::with_capacity(coordinates.len());
        let mut flange = RigidTransform::identity();
        match &self.profile {
            Profile::Articulated { joints } => {
                for (joint, &angle) in joints.iter().zip(coordinates) {
                    let turn = rotary(joint.direction, angle);
                    flange = turn.then(&joint.joint_in_parent).then(&flange);
                    links.push(flange);
                }
            }
            Profile::Gantry { head, .. } => {
                for (axis, &value) in [Point3::X, Point3::Y, Point3::Z].iter().zip(coordinates) {
                    flange.translation = flange.translation.add(axis.scale(value));
                    links.push(flange);
                }
                if let Some(head) = head {
                    flange = rotary(Point3::Z, coordinates[3])
                        .then(&RigidTransform::translation(head.swivel_origin))
                        .then(&flange);
                    links.push(flange);
                    flange = rotary(Point3::Y, coordinates[4])
                        .then(&RigidTransform::translation(head.tilt_origin))
                        .then(&flange);
                    links.push(flange);
                }
            }
        }
        Frame {
            links,
            tcp: self.tool_in_flange.then(&flange),
        }
    }

    pub fn inverse(
        &self,
        target: RigidTransform,
        previous: &[f64],
        tolerance: PoseTolerance,
    ) -> Result<Vec<f64>, KinematicError> {
        self.validate().map_err(KinematicError::Invalid)?;
        tolerance.validate()?;
        self.forward_checked(previous)?;
        self.inverse_checked(target, previous, tolerance)
    }

    pub(super) fn inverse_checked(
        &self,
        target: RigidTransform,
        previous: &[f64],
        tolerance: PoseTolerance,
    ) -> Result<Vec<f64>, KinematicError> {
        let axes = self.solve_pose_checked(target, previous, tolerance)?;
        if matches!(self.profile, Profile::Articulated { .. }) {
            self.check_singularity(&self.forward_raw(&axes), tolerance)?;
        }
        Ok(axes)
    }

    /// Solve the pose on the seeded branch. The caller applies its
    /// conditioning criterion before accepting the posture.
    pub(super) fn solve_pose_checked(
        &self,
        target: RigidTransform,
        previous: &[f64],
        tolerance: PoseTolerance,
    ) -> Result<Vec<f64>, KinematicError> {
        target
            .validate()
            .map_err(|error| KinematicError::Invalid(error.to_string()))?;
        match &self.profile {
            Profile::Gantry { head, .. } => {
                let flange = self.tool_in_flange.inverse().then(&target);
                let mut q = vec![0.0; previous.len()];
                if let Some(head) = head {
                    let r = &flange.rotation;
                    let swivel = (-r[0][1]).atan2(r[1][1]).to_degrees();
                    let tilt = (-r[2][0]).atan2(r[2][2]).to_degrees();
                    q[3] = bounded_turn(swivel, previous[3], &head.swivel)?;
                    q[4] = bounded_turn(tilt, previous[4], &head.tilt)?;
                }
                let mounted = self.forward_raw(&q).tcp;
                let delta = target.translation.sub(mounted.translation);
                q[..3].copy_from_slice(&[delta.x, delta.y, delta.z]);
                let actual = self.forward_checked(&q)?.tcp;
                if !tolerance.matches(actual, target) {
                    return Err(KinematicError::Orientation);
                }
                Ok(q)
            }
            Profile::Articulated { joints } => {
                let reach = self.arm_scale();
                let shoulder = joints[0].joint_in_parent.translation;
                if shoulder.distance(target.translation) > reach + tolerance.position_mm {
                    return Err(KinematicError::OutsideReach);
                }
                let mut q = previous.to_vec();
                // Continue from the prior solution. An unlocked solve can
                // diagnose which limit the local branch would cross.
                if !self.follow_arm(target, &mut q, reach, tolerance, true) {
                    q.copy_from_slice(previous);
                    if !self.follow_arm(target, &mut q, reach, tolerance, false) {
                        return Err(KinematicError::Unresolved);
                    }
                    self.forward_checked(&q)?;
                }
                let pose = self.forward_checked(&q)?;
                if !tolerance.matches(pose.tcp, target) {
                    return Err(KinematicError::Unresolved);
                }
                Ok(q)
            }
        }
    }

    pub(super) fn check_singularity(
        &self,
        frame: &Frame,
        tolerance: PoseTolerance,
    ) -> Result<(), KinematicError> {
        if matches!(self.profile, Profile::Articulated { .. }) {
            let jacobian = self.arm_jacobian(frame, self.arm_scale());
            let (margin, _) = singular_range(normal_matrix(&jacobian));
            if margin < tolerance.singularity_margin {
                return Err(KinematicError::Singularity { margin });
            }
        }
        Ok(())
    }

    /// Condition of the arm Jacobian after scaling the translation rows by
    /// nominal reach. A null number denotes rank deficiency at working precision.
    /// Opposite determinant signs cannot be connected without a singularity.
    pub(super) fn arm_condition(&self, frame: &Frame) -> (Option<f64>, bool) {
        let (min, max, sign) = self.arm_singular_range(frame);
        (condition_number(min, max), sign)
    }

    pub(super) fn arm_singular_range(&self, frame: &Frame) -> (f64, f64, bool) {
        let jacobian = self.arm_jacobian(frame, self.arm_scale());
        let (min, max) = singular_range(normal_matrix(&jacobian));
        (min, max, positive_determinant(jacobian))
    }

    pub(super) fn arm_scale(&self) -> f64 {
        let Profile::Articulated { joints } = &self.profile else {
            unreachable!()
        };
        (joints
            .iter()
            .skip(1)
            .map(|joint| joint.joint_in_parent.translation.length())
            .sum::<f64>()
            + self.tool_in_flange.translation.length())
        .max(1.0)
    }

    fn arm_jacobian(&self, frame: &Frame, scale: f64) -> [[f64; 6]; 6] {
        let Profile::Articulated { joints } = &self.profile else {
            unreachable!()
        };
        let mut j = [[0.0; 6]; 6];
        for (column, (joint, link)) in joints.iter().zip(&frame.links).enumerate() {
            let axis = link.apply_vector(joint.direction.normalized().expect("validated axis"));
            let tangent = axis
                .cross(frame.tcp.translation.sub(link.translation))
                .scale(scale.recip());
            for (row, v) in [tangent.x, tangent.y, tangent.z, axis.x, axis.y, axis.z]
                .into_iter()
                .enumerate()
            {
                j[row][column] = v;
            }
        }
        j
    }

    fn follow_arm(
        &self,
        target: RigidTransform,
        q: &mut [f64],
        scale: f64,
        tolerance: PoseTolerance,
        enforce_limits: bool,
    ) -> bool {
        let limits = self.limits();
        let mut damping = 1e-3;
        for _ in 0..80 {
            let frame = self.forward_raw(q);
            if tolerance.matches(frame.tcp, target) {
                return true;
            }
            let residual = pose_error(frame.tcp, target, scale);
            let error = norm2(&residual);
            let j = self.arm_jacobian(&frame, scale);
            let mut normal = normal_matrix(&j);
            let mut rhs = [0.0; 6];
            for (i, row) in normal.iter_mut().enumerate() {
                row[i] += damping * damping;
                rhs[i] = (0..6).map(|k| j[k][i] * residual[k]).sum();
            }
            let Some(step) = solve(normal, rhs) else {
                return false;
            };
            // Using a common scale retains the direction of the update.
            let max = step.iter().map(|v| v.abs()).fold(0.0, f64::max);
            let step_scale = (0.35 / max).min(1.0);
            let mut trial = [0.0; 6];
            for (i, &value) in q.iter().enumerate() {
                let next = value + (step[i] * step_scale).to_degrees();
                trial[i] = if enforce_limits {
                    next.clamp(limits[i].min, limits[i].max)
                } else {
                    next
                };
            }
            if norm2(&pose_error(self.forward_raw(&trial).tcp, target, scale)) < error {
                q.copy_from_slice(&trial);
                damping = (damping / 3.0_f64).max(1e-6);
            } else {
                damping *= 4.0;
                if damping > 100.0 {
                    return false;
                }
            }
        }
        tolerance.matches(self.forward_raw(q).tcp, target)
    }
}

pub(super) fn condition_number(min: f64, max: f64) -> Option<f64> {
    // The eigenvalues of JᵀJ are squared singular values. Within its
    // roundoff band the smallest cannot establish a finite condition number.
    let ratio = max / min;
    (min > max * (64.0 * f64::EPSILON).sqrt() && ratio.is_finite()).then_some(ratio)
}

fn rotary(axis: Point3, degrees: f64) -> RigidTransform {
    RigidTransform::axis_angle(axis, degrees.rem_euclid(360.0).to_radians(), Point3::ZERO)
        .expect("validated rotary axis and coordinates")
}

pub(super) fn bounded_turn(principal: f64, seed: f64, limits: &AxisLimits) -> Result<f64, KinematicError> {
    let lo = ((limits.min - principal) / 360.0).ceil();
    let hi = ((limits.max - principal) / 360.0).floor();
    if lo > hi {
        return Err(KinematicError::AxisLimit(limits.name.clone()));
    }
    Ok(principal + 360.0 * ((seed - principal) / 360.0).round().clamp(lo, hi))
}

pub(super) fn rotation_delta(from: RigidTransform, to: RigidTransform) -> Point3 {
    let r = from.inverse().then(&to).rotation;
    let skew = Point3::new(r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]).scale(0.5);
    let sine = skew.length();
    let cosine = ((r[0][0] + r[1][1] + r[2][2] - 1.0) * 0.5).clamp(-1.0, 1.0);
    if sine > 1e-8 {
        return skew.scale(sine.atan2(cosine) / sine);
    }
    if cosine > 0.0 {
        return skew;
    }
    // Near pi the skew part tends to zero; the symmetric part retains the axis.
    let i = (0..3).max_by(|&a, &b| r[a][a].total_cmp(&r[b][b])).unwrap();
    let axis = Point3::from(std::array::from_fn(|j| {
        r[j][i] + r[i][j] + if i == j { 2.0 } else { 0.0 }
    }))
    .normalized()
    .expect("rotation by pi has a nonzero axis");
    axis.scale(if axis.dot(skew) < 0.0 {
        -sine.atan2(cosine)
    } else {
        sine.atan2(cosine)
    })
}

pub(super) fn interpolate(
    from: RigidTransform,
    to: RigidTransform,
    fraction: f64,
) -> RigidTransform {
    let turn = rotation_delta(from, to);
    let mut pose = match turn.normalized() {
        Some(axis) => from.then(
            &RigidTransform::axis_angle(axis, turn.length() * fraction, Point3::ZERO)
                .expect("interpolating rigid orientations"),
        ),
        None => from,
    };
    pose.translation = from.translation.lerp(to.translation, fraction);
    pose
}

fn pose_error(from: RigidTransform, to: RigidTransform, scale: f64) -> [f64; 6] {
    let p = to.translation.sub(from.translation).scale(scale.recip());
    let r = rotation_delta(from, to);
    [p.x, p.y, p.z, r.x, r.y, r.z]
}

fn norm2(v: &[f64; 6]) -> f64 {
    v.iter().map(|x| x * x).sum()
}

fn normal_matrix(j: &[[f64; 6]; 6]) -> [[f64; 6]; 6] {
    std::array::from_fn(|a| std::array::from_fn(|b| (0..6).map(|i| j[i][a] * j[i][b]).sum()))
}

fn solve(mut a: [[f64; 6]; 6], mut b: [f64; 6]) -> Option<[f64; 6]> {
    for col in 0..6 {
        let pivot = (col..6).max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs()))?;
        if a[pivot][col].abs() < 1e-15 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        for i in col + 1..6 {
            let ratio = a[i][col] / a[col][col];
            for j in col + 1..6 {
                a[i][j] -= ratio * a[col][j];
            }
            b[i] -= ratio * b[col];
        }
    }
    for i in (0..6).rev() {
        b[i] = (b[i] - (i + 1..6).map(|j| a[i][j] * b[j]).sum::<f64>()) / a[i][i];
    }
    Some(b)
}

fn singular_range(mut matrix: [[f64; 6]; 6]) -> (f64, f64) {
    // Jacobi diagonalization of JᵀJ, using plane rotations on the largest
    // off-diagonal element. Its smallest eigenvalue is sigma_min squared.
    for _ in 0..100 {
        let (i, j) = (0..6)
            .flat_map(|i| (i + 1..6).map(move |j| (i, j)))
            .max_by(|&(a, b), &(c, d)| matrix[a][b].abs().total_cmp(&matrix[c][d].abs()))
            .unwrap();
        let coupling = matrix[i][j];
        if coupling.abs() < 1e-14 {
            break;
        }
        let angle = 0.5 * (2.0 * coupling).atan2(matrix[j][j] - matrix[i][i]);
        let (s, c) = angle.sin_cos();
        let (a, b) = (matrix[i][i], matrix[j][j]);
        matrix[i][i] = c * c * a - 2.0 * s * c * coupling + s * s * b;
        matrix[j][j] = s * s * a + 2.0 * s * c * coupling + c * c * b;
        matrix[i][j] = 0.0;
        matrix[j][i] = 0.0;
        for k in (0..6).filter(|&k| k != i && k != j) {
            let (x, y) = (matrix[k][i], matrix[k][j]);
            matrix[k][i] = c * x - s * y;
            matrix[k][j] = s * x + c * y;
            matrix[i][k] = matrix[k][i];
            matrix[j][k] = matrix[k][j];
        }
    }
    let diagonal = (0..6).map(|i| matrix[i][i].max(0.0));
    let min = diagonal.clone().fold(f64::INFINITY, f64::min);
    let max = diagonal.fold(0.0, f64::max);
    (min.sqrt(), max.sqrt())
}

fn positive_determinant(mut matrix: [[f64; 6]; 6]) -> bool {
    let mut positive = true;
    for col in 0..6 {
        let pivot = (col..6)
            .max_by(|&a, &b| matrix[a][col].abs().total_cmp(&matrix[b][col].abs()))
            .expect("remaining pivot rows");
        matrix.swap(col, pivot);
        let diagonal = matrix[col][col];
        if diagonal == 0.0 {
            // The sign is used only for a posture that passed conditioning.
            return false;
        }
        positive ^= (pivot != col) ^ (diagonal < 0.0);
        for row in col + 1..6 {
            let factor = matrix[row][col] / diagonal;
            for k in col + 1..6 {
                matrix[row][k] -= factor * matrix[col][k];
            }
        }
    }
    positive
}
