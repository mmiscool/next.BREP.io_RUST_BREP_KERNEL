//! Offline pose and sequence review for fitted fillets. No controller output.
pub mod sequence;
pub mod layers;
pub mod machine;
pub mod transfer;
use crate::model::{Point3 as P, RigidTransform};
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, PartialEq, Serialize)]
pub enum Run {
    Line(P),
    Arc { centre: P, axis: P, radians: f64 },
}

#[derive(Clone, Debug, Serialize)]
pub struct Joint {
    pub id: String,
    pub root: P,
    pub toes: [P;2],
    pub normals: [P;2],
    pub run: Run,
}

#[cfg(feature="kernel")]
impl Joint {
    pub fn from_fillet(joint: &brep_kernel::feature_pipeline::FilletJoint, setup: &RigidTransform) -> Result<Self,String> {
        use brep_kernel::feature_pipeline::JointRun;
        setup.validate().map_err(|_| "invalid setup transform")?;
        let point = |p: brep_kernel::Vec3| setup.apply_point(P::new(p.x,p.y,p.z));
        let vector = |p: brep_kernel::Vec3| setup.apply_vector(P::new(p.x,p.y,p.z));
        let run = match joint.run {
            JointRun::Line { displacement } => Run::Line(vector(displacement)),
            JointRun::Arc { centre, axis, radians } => Run::Arc { centre: point(centre), axis: vector(axis), radians },
        };
        Ok(Self { id: joint.id.clone(), root: point(joint.root), toes: joint.toes.map(point),
            normals: joint.normals.map(vector), run })
    }
}

/// Positive work angle turns toward the first support's outward normal.
/// Positive travel pushes. CTWD measures root to contact tip in mm.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all="camelCase")]
pub struct Angles {
    pub work_deg: f64,
    pub travel_deg: f64,
    pub ctwd: f64,
    pub reverse: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct Pose {
    pub root: P,
    pub centroid: P,
    pub tip: P,
    pub x: P,
    pub z: P,
}

fn unit(v: P) -> Result<P,String> {
    if v.length() < 1e-10 { return Err("degenerate joint frame".into()); }
    v.normalized().ok_or_else(|| "invalid joint direction".into())
}

impl Joint {
    /// Evaluate at normalized travel distance, including both endpoints.
    pub fn pose(&self, angles: Angles, fraction: f64) -> Result<Pose,String> {
        if !(0.0..=1.0).contains(&fraction) || !angles.ctwd.is_finite() || angles.ctwd <= 0.
            || !(angles.work_deg.abs() < 90. && angles.travel_deg.abs() < 90.) {
            return Err("invalid station, angle or contact tip distance".into());
        }
        let f = if angles.reverse { 1.-fraction } else { fraction };
        let (root,rotation,tangent) = match self.run {
            Run::Line(d) => (self.root.add(d.scale(f)),RigidTransform::identity(),unit(d)?),
            Run::Arc {centre,axis,radians} => {
                if !(radians > 0. && radians <= std::f64::consts::TAU+1e-10) {
                    return Err("invalid joint sweep".into());
                }
                let rotation = RigidTransform::axis_angle(axis,radians*f,P::ZERO).map_err(|_| "invalid joint axis")?;
                let radial = rotation.apply_vector(self.root.sub(centre));
                (centre.add(radial),rotation,unit(axis.cross(radial))?)
            }
        };
        let t = if angles.reverse { tangent.scale(-1.) } else { tangent };
        let normal = |v| {
            let n = rotation.apply_vector(v);
            unit(n.sub(t.scale(n.dot(t))))
        };
        let n1 = normal(self.normals[0])?;
        let n2 = normal(self.normals[1])?;
        let bisector = unit(n1.add(n2))?;
        let toward_first = unit(n1.sub(n2))?;
        let (s,c) = angles.work_deg.to_radians().sin_cos();
        let work = bisector.scale(c).add(toward_first.scale(s));
        if work.dot(n1) <= 1e-10 || work.dot(n2) <= 1e-10 {
            return Err("torch leaves the free joint wedge".into());
        }
        let (s,c) = angles.travel_deg.to_radians().sin_cos();
        let z = unit(work.scale(c).sub(t.scale(s)))?;
        let x = unit(t.sub(z.scale(z.dot(t))))?;
        let centroid = root.add(rotation.apply_vector(self.toes[0].sub(self.root)
            .add(self.toes[1].sub(self.root)).scale(1./3.)));
        let tip = root.add(z.scale(angles.ctwd));
        if !root.is_finite() || !tip.is_finite() || !centroid.is_finite() {
            return Err("non-finite torch position".into());
        }
        Ok(Pose { root, centroid, tip, x, z })
    }
}

