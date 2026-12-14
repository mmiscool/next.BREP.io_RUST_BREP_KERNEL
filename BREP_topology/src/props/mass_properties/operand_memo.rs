//! A Boolean result can reuse a measured operand's area and volume when
//! the mass integrator sees exactly the same ordered boundary.

use super::{face_set_identity, BrepSolid, FaceSetIdentity, MassProperties};
use crate::env_read::Mode;

pub(super) const SWITCH: &str = "BREP_BOOLEAN_OPERAND_MASS_MEMO";

#[derive(Clone, Copy, Debug)]
pub(super) struct Reading {
    identity: FaceSetIdentity,
    caps: Mode,
    properties: MassProperties,
}

fn policy(solid: &BrepSolid) -> Option<Mode> {
    if !switch!("BREP_BOOLEAN_OPERAND_MASS_MEMO", true)
        || solid.kind != crate::BodyKind::Solid
        || !super::solid_props::mass_memo_policy_is_stable(Some(SWITCH))
        || crate::profile::profile_enabled()
        // These diagnostics compare a fresh reading with another route.
        || super::solid_props::full_one_read_mode() == Mode::Check
        || super::solid_props::moments_memo_mode() == Mode::Check
    {
        return None;
    }
    let caps = super::sphere_caps::sphere_caps_mode();
    // Check modes ask for a fresh comparison. Sphere cap mode can also
    // change live, so it is part of the key used on every inherited read.
    if caps == Mode::Check || super::torus::group_scale_mode() == Mode::Check {
        return None;
    }
    Some(caps)
}

pub(super) fn record(solid: &BrepSolid, identity: FaceSetIdentity, properties: MassProperties) {
    if let Some(caps) = policy(solid) {
        solid.mass_properties_cache.operand.set(Some(Reading { identity, caps, properties }));
    }
}

pub(super) fn read(solid: &BrepSolid, identity: FaceSetIdentity) -> Option<MassProperties> {
    let reading = solid.mass_properties_cache.operand.get()?;
    (reading.identity == identity && policy(solid) == Some(reading.caps)).then_some(reading.properties)
}

/// Offer a reading for the finished body without changing its ordinary
/// per-body memo. The key covers oriented shell, face, loop and coedge
/// order, carriers and trims, including the control-point and knot bits.
/// Boolean tolerances affect the body supplied here. The mass integrator
/// itself takes no caller tolerance and derives its reference from those
/// same faces. The recipient checks the geometry and policy again on use.
pub fn reuse_operand_measurement(result: &BrepSolid, operands: [&BrepSolid; 2]) -> bool {
    let Some(caps) = policy(result) else { return false };
    let mut identity = None;
    for operand in operands {
        let Some(reading) = operand.mass_properties_cache.operand.get() else { continue };
        if reading.caps != caps
            || reading.identity != *identity.get_or_insert_with(|| face_set_identity(result))
            || reading.identity != face_set_identity(operand)
        {
            continue;
        }
        if result.mass_properties_cache.entry.get().is_some_and(|(key, _)| key == reading.identity)
            || result.mass_properties_cache.operand.get().is_some_and(|held| held.identity == reading.identity && held.caps == caps)
        {
            return false;
        }
        result.mass_properties_cache.operand.set(Some(reading));
        return true;
    }
    false
}

