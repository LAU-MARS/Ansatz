//! Read-only rank tests at the last accepted configuration.
use super::*;

/// Local tangent information for the coupled core, excluding dependent trees,
/// fixed-body columns and unrelated components. A rank increase is a necessary
/// first-order test for driving smoothly, never a guarantee of finite travel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(deny_unknown_fields)
)]
pub struct DriveProbe {
    pub joint_id: u32,
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub coordinate: Option<Coordinate>,
    /// True even when an alternative has been verified by a rank test.
    pub instantaneous_only: bool,
    /// Preserve all other targets and zero-width travel intervals.
    pub dof_without_drive: u32,
    pub rank_without_drive: u32,
    /// Add the queried coordinate at its measured value, not the failed goal.
    pub dof_with_drive: u32,
    pub rank_with_drive: u32,
    /// Optional independent input on the same coupled core, in place of the
    /// queried drive. Its local rank must exceed rank_without_drive by one.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub alternative_joint: Option<u32>,
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub alternative_coordinate: Option<Coordinate>,
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub rank_with_alternative: Option<u32>,
}

impl CompiledAssembly {
    /// Residuals must already pass at this exact pose. If a transmission
    /// requires phase information unavailable here, withhold the probe.
    pub(crate) fn probe(
        &self,
        id: u32,
        channel: Option<Coordinate>,
        locks: &[Boundary],
    ) -> Option<DriveProbe> {
        if self.current.outcome != SolveOutcome::Converged {
            return None;
        }
        let &index = self.drivers.get(&id)?;
        let mut base = self.components[index].clone();
        let joint = base.core.iter_mut().find(|c| c.id == id)?;
        let measured = if let Some(axis) = channel {
            let screw = matches!(joint.kind, Kind::Helical { .. });
            base.drives
                .retain(|d| d.id != id || (!screw && d.coordinate != axis));
            self.coordinate_value(id, axis).ok()?
        } else {
            *target_mut(joint)? = None;
            base.summary
                .joints
                .iter()
                .find(|j| j.constraint_id == id)?
                .value
        };
        for &bound in locks {
            if base.core.iter().any(|c| c.id == bound.0) {
                base.bind(bound).ok()?;
            }
        }

        let entities: Vec<_> = base.slots.iter().map(|&i| self.bodies[i]).collect();
        let free = entities
            .iter()
            .filter(|e| {
                !base
                    .core
                    .iter()
                    .any(|c| matches!(c.kind, Kind::Fixed { a, .. } if a == e.id))
            })
            .count();
        let cols = u32::try_from(free.checked_mul(6)?).ok()?;
        let evaluate = |part: &Component| {
            let model = Model {
                entities: entities.clone(),
                constraints: part.core.clone(),
                params: SolveParams {
                    max_iterations: 0,
                    ..self.params
                },
            };
            let r = crate::assembly::solve_component(&model, None, &part.drives).ok()?;
            (r.outcome == SolveOutcome::Converged && r.diagnostics.iterations == 0)
                .then_some(r.diagnostics.dof_remaining)
        };
        let with = |drive| {
            let mut trial = base.clone();
            trial.bind(drive).ok()?;
            evaluate(&trial)
        };
        let before = evaluate(&base)?;
        let after = with((id, channel, measured))?;
        // A single independent row can remove at most one freedom. Reject any
        // other change (e.g. a numerical rank threshold crossing).
        if before.checked_sub(after)? > 1 {
            return None;
        }
        let mut probe = DriveProbe {
            joint_id: id,
            coordinate: channel,
            instantaneous_only: true,
            dof_without_drive: before,
            rank_without_drive: cols.checked_sub(before)?,
            dof_with_drive: after,
            rank_with_drive: cols.checked_sub(after)?,
            alternative_joint: None,
            alternative_coordinate: None,
            rank_with_alternative: None,
        };
        if before == after && before > 0 {
            for h in base.options(&entities) {
                let candidate = base.core[h.index].id;
                if (candidate, h.channel) == (id, channel)
                    || self.drivers.get(&candidate) != Some(&index)
                {
                    continue;
                }
                if with((candidate, h.channel, h.value)) == Some(before - 1) {
                    probe.alternative_joint = Some(candidate);
                    probe.alternative_coordinate = h.channel;
                    probe.rank_with_alternative = Some(probe.rank_without_drive + 1);
                    break;
                }
            }
        }
        Some(probe)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;
    use Coordinate::{Rotation, Slide};

    // A coaxial revolute and cylinder share one free rotation. The slider
    // on a separate component and the follower must never be suggested.
    fn assembly() -> CompiledAssembly {
        let bodies: Vec<_> = (1..=4)
            .map(|id| {
                json!({"id":id,"geometry":{"type":"rigid3","pose":{
                    "translation":{"x":0.,"y":0.,"z":0.},"rotation":{"vector":[0.,0.,0.]}
                }}})
            })
            .collect();
        let axis = json!({"origin":{"x":0.,"y":0.,"z":0.},"direction":{"x":0.,"y":0.,"z":1.}});
        let axial = |id: u32, a: u32, b: u32, joint: &str| json!({"id":id,"kind":{"type":joint,"a":a,"b":b,"a_axis":axis,"b_axis":axis}});
        let input = serde_json::from_value(json!({"model":{
            "entities":bodies,
            "constraints":[
                {"id":99,"kind":{"type":"fixed","a":1}},
                axial(1, 1, 3, "prismatic"),
                axial(2, 2, 4, "prismatic"),
                axial(13, 1, 2, "revolute"),
                axial(12, 1, 2, "cylindrical")
            ]
        }}))
        .unwrap();
        CompiledAssembly::compile(input).unwrap()
    }

    #[test]
    fn alternative_requires_an_independent_unlocked_core_coordinate() {
        let solver = assembly();
        let start = solver.snapshot();
        let p = solver.probe(12, Some(Slide), &[]).unwrap();
        assert_eq!((p.dof_without_drive, p.dof_with_drive), (1, 1));
        assert_eq!((p.rank_without_drive, p.rank_with_drive), (5, 5));
        assert!(p.instantaneous_only);
        assert_eq!(
            (p.alternative_joint, p.alternative_coordinate),
            (Some(12), Some(Rotation))
        );
        assert_eq!(p.rank_with_alternative, Some(6));
        let locked = solver
            .probe(12, Some(Slide), &[(12, Some(Rotation), 0.)])
            .unwrap();
        assert_eq!(locked.dof_without_drive, 0);
        assert_eq!(locked.alternative_joint, None);
        assert_eq!(solver.probe(1, None, &[]), None);
        assert_eq!(solver.probe(2, None, &[]), None);
        assert_eq!(solver.probe(12, None, &[]), None);
        assert_eq!(solver.snapshot(), start);
    }

    #[test]
    fn only_the_probed_drive_is_removed_at_the_accepted_pose() {
        for (id, channel) in [(12, Some(Rotation)), (13, None)] {
            let mut solver = assembly();
            let current = if let Some(axis) = channel {
                solver.drive_coordinate(id, axis, 0.4)
            } else {
                solver.drive(id, 0.4)
            }
            .unwrap();
            assert_eq!(current.outcome, SolveOutcome::Converged);
            let p = solver.probe(id, channel, &[(1, None, 0.)]).unwrap();
            assert_eq!((p.dof_without_drive, p.dof_with_drive), (1, 0));
            assert_eq!(p.alternative_joint, None);
            let held = solver.probe(12, Some(Slide), &[]).unwrap();
            assert_eq!(held.dof_without_drive, 0);
            assert_eq!(held.alternative_joint, None);
            assert_eq!(solver.snapshot(), current);
        }
    }
}
