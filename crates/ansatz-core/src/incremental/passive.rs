//! A temporary basis selects a pose on an underconstrained loop. Every
//! candidate is checked a second time with only the real user drives.
use super::*;

#[derive(Debug, Clone, Copy)]
pub(super) struct Hold {
    pub(super) index: usize,
    pub(super) channel: Option<Coordinate>,
    pub(super) value: f64,
}

fn solve_core(
    model: &Model,
    phases: Option<&BTreeMap<u32, f64>>,
    drives: &[Drive],
) -> Result<SolveReport, SolveError> {
    crate::assembly::solve_component(model, phases, drives)
}

impl Component {
    pub(super) fn options(&self, previous: &[Entity]) -> Vec<Hold> {
        use Coordinate::*;
        let mut choices = Vec::new();
        for (index, c) in self.core.iter().enumerate() {
            let channels: &[Coordinate] = match &c.kind {
                Kind::Revolute { drive: None, .. } | Kind::Prismatic { drive: None, .. } => {
                    if let Some(j) = self.summary.joints.iter().find(|j| j.constraint_id == c.id) {
                        choices.push(Hold {
                            index,
                            channel: None,
                            value: j.value,
                        });
                    }
                    continue;
                }
                Kind::Cylindrical { .. } => &[Rotation, Slide],
                Kind::Helical { .. } if !self.drives.iter().any(|d| d.id == c.id) => &[Slide],
                Kind::Spherical { .. } => &[Rx, Ry, Rz],
                Kind::Mate { .. } => &[U, V, Rotation],
                _ => continue,
            };
            for &channel in channels {
                if self
                    .drives
                    .iter()
                    .any(|d| d.id == c.id && d.coordinate == channel)
                {
                    continue;
                }
                let Ok(d) = Drive::new(c, channel, 0.) else {
                    continue;
                };
                let body = |id| previous.iter().find(|e| e.id == id).copied().map(pose);
                if let (Some(a), Some(b)) = (body(d.a), body(d.b)) {
                    if let Ok(state) = d.state(a, b) {
                        choices.push(Hold {
                            index,
                            channel: Some(channel),
                            value: state.value,
                        });
                    }
                }
            }
        }
        choices.sort_by_key(|h| self.core[h.index].id);
        choices
    }

    fn held_candidate(
        &self,
        model: &Model,
        holds: &[Hold],
        frame: &mut Frame<'_>,
    ) -> Option<SolveReport> {
        let mut trial = model.clone();
        let mut drives = self.drives.clone();
        for h in holds {
            let c = &mut trial.constraints[h.index];
            if let Some(channel) = h.channel {
                drives.push(Drive::new(c, channel, h.value).ok()?);
            } else {
                *target_mut(c)? = Some(h.value);
            }
        }
        // A tiny residual near redundant axes can change the measured rank.
        // Polish only temporary trials, never move an already-satisfied pose.
        let tol = trial.params.tolerance;
        let mut r = solve_core(&trial, frame.phases, &drives).ok()?;
        if r.outcome == SolveOutcome::Converged && r.diagnostics.iterations > 0 && tol > 1e-10 {
            trial.params.tolerance = (tol * 0.1).max(1e-10);
            trial.params.max_iterations = trial
                .params
                .max_iterations
                .saturating_sub(r.diagnostics.iterations)
                .min(10);
            trial.entities.clone_from(&r.entities);
            if let Ok(polished) = solve_core(&trial, frame.phases, &drives) {
                frame.stats.iterations = frame
                    .stats
                    .iterations
                    .saturating_add(polished.diagnostics.iterations);
                if polished.outcome == SolveOutcome::Converged
                    && polished.diagnostics.dof_remaining == 0
                {
                    r.entities = polished.entities;
                    r.diagnostics.dof_remaining = 0;
                }
            }
            trial.params.tolerance = tol;
        }
        frame.stats.iterations = frame
            .stats
            .iterations
            .saturating_add(r.diagnostics.iterations);
        if r.outcome != SolveOutcome::Converged || r.diagnostics.dof_remaining != 0 {
            return None;
        }
        trial.entities = r.entities;
        trial.constraints.clone_from(&model.constraints);
        trial.params.max_iterations = 0;
        let verified = solve_core(&trial, frame.phases, &self.drives).ok()?;
        // A singular starting pose can lose an instantaneous freedom. Allow
        // redundant holds if the original equations and all real drives pass.
        (verified.outcome == SolveOutcome::Converged
            && verified.diagnostics.dof_remaining as usize <= holds.len())
        .then_some(verified)
    }

    pub(super) fn solve_loop(
        &mut self,
        model: &Model,
        edit: Edit,
        frame: &mut Frame<'_>,
    ) -> Result<SolveReport, SolveError> {
        // A previously accepted pose is a warm start only. Rebuild every
        // equation (including persistent drives and transmission phases).
        if edit.seeded {
            let mut verify = model.clone();
            verify.params.max_iterations = 0;
            if let Ok(r) = solve_core(&verify, frame.phases, &self.drives) {
                if r.outcome == SolveOutcome::Converged {
                    self.passive = None;
                    return Ok(r);
                }
            }
        }
        // Count only this core, before any followers or unrelated assemblies.
        let remaining = self.summary.dof.saturating_sub(u32::from(edit.added));
        // Extra instantaneous mobility near a singularity does not warrant
        // introducing arbitrary new holds on the incoming branch.
        let regular = *self.regular_dof.get_or_insert(remaining);
        if remaining <= regular
            && (remaining > 0 || self.passive.is_some())
            && self
                .core
                .iter()
                .any(|c| matches!(c.kind, Kind::Fixed { .. }))
        {
            let cached = self.passive.take();
            if let Some(holds) = &cached {
                if holds.len() >= remaining as usize {
                    if let Some(r) = self.held_candidate(model, holds, frame) {
                        self.passive = cached;
                        return Ok(r);
                    }
                }
            }
            // A geometric prediction may already be at the next target.
            // Measure the gauge and its rank at the last accepted pose.
            let mut base = model.clone();
            base.entities = self.slots.iter().map(|&i| frame.previous[i]).collect();
            let options = self.options(&base.entities);
            let keys: Vec<_> = options.iter().map(|h| (h.index, h.channel)).collect();
            if keys.len() >= remaining as usize {
                for skip in 0..4 {
                    let Some(indices) = basis::select(&base, &self.drives, remaining, &keys, skip)
                    else {
                        break;
                    };
                    let holds: Vec<_> = indices.into_iter().map(|i| options[i]).collect();
                    if cached.as_ref().is_some_and(|old| {
                        old.iter()
                            .map(|h| (h.index, h.channel))
                            .eq(holds.iter().map(|h| (h.index, h.channel)))
                    }) {
                        continue;
                    }
                    if let Some(r) = self.held_candidate(model, &holds, frame) {
                        self.passive = Some(holds);
                        return Ok(r);
                    }
                }
            }
        } else {
            self.passive = None;
        }
        // A preference must never make a valid user edit infeasible.
        solve_core(model, frame.phases, &self.drives)
    }
}
