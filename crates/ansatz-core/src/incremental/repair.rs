//! Re-solve selected components with temporary boundary equalities. Never
//! rebuild weld frames from a repaired pose or persist the temporary drives.
use super::*;

pub(crate) type Boundary = (u32, Option<Coordinate>, f64);

impl Component {
    pub(super) fn bind(&mut self, (id, axis, target): Boundary) -> Result<(), SolveError> {
        let c = self
            .core
            .iter_mut()
            .chain(self.edges.iter_mut().map(|e| &mut e.joint))
            .find(|c| c.id == id)
            .ok_or_else(|| invalid("Missing limit joint."))?;
        if let Some(axis) = axis {
            if !self
                .drives
                .iter()
                .any(|d| d.id == id && d.coordinate == axis)
            {
                self.drives.push(Drive::new(c, axis, target)?);
            }
        } else {
            // A pre-existing user target always wins. The travel check will
            // reject a conflicting model after this attempt.
            target_mut(c)
                .ok_or_else(|| invalid("Limit requires a scalar joint."))?
                .get_or_insert(target);
        }
        Ok(())
    }
}

impl CompiledAssembly {
    fn affected_limits(&self, active: &[Boundary]) -> BTreeMap<usize, Vec<Boundary>> {
        let mut by_part = BTreeMap::<usize, Vec<Boundary>>::new();
        for &bound in active {
            if let Some(&i) = self.drivers.get(&bound.0) {
                by_part.entry(i).or_default().push(bound);
            }
        }
        by_part
    }

    /// Build a candidate transactionally, then drop all temporary rows and
    /// re-evaluate the physical equations and rank at exactly that pose.
    pub(crate) fn repair_initial(&mut self, active: &[Boundary]) -> Result<bool, SolveError> {
        let mut stats = self.current.stats.clone();
        let mut bodies = self.bodies.clone();
        let mut dirty = vec![false; bodies.len()];
        let mut verified = Vec::new();
        let mut check = self.params;
        check.max_iterations = 0;
        let affected = self.affected_limits(active);
        for (i, bounds) in affected {
            let original = &self.components[i];
            let mut trial = original.clone();
            let mut parts = original.slots.clone();
            parts.extend(original.edges.iter().map(|e| e.child));
            for &slot in &parts {
                bodies[slot] = self.groups.initial[slot];
            }
            // An already valid component outside its travel is bad input.
            // Repairs in unrelated components must never move it.
            let mut source = original.clone();
            source.update(
                &mut Frame {
                    params: check,
                    phases: None,
                    previous: &self.groups.initial,
                    bodies: &mut bodies,
                    dirty: &mut dirty,
                    stats: &mut stats,
                },
                None,
            )?;
            if source.summary.outcome == SolveOutcome::Converged
                && source
                    .edges
                    .iter()
                    .all(|e| e.summary.outcome == SolveOutcome::Converged)
            {
                return Ok(false);
            }
            for bound in bounds {
                trial.bind(bound)?;
            }
            trial.update(
                &mut Frame {
                    params: self.params,
                    phases: None,
                    previous: &self.groups.initial,
                    bodies: &mut bodies,
                    dirty: &mut dirty,
                    stats: &mut stats,
                },
                None,
            )?;
            if trial.summary.outcome != SolveOutcome::Converged
                || trial
                    .edges
                    .iter()
                    .any(|e| e.summary.outcome != SolveOutcome::Converged)
            {
                return Ok(false);
            }
            let previous = bodies.clone();
            let mut part = original.clone();
            part.update(
                &mut Frame {
                    params: check,
                    phases: None,
                    previous: &previous,
                    bodies: &mut bodies,
                    dirty: &mut dirty,
                    stats: &mut stats,
                },
                None,
            )?;
            if part.summary.outcome != SolveOutcome::Converged
                || part
                    .edges
                    .iter()
                    .any(|e| e.summary.outcome != SolveOutcome::Converged)
            {
                return Ok(false);
            }
            verified.push((i, part));
        }
        if verified.is_empty() {
            return Ok(false);
        }
        for (i, part) in verified {
            self.components[i] = part;
        }
        self.current = self.report(&bodies, &dirty, stats)?;
        self.bodies = bodies;
        Ok(true)
    }

    /// Zero-width intervals remove only independent directions. Reuse
    /// component decomposition, and evaluate at the accepted pose only.
    pub(crate) fn dof_with_locks(&self, locks: &[Boundary]) -> Option<u32> {
        if locks.is_empty() {
            return None;
        }
        let mut total = self.current.dof_remaining;
        let mut params = self.params;
        params.max_iterations = 0;
        let mut stats = IncrementalStats::default();
        let mut dirty = vec![false; self.bodies.len()];
        let mut bodies = self.bodies.clone();
        for (i, bounds) in self.affected_limits(locks) {
            let mut part = self.components[i].clone();
            let dof = |part: &Component| {
                part.summary.dof + part.edges.iter().map(|e| e.summary.dof).sum::<u32>()
            };
            let before = dof(&part);
            for bound in bounds {
                part.bind(bound).ok()?;
            }
            part.update(
                &mut Frame {
                    params,
                    phases: None,
                    previous: &self.bodies,
                    bodies: &mut bodies,
                    dirty: &mut dirty,
                    stats: &mut stats,
                },
                None,
            )
            .ok()?;
            if part.summary.outcome != SolveOutcome::Converged
                || part
                    .edges
                    .iter()
                    .any(|e| e.summary.outcome != SolveOutcome::Converged)
            {
                return None;
            }
            total = total.checked_sub(before)?.checked_add(dof(&part))?;
        }
        Some(total)
    }
}
