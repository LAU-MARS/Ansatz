//! Choose independent temporary coordinates for one driven loop. We evaluate
//! the analytic Jacobian once with candidate actuators appended. Only the real
//! constraints determine the tangent space and its column scaling.
use super::{target_mut, Coordinate, Drive, Kind, Model};
use crate::linalg::{equilibrate_columns, right_null_rows};
use alloc::{collections::BTreeMap, vec, vec::Vec};

type Key = (u32, Option<u8>);

/// Return indices into candidates. A probe is strictly advisory. Unexpected
/// rank, unsupported constraints or a failed decomposition disable the hint.
pub(super) fn select(
    model: &Model,
    drives: &[Drive],
    remaining: u32,
    candidates: &[(usize, Option<Coordinate>)],
    skip: usize,
) -> Option<Vec<usize>> {
    let dim = remaining as usize;
    if dim == 0 || dim > candidates.len() {
        return None;
    }
    let mut probe = model.clone();
    if !probe.constraints.iter().all(|c| {
        matches!(
            c.kind,
            Kind::Fixed { .. }
                | Kind::Revolute { .. }
                | Kind::Prismatic { .. }
                | Kind::Cylindrical { .. }
                | Kind::Helical { .. }
                | Kind::Mate { .. }
                | Kind::Spherical { .. }
                | Kind::Coaxial { .. }
        )
    }) {
        return None;
    }
    let mut all = drives.to_vec();
    let mut keys = BTreeMap::<Key, usize>::new();
    for (i, &(index, channel)) in candidates.iter().enumerate() {
        let c = probe.constraints.get_mut(index)?;
        if let Some(axis) = channel {
            if drives.iter().any(|d| d.id == c.id && d.coordinate == axis) {
                return None;
            }
            all.push(Drive::new(c, axis, 0.).ok()?);
        } else if target_mut(c)?.replace(0.).is_some() {
            return None;
        }
        if keys
            .insert((c.id, channel.map(|axis| axis as u8)), i)
            .is_some()
        {
            return None;
        }
    }
    // Stable IDs, never source positions, decide the pivot order in a tie.
    probe.entities.sort_unstable_by_key(|e| e.id);
    probe.constraints.sort_unstable_by_key(|c| c.id);
    all.sort_by_key(|d| (d.id, d.coordinate as u8));
    let jac = crate::assembly::drive_jacobian(&probe, &all).ok()?;
    let n = jac.cols;
    if n == 0 || dim > n {
        return None;
    }
    let mut passive = vec![false; jac.data.len() / n];
    let mut options = Vec::with_capacity(candidates.len());
    for (id, channel, row) in jac.actuators {
        if let Some(&i) = keys.get(&(id, channel.map(|axis| axis as u8))) {
            passive[row] = true;
            options.push((i, &jac.data[row * n..(row + 1) * n]));
        }
    }
    if options.len() != candidates.len() {
        return None;
    }
    let mut real = Vec::with_capacity(jac.data.len() - n * options.len());
    for (row, &temporary) in jac.data.chunks_exact(n).zip(&passive) {
        if !temporary {
            real.extend_from_slice(row);
        }
    }
    let m = real.len() / n;
    let (scaled, divisors) = equilibrate_columns(&real, m, n).ok()?;
    let null = right_null_rows(&scaled, m, n).ok()?;
    if null.len() / n != dim {
        return None;
    }
    let mut projections = Vec::with_capacity(options.len());
    for &(_, row) in &options {
        let mut v = Vec::with_capacity(dim);
        for z in null.chunks_exact(n) {
            let x: f64 = row
                .iter()
                .zip(&divisors)
                .zip(z)
                .map(|((&a, &b), &c)| (a / b) * c)
                .sum();
            if !x.is_finite() {
                return None;
            }
            v.push(x);
        }
        projections.push(v);
    }
    let chosen = pivots(&projections, dim, skip)?;
    Some(chosen.into_iter().map(|i| options[i].0).collect())
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

fn remove(rows: &mut [Vec<f64>], pivot: usize, cutoff: f64) -> Option<()> {
    let norm = libm::sqrt(dot(&rows[pivot], &rows[pivot]));
    if !norm.is_finite() || norm <= cutoff {
        return None;
    }
    let mut axis = rows[pivot].clone();
    for x in &mut axis {
        *x /= norm;
    }
    for v in rows.iter_mut() {
        // Reorthogonalize so a dependent row cannot win a later pivot.
        for _ in 0..2 {
            let t = dot(v, &axis);
            for (x, y) in v.iter_mut().zip(&axis) {
                *x -= t * y;
            }
        }
    }
    rows[pivot].fill(0.);
    Some(())
}

/// Row-pivoted Gram-Schmidt in the small null space. Alternatives exchange
/// one primary pivot, trying the best replacement for each slot first. Each
/// replacement must still span the complete remaining tangent space.
fn pivots(projected: &[Vec<f64>], dim: usize, skip: usize) -> Option<Vec<usize>> {
    let mut residual = projected.to_vec();
    let max = residual.iter().map(|v| dot(v, v)).fold(0.0, f64::max);
    let cutoff = 1e-10 * libm::sqrt(max).max(1.);
    let mut primary = Vec::with_capacity(dim);
    for _ in 0..dim {
        let mut best = 0.;
        let mut pivot = 0;
        for (i, v) in residual.iter().enumerate() {
            let score = dot(v, v);
            if score > best * (1. + 1e-12) {
                best = score;
                pivot = i;
            }
        }
        remove(&mut residual, pivot, cutoff)?;
        primary.push(pivot);
    }
    if skip == 0 {
        return Some(primary);
    }
    let mut alternatives = Vec::new();
    for (slot, &excluded) in primary.iter().enumerate() {
        residual.clone_from_slice(projected);
        for &pivot in &primary {
            if pivot != excluded {
                remove(&mut residual, pivot, cutoff)?;
            }
        }
        let mut choices: Vec<_> = residual
            .iter()
            .enumerate()
            .map(|(i, v)| (i, dot(v, v)))
            .filter(|&(i, s)| i != excluded && s.is_finite() && s > cutoff * cutoff)
            .collect();
        choices.sort_by(|a, b| b.1.total_cmp(&a.1));
        for (order, &(i, _)) in choices.iter().take(skip).enumerate() {
            alternatives.push((order, slot, i));
        }
    }
    alternatives.sort_unstable();
    let &(_, slot, i) = alternatives.get(skip - 1)?;
    primary[slot] = i;
    Some(primary)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::{json, Value};

    fn rig(joints: Vec<Value>) -> Model {
        let entities: Vec<_> = (1..=3)
            .map(|id| {
                json!({"id":id,"geometry":{"type":"rigid3","pose":{
                    "translation":{"x":0.,"y":0.,"z":0.},
                    "rotation":{"vector":[0.,0.,0.]}
                }}})
            })
            .collect();
        let mut constraints = vec![json!({"id":100,"kind":{"type":"fixed","a":1}})];
        constraints.extend(joints);
        serde_json::from_value(json!({"entities":entities,"constraints":constraints})).unwrap()
    }

    fn axial(id: u32, b: u32, kind: &str) -> Value {
        let axis = json!({"origin":{"x":0.,"y":0.,"z":0.},"direction":{"x":0.,"y":0.,"z":1.}});
        json!({"id":id,"kind":{"type":kind,"a":1,"b":b,"a_axis":axis,"b_axis":axis}})
    }

    #[test]
    fn more_than_eight_dependent_rows_before_the_two_free_axes() {
        let mut joints: Vec<_> = (1..=10).map(|id| axial(id, 2, "revolute")).collect();
        joints[0]["kind"]["drive"] = json!(0.7);
        joints.push(axial(11, 3, "cylindrical"));
        let model = rig(joints);
        let mut options: Vec<_> = (2..=10).map(|i| (i, None)).collect();
        options.extend([
            (11, Some(Coordinate::Slide)),
            (11, Some(Coordinate::Rotation)),
        ]);
        let mut picks = select(&model, &[], 2, &options, 0).unwrap();
        picks.sort_unstable();
        assert_eq!(picks, [9, 10]);
        assert_eq!(select(&model, &[], 2, &options, 1), None);
        assert_eq!(select(&model, &[], 1, &options, 0), None);
        assert_eq!(select(&model, &[], 2, &options[..9], 0), None);
        assert_eq!(
            select(
                &model,
                &[],
                2,
                &[(1, None), (11, Some(Coordinate::Slide))],
                0
            ),
            None
        );
    }

    #[test]
    fn named_drive_preserves_independent_ball_and_slider_coordinates() {
        let p = json!({"x":0.,"y":0.,"z":0.});
        let model = rig(vec![
            json!({"id":9,"kind":{"type":"spherical","a":1,"b":2,"a_point":p,"b_point":p}}),
            axial(10, 3, "prismatic"),
        ]);
        let d = Drive::new(&model.constraints[1], Coordinate::Rx, 0.5).unwrap();
        let options = [
            (1, Some(Coordinate::Ry)),
            (1, Some(Coordinate::Rz)),
            (2, None),
        ];
        let mut picks = select(&model, &[d], 3, &options, 0).unwrap();
        picks.sort_unstable();
        assert_eq!(picks, [0, 1, 2]);
        let mut repeated = options;
        repeated[0].1 = Some(Coordinate::Rx);
        assert_eq!(select(&model, &[d], 3, &repeated, 0), None);
    }

    #[test]
    fn pivot_order_and_distinct_alternatives_follow_ids() {
        let mut model = rig((1..=5)
            .map(|id| axial(id, if id < 5 { 2 } else { 3 }, "prismatic"))
            .collect());
        *target_mut(&mut model.constraints[5]).unwrap() = Some(0.3);
        for _ in 0..2 {
            let options: Vec<_> = model
                .constraints
                .iter()
                .enumerate()
                .filter_map(|(index, c)| (c.id < 5).then_some((index, None)))
                .collect();
            for i in 0..4 {
                let picks = select(&model, &[], 1, &options, i).unwrap();
                assert_eq!(picks.len(), 1);
                assert_eq!(model.constraints[options[picks[0]].0].id, i as u32 + 1);
            }
            assert_eq!(select(&model, &[], 1, &options, 4), None);
            model.entities.reverse();
            model.constraints.reverse();
        }
    }
}
