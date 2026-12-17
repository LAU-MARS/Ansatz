//! A path of parallel hinges and transverse zero-roll sliders preserves
//! the projection of its endpoint separation on the common local normal.
//! This is a finite-motion invariant, independent of the Jacobian rank.
use super::*;
use alloc::collections::VecDeque;

impl CompiledAssembly {
    /// Search only the welded core and only exact axis patterns. An almost
    /// parallel hinge may still have a large lever arm. With N = R_i n,
    /// every eligible edge preserves N and has constant N.(t_j - t_i).
    pub(crate) fn axial_lock(
        &self,
        id: u32,
        axis: Option<Coordinate>,
        locks: &[Boundary],
    ) -> Option<Vec<u32>> {
        let part = &self.components[*self.drivers.get(&id)?];
        let driver = part.core.iter().find(|c| c.id == id)?;
        let (start, end, n) = match (&driver.kind, axis) {
            (
                Kind::Prismatic {
                    a,
                    b,
                    a_axis,
                    b_axis,
                    ..
                },
                None,
            )
            | (
                Kind::Cylindrical {
                    a,
                    b,
                    a_axis,
                    b_axis,
                    ..
                },
                Some(Coordinate::Slide | Coordinate::Rotation),
            ) if a_axis.direction == b_axis.direction => (*a, *b, xyz(a_axis.direction)),
            _ => return None,
        };
        let k = n.iter().position(|x| x.abs() == 1.)?;
        if n.iter().filter(|&&x| x != 0.).count() != 1 {
            return None;
        }
        if axis == Some(Coordinate::Rotation) {
            // A path preserving a second perpendicular direction fixes
            // the relative orientation even if every slide is free.
            return (0..3)
                .filter(|&i| i != k)
                .find_map(|i| path(part, (start, end), id, i, true, locks));
        }
        path(part, (start, end), id, k, false, locks)
    }
}

fn path(
    part: &Component,
    (start, end): (u32, u32),
    id: u32,
    k: usize,
    rotation: bool,
    locks: &[Boundary],
) -> Option<Vec<u32>> {
    let mut links = BTreeMap::<u32, Vec<(u32, u32, bool)>>::new();
    for c in &part.core {
        if c.id == id {
            continue;
        }
        let (a, b, u, v) = match c.kind {
            Kind::Revolute {
                a,
                b,
                a_axis,
                b_axis,
                ..
            }
            | Kind::Cylindrical {
                a,
                b,
                a_axis,
                b_axis,
                ..
            }
            | Kind::Prismatic {
                a,
                b,
                a_axis,
                b_axis,
                ..
            } => (a, b, a_axis.direction, b_axis.direction),
            _ => continue,
        };
        if u != v {
            continue;
        }
        let d = xyz(u);
        let parallel = d[k].abs() == 1. && d.iter().filter(|&&x| x != 0.).count() == 1;
        let transverse = d[k] == 0.;
        let zero = |axis| locks.contains(&(c.id, Some(axis), 0.));
        // One transverse free cylinder can close the path: the driven
        // joint preserves N, so propagation from both ends fixes N on
        // both sides of that cylinder. Two such gaps would be unsound.
        let mut gap = false;
        let preserves = match c.kind {
            Kind::Revolute { .. } => parallel,
            Kind::Prismatic {
                a_ref, b_ref, roll, ..
            } => (rotation || transverse) && a_ref == b_ref && roll.unwrap_or(0.) == 0.,
            Kind::Cylindrical { a_ref, b_ref, .. } => {
                let fixed = zero(Coordinate::Rotation) && a_ref == b_ref;
                gap = transverse && !fixed;
                (parallel && (rotation || zero(Coordinate::Slide)))
                    || (transverse && (fixed || !rotation))
            }
            _ => false,
        };
        if preserves {
            links.entry(a).or_default().push((c.id, b, gap));
            links.entry(b).or_default().push((c.id, a, gap));
        }
    }
    let mut parent = BTreeMap::new();
    let mut queue = VecDeque::new();
    parent.insert((start, false), ((start, false), id));
    queue.push_back((start, false));
    while let Some((node, used)) = queue.pop_front() {
        if node == end {
            let mut path = Vec::new();
            let mut p = (end, used);
            while p != (start, false) {
                let (prev, j) = parent[&p];
                path.push(j);
                p = prev;
            }
            path.reverse();
            return (!path.is_empty()).then_some(path);
        }
        if let Some(edges) = links.get_mut(&node) {
            edges.sort_unstable();
            for &(j, next, gap) in edges.iter() {
                if gap && used {
                    continue;
                }
                let state = (next, used || gap);
                if let alloc::collections::btree_map::Entry::Vacant(e) = parent.entry(state) {
                    e.insert(((node, used), j));
                    queue.push_back(state);
                }
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;
    use Coordinate::{Rotation, Slide};

    fn rig(tilt: f64, double: bool) -> serde_json::Value {
        let bodies: Vec<_> = (1..=4)
            .map(|id| {
                json!({"id":id,"geometry":{"type":"rigid3","pose":{
                    "translation":{"x":0.,"y":0.,"z":0.},"rotation":{"vector":[0.,0.,0.]}
                }}})
            })
            .collect();
        let z = [0., 0., 1.];
        let x = [1., 0., tilt];
        let axial = |id: u32, a: u32, b: u32, kind: &str, [x, y, z]: [f64; 3]| {
            let axis = json!({"origin":{"x":0.,"y":0.,"z":0.},"direction":{"x":x,"y":y,"z":z}});
            json!({"id":id,"kind":{"type":kind,"a":a,"b":b,"a_axis":axis,"b_axis":axis}})
        };
        json!({"model":{
            "entities":bodies, "constraints":[
                {"id":99,"kind":{"type":"fixed","a":1}},
                axial(1,1,2,"cylindrical",z),
                axial(2,2,3,"revolute",z),
                axial(3,4,3,"cylindrical",x),
                if double {axial(4,1,4,"cylindrical",x)} else {axial(4,1,4,"revolute",z)}
            ]
        }})
    }

    fn ring(tilt: f64, double: bool) -> CompiledAssembly {
        CompiledAssembly::compile(serde_json::from_value(rig(tilt, double)).unwrap()).unwrap()
    }

    #[test]
    fn one_transverse_cylinder_preserves_slide_and_locks_its_own_roll() {
        let state = ring(0., false);
        assert_eq!(state.axial_lock(1, Some(Slide), &[]), Some(vec![4, 3, 2]));
        assert_eq!(
            state.axial_lock(3, Some(Rotation), &[]),
            Some(vec![4, 1, 2])
        );
        assert_eq!(state.axial_lock(1, Some(Rotation), &[]), None);
        assert_eq!(state.axial_lock(3, Some(Slide), &[]), None);
    }

    #[test]
    fn near_orthogonality_and_two_free_transverse_cylinders_are_not_proofs() {
        assert_eq!(ring(1e-14, false).axial_lock(1, Some(Slide), &[]), None);
        let state = ring(0., true);
        assert_eq!(state.axial_lock(1, Some(Slide), &[]), None);
        assert_eq!(
            state.axial_lock(1, Some(Slide), &[(3, Some(Rotation), 0.)]),
            Some(vec![4, 3, 2])
        );
    }

    #[test]
    fn rotated_floating_loop_keeps_its_nonzero_slide_and_reference_phase() {
        use crate::tracking::{MotionSession, TrackingStop};
        let mut data = rig(0., false);
        for body in data["model"]["entities"].as_array_mut().unwrap() {
            body["geometry"]["pose"]["rotation"]["vector"] = json!([0.31, -0.17, 0.28]);
        }
        let joints = data["model"]["constraints"].as_array_mut().unwrap();
        joints.remove(0); // No fixed body. Rigid translation and rotation remain free.
        joints[0]["kind"]["b_axis"]["origin"]["z"] = json!(2.);
        joints[1]["kind"]["a_axis"]["origin"]["z"] = json!(3.);
        joints[1]["kind"]["offset"] = json!(3.);
        joints[2]["kind"]["a_ref"] = json!({"x":0.,"y":1.,"z":0.});
        joints[2]["kind"]["b_ref"] = json!({"x":0.,"y":0.,"z":1.});
        for (id, axis, expected) in [(1, Slide, 2.), (3, Rotation, core::f64::consts::FRAC_PI_2)] {
            let mut session =
                MotionSession::compile(serde_json::from_value(data.clone()).unwrap()).unwrap();
            let start = session.coordinate_value(id, axis).unwrap();
            assert!((start - expected).abs() < 1e-12);
            assert!(session.drive_coordinate(id, axis, start).unwrap().reached);
            let pose = session.snapshot();
            let blocked = session.drive_coordinate(id, axis, 0.).unwrap();
            assert_eq!(blocked.stopped, Some(TrackingStop::LockedCoordinate));
            assert!(!blocked.axial_lock_path.is_empty());
            assert!((blocked.applied - start).abs() < 1e-12);
            assert_eq!(session.snapshot(), pose);
        }
    }
}
