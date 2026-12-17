//! Reversal seeds for one uninterrupted drive. Only accepted coupled poses
//! are kept, never solver reports, limits, or mutable component state.
use super::{Key, MAX_STEPS};
use crate::Pose3;
use alloc::{
    collections::{BTreeMap, VecDeque},
    vec::Vec,
};

type Seed = BTreeMap<usize, Pose3>;
const MAX_POSES: usize = 65_536;

#[derive(Default)]
pub(super) struct History {
    key: Option<Key>,
    old: VecDeque<(f64, Seed)>,
    poses: usize,
}

impl History {
    pub(super) fn same_drive(&self, key: Key) -> bool {
        self.key == Some(key)
    }
    // Keep previously travelled substeps when reversing. A partial reversal
    // can stop between two samples. Subdivide any new travel as usual.
    pub(super) fn targets(&self, key: Key, start: f64, goal: f64, step: f64, tol: f64) -> Vec<f64> {
        let mut from = start;
        let mut path = Vec::new();
        if self.key == Some(key) {
            for &(v, _) in self.old.iter().rev() {
                if (v - from) * (goal - from) <= 0. || (v - from).abs() > step + tol {
                    break;
                }
                if (v - goal).abs() <= tol {
                    path.push(goal);
                    return path;
                }
                if (v - from).abs() > (goal - from).abs() {
                    break;
                }
                path.push(v);
                from = v;
            }
        }
        let count = libm::ceil((goal - from).abs() / step).max(1.) as u32;
        for i in 1..count {
            path.push(from + (goal - from) * (i as f64 / count as f64));
        }
        path.push(goal);
        path
    }

    pub(super) fn prediction(&self, key: Key, from: f64, to: f64, tol: f64) -> Option<&Seed> {
        let (v, seed) = self.old.back()?;
        (self.key == Some(key) && (*v - from) * (to - from) > 0. && (*v - to).abs() <= tol)
            .then_some(seed)
    }

    pub(super) fn accepted(
        &mut self,
        key: Key,
        from: f64,
        to: f64,
        previous: Option<Seed>,
        tol: f64,
    ) {
        if self.key != Some(key) {
            self.old.clear();
            self.poses = 0;
            self.key = Some(key);
        }
        let Some(seed) = previous else {
            return;
        };
        if from == to || seed.len() > MAX_POSES {
            return;
        }
        while let Some(&(v, _)) = self.old.back() {
            if (v - from) * (to - from) <= 0. {
                break;
            }
            if (v - from).abs() > (to - from).abs() + tol {
                return;
            }
            self.poses -= self.old.pop_back().unwrap().1.len();
            if (to - v).abs() <= tol {
                return;
            }
        }
        self.poses += seed.len();
        self.old.push_back((from, seed));
        while self.poses > MAX_POSES || self.old.len() > MAX_STEPS as usize {
            self.poses -= self.old.pop_front().unwrap().1.len();
        }
    }
}
