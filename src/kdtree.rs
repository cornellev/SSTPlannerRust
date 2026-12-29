//! 2-D k-d tree over witness positions, for `WitnessMap::nearest_active`.
//!
//! The full state distance is a sum of non-negative terms, one of which is `positionWeight * xy distance`, so the xy
//! distance alone gives a lower bound. The search uses that bound to skip whole branches and still returns the exact
//! nearest point under the full metric (same answer as checking every witness, ties going to the lowest id).
//!
//! Points are only ever appended (witnesses are rebuilt from scratch on `remap`), so a plain insertion-order tree is
//! enough: SST's samples are random, which keeps it reasonably balanced.

const NONE: u32 = u32::MAX;

struct KdNode {
    x: f32,
    y: f32,
    id: usize,
    left: u32,
    right: u32,
}

#[derive(Default)]
pub struct KdTree {
    nodes: Vec<KdNode>,
}

impl KdTree {
    pub fn new() -> Self { KdTree { nodes: Vec::new() } }

    pub fn clear(&mut self) { self.nodes.clear(); }

    pub fn len(&self) -> usize { self.nodes.len() }

    pub fn insert(&mut self, id: usize, x: f32, y: f32) {
        let new = self.nodes.len() as u32;
        self.nodes.push(KdNode { x, y, id, left: NONE, right: NONE });
        if new == 0 { return; }
        let mut cur = 0u32;
        let mut depth = 0;
        loop {
            let n = &self.nodes[cur as usize];
            let go_left = if depth % 2 == 0 { x < n.x } else { y < n.y };
            let next = if go_left { n.left } else { n.right };
            if next == NONE {
                let n = &mut self.nodes[cur as usize];
                if go_left { n.left = new } else { n.right = new }
                return;
            }
            cur = next;
            depth += 1;
        }
    }

    /// The id with the smallest `dist(id)`, where `dist(id) >= scale * xy distance to (x, y)` must hold.
    /// Ties go to the smallest id.
    pub fn nearest(&self, x: f32, y: f32, scale: f32, dist: impl Fn(usize) -> f32) -> Option<usize> {
        if self.nodes.is_empty() { return None; }
        let mut best: Option<(usize, f32)> = None;
        // explicit stack of (node, depth, lower bound on the xy distance to anything under it, squared)
        let mut stack: Vec<(u32, u32, f32)> = Vec::with_capacity(64);
        stack.push((0, 0, 0.0));
        while let Some((i, depth, bound_sq)) = stack.pop() {
            if let Some((_, bd)) = best {
                if scale * bound_sq.sqrt() > bd { continue; }
            }
            let n = &self.nodes[i as usize];
            let d = dist(n.id);
            let better = match best {
                None => true,
                Some((bid, bd)) => d < bd || (d == bd && n.id < bid),
            };
            if better { best = Some((n.id, d)); }

            let diff = if depth % 2 == 0 { x - n.x } else { y - n.y };
            let (near, far) = if diff < 0.0 { (n.left, n.right) } else { (n.right, n.left) };
            // push far first so the near side is searched first
            if far != NONE { stack.push((far, depth + 1, bound_sq.max(diff * diff))); }
            if near != NONE { stack.push((near, depth + 1, bound_sq)); }
        }
        best.map(|(id, _)| id)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // small deterministic RNG so the test needs no crate
    fn lcg(s: &mut u64) -> f32 {
        *s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((*s >> 33) as f32) / (1u64 << 31) as f32
    }

    #[test]
    fn empty_tree_finds_nothing() {
        assert_eq!(KdTree::new().nearest(0.0, 0.0, 1.0, |_| 0.0), None);
    }

    #[test]
    fn matches_brute_force_with_extra_terms() {
        let mut s = 7u64;
        let pts: Vec<(f32, f32, f32)> = (0..3000).map(|_| (lcg(&mut s) * 100.0, lcg(&mut s) * 100.0, lcg(&mut s) * 5.0)).collect();
        let mut kd = KdTree::new();
        for (i, p) in pts.iter().enumerate() { kd.insert(i, p.0, p.1); }
        let w = 0.7; // position weight; the third value is a non-position term added on top
        for _ in 0..500 {
            let (qx, qy, qz) = (lcg(&mut s) * 120.0 - 10.0, lcg(&mut s) * 120.0 - 10.0, lcg(&mut s) * 5.0);
            let dist = |i: usize| { let p = pts[i]; w * ((p.0 - qx).powi(2) + (p.1 - qy).powi(2)).sqrt() + (p.2 - qz).abs() };
            let brute = (0..pts.len()).fold(None, |b: Option<(usize, f32)>, i| {
                let d = dist(i);
                if b.map_or(true, |(_, bd)| d < bd) { Some((i, d)) } else { b }
            }).map(|(i, _)| i);
            assert_eq!(kd.nearest(qx, qy, w, dist), brute);
        }
    }

    #[test]
    fn ties_go_to_the_lowest_id() {
        let mut kd = KdTree::new();
        kd.insert(3, 1.0, 0.0);
        kd.insert(1, -1.0, 0.0);
        kd.insert(2, 0.0, 1.0);
        assert_eq!(kd.nearest(0.0, 0.0, 1.0, |_| 1.0), Some(1));
    }
}
