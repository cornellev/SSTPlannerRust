use rand::{Rng, RngExt};
use crate::graph::{Node, Tree};
use crate::grid::DistanceField;
use crate::params::VehicleParams;
use crate::propogate::{propagate, Control};
use crate::sampler::{random_control, random_state, SamplerParams};
use crate::state::State;
use crate::state_distance::DistanceWeights;
use crate::witness::WitnessMap;
use crate::grid_goal::GoalGrid;
use crate::moves::{self, MoveWeights};
use crate::blocked::BBox;

//Are we sampling the entire map or just a disk
#[derive(Debug, Clone, Copy)]
pub enum SampleRegion {
    WholeMap,
    Disk { center: (f32, f32), radius: f32 },
}
pub struct Planner {
    pub tree: Tree,
    pub witnesses: WitnessMap,
    pub params: VehicleParams,
    pub sampler: SamplerParams,
    pub goal: (f32, f32),
    pub goal_radius: f32,   // epsilon ball, we are almsot there
    pub goal_bias: f32,     // We want to make it a bit more likely that the sample is literally in the target
    pub region: SampleRegion,
    pub goal_grid: Option<GoalGrid>,
    pub frontier: Option<(usize, f32)>,
    pub frontier_prob:f32,
    pub stuck_prob: f32, 
    pub frontier_radius: f32,
    pub last_improvement:usize,//LAst iter when frontier actually advances
    pub iter_count: usize,//Total iters so far
    pub last_good_h:f32,
    pub moves: MoveWeights, //prob of the blooming moves defauly is 0 all whicvh is normal SST
    /// Extra cost for every switch between driving forward and reversing (a cusp). 0 = plain time cost.
    pub cusp_penalty: f32,
    /// Extra cost per second spent reversing (1.0 = reversing counts double). 0 = plain time cost.
    pub reverse_penalty: f32,


}

impl Planner {
    pub fn new(start: State, goal: (f32, f32), params: VehicleParams) -> Self {
        let root = Node {
            state: start,
            parent: None,
            cost: 0.0,//Starting state
            time: 0.0,
            control: Control { accel: 0.0, steer_rate: 0.0, frames: 1 },//lowkirk not useful 
            active: true,
        };
        let tree = Tree::new(root);
        let weights = DistanceWeights {
            rotWeight: 0.5,
            positionWeight: 1.0,
            speedWeight: 0.5,
            steeringWeight: 0.1,
        };
        let delta_s = 0.3;    // Read sst paper 
        let delta_bn = 0.6;   // read sst

        let mut witnesses = WitnessMap::new(delta_bn / weights.positionWeight, delta_s, delta_bn, weights);
        witnesses.registerRoot(&tree);
        Planner {
            tree,
            witnesses,
            params,
            sampler: SamplerParams::default(),
            goal,
            goal_radius: 0.5,
            goal_bias: 0.1,
            region: SampleRegion::WholeMap,
            goal_grid: None,
            frontier: None,
            frontier_prob: 0.8,
            stuck_prob: 0.5,
            frontier_radius: 10.0,
            last_improvement: 0,
            iter_count: 0,
            moves: MoveWeights::default(),
            cusp_penalty: 0.0,
            reverse_penalty: 0.0,
            last_good_h: f32::MAX,

            
        }
    }
    // a single iteration of SST which returns true if the tree grew
    pub fn iterate<R: Rng>(&mut self, sdf: &DistanceField, rng: &mut R) -> bool {
        self.iter_count+=1;
        let stalled = self.iter_count - self.last_improvement > 15000;
        let prob = if stalled { self.stuck_prob } else { self.frontier_prob };
        let use_frontier = self.frontier.is_some() && rng.random::<f32>() < prob;

        let sample = if use_frontier {
        let (i, _) = self.frontier.unwrap();
        let s = self.tree.nodes[i].state;
        random_state((s.x, s.y), self.frontier_radius, sdf, &self.params, rng)
        } else if rng.random::<f32>() < self.goal_bias {
        State { x: self.goal.0, y: self.goal.1, heading: 0.0, speed: 0.0, steering: 0.0 }//Only x and y matter for this sample
        } else {
            let (center, radius) = match self.region {
            SampleRegion::WholeMap => map_disk(sdf),
            SampleRegion::Disk { center, radius } => (center, radius),
            };
            random_state(center, radius, sdf, &self.params, rng)
        };

        let parent0 = self.witnesses.best_near(&self.tree, &sample)
            .unwrap_or_else(|| self.witnesses.nearest_active(&sample).unwrap());
        let chain = match moves::pick(&self.moves, rng){
            Some(m) => moves::run(m, &self.tree.nodes[parent0].state, sdf, &self.params, &[], 4.0, rng),
            None => None,
        };

        let (parent, ctrl, edge) = match chain {
            Some(ch) => {
                let mut parent = parent0;
                for (c, e) in ch.pre {                       // the "straighten the wheel" edge becomes a plain tree node
                    let pn = self.tree.nodes[parent];
                    parent = self.tree.add_node(Node {
                        state: e.end, parent: Some(parent), cost: pn.cost + e.cost + self.direction_cost(parent, &e),
                        time: pn.time + e.time, control: c, active: false,
                    });
                }
                (parent, ch.last.0, ch.last.1)               // the final edge egts added to tree
            }
            None => {
                let chosen = self.tree.nodes[parent0];
                let warm = chosen.state.speed.abs() < 0.1;
                let ctrl = random_control(&chosen.state, &self.params, &self.sampler, rng, warm);
                match propagate(&chosen.state, &ctrl, sdf, &self.params) {
                    Some(e) => (parent0, ctrl, e),
                    None => return false,
                }
            }
        };
let chosenNode = self.tree.nodes[parent];

        // Create the new node from the resul
        let node = Node {
            state: edge.end,
            parent: Some(parent),
            cost: chosenNode.cost + edge.cost + self.direction_cost(parent, &edge),
            time: chosenNode.time + edge.time,
            control: ctrl,
            active: true,
        };
        //Try to add to witness map
         let grew = self.witnesses.try_add(&mut self.tree, node).is_some();
         if grew{
            self.note_frontier();
         }
         grew
    }

    /// Driving direction at node `i`: +1 forward, -1 reverse, 0 unknown. A node that is (nearly) stopped takes the
    /// direction of the closest ancestor that was moving.
    fn travel_dir(&self, mut i: usize) -> f32 {
        for _ in 0..20 {
            let v = self.tree.nodes[i].state.speed;
            if v.abs() > 0.05 { return v.signum(); }
            match self.tree.nodes[i].parent { Some(p) => i = p, None => return 0.0 }
        }
        0.0
    }

    /// The extra cost of adding `edge` after node `parent`: reversing time and a forward/reverse switch.
    fn direction_cost(&self, parent: usize, edge: &crate::propogate::Edge) -> f32 {
        if self.cusp_penalty == 0.0 && self.reverse_penalty == 0.0 { return 0.0; }
        let mean = (self.tree.nodes[parent].state.speed + edge.end.speed) / 2.0;
        if mean.abs() < 0.02 { return 0.0; }
        let dir = mean.signum();
        let mut extra = 0.0;
        if dir < 0.0 { extra += self.reverse_penalty * edge.time; }
        let before = self.travel_dir(parent);
        if before != 0.0 && before != dir { extra += self.cusp_penalty; }
        extra
    }

    // Cheapest active node within goal_radius of the goal.
    pub fn best_goal_node(&self) -> Option<usize> {
        let mut best: Option<usize> = None;
        for (i, n) in self.tree.nodes.iter().enumerate() {
            if !n.active { continue; }
            let dx = n.state.x - self.goal.0;
            let dy = n.state.y - self.goal.1;
            if (dx * dx + dy * dy).sqrt() > self.goal_radius { continue; }
            let better = match best {
                None => true,
                Some(b) => n.cost < self.tree.nodes[b].cost,
            };
            if better { best = Some(i); }
        }
        best
}
    pub fn swap_goal_grid(&mut self, g: GoalGrid){
        self.goal_grid = Some(g);
        self.recompute_frontier();
    }

    // Node indices from the root to `idx`.
    pub fn extract_path(&self, idx: usize) -> Vec<usize> {
        let mut path = self.tree.path_to_root(idx);
        path.reverse();
        path
    }

    pub fn focus(&mut self, center: (f32, f32), radius: f32) {
        self.region = SampleRegion::Disk { center, radius };
    }

    pub fn sample_whole_map(&mut self) {
        self.region = SampleRegion::WholeMap;
    }

    pub fn enable_frontier(&mut self, sdf: &DistanceField){//Defines the goal_grid object for this planner

        
let grid = GoalGrid::new(sdf, self.goal, 0.5, 0.55);
let s = self.tree.nodes[0].state; //Root node coords in world coords
let h = grid.at(s.x, s.y).unwrap_or(f32::INFINITY);
self.last_good_h = h;

self.goal_grid = Some(grid);
if h.is_finite(){
self.frontier = Some((0, h));}

    }
//Call every time a new node is added if we are using frontier mode
fn note_frontier(&mut self) {
    let i = self.tree.len() - 1;//The new node in tree
    let s = self.tree.nodes[i].state;
    let Some(g) = &self.goal_grid else { return };
    let Some(h) = g.at(s.x, s.y).filter(|h| h.is_finite()) else { return };//Get coords in terms of djikstra's grid
    match self.frontier {
        Some((_, fh)) if h >= fh => {}
        _ => self.frontier = Some((i, h)),
        }
    if h < self.last_good_h - 1.0 {//I count real improvements as 1 better than some old best
        self.last_good_h = h;
        self.last_improvement = self.iter_count;
    }

}//Use the new SDF to recompute the current frontier 
    fn recompute_frontier(&mut self){
        self.frontier = None;
        let Some(g) = &self.goal_grid else {return };//Can't compute if no goal grid
        let mut best: Option<(usize, f32)> =None;
        for(i,n) in self.tree.nodes.iter().enumerate(){
            let Some(h) = g.at(n.state.x, n.state.y).filter(|h| h.is_finite())else {continue};
                if best.map_or(true, |(_, bh)|h<bh){
                    best = Some((i,h));
                }
            
        }
        self.frontier = best;
        if let Some((_, h)) = best{
            self.last_good_h = h;
            self.last_improvement = self.iter_count;
        }
    }

    /// Delete every node with keep[i] == false and renumber the rest.
    /// A kept node's parent must also be kept, except the node that becomes the new root (parent set to None first).
    pub fn compact(&mut self, keep: &[bool]) {
        let mut new_index: Vec<Option<usize>> = vec![None; self.tree.nodes.len()];
        let mut nodes = Vec::with_capacity(self.tree.nodes.len());
        for (i, n) in self.tree.nodes.iter().enumerate() {
            if !keep[i] { continue; }
            new_index[i] = Some(nodes.len());
            let mut n = *n;
            n.parent = n.parent.map(|p| new_index[p].expect("kept node's parent was deleted"));
            nodes.push(n);
        }
        assert!(!nodes.is_empty() && nodes[0].parent.is_none(), "the first kept node must be the root");
        self.tree.nodes = nodes;
        self.witnesses.remap(&new_index);
        self.tree.nodes[0].active = true;
        // the root always needs a witness, otherwise nearest_active can find nothing
        if !self.witnesses.witnesses.iter().any(|w| w.rep == 0) {
            self.witnesses.registerRoot(&self.tree);
        }
        // same goal grid, so keep the progress record: rerooting every second must not reset the stuck timer
        let (h, it) = (self.last_good_h, self.last_improvement);
        self.recompute_frontier();
        self.last_good_h = h;
        self.last_improvement = it;
    }

    /// Delete nodes whose edge no longer fits the new map, plus all their descendants.
    /// `area` is the box around newly lethal cells (None = nothing new, do nothing). Returns how many were deleted.
    pub fn invalidate(&mut self, sdf: &DistanceField, area: Option<&BBox>) -> usize {
        let Some(bb) = area else { return 0 };
        let m = self.params.reach_from_axle() + 1.0;   // car reach + slack for curved edges
        let n = self.tree.nodes.len();
        let mut keep = vec![true; n];
        for i in 1..n {
            let node = self.tree.nodes[i];
            let p = node.parent.unwrap();
            if !keep[p] { keep[i] = false; continue; }            // parent deleted -> child goes too
            let ps = self.tree.nodes[p].state;
            if edge_near(&ps, &node.state, bb, m)
                && propagate(&ps, &node.control, sdf, &self.params).is_none() {
                keep[i] = false;
            }
        }
        let dead = keep.iter().filter(|k| !**k).count();
        if dead > 0 { self.compact(&keep); }
        dead
    }

    /// Make `new_root` the root (the car has reached it): keep only it and its descendants.
    /// Costs and times are shifted so the new root has cost 0 and time 0.
    pub fn reroot(&mut self, new_root: usize) {
        if new_root == 0 { return; }
        let n = self.tree.nodes.len();
        let mut keep = vec![false; n];
        keep[new_root] = true;
        for i in new_root + 1..n {                                // children always come after their parent
            if let Some(p) = self.tree.nodes[i].parent { if keep[p] { keep[i] = true; } }
        }
        let (c0, t0) = (self.tree.nodes[new_root].cost, self.tree.nodes[new_root].time);
        self.tree.nodes[new_root].parent = None;
        for i in new_root..n {
            if keep[i] { self.tree.nodes[i].cost -= c0; self.tree.nodes[i].time -= t0; }
        }
        self.compact(&keep);
    }




    
}

/// Does the straight line between two states, grown by `m` metres, touch the box?
fn edge_near(a: &State, b: &State, bb: &BBox, m: f32) -> bool {
    a.x.min(b.x) - m <= bb.x1 && a.x.max(b.x) + m >= bb.x0 &&
    a.y.min(b.y) - m <= bb.y1 && a.y.max(b.y) + m >= bb.y0
}

//The most brain dead way to make sure the disk covers entire map
fn map_disk(sdf: &DistanceField) -> ((f32, f32), f32) {
    let w = sdf.width as f32 * sdf.resolution;
    let h = sdf.height as f32 * sdf.resolution;
    ((sdf.origin_x + w / 2.0, sdf.origin_y + h / 2.0), (w * w + h * h).sqrt() / 2.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grid::{Grid, FREE, OCCUPIED};
    use rand::rngs::StdRng;
    use rand::SeedableRng;

    // 20 m x 20 m, 0.1 m cells, all free (the map border still counts as a wall)
    fn open_grid() -> Grid {
        let mut g = Grid::new(200, 200, 0.1, 0.0, 0.0);
        for r in 0..200 {
            for c in 0..200 {
                g.set(c, r, FREE);
            }
        }
        g
    }

    fn start() -> State {
        State { x: 2.0, y: 10.0, heading: 0.0, speed: 0.0, steering: 0.0 }
    }

    fn planner() -> Planner {
        Planner::new(start(), (17.0, 10.0), VehicleParams::default())
    }

    fn run(p: &mut Planner, sdf: &DistanceField, iters: usize, seed: u64) {
        let mut rng = StdRng::seed_from_u64(seed);
        for _ in 0..iters {
            p.iterate(sdf, &mut rng);
        }
    }

    #[test]
    fn new_planner_has_only_the_root() {
        let p = planner();
        assert_eq!(p.tree.len(), 1);
        assert_eq!(p.tree.nodes[0].parent, None);
        assert_eq!(p.witnesses.witnesses.len(), 1);
    }

    #[test]
    fn no_goal_node_before_any_search() {
        assert_eq!(planner().best_goal_node(), None);
    }

    #[test]
    fn iterate_grows_the_tree_on_an_open_map() {
        let sdf = open_grid().to_distance_field(OCCUPIED, 2.0, true);
        let mut p = planner();
        run(&mut p, &sdf, 500, 1);
        assert!(p.tree.len() > 1, "tree never grew");
    }

    #[test]
    fn iterate_returns_true_exactly_when_the_tree_grows() {
        let sdf = open_grid().to_distance_field(OCCUPIED, 2.0, true);
        let mut p = planner();
        let mut rng = StdRng::seed_from_u64(2);
        for _ in 0..300 {
            let before = p.tree.len();
            let grew = p.iterate(&sdf, &mut rng);
            assert_eq!(grew, p.tree.len() == before + 1);
        }
    }

    #[test]
    fn every_node_is_collision_free() {
        let mut g = open_grid();
        for r in 60..140 {
            g.set(100, r, OCCUPIED);
        }
        let sdf = g.to_distance_field(OCCUPIED, 2.0, true);
        let mut p = planner();
        run(&mut p, &sdf, 2000, 3);
        for (i, n) in p.tree.nodes.iter().enumerate() {
            assert!(
                sdf.pose_clear(&p.params, n.state.x, n.state.y, n.state.heading).is_some(),
                "node {i} at ({}, {}) collides", n.state.x, n.state.y
            );
        }
    }

    #[test]
    fn parents_come_before_children_and_costs_never_decrease() {
        let sdf = open_grid().to_distance_field(OCCUPIED, 2.0, true);
        let mut p = planner();
        run(&mut p, &sdf, 1000, 4);
        for (i, n) in p.tree.nodes.iter().enumerate().skip(1) {
            let parent = n.parent.expect("non-root node without a parent");
            assert!(parent < i, "node {i} has parent {parent}");
            assert!(n.cost >= p.tree.nodes[parent].cost);
            assert!(n.time > p.tree.nodes[parent].time);
        }
    }

    #[test]
    fn same_seed_gives_the_same_tree() {
        let sdf = open_grid().to_distance_field(OCCUPIED, 2.0, true);
        let mut a = planner();
        let mut b = planner();
        run(&mut a, &sdf, 500, 5);
        run(&mut b, &sdf, 500, 5);
        assert_eq!(a.tree.len(), b.tree.len());
        assert_eq!(a.tree.nodes.last().unwrap().state, b.tree.nodes.last().unwrap().state);
    }

    #[test]
    fn finds_the_goal_on_an_open_map() {
        let sdf = open_grid().to_distance_field(OCCUPIED, 2.0, true);
        let mut p = planner();
        let mut rng = StdRng::seed_from_u64(6);
        for _ in 0..30000 {
            p.iterate(&sdf, &mut rng);
            if p.best_goal_node().is_some() {
                break;
            }
        }
        let goal = p.best_goal_node().expect("goal not reached in 30000 iterations");
        let n = p.tree.nodes[goal];
        assert!(((n.state.x - 17.0).powi(2) + (n.state.y - 10.0).powi(2)).sqrt() <= p.goal_radius);
        println!("reached goal with {} nodes, cost {}", p.tree.len(), n.cost);
    }

    #[test]
    fn extract_path_runs_from_the_root_to_the_node() {
        let sdf = open_grid().to_distance_field(OCCUPIED, 2.0, true);
        let mut p = planner();
        run(&mut p, &sdf, 500, 7);
        let last = p.tree.len() - 1;
        let path = p.extract_path(last);
        assert_eq!(path[0], 0);
        assert_eq!(*path.last().unwrap(), last);
        for pair in path.windows(2) {
            assert_eq!(p.tree.nodes[pair[1]].parent, Some(pair[0]));
        }
    }

    #[test]
    fn finds_a_way_around_a_wall() {
        // wall at x = 10 m from y = 6 to 14: it blocks the straight line but not the detour
        let mut g = open_grid();
        for r in 60..140 {
            g.set(100, r, OCCUPIED);
        }
        let sdf = g.to_distance_field(OCCUPIED, 2.0, true);
        let mut p = planner();
        let mut rng = StdRng::seed_from_u64(8);
        for _ in 0..100000 {
            p.iterate(&sdf, &mut rng);
            if p.best_goal_node().is_some() {
                break;
            }
        }
        let goal = p.best_goal_node().expect("no path around the wall in 100000 iterations");
        // the path must pass the wall's x without ever being inside its y range
        let path = p.extract_path(goal);
        for &i in &path {
            let s = p.tree.nodes[i].state;
            if (s.x - 10.0).abs() < 0.3 {
                assert!(s.y < 6.0 || s.y > 14.0, "path went through the wall at y = {}", s.y);
            }
        }
    }

    #[test]
    fn focus_and_whole_map_switch_the_region() {
        let mut p = planner();
        p.focus((5.0, 5.0), 2.0);
        assert!(matches!(p.region, SampleRegion::Disk { .. }));
        p.sample_whole_map();
        assert!(matches!(p.region, SampleRegion::WholeMap));
    }

    #[test]
    fn a_focused_planner_still_grows() {
        let sdf = open_grid().to_distance_field(OCCUPIED, 2.0, true);
        let mut p = planner();
        p.focus((6.0, 10.0), 3.0);
        run(&mut p, &sdf, 500, 9);
        assert!(p.tree.len() > 1);
    }

    #[test]
    fn cusp_and_reverse_penalties_make_reversing_paths_cost_more() {
        let sdf = open_grid().to_distance_field(OCCUPIED, 2.0, true);
        let mut p = planner();
        p.cusp_penalty = 5.0;
        p.reverse_penalty = 1.0;
        let mut rng = StdRng::seed_from_u64(11);
        for _ in 0..4000 { p.iterate(&sdf, &mut rng); }
        // every reversing node pays at least its reversing time on top; a node right after a switch pays the cusp
        let mut saw_cusp = false;
        for i in 1..p.tree.len() {
            let n = p.tree.nodes[i];
            let par = p.tree.nodes[n.parent.unwrap()];
            let mean = (par.state.speed + n.state.speed) / 2.0;
            let extra = n.cost - par.cost;
            if mean < -0.02 { assert!(extra > 0.0); }
            if p.travel_dir(n.parent.unwrap()) > 0.0 && mean < -0.02 { assert!(extra >= 5.0); saw_cusp = true; }
        }
        assert!(saw_cusp, "the tree should contain at least one forward->reverse switch to check");
    }

    #[test]
    fn map_disk_covers_the_map() {
        let sdf = open_grid().to_distance_field(OCCUPIED, 2.0, true);
        let ((cx, cy), r) = map_disk(&sdf);
        assert!((cx - 10.0).abs() < 1e-4 && (cy - 10.0).abs() < 1e-4);
        // every corner is inside
        for (x, y) in [(0.0, 0.0), (20.0, 0.0), (0.0, 20.0), (20.0, 20.0)] {
            assert!(((x - cx).powi(2) + (y - cy as f32).powi(2)).sqrt() <= r + 1e-3);
        }
    }

    // tree is well formed: root at 0, parents before children, witness reps in range, root has a witness
    fn check_tree(p: &Planner) {
        assert!(p.tree.nodes[0].parent.is_none());
        for (i, n) in p.tree.nodes.iter().enumerate().skip(1) {
            let par = n.parent.expect("non-root node without parent");
            assert!(par < i);
        }
        for w in &p.witnesses.witnesses { assert!(w.rep < p.tree.len()); }
        assert!(p.witnesses.witnesses.iter().any(|w| w.rep == 0));
        // the k-d tree agrees with the linear scan (also after compact / reroot rebuilt it)
        for k in 0..50 {
            let s = State { x: (k * 7 % 23) as f32 - 1.0, y: (k * 11 % 21) as f32 - 1.0,
                            heading: k as f32 * 0.4 - 3.0, speed: (k % 5) as f32 - 1.0, steering: 0.0 };
            assert_eq!(p.witnesses.nearest_active(&s), p.witnesses.nearest_active_linear(&s));
        }
        if let Some((f, _)) = p.frontier { assert!(f < p.tree.len()); }
    }

    #[test]
    fn compact_removes_a_leaf_and_keeps_the_tree_valid() {
        let sdf = open_grid().to_distance_field(OCCUPIED, 2.0, true);
        let mut p = planner();
        run(&mut p, &sdf, 2000, 3);
        let n = p.tree.len();
        // find a leaf (no node has it as parent)
        let leaf = (1..n).rev().find(|&i| !p.tree.nodes.iter().any(|m| m.parent == Some(i))).unwrap();
        let mut keep = vec![true; n];
        keep[leaf] = false;
        p.compact(&keep);
        assert_eq!(p.tree.len(), n - 1);
        check_tree(&p);
        run(&mut p, &sdf, 500, 4); // still grows afterwards
    }

    #[test]
    fn invalidate_with_no_new_obstacles_does_nothing() {
        let sdf = open_grid().to_distance_field(OCCUPIED, 2.0, true);
        let mut p = planner();
        run(&mut p, &sdf, 2000, 5);
        let n = p.tree.len();
        assert_eq!(p.invalidate(&sdf, None), 0);
        assert_eq!(p.tree.len(), n);
    }

    #[test]
    fn invalidate_deletes_everything_crossing_a_new_wall() {
        let mut g = open_grid();
        let sdf = g.to_distance_field(OCCUPIED, 2.0, true);
        let mut p = planner();
        run(&mut p, &sdf, 4000, 6);
        // a new wall across the map at x = 8 m, with a gap nowhere
        let mut changes = Vec::new();
        for r in 0..200 {
            for c in 80..83 { changes.push(crate::blocked::CellChange { col: c, row: r, old: FREE, new: OCCUPIED }); }
        }
        let area = crate::blocked::apply_changes(&mut g, &changes);
        assert!(area.is_some());
        let sdf2 = g.to_distance_field(OCCUPIED, 2.0, true);
        let dead = p.invalidate(&sdf2, area.as_ref());
        assert!(dead > 0, "tree crossed x=8 before the wall, so something must die");
        check_tree(&p);
        // every surviving edge is valid on the new map
        for i in 1..p.tree.len() {
            let n = p.tree.nodes[i];
            let ps = p.tree.nodes[n.parent.unwrap()].state;
            assert!(propagate(&ps, &n.control, &sdf2, &p.params).is_some(), "node {i} survived but collides");
        }
        // and nothing is left beyond the wall
        assert!(p.tree.nodes.iter().all(|n| n.state.x < 8.0));
    }

    #[test]
    fn reroot_keeps_only_the_subtree_and_rebases_costs() {
        let sdf = open_grid().to_distance_field(OCCUPIED, 2.0, true);
        let mut p = planner();
        run(&mut p, &sdf, 3000, 7);
        // pick a node a few levels deep that has children
        let r = (1..p.tree.len()).find(|&i| p.tree.path_to_root(i).len() >= 4
            && p.tree.nodes.iter().any(|m| m.parent == Some(i))).unwrap();
        let old_state = p.tree.nodes[r].state;
        // count r's subtree
        let mut in_sub = vec![false; p.tree.len()];
        in_sub[r] = true;
        for i in r + 1..p.tree.len() {
            if let Some(q) = p.tree.nodes[i].parent { if in_sub[q] { in_sub[i] = true; } }
        }
        let expect = in_sub.iter().filter(|b| **b).count();
        p.reroot(r);
        assert_eq!(p.tree.len(), expect);
        check_tree(&p);
        let root = p.tree.nodes[0];
        assert_eq!((root.state.x, root.state.y), (old_state.x, old_state.y));
        assert_eq!((root.cost, root.time), (0.0, 0.0));
        assert!(p.tree.nodes.iter().all(|n| n.cost >= -1e-4 && n.time >= -1e-4));
        run(&mut p, &sdf, 500, 8); // still grows afterwards
    }
}
