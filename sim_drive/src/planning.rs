//! The planner side of the sim driver: build an SST planner sized for the car, keep it in step with the car
//! (reroot as it drives, reset if it strays), and hand out the current best path.

use sst_planner::grid::DistanceField;
use sst_planner::grid_goal::GoalGrid;
use sst_planner::params::VehicleParams;
use sst_planner::propogate::{step, Control};
use sst_planner::sst::Planner;
use sst_planner::state::State;
use sst_planner::witness::WitnessMap;

/// Planner settings that depend on the size of the car and course (the planner's own defaults are for a full-size car).
#[derive(Debug, Clone, Copy)]
pub struct PlanConfig {
    pub delta_s: f32,
    pub delta_bn: f32,
    pub goal_radius: f32,
    pub frontier_radius: f32,
    pub goal_grid_res: f32,
    /// Cells closer than this to an obstacle are walls for the goal grid (about half the car's width).
    pub goal_grid_inflation: f32,
    /// Reroot onto a path node once the car is within this distance of it.
    pub reroot_dist: f32,
    /// Start a fresh tree if the car is this far from every node near the root.
    pub reset_dist: f32,
    /// Blooming: fractions of iterations that try the forward/straight move and the hold-arc move from moves.rs
    /// (long straight edges and long steady curves instead of only short random controls).
    pub forward_move: f32,
    pub arc_move: f32,
    /// Fraction of iterations that try one of the 30 moves of the move library (moves.rs, chosen uniformly).
    pub library_move: f32,
    /// Bias sampling towards the frontier (the node closest to the goal by the goal grid). Off for now: samples
    /// come from the whole map plus the usual goal bias. The frontier node is still used as a fallback path target.
    pub frontier_sampling: bool,
    /// Once a path to the goal exists: the fraction of sampling batches that go into a disc of `path_focus_radius`
    /// around a random point of that path, so SST keeps finding cheaper branches along the route being driven
    /// (instead of spreading samples over the whole map and rarely improving the first path it found).
    pub path_focus: f32,
    pub path_focus_radius: f32,
    /// SST cost extras: per forward/reverse switch, and per second of reversing (1.0 = reversing counts double).
    /// Plain SST cost is just driving time, which makes reverse-and-go-again shuffles nearly free.
    pub cusp_penalty: f32,
    pub reverse_penalty: f32,
}

impl PlanConfig {
    /// Scaled for the onboarding minicar (0.30 m long) on its ~7 m course.
    pub fn minicar() -> Self {
        PlanConfig {
            delta_s: 0.06,
            delta_bn: 0.12,
            goal_radius: 0.1,
            frontier_radius: 1.0,
            goal_grid_res: 0.05,
            goal_grid_inflation: 0.12,
            reroot_dist: 0.12,
            reset_dist: 0.3,
            forward_move: 0.1,
            arc_move: 0.0,       // its 3-15 m arcs are longer than the minicar courses
            library_move: 0.3,
            frontier_sampling: false,
            path_focus: 0.7,
            path_focus_radius: 0.5,
            cusp_penalty: 2.0,
            reverse_penalty: 1.0,
        }
    }

    /// Scaled for the sim's big car (2.7 m long) on 50-120 m courses. The SST distances are the planner's
    /// own full-size defaults.
    pub fn big_car() -> Self {
        PlanConfig {
            delta_s: 0.3,
            delta_bn: 0.6,
            goal_radius: 0.8,
            frontier_radius: 10.0,
            goal_grid_res: 0.25,
            goal_grid_inflation: 0.75,
            reroot_dist: 0.5,
            reset_dist: 1.5,
            forward_move: 0.1,
            arc_move: 0.1,       // long 3-15 m arcs (the library's arcs are only 1-2.5 s)
            library_move: 0.3,
            frontier_sampling: false,
            path_focus: 0.7,
            path_focus_radius: 4.0,
            cusp_penalty: 5.0,
            reverse_penalty: 1.0,
        }
    }
}

/// A path for the controller: dense states every few frames, plus the controls from the root.
#[derive(Debug, Clone, Default)]
pub struct Plan {
    pub dense: Vec<State>,
    pub controls: Vec<Control>,
    pub nodes: Vec<usize>,
    /// States and times (from the root) of the path's tree nodes after the root, for the safety check.
    pub node_states: Vec<State>,
    pub node_times: Vec<f32>,
    pub to_goal: bool,
    pub tree_size: usize,
    /// Cost of the path (the planner's cost-to-come of its last node): lower is better.
    pub cost: f32,
    /// How many times the path switches between forward and reverse.
    pub direction_changes: usize,
}

pub fn make_planner(start: State, goal: (f32, f32), p: VehicleParams, sdf: &DistanceField, c: &PlanConfig) -> Planner {
    let mut pl = Planner::new(start, goal, p);
    let w = pl.witnesses.weights;
    pl.witnesses = WitnessMap::new(c.delta_bn / w.positionWeight, c.delta_s, c.delta_bn, w);
    pl.witnesses.registerRoot(&pl.tree);
    pl.goal_radius = c.goal_radius;
    pl.frontier_radius = c.frontier_radius;
    pl.moves.forward = c.forward_move;
    pl.moves.arc = c.arc_move;
    pl.moves.library = c.library_move;
    pl.cusp_penalty = c.cusp_penalty;
    pl.reverse_penalty = c.reverse_penalty;
    if !c.frontier_sampling {
        pl.frontier_prob = 0.0;
        pl.stuck_prob = 0.0;
    }
    pl.swap_goal_grid(GoalGrid::new(sdf, goal, c.goal_grid_res, c.goal_grid_inflation));
    pl
}

/// Best path in the tree: to the goal if one exists, otherwise to the frontier node.
pub fn best_plan(pl: &Planner, every_frames: u32) -> Plan {
    let (target, to_goal) = match pl.best_goal_node() {
        Some(g) => (g, true),
        None => (pl.frontier.map(|f| f.0).unwrap_or(0), false),
    };
    let nodes = pl.extract_path(target);
    let controls: Vec<Control> = nodes.iter().skip(1).map(|&i| pl.tree.nodes[i].control).collect();
    let root = pl.tree.nodes[0];
    let node_states = nodes.iter().skip(1).map(|&i| pl.tree.nodes[i].state).collect();
    let node_times = nodes.iter().skip(1).map(|&i| pl.tree.nodes[i].time - root.time).collect();
    let cost = pl.tree.nodes[target].cost - root.cost;
    let signs: Vec<f32> = nodes.iter().map(|&i| pl.tree.nodes[i].state.speed).filter(|v| v.abs() > 0.02).map(f32::signum).collect();
    let direction_changes = signs.windows(2).filter(|w| w[0] != w[1]).count();
    Plan { dense: densify(&root.state, &controls, &pl.params, every_frames), controls, nodes, node_states, node_times,
           to_goal, tree_size: pl.tree.len(), cost, direction_changes }
}

/// Re-simulate the controls frame by frame and keep every `every` frames (and the last state).
pub fn densify(root: &State, controls: &[Control], p: &VehicleParams, every: u32) -> Vec<State> {
    let mut out = vec![*root];
    let mut s = *root;
    let mut k = 0u32;
    for c in controls {
        for _ in 0..c.frames {
            s = step(&s, c.accel, c.steer_rate, p);
            k += 1;
            if k % every == 0 { out.push(s); }
        }
    }
    if k % every != 0 { out.push(s); }
    out
}

fn dist(a: &State, x: f32, y: f32) -> f32 { ((a.x - x).powi(2) + (a.y - y).powi(2)).sqrt() }

/// What `follow_car` did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Follow { Nothing, Rerooted, Reset }

/// Keep the tree's root with the car: reroot onto the furthest node of the current path (within its first
/// `look` nodes) that the car has reached; rebuild from the car's state if it is far from the root and the path.
pub fn follow_car(pl: &mut Planner, plan: &Plan, car: &State, sdf: &DistanceField, goal: (f32, f32),
                  c: &PlanConfig, look: usize) -> Follow {
    let near = plan.nodes.iter().skip(1).take(look).copied()
        .filter(|&i| dist(&pl.tree.nodes[i].state, car.x, car.y) < c.reroot_dist)
        .last();
    if let Some(i) = near {
        pl.reroot(i);
        return Follow::Rerooted;
    }
    let off_root = dist(&pl.tree.nodes[0].state, car.x, car.y);
    let off_path = plan.nodes.iter().take(look).map(|&i| dist(&pl.tree.nodes[i].state, car.x, car.y)).fold(f32::INFINITY, f32::min);
    if off_root > c.reset_dist && off_path > c.reset_dist {
        *pl = make_planner(*car, goal, pl.params, sdf, c);
        return Follow::Reset;
    }
    Follow::Nothing
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand::rngs::StdRng;
    use rand::SeedableRng;
    use sst_planner::grid::{Grid, FREE, OCCUPIED};

    fn course() -> DistanceField {
        // 7 m x 6.4 m like the onboarding course, all free
        let mut g = Grid::new(280, 256, 0.025, -3.6, -3.0);
        g.cells.iter_mut().for_each(|c| *c = FREE);
        g.to_distance_field(OCCUPIED, 1.0, true)
    }

    fn start() -> State { State { x: 2.73, y: 2.89, heading: std::f32::consts::PI, speed: 0.0, steering: 0.0 } }
    const GOAL: (f32, f32) = (-3.29, -2.45);

    fn p() -> VehicleParams { let mut p = VehicleParams::minicar(); p.cell_error = 0.035; p }

    #[test]
    fn minicar_planner_reaches_the_onboarding_goal_on_an_empty_course() {
        let sdf = course();
        let c = PlanConfig::minicar();
        let mut pl = make_planner(start(), GOAL, p(), &sdf, &c);
        let mut rng = StdRng::seed_from_u64(1);
        let mut found = false;
        for _ in 0..200 {
            for _ in 0..500 { pl.iterate(&sdf, &mut rng); }
            if pl.best_goal_node().is_some() { found = true; break; }
        }
        assert!(found, "no path to the goal after 100k iterations (tree {})", pl.tree.len());
        let plan = best_plan(&pl, 4);
        assert!(plan.to_goal);
        let end = plan.dense.last().unwrap();
        assert!(dist(end, GOAL.0, GOAL.1) < 0.2, "path ends {:.2} m from the goal", dist(end, GOAL.0, GOAL.1));
    }

    #[test]
    fn densify_ends_where_the_last_node_is() {
        let sdf = course();
        let c = PlanConfig::minicar();
        let mut pl = make_planner(start(), GOAL, p(), &sdf, &c);
        let mut rng = StdRng::seed_from_u64(2);
        for _ in 0..3000 { pl.iterate(&sdf, &mut rng); }
        let plan = best_plan(&pl, 4);
        let last = pl.tree.nodes[*plan.nodes.last().unwrap()].state;
        let d = plan.dense.last().unwrap();
        assert!(dist(d, last.x, last.y) < 1e-3);
    }

    #[test]
    fn follow_car_reroots_when_the_car_reaches_a_path_node_and_resets_when_it_strays() {
        let sdf = course();
        let c = PlanConfig::minicar();
        let mut pl = make_planner(start(), GOAL, p(), &sdf, &c);
        let mut rng = StdRng::seed_from_u64(3);
        for _ in 0..5000 { pl.iterate(&sdf, &mut rng); }
        let plan = best_plan(&pl, 4);
        assert!(plan.nodes.len() > 3);
        let n2 = pl.tree.nodes[plan.nodes[2]].state;
        assert_eq!(follow_car(&mut pl, &plan, &n2, &sdf, GOAL, &c, 10), Follow::Rerooted);
        assert!(dist(&pl.tree.nodes[0].state, n2.x, n2.y) < c.reroot_dist, "rerooted onto a node next to the car");

        let plan = best_plan(&pl, 4);
        let far = State { x: 0.0, y: 0.0, heading: 0.0, speed: 0.0, steering: 0.0 };
        assert_eq!(follow_car(&mut pl, &plan, &far, &sdf, GOAL, &c, 10), Follow::Reset);
        assert_eq!(pl.tree.len(), 1);
        assert!(dist(&pl.tree.nodes[0].state, 0.0, 0.0) < 1e-4);
    }
}
