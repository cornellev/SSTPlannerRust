use std::cmp::Reverse;
use std::collections::BinaryHeap;
use crate::grid::DistanceField;

pub struct GoalGrid{
    pub width: usize, pub height: usize,
    pub resolution: f32, 
    pub origin_x: f32, 
    pub origin_y: f32, 
    pub cost: Vec<f32>,//M to goal

}


impl GoalGrid{
    pub fn new(sdf: &DistanceField, goal: (f32, f32), resolution: f32, inflation:f32)->Self{
        let scaleT = (sdf.resolution)/resolution;
        let width = (sdf.width as f32*scaleT).ceil() as usize;
        let height = (sdf.height as f32*scaleT).ceil() as usize;
        let (ox, oy) = (sdf.origin_x, sdf.origin_y);

        let mut blocked =vec![true; width*height];
        for row in 0..height{
            for col in 0..width{
                let x = ox+(col as f32+0.5)*resolution;
                let y = oy+(row as f32+0.5)*resolution;
                blocked[row*width+col] = match sdf.at(x,y){
                    Some(d) => d<inflation,//Too close to a wall
                    None => true,
                };
                }
            }
        let mut cost = vec![f32::INFINITY; width*height];
        let gc = ((goal.0 - ox)/resolution).floor() as i64;
        let gr = ((goal.1 -oy)/resolution).floor() as i64;

        let mut start: Option<usize> = None;
        let mut best_d2 = i64::MAX;
        
        for row in 0..height{
            for col in 0..width{
                if !(blocked[row*width+col]){
                    let dc = col as i64-gc;
                    let dr = row as i64 - gr;
                    let d2 = dc*dc+dr*dr;
                    if d2<best_d2 {best_d2 = d2; start = Some(row*width+col);}
                }
            }
        
        }
        let Some(start) = start else {
    return GoalGrid { width, height, resolution, origin_x: ox, origin_y: oy, cost };
};

        let mut heap: BinaryHeap<Reverse<(u32, usize)>> = BinaryHeap::new();
        cost[start] = 0.0;
        heap.push(Reverse((0.0_f32.to_bits(), start)));


        let steps: [(i32, i32, f32); 8] = [//All the neighbors compared tioi each point
                    (1,0,1.0), (0,1,1.0), (-1,0,1.0), (0,-1,1.0), (1,1, std::f32::consts::SQRT_2),(1,-1, std::f32::consts::SQRT_2),(-1,-1, std::f32::consts::SQRT_2),(-1,1, std::f32::consts::SQRT_2),
        ];

        
    while let Some(Reverse((bits, idx))) = heap.pop() {
        let c = f32::from_bits(bits);
        if c > cost[idx] { continue; }          // not the cheapest route
        let col = (idx % width) as i32;
        let row = (idx / width) as i32;
        for (dc, dr, len) in steps {
            let nc = col + dc;
            let nr = row + dr;
            if nc < 0 || nr < 0 || nc >= width as i32 || nr >= height as i32 { continue; }
            let n = nr as usize * width + nc as usize;
            if blocked[n] { continue; }
            let cand = c + len * resolution;   
            if cand < cost[n] {
                cost[n] = cand;
                heap.push(Reverse((cand.to_bits(), n)));
            }
        }
    }
    GoalGrid { width, height, resolution, origin_x: ox, origin_y: oy, cost }
}

    
pub fn at(&self, x: f32, y: f32) -> Option<f32> {//How to get the coordinates in our grid from the world coords
    let fx = (x - self.origin_x) / self.resolution;
    let fy = (y - self.origin_y) / self.resolution;
    if fx < 0.0 || fy < 0.0 { return None; }
    let (col, row) = (fx as usize, fy as usize);
    if col >= self.width || row >= self.height { return None; }
    Some(self.cost[row * self.width + col])
}
}
