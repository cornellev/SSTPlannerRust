use std::sync::{mpsc, Arc};
use std::thread;
use crate::grid::DistanceField;
use crate::grid_goal::GoalGrid;
//Uses a 2nd thread to build a new dkistra's map using current SDF
pub struct GridBuilder{
    tx: mpsc::Sender<Arc<DistanceField>>,//input
    rx: mpsc::Receiver<GoalGrid>,//output
}

impl GridBuilder{
    pub fn new(goal: (f32, f32), resolution:f32, inflation: f32) -> Self{
        let(tx_map, rx_map) = mpsc::channel::<Arc<DistanceField>>();
        let (tx_grid, rx_grid) = mpsc::channel::<GoalGrid>();
        thread::spawn(move ||{
            while let Ok(mut sdf) = rx_map.recv(){
                while let Ok(newer) = rx_map.try_recv() {sdf = newer;}//Kill the ones building old maps
                let grid = GoalGrid::new(&sdf, goal, resolution, inflation);
                if tx_grid.send(grid).is_err(){ break;}
            }
        });
        GridBuilder{ tx: tx_map, rx: rx_grid }
    }

    pub fn request(&self, sdf:Arc<DistanceField>){
        let _ = self.tx.send(sdf); //Way to ignore the errors because they are from workers ending and are chill    
        }
        pub fn poll(&self) -> Option <GoalGrid>{
            let mut latest = None;
            while let Ok(g) = self.rx.try_recv(){
                latest = Some(g);
            }
            latest
        }
}