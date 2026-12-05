use crate::grid::{Grid, OCCUPIED};

/// Axis-aligned box in world metres.
#[derive(Debug, Clone, Copy)]
pub struct BBox { pub x0: f32, pub y0: f32, pub x1: f32, pub y1: f32 }

/// One changed cell, as received in the costmap diff.
#[derive(Debug, Clone, Copy)]
pub struct CellChange { pub col: usize, pub row: usize, pub old: u8, pub new: u8 }

fn grow(bb: &mut Option<BBox>, x: f32, y: f32) {
    match bb {
        None => *bb = Some(BBox { x0: x, y0: y, x1: x, y1: y }),
        Some(b) => { b.x0 = b.x0.min(x); b.y0 = b.y0.min(y); b.x1 = b.x1.max(x); b.y1 = b.y1.max(y); }
    }
}

/// Write the changes into `grid` and return the box around cells that just became lethal (None if none did).
pub fn apply_changes(grid: &mut Grid, changes: &[CellChange]) -> Option<BBox> {
    let mut bb = None;
    for c in changes {
        if c.col >= grid.width || c.row >= grid.height { continue; }    // ignore out-of-window cells
        grid.set(c.col, c.row, c.new);
        if c.new == OCCUPIED && c.old != OCCUPIED {
            let x = grid.origin_x + (c.col as f32 + 0.5) * grid.resolution;
            let y = grid.origin_y + (c.row as f32 + 0.5) * grid.resolution;
            grow(&mut bb, x, y);
        }
    }
    bb
}

/// Box covering the whole grid (use after a full-map resync).
pub fn whole_grid(grid: &Grid) -> BBox {
    BBox {
        x0: grid.origin_x,
        y0: grid.origin_y,
        x1: grid.origin_x + grid.width as f32 * grid.resolution,
        y1: grid.origin_y + grid.height as f32 * grid.resolution,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grid::FREE;

    #[test]
    fn no_new_lethal_cells_gives_none() {
        let mut g = Grid::new(10, 10, 1.0, 0.0, 0.0);
        let ch = [CellChange { col: 2, row: 3, old: FREE, new: 253 }];
        assert!(apply_changes(&mut g, &ch).is_none());
        assert_eq!(g.get(2, 3), 253);
    }

    #[test]
    fn box_covers_new_lethal_cells() {
        let mut g = Grid::new(10, 10, 1.0, 0.0, 0.0);
        let ch = [
            CellChange { col: 2, row: 3, old: FREE, new: OCCUPIED },
            CellChange { col: 6, row: 1, old: FREE, new: OCCUPIED },
            CellChange { col: 9, row: 9, old: OCCUPIED, new: OCCUPIED },   // already lethal: not new
        ];
        let b = apply_changes(&mut g, &ch).unwrap();
        assert_eq!((b.x0, b.y0, b.x1, b.y1), (2.5, 1.5, 6.5, 3.5));
    }

    #[test]
    fn out_of_window_cells_are_ignored() {
        let mut g = Grid::new(10, 10, 1.0, 0.0, 0.0);
        let ch = [CellChange { col: 10, row: 0, old: FREE, new: OCCUPIED }];
        assert!(apply_changes(&mut g, &ch).is_none());
    }
}
