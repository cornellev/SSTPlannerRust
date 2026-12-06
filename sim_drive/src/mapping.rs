//! Lidar scans → occupancy grid, in the same cell values as the car's costmap (0 free, 254 lethal, 255 unknown).
//!
//! Each beam marks the cells it passes through as free (only if they were unknown) and its end cell as lethal.
//! Lethal cells are sticky (static world). Beams with no return are treated as free out to the lidar range,
//! which is right for the simulated 2D lidar but should be switched off for a real sensor.
//! Every scan is turned into a list of `CellChange`s and written with `sst_planner::blocked::apply_changes`,
//! the same code path the car's `occupancy_grid/diff` will use.

use sst_planner::blocked::{apply_changes, BBox, CellChange};
use sst_planner::grid::{Grid, FREE, OCCUPIED, UNKNOWN};

/// `Grid` has no `Clone`, so copy it field by field.
pub fn copy_grid(g: &Grid) -> Grid {
    Grid {
        width: g.width,
        height: g.height,
        resolution: g.resolution,
        origin_x: g.origin_x,
        origin_y: g.origin_y,
        cells: g.cells.clone(),
    }
}

pub struct LidarMapper {
    pub grid: Grid,
    pub max_range: f32,
    /// Angle between beams in degrees (2 for the minicar lidar).
    pub beam_step_deg: f32,
    /// Treat beam directions with no return as free out to `max_range` (only for scans that clearly work,
    /// see `min_return_fraction`).
    pub no_return_is_free: bool,
    /// A scan with fewer returns than this fraction of its beams is treated as a sensor dropout: it changes
    /// nothing. Without this an empty scan would mark the whole map as seen-free.
    pub min_return_fraction: f32,
    /// Scans ignored as dropouts so far.
    pub dropped_scans: u64,
    /// Clear the wedge between two neighbouring beams only out to the range where the beams are at most this far
    /// apart (m). Further out, an obstacle smaller than the beam spacing can hide between two beams, so only the beam
    /// lines themselves are marked free there; the rest stays unknown (and the safety check treats it as blocked).
    pub wedge_max_gap: f32,
}

impl LidarMapper {
    pub fn new(origin_x: f32, origin_y: f32, width_m: f32, height_m: f32, resolution: f32,
               max_range: f32, beam_step_deg: f32) -> Self {
        let w = (width_m / resolution).round() as usize;
        let h = (height_m / resolution).round() as usize;
        LidarMapper {
            grid: Grid::new(w, h, resolution, origin_x, origin_y),
            max_range,
            beam_step_deg,
            no_return_is_free: true,
            min_return_fraction: 0.05,
            dropped_scans: 0,
            wedge_max_gap: f32::INFINITY,
        }
    }

    /// Add one scan. Sensor pose and hit points are in world coordinates.
    /// Returns the box around cells that just became lethal (None if none did).
    ///
    /// Free space: every beam clears the cells before its end, and the wedge between two neighbouring beams is
    /// cleared out to the shorter of their two ranges (otherwise the cells between sparse beams would stay
    /// unknown, and the safety map treats unknown as an obstacle).
    pub fn add_scan(&mut self, sx: f32, sy: f32, syaw: f32, hits: &[(f32, f32)]) -> Option<BBox> {
        let res = self.grid.resolution;
        let step = self.beam_step_deg.to_radians();
        let bins = (360.0 / self.beam_step_deg).round().max(1.0) as usize;
        // a (nearly) empty scan is a sensor problem, not an empty world: don't let it clear anything
        if (hits.len() as f32) < self.min_return_fraction * bins as f32 {
            self.dropped_scans += 1;
            return None;
        }
        let mut new_cells = self.grid.cells.clone();
        let mut touched: Vec<usize> = Vec::new();

        // (angle relative to the sensor, range, has a return)
        let mut beams: Vec<(f32, f32, bool)> = Vec::new();
        let mut has_return = vec![false; bins];
        for &(hx, hy) in hits {
            let (dx, dy) = (hx - sx, hy - sy);
            let dist = (dx * dx + dy * dy).sqrt();
            if dist < 0.05 || dist > self.max_range { continue; }
            let ang = (dy.atan2(dx) - syaw).rem_euclid(std::f32::consts::TAU);
            has_return[((ang / step).round() as usize) % bins] = true;
            beams.push((ang, dist, true));
        }
        if self.no_return_is_free {
            for (b, &seen) in has_return.iter().enumerate() {
                if !seen { beams.push((b as f32 * step, self.max_range, false)); }
            }
        }
        beams.sort_by(|a, b| a.0.total_cmp(&b.0));

        // clear cells from the sensor out to `range` along `angle` (the end cell itself is left alone)
        let (w, h) = (self.grid.width, self.grid.height);
        let (ox, oy) = (self.grid.origin_x, self.grid.origin_y);
        let mut clear_ray = |new_cells: &mut Vec<u8>, touched: &mut Vec<usize>, angle: f32, range: f32| -> Option<usize> {
            let a = syaw + angle;
            let (dx, dy) = (a.cos(), a.sin());
            let end = {
                let (ex, ey) = (sx + dx * range, sy + dy * range);
                let (fx, fy) = ((ex - ox) / res, (ey - oy) / res);
                if fx >= 0.0 && fy >= 0.0 && (fx as usize) < w && (fy as usize) < h { Some(fy as usize * w + fx as usize) } else { None }
            };
            let n = (range / (0.5 * res)).ceil() as usize;
            let mut entered = false;
            for k in 0..n {
                let t = k as f32 * 0.5 * res;
                let (fx, fy) = ((sx + dx * t - ox) / res, (sy + dy * t - oy) / res);
                if fx < 0.0 || fy < 0.0 || fx as usize >= w || fy as usize >= h {
                    if entered { break; } else { continue; }
                }
                entered = true;
                let i = fy as usize * w + fx as usize;
                if Some(i) == end { break; }
                if new_cells[i] == UNKNOWN { new_cells[i] = FREE; touched.push(i); }
            }
            end
        };

        for (k, &(ang, range, hit)) in beams.iter().enumerate() {
            if let Some(i) = clear_ray(&mut new_cells, &mut touched, ang, range) {
                if hit && new_cells[i] != OCCUPIED { new_cells[i] = OCCUPIED; touched.push(i); }
            }
            // wedge to the next beam, if it is a neighbour (no missing beams in between)
            let (nang, nrange, _) = beams[(k + 1) % beams.len()];
            let gap = (nang - ang).rem_euclid(std::f32::consts::TAU);
            if beams.len() > 1 && gap > 1e-4 && gap <= 1.5 * step {
                // only as far out as the two beams are less than wedge_max_gap apart
                let r = (range.min(nrange) - res).min(self.wedge_max_gap / gap);
                if r > 0.0 {
                    let sub = ((r * gap) / (0.5 * res)).ceil() as usize;
                    for j in 1..sub {
                        clear_ray(&mut new_cells, &mut touched, ang + gap * j as f32 / sub as f32, r);
                    }
                }
            }
        }

        touched.sort_unstable();
        touched.dedup();
        let changes: Vec<CellChange> = touched.into_iter()
            .filter(|&i| new_cells[i] != self.grid.cells[i])
            .map(|i| CellChange { col: i % w, row: i / w, old: self.grid.cells[i], new: new_cells[i] })
            .collect();
        apply_changes(&mut self.grid, &changes)
    }

    /// Fraction of cells that are no longer unknown (for log lines).
    pub fn known_fraction(&self) -> f32 {
        let known = self.grid.cells.iter().filter(|&&c| c != UNKNOWN).count();
        known as f32 / self.grid.cells.len() as f32
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Test mapper; single-beam test scans are allowed (no dropout rule) unless a test turns it on.
    fn mapper() -> LidarMapper {
        let mut m = LidarMapper::new(0.0, 0.0, 10.0, 10.0, 0.05, 20.0, 2.0);
        m.min_return_fraction = 0.0;
        m
    }

    fn value(m: &LidarMapper, x: f32, y: f32) -> u8 {
        let (c, r) = m.grid.world_to_cell(x, y).unwrap();
        m.grid.get(c, r)
    }

    #[test]
    fn a_hit_is_lethal_and_the_beam_before_it_is_free() {
        let mut m = mapper();
        m.no_return_is_free = false;
        let bb = m.add_scan(2.0, 5.0, 0.0, &[(6.0, 5.0)]).expect("new lethal cell");
        assert_eq!(value(&m, 6.0, 5.0), OCCUPIED);
        assert_eq!(value(&m, 4.0, 5.0), FREE);
        assert_eq!(value(&m, 2.5, 5.0), FREE);
        assert_eq!(value(&m, 7.0, 5.0), UNKNOWN, "behind the hit stays unknown");
        assert_eq!(value(&m, 4.0, 7.0), UNKNOWN, "off the beam stays unknown");
        assert!(bb.x0 <= 6.05 && bb.x1 >= 5.95, "box {:?}", bb);
    }

    #[test]
    fn same_scan_again_reports_nothing_new() {
        let mut m = mapper();
        m.add_scan(2.0, 5.0, 0.0, &[(6.0, 5.0)]);
        assert!(m.add_scan(2.0, 5.0, 0.0, &[(6.0, 5.0)]).is_none());
    }

    #[test]
    fn lethal_cells_are_never_cleared_by_later_beams() {
        let mut m = mapper();
        m.no_return_is_free = false;
        m.add_scan(2.0, 5.0, 0.0, &[(4.0, 5.0)]);
        // a later beam passes straight through (4, 5) to (8, 5)
        m.add_scan(2.0, 5.0, 0.0, &[(8.0, 5.0)]);
        assert_eq!(value(&m, 4.0, 5.0), OCCUPIED);
    }

    #[test]
    fn the_space_between_neighbouring_beams_is_cleared_too() {
        let mut m = mapper();
        m.no_return_is_free = false;
        // two beams 2 degrees apart hitting at 4 m; a point between them at 3 m must be free
        let a = 2.0_f32.to_radians();
        let hits = [(1.02 + 4.0, 5.02), (1.02 + 4.0 * a.cos(), 5.02 + 4.0 * a.sin())];
        m.add_scan(1.02, 5.02, 0.0, &hits);
        let mid = a / 2.0;
        assert_eq!(value(&m, 1.02 + 3.0 * mid.cos(), 5.02 + 3.0 * mid.sin()), FREE);
    }

    #[test]
    fn an_empty_scan_changes_nothing() {
        let mut m = mapper();
        m.min_return_fraction = 0.05;
        assert!(m.add_scan(5.02, 5.02, 0.0, &[]).is_none());
        assert_eq!(m.known_fraction(), 0.0, "an empty scan must not mark anything as seen");
        assert_eq!(m.dropped_scans, 1);
    }

    #[test]
    fn far_away_wedges_stay_unknown_so_small_obstacles_cannot_hide_between_beams() {
        let mut m = mapper();
        m.no_return_is_free = false;
        m.wedge_max_gap = 0.05; // beams 2 deg apart are 0.05 m apart at ~1.43 m
        let a = 2.0_f32.to_radians();
        let hits = [(1.02 + 4.0, 5.02), (1.02 + 4.0 * a.cos(), 5.02 + 4.0 * a.sin())];
        m.add_scan(1.02, 5.02, 0.0, &hits);
        let mid = a / 2.0;
        assert_eq!(value(&m, 1.02 + 1.0 * mid.cos(), 5.02 + 1.0 * mid.sin()), FREE, "near the sensor: cleared");
        assert_eq!(value(&m, 1.02 + 3.0 * mid.cos(), 5.02 + 3.0 * mid.sin()), UNKNOWN, "far between the beams: unknown");
    }

    #[test]
    fn beams_without_returns_clear_space_out_to_the_edge() {
        let mut m = mapper();
        // one return straight ahead; every other direction has none
        // (sensor inside a cell, not on a cell boundary, so beams along the axes don't straddle two rows)
        m.add_scan(5.02, 5.02, 0.0, &[(7.02, 5.02)]);
        assert_eq!(value(&m, 5.02, 8.0), FREE, "90 degrees left had no return");
        assert_eq!(value(&m, 2.0, 5.02), FREE, "behind had no return");
        assert_eq!(value(&m, 8.0, 5.02), UNKNOWN, "behind the one hit stays unknown");
        assert!(m.known_fraction() > 0.3);
    }
}
