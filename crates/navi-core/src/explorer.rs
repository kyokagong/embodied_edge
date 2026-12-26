//! Enclosed-space autonomous exploration engine for Lingxi X2:
//! - 0.10 m 2D occupancy grid + `visual_seen` coverage mask
//! - Dual-frontier detection (geometric unknown-boundary + visually unseen occupied surfaces)
//! - A* 8-connected path planner with 0.45 m robot safety inflation & unreachable-frontier blacklist
//! - Turn-then-Walk controller tailored to X2's 120-deg forward-only E1R LiDAR FOV
//! - Mandatory loop-closure return to `(0, 0)` before `stop_mapping`
use base64::{engine::general_purpose::STANDARD as B64, Engine as _};
use edge_core::x2_nav::{ExploreLiveGridPreview, MapWorldPose};
use std::{
    cmp::Ordering,
    collections::{BinaryHeap, HashMap, HashSet, VecDeque},
};

pub const CELL_RES_M: f64 = 0.10;
pub const INFLATION_RADIUS_CELLS: i32 = 3; // 0.30m (0.60m corridor clearance for 0.45m X2 body)

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum CellState {
    Unknown = 0,
    Free = 1,
    Occupied = 2,
}

#[derive(Clone, Debug)]
pub struct ExploreGrid {
    pub bounds_m: [f64; 4], // [min_x, max_x, min_y, max_y]
    pub width: usize,
    pub height: usize,
    pub cells: Vec<CellState>,
    pub occ_score: Vec<i8>,
    pub low_obs_ttl: Vec<u8>,
    pub visual_seen: Vec<bool>,
    pub blacklisted: HashSet<(i32, i32)>,
}

impl ExploreGrid {
    pub fn new(bounds_m: [f64; 4]) -> Self {
        let width = (((bounds_m[1] - bounds_m[0]) / CELL_RES_M).ceil() as usize).clamp(20, 600);
        let height = (((bounds_m[3] - bounds_m[2]) / CELL_RES_M).ceil() as usize).clamp(20, 600);
        let n = width * height;
        Self {
            bounds_m,
            width,
            height,
            cells: vec![CellState::Unknown; n],
            occ_score: vec![0; n],
            low_obs_ttl: vec![0; n],
            visual_seen: vec![false; n],
            blacklisted: HashSet::new(),
        }
    }

    pub fn world_to_grid(&self, x_m: f64, y_m: f64) -> Option<(i32, i32)> {
        let gx = ((x_m - self.bounds_m[0]) / CELL_RES_M).floor() as i32;
        let gy = ((y_m - self.bounds_m[2]) / CELL_RES_M).floor() as i32;
        if gx >= 0 && gy >= 0 && (gx as usize) < self.width && (gy as usize) < self.height {
            Some((gx, gy))
        } else {
            None
        }
    }

    pub fn grid_to_world(&self, gx: i32, gy: i32) -> (f64, f64) {
        (
            self.bounds_m[0] + (gx as f64 + 0.5) * CELL_RES_M,
            self.bounds_m[2] + (gy as f64 + 0.5) * CELL_RES_M,
        )
    }

    fn idx(&self, gx: i32, gy: i32) -> usize {
        (gy as usize) * self.width + (gx as usize)
    }

    pub fn in_bounds(&self, gx: i32, gy: i32) -> bool {
        gx >= 0 && gy >= 0 && (gx as usize) < self.width && (gy as usize) < self.height
    }

    /// Raycast E1R LiDAR BEV points (`points_mm` flat `[x0, y0, x1, y1, ...]`) in robot frame.
    pub fn ingest_lidar_bev(&mut self, pose: MapWorldPose, points_mm: &[i16]) {
        let Some((rx, ry)) = self.world_to_grid(pose.x_m, pose.y_m) else {
            return;
        };
        // Age out low-obstacle protection TTL so moved objects eventually clear,
        // while preventing overhead chest LiDAR rays from wiping out active RGB-D floor obstacles.
        for ttl in &mut self.low_obs_ttl {
            if *ttl > 0 {
                *ttl -= 1;
            }
        }
        // Mark immediate footprint around robot as Free (clearing transient self-noise)
        for dy in -2..=2 {
            for dx in -2..=2 {
                if dx * dx + dy * dy <= 4 && self.in_bounds(rx + dx, ry + dy) {
                    let i = self.idx(rx + dx, ry + dy);
                    self.occ_score[i] = -3;
                    self.low_obs_ttl[i] = 0;
                    self.cells[i] = CellState::Free;
                }
            }
        }
        let (sy, cy) = pose.yaw_rad.sin_cos();
        for pair in points_mm.chunks_exact(2) {
            let lx = pair[0] as f64 * 0.001;
            let ly = pair[1] as f64 * 0.001;
            let dist = (lx * lx + ly * ly).sqrt();
            if dist < 0.30 || dist > 6.0 {
                continue;
            }
            let wx = pose.x_m + cy * lx - sy * ly;
            let wy = pose.y_m + sy * lx + cy * ly;
            let steps = ((dist / (CELL_RES_M * 0.7)).ceil() as usize).max(1);
            for s in 1..steps {
                let t = s as f64 / steps as f64;
                let px = pose.x_m + (wx - pose.x_m) * t;
                let py = pose.y_m + (wy - pose.y_m) * t;
                if let Some((gx, gy)) = self.world_to_grid(px, py) {
                    let i = self.idx(gx, gy);
                    // Preserve cells recently marked by downward RGB-D floor obstacle detector
                    if self.low_obs_ttl[i] > 0 {
                        continue;
                    }
                    // Ray pass-through decrements occupancy log-odds so single-frame LiDAR noise clears cleanly
                    self.occ_score[i] = (self.occ_score[i] - 1).max(-4);
                    if self.occ_score[i] <= 0 {
                        self.cells[i] = CellState::Free;
                    }
                }
            }
            if let Some((ex, ey)) = self.world_to_grid(wx, wy) {
                let i = self.idx(ex, ey);
                self.occ_score[i] = (self.occ_score[i] + 2).min(6);
                if self.occ_score[i] >= 2 {
                    self.cells[i] = CellState::Occupied;
                }
            }
        }
    }

    /// Fuse downward RGB-D low floor obstacle points (`low_points_mm` flat `[x0, y0, ...]`, robot frame)
    /// into the 2D occupancy grid with short-term protection against overhead chest LiDAR ray clearing.
    pub fn ingest_low_obstacles(&mut self, pose: MapWorldPose, low_points_mm: &[i16]) {
        if low_points_mm.len() < 2 {
            return;
        }
        let (sy, cy) = pose.yaw_rad.sin_cos();
        for pair in low_points_mm.chunks_exact(2) {
            let lx = pair[0] as f64 * 0.001;
            let ly = pair[1] as f64 * 0.001;
            let dist = (lx * lx + ly * ly).sqrt();
            if !(0.22..=2.25).contains(&dist) {
                continue;
            }
            let wx = pose.x_m + cy * lx - sy * ly;
            let wy = pose.y_m + sy * lx + cy * ly;
            if let Some((gx, gy)) = self.world_to_grid(wx, wy) {
                let i = self.idx(gx, gy);
                self.occ_score[i] = (self.occ_score[i] + 3).clamp(3, 6);
                self.low_obs_ttl[i] = 15; // ~3s at 5 Hz
                self.cells[i] = CellState::Occupied;
            }
        }
    }

    /// Mark cells within the head RGB camera FoV wedge as visually observed (occluded by obstacles).
    pub fn mark_visual_fov(&mut self, pose: MapWorldPose, head_yaw: f64, hfov_rad: f64, max_range_m: f64) {
        let center_yaw = pose.yaw_rad + head_yaw;
        let rays = 25usize;
        let steps = ((max_range_m / CELL_RES_M).ceil() as usize).max(1);
        for r in 0..rays {
            let frac = (r as f64 / (rays - 1) as f64) - 0.5;
            let ang = center_yaw + frac * hfov_rad;
            let (sa, ca) = ang.sin_cos();
            for s in 1..=steps {
                let d = s as f64 * CELL_RES_M;
                let wx = pose.x_m + ca * d;
                let wy = pose.y_m + sa * d;
                let Some((gx, gy)) = self.world_to_grid(wx, wy) else {
                    break;
                };
                let i = self.idx(gx, gy);
                self.visual_seen[i] = true;
                if self.cells[i] == CellState::Occupied {
                    break;
                }
            }
        }
    }

    pub fn is_inflated_obstacle(&self, gx: i32, gy: i32) -> bool {
        if !self.in_bounds(gx, gy) {
            return true;
        }
        let r2 = INFLATION_RADIUS_CELLS * INFLATION_RADIUS_CELLS;
        for dy in -INFLATION_RADIUS_CELLS..=INFLATION_RADIUS_CELLS {
            for dx in -INFLATION_RADIUS_CELLS..=INFLATION_RADIUS_CELLS {
                if dx * dx + dy * dy > r2 {
                    continue;
                }
                let nx = gx + dx;
                let ny = gy + dy;
                if !self.in_bounds(nx, ny) {
                    return true;
                }
                if self.cells[self.idx(nx, ny)] == CellState::Occupied {
                    return true;
                }
            }
        }
        false
    }

    pub fn stats(&self) -> (usize, usize) {
        let mut free = 0;
        let mut occ = 0;
        for &c in &self.cells {
            match c {
                CellState::Free => free += 1,
                CellState::Occupied => occ += 1,
                CellState::Unknown => {}
            }
        }
        (free, occ)
    }

    /// Dual-frontier targets: returns `(geometric_frontiers, visual_frontiers)` in world coordinates.
    pub fn find_dual_frontiers(&self) -> (Vec<(f64, f64)>, Vec<(f64, f64)>) {
        let mut geo_cells = Vec::new();
        let mut vis_cells = Vec::new();
        for gy in 1..(self.height as i32 - 1) {
            for gx in 1..(self.width as i32 - 1) {
                let i = self.idx(gx, gy);
                if self.cells[i] != CellState::Free || self.is_inflated_obstacle(gx, gy) {
                    continue;
                }
                if self.blacklisted.contains(&(gx / 4, gy / 4)) {
                    continue;
                }
                let neighbors = [
                    self.cells[self.idx(gx - 1, gy)],
                    self.cells[self.idx(gx + 1, gy)],
                    self.cells[self.idx(gx, gy - 1)],
                    self.cells[self.idx(gx, gy + 1)],
                ];
                if neighbors.contains(&CellState::Unknown) {
                    geo_cells.push((gx, gy));
                } else if !self.visual_seen[i] {
                    vis_cells.push((gx, gy));
                }
            }
        }
        (self.cluster_cells(&geo_cells, 3), self.cluster_cells(&vis_cells, 4))
    }

    fn cluster_cells(&self, cells: &[(i32, i32)], min_size: usize) -> Vec<(f64, f64)> {
        let set: HashSet<(i32, i32)> = cells.iter().copied().collect();
        let mut visited: HashSet<(i32, i32)> = HashSet::new();
        let mut out = Vec::new();
        for &start in cells {
            if visited.contains(&start) {
                continue;
            }
            let mut q = VecDeque::new();
            q.push_back(start);
            visited.insert(start);
            let mut cluster = Vec::new();
            while let Some((cx, cy)) = q.pop_front() {
                cluster.push((cx, cy));
                for dy in -1..=1 {
                    for dx in -1..=1 {
                        if dx == 0 && dy == 0 {
                            continue;
                        }
                        let nb = (cx + dx, cy + dy);
                        if set.contains(&nb) && !visited.contains(&nb) {
                            visited.insert(nb);
                            q.push_back(nb);
                        }
                    }
                }
            }
            if cluster.len() >= min_size {
                let sx: i64 = cluster.iter().map(|c| c.0 as i64).sum();
                let sy: i64 = cluster.iter().map(|c| c.1 as i64).sum();
                let mx = (sx as f64 / cluster.len() as f64).round() as i32;
                let my = (sy as f64 / cluster.len() as f64).round() as i32;
                out.push(self.grid_to_world(mx, my));
            }
        }
        out
    }

    pub fn blacklist_world(&mut self, wx: f64, wy: f64) {
        if let Some((gx, gy)) = self.world_to_grid(wx, wy) {
            self.blacklisted.insert((gx / 4, gy / 4));
        }
    }

    /// 8-connected A* planner on the inflated occupancy grid.
    pub fn plan_path(&self, start: (f64, f64), goal: (f64, f64)) -> Option<Vec<(f64, f64)>> {
        let s = self.world_to_grid(start.0, start.1)?;
        let g = self.world_to_grid(goal.0, goal.1)?;

        #[derive(Copy, Clone, Eq, PartialEq)]
        struct Node {
            f: i32,
            g: i32,
            pos: (i32, i32),
        }
        impl Ord for Node {
            fn cmp(&self, other: &Self) -> Ordering {
                other.f.cmp(&self.f).then_with(|| other.g.cmp(&self.g))
            }
        }
        impl PartialOrd for Node {
            fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
                Some(self.cmp(other))
            }
        }

        let h = |a: (i32, i32), b: (i32, i32)| -> i32 {
            let dx = (a.0 - b.0).abs();
            let dy = (a.1 - b.1).abs();
            10 * (dx + dy) - 6 * dx.min(dy)
        };

        let mut open = BinaryHeap::new();
        let mut g_score: HashMap<(i32, i32), i32> = HashMap::new();
        let mut came_from: HashMap<(i32, i32), (i32, i32)> = HashMap::new();
        g_score.insert(s, 0);
        open.push(Node {
            f: h(s, g),
            g: 0,
            pos: s,
        });

        let dirs = [
            (1, 0, 10),
            (-1, 0, 10),
            (0, 1, 10),
            (0, -1, 10),
            (1, 1, 14),
            (1, -1, 14),
            (-1, 1, 14),
            (-1, -1, 14),
        ];

        let mut expansions = 0usize;
        while let Some(cur) = open.pop() {
            if cur.pos == g || ((cur.pos.0 - g.0).abs() <= 1 && (cur.pos.1 - g.1).abs() <= 1) {
                let mut path = vec![self.grid_to_world(cur.pos.0, cur.pos.1)];
                let mut p = cur.pos;
                while let Some(&prev) = came_from.get(&p) {
                    path.push(self.grid_to_world(prev.0, prev.1));
                    p = prev;
                }
                path.reverse();
                return Some(path);
            }
            expansions += 1;
            if expansions > 25_000 {
                break;
            }
            if cur.g > *g_score.get(&cur.pos).unwrap_or(&i32::MAX) {
                continue;
            }
            for &(dx, dy, cost) in &dirs {
                let nb = (cur.pos.0 + dx, cur.pos.1 + dy);
                if !self.in_bounds(nb.0, nb.1) {
                    continue;
                }
                let cell = self.cells[self.idx(nb.0, nb.1)];
                if cell != CellState::Free {
                    continue;
                }
                // Allow stepping out of start neighborhood even if close to furniture, enforce inflation elsewhere
                let near_start = (nb.0 - s.0).abs() <= 4 && (nb.1 - s.1).abs() <= 4;
                if !near_start && self.is_inflated_obstacle(nb.0, nb.1) {
                    continue;
                }
                let tent = cur.g + cost;
                if tent < *g_score.get(&nb).unwrap_or(&i32::MAX) {
                    g_score.insert(nb, tent);
                    came_from.insert(nb, cur.pos);
                    open.push(Node {
                        f: tent + h(nb, g),
                        g: tent,
                        pos: nb,
                    });
                }
            }
        }
        None
    }

    /// Fallback frontier: BFS from `start` to find the farthest navigable Free cell (>= 0.55m away)
    /// when regular unknown-boundary clusters are tight around indoor furniture.
    pub fn farthest_reachable_free(&self, start: (f64, f64)) -> Option<((f64, f64), Vec<(f64, f64)>)> {
        let s = self.world_to_grid(start.0, start.1)?;
        let mut q = VecDeque::new();
        let mut visited: HashSet<(i32, i32)> = HashSet::new();
        let mut came_from: HashMap<(i32, i32), (i32, i32)> = HashMap::new();
        q.push_back(s);
        visited.insert(s);
        let mut best_cell: Option<((i32, i32), f64)> = None;
        let dirs = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)];
        while let Some(cur) = q.pop_front() {
            let (wx, wy) = self.grid_to_world(cur.0, cur.1);
            let dist = ((wx - start.0).powi(2) + (wy - start.1).powi(2)).sqrt();
            if dist >= 0.55
                && !self.is_inflated_obstacle(cur.0, cur.1)
                && !self.blacklisted.contains(&(cur.0 / 4, cur.1 / 4))
            {
                if best_cell.map_or(true, |b| dist > b.1) {
                    best_cell = Some((cur, dist));
                }
            }
            if visited.len() > 8000 {
                break;
            }
            for &(dx, dy) in &dirs {
                let nb = (cur.0 + dx, cur.1 + dy);
                if !self.in_bounds(nb.0, nb.1) || visited.contains(&nb) {
                    continue;
                }
                if self.cells[self.idx(nb.0, nb.1)] != CellState::Free {
                    continue;
                }
                let near_start = (nb.0 - s.0).abs() <= 4 && (nb.1 - s.1).abs() <= 4;
                if !near_start && self.is_inflated_obstacle(nb.0, nb.1) {
                    continue;
                }
                visited.insert(nb);
                came_from.insert(nb, cur);
                q.push_back(nb);
            }
        }
        let (goal_cell, _) = best_cell?;
        let mut path = vec![self.grid_to_world(goal_cell.0, goal_cell.1)];
        let mut p = goal_cell;
        while let Some(&prev) = came_from.get(&p) {
            path.push(self.grid_to_world(prev.0, prev.1));
            p = prev;
        }
        path.reverse();
        Some((self.grid_to_world(goal_cell.0, goal_cell.1), path))
    }

    /// Encode compact 2-bit-per-cell live preview for console real-time exploration map canvas.
    pub fn build_live_preview(
        &self,
        frontiers: &[(f64, f64)],
        path: &[(f64, f64)],
        target: Option<(f64, f64)>,
    ) -> ExploreLiveGridPreview {
        let n = self.cells.len();
        let mut packed = vec![0u8; (n + 3) / 4];
        for i in 0..n {
            let code: u8 = match self.cells[i] {
                CellState::Unknown => 0,
                CellState::Free => {
                    if self.visual_seen[i] {
                        3
                    } else {
                        1
                    }
                }
                CellState::Occupied => 2,
            };
            packed[i >> 2] |= (code & 0x03) << ((i & 3) * 2);
        }
        ExploreLiveGridPreview {
            bounds_m: self.bounds_m,
            width: self.width as u32,
            height: self.height as u32,
            resolution_m: CELL_RES_M,
            cells_b64: B64.encode(&packed),
            frontiers_xy: frontiers.iter().take(24).map(|&(x, y)| [x, y]).collect(),
            path_xy: path.iter().take(64).map(|&(x, y)| [x, y]).collect(),
            target_xy: target.map(|(x, y)| [x, y]),
        }
    }
}

/// Fused LiDAR + downward RGB-D obstacle envelope passed into `turn_then_walk_command`.
#[derive(Clone, Copy, Debug, Default)]
pub struct ObstacleShield {
    /// Minimum forward distance within `|y| <= 0.36 m` body corridor (LiDAR ∪ RGB-D low obstacles).
    pub corridor_front_m: Option<f64>,
    /// Minimum front-sector distance (LiDAR ∪ RGB-D).
    pub front_nearest_m: Option<f64>,
    /// Minimum left-side distance (LiDAR ∪ RGB-D).
    pub left_nearest_m: Option<f64>,
    /// Minimum right-side distance (LiDAR ∪ RGB-D).
    pub right_nearest_m: Option<f64>,
    /// True when downward RGB-D detects a floor drop-off / step-down (`z_gnd < -0.09 m`).
    pub floor_dropoff: bool,
}

/// Turn-then-Walk safe velocity command respecting X2's 120-deg forward-only E1R LiDAR FOV,
/// downward RGB-D low-obstacle/drop-off shield, and X2 locomotion stepping deadzone thresholds.
/// Returns `(vx_m_s, vy_m_s, wz_rad_s, blocked, hard_stop)`.
pub fn turn_then_walk_command(
    pose: MapWorldPose,
    waypoint: (f64, f64),
    shield: ObstacleShield,
) -> (f64, f64, f64, bool, bool) {
    // Hard zero-velocity AEB stop on floor drop-off or close obstacle inside foot corridor (< 0.52 m base_link)
    // leaving ~18-22 cm physical air gap before contact after bipedal stopping-step inertia.
    if shield.floor_dropoff || shield.corridor_front_m.is_some_and(|d| d < 0.52) {
        return (0.0, 0.0, 0.0, true, true);
    }
    let dx = waypoint.0 - pose.x_m;
    let dy = waypoint.1 - pose.y_m;
    let dist = (dx * dx + dy * dy).sqrt();
    if dist < 0.22 {
        return (0.0, 0.0, 0.0, false, false);
    }
    let desired_yaw = dy.atan2(dx);
    let mut err = desired_yaw - pose.yaw_rad;
    while err > std::f64::consts::PI {
        err -= std::f64::consts::TAU;
    }
    while err < -std::f64::consts::PI {
        err += std::f64::consts::TAU;
    }
    // Rotate in place when heading error exceeds ~45 deg (0.78 rad), using higher angular speed
    // (0.65..0.85 rad/s) required for Lingxi X2 Ultra to overcome static floor friction.
    if err.abs() > 0.78 {
        let mag = (err.abs() * 0.90).clamp(0.65, 0.85);
        let wz = if err >= 0.0 { mag } else { -mag };
        return (0.0, 0.0, wz, false, false);
    }
    // Forward corridor & sector shield (high LiDAR + low RGB-D): rotate away toward the clearer side!
    if shield.corridor_front_m.is_some_and(|d| d < 0.72)
        || shield.front_nearest_m.is_some_and(|d| d < 0.62)
    {
        let l = shield.left_nearest_m.unwrap_or(2.5);
        let r = shield.right_nearest_m.unwrap_or(2.5);
        let escape_wz = if l >= r { 0.75 } else { -0.75 };
        return (0.0, 0.0, escape_wz, true, false);
    }
    // Forward arc walk: verified 0.25..0.35 m/s reliably steps on hardware; blend steering smoothly,
    // forbidding tight turns into a close lateral obstacle (< 0.38 m).
    let vx = (dist * 0.45).clamp(0.26, 0.34);
    let mut wz = if err.abs() > 0.08 {
        (err * 1.10).clamp(-0.65, 0.65)
    } else {
        0.0
    };
    if shield.left_nearest_m.is_some_and(|d| d < 0.38) && wz > 0.0 {
        wz = 0.0;
    }
    if shield.right_nearest_m.is_some_and(|d| d < 0.38) && wz < 0.0 {
        wz = 0.0;
    }
    (vx, 0.0, wz, false, false)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn explore_grid_raycast_dual_frontier_and_astar() {
        let mut grid = ExploreGrid::new([-4.0, 4.0, -4.0, 4.0]);
        let origin = MapWorldPose {
            x_m: 0.0,
            y_m: 0.0,
            z_m: 0.0,
            yaw_rad: 0.0,
        };
        // Simulate LiDAR rays forward + left + right out to 2.5m
        let mut pts = Vec::new();
        for deg in (-60..=60).step_by(3) {
            let a = (deg as f64).to_radians();
            pts.push((2500.0 * a.cos()) as i16);
            pts.push((2500.0 * a.sin()) as i16);
        }
        grid.ingest_lidar_bev(origin, &pts);
        let (free, occ) = grid.stats();
        assert!(free > 50);
        assert!(occ > 10);

        let (geo, _vis) = grid.find_dual_frontiers();
        assert!(!geo.is_empty(), "expected geometric frontiers around explored wedge");

        // Plan a path inside free space
        let path = grid.plan_path((0.0, 0.0), (1.4, 0.0)).expect("astar path");
        assert!(path.len() >= 5);

        // Verify Turn-then-Walk enforces stepping thresholds, corridor shield, and drop-off hard stop
        let clear = ObstacleShield {
            corridor_front_m: Some(2.0),
            front_nearest_m: Some(2.0),
            left_nearest_m: Some(1.5),
            right_nearest_m: Some(1.0),
            floor_dropoff: false,
        };
        let (vx_turn, _, wz_turn, blocked, hard_stop) =
            turn_then_walk_command(origin, (-1.0, 0.0), clear);
        assert_eq!(vx_turn, 0.0);
        assert!(wz_turn.abs() >= 0.65);
        assert!(!blocked && !hard_stop);

        let (vx_fwd, _, _, blk_fwd, hs_fwd) =
            turn_then_walk_command(origin, (0.5, 0.0), clear);
        assert!(vx_fwd >= 0.26);
        assert!(!blk_fwd && !hs_fwd);

        let (vx_blk, _, wz_blk, is_blk, is_hs) = turn_then_walk_command(
            origin,
            (1.0, 0.0),
            ObstacleShield {
                corridor_front_m: Some(0.60),
                front_nearest_m: Some(0.60),
                left_nearest_m: Some(2.0),
                right_nearest_m: Some(0.5),
                floor_dropoff: false,
            },
        );
        assert_eq!(vx_blk, 0.0);
        assert!(wz_blk >= 0.65); // rotates left toward clearer side
        assert!(is_blk && !is_hs);

        // Close floor obstacle (<0.52m) or drop-off must immediately zero-velocity stop
        let (vx_hs, _, wz_hs, blk_hs, hs_flag) = turn_then_walk_command(
            origin,
            (1.0, 0.0),
            ObstacleShield {
                corridor_front_m: Some(0.48),
                front_nearest_m: Some(0.48),
                left_nearest_m: Some(2.0),
                right_nearest_m: Some(2.0),
                floor_dropoff: false,
            },
        );
        assert_eq!((vx_hs, wz_hs), (0.0, 0.0));
        assert!(blk_hs && hs_flag);

        let (vx_drop, _, wz_drop, blk_drop, hs_drop) = turn_then_walk_command(
            origin,
            (1.0, 0.0),
            ObstacleShield {
                floor_dropoff: true,
                ..clear
            },
        );
        assert_eq!((vx_drop, wz_drop), (0.0, 0.0));
        assert!(blk_drop && hs_drop);

        // Verify live preview encoding and farthest reachable fallback
        let prev = grid.build_live_preview(&geo, &path, Some((1.4, 0.0)));
        assert_eq!(prev.width, grid.width as u32);
        assert!(!prev.cells_b64.is_empty());
        assert!(grid.farthest_reachable_free((0.0, 0.0)).is_some());
    }

    #[test]
    fn low_rgbd_obstacles_survive_overhead_lidar_rays() {
        let mut grid = ExploreGrid::new([-4.0, 4.0, -4.0, 4.0]);
        let origin = MapWorldPose::default();
        // Low box detected by RGB-D at (1.0, 0.0)
        grid.ingest_low_obstacles(origin, &[1000, 0]);
        let c = grid.world_to_grid(1.0, 0.0).unwrap();
        assert_eq!(grid.cells[(c.1 as usize) * grid.width + (c.0 as usize)], CellState::Occupied);
        // Chest LiDAR rays passing overhead to wall at 2.5 m must NOT clear the active low obstacle
        grid.ingest_lidar_bev(origin, &[2500, 0]);
        grid.ingest_lidar_bev(origin, &[2500, 0]);
        assert_eq!(grid.cells[(c.1 as usize) * grid.width + (c.0 as usize)], CellState::Occupied);
    }

    #[test]
    fn log_odds_raycast_clears_transient_single_frame_noise() {
        let mut grid = ExploreGrid::new([-4.0, 4.0, -4.0, 4.0]);
        let origin = MapWorldPose::default();
        // Single noise hit at (1.0, 0.0)
        grid.ingest_lidar_bev(origin, &[1000, 0]);
        let c = grid.world_to_grid(1.0, 0.0).unwrap();
        assert_eq!(grid.cells[(c.1 as usize) * grid.width + (c.0 as usize)], CellState::Occupied);
        // Two clear rays passing through (1.0, 0.0) to (2.5, 0.0) must clear the noise back to Free
        grid.ingest_lidar_bev(origin, &[2500, 0]);
        grid.ingest_lidar_bev(origin, &[2500, 0]);
        assert_eq!(grid.cells[(c.1 as usize) * grid.width + (c.0 as usize)], CellState::Free);
    }
}
