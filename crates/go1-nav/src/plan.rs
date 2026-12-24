//! A way around obstacles and trenches on a height map.
//!
//! A* over the map cells. A step higher or deeper than the robot can walk is blocked, with a margin for the
//! body. Ground that the cameras should see but do not is a hole: the edge of a trench hides its bottom.
//! Other unknown ground may be planned through, at a cost; it is seen before the robot gets there.

use crate::route::Point;
use std::collections::{BinaryHeap, HashMap};

/// Half the body width and a margin, m. Closer than SOFT costs more.
const BODY: f32 = 0.24;
const SOFT: f32 = 0.45;
/// Where the front camera must see the ground: its place ahead of the body centre, the distance ahead of it, m,
/// and the half width per metre of distance. Well inside its real view, because the robot turns while it looks.
const EYE: f32 = 0.27;
const SEEN: (f32, f32) = (0.35, 0.85);
const SEEN_SIDE: f32 = 0.6;
/// Looks in a row without ground before a cell is a hole.
const HOLE: u8 = 4;
/// The robot may leave a bad place: cells this near are only expensive.
const LEAVE: f32 = 0.30;
/// Steer to a point this far along the way.
const AHEAD: f32 = 0.7;

/// The map: `side` cells of `cell` m around the robot. `ground` gives the height and its variance, None for unknown.
pub struct View<'a> { pub side: usize, pub cell: f32, pub ground: &'a dyn Fn(f32, f32) -> Option<(f32, f32)> }

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Way { To(Point), None }

pub struct Planner {
    /// Highest step the walking policy takes, m.
    pub step: f32,
    holes: HashMap<(i32, i32), u8>,
    /// Cells of the last survey that the robot must not touch: steps, edges, holes. Index in the map.
    walls: Vec<i32>,
    cost: Vec<f32>,
    height: Vec<f32>,
    /// Variance of the height.
    doubt: Vec<f32>,
    best: Vec<f32>,
    from: Vec<u32>,
}

#[derive(PartialEq)]
struct Node(f32, u32);
impl Eq for Node {}
impl Ord for Node { fn cmp(&self, o: &Node) -> std::cmp::Ordering { o.0.total_cmp(&self.0).then(o.1.cmp(&self.1)) } }
impl PartialOrd for Node { fn partial_cmp(&self, o: &Node) -> Option<std::cmp::Ordering> { Some(self.cmp(o)) } }

impl Planner {
    pub fn new(step: f32) -> Planner {
        Planner { step, holes: HashMap::new(), walls: vec![], cost: vec![], height: vec![], doubt: vec![], best: vec![], from: vec![] }
    }

    /// Find what the robot must not touch around `at`. Call it for each new picture: a hole needs several looks.
    /// Returns the middle of each such cell.
    pub fn survey(&mut self, map: &View, at: Point, yaw: f32) -> Vec<Point> {
        let (n, c) = (map.side as i32, map.cell);
        let (ox, oy) = ((at[0] / c).floor() as i32 - n / 2, (at[1] / c).floor() as i32 - n / 2);
        let xy = |i: i32| -> Point { [(ox + i % n) as f32 * c + c / 2., (oy + i / n) as f32 * c + c / 2.] };
        let cells = (n * n) as usize;
        self.height.clear();
        self.doubt.clear();
        for i in 0..cells as i32 {
            let p = xy(i);
            let (h, v) = (map.ground)(p[0], p[1]).unwrap_or((f32::NAN, 0.));
            self.height.push(h);
            self.doubt.push(v);
        }

        // A camera misses single cells. Fill them from the cells around when most of those are known.
        let raw = std::mem::take(&mut self.height);
        self.height = (0..cells).map(|i| {
            if !raw[i].is_nan() { return raw[i]; }
            let (x, y) = (i as i32 % n, i as i32 / n);
            let (mut sum, mut k) = (0., 0);
            for (dx, dy) in [(1, 0), (0, 1), (-1, 0), (0, -1), (1, 1), (-1, -1), (1, -1), (-1, 1)] {
                let (u, v) = (x + dx, y + dy);
                if u < 0 || v < 0 || u >= n || v >= n { continue; }
                let h = raw[(v * n + u) as usize];
                if !h.is_nan() { sum += h; k += 1; }
            }
            if k >= 5 { sum / k as f32 } else { f32::NAN }
        }).collect();

        // Holes: remembered until the ground there is seen.
        let height = &self.height;
        let index = |k: &(i32, i32)| { let (x, y) = (k.0 - ox, k.1 - oy); (x >= 0 && y >= 0 && x < n && y < n).then_some((y * n + x) as usize) };
        self.holes.retain(|k, _| index(k).is_some_and(|i| height[i].is_nan()));
        let (s, co) = yaw.sin_cos();
        let r = ((EYE + SEEN.1) * 1.2 / c) as i32 + 1;
        for dy in -r..=r { for dx in -r..=r {
            let i = (n / 2 + dy) * n + n / 2 + dx;
            let p = xy(i);
            let (dx, dy) = (p[0] - at[0], p[1] - at[1]);
            let (ahead, side) = (co * dx + s * dy - EYE, (co * dy - s * dx).abs());
            if (SEEN.0..SEEN.1).contains(&ahead) && side < SEEN_SIDE * ahead && self.height[i as usize].is_nan() {
                let k = self.holes.entry((ox + i % n, oy + i / n)).or_insert(0);
                *k = k.saturating_add(1);
            }
        } }

        // Cost of each cell: 1 for good ground, INFINITY for blocked.
        self.cost.clear();
        self.cost.resize(cells, 1.);
        let mut walls = std::mem::take(&mut self.walls);
        walls.clear();
        for y in 0..n { for x in 0..n {
            let i = (y * n + x) as usize;
            let h = self.height[i];
            if h.is_nan() { self.cost[i] = 2.; continue; }
            // A difference that can be an error of the cameras is not a step.
            let mut rise = 0f32;
            for (dx, dy) in [(1, 0), (0, 1), (-1, 0), (0, -1), (1, 1), (-1, -1), (1, -1), (-1, 1), (2, 0), (0, 2), (-2, 0), (0, -2)] {
                let (u, v) = (x + dx, y + dy);
                if u < 0 || v < 0 || u >= n || v >= n { continue; }
                let j = (v * n + u) as usize;
                rise = rise.max((self.height[j] - h).abs() - 2. * (self.doubt[i] + self.doubt[j]).sqrt()); // NaN is ignored by max
            }
            if rise > self.step { walls.push(i as i32); } else { self.cost[i] = 1. + 3. * (rise / self.step).powi(2); }
        } }
        walls.extend(self.holes.iter().filter(|(_, k)| **k >= HOLE).filter_map(|(k, _)| index(k)).map(|i| i as i32));
        self.walls = walls;
        self.walls.iter().map(|w| xy(*w)).collect()
    }

    /// Next point to steer to on the way from `at` (heading `yaw`) to within `near` m of `goal`. Needs a `survey` first,
    /// of the same map and place.
    pub fn plan(&mut self, map: &View, at: Point, goal: Point, near: f32) -> Way {
        let (n, c) = (map.side as i32, map.cell);
        let (ox, oy) = ((at[0] / c).floor() as i32 - n / 2, (at[1] / c).floor() as i32 - n / 2);
        let xy = |i: i32| -> Point { [(ox + i % n) as f32 * c + c / 2., (oy + i / n) as f32 * c + c / 2.] };
        let cells = (n * n) as usize;
        assert_eq!(self.cost.len(), cells, "survey first");
        let r = (SOFT / c).ceil() as i32;
        for &w in &self.walls {
            let (x, y) = (w % n, w / n);
            for dy in -r..=r { for dx in -r..=r {
                let (u, v) = (x + dx, y + dy);
                if u < 0 || v < 0 || u >= n || v >= n { continue; }
                let far = (dx as f32).hypot(dy as f32) * c;
                let k = &mut self.cost[(v * n + u) as usize];
                if far <= BODY { *k = f32::INFINITY; } else if far < SOFT { *k = k.max(1. + 6. * (SOFT - far) / (SOFT - BODY)); }
            } }
        }
        let r = (LEAVE / c) as i32;
        for dy in -r..=r { for dx in -r..=r {
            if (dx as f32).hypot(dy as f32) * c > LEAVE { continue; }
            let k = &mut self.cost[((n / 2 + dy) * n + n / 2 + dx) as usize];
            *k = k.min(10.);
        } }

        // A*. A goal outside the map: leave it at the border cell with the shortest way in total.
        let left = |i: i32| { let p = xy(i); (p[0] - goal[0]).hypot(p[1] - goal[1]) };
        self.best.clear();
        self.best.resize(cells, f32::INFINITY);
        self.from.clear();
        self.from.resize(cells, u32::MAX);
        let start = n / 2 * n + n / 2;
        self.best[start as usize] = 0.;
        let mut open = BinaryHeap::from([Node(left(start), start as u32)]);
        let mut end = None;
        while let Some(Node(f, i)) = open.pop() {
            let i = i as i32;
            let g = self.best[i as usize];
            if f > g + left(i) + 1e-3 { continue; } // old entry
            let (x, y) = (i % n, i / n);
            if left(i) <= near.max(c) || x == 0 || y == 0 || x == n - 1 || y == n - 1 { end = Some(i); break; }
            for (dx, dy) in [(1, 0), (0, 1), (-1, 0), (0, -1), (1, 1), (-1, -1), (1, -1), (-1, 1)] {
                let j = ((y + dy) * n + x + dx) as usize;
                let g = g + self.cost[j] * c * if dx != 0 && dy != 0 { 1.4142 } else { 1. };
                if g < self.best[j] { self.best[j] = g; self.from[j] = i as u32; open.push(Node(g + left(j as i32), j as u32)); }
            }
        }
        let Some(mut i) = end else { return Way::None };
        let mut path = vec![i];
        while self.from[i as usize] != u32::MAX { i = self.from[i as usize] as i32; path.push(i); }
        path.reverse();
        // The farthest point near enough with a straight free line to it. No cell on the line may cost more than the path.
        let mut to = path[0];
        let (mut length, mut worst) = (0., self.cost[start as usize]);
        for w in path.windows(2) {
            let (a, b) = (xy(w[0]), xy(w[1]));
            length += (a[0] - b[0]).hypot(a[1] - b[1]);
            worst = worst.max(self.cost[w[1] as usize]);
            let steps = (length / c * 2.) as i32 + 1;
            let free = (1..=steps).all(|k| {
                let t = k as f32 / steps as f32;
                let p = [at[0] + t * (b[0] - at[0]), at[1] + t * (b[1] - at[1])];
                let (x, y) = ((p[0] / c).floor() as i32 - ox, (p[1] / c).floor() as i32 - oy);
                self.cost[(y * n + x) as usize] <= worst + 0.5
            });
            if free { to = w[1]; }
            if length > AHEAD { break; }
        }
        Way::To(if left(to) <= near.max(c) { if near > 0.3 { xy(to) } else { goal } } else { xy(to) })
    }
}

/// Half length and half width of the robot with its legs, m, and the gap to keep.
const HALF: (f32, f32) = (0.34, 0.20);
const GAP: f32 = 0.08;
/// The middle of the robot, inside its feet. An edge under the nose must still count.
const UNDER: (f32, f32) = (0.18, 0.12);

/// How far the robot can go in a straight line before it touches one of `walls`, m. `way`: direction of travel in the
/// frame of the body (forward, left), any length. INFINITY: nothing in the way.
/// Cells under the middle of the robot do not count: it already stands over them.
pub fn free(walls: &[Point], at: Point, yaw: f32, way: [f32; 2]) -> f32 {
    let speed = way[0].hypot(way[1]);
    if speed < 1e-3 { return f32::INFINITY; }
    let (f, l) = (way[0] / speed, way[1] / speed);
    let (s, c) = yaw.sin_cos();
    let along = HALF.0 * f.abs() + HALF.1 * l.abs();
    let across = HALF.0 * l.abs() + HALF.1 * f.abs();
    let mut best = f32::INFINITY;
    for w in walls {
        let (dx, dy) = (w[0] - at[0], w[1] - at[1]);
        let (x, y) = (c * dx + s * dy, c * dy - s * dx);
        if x.abs() < UNDER.0 && y.abs() < UNDER.1 { continue; }
        let (ahead, side) = (x * f + y * l, (y * f - x * l).abs());
        if ahead > 0. && side < across { best = best.min((ahead - along - GAP).max(0.)); }
    }
    best
}

/// How far the ground ahead has been seen, m of travel: the robot must be able to stop on ground it knows. The bottom of
/// a trench is never seen, so this shows a trench long before `survey` is sure of a hole.
pub fn seen(known: &dyn Fn(f32, f32) -> bool, at: Point, yaw: f32) -> f32 {
    const STEP: f32 = 0.05;
    const START: i32 = 15; // 0.75 m: nearer ground can be under the edge of the picture
    const HOLE: i32 = 5; // steps without ground: single cells are often missing
    let (s, c) = yaw.sin_cos();
    let ground = |k: i32| {
        let x = k as f32 * STEP;
        (-3..=3).filter(|j| { let y = *j as f32 * STEP; known(at[0] + c * x - s * y, at[1] + s * x + c * y) }).count() >= 3
    };
    let mut last = START;
    while last > 0 && !ground(last) { last -= 1; }
    let mut k = last;
    while k - last < HOLE && k < 60 { k += 1; if ground(k) { last = k; } }
    (last as f32 * STEP - HALF.0 - GAP).max(0.)
}

/// Highest speed from which the robot still stops within `free` m: 0.6 s to see and react, then 0.8 m/s2.
pub fn safe_speed(free: f32) -> f32 {
    const T: f32 = 0.6;
    const A: f32 = 0.8;
    if free.is_infinite() { return f32::INFINITY; }
    let v = -A * T + (A * A * T * T + 2. * A * free).sqrt();
    if v < 0.05 { 0. } else { v }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn free_way() {
        let wall: Vec<Point> = (-20..20).map(|i| [1.0, i as f32 * 0.05]).collect();
        let near = |a: f32, b: f32| assert!((a - b).abs() < 0.02, "{a} {b}");
        near(free(&wall, [0., 0.], 0., [0.5, 0.]), 0.58);
        assert_eq!(free(&wall, [0., 0.], 0., [-0.5, 0.]), f32::INFINITY); // away from it
        near(free(&wall, [0., 0.], -std::f32::consts::FRAC_PI_2, [0., 0.3]), 0.72); // sideways, to the left
        assert_eq!(free(&wall, [0., 1.4], 0., [0.5, 0.]), f32::INFINITY); // past its end
        assert_eq!(free(&wall, [0.7, 0.], 0., [0.5, 0.]), 0.);
        assert_eq!(free(&[[0.1, 0.1]], [0., 0.], 0., [0.5, 0.]), f32::INFINITY); // it stands on it
        assert_eq!(free(&wall, [0., 0.], 0., [0., 0.]), f32::INFINITY);
    }

    #[test]
    fn ground_seen_ahead() {
        let near = |a: f32, b: f32| assert!((a - b).abs() < 0.06, "{a} {b}");
        // Known from 0.5 to 2.2 m ahead, one missing row, then a trench at 1.4 m.
        near(seen(&|x, _| x > 0.5 && x < 2.2 && !(1.0..1.1).contains(&x), [0., 0.], 0.), 2.2 - 0.42);
        near(seen(&|x, _| x > 0.5 && x < 2.2 && !(1.4..2.0).contains(&x), [0., 0.], 0.), 1.4 - 0.42);
        near(seen(&|x, _| x < 0.6, [0., 0.], 0.), 0.6 - 0.42); // the edge is nearer than the start of the search
        assert_eq!(seen(&|_, _| false, [0., 0.], 0.), 0.);
        near(seen(&|_, y| y > -1.4, [0., 0.], -std::f32::consts::FRAC_PI_2), 1.4 - 0.42);
    }

    #[test]
    fn stops_in_time() {
        assert_eq!(safe_speed(0.), 0.);
        assert_eq!(safe_speed(f32::INFINITY), f32::INFINITY);
        for free in [0.2, 0.6, 1.2, 2.0] {
            let v = safe_speed(free);
            assert!(v > 0. && v * 0.6 + v * v / 1.6 <= free + 1e-3, "{free}: {v}");
        }
    }

    /// Walk in a world where only ground within 1.5 m in front is seen, trench bottoms never.
    fn walk(world: impl Fn(f32, f32) -> f32, goal: Point) -> (bool, Vec<Point>) {
        let mut seen: HashMap<(i32, i32), f32> = HashMap::new();
        let (mut p, mut yaw, mut way) = ([0f32, 0.], 0f32, vec![]);
        let mut planner = Planner::new(0.10);
        let c = 0.05;
        let cell = |x: f32, y: f32| ((x / c).floor() as i32, (y / c).floor() as i32);
        for _ in 0..600 {
            for i in 0..60 { for j in -30..=30 {
                let (r, a) = (0.3 + i as f32 * 0.02, yaw + j as f32 * 0.02);
                let q = [p[0] + r * a.cos(), p[1] + r * a.sin()];
                // Blocked view: something higher than the line of sight in between.
                if (1..20).any(|k| { let t = k as f32 / 20.; world(p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])) > 0.35 }) { continue; }
                let h = world(q[0], q[1]);
                if h > -0.3 { seen.insert(cell(q[0], q[1]), h); }
            } }
            let height = |x: f32, y: f32| *seen.get(&cell(x, y)).unwrap_or(&f32::NAN);
            if (p[0] - goal[0]).hypot(p[1] - goal[1]) < 0.12 { return (true, way); }
            planner.survey(&View { side: 200, cell: c, ground: &|x, y| Some((height(x, y), 0.)).filter(|h| !h.0.is_nan()) }, p, yaw);
            let Way::To(to) = planner.plan(&View { side: 200, cell: c, ground: &|x, y| Some((height(x, y), 0.)).filter(|h| !h.0.is_nan()) }, p, goal, 0.1) else { return (false, way) };
            let turn = crate::wrap((to[1] - p[1]).atan2(to[0] - p[0]) - yaw);
            yaw += turn.clamp(-0.2, 0.2);
            if turn.abs() < 0.6 { p = [p[0] + 0.06 * yaw.cos(), p[1] + 0.06 * yaw.sin()]; }
            way.push(p);
        }
        (false, way)
    }

    #[test]
    fn straight_on_open_ground() {
        let (ok, way) = walk(|_, _| 0., [3., 0.]);
        assert!(ok && way.iter().all(|p| p[1].abs() < 0.1), "{way:?}");
    }

    #[test]
    fn around_a_trench_and_a_wall() {
        let world = |x: f32, y: f32| if (1.5..2.1).contains(&x) && y < 1.0 { -0.6 } else if (3.4..3.6).contains(&x) && y > -0.2 { 0.6 } else { 0. };
        let (ok, way) = walk(world, [5., 0.]);
        assert!(ok, "{:?}", way.last());
        for p in &way { for (a, b) in [(0.12, 0.), (-0.12, 0.), (0., 0.12), (0., -0.12)] { assert_eq!(world(p[0] + a, p[1] + b), 0., "{p:?}"); } }
    }

    #[test]
    fn low_kerb_is_walked_over_high_one_is_not() {
        let kerb = |top: f32| move |x: f32, y: f32| if (1.5..2.5).contains(&x) && y.abs() < 1.5 { top } else { 0. };
        let (ok, way) = walk(kerb(0.05), [4., 0.]);
        assert!(ok && way.iter().all(|p| p[1].abs() < 0.3));
        let (ok, way) = walk(kerb(0.2), [4., 0.]);
        assert!(ok && way.iter().any(|p| p[1].abs() > 1.5));
    }

    #[test]
    fn closed_in_is_reported() {
        let (ok, way) = walk(|x, y| if x.abs().max(y.abs()) > 1.2 && x.abs().max(y.abs()) < 1.5 { 0.6 } else { 0. }, [4., 0.]);
        assert!(!ok && way.len() < 590, "{}", way.len());
    }
}
