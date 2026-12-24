//! Dark four-sided patches, their corners to a fraction of a pixel, and the number inside.

use crate::Picture;

type Point = [f32; 2];

/// ArUco DICT_4X4_50, a bit for each cell from the top left, row by row, 1 is white.
#[rustfmt::skip]
const CODES: [u16; 50] = [
    0xb532, 0x0f9a, 0x332d, 0x9946, 0x549e, 0x79cd, 0x9e2e, 0xc4f2, 0xfeda, 0xcf56,
    0xf991, 0x11a7, 0x0eb7, 0x2a0f, 0x24b1, 0x263e, 0x4665, 0x6600, 0x6c5e, 0x76af,
    0x868b, 0xb02b, 0xccd5, 0xdd82, 0xfe47, 0x9471, 0xace4, 0xa554, 0x2123, 0x346f,
    0x4415, 0x57b2, 0x9ecf, 0xf0cb, 0x08ae, 0x0929, 0x1875, 0x04ff, 0x0df6, 0x1c5a,
    0x1718, 0x2a28, 0x328c, 0x38b2, 0x24e8, 0x2eeb, 0x2d3f, 0x4b64, 0x502e, 0x5013,
];
/// Cells on one side, with the black edge.
const CELLS: usize = 6;
/// Shortest side of a marker, pixels: two for each cell.
const SHORTEST: f32 = 12.;
/// Half width of the window that says what is dark, pixels: the wide one for a near marker, the narrow one for a marker
/// before a bright background. And how much darker it must be.
const WINDOWS: [usize; 2] = [15, 5];
const DARKER: u32 = 7;
/// Least difference between black and white.
const CONTRAST: f32 = 25.;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Found {
    pub id: u8,
    /// From the top left of the marker, clockwise.
    pub corners: [Point; 4],
}

/// All markers in the picture, each number once.
pub fn find(p: &Picture) -> Vec<Found> {
    let mut out: Vec<Found> = vec![];
    if p.width < 40 || p.height < 40 || p.grey.len() != p.width * p.height { return out; }
    for window in WINDOWS { for f in patches(p, window) { if out.iter().all(|o| o.id != f.id) { out.push(f); } } }
    out
}

fn patches(p: &Picture, window: usize) -> Vec<Found> {
    let (w, h) = (p.width, p.height);
    let mut dark = darker(p, window);
    let (mut out, mut patch) = (vec![], Vec::<(u16, u16)>::new());
    for start in 0..w * h {
        if !dark[start] { continue; }
        dark[start] = false;
        patch.clear();
        patch.push(((start % w) as u16, (start / w) as u16));
        let mut next = 0;
        while next < patch.len() {
            let (x, y) = (patch[next].0 as usize, patch[next].1 as usize);
            next += 1;
            for (u, v, inside) in [(x.wrapping_sub(1), y, x > 0), (x + 1, y, x + 1 < w), (x, y.wrapping_sub(1), y > 0), (x, y + 1, y + 1 < h)] {
                if inside && std::mem::take(&mut dark[v * w + u]) { patch.push((u as u16, v as u16)); }
            }
        }
        if patch.len() < (2. * SHORTEST) as usize { continue; }
        if let Some(f) = corners(&patch).and_then(|q| sharpen(p, sharpen(p, q)?)).and_then(|q| read(p, q)) { out.push(f); }
    }
    out
}

/// Pixels darker than the mean around them.
fn darker(p: &Picture, window: usize) -> Vec<bool> {
    let (w, h) = (p.width, p.height);
    let mut sum = vec![0u32; (w + 1) * (h + 1)];
    for y in 0..h {
        let mut row = 0;
        for x in 0..w { row += p.grey[y * w + x] as u32; sum[(y + 1) * (w + 1) + x + 1] = sum[y * (w + 1) + x + 1] + row; }
    }
    let mut out = Vec::with_capacity(w * h);
    for y in 0..h {
        let (a, b) = (y.saturating_sub(window) * (w + 1), (y + window + 1).min(h) * (w + 1));
        for x in 0..w {
            let (c, d) = (x.saturating_sub(window), (x + window + 1).min(w));
            let n = ((b - a) / (w + 1) * (d - c)) as u32;
            out.push((p.grey[y * w + x] as u32 + DARKER) * n < sum[b + d] + sum[a + c] - sum[a + d] - sum[b + c]);
        }
    }
    out
}

fn away(a: Point, b: Point) -> f32 { (a[0] - b[0]).hypot(a[1] - b[1]) }

/// Twice the area of a triangle, positive for clockwise in the picture.
fn area(a: Point, b: Point, c: Point) -> f32 { (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) }

/// The four corners of a patch, clockwise, if it is large enough: the farthest from the middle, the farthest from that one,
/// and the farthest on both sides of the line between them.
fn corners(patch: &[(u16, u16)]) -> Option<[Point; 4]> {
    let points = || patch.iter().map(|p| [p.0 as f32, p.1 as f32]);
    let n = patch.len() as f32;
    let middle = points().fold([0.; 2], |m, p| [m[0] + p[0] / n, m[1] + p[1] / n]);
    let far = |q: Point| points().max_by(|a, b| away(*a, q).total_cmp(&away(*b, q)));
    let a = far(middle)?;
    let c = far(a)?;
    let b = points().min_by(|p, q| area(a, c, *p).total_cmp(&area(a, c, *q)))?;
    let d = points().max_by(|p, q| area(a, c, *p).total_cmp(&area(a, c, *q)))?;
    square_like([a, b, c, d])
}

/// Bends to the right at each corner, no side too short.
fn square_like(q: [Point; 4]) -> Option<[Point; 4]> {
    (0..4).all(|i| {
        let (a, b, c) = (q[i], q[(i + 1) % 4], q[(i + 2) % 4]);
        away(a, b) >= SHORTEST * 0.7 && area(a, b, c) > 0.3 * away(a, b) * away(b, c)
    }).then_some(q)
}

/// Fit a line to the change from black to white on each side. The corners are where these lines cross.
fn sharpen(p: &Picture, q: [Point; 4]) -> Option<[Point; 4]> {
    let mut lines = [([0f32; 2], [0f32; 2]); 4]; // a point and a direction
    for i in 0..4 {
        let (a, b) = (q[i], q[(i + 1) % 4]);
        let long = away(a, b);
        let along = [(b[0] - a[0]) / long, (b[1] - a[1]) / long];
        let out = [along[1], -along[0]];
        // Less than a cell to both sides: the next cell has an edge too.
        let reach = (0.8 * long / CELLS as f32).clamp(1.5, 3.);
        let steps = (reach * 4.) as i32;
        let n = (long as usize).clamp(8, 60);
        let mut edge = Vec::with_capacity(n);
        for k in 0..n {
            let t = long * (0.08 + 0.84 * k as f32 / (n - 1) as f32);
            let at = |s: f32| [a[0] + along[0] * t + out[0] * s, a[1] + along[1] * t + out[1] * s];
            if !p.holds(at(-reach - 0.5)) || !p.holds(at(reach + 0.5)) { continue; }
            let light = |s: f32| { let c = at(s); p.at(c[0], c[1]) };
            let slope: Vec<f32> = (-steps..=steps).map(|j| { let s = j as f32 / 4.; light(s + 0.5) - light(s - 0.5) }).collect();
            let top = (0..slope.len()).max_by(|a, b| slope[*a].total_cmp(&slope[*b]))?;
            if slope[top] < CONTRAST / 4. { continue; }
            // Middle of the change.
            let (mut sum, mut mass) = (0., 0.);
            for j in top.saturating_sub(4)..=(top + 4).min(slope.len() - 1) { let m = slope[j].max(0.); sum += m * (j as i32 - steps) as f32 / 4.; mass += m; }
            edge.push(at(sum / mass));
        }
        let mut line = fit(&edge)?;
        edge.retain(|e| off(line, *e) < 0.7);
        if 2 * edge.len() < n { return None; }
        line = fit(&edge)?;
        lines[i] = line;
    }
    let mut c = [[0f32; 2]; 4];
    for i in 0..4 {
        let ((a, u), (b, v)) = (lines[(i + 3) % 4], lines[i]);
        let k = u[0] * v[1] - u[1] * v[0];
        if k.abs() < 0.2 { return None; }
        let t = ((b[0] - a[0]) * v[1] - (b[1] - a[1]) * v[0]) / k;
        c[i] = [a[0] + t * u[0], a[1] + t * u[1]];
        if !p.holds(c[i]) || away(c[i], q[i]) > 6. { return None; }
    }
    square_like(c)
}

fn off((a, u): (Point, Point), p: Point) -> f32 { ((p[0] - a[0]) * u[1] - (p[1] - a[1]) * u[0]).abs() }

/// Middle and direction of a row of points.
fn fit(e: &[Point]) -> Option<(Point, Point)> {
    if e.len() < 4 { return None; }
    let n = e.len() as f32;
    let m = e.iter().fold([0.; 2], |m, p| [m[0] + p[0] / n, m[1] + p[1] / n]);
    let (mut xx, mut xy, mut yy) = (0., 0., 0.);
    for p in e { let (x, y) = (p[0] - m[0], p[1] - m[1]); xx += x * x; xy += x * y; yy += y * y; }
    let a = 0.5 * (2. * xy).atan2(xx - yy);
    Some((m, [a.cos(), a.sin()]))
}

/// The number inside. All of the black edge must be black, and the paper around it white.
fn read(p: &Picture, q: [Point; 4]) -> Option<Found> {
    // From the unit square to the picture.
    let (dx, dy) = (q[0][0] - q[1][0] + q[2][0] - q[3][0], q[0][1] - q[1][1] + q[2][1] - q[3][1]);
    let (a, b, c, d) = (q[1][0] - q[2][0], q[3][0] - q[2][0], q[1][1] - q[2][1], q[3][1] - q[2][1]);
    let k = a * d - b * c;
    let (g, h) = ((dx * d - b * dy) / k, (a * dy - dx * c) / k);
    let at = |x: f32, y: f32| {
        let w = g * x + h * y + 1.;
        std::array::from_fn::<f32, 2, _>(|i| ((q[1][i] - q[0][i] + g * q[1][i]) * x + (q[3][i] - q[0][i] + h * q[3][i]) * y + q[0][i]) / w)
    };
    // Mean brightness of a cell. -1 and CELLS are the paper around the marker.
    let cell = |x: i32, y: i32| {
        let mut sum = 0.;
        for (dx, dy) in [(0., 0.), (0.2, 0.2), (-0.2, 0.2), (0.2, -0.2), (-0.2, -0.2)] {
            let c = at((x as f32 + 0.5 + dx) / CELLS as f32, (y as f32 + 0.5 + dy) / CELLS as f32);
            if !p.holds(c) { return None; }
            sum += p.at(c[0], c[1]) / 5.;
        }
        Some(sum)
    };
    let n = CELLS as i32;
    let ring = |a: i32, b: i32| (a..b).flat_map(move |i| [(i, a), (b, i), (a + b - i, b), (a, a + b - i)]).map(|(x, y)| cell(x, y)).collect::<Option<Vec<f32>>>();
    let (paper, edge) = (ring(-1, n)?, ring(0, n - 1)?);
    let mean = |v: &[f32]| v.iter().sum::<f32>() / v.len() as f32;
    let (white, black) = (mean(&paper), mean(&edge));
    let half = (white + black) / 2.;
    if white - black < CONTRAST || edge.iter().any(|v| *v > half) || paper.iter().any(|v| *v < half) { return None; }
    let mut bits = [[false; 4]; 4];
    for (y, row) in bits.iter_mut().enumerate() { for (x, b) in row.iter_mut().enumerate() { *b = cell(x as i32 + 1, y as i32 + 1)? > half; } }
    // Corner `turn` of the patch may be the top left of the marker.
    for turn in 0..4 {
        let mut code = 0u16;
        for y in 0..4 { for x in 0..4 {
            let (u, v) = match turn { 0 => (x, y), 1 => (3 - y, x), 2 => (3 - x, 3 - y), _ => (y, 3 - x) };
            code = code << 1 | bits[v][u] as u16;
        } }
        if let Some(id) = CODES.iter().position(|c| *c == code) { return Some(Found { id: id as u8, corners: std::array::from_fn(|i| q[(i + turn) % 4]) }); }
    }
    None
}

#[cfg(test)]
pub(crate) fn white(id: u8, x: usize, y: usize) -> bool { (1..5).contains(&x) && (1..5).contains(&y) && CODES[id as usize] >> (15 - (4 * (y - 1) + x - 1)) & 1 == 1 }
