//! Procedural low-poly meshes + slider-crank kinematics for the 3D view.
//! Flat shading: vertices are duplicated per face with per-face normals.
//! Coordinate frame: Y up, crank axis = Z (+Z rearward), bore axis for bank
//! angle b is `ang_dir(b)` — the 2D view's convention with screen-Y flipped.

use egui::Color32;
use glam::{Mat4, Vec3};

pub(crate) struct MeshData {
    pub positions: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub colors: Vec<[f32; 4]>,
    pub tris: Vec<u32>,
    pub lines: Vec<u32>,
    /// Tube segments as (first vertex, vertex count), for per-cell recolor.
    pub seg_spans: Vec<(u32, u32)>,
}

impl MeshData {
    pub fn new() -> Self {
        Self {
            positions: Vec::new(),
            normals: Vec::new(),
            colors: Vec::new(),
            tris: Vec::new(),
            lines: Vec::new(),
            seg_spans: Vec::new(),
        }
    }

    fn push_vert(&mut self, p: Vec3, n: Vec3, c: [f32; 4]) -> u32 {
        self.positions.push(p);
        self.normals.push(n);
        self.colors.push(c);
        (self.positions.len() - 1) as u32
    }

    /// Flat-shaded quad; `outline` adds its 4 edges to the line set.
    fn push_quad(&mut self, corners: [Vec3; 4], n: Vec3, c: [f32; 4], outline: bool) {
        let i: Vec<u32> = corners.iter().map(|&p| self.push_vert(p, n, c)).collect();
        self.tris.extend([i[0], i[1], i[2], i[0], i[2], i[3]]);
        if outline {
            self.lines
                .extend([i[0], i[1], i[1], i[2], i[2], i[3], i[3], i[0]]);
        }
    }

    fn push_tri(&mut self, corners: [Vec3; 3], n: Vec3, c: [f32; 4]) {
        let i: Vec<u32> = corners.iter().map(|&p| self.push_vert(p, n, c)).collect();
        self.tris.extend(i);
    }

    /// Standalone outline (ring boundaries etc.); adds its own vertices.
    fn push_poly_line(&mut self, pts: &[Vec3], closed: bool, c: [f32; 4]) {
        let idx: Vec<u32> = pts.iter().map(|&p| self.push_vert(p, Vec3::Y, c)).collect();
        for w in idx.windows(2) {
            self.lines.extend([w[0], w[1]]);
        }
        if closed && idx.len() > 2 {
            self.lines.extend([*idx.last().unwrap(), idx[0]]);
        }
    }
}

pub(crate) fn box_mesh(half: Vec3, c: [f32; 4]) -> MeshData {
    let mut m = MeshData::new();
    let faces: [(Vec3, Vec3, Vec3); 6] = [
        (Vec3::X, Vec3::Y, Vec3::Z),
        (Vec3::NEG_X, Vec3::Z, Vec3::Y),
        (Vec3::Y, Vec3::Z, Vec3::X),
        (Vec3::NEG_Y, Vec3::X, Vec3::Z),
        (Vec3::Z, Vec3::X, Vec3::Y),
        (Vec3::NEG_Z, Vec3::Y, Vec3::X),
    ];
    for (n, u, v) in faces {
        let hn = n * n.abs().dot(half);
        let hu = u * u.abs().dot(half);
        let hv = v * v.abs().dot(half);
        m.push_quad(
            [hn - hu - hv, hn + hu - hv, hn + hu + hv, hn - hu + hv],
            n,
            c,
            true,
        );
    }
    m
}

/// Prism along Y with end caps and rim outlines.
pub(crate) fn cylinder_mesh(r: f32, half_h: f32, sides: usize, c: [f32; 4]) -> MeshData {
    let mut m = MeshData::new();
    let at = |i: usize, y: f32| {
        let a = std::f32::consts::TAU * i as f32 / sides as f32;
        Vec3::new(r * a.cos(), y, r * a.sin())
    };
    for i in 0..sides {
        let am = std::f32::consts::TAU * (i as f32 + 0.5) / sides as f32;
        let n = Vec3::new(am.cos(), 0.0, am.sin());
        m.push_quad(
            [
                at(i, -half_h),
                at(i + 1, -half_h),
                at(i + 1, half_h),
                at(i, half_h),
            ],
            n,
            c,
            false,
        );
        for y in [-half_h, half_h] {
            let n_cap = Vec3::new(0.0, y.signum(), 0.0);
            m.push_tri([Vec3::new(0.0, y, 0.0), at(i, y), at(i + 1, y)], n_cap, c);
        }
    }
    for y in [-half_h, half_h] {
        let ring: Vec<Vec3> = (0..sides).map(|i| at(i, y)).collect();
        m.push_poly_line(&ring, true, c);
    }
    m
}

/// Low-poly UV sphere (emissive puffs — smooth normals, no outline).
pub(crate) fn sphere_mesh(r: f32, c: [f32; 4]) -> MeshData {
    let (rings, sectors) = (5usize, 8usize);
    let mut m = MeshData::new();
    let at = |ri: usize, si: usize| {
        let phi = std::f32::consts::PI * ri as f32 / rings as f32;
        let th = std::f32::consts::TAU * si as f32 / sectors as f32;
        Vec3::new(phi.sin() * th.cos(), phi.cos(), phi.sin() * th.sin()) * r
    };
    for ri in 0..rings {
        for si in 0..sectors {
            let quad = [at(ri, si), at(ri, si + 1), at(ri + 1, si + 1), at(ri + 1, si)];
            let n = (quad[0] + quad[2]).normalize_or(Vec3::Y);
            m.push_quad(quad, n, c, false);
        }
    }
    m
}

/// Sweep a ring along a polyline. One seg_span per path segment so exhaust
/// cells can be recolored individually each frame.
pub(crate) fn tube_mesh(path: &[Vec3], r: f32, sides: usize, c: [f32; 4]) -> MeshData {
    tube_mesh_tapered(path, &vec![r; path.len()], sides, c)
}

/// Variable-radius sweep — collectors, flares, volutes. Outline rings only at
/// the ends (a ring at every station reads as scaffolding).
pub(crate) fn tube_mesh_tapered(
    path: &[Vec3],
    radii: &[f32],
    sides: usize,
    c: [f32; 4],
) -> MeshData {
    assert!(path.len() >= 2 && radii.len() == path.len());
    let mut m = MeshData::new();
    let frame = |i: usize| {
        let a = path[i.saturating_sub(1)];
        let b = path[(i + 1).min(path.len() - 1)];
        let t = (b - a).normalize_or(Vec3::Z);
        let up_ref = if t.y.abs() < 0.95 { Vec3::Y } else { Vec3::X };
        let side = t.cross(up_ref).normalize_or(Vec3::X);
        (side, side.cross(t).normalize_or(Vec3::Y))
    };
    let ring = |i: usize| -> Vec<Vec3> {
        let (side, up) = frame(i);
        (0..=sides)
            .map(|k| {
                let a = std::f32::consts::TAU * k as f32 / sides as f32;
                path[i] + (side * a.cos() + up * a.sin()) * radii[i]
            })
            .collect()
    };
    for seg in 0..path.len() - 1 {
        let (r0, r1) = (ring(seg), ring(seg + 1));
        let start = m.positions.len() as u32;
        for k in 0..sides {
            let n = ((r0[k] - path[seg]) + (r1[k] - path[seg + 1])).normalize_or(Vec3::Y);
            m.push_quad([r0[k], r0[k + 1], r1[k + 1], r1[k]], n, c, false);
        }
        m.seg_spans.push((start, (sides * 4) as u32));
    }
    for i in [0, path.len() - 1] {
        m.push_poly_line(&ring(i)[..sides], true, c);
    }
    m
}

/// Centripetal-ish Catmull-Rom through `pts`, `n_out` samples including both
/// endpoints. The artsy-bend workhorse: waypoints in, smooth sweep out.
pub(crate) fn catmull_rom(pts: &[Vec3], n_out: usize) -> Vec<Vec3> {
    assert!(pts.len() >= 2 && n_out >= 2);
    let get = |i: isize| pts[i.clamp(0, pts.len() as isize - 1) as usize];
    let segs = pts.len() - 1;
    (0..n_out)
        .map(|s| {
            let u = s as f32 / (n_out - 1) as f32 * segs as f32;
            let i = (u.floor() as usize).min(segs - 1);
            let t = u - i as f32;
            let (p0, p1, p2, p3) = (
                get(i as isize - 1),
                get(i as isize),
                get(i as isize + 1),
                get(i as isize + 2),
            );
            let (t2, t3) = (t * t, t * t * t);
            0.5 * ((2.0 * p1)
                + (p2 - p0) * t
                + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2
                + (3.0 * p1 - p0 - 3.0 * p2 + p3) * t3)
        })
        .collect()
}

/// Tapered prism along Y (cone when r1 = 0; cylinder when r0 = r1).
pub(crate) fn cone_mesh(r0: f32, r1: f32, half_h: f32, sides: usize, c: [f32; 4]) -> MeshData {
    let mut m = MeshData::new();
    let at = |i: usize, y: f32, r: f32| {
        let a = std::f32::consts::TAU * i as f32 / sides as f32;
        Vec3::new(r * a.cos(), y, r * a.sin())
    };
    for i in 0..sides {
        let am = std::f32::consts::TAU * (i as f32 + 0.5) / sides as f32;
        let n = Vec3::new(am.cos(), 0.0, am.sin());
        m.push_quad(
            [
                at(i, -half_h, r0),
                at(i + 1, -half_h, r0),
                at(i + 1, half_h, r1),
                at(i, half_h, r1),
            ],
            n,
            c,
            false,
        );
        for (y, r) in [(-half_h, r0), (half_h, r1)] {
            if r > 1e-6 {
                let n_cap = Vec3::new(0.0, y.signum(), 0.0);
                m.push_tri([Vec3::new(0.0, y, 0.0), at(i, y, r), at(i + 1, y, r)], n_cap, c);
            }
        }
    }
    for (y, r) in [(-half_h, r0), (half_h, r1)] {
        if r > 1e-6 {
            let ring: Vec<Vec3> = (0..sides).map(|i| at(i, y, r)).collect();
            m.push_poly_line(&ring, true, c);
        }
    }
    m
}

/// Wireframe-only helix around +Y (valve springs). Lines, no triangles.
pub(crate) fn helix_lines(r: f32, height: f32, turns: f32, steps: usize, c: [f32; 4]) -> MeshData {
    let mut m = MeshData::new();
    let pts: Vec<Vec3> = (0..=steps)
        .map(|i| {
            let t = i as f32 / steps as f32;
            let a = t * turns * std::f32::consts::TAU;
            Vec3::new(r * a.cos(), t * height, r * a.sin())
        })
        .collect();
    m.push_poly_line(&pts, false, c);
    m
}

/// Rigid transform (rotation + translation + uniform scale).
pub(crate) fn transform(m: &mut MeshData, t: Mat4) {
    for p in &mut m.positions {
        *p = t.transform_point3(*p);
    }
    for n in &mut m.normals {
        *n = t.transform_vector3(*n).normalize_or(Vec3::Y);
    }
}

pub(crate) fn merge(dst: &mut MeshData, src: MeshData) {
    let base = dst.positions.len() as u32;
    dst.positions.extend(src.positions);
    dst.normals.extend(src.normals);
    dst.colors.extend(src.colors);
    dst.tris.extend(src.tris.iter().map(|i| i + base));
    dst.lines.extend(src.lines.iter().map(|i| i + base));
    dst.seg_spans
        .extend(src.seg_spans.iter().map(|&(s, n)| (s + base, n)));
}

pub(crate) fn rgba(c: Color32, a: f32) -> [f32; 4] {
    [
        c.r() as f32 / 255.0,
        c.g() as f32 / 255.0,
        c.b() as f32 / 255.0,
        a,
    ]
}

// --- slider-crank kinematics (3D twin of the 2D view's math) ---

/// Bore/pin direction for angle `a` from vertical, in the XY plane.
pub(crate) fn ang_dir(a: f32) -> Vec3 {
    Vec3::new(a.sin(), a.cos(), 0.0)
}

/// Crank rotation by `theta` about the Z crank axis. Advances `ang_dir`:
/// `crank_rot(t) * ang_dir(b) == ang_dir(b + t)` (see test).
pub(crate) fn crank_rot(theta: f32) -> Mat4 {
    Mat4::from_rotation_z(-theta)
}

/// Wrist-pin distance from crank center along the bore axis.
pub(crate) fn piston_travel(crank_r: f32, rod: f32, alpha: f32) -> f32 {
    crank_r * alpha.cos() + (rod * rod - (crank_r * alpha.sin()).powi(2)).max(0.0).sqrt()
}

/// Places a +Y-aligned rod (big end at origin) between pin and wrist.
/// Both points share a z (same cylinder plane), so this is a Z-rotation.
pub(crate) fn rod_matrix(pin: Vec3, wrist: Vec3) -> Mat4 {
    let d = wrist - pin;
    Mat4::from_translation(pin) * Mat4::from_rotation_z(f32::atan2(-d.x, d.y))
}

/// Synthesized crank-axis packaging (the sim doesn't model it): same-bank
/// cylinders spaced 1.15 bores apart; each further bank shifted +0.4 slot.
/// Centered so the mean z is 0.
pub(crate) fn axial_slots(cylinders: &[(f64, f64)], bore: f32) -> Vec<f32> {
    let spacing = bore * 1.15;
    let mut banks: Vec<f32> = Vec::new();
    let mut counts: Vec<usize> = Vec::new();
    let mut z: Vec<f32> = Vec::with_capacity(cylinders.len());
    for &(bank, _) in cylinders {
        let b = bank as f32;
        let bi = banks
            .iter()
            .position(|&x| (x - b).abs() < 1e-3)
            .unwrap_or_else(|| {
                banks.push(b);
                counts.push(0);
                banks.len() - 1
            });
        z.push(counts[bi] as f32 * spacing + bi as f32 * 0.4 * spacing);
        counts[bi] += 1;
    }
    let mean = z.iter().sum::<f32>() / z.len().max(1) as f32;
    for v in &mut z {
        *v -= mean;
    }
    z
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{Vec3, Vec4};

    /// Structural invariants every builder must satisfy.
    fn check(m: &MeshData) {
        assert_eq!(m.positions.len(), m.normals.len());
        assert_eq!(m.positions.len(), m.colors.len());
        assert_eq!(m.tris.len() % 3, 0);
        assert_eq!(m.lines.len() % 2, 0);
        let n = m.positions.len() as u32;
        assert!(m.tris.iter().chain(m.lines.iter()).all(|&i| i < n));
        assert!(m.normals.iter().all(|nm| (nm.length() - 1.0).abs() < 1e-3));
    }

    #[test]
    fn box_counts() {
        let m = box_mesh(Vec3::new(1.0, 2.0, 3.0), [1.0; 4]);
        check(&m);
        assert_eq!(m.positions.len(), 24); // 6 faces x 4 verts, flat-shaded
        assert_eq!(m.tris.len(), 36); // 12 tris
        assert_eq!(m.lines.len(), 48); // 6 faces x 4 outline edges
    }

    #[test]
    fn cylinder_and_sphere_are_wellformed() {
        check(&cylinder_mesh(0.5, 1.0, 8, [1.0; 4]));
        check(&sphere_mesh(0.5, [1.0; 4]));
    }

    #[test]
    fn tube_spans_map_one_per_segment() {
        let path: Vec<Vec3> = (0..5).map(|i| Vec3::new(0.0, 0.0, i as f32)).collect();
        let m = tube_mesh(&path, 0.1, 6, [1.0; 4]);
        check(&m);
        assert_eq!(m.seg_spans.len(), 4); // 5 points -> 4 segments
        for &(_, count) in &m.seg_spans {
            assert_eq!(count, 24); // 6 sides x 4 verts per quad
        }
        // First ring hugs the first path point.
        let (start, count) = m.seg_spans[0];
        let ring0: Vec<Vec3> = (start..start + count)
            .map(|i| m.positions[i as usize])
            .filter(|p| p.z < 0.5)
            .collect();
        let mean = ring0.iter().copied().sum::<Vec3>() / ring0.len() as f32;
        assert!(mean.distance(path[0]) < 0.05);
    }

    #[test]
    fn catmull_rom_hits_endpoints_and_controls() {
        let pts = [
            Vec3::ZERO,
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(2.0, 0.0, 1.0),
            Vec3::new(3.0, 0.5, 2.0),
        ];
        let out = catmull_rom(&pts, 13); // 4 samples per segment
        assert_eq!(out.len(), 13);
        assert!(out[0].distance(pts[0]) < 1e-6);
        assert!(out[12].distance(pts[3]) < 1e-6);
        // Interior control points are hit at their parameter positions.
        assert!(out[4].distance(pts[1]) < 1e-5);
        assert!(out[8].distance(pts[2]) < 1e-5);
    }

    #[test]
    fn tapered_tube_and_cone_and_helix_are_wellformed() {
        let path = [Vec3::ZERO, Vec3::Z, Vec3::Z * 2.0];
        let t = tube_mesh_tapered(&path, &[0.2, 0.15, 0.1], 8, [1.0; 4]);
        check(&t);
        assert_eq!(t.seg_spans.len(), 2);
        check(&cone_mesh(0.3, 0.1, 0.5, 8, [1.0; 4]));
        check(&cone_mesh(0.3, 0.0, 0.5, 8, [1.0; 4])); // true cone: no top cap
        let h = helix_lines(0.05, 0.2, 4.0, 32, [1.0; 4]);
        check(&h);
        assert!(h.tris.is_empty() && !h.lines.is_empty());
    }

    #[test]
    fn merge_offsets_indices_and_spans() {
        let mut a = box_mesh(Vec3::ONE, [1.0; 4]);
        let base = a.positions.len() as u32;
        let path = [Vec3::ZERO, Vec3::Z, Vec3::Z * 2.0];
        merge(&mut a, tube_mesh(&path, 0.1, 6, [1.0; 4]));
        check(&a);
        assert_eq!(a.seg_spans.len(), 2);
        assert!(a.seg_spans[0].0 >= base);
    }

    #[test]
    fn piston_travel_hits_tdc_and_bdc() {
        let (r, rod) = (0.045_f32, 0.15_f32);
        assert!((piston_travel(r, rod, 0.0) - (rod + r)).abs() < 1e-6);
        assert!((piston_travel(r, rod, std::f32::consts::PI) - (rod - r)).abs() < 1e-6);
    }

    #[test]
    fn rod_matrix_maps_unit_rod_onto_pin_wrist() {
        let pin = Vec3::new(0.03, 0.02, 0.1);
        let wrist = pin + Vec3::new(-0.02, 0.14, 0.0);
        let len = (wrist - pin).length();
        let out = rod_matrix(pin, wrist) * Vec4::new(0.0, len, 0.0, 1.0);
        assert!(out.truncate().distance(wrist) < 1e-5);
    }

    #[test]
    fn crank_rot_advances_ang_dir() {
        let p = crank_rot(0.7) * ang_dir(0.3).extend(1.0);
        assert!(p.truncate().distance(ang_dir(1.0)) < 1e-5);
    }

    #[test]
    fn axial_slots_inline_symmetric_v_interleaved() {
        let bore = 0.08_f32;
        let i4: Vec<(f64, f64)> = (0..4).map(|i| (0.0, i as f64)).collect();
        let z = axial_slots(&i4, bore);
        assert!(z.iter().sum::<f32>().abs() < 1e-4); // centered
        assert!((z[1] - z[0] - 1.15 * bore).abs() < 1e-4); // slot spacing
        let v = std::f64::consts::FRAC_PI_4;
        let v8: Vec<(f64, f64)> = (0..8)
            .map(|i| (if i % 2 == 0 { -v } else { v }, i as f64))
            .collect();
        let zv = axial_slots(&v8, bore);
        assert!((zv[1] - zv[0] - 0.4 * 1.15 * bore).abs() < 1e-4); // bank offset
        assert!((zv[2] - zv[0] - 1.15 * bore).abs() < 1e-4); // same-bank spacing
    }
}
