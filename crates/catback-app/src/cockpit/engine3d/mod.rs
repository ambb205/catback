//! True-3D hero engine view: procedural meshes, orbit camera, glow renderer.

pub(crate) mod camera;
pub(crate) mod mesh;
pub(crate) mod renderer;

use self::camera::OrbitCamera;
use self::mesh::{
    ang_dir, axial_slots, catmull_rom, crank_rot, piston_travel, rgba, rod_matrix, MeshData,
};
use self::renderer::Renderer;
use crate::cockpit::{heat_color, ACCENT, CYAN, DIM, PANEL};
use catback_sim::mechanism::{DrawInfo, CYCLE};
use catback_sim::{BankView, ViewState};
use glam::{Mat4, Quat, Vec3};
use std::sync::{Arc, Mutex};

/// Brushed steel that heat-blues like a run-hard header: straw gold ~500 K,
/// burnt blue ~650 K, purple edge, dull red, then glow. Overpressure
/// brightens, rarefaction darkens — the pulses shimmer down the pipe.
pub(crate) fn exhaust_metal(t_k: f32, p_pa: f32) -> [f32; 4] {
    let stops: [(f32, [f32; 3]); 6] = [
        (300.0, [118.0, 122.0, 130.0]), // brushed steel
        (500.0, [168.0, 148.0, 96.0]),  // straw gold
        (650.0, [96.0, 110.0, 165.0]),  // burnt blue
        (760.0, [120.0, 82.0, 138.0]),  // purple edge
        (900.0, [165.0, 70.0, 40.0]),   // dull red heat
        (1300.0, [255.0, 150.0, 45.0]), // orange glow
    ];
    let t = t_k.clamp(stops[0].0, stops[5].0);
    let mut rgb = stops[5].1;
    for w in stops.windows(2) {
        let ((t0, c0), (t1, c1)) = (w[0], w[1]);
        if t <= t1 {
            let f = (t - t0) / (t1 - t0);
            rgb = [
                c0[0] + (c1[0] - c0[0]) * f,
                c0[1] + (c1[1] - c0[1]) * f,
                c0[2] + (c1[2] - c0[2]) * f,
            ];
            break;
        }
    }
    let f = ((p_pa / 101_325.0 - 1.0) * 2.0).clamp(-0.4, 0.9);
    let toward = if f >= 0.0 { 255.0 } else { 0.0 };
    [
        (rgb[0] + (toward - rgb[0]) * f.abs()) / 255.0,
        (rgb[1] + (toward - rgb[1]) * f.abs()) / 255.0,
        (rgb[2] + (toward - rgb[2]) * f.abs()) / 255.0,
        1.0,
    ]
}

/// Thin disc (pipe flange) whose +Y axis is rotated onto `axis`, at `at`.
fn flange(r: f32, axis: Vec3, at: Vec3, c: [f32; 4]) -> MeshData {
    let mut f = mesh::cylinder_mesh(r, r * 0.14, 10, c);
    mesh::transform(
        &mut f,
        Mat4::from_translation(at)
            * Mat4::from_quat(Quat::from_rotation_arc(Vec3::Y, axis.normalize_or(Vec3::Y))),
    );
    f
}

/// Fingerprint of everything the static meshes depend on; a change means
/// hot-reload swapped engines and the scene must be rebuilt.
#[derive(Clone, PartialEq)]
pub(crate) struct GeomKey {
    crank_r: u64,
    rod: u64,
    bore: u64,
    cylinders: Vec<(u64, u64)>,
    banks: Vec<(usize, bool, bool)>, // (cells, muffler?, turbo?)
}

pub(crate) fn geom_key(view: &ViewState) -> GeomKey {
    let m = &view.mech;
    GeomKey {
        crank_r: m.crank_r.to_bits(),
        rod: m.rod.to_bits(),
        bore: m.bore.to_bits(),
        cylinders: m
            .cylinders
            .iter()
            .map(|&(a, b)| (a.to_bits(), b.to_bits()))
            .collect(),
        banks: view
            .banks
            .iter()
            .map(|b| (b.pipe_cells.len(), b.muffler_t.is_some(), b.turbo.is_some()))
            .collect(),
    }
}

pub(crate) struct Engine3d {
    renderer: Arc<Mutex<Renderer>>,
    camera: Option<OrbitCamera>,
    layout: Option<SceneLayout>,
    key: Option<GeomKey>,
}

impl Engine3d {
    pub fn new() -> Self {
        Self {
            renderer: Arc::new(Mutex::new(Renderer::new())),
            camera: None,
            layout: None,
            key: None,
        }
    }

    pub fn failed(&self) -> bool {
        self.renderer.lock().map(|r| r.failed).unwrap_or(true)
    }

    /// Draw the 3D hero panel. Returns false if GL has failed (caller shows
    /// the 2D fallback instead).
    pub fn show(
        &mut self,
        ui: &mut egui::Ui,
        size: egui::Vec2,
        view: &ViewState,
        theta: f64,
        turbo_spin: f64,
    ) -> bool {
        if self.failed() {
            return false;
        }
        let (resp, painter) = ui.allocate_painter(size, egui::Sense::click_and_drag());
        let rect = resp.rect;
        painter.rect_filled(rect, egui::CornerRadius::same(8), PANEL);
        if view.mech.cylinders.is_empty() {
            return true; // empty panel, matches the 2D early-return
        }
        let key = geom_key(view);
        if self.key.as_ref() != Some(&key) {
            self.key = Some(key);
            let mut layout = build_layout(&view.mech, &view.banks);
            self.camera = Some(OrbitCamera::frame(layout.center, layout.radius));
            if let Ok(mut r) = self.renderer.lock() {
                r.pending_meshes = Some(std::mem::take(&mut layout.meshes));
            }
            self.layout = Some(layout);
        }
        let (Some(cam), Some(layout)) = (self.camera.as_mut(), self.layout.as_ref()) else {
            return true;
        };
        if resp.dragged() {
            cam.drag(resp.drag_delta());
        }
        if resp.double_clicked() {
            cam.reset();
        }
        if resp.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll != 0.0 {
                cam.zoom(scroll);
            }
        }
        cam.update(ui.input(|i| i.stable_dt).min(0.1));
        let aspect = rect.width() / rect.height().max(1.0);
        let scene = frame_scene(layout, view, theta, turbo_spin as f32, cam.view_proj(aspect));
        if let Ok(mut r) = self.renderer.lock() {
            r.scene = Some(scene);
        }
        let renderer = self.renderer.clone();
        painter.add(egui::PaintCallback {
            rect,
            callback: Arc::new(eframe::egui_glow::CallbackFn::new(
                move |_info, glow_painter| {
                    if let Ok(mut r) = renderer.lock() {
                        r.paint(glow_painter.gl());
                    }
                },
            )),
        });
        painter.text(
            egui::pos2(rect.left() + 12.0, rect.top() + 14.0),
            egui::Align2::LEFT_CENTER,
            "ENGINE · DRAG ORBIT · SCROLL ZOOM · 2×CLICK RESET",
            egui::FontId::monospace(10.0),
            DIM,
        );
        true
    }
}

pub(crate) struct DrawItem {
    pub mesh: usize,
    pub model: Mat4,
    /// Some = ignore vertex colors; used for live-tinted parts.
    pub override_color: Option<[f32; 4]>,
    /// 0 = lit flat shading, 1 = fully emissive/unlit.
    pub emissive: f32,
    pub translucent: bool,
}

pub(crate) struct Scene {
    pub items: Vec<DrawItem>,
    /// (mesh, one color per seg_span) — streamed into that mesh's color VBO.
    pub color_updates: Vec<(usize, Vec<[f32; 4]>)>,
    pub view_proj: Mat4,
}

pub(crate) struct TurboLayout {
    pub housing: usize,
    pub impeller: usize,
    pub center: Vec3,
    /// Maps mesh-local +Y onto the shaft axis.
    pub orient: Mat4,
}

pub(crate) struct BankLayout {
    /// (global cylinder/chamber index, primary tube mesh).
    pub primaries: Vec<(usize, usize)>,
    pub collector: usize,
    pub pipe: usize,
    pub muffler: Option<usize>,
    pub turbo: Option<TurboLayout>,
    pub puff_at: Vec3,
}

pub(crate) struct SceneLayout {
    pub meshes: Vec<MeshData>,
    pub ghost: usize,
    pub crank: usize,
    pub rod: usize,
    pub piston: usize,
    pub valve: usize,
    pub glow: usize,
    pub puff: usize,
    /// Static ornamental detail (valve springs) drawn opaque at identity.
    pub dressing: usize,
    pub banks: Vec<BankLayout>,
    pub slots: Vec<f32>,
    pub head_d: f32,
    pub center: Vec3,
    pub radius: f32,
}

const STEEL: egui::Color32 = egui::Color32::from_rgb(150, 154, 164);
const IRON: egui::Color32 = egui::Color32::from_rgb(110, 114, 126);
const BLOCK: egui::Color32 = egui::Color32::from_rgb(62, 62, 72);

/// Static meshes + placement metadata for one engine. Rebuilt on hot-reload.
pub(crate) fn build_layout(m: &DrawInfo, banks: &[BankView]) -> SceneLayout {
    let bore = m.bore as f32;
    let crank_r = m.crank_r as f32;
    let rod_l = m.rod as f32;
    let slots = axial_slots(&m.cylinders, bore);
    let head_d = rod_l + crank_r + bore * 0.55;
    let span = slots.last().copied().unwrap_or(0.0) - slots.first().copied().unwrap_or(0.0);
    let mut meshes: Vec<MeshData> = Vec::new();
    let mut add = |md: MeshData| {
        meshes.push(md);
        meshes.len() - 1
    };

    // Ghost block: translucent bore liners + crankcase outline, merged.
    let mut ghost = MeshData::new();
    let liner_lo = (rod_l - crank_r) * 0.88;
    for (i, &(bank, _)) in m.cylinders.iter().enumerate() {
        let ba = bank as f32;
        let half = (head_d - liner_lo) * 0.5;
        let mut liner = mesh::cylinder_mesh(bore * 0.54, half, 10, rgba(BLOCK, 0.10));
        mesh::transform(
            &mut liner,
            Mat4::from_translation(ang_dir(ba) * (liner_lo + half) + Vec3::Z * slots[i])
                * Mat4::from_rotation_z(-ba),
        );
        mesh::merge(&mut ghost, liner);
    }
    let mut case =
        mesh::cylinder_mesh(crank_r * 1.35, span * 0.5 + bore * 0.8, 12, rgba(BLOCK, 0.05));
    mesh::transform(&mut case, Mat4::from_rotation_x(std::f32::consts::FRAC_PI_2));
    mesh::merge(&mut ghost, case);
    let ghost = add(ghost);

    // Crank: one rigid body in crank-local frame (rotates via crank_rot).
    let mut crank = mesh::cylinder_mesh(bore * 0.14, span * 0.5 + bore * 0.5, 8, rgba(IRON, 1.0));
    mesh::transform(&mut crank, Mat4::from_rotation_x(std::f32::consts::FRAC_PI_2));
    for (i, &(bank, fire)) in m.cylinders.iter().enumerate() {
        let b0 = (bank - fire) as f32; // pin's crank-local angle at theta=0
        let mut pin = mesh::cylinder_mesh(bore * 0.11, bore * 0.18, 8, rgba(STEEL, 1.0));
        mesh::transform(
            &mut pin,
            Mat4::from_translation(ang_dir(b0) * crank_r + Vec3::Z * slots[i])
                * Mat4::from_rotation_x(std::f32::consts::FRAC_PI_2),
        );
        mesh::merge(&mut crank, pin);
        let mut web = mesh::box_mesh(
            Vec3::new(bore * 0.07, crank_r * 0.5, bore * 0.07),
            rgba(IRON, 1.0),
        );
        mesh::transform(
            &mut web,
            Mat4::from_translation(ang_dir(b0) * (crank_r * 0.5) + Vec3::Z * slots[i])
                * Mat4::from_rotation_z(-b0),
        );
        mesh::merge(&mut crank, web);
        let mut weight = mesh::box_mesh(
            Vec3::new(bore * 0.16, crank_r * 0.35, bore * 0.10),
            rgba(IRON, 1.0),
        );
        mesh::transform(
            &mut weight,
            Mat4::from_translation(-ang_dir(b0) * (crank_r * 0.55) + Vec3::Z * slots[i])
                * Mat4::from_rotation_z(-b0),
        );
        mesh::merge(&mut crank, weight);
    }
    let crank = add(crank);

    // Unit parts, placed per frame.
    let mut rod = mesh::box_mesh(
        Vec3::new(bore * 0.08, rod_l * 0.5, bore * 0.06),
        rgba(STEEL, 0.9),
    );
    mesh::transform(&mut rod, Mat4::from_translation(Vec3::Y * (rod_l * 0.5)));
    let rod = add(rod);
    let piston = add(mesh::cylinder_mesh(bore * 0.47, bore * 0.17, 10, rgba(STEEL, 0.9)));
    let mut valve = mesh::cylinder_mesh(bore * 0.09, bore * 0.015, 8, [1.0; 4]);
    let mut stem = mesh::cylinder_mesh(bore * 0.03, bore * 0.10, 6, [1.0; 4]);
    mesh::transform(&mut stem, Mat4::from_translation(Vec3::Y * (bore * 0.10)));
    mesh::merge(&mut valve, stem);
    let valve = add(valve);
    let mut glow = mesh::cylinder_mesh(bore * 0.5, 0.5, 10, [1.0; 4]);
    mesh::transform(&mut glow, Mat4::from_translation(Vec3::Y * 0.5)); // y in [0,1]
    let glow = add(glow);
    let puff = add(mesh::sphere_mesh(1.0, [1.0; 4]));

    // Exhaust: one mirrored run per bank. view.banks[i] == i-th distinct bank
    // angle; its primaries are that bank's cylinders in order (matches how
    // the engine configs wire ExhaustBanks, e.g. v8_crossplane [0,2,4,6]).
    let mut distinct: Vec<f32> = Vec::new();
    for &(bank, _) in &m.cylinders {
        let b = bank as f32;
        if !distinct.iter().any(|x| (x - b).abs() < 1e-3) {
            distinct.push(b);
        }
    }
    let z_rear = slots.iter().fold(0.0f32, |a, &z| a.max(z)) + bore * 1.6;
    let mut bank_layouts = Vec::new();
    for (bi, bv) in banks.iter().enumerate() {
        let ba = distinct.get(bi).copied().unwrap_or(0.0);
        let axis = ang_dir(ba);
        let perp = Vec3::new(axis.y, -axis.x, 0.0);
        let inboard = if axis.x >= 0.0 { -1.0f32 } else { 1.0 };
        // Outboard x-sign: follow the bank tilt; inlines/boxers alternate.
        let out_sign = if ba.sin().abs() > 0.01 {
            ba.sin().signum()
        } else if bi == 0 {
            1.0
        } else {
            -1.0
        };
        let out = perp * -inboard; // outboard, in the bank's plane
        let cpos = Vec3::new(out_sign * (head_d * 0.55), crank_r * 0.6, z_rear);
        let coll_half = bore * 0.45;
        let coll_inlet = cpos - Vec3::Z * coll_half;
        // Header primaries: swept TIG-bend arcs — out of the port, arcing
        // outboard and down, gathering into the collector inlet on a small
        // entry circle (Catmull-Rom through 5 waypoints).
        let cyls: Vec<usize> = m
            .cylinders
            .iter()
            .enumerate()
            .filter(|(_, &(b, _))| ((b as f32) - ba).abs() < 1e-3)
            .map(|(i, _)| i)
            .collect();
        let mut primaries = Vec::new();
        for (pi, &ci) in cyls.iter().enumerate() {
            let port = axis * head_d + perp * (bore * 0.24 * -inboard) + Vec3::Z * slots[ci];
            let entry_a = pi as f32 / cyls.len().max(1) as f32 * std::f32::consts::TAU;
            let entry = coll_inlet
                + Vec3::new(entry_a.cos(), entry_a.sin(), 0.0) * (bore * 0.13)
                - Vec3::Z * (bore * 0.2);
            let waypoints = [
                port,
                port + out * (bore * 0.40) + axis * (bore * 0.12),
                port + out * (bore * 0.90) - axis * (bore * 0.30),
                Vec3::new(
                    cpos.x,
                    (port.y + cpos.y) * 0.45,
                    slots[ci] + (coll_inlet.z - slots[ci]) * 0.60,
                ),
                entry,
            ];
            let path = catmull_rom(&waypoints, 18);
            let mut tube = mesh::tube_mesh(&path, bore * 0.105, 8, [1.0; 4]);
            mesh::merge(&mut tube, flange(bore * 0.16, path[1] - path[0], port, [1.0; 4]));
            primaries.push((ci, add(tube)));
        }
        // Merge collector: cone gathering the primaries into the main pipe.
        let mut coll = mesh::cone_mesh(bore * 0.30, bore * 0.17, coll_half, 10, [1.0; 4]);
        mesh::transform(
            &mut coll,
            Mat4::from_translation(cpos) * Mat4::from_rotation_x(std::f32::consts::FRAC_PI_2),
        );
        mesh::merge(&mut coll, flange(bore * 0.35, Vec3::Z, coll_inlet, [1.0; 4]));
        let collector = add(coll);
        // Turbo: inline in the gas path like the sim wires it — the collector
        // necks straight into the volute, the downpipe exits the back. Shaft
        // along Z so the impeller face (and its spin) reads from the side.
        let turbo = bv.turbo.as_ref().map(|_| {
            let hc = cpos + Vec3::Z * (coll_half + bore * 0.32);
            let shaft = Vec3::Z;
            let orient = Mat4::from_quat(Quat::from_rotation_arc(Vec3::Y, shaft));
            let mut housing = MeshData::new();
            // Volute scroll in the local XZ plane (around the +Y shaft),
            // radius and tube girth both tapering along the wrap. The wrap
            // starts at the mouth on the bank's outboard side (mirrored).
            let a0 = if out_sign >= 0.0 { 0.0 } else { std::f32::consts::PI };
            let n_v = 26;
            let spiral: Vec<Vec3> = (0..=n_v)
                .map(|i| {
                    let t = i as f32 / n_v as f32;
                    let a = a0 + t * 1.75 * std::f32::consts::TAU;
                    let rr = bore * (0.40 - 0.20 * t);
                    Vec3::new(rr * a.cos(), 0.0, rr * a.sin())
                })
                .collect();
            let girth: Vec<f32> = (0..=n_v)
                .map(|i| bore * (0.15 - 0.09 * i as f32 / n_v as f32))
                .collect();
            mesh::merge(
                &mut housing,
                mesh::tube_mesh_tapered(&spiral, &girth, 8, [1.0; 4]),
            );
            for y in [-0.11f32, 0.11] {
                let mut disc = mesh::cylinder_mesh(bore * 0.26, bore * 0.05, 10, [1.0; 4]);
                mesh::transform(&mut disc, Mat4::from_translation(Vec3::Y * (bore * y)));
                mesh::merge(&mut housing, disc);
            }
            mesh::transform(&mut housing, Mat4::from_translation(hc) * orient);
            // Feed pipe: collector outlet sweeps up-and-over into the scroll
            // mouth TANGENTIALLY at the rim — gas spirals inward, not through
            // the core. (Real turbine plumbing: tangential in, axial out.)
            let mouth = hc + Vec3::X * (out_sign * bore * 0.40);
            let approach = Vec3::Y * (bore * 0.38 * out_sign.signum());
            let c_out = cpos + Vec3::Z * coll_half;
            let feed_pts = catmull_rom(
                &[
                    c_out,
                    c_out + Vec3::Z * (bore * 0.12),
                    mouth - Vec3::Z * (bore * 0.10) + approach,
                    mouth + approach * 0.08,
                ],
                12,
            );
            let feed_radii: Vec<f32> = (0..12)
                .map(|i| bore * (0.16 - 0.05 * i as f32 / 11.0))
                .collect();
            let mut feed = mesh::tube_mesh_tapered(&feed_pts, &feed_radii, 8, [1.0; 4]);
            mesh::merge(&mut feed, flange(bore * 0.20, Vec3::Z, c_out, [1.0; 4]));
            mesh::merge(&mut housing, feed);
            // Impeller: 9 pitched blades + nose cone facing the engine side,
            // spun around the shaft.
            let mut imp = MeshData::new();
            for k in 0..9 {
                let mut blade = mesh::box_mesh(
                    Vec3::new(bore * 0.075, bore * 0.045, bore * 0.010),
                    rgba(STEEL, 1.0),
                );
                mesh::transform(
                    &mut blade,
                    Mat4::from_rotation_y(k as f32 * std::f32::consts::TAU / 9.0)
                        * Mat4::from_translation(Vec3::X * (bore * 0.10))
                        * Mat4::from_rotation_x(0.55),
                );
                mesh::merge(&mut imp, blade);
            }
            let mut nose = mesh::cone_mesh(0.0, bore * 0.055, bore * 0.055, 8, rgba(STEEL, 1.0));
            mesh::transform(&mut nose, Mat4::from_translation(-Vec3::Y * (bore * 0.10)));
            mesh::merge(&mut imp, nose);
            TurboLayout {
                housing: add(housing),
                impeller: add(imp),
                center: hc,
                orient,
            }
        });
        // Main pipe: gently S-drifting spline rearward, one tube segment per
        // sim cell (colors stream per cell), with a resonator bulge mid-run.
        // Real pipes are meters long; compress so the engine stays the hero.
        let n_cells = bv.pipe_cells.len().max(1);
        let pipe_len = (n_cells as f32 * bore * 0.45).clamp(head_d * 1.2, head_d * 2.4);
        // Downpipe: axial turbine outlet — emerges from the volute's back
        // face when a turbo is fitted, flared at the root.
        let start = match &turbo {
            Some(t) => t.center + Vec3::Z * (bore * 0.18),
            None => cpos + Vec3::Z * coll_half,
        };
        let ctrl = [
            start,
            start + Vec3::Z * (pipe_len * 0.32) + Vec3::X * (out_sign * bore * 0.28),
            start + Vec3::Z * (pipe_len * 0.66) - Vec3::X * (out_sign * bore * 0.12)
                - Vec3::Y * (bore * 0.10),
            start + Vec3::Z * pipe_len,
        ];
        let path = catmull_rom(&ctrl, n_cells + 1);
        let mut radii: Vec<f32> = (0..=n_cells)
            .map(|k| {
                let t = k as f32 / n_cells as f32;
                let bulge = if (0.40..0.58).contains(&t) {
                    ((t - 0.40) / 0.18 * std::f32::consts::PI).sin() * 0.5
                } else {
                    0.0
                };
                bore * 0.17 * (1.0 + bulge)
            })
            .collect();
        if turbo.is_some() {
            radii[0] = bore * 0.22; // turbine-outlet flare at the volute face
        }
        let pipe = add(mesh::tube_mesh_tapered(&path, &radii, 8, [1.0; 4]));
        let pipe_end = *path.last().unwrap();
        // Muffler: capped oval body + flared, slightly dropped tip.
        let muffler = bv.muffler_t.map(|_| {
            let mut muf = mesh::cylinder_mesh(bore * 0.40, bore * 0.58, 10, [1.0; 4]);
            for (off, r0, r1) in [
                (-(bore * 0.70), bore * 0.20, bore * 0.40),
                (bore * 0.70, bore * 0.40, bore * 0.20),
            ] {
                let mut cap = mesh::cone_mesh(r0, r1, bore * 0.12, 10, [1.0; 4]);
                mesh::transform(&mut cap, Mat4::from_translation(Vec3::Y * off));
                mesh::merge(&mut muf, cap);
            }
            mesh::transform(
                &mut muf,
                Mat4::from_translation(pipe_end + Vec3::Z * (bore * 0.82))
                    * Mat4::from_rotation_x(std::f32::consts::FRAC_PI_2),
            );
            mesh::merge(&mut muf, flange(bore * 0.22, Vec3::Z, pipe_end, [1.0; 4]));
            let tip_root = pipe_end + Vec3::Z * (bore * 1.64);
            let tail = [
                tip_root,
                tip_root + Vec3::Z * (bore * 0.45) - Vec3::Y * (bore * 0.05),
                tip_root + Vec3::Z * (bore * 0.80) - Vec3::Y * (bore * 0.12),
            ];
            mesh::merge(
                &mut muf,
                mesh::tube_mesh_tapered(
                    &tail,
                    &[bore * 0.13, bore * 0.135, bore * 0.165],
                    10,
                    [1.0; 4],
                ),
            );
            add(muf)
        });
        let puff_at = turbo
            .as_ref()
            .map(|t| t.center + Vec3::Y * (bore * 0.9))
            .unwrap_or(cpos);
        bank_layouts.push(BankLayout {
            primaries,
            collector,
            pipe,
            muffler,
            turbo,
            puff_at,
        });
    }

    // Dressing: static valve springs (wireframe helices around each stem).
    let mut springs = MeshData::new();
    for (i, &(bank, _)) in m.cylinders.iter().enumerate() {
        let ba = bank as f32;
        let axis = ang_dir(ba);
        let perp = Vec3::new(axis.y, -axis.x, 0.0);
        let inboard = if axis.x >= 0.0 { -1.0f32 } else { 1.0 };
        for side in [inboard, -inboard] {
            let seat = axis * head_d + perp * (bore * 0.24 * side) + Vec3::Z * slots[i];
            let mut coil = mesh::helix_lines(bore * 0.055, bore * 0.15, 4.0, 36, rgba(STEEL, 0.9));
            mesh::transform(
                &mut coil,
                Mat4::from_translation(seat) * Mat4::from_rotation_z(-ba),
            );
            mesh::merge(&mut springs, coil);
        }
    }
    let dressing = add(springs);

    // Frame the engine plus the (compressed) exhaust run: rear extent is the
    // tailpipe tip; the camera target sits between engine and pipe.
    let z_far = if banks.is_empty() {
        span * 0.5 + bore
    } else {
        let max_cells = banks.iter().map(|b| b.pipe_cells.len().max(1)).max().unwrap() as f32;
        let pipe_len = (max_cells * bore * 0.45).clamp(head_d * 1.2, head_d * 2.4);
        z_rear + bore * 0.6 + pipe_len + bore * 2.4
    };
    let z_center = if banks.is_empty() { 0.0 } else { z_far * 0.3 };
    let radius = (head_d.max(span * 0.6 + bore))
        .max((z_far - z_center) * 0.85)
        .max(0.05);
    let center = Vec3::new(0.0, head_d * 0.25, z_center);
    SceneLayout {
        meshes,
        ghost,
        crank,
        rod,
        piston,
        valve,
        glow,
        puff,
        dressing,
        banks: bank_layouts,
        slots,
        head_d,
        center,
        radius,
    }
}

fn valve_lift(phi: f64, win: (f64, f64)) -> f32 {
    let pos = (phi - win.0).rem_euclid(CYCLE);
    if pos < win.1 {
        (0.5 * (1.0 - (std::f64::consts::TAU * pos / win.1).cos())) as f32
    } else {
        0.0
    }
}

/// Per-frame item list: opaque mechanism, then translucent ghost + glow.
pub(crate) fn frame_scene(
    layout: &SceneLayout,
    view: &ViewState,
    theta: f64,
    turbo_spin: f32,
    view_proj: Mat4,
) -> Scene {
    let m = &view.mech;
    let bore = m.bore as f32;
    let crank_r = m.crank_r as f32;
    let rod_l = m.rod as f32;
    let mut items = Vec::new();
    let mut translucent = Vec::new();
    items.push(DrawItem {
        mesh: layout.crank,
        model: crank_rot((theta % std::f64::consts::TAU) as f32),
        override_color: None,
        emissive: 0.0,
        translucent: false,
    });
    for (i, &(bank, fire)) in m.cylinders.iter().enumerate() {
        let ba = bank as f32;
        let z = layout.slots[i];
        let axis = ang_dir(ba);
        let perp = Vec3::new(axis.y, -axis.x, 0.0);
        let alpha = (theta - fire) as f32;
        let d = piston_travel(crank_r, rod_l, alpha);
        let pin = ang_dir(ba + alpha) * crank_r + Vec3::Z * z;
        let wrist = axis * d + Vec3::Z * z;
        items.push(DrawItem {
            mesh: layout.rod,
            model: rod_matrix(pin, wrist),
            override_color: None,
            emissive: 0.0,
            translucent: false,
        });
        items.push(DrawItem {
            mesh: layout.piston,
            model: Mat4::from_translation(axis * (d + bore * 0.17) + Vec3::Z * z)
                * Mat4::from_rotation_z(-ba),
            override_color: None,
            emissive: 0.0,
            translucent: false,
        });
        // Valves: intake inboard (cyan), exhaust outboard (orange).
        let inboard = if axis.x >= 0.0 { -1.0f32 } else { 1.0 };
        let phi = (theta - fire).rem_euclid(CYCLE);
        for (side, win, col) in [
            (inboard, view.intake_window, CYAN),
            (-inboard, view.exhaust_window, ACCENT),
        ] {
            let l = valve_lift(phi, win);
            let seat = axis * layout.head_d + perp * (bore * 0.24 * side) + Vec3::Z * z;
            items.push(DrawItem {
                mesh: layout.valve,
                model: Mat4::from_translation(seat - axis * (l * bore * 0.2))
                    * Mat4::from_rotation_z(-ba),
                override_color: Some(rgba(col, 1.0)),
                emissive: 0.6,
                translucent: false,
            });
        }
        // Combustion glow between crown and head.
        let (t_k, _) = view.chambers.get(i).copied().unwrap_or((300.0, 0.0));
        if t_k > 700.0 {
            let crown = d + bore * 0.34;
            let h = layout.head_d - crown;
            if h > 0.0 {
                let a = ((t_k - 700.0) / 1800.0).clamp(0.0, 1.0) * 0.55;
                translucent.push(DrawItem {
                    mesh: layout.glow,
                    model: Mat4::from_translation(axis * crown + Vec3::Z * z)
                        * Mat4::from_rotation_z(-ba)
                        * Mat4::from_scale(Vec3::new(1.0, h, 1.0)),
                    override_color: Some(rgba(heat_color(t_k), a)),
                    emissive: 1.0,
                    translucent: true,
                });
            }
        }
    }
    // Exhaust + turbo: primaries flash with their chamber, pipe cells stream
    // live temperature/pressure colors, the volute glows with outlet temp.
    let mut color_updates = Vec::new();
    for (bl, bv) in layout.banks.iter().zip(view.banks.iter()) {
        for &(ci, mid) in &bl.primaries {
            let (t, p) = view.chambers.get(ci).copied().unwrap_or((300.0, 101_325.0));
            items.push(DrawItem {
                mesh: mid,
                model: Mat4::IDENTITY,
                override_color: Some(exhaust_metal(t, p)),
                emissive: 0.35,
                translucent: false,
            });
        }
        items.push(DrawItem {
            mesh: bl.collector,
            model: Mat4::IDENTITY,
            override_color: Some(exhaust_metal(bv.collector_t, 101_325.0)),
            emissive: 0.35,
            translucent: false,
        });
        color_updates.push((
            bl.pipe,
            bv.pipe_cells
                .iter()
                .map(|&(t, p)| exhaust_metal(t, p))
                .collect(),
        ));
        items.push(DrawItem {
            mesh: bl.pipe,
            model: Mat4::IDENTITY,
            override_color: None, // vertex colors carry the live cell state
            emissive: 0.35,
            translucent: false,
        });
        if let (Some(mid), Some(mt)) = (bl.muffler, bv.muffler_t) {
            items.push(DrawItem {
                mesh: mid,
                model: Mat4::IDENTITY,
                override_color: Some(exhaust_metal(mt, 101_325.0)),
                emissive: 0.35,
                translucent: false,
            });
        }
        if let (Some(tl), Some(tb)) = (&bl.turbo, &bv.turbo) {
            let hot = exhaust_metal(tb.outlet_t, 101_325.0);
            // Housing is translucent so the spinning impeller reads through it.
            translucent.push(DrawItem {
                mesh: tl.housing,
                model: Mat4::IDENTITY,
                override_color: Some([hot[0], hot[1], hot[2], 0.6]),
                emissive: 0.5,
                translucent: true,
            });
            items.push(DrawItem {
                mesh: tl.impeller,
                model: Mat4::from_translation(tl.center)
                    * tl.orient
                    * Mat4::from_rotation_y(turbo_spin),
                override_color: None,
                emissive: 0.3,
                translucent: false,
            });
            if tb.vent > 0.01 {
                let a = (tb.vent * 6.0).min(1.0) * 0.8;
                translucent.push(DrawItem {
                    mesh: layout.puff,
                    model: Mat4::from_translation(bl.puff_at)
                        * Mat4::from_scale(Vec3::splat(bore * (0.35 + tb.vent.min(0.4) * 2.5))),
                    override_color: Some([0.9, 0.92, 0.96, a]),
                    emissive: 1.0,
                    translucent: true,
                });
            }
        }
    }
    items.push(DrawItem {
        mesh: layout.dressing,
        model: Mat4::IDENTITY,
        override_color: None,
        emissive: 0.15,
        translucent: false,
    });
    items.push(DrawItem {
        mesh: layout.ghost,
        model: Mat4::IDENTITY,
        override_color: None,
        emissive: 0.4,
        translucent: true,
    });
    items.extend(translucent); // glows/housings/puffs draw after the ghost
    Scene {
        items,
        color_updates,
        view_proj,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use catback_sim::mechanism::DrawInfo;
    use glam::Vec4;

    fn i4() -> DrawInfo {
        DrawInfo {
            crank_r: 0.045,
            rod: 0.15,
            bore: 0.086,
            cylinders: (0..4)
                .map(|i| (0.0, i as f64 * std::f64::consts::PI))
                .collect(),
        }
    }

    fn view_of(m: &DrawInfo) -> catback_sim::ViewState {
        catback_sim::ViewState {
            mech: m.clone(),
            intake_window: (0.0, 3.0),
            exhaust_window: (9.0, 3.0),
            chambers: vec![(300.0, 101_325.0); m.cylinders.len()],
            ..Default::default()
        }
    }

    #[test]
    fn layout_dimensions() {
        let m = i4();
        let l = build_layout(&m, &[]);
        assert_eq!(l.slots.len(), 4);
        assert!((l.head_d - (0.15 + 0.045 + 0.086 * 0.55) as f32).abs() < 1e-6);
        assert!(!l.meshes.is_empty() && l.radius > 0.0);
    }

    #[test]
    fn piston_at_tdc_when_theta_equals_fire() {
        let m = i4();
        let l = build_layout(&m, &[]);
        let s = frame_scene(&l, &view_of(&m), 0.0, 0.0, glam::Mat4::IDENTITY);
        // Cylinder 0 fires at theta=0: piston center at d_max + 0.17*bore.
        let piston0 = s.items.iter().find(|i| i.mesh == l.piston).unwrap();
        let want = (0.15 + 0.045 + 0.086 * 0.17) as f32;
        assert!((piston0.model.w_axis.y - want).abs() < 1e-4);
        assert!(piston0.model.w_axis.x.abs() < 1e-5); // bank 0: straight up
    }

    #[test]
    fn rod_spans_pin_to_wrist() {
        let m = i4();
        let l = build_layout(&m, &[]);
        let theta = 1.234_f64;
        let s = frame_scene(&l, &view_of(&m), theta, 0.0, glam::Mat4::IDENTITY);
        let rod0 = s.items.iter().find(|i| i.mesh == l.rod).unwrap();
        let small_end = rod0.model * Vec4::new(0.0, 0.15, 0.0, 1.0);
        let d = mesh::piston_travel(0.045, 0.15, theta as f32);
        assert!(
            small_end
                .truncate()
                .distance(mesh::ang_dir(0.0) * d + glam::Vec3::Z * l.slots[0])
                < 1e-4
        );
    }

    #[test]
    fn crank_item_rotates_with_theta() {
        let m = i4();
        let l = build_layout(&m, &[]);
        let s = frame_scene(&l, &view_of(&m), 0.9, 0.0, glam::Mat4::IDENTITY);
        let crank = s.items.iter().find(|i| i.mesh == l.crank).unwrap();
        let got = crank.model * mesh::ang_dir(0.0).extend(1.0);
        assert!(got.truncate().distance(mesh::ang_dir(0.9)) < 1e-5);
    }

    fn bank_view(cells: usize, turbo: bool) -> catback_sim::BankView {
        catback_sim::BankView {
            collector_t: 900.0,
            pipe_cells: vec![(700.0, 101_325.0); cells],
            muffler_t: Some(500.0),
            turbo: turbo.then_some(catback_sim::TurboBankView {
                shaft_rpm: 80_000.0,
                outlet_t: 1000.0,
                vent: 0.0,
            }),
        }
    }

    #[test]
    fn exhaust_pipe_segments_match_cells_and_run_rearward() {
        let m = i4();
        let l = build_layout(&m, &[bank_view(12, false)]);
        assert_eq!(l.banks.len(), 1);
        let b = &l.banks[0];
        assert_eq!(b.primaries.len(), 4);
        let pipe = &l.meshes[b.pipe];
        assert_eq!(pipe.seg_spans.len(), 12);
        let (s0, _) = pipe.seg_spans[0];
        let (sl, nl) = pipe.seg_spans[11];
        let z_first = pipe.positions[s0 as usize].z;
        let z_last = pipe.positions[(sl + nl - 1) as usize].z;
        assert!(z_last > z_first); // rearward = +Z
        assert!(b.muffler.is_some() && b.turbo.is_none());
    }

    #[test]
    fn v_banks_mirror_and_carry_twin_turbos() {
        let v8 = DrawInfo {
            crank_r: 0.046,
            rod: 0.144,
            bore: 0.093,
            cylinders: (0..8)
                .map(|i| {
                    let v = std::f64::consts::FRAC_PI_4;
                    (
                        if i % 2 == 0 { -v } else { v },
                        i as f64 * std::f64::consts::FRAC_PI_2,
                    )
                })
                .collect(),
        };
        let l = build_layout(&v8, &[bank_view(8, true), bank_view(8, true)]);
        assert_eq!(l.banks.len(), 2);
        // Mirrored runs: the per-bank fixtures sit on opposite x sides.
        assert_eq!(
            l.banks[0].puff_at.x.signum(),
            -l.banks[1].puff_at.x.signum()
        );
        assert_eq!(l.banks[0].primaries.len(), 4);
        assert!(l.banks.iter().all(|b| b.turbo.is_some()));
    }

    #[test]
    fn frame_streams_cell_colors_and_puffs_on_vent() {
        let m = i4();
        let mut bv = bank_view(6, true);
        let l = build_layout(&m, &[bv.clone()]);
        let mut v = view_of(&m);
        v.banks = vec![bv.clone()];
        let s = frame_scene(&l, &v, 0.0, 0.3, glam::Mat4::IDENTITY);
        let (pipe_mesh, colors) = &s.color_updates[0];
        assert_eq!(*pipe_mesh, l.banks[0].pipe);
        assert_eq!(colors.len(), 6);
        assert!(!s.items.iter().any(|i| i.mesh == l.puff)); // vent = 0
        bv.turbo.as_mut().unwrap().vent = 0.2;
        v.banks = vec![bv];
        let s = frame_scene(&l, &v, 0.0, 0.3, glam::Mat4::IDENTITY);
        assert!(s.items.iter().any(|i| i.mesh == l.puff && i.translucent));
    }

    #[test]
    fn exhaust_metal_blues_then_reddens_and_pulses_brighten() {
        let blue = exhaust_metal(650.0, 101_325.0);
        assert!(blue[2] > blue[0]); // burnt blue band
        let red = exhaust_metal(950.0, 101_325.0);
        assert!(red[0] > red[2]); // hot red band
        let calm = exhaust_metal(700.0, 101_325.0);
        let pulse = exhaust_metal(700.0, 140_000.0);
        assert!(pulse.iter().take(3).sum::<f32>() > calm.iter().take(3).sum::<f32>());
    }

    #[test]
    fn geom_key_detects_engine_swaps() {
        let m = i4();
        let mut v = view_of(&m);
        v.banks = vec![bank_view(12, false)];
        let k1 = geom_key(&v);
        assert!(k1 == geom_key(&v));
        let mut v2 = v.clone();
        v2.mech.bore = 0.09;
        assert!(k1 != geom_key(&v2));
        let mut v3 = v.clone();
        v3.banks[0].pipe_cells.push((300.0, 101_325.0));
        assert!(k1 != geom_key(&v3));
    }

    #[test]
    fn glow_only_when_hot() {
        let m = i4();
        let l = build_layout(&m, &[]);
        let mut v = view_of(&m);
        assert!(!frame_scene(&l, &v, 0.0, 0.0, glam::Mat4::IDENTITY)
            .items
            .iter()
            .any(|i| i.mesh == l.glow));
        v.chambers[0] = (2200.0, 4.0e6);
        let s = frame_scene(&l, &v, 0.0, 0.0, glam::Mat4::IDENTITY);
        let glow: Vec<_> = s.items.iter().filter(|i| i.mesh == l.glow).collect();
        assert_eq!(glow.len(), 1);
        assert!(glow[0].translucent && glow[0].emissive == 1.0);
    }
}
