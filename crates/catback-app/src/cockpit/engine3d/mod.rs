//! True-3D hero engine view: procedural meshes, orbit camera, glow renderer.
// TODO(Task 9): remove this allow once the renderer consumes the module.
#![allow(dead_code)]

pub(crate) mod camera;
pub(crate) mod mesh;

use self::mesh::{ang_dir, axial_slots, crank_rot, piston_travel, rgba, rod_matrix, MeshData};
use crate::cockpit::{heat_color, ACCENT, CYAN};
use catback_sim::mechanism::{DrawInfo, CYCLE};
use catback_sim::{BankView, ViewState};
use glam::{Mat4, Vec3};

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
    pub out_sign: f32,
}

pub(crate) struct BankLayout {
    pub bank: f32,
    pub out_sign: f32,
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

    let _ = banks; // exhaust/turbo assembly lands in Task 8
    let radius = (head_d.max(span * 0.6 + bore) * 1.2).max(0.05);
    SceneLayout {
        meshes,
        ghost,
        crank,
        rod,
        piston,
        valve,
        glow,
        puff,
        banks: Vec::new(),
        slots,
        head_d,
        center: Vec3::new(0.0, head_d * 0.3, 0.0),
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
    let _ = turbo_spin; // consumed in Task 8
    items.push(DrawItem {
        mesh: layout.ghost,
        model: Mat4::IDENTITY,
        override_color: None,
        emissive: 0.4,
        translucent: true,
    });
    items.extend(translucent); // glows draw after the ghost
    Scene {
        items,
        color_updates: Vec::new(),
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
