//! Orbit camera: slow auto-spin until the user grabs it.

use glam::{Mat4, Vec3};

const AUTO_RATE: f32 = 0.25; // rad/s
const PITCH_MAX: f32 = 1.35;

pub(crate) struct OrbitCamera {
    pub yaw: f32,
    pub pitch: f32,
    pub dist: f32,
    pub target: Vec3,
    pub auto: bool,
    home: (f32, f32, f32), // (yaw, pitch, dist)
}

impl OrbitCamera {
    /// Frame a bounding sphere: 3/4 view, distance scaled to fit.
    pub fn frame(center: Vec3, radius: f32) -> Self {
        let dist = (radius * 2.0).max(0.1);
        Self {
            yaw: 0.7,
            pitch: 0.32,
            dist,
            target: center,
            auto: true,
            home: (0.7, 0.32, dist),
        }
    }

    pub fn update(&mut self, dt: f32) {
        if self.auto {
            self.yaw = (self.yaw + AUTO_RATE * dt) % std::f32::consts::TAU;
        }
    }

    pub fn drag(&mut self, delta: egui::Vec2) {
        self.auto = false;
        self.yaw -= delta.x * 0.01;
        self.pitch = (self.pitch + delta.y * 0.01).clamp(-PITCH_MAX, PITCH_MAX);
    }

    /// Positive scroll zooms in. Clamped to [0.3, 4]x the framing distance.
    pub fn zoom(&mut self, scroll: f32) {
        let (_, _, d0) = self.home;
        self.dist = (self.dist * (-scroll * 0.0015).exp()).clamp(d0 * 0.3, d0 * 4.0);
    }

    pub fn reset(&mut self) {
        let (y, p, d) = self.home;
        (self.yaw, self.pitch, self.dist) = (y, p, d);
        self.auto = true;
    }

    pub fn eye(&self) -> Vec3 {
        let (sy, cy) = self.yaw.sin_cos();
        let (sp, cp) = self.pitch.sin_cos();
        self.target + Vec3::new(sy * cp, sp, cy * cp) * self.dist
    }

    pub fn view_proj(&self, aspect: f32) -> Mat4 {
        let view = Mat4::look_at_rh(self.eye(), self.target, Vec3::Y);
        let proj = Mat4::perspective_rh_gl(
            45f32.to_radians(),
            aspect.max(0.1),
            self.dist * 0.02,
            self.dist * 20.0,
        );
        proj * view
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{Vec3, Vec4};

    #[test]
    fn eye_sits_at_dist_from_target() {
        let c = OrbitCamera::frame(Vec3::new(1.0, 2.0, 3.0), 2.0);
        assert!((c.eye().distance(Vec3::new(1.0, 2.0, 3.0)) - c.dist).abs() < 1e-4);
    }

    #[test]
    fn target_projects_to_clip_center() {
        let c = OrbitCamera::frame(Vec3::new(0.5, -0.2, 4.0), 1.5);
        let clip = c.view_proj(1.6) * Vec4::new(0.5, -0.2, 4.0, 1.0);
        let ndc = clip / clip.w;
        assert!(ndc.x.abs() < 1e-4 && ndc.y.abs() < 1e-4);
        assert!(ndc.z > -1.0 && ndc.z < 1.0);
    }

    #[test]
    fn drag_disables_auto_and_clamps_pitch() {
        let mut c = OrbitCamera::frame(Vec3::ZERO, 1.0);
        assert!(c.auto);
        c.drag(egui::vec2(0.0, 1e6));
        assert!(!c.auto);
        assert!((c.pitch - 1.35).abs() < 1e-4);
    }

    #[test]
    fn zoom_clamps_to_home_band() {
        let mut c = OrbitCamera::frame(Vec3::ZERO, 1.0);
        let home = c.dist;
        c.zoom(1e6);
        assert!((c.dist - home * 0.3).abs() < 1e-3);
        c.zoom(-1e6);
        assert!((c.dist - home * 4.0).abs() < 1e-2);
    }

    #[test]
    fn reset_restores_home_and_auto() {
        let mut c = OrbitCamera::frame(Vec3::ZERO, 1.0);
        let (yaw0, dist0) = (c.yaw, c.dist);
        c.drag(egui::vec2(50.0, 30.0));
        c.zoom(300.0);
        c.reset();
        assert!(c.auto && (c.yaw - yaw0).abs() < 1e-6 && (c.dist - dist0).abs() < 1e-6);
    }

    #[test]
    fn update_orbits_only_when_auto() {
        let mut c = OrbitCamera::frame(Vec3::ZERO, 1.0);
        let y0 = c.yaw;
        c.update(1.0);
        assert!((c.yaw - y0).abs() > 0.1);
        c.drag(egui::vec2(1.0, 0.0));
        let y1 = c.yaw;
        c.update(1.0);
        assert_eq!(c.yaw, y1);
    }
}
