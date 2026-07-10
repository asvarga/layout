//! World ↔ screen mapping: pan and zoom.
//!
//! The engine simulates in world units; the camera decides which patch of the
//! world fills the canvas. Zoom is anchored at the pointer so the point under
//! the cursor stays put while zooming.

use eframe::egui;
use layout_core::Vec2;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Serialize, Deserialize)]
pub struct Camera {
    /// World point at the center of the canvas.
    pub center: [f32; 2],
    /// Pixels per world unit.
    pub zoom: f32,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            center: [0.0, 0.0],
            zoom: 1.0,
        }
    }
}

impl Camera {
    pub fn center_vec(self) -> Vec2 {
        Vec2::new(self.center[0], self.center[1])
    }

    pub fn to_screen(self, canvas: egui::Rect, world: Vec2) -> egui::Pos2 {
        let rel = (world - self.center_vec()) * self.zoom;
        canvas.center() + egui::vec2(rel.x, rel.y)
    }

    pub fn to_world(self, canvas: egui::Rect, screen: egui::Pos2) -> Vec2 {
        let rel = screen - canvas.center();
        self.center_vec() + Vec2::new(rel.x, rel.y) / self.zoom
    }

    /// The world-space rectangle currently visible, expanded by `margin`
    /// world units (for culling without popping at the borders).
    pub fn world_viewport(self, canvas: egui::Rect, margin: f32) -> (Vec2, Vec2) {
        let min = self.to_world(canvas, canvas.min);
        let max = self.to_world(canvas, canvas.max);
        (
            min - Vec2::new(margin, margin),
            max + Vec2::new(margin, margin),
        )
    }

    pub fn pan_pixels(&mut self, delta: egui::Vec2) {
        let world_delta = Vec2::new(delta.x, delta.y) / self.zoom;
        self.center[0] -= world_delta.x;
        self.center[1] -= world_delta.y;
    }

    /// Multiply zoom by `factor`, keeping the world point under `anchor`
    /// (a screen position) fixed.
    pub fn zoom_at(&mut self, canvas: egui::Rect, anchor: egui::Pos2, factor: f32) {
        let before = self.to_world(canvas, anchor);
        self.zoom = (self.zoom * factor).clamp(0.02, 40.0);
        let after = self.to_world(canvas, anchor);
        let drift = before - after;
        self.center[0] += drift.x;
        self.center[1] += drift.y;
    }

    /// Center and zoom so the world box `(min, max)` fills ~90% of the canvas.
    pub fn fit(&mut self, canvas: egui::Rect, min: Vec2, max: Vec2) {
        let size = max - min;
        let center = (min + max) / 2.0;
        self.center = [center.x, center.y];
        let zx = canvas.width() / size.x.max(1.0);
        let zy = canvas.height() / size.y.max(1.0);
        self.zoom = (zx.min(zy) * 0.9).clamp(0.02, 4.0);
    }
}
