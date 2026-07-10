//! The graph canvas: rendering and direct manipulation.
//!
//! Interactions:
//! - drag a node to move it (the simulation stays warm and flows around it)
//! - double-click a node to lock/unlock it (locked nodes never move; shown
//!   with an accent ring)
//! - drag empty space to pan, scroll/pinch to zoom (anchored at the pointer)
//!
//! Rendering scales: everything outside the viewport is culled, and labels
//! only draw once they'd be legible at the current zoom, so a 5000-node
//! graph doesn't drown the painter in unreadable text.

use eframe::egui::{self, Align2, Color32, FontId, Rect, Sense, Shape, Stroke};
use eframe::epaint::QuadraticBezierShape;
use layout_core::{Layout, NodeId, Vec2};
use std::collections::HashMap;

use crate::camera::Camera;

/// Labels shorter than this on screen are not drawn (and not worth
/// simulating: the app gates the engine's label physics on the same bar).
pub const MIN_LABEL_PX: f32 = 8.0;

/// What the pointer is currently dragging.
#[derive(Default, Clone, Copy, PartialEq)]
pub enum Drag {
    #[default]
    None,
    Node(NodeId),
    Pan,
}

pub struct CanvasState {
    pub camera: Camera,
    pub drag: Drag,
    pub hovered: Option<NodeId>,
}

/// Node fill colors by cluster: evenly spread hues, theme-aware lightness.
pub fn cluster_color(cluster: usize, dark_mode: bool) -> Color32 {
    let hue = (cluster as f32 * 0.618_034) % 1.0; // Golden-ratio spacing.
    let (s, v) = if dark_mode {
        (0.55, 0.85)
    } else {
        (0.55, 0.75)
    };
    hsv_to_color(hue, s, v)
}

#[allow(clippy::many_single_char_names)] // Textbook HSV→RGB; the letters *are* the notation.
fn hsv_to_color(h: f32, s: f32, v: f32) -> Color32 {
    let i = (h * 6.0).floor();
    let f = h * 6.0 - i;
    let (p, q, t) = (v * (1.0 - s), v * (1.0 - f * s), v * (1.0 - (1.0 - f) * s));
    let (r, g, b) = match i as i32 % 6 {
        0 => (v, t, p),
        1 => (q, v, p),
        2 => (p, v, t),
        3 => (p, q, v),
        4 => (t, p, v),
        _ => (v, p, q),
    };
    Color32::from_rgb((r * 255.0) as u8, (g * 255.0) as u8, (b * 255.0) as u8)
}

/// Show the canvas: handle input against `layout`, then paint it.
pub fn show(
    ui: &mut egui::Ui,
    layout: &mut Layout,
    state: &mut CanvasState,
    colors: &HashMap<NodeId, usize>,
) {
    let (canvas, response) = ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
    handle_input(ui, &response, canvas, layout, state);
    paint(ui, canvas, layout, state, colors);
    hover_tooltip(&response, layout, state);
}

fn handle_input(
    ui: &egui::Ui,
    response: &egui::Response,
    canvas: Rect,
    layout: &mut Layout,
    state: &mut CanvasState,
) {
    let pointer_world = response
        .hover_pos()
        .map(|p| state.camera.to_world(canvas, p));
    state.hovered = pointer_world.and_then(|p| hit_test(layout, p, 4.0 / state.camera.zoom));

    if response.drag_started() {
        state.drag = match state.hovered {
            Some(id) => {
                layout.set_interacting(true);
                Drag::Node(id)
            }
            None => Drag::Pan,
        };
    }
    if response.dragged() {
        match state.drag {
            Drag::Node(id) => {
                if let (Some(world), Some(node)) = (pointer_world, layout.graph.node_mut(id)) {
                    node.pos = world;
                    node.vel = Vec2::ZERO;
                }
            }
            Drag::Pan => state.camera.pan_pixels(response.drag_delta()),
            Drag::None => {}
        }
    }
    if response.drag_stopped() {
        if let Drag::Node(_) = state.drag {
            layout.set_interacting(false);
        }
        state.drag = Drag::None;
    }
    if response.double_clicked() {
        if let Some(id) = state.hovered {
            if let Some(node) = layout.graph.node_mut(id) {
                node.locked = !node.locked;
            }
            // A brief simmer so the neighborhood adjusts to the new pin.
            layout.set_interacting(true);
            layout.set_interacting(false);
        }
    }
    if response.hovered() {
        let (scroll, pinch, hover) = ui.input(|input| {
            (
                input.raw_scroll_delta.y,
                input.zoom_delta(),
                input.pointer.hover_pos(),
            )
        });
        let factor = pinch * (scroll * 0.0015).exp();
        if (factor - 1.0).abs() > 1e-4 {
            let anchor = hover.unwrap_or_else(|| canvas.center());
            state.camera.zoom_at(canvas, anchor, factor);
        }
    }
}

fn paint(
    ui: &egui::Ui,
    canvas: Rect,
    layout: &Layout,
    state: &CanvasState,
    colors: &HashMap<NodeId, usize>,
) {
    let painter = ui.painter_at(canvas);
    let dark = ui.visuals().dark_mode;
    let zoom = state.camera.zoom;
    let (view_min, view_max) = state.camera.world_viewport(canvas, 50.0);
    let in_view =
        |p: Vec2| p.x >= view_min.x && p.x <= view_max.x && p.y >= view_min.y && p.y <= view_max.y;

    let edge_color = if dark {
        Color32::from_gray(110).gamma_multiply(0.6)
    } else {
        Color32::from_gray(120).gamma_multiply(0.7)
    };
    let edge_stroke = Stroke::new((1.3 * zoom).clamp(0.4, 3.0), edge_color);

    // Edges: quadratic Béziers through each edge's simulated waypoint.
    for edge_id in layout.graph.edge_ids().collect::<Vec<_>>() {
        let Some(edge) = layout.graph.edge(edge_id) else {
            continue;
        };
        let (Some(na), Some(nb)) = (layout.graph.node(edge.a), layout.graph.node(edge.b)) else {
            continue;
        };
        let (pa, pb, wp) = (na.pos, nb.pos, edge.waypoint);
        if !(in_view(pa) || in_view(pb) || in_view(wp)) {
            continue;
        }
        let Some(ctrl) = layout.graph.edge_control_point(edge_id) else {
            continue;
        };
        painter.add(Shape::from(QuadraticBezierShape::from_points_stroke(
            [
                state.camera.to_screen(canvas, pa),
                state.camera.to_screen(canvas, ctrl),
                state.camera.to_screen(canvas, pb),
            ],
            false,
            Color32::TRANSPARENT,
            edge_stroke,
        )));
        if let Some(label) = &edge.label {
            draw_label(
                &painter,
                canvas,
                &state.camera,
                wp + label.offset,
                label.size,
                &label.text,
                9.5,
                dark,
                true,
            );
        }
    }

    // Nodes.
    let lock_ring = if dark {
        Color32::from_rgb(255, 196, 0)
    } else {
        Color32::from_rgb(200, 120, 0)
    };
    for node_id in layout.graph.node_ids().collect::<Vec<_>>() {
        let Some(node) = layout.graph.node(node_id) else {
            continue;
        };
        if !in_view(node.pos) {
            continue;
        }
        let center = state.camera.to_screen(canvas, node.pos);
        let r = node.radius * zoom;
        let cluster = colors.get(&node_id).copied().unwrap_or(0);
        let mut fill = cluster_color(cluster, dark);
        if state.hovered == Some(node_id) {
            fill = fill.gamma_multiply(1.3);
        }
        painter.circle_filled(center, r, fill);
        if node.locked {
            // Accent ring marks a pinned node.
            painter.circle_stroke(
                center,
                r + (1.5 * zoom).max(1.0),
                Stroke::new((1.8 * zoom).clamp(1.0, 4.0), lock_ring),
            );
        } else if r > 2.5 {
            let rim = if dark {
                Color32::from_gray(20)
            } else {
                Color32::from_gray(255)
            };
            painter.circle_stroke(center, r, Stroke::new(1.0_f32, rim));
        }
        if let Some(label) = &node.label {
            draw_label(
                &painter,
                canvas,
                &state.camera,
                node.pos + label.offset,
                label.size,
                &label.text,
                11.0,
                dark,
                false,
            );
        }
    }
}

/// Hover tooltip with node facts.
fn hover_tooltip(response: &egui::Response, layout: &Layout, state: &CanvasState) {
    if let Some(id) = state.hovered {
        if state.drag == Drag::None {
            if let Some(node) = layout.graph.node(id) {
                let text = format!(
                    "{} — degree {}{}",
                    node.label.as_ref().map_or("node", |l| l.text.as_str()),
                    node.degree(),
                    if node.locked {
                        " · locked (double-click to release)"
                    } else {
                        ""
                    }
                );
                response.clone().on_hover_text(text);
            }
        }
    }
}

/// Nearest node whose disc (plus `slack` world units) contains `p`.
fn hit_test(layout: &Layout, p: Vec2, slack: f32) -> Option<NodeId> {
    let mut best: Option<(NodeId, f32)> = None;
    for id in layout.graph.node_ids() {
        let Some(node) = layout.graph.node(id) else {
            continue;
        };
        let d = node.pos.distance(p);
        if d <= node.radius + slack && best.is_none_or(|(_, bd)| d < bd) {
            best = Some((id, d));
        }
    }
    best.map(|(id, _)| id)
}

/// A label: pill background + text, drawn only when it would be legible.
#[allow(clippy::too_many_arguments)]
fn draw_label(
    painter: &egui::Painter,
    canvas: Rect,
    camera: &Camera,
    world_center: Vec2,
    world_size: Vec2,
    text: &str,
    base_font: f32,
    dark: bool,
    subtle: bool,
) {
    let px_height = world_size.y * camera.zoom;
    if px_height < MIN_LABEL_PX {
        return; // Would be unreadable; declutter instead.
    }
    let center = camera.to_screen(canvas, world_center);
    let half = egui::vec2(world_size.x, world_size.y) * camera.zoom / 2.0;
    let rect = Rect::from_center_size(center, half * 2.0);
    if !canvas.intersects(rect) {
        return;
    }
    let (bg, fg) = if dark {
        (Color32::from_black_alpha(160), Color32::from_gray(230))
    } else {
        (Color32::from_white_alpha(200), Color32::from_gray(30))
    };
    let fg = if subtle { fg.gamma_multiply(0.75) } else { fg };
    painter.rect_filled(rect, 3.0 * camera.zoom, bg);
    painter.text(
        center,
        Align2::CENTER_CENTER,
        text,
        FontId::proportional(base_font * camera.zoom),
        fg,
    );
}
