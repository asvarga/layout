//! The graph canvas: rendering and direct manipulation.
//!
//! Interactions:
//! - drag a node to move it (the simulation stays warm and flows around it);
//!   dragging a node that's part of the selection moves the whole selection
//! - click a node to select it, shift-click to add/remove; click empty space
//!   to clear the selection
//! - shift-drag empty space to rubber-band select every node in the rectangle
//! - a multi-node selection keeps a persistent box around it: drag inside the
//!   box to move the whole group, double-click it to lock/unlock the group
//! - double-click a node to lock/unlock it (locked nodes never move; shown
//!   with an accent ring)
//! - drag empty space to pan, scroll/pinch to zoom (anchored at the pointer)
//!
//! Rendering scales: everything outside the viewport is culled, and labels
//! only draw once they'd be legible at the current zoom, so a 5000-node
//! graph doesn't drown the painter in unreadable text. Containers paint as
//! translucent panels behind the graph (outermost first, so nesting reads),
//! and directed edges get an arrowhead at their target.

use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Sense, Shape, Stroke};
use eframe::epaint::QuadraticBezierShape;
use layout_core::{Container, ContainerId, Layout, NodeId, Vec2};
use std::collections::{HashMap, HashSet};

use crate::camera::Camera;

/// Labels shorter than this on screen are not drawn (and not worth
/// simulating: the app gates the engine's label physics on the same bar).
pub const MIN_LABEL_PX: f32 = 8.0;

/// What the pointer is currently dragging.
#[derive(Default, Clone, Copy, PartialEq)]
pub enum Drag {
    #[default]
    None,
    /// Moving a single node (pointer-follow).
    Node(NodeId),
    /// Moving every selected node together.
    Group,
    Pan,
    /// Rubber-band selection; `origin` is the press point in screen space.
    Select {
        origin: Pos2,
    },
}

pub struct CanvasState {
    pub camera: Camera,
    pub drag: Drag,
    pub hovered: Option<NodeId>,
    /// Currently selected nodes.
    pub selected: HashSet<NodeId>,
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
    // Refresh container boxes from the just-updated positions so the panels we
    // paint hug their members even while the simulation is asleep.
    layout.graph.recompute_container_bounds();
    paint(ui, canvas, layout, state, colors);
    paint_selection_box(ui, canvas, layout, state);
    paint_marquee(ui, &response, canvas, state);
    hover_tooltip(&response, layout, state);
}

// A linear dispatch over this frame's pointer events; splitting it would only
// scatter the interaction logic without making it any clearer.
#[allow(clippy::too_many_lines)]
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
    let shift = ui.input(|i| i.modifiers.shift);

    // The persistent box around a multi-node selection is a handle: a background
    // press inside it drags the group, a double-click inside it locks the group,
    // and a single click inside it leaves the selection intact. Snapshot the
    // world-space bounds now, before we borrow `layout` mutably below, into a
    // cheap "is this screen point inside the box?" predicate.
    let sel_bounds = selection_bounds(layout, &state.selected);
    let camera = state.camera;
    let in_selection_box = move |screen: Pos2| {
        sel_bounds.is_some_and(|(min, max)| {
            let w = camera.to_world(canvas, screen);
            w.x >= min.x && w.x <= max.x && w.y >= min.y && w.y <= max.y
        })
    };
    let pressed_in_box = || {
        response
            .interact_pointer_pos()
            .is_some_and(in_selection_box)
    };

    if response.drag_started() {
        state.drag = match state.hovered {
            Some(id) => {
                layout.set_interacting(true);
                // Grabbing a node that's part of a multi-node selection moves
                // the whole group; otherwise it's a plain single-node drag.
                if state.selected.len() > 1 && state.selected.contains(&id) {
                    Drag::Group
                } else {
                    Drag::Node(id)
                }
            }
            // Shift-drag over empty space rubber-band selects; a plain drag pans.
            None if shift => Drag::Select {
                origin: response
                    .interact_pointer_pos()
                    .unwrap_or_else(|| canvas.center()),
            },
            // A background press inside the selection box grabs the whole group.
            None if pressed_in_box() => {
                layout.set_interacting(true);
                Drag::Group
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
            Drag::Group => {
                let delta = response.drag_delta() / state.camera.zoom;
                let world_delta = Vec2::new(delta.x, delta.y);
                for &id in &state.selected {
                    if let Some(node) = layout.graph.node_mut(id) {
                        node.pos += world_delta;
                        node.vel = Vec2::ZERO;
                    }
                }
            }
            Drag::Pan => state.camera.pan_pixels(response.drag_delta()),
            Drag::Select { .. } | Drag::None => {}
        }
    }
    if response.drag_stopped() {
        match state.drag {
            Drag::Node(_) | Drag::Group => layout.set_interacting(false),
            Drag::Select { origin } => select_within(layout, state, canvas, origin, response),
            Drag::Pan | Drag::None => {}
        }
        state.drag = Drag::None;
    }
    if response.clicked() {
        match state.hovered {
            // Shift-click toggles a node; a plain click selects only it.
            Some(id) => {
                if shift {
                    if !state.selected.remove(&id) {
                        state.selected.insert(id);
                    }
                } else {
                    state.selected.clear();
                    state.selected.insert(id);
                }
            }
            // Clicking empty space clears the selection (unless extending it) —
            // but a click inside the selection box keeps it, so the box reads as
            // a solid handle and survives the first click of a lock-all
            // double-click.
            None if !shift && !pressed_in_box() => state.selected.clear(),
            None => {}
        }
    }
    if response.double_clicked() {
        if let Some(id) = state.hovered {
            if let Some(node) = layout.graph.node_mut(id) {
                node.locked = !node.locked;
            }
            // A brief simmer so the neighborhood adjusts to the new pin.
            layout.set_interacting(true);
            layout.set_interacting(false);
        } else if pressed_in_box() {
            // Double-clicking the selection box locks the whole group (or
            // releases it if it's already all locked).
            toggle_lock_all(layout, &state.selected);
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

// One straight-line pass over edges then nodes; splitting it would only add
// indirection without making the rendering order any clearer.
#[allow(clippy::too_many_lines)]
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

    // Containers first, so they sit as panels behind the graph. Shallow
    // (outermost) boxes paint first; nested children draw on top of them, so
    // stacked translucent fills read as nesting.
    let mut boxes: Vec<(u32, usize, ContainerId)> = layout
        .graph
        .container_ids()
        .enumerate()
        .filter_map(|(color_idx, id)| {
            let c = layout.graph.container(id)?;
            c.has_content()
                .then(|| (container_depth(layout, id), color_idx, id))
        })
        .collect();
    boxes.sort_by_key(|&(depth, _, _)| depth);
    for (depth, color_idx, id) in boxes {
        let c = layout.graph.container(id).unwrap();
        let (wmin, wmax) = c.bounds();
        if wmax.x < view_min.x || wmin.x > view_max.x || wmax.y < view_min.y || wmin.y > view_max.y
        {
            continue; // Off-screen.
        }
        let rect = Rect::from_two_pos(
            state.camera.to_screen(canvas, wmin),
            state.camera.to_screen(canvas, wmax),
        );
        let hue = cluster_color(color_idx, dark);
        // Deeper boxes get a touch more fill so nesting is legible.
        let fill_alpha = (18 + depth * 10).min(52) as u8;
        let fill = Color32::from_rgba_unmultiplied(hue.r(), hue.g(), hue.b(), fill_alpha);
        let stroke_color = Color32::from_rgba_unmultiplied(hue.r(), hue.g(), hue.b(), 170);
        painter.rect(
            rect,
            (6.0 * zoom).clamp(2.0, 12.0),
            fill,
            Stroke::new((1.2 * zoom).clamp(0.6, 2.5), stroke_color),
        );
        if let Some(label) = &c.label {
            // Title pill tucked into the top-left corner.
            let corner = wmin + label.size / 2.0 + Vec2::new(4.0, 4.0);
            draw_label(
                &painter,
                canvas,
                &state.camera,
                corner,
                label.size,
                &label.text,
                10.5,
                dark,
                false,
            );
        }
    }

    let edge_color = if dark {
        Color32::from_gray(110).gamma_multiply(0.6)
    } else {
        Color32::from_gray(120).gamma_multiply(0.7)
    };
    let edge_stroke = Stroke::new((1.3 * zoom).clamp(0.4, 3.0), edge_color);
    // A stronger tint for arrowheads so direction reads at a glance.
    let arrow_color = if dark {
        Color32::from_gray(170)
    } else {
        Color32::from_gray(90)
    };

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
        let a_screen = state.camera.to_screen(canvas, pa);
        let ctrl_screen = state.camera.to_screen(canvas, ctrl);
        let b_screen = state.camera.to_screen(canvas, pb);
        painter.add(Shape::from(QuadraticBezierShape::from_points_stroke(
            [a_screen, ctrl_screen, b_screen],
            false,
            Color32::TRANSPARENT,
            edge_stroke,
        )));
        if edge.directed {
            // The curve's tangent at `b` points from the control point to `b`.
            draw_arrowhead(
                &painter,
                ctrl_screen,
                b_screen,
                nb.radius * zoom,
                zoom,
                arrow_color,
            );
        }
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
    let sel_ring = selection_color(dark);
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
        if state.selected.contains(&node_id) {
            // Selection ring sits just outside the node (and any lock ring).
            painter.circle_stroke(
                center,
                r + (2.5 * zoom).max(2.0),
                Stroke::new((2.0 * zoom).clamp(1.4, 4.0), sel_ring),
            );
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

/// Replace the selection with every node whose center lies inside the
/// rubber-band rectangle spanning `origin` and the current pointer (both in
/// screen space).
fn select_within(
    layout: &Layout,
    state: &mut CanvasState,
    canvas: Rect,
    origin: Pos2,
    response: &egui::Response,
) {
    let Some(current) = response.interact_pointer_pos() else {
        return;
    };
    let a = state.camera.to_world(canvas, origin);
    let b = state.camera.to_world(canvas, current);
    let min = a.min_components(b);
    let max = a.max_components(b);
    state.selected.clear();
    for id in layout.graph.node_ids().collect::<Vec<_>>() {
        let Some(node) = layout.graph.node(id) else {
            continue;
        };
        let p = node.pos;
        if p.x >= min.x && p.x <= max.x && p.y >= min.y && p.y <= max.y {
            state.selected.insert(id);
        }
    }
}

/// Padding, in world units, between the selection box and the nodes it hugs, so
/// the box sits clear of their discs and selection rings.
const SELECTION_BOX_PAD: f32 = 12.0;

/// World-space bounding box hugging the current multi-node selection, padded to
/// sit just outside the nodes. `None` for a selection of fewer than two nodes,
/// where a box would add nothing over each node's own ring, drag, and
/// double-click.
fn selection_bounds(layout: &Layout, selected: &HashSet<NodeId>) -> Option<(Vec2, Vec2)> {
    if selected.len() < 2 {
        return None;
    }
    let mut min = Vec2::new(f32::INFINITY, f32::INFINITY);
    let mut max = Vec2::new(f32::NEG_INFINITY, f32::NEG_INFINITY);
    let mut found = false;
    for &id in selected {
        if let Some(node) = layout.graph.node(id) {
            let r = Vec2::new(node.radius, node.radius);
            min = min.min_components(node.pos - r);
            max = max.max_components(node.pos + r);
            found = true;
        }
    }
    if !found {
        return None;
    }
    let pad = Vec2::new(SELECTION_BOX_PAD, SELECTION_BOX_PAD);
    Some((min - pad, max + pad))
}

/// Toggle the lock on an entire selection: release every node if they're all
/// already locked, otherwise lock them all.
fn toggle_lock_all(layout: &mut Layout, selected: &HashSet<NodeId>) {
    let all_locked = selected
        .iter()
        .all(|&id| layout.graph.node(id).is_some_and(|n| n.locked));
    for &id in selected {
        if let Some(node) = layout.graph.node_mut(id) {
            node.locked = !all_locked;
        }
    }
}

/// While a rubber-band drag is active, draw the selection rectangle.
fn paint_marquee(ui: &egui::Ui, response: &egui::Response, canvas: Rect, state: &CanvasState) {
    let Drag::Select { origin } = state.drag else {
        return;
    };
    let Some(current) = response.interact_pointer_pos() else {
        return;
    };
    let dark = ui.visuals().dark_mode;
    let accent = selection_color(dark);
    let fill = Color32::from_rgba_unmultiplied(accent.r(), accent.g(), accent.b(), 40);
    let painter = ui.painter_at(canvas);
    let rect = Rect::from_two_pos(origin, current);
    // Suffix Stroke's width literal: CI's newer rustc denies the f32 fallback
    // for a bare float in `Stroke::new`'s `impl Into<f32>` argument (matching
    // the `1.0_f32` already used elsewhere in this file).
    painter.rect_filled(rect, 2.0, fill);
    painter.rect_stroke(rect, 2.0, Stroke::new(1.5_f32, accent));
}

/// Draw the persistent box around a multi-node selection: a subtle handle the
/// user can drag (to move the group) or double-click (to lock the group). It
/// tracks the nodes, since the bounds are recomputed from their live positions
/// every frame. Suppressed while a fresh rubber-band is drawing its own
/// rectangle over the old selection.
fn paint_selection_box(ui: &egui::Ui, canvas: Rect, layout: &Layout, state: &CanvasState) {
    if matches!(state.drag, Drag::Select { .. }) {
        return;
    }
    let Some((min, max)) = selection_bounds(layout, &state.selected) else {
        return;
    };
    let dark = ui.visuals().dark_mode;
    let accent = selection_color(dark);
    let fill = Color32::from_rgba_unmultiplied(accent.r(), accent.g(), accent.b(), 22);
    let painter = ui.painter_at(canvas);
    let rect = Rect::from_two_pos(
        state.camera.to_screen(canvas, min),
        state.camera.to_screen(canvas, max),
    );
    painter.rect_filled(rect, 3.0, fill);
    painter.rect_stroke(rect, 3.0, Stroke::new(1.5_f32, accent.gamma_multiply(0.85)));
}

/// Accent used for selected nodes and the rubber-band rectangle.
fn selection_color(dark: bool) -> Color32 {
    if dark {
        Color32::from_rgb(96, 176, 255)
    } else {
        Color32::from_rgb(20, 110, 220)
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

/// Nesting depth of a container (0 = top level), for paint order and tint.
fn container_depth(layout: &Layout, id: ContainerId) -> u32 {
    let mut depth = 0;
    let mut cur = layout.graph.container(id).and_then(Container::parent);
    let mut guard = 0;
    while let Some(parent) = cur {
        depth += 1;
        cur = layout.graph.container(parent).and_then(Container::parent);
        guard += 1;
        if guard > 64 {
            break;
        }
    }
    depth
}

/// Draw a small filled triangle at the `b` end of a directed edge, pointing
/// along the curve's tangent (from the control point `ctrl` toward `tip`) and
/// tucked just outside `b`'s disc so it isn't hidden under the node.
fn draw_arrowhead(
    painter: &egui::Painter,
    ctrl: Pos2,
    tip: Pos2,
    node_radius_px: f32,
    zoom: f32,
    color: Color32,
) {
    let along = tip - ctrl;
    let len = along.length();
    if len < 1e-3 {
        return;
    }
    let dir = along / len;
    let size = (7.0 * zoom).clamp(3.5, 12.0);
    // Skip arrows on edges too short to seat one without overrunning the source.
    if len < node_radius_px + size + 2.0 {
        return;
    }
    let point = tip - dir * (node_radius_px + 1.0);
    let base = point - dir * size;
    let normal = egui::vec2(-dir.y, dir.x) * (size * 0.55);
    painter.add(Shape::convex_polygon(
        vec![point, base + normal, base - normal],
        color,
        Stroke::NONE,
    ));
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

#[cfg(test)]
mod tests {
    use super::{selection_bounds, toggle_lock_all, SELECTION_BOX_PAD};
    use layout_core::{Layout, Node, NodeId, Vec2};
    use std::collections::HashSet;

    fn selection(ids: &[NodeId]) -> HashSet<NodeId> {
        ids.iter().copied().collect()
    }

    /// The box is a multi-node affordance: fewer than two nodes get none.
    #[test]
    fn selection_bounds_needs_two_nodes() {
        let mut layout = Layout::new();
        let a = layout.graph.add_node(Node::new(Vec2::new(0.0, 0.0)));
        assert!(selection_bounds(&layout, &HashSet::new()).is_none());
        assert!(selection_bounds(&layout, &selection(&[a])).is_none());
    }

    /// With two nodes the box spans their discs, padded on every side.
    #[test]
    fn selection_bounds_hugs_nodes_with_padding() {
        let mut layout = Layout::new();
        // `Node::new` gives radius 8.
        let a = layout.graph.add_node(Node::new(Vec2::new(0.0, 0.0)));
        let b = layout.graph.add_node(Node::new(Vec2::new(100.0, 40.0)));
        let (min, max) =
            selection_bounds(&layout, &selection(&[a, b])).expect("two nodes => a box");
        let edge = 8.0 + SELECTION_BOX_PAD; // radius + padding
        assert_eq!(min, Vec2::new(-edge, -edge));
        assert_eq!(max, Vec2::new(100.0 + edge, 40.0 + edge));
    }

    /// Double-clicking the box toggles the whole group: any-unlocked locks them
    /// all; all-locked releases them all.
    #[test]
    fn toggle_lock_all_locks_then_unlocks() {
        let mut layout = Layout::new();
        let a = layout.graph.add_node(Node::new(Vec2::new(0.0, 0.0)));
        let b = layout.graph.add_node(Node::new(Vec2::new(10.0, 0.0)));
        let sel = selection(&[a, b]);

        // One already locked, one not => lock all.
        layout.graph.node_mut(b).unwrap().locked = true;
        toggle_lock_all(&mut layout, &sel);
        assert!(layout.graph.node(a).unwrap().locked);
        assert!(layout.graph.node(b).unwrap().locked);

        // All locked => release all.
        toggle_lock_all(&mut layout, &sel);
        assert!(!layout.graph.node(a).unwrap().locked);
        assert!(!layout.graph.node(b).unwrap().locked);
    }
}
