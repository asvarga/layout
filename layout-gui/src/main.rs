//! The desktop frontend for the layout engine: an egui/eframe window with a
//! live, physics-based graph layout on a pan/zoom canvas and a control panel
//! for the physics.
//!
//! The frame loop is the whole story: each frame we give
//! [`layout_core::Layout::step`] a slice of the frame budget, then draw
//! whatever the world looks like now. The engine's budgeted scheduler keeps
//! frame time flat on big graphs (elements take turns; everyone is updated
//! once per round), and when the simulation settles we simply stop requesting
//! repaints — an idle layout costs nothing.

mod camera;
mod demo;
mod view;

use std::collections::{HashMap, HashSet};
use std::time::{Duration, Instant};

use eframe::egui;
use layout_core::{Budget, Direction, Graph, Layout, NodeId, Vec2};
use serde::{Deserialize, Serialize};

use camera::Camera;
use view::{CanvasState, Drag};

fn main() -> eframe::Result<()> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size([1280.0, 840.0]),
        ..Default::default()
    };
    eframe::run_native("layout", options, Box::new(|cc| Ok(Box::new(App::new(cc)))))
}

struct App {
    layout: Layout,
    /// Node → demo cluster, for coloring.
    clusters: HashMap<NodeId, usize>,
    canvas: CanvasState,
    /// Per-frame simulation budget in milliseconds.
    budget_ms: f32,
    /// Ignore the budget and run one full round every frame.
    full_round: bool,
    demo_size: usize,
    seed: u64,
    /// Which structural features a regenerated demo imposes (containers,
    /// directed edges).
    demo_options: demo::DemoOptions,
    /// Demo graph is (re)built on the next frame (needs font metrics).
    rebuild: bool,
    /// Fit the camera to the graph on the next frame (needs canvas size).
    fit_view: bool,
    /// Tallest label rect in the graph (world units); 0 when unlabeled.
    /// Decides, with the zoom, whether label physics is worth running.
    max_label_height: f32,
    frames: FrameClock,
    last_stats: layout_core::StepStats,
}

/// The slice of app state persisted across runs: the view knobs plus the
/// laid-out graph itself, so node positions and locks survive a restart
/// instead of being regenerated and re-annealed from the seed.
#[derive(Clone, Serialize, Deserialize)]
struct Persisted {
    camera: Camera,
    budget_ms: f32,
    demo_size: usize,
    seed: u64,
    /// Demo regeneration toggles. Defaults to both-on (via `serde(default)` on
    /// `DemoOptions`) for saves written before they existed, matching the
    /// pre-toggle demo.
    #[serde(default)]
    demo_options: demo::DemoOptions,
    /// The graph as it was left — positions, locks, labels, waypoints. Empty
    /// (via `serde(default)`) for saves written before this field existed, in
    /// which case we fall back to regenerating the demo.
    #[serde(default)]
    graph: Graph,
    /// Node → cluster coloring, kept in step with `graph`.
    #[serde(default)]
    clusters: Vec<(NodeId, usize)>,
}

impl Default for App {
    fn default() -> Self {
        Self {
            layout: Layout::new(),
            clusters: HashMap::new(),
            canvas: CanvasState {
                camera: Camera::default(),
                drag: Drag::None,
                hovered: None,
                selected: HashSet::new(),
            },
            budget_ms: 4.0,
            full_round: false,
            demo_size: 800,
            seed: 42,
            demo_options: demo::DemoOptions::default(),
            rebuild: true,
            fit_view: true,
            max_label_height: 0.0,
            frames: FrameClock::default(),
            last_stats: layout_core::StepStats::default(),
        }
    }
}

impl App {
    fn new(cc: &eframe::CreationContext<'_>) -> Self {
        let mut app = Self::default();
        if let Some(saved) = cc
            .storage
            .and_then(|s| eframe::get_value::<Persisted>(s, eframe::APP_KEY))
        {
            app.restore(saved);
        }
        app
    }

    fn persisted(&self) -> Persisted {
        Persisted {
            camera: self.canvas.camera,
            budget_ms: self.budget_ms,
            demo_size: self.demo_size,
            seed: self.seed,
            demo_options: self.demo_options,
            graph: self.layout.graph.clone(),
            clusters: self.clusters.iter().map(|(&id, &c)| (id, c)).collect(),
        }
    }

    fn restore(&mut self, saved: Persisted) {
        self.canvas.camera = saved.camera;
        self.budget_ms = saved.budget_ms;
        self.demo_size = saved.demo_size;
        self.seed = saved.seed;
        self.demo_options = saved.demo_options;
        self.fit_view = false; // Keep the saved camera.
        if saved.graph.node_count() > 0 {
            // Resume the saved layout as-is: adopt the graph, restore its
            // coloring, and start settled so the engine doesn't re-anneal and
            // scatter the restored positions. Any interaction wakes it up.
            self.layout.graph = saved.graph;
            self.clusters = saved.clusters.into_iter().collect();
            self.layout.cool();
            self.rebuild = false;
            // No demo rebuild will run, so measure the adopted graph's
            // labels here (the label-physics gate needs it).
            self.remeasure_labels();
        }
    }

    /// Recompute the tallest label rect in the graph, the quantity the
    /// per-frame label-physics gate compares against the zoom. Call after
    /// swapping in a new graph.
    fn remeasure_labels(&mut self) {
        let graph = &self.layout.graph;
        self.max_label_height = graph
            .node_ids()
            .filter_map(|id| Some(graph.node(id)?.label.as_ref()?.size.y))
            .chain(
                graph
                    .edge_ids()
                    .filter_map(|id| Some(graph.edge(id)?.label.as_ref()?.size.y)),
            )
            .fold(0.0, f32::max);
    }

    /// Throw away the graph and generate a fresh demo at the current size.
    fn rebuild_demo(&mut self, ctx: &egui::Context) {
        let params = self.layout.params.clone();
        self.layout = Layout::with_params(params);
        let measure = |text: &str| {
            let galley = ctx.fonts(|f| {
                f.layout_no_wrap(
                    text.to_owned(),
                    egui::FontId::proportional(11.0),
                    egui::Color32::WHITE,
                )
            });
            // Padding so the background pill hugs the text with breathing room.
            Vec2::new(galley.size().x + 8.0, galley.size().y + 4.0)
        };
        let demo = demo::generate(
            &mut self.layout,
            self.demo_size,
            self.seed,
            self.demo_options,
            measure,
        );
        self.clusters = demo.clusters.into_iter().collect();
        self.remeasure_labels();
        // The old selection referred to nodes that no longer exist.
        self.canvas.selected.clear();
    }

    /// Restore the tunable options — physics params, frame budget, and demo
    /// structure toggles — to their initial defaults, then queue a demo rebuild
    /// so the graph reflects them. The demo size and seed are kept as-is.
    fn reset_options(&mut self) {
        let defaults = App::default();
        self.layout.params = layout_core::LayoutParams::default();
        self.budget_ms = defaults.budget_ms;
        self.full_round = defaults.full_round;
        self.demo_options = defaults.demo_options;
        self.rebuild = true;
        self.fit_view = true;
    }

    // A linear run of UI sections; splitting it would only add indirection.
    #[allow(clippy::too_many_lines)]
    fn side_panel(&mut self, ui: &mut egui::Ui) {
        ui.heading("layout");
        ui.label("Physics-based live graph layout.");
        ui.separator();

        ui.label(egui::RichText::new("Demo graph").strong());
        ui.horizontal(|ui| {
            for &n in &[200usize, 800, 2000, 5000] {
                if ui
                    .selectable_label(self.demo_size == n, format!("{n}"))
                    .clicked()
                {
                    self.demo_size = n;
                    self.rebuild = true;
                    self.fit_view = true;
                }
            }
        });
        // Structure toggles, applied on the next regenerate. Flipping one
        // rebuilds in place (same seed) so the change is immediately visible.
        ui.horizontal(|ui| {
            let mut toggled = ui
                .checkbox(&mut self.demo_options.containers, "containers")
                .on_hover_text("Group clusters into nested containers.")
                .changed();
            toggled |= ui
                .checkbox(&mut self.demo_options.directed, "directed")
                .on_hover_text("Make intra-cluster links directed (for flow).")
                .changed();
            if toggled {
                self.rebuild = true;
                self.fit_view = true;
            }
        });
        if ui.button("🎲 Regenerate (new seed)").clicked() {
            self.seed = self
                .seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1);
            self.rebuild = true;
            self.fit_view = true;
        }
        ui.separator();

        ui.label(egui::RichText::new("Frame budget").strong());
        ui.add(
            egui::Slider::new(&mut self.budget_ms, 0.5..=16.0)
                .suffix(" ms")
                .text("per frame"),
        )
        .on_hover_text(
            "Simulation time per frame. If one full pass over the graph doesn't \
             fit, the engine updates a rotating subset — every element still \
             gets updated once per round, so nothing is starved.",
        );
        ui.checkbox(&mut self.full_round, "Full round every frame")
            .on_hover_text("Ignore the budget; best quality, may drop FPS on huge graphs.");
        ui.separator();

        ui.label(egui::RichText::new("Forces").strong());
        let p = &mut self.layout.params;
        let mut changed = false;
        changed |= ui
            .add(egui::Slider::new(&mut p.repulsion, 1.0..=300.0).text("repulsion"))
            .changed();
        changed |= ui
            .add(egui::Slider::new(&mut p.ideal_edge_length, 20.0..=200.0).text("edge length"))
            .changed();
        changed |= ui
            .add(egui::Slider::new(&mut p.spring_stiffness, 0.01..=0.6).text("spring"))
            .changed();
        changed |= ui
            .add(egui::Slider::new(&mut p.gravity, 0.0..=3.0).text("gravity"))
            .changed();
        changed |= ui
            .add(egui::Slider::new(&mut p.theta, 0.3..=1.5).text("accuracy↔speed (θ)"))
            .changed();
        if changed {
            self.layout.reheat();
        }
        ui.horizontal(|ui| {
            if ui.button("🔥 Reheat").clicked() {
                self.layout.reheat();
            }
            if ui.button("🔓 Unlock all").clicked() {
                let ids: Vec<NodeId> = self.layout.graph.node_ids().collect();
                for id in ids {
                    if let Some(node) = self.layout.graph.node_mut(id) {
                        node.locked = false;
                    }
                }
                self.layout.reheat();
            }
            if ui.button("🎯 Fit view").clicked() {
                self.fit_view = true;
            }
        });
        ui.separator();

        ui.label(egui::RichText::new("Clusters & flow").strong());
        let p = &mut self.layout.params;
        let mut changed = false;
        ui.horizontal(|ui| {
            ui.label("flow")
                .on_hover_text("Bias directed edges so each points this way (N/S/E/W).");
            changed |= ui.selectable_value(&mut p.flow, None, "off").clicked();
            for dir in Direction::all() {
                let short = match dir {
                    Direction::North => "N",
                    Direction::South => "S",
                    Direction::East => "E",
                    Direction::West => "W",
                };
                changed |= ui.selectable_value(&mut p.flow, Some(dir), short).clicked();
            }
        });
        changed |= ui
            .add(egui::Slider::new(&mut p.flow_strength, 0.0..=1.0).text("flow strength"))
            .changed();
        changed |= ui
            .add(egui::Slider::new(&mut p.cluster_cohesion, 0.0..=0.3).text("cohesion"))
            .changed();
        changed |= ui
            .add(egui::Slider::new(&mut p.cluster_separation, 0.0..=2.0).text("separation"))
            .changed();
        if changed {
            self.layout.reheat();
        }
        if ui
            .button("↺ Reset to defaults")
            .on_hover_text(
                "Restore the physics, budget, and demo toggles to their initial \
                 defaults and regenerate the demo (keeping the current size and seed).",
            )
            .clicked()
        {
            self.reset_options();
        }
        ui.separator();

        ui.label(egui::RichText::new("Status").strong());
        egui::Grid::new("status").num_columns(2).show(ui, |ui| {
            ui.label("nodes / edges");
            ui.label(format!(
                "{} / {}",
                self.layout.graph.node_count(),
                self.layout.graph.edge_count()
            ));
            ui.end_row();
            ui.label("containers");
            ui.label(format!("{}", self.layout.graph.container_count()));
            ui.end_row();
            ui.label("fps");
            ui.label(format!("{:.0}", self.frames.fps()));
            ui.end_row();
            ui.label("alpha");
            ui.label(if self.last_stats.settled {
                "settled 💤".to_owned()
            } else {
                format!("{:.3}", self.last_stats.alpha)
            });
            ui.end_row();
            ui.label("updated / frame");
            ui.label(format!("{}", self.last_stats.updated));
            ui.end_row();
            ui.label("rounds");
            ui.label(format!("{}", self.last_stats.rounds));
            ui.end_row();
            ui.label("selected");
            ui.label(format!("{}", self.canvas.selected.len()));
            ui.end_row();
        });
        ui.separator();

        ui.label(egui::RichText::new("How to drive it").strong());
        ui.label("• drag a node to move it");
        ui.label("• click a node to select; shift-click to add / remove");
        ui.label("• shift-drag the background to box-select");
        ui.label("• drag a selected node to move the whole selection");
        ui.label("• drag the selection box to move the whole group");
        ui.label("• double-click a node to lock / unlock it");
        ui.label("• double-click the selection box to lock / unlock the group");
        ui.label("• drag the background to pan");
        ui.label("• scroll or pinch to zoom");
    }
}

impl eframe::App for App {
    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        eframe::set_value(storage, eframe::APP_KEY, &self.persisted());
    }

    /// Autosave frequently: `bin/main`'s hot-reload restart SIGTERMs the window
    /// without a clean shutdown, so a long interval would drop recent edits.
    fn auto_save_interval(&self) -> Duration {
        Duration::from_secs(5)
    }

    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.frames.tick();

        if self.rebuild {
            self.rebuild = false;
            self.rebuild_demo(ctx);
        }

        // Label physics is pure cost while labels are too small to draw;
        // gate it on legibility at the current zoom (the renderer's own bar).
        // Re-enabling wakes the simulation gently so labels that froze
        // mid-overlap slide apart.
        let labels_legible = self.max_label_height * self.canvas.camera.zoom >= view::MIN_LABEL_PX;
        if labels_legible && !self.layout.params.simulate_labels {
            self.layout.wake(0.1);
        }
        self.layout.params.simulate_labels = labels_legible;

        // Advance the physics within this frame's budget, then draw the world
        // as it is now.
        let budget = if self.full_round {
            Budget::FullRound
        } else {
            Budget::Time(Duration::from_secs_f32(self.budget_ms / 1000.0))
        };
        self.last_stats = self.layout.step(budget);

        egui::SidePanel::left("controls")
            .resizable(false)
            .exact_width(240.0)
            .show(ctx, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| self.side_panel(ui));
            });

        egui::CentralPanel::default()
            .frame(egui::Frame::none().fill(ctx.style().visuals.extreme_bg_color))
            .show(ctx, |ui| {
                if self.fit_view {
                    if let Some((min, max)) = self.layout.bounding_box() {
                        self.canvas.camera.fit(ui.max_rect(), min, max);
                    }
                    self.fit_view = false;
                }
                view::show(ui, &mut self.layout, &mut self.canvas, &self.clusters);
            });

        // Keep animating while the simulation is warm; go idle when settled
        // (input events wake us up again for free).
        if !self.last_stats.settled {
            ctx.request_repaint();
        }
    }
}

/// Rolling FPS over the last second of frames.
#[derive(Default)]
struct FrameClock {
    times: Vec<Instant>,
}

impl FrameClock {
    fn tick(&mut self) {
        let now = Instant::now();
        self.times.push(now);
        self.times
            .retain(|t| now.duration_since(*t) < Duration::from_secs(1));
    }

    fn fps(&self) -> f32 {
        self.times.len() as f32
    }
}

#[cfg(test)]
mod tests {
    use super::{App, Camera, Persisted};
    use layout_core::{Container, Node, Vec2};

    /// The persisted graph survives a round-trip through RON (eframe's storage
    /// format): positions, locks, cluster coloring, containers, and edge
    /// direction all come back, and the restored layout resumes settled rather
    /// than re-annealing.
    #[test]
    fn persisted_graph_round_trips_through_ron() {
        let mut app = App::default();
        // A tiny hand-built graph, so the test needs no font metrics.
        let group = app.layout.graph.add_container(Container::new());
        let a = app
            .layout
            .graph
            .add_node(Node::new(Vec2::new(3.0, -4.0)).with_container(group));
        let b = app.layout.graph.add_node(Node::new(Vec2::new(5.0, 6.0)));
        app.layout.graph.node_mut(b).unwrap().locked = true;
        app.layout.graph.add_directed_edge(a, b);
        app.clusters.insert(a, 0);
        app.clusters.insert(b, 2);

        let ron = ron::to_string(&app.persisted()).expect("serialize");
        let restored: Persisted = ron::from_str(&ron).expect("deserialize");

        let mut fresh = App::default();
        fresh.restore(restored);

        assert_eq!(fresh.layout.graph.node_count(), 2);
        assert_eq!(fresh.layout.graph.edge_count(), 1);
        assert_eq!(fresh.layout.graph.container_count(), 1);
        assert_eq!(
            fresh.layout.graph.node(a).unwrap().pos,
            Vec2::new(3.0, -4.0)
        );
        assert_eq!(fresh.layout.graph.node(a).unwrap().parent, Some(group));
        assert!(fresh.layout.graph.node(b).unwrap().locked);
        let edge = fresh.layout.graph.edge_ids().next().unwrap();
        assert!(fresh.layout.graph.edge(edge).unwrap().directed);
        assert_eq!(fresh.clusters.get(&a), Some(&0));
        assert_eq!(fresh.clusters.get(&b), Some(&2));
        // Restored positions are kept: the engine resumes asleep, not hot.
        assert!(fresh.layout.is_settled());
        // We adopted the graph instead of queuing a demo rebuild over it.
        assert!(!fresh.rebuild);
    }

    /// A save written before graphs were persisted (no `graph`/`clusters`
    /// fields) still loads, thanks to `serde(default)`, and falls back to
    /// regenerating the demo.
    #[test]
    fn legacy_save_without_graph_falls_back_to_demo() {
        #[derive(serde::Serialize)]
        struct Legacy {
            camera: Camera,
            budget_ms: f32,
            demo_size: usize,
            seed: u64,
        }
        let legacy = ron::to_string(&Legacy {
            camera: Camera::default(),
            budget_ms: 8.0,
            demo_size: 200,
            seed: 7,
        })
        .unwrap();

        let restored: Persisted = ron::from_str(&legacy).expect("legacy save still loads");
        let mut app = App::default();
        app.restore(restored);

        assert_eq!(app.seed, 7);
        assert_eq!(app.demo_size, 200);
        // No saved graph => keep the default demo rebuild.
        assert!(app.rebuild);
    }

    /// Smoke-test the demo-generation path (the part of the GUI that runs
    /// without a window): it builds clustered containers, mixes directed and
    /// undirected edges, and settles without panicking under a chosen flow.
    #[test]
    fn demo_builds_nested_clusters_and_mixed_edges() {
        use layout_core::{Budget, Direction, Layout};
        let mut layout = Layout::new();
        // A stub `measure` — no font metrics needed off the main event loop.
        let demo = crate::demo::generate(
            &mut layout,
            800,
            7,
            crate::demo::DemoOptions::default(),
            |t| Vec2::new(t.len() as f32 * 6.0, 12.0),
        );

        assert_eq!(demo.clusters.len(), layout.graph.node_count());
        assert!(
            layout.graph.container_count() > 0,
            "clusters became containers"
        );
        // Every node lands in a container.
        assert!(layout
            .graph
            .node_ids()
            .all(|id| layout.graph.node(id).unwrap().parent.is_some()));
        // Nesting is present at this size (cluster containers under supers).
        assert!(layout.graph.container_ids().any(|id| layout
            .graph
            .container(id)
            .unwrap()
            .parent()
            .is_some()));
        // The edge set mixes directed and undirected.
        let directed = layout
            .graph
            .edge_ids()
            .filter(|&e| layout.graph.edge(e).unwrap().directed)
            .count();
        let undirected = layout.graph.edge_count() - directed;
        assert!(directed > 0 && undirected > 0, "demo should mix edge kinds");

        // Settle a while under a flow direction, then verify boxes have real
        // geometry — the GUI paints these each frame.
        layout.params.flow = Some(Direction::South);
        for _ in 0..40 {
            layout.step(Budget::FullRound);
        }
        layout.graph.recompute_container_bounds();
        assert!(layout.graph.container_ids().any(|id| layout
            .graph
            .container(id)
            .unwrap()
            .has_content()));
    }

    /// With both structure toggles off, the demo builds a flat, undirected
    /// graph: no containers, no directed edges, every node uncontained — and it
    /// still settles without panicking (the uncontained path once indexed an
    /// empty container list).
    #[test]
    fn demo_toggles_off_gives_flat_undirected_graph() {
        use crate::demo::DemoOptions;
        use layout_core::{Budget, Layout};
        let mut layout = Layout::new();
        let options = DemoOptions {
            containers: false,
            directed: false,
        };
        let demo = crate::demo::generate(&mut layout, 800, 7, options, |t| {
            Vec2::new(t.len() as f32 * 6.0, 12.0)
        });

        assert_eq!(demo.clusters.len(), layout.graph.node_count());
        assert!(layout.graph.node_count() > 0, "still builds nodes");
        assert_eq!(layout.graph.container_count(), 0, "no containers");
        assert!(
            layout
                .graph
                .node_ids()
                .all(|id| layout.graph.node(id).unwrap().parent.is_none()),
            "no node is contained"
        );
        assert!(
            layout
                .graph
                .edge_ids()
                .all(|e| !layout.graph.edge(e).unwrap().directed),
            "no edge is directed"
        );

        // Settling doesn't panic without containers to snapshot.
        for _ in 0..40 {
            layout.step(Budget::FullRound);
        }
    }
}
