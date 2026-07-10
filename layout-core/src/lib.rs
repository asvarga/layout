//! # layout-core
//!
//! A physics-based, live layout engine. Frontend-free: it knows nothing about
//! pixels, windows, or any GUI toolkit — it simulates geometry in world units
//! and any renderer (egui today, wasm/canvas tomorrow) draws the result.
//!
//! ## What it does
//!
//! - **Force-directed graph layout** in the `ForceAtlas2` / d3-force lineage:
//!   degree-weighted Barnes–Hut repulsion (O(n·log n), scales to thousands of
//!   nodes), springs along edges, centering gravity, disc overlap resolution,
//!   and alpha-annealed integration that settles to stillness and sleeps.
//! - **Budgeted stepping**: give [`Layout::step`] a per-frame time or element
//!   budget and it advances a persistent cursor through the element list —
//!   frame rate stays constant on huge graphs while every element still gets
//!   updated exactly once per round (no element is ever starved).
//! - **Curved edge routing**: every edge carries a simulated waypoint that
//!   springs to the midpoint but is repelled by non-endpoint nodes, so edges
//!   bend around obstacles instead of passing under them. Parallel edges fan
//!   out into lanes.
//! - **Label placement**: labels are rectangles tethered to their owner and
//!   repelled by nodes, other labels, and edge midpoints — they slide out of
//!   each other's way, live. It's the dominant cost on fully labeled large
//!   graphs, so [`LayoutParams::simulate_labels`] switches it off wholesale
//!   (do this whenever labels are too small to read at the current zoom).
//! - **Nested containers**: group nodes (and other containers) into
//!   [`Container`]s whose boxes are derived from their members; cohesion keeps
//!   members clustered and sibling boxes push apart.
//! - **Directed edges & flow**: mark an [`Edge`] `directed` and set a global
//!   [`LayoutParams::flow`] direction (N/S/E/W) to bias each directed edge's
//!   target downstream; directed and undirected edges mix freely.
//! - **Optional parallelism**: the `parallel` cargo feature fans the force
//!   passes out across threads with rayon; the default build has zero
//!   dependencies.
//! - **Locking**: set [`Node::locked`] and the engine will never move that
//!   node (it still repels its neighbors, and its label stays live).
//!
//! ## Quick start
//!
//! ```
//! use layout_core::{Budget, Layout, Node, Vec2};
//!
//! let mut layout = Layout::new();
//! let a = layout.graph.add_node(Node::new(Vec2::new(0.0, 0.0)));
//! let b = layout.graph.add_node(Node::new(Vec2::new(1.0, 0.0)));
//! layout.graph.add_edge(a, b);
//!
//! // Per frame: spend at most 4 ms, then draw wherever things are now.
//! let stats = layout.step(Budget::Time(std::time::Duration::from_millis(4)));
//! assert!(stats.updated > 0);
//! let spread = layout.graph.node(a).unwrap().pos.distance(layout.graph.node(b).unwrap().pos);
//! assert!(spread > 1.0, "the pair spreads toward the ideal edge length");
//! ```
//!
//! See `docs/wiki/` in the repository for the design rationale and the
//! research the algorithms are based on.
//!
//! ## Persistence (optional `serde` feature)
//!
//! The core is dependency-free by default. Enable the `serde` feature and the
//! whole graph model — [`Vec2`], [`Node`], [`Edge`], [`Label`], [`Container`],
//! [`Graph`], and [`LayoutParams`] — derives `Serialize`/`Deserialize`, so a
//! laid-out graph (containers, edge directions, and all) can be saved and
//! reloaded; graphs saved before these fields existed still load, via
//! `#[serde(default)]`:
//!
//! ```toml
//! layout-core = { version = "0.1", features = ["serde"] }
//! ```
//!
//! A round-trip preserves the generational arena, so `NodeId`/`EdgeId` handles
//! held across a save/load still resolve. After loading a graph into a fresh
//! [`Layout`] (via the public [`Layout::graph`] field), call
//! [`Layout::cool`] so the engine resumes from the restored positions instead
//! of re-annealing from scratch.

pub mod graph;
pub mod layout;
pub mod math;
pub mod quadtree;

pub use graph::{Container, ContainerId, Direction, Edge, EdgeId, Graph, Label, Node, NodeId};
pub use layout::{Budget, Layout, LayoutParams, StepStats};
pub use math::Vec2;
