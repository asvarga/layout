# Architecture

## Crates

| Crate         | Role                                                              |
| ------------- | ----------------------------------------------------------------- |
| `layout-core` | The engine. Zero dependencies, no rendering assumptions.          |
| `layout-gui`  | egui/eframe desktop frontend: canvas, camera, controls, demo gen. |

The dependency edge points one way (`gui → core`) and must stay that way: the
core is the product; the GUI is one consumer of it.

## The boundary

`layout-core` simulates geometry in **world units** and knows nothing about
pixels, fonts, colors, or windows. The contract with a frontend:

- **Positions out**: the frontend reads node positions, edge waypoints
  (→ Bézier control points via `Graph::edge_control_point`), and label offsets
  every frame and draws them however it likes.
- **Sizes in**: the engine can't measure text, so the frontend measures each
  label and writes its rectangle into `Label::size` (world units). From then
  on the engine keeps that rectangle from being obscured.
- **Interaction in**: the frontend writes node positions during drags, toggles
  `Node::locked`, mutates the graph, and calls `reheat()` /
  `set_interacting()` so the simulation warms back up.
- **Stepping**: once per frame the frontend calls `Layout::step(budget)` with
  whatever slice of the frame it can spare. See [Scheduling](scheduling.md).

## Data model (`layout_core::graph`)

Nodes and edges live in **generational arenas**: `NodeId`/`EdgeId` are
`(index, generation)` pairs, so ids held by a frontend survive removals of
other elements and can never alias a recycled slot. Adjacency lists and
degree counts are maintained by the graph on edge add/remove; parallel edges
(same endpoints) are automatically numbered into lanes so the engine can fan
them apart.

## Module map

```
layout-core/src/
  math.rs      # Vec2 — deliberately homegrown to keep the crate dep-free
  graph.rs     # arenas, Node/Edge/Label, adjacency, parallel-edge lanes
  quadtree.rs  # Barnes–Hut quadtree + circle range queries
  layout.rs    # forces, integrator, alpha cooling, budgeted scheduler
layout-gui/src/
  main.rs      # eframe app, frame loop, side panel, persistence
  camera.rs    # world <-> screen, pan/zoom-at-pointer, fit-to-view
  view.rs      # canvas painting + direct manipulation
  demo.rs      # clustered demo-graph generator
```

## The frame loop (GUI)

1. `FrameClock::tick` — FPS accounting.
2. `Layout::step(Budget::Time(budget_ms))` — physics, capped so drawing and
   UI keep their share of the frame.
3. Paint: viewport-culled edges (Béziers), nodes, labels (only at legible
   zoom).
4. If the simulation isn't settled, `request_repaint()` — when it settles,
   repaints stop and the app goes fully idle until input arrives.

## wasm / web plan

The core is already wasm-clean except for one deliberate edge:
`Budget::Time` uses `std::time::Instant`, which panics on
`wasm32-unknown-unknown`. Web embedders should use `Budget::Elements(n)`
(calibrate n from the previous frame's measured time) or we add a
`now: fn() -> f64` hook later. The rendering side would be a small
`layout-web` crate (canvas/WebGL or egui-on-wasm); nothing in the core needs
to change.
