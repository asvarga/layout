# layout

A physics-based, live layout tool. Graphs first — nodes, curved edges, labels —
with room to grow into more general geometry.

Everything on screen is simulated, all the time: nodes repel and springs pull,
edges bend around obstacles, labels shoulder each other out of the way. The
simulation anneals to stillness and *sleeps* (zero cost when idle), and any
interaction — dragging a node, editing the graph, turning a knob — wakes it up
and the layout flows to its new equilibrium instead of jumping.

## Highlights

- **Scales to thousands of elements.** Repulsion uses a Barnes–Hut quadtree
  (O(n·log n)); a 5000-node / 7500-edge graph steps a full physics round in
  ~9 ms on a laptop.
- **Fixed frame rate by construction.** Each frame gets a time budget (default
  4 ms). If a full pass doesn't fit, the engine advances a persistent cursor
  through the element list and resumes next frame — every element is updated
  exactly once per round, so nothing is ever starved, and FPS stays flat while
  convergence slows gracefully.
- **Edges avoid content.** Each edge is a quadratic Bézier through a simulated
  waypoint that springs toward the straight midpoint but is repelled by
  non-endpoint nodes: unobstructed edges are straight, obstructed ones bend.
  Parallel edges fan into lanes.
- **Labels avoid content.** Labels are simulated rectangles tethered to their
  owner, pushed off nodes, other labels, and edge midpoints.
- **Lock anything.** Double-click a node to pin it; the physics flows around
  it. Drag to move; the rest of the graph follows live.
- **Core is frontend-free.** `layout-core` has zero dependencies and no
  rendering assumptions — the egui app is one consumer; a wasm/canvas frontend
  is the planned next one.

## Run it

```sh
main                      # hot-reloading dev loop (with the nix shell + direnv)
bin/main                  # same, from any cwd
RELEASE=1 main            # optimized build — use this for the 5000-node demo
cargo run -p layout-gui   # plain cargo, one-shot
```

In the window: pick a demo size (200–5000 nodes), then **drag** nodes,
**double-click** to lock/unlock, **drag the background** to pan,
**scroll/pinch** to zoom. The side panel exposes the frame budget and the
force parameters live.

## Develop

```sh
cargo test --workspace                  # build + test everything (what CI runs)
cargo fmt --all -- --check              # formatting (CI-enforced)
cargo clippy --workspace --all-targets  # lints (pedantic; warnings are errors in CI)
cargo test -p layout-core --release -- --ignored --nocapture   # perf smoke test
```

## Documentation

The wiki lives in [`docs/wiki/`](docs/wiki/index.md):

- [Architecture](docs/wiki/architecture.md) — crates, data flow, the wasm plan
- [Physics](docs/wiki/physics.md) — the force model and the research behind it
- [Scheduling](docs/wiki/scheduling.md) — budgeted stepping and fairness
- [Edges & labels](docs/wiki/edges-and-labels.md) — occlusion avoidance

`layout-core`'s API docs (`cargo doc -p layout-core --open`) cover the same
ground from the code's point of view.
