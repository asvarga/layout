# Documentation

The project wiki. Every page is plain Markdown under `docs/wiki/`; add a new
page as a `.md` file in this folder and link it here.

## Layout

```
layout-core/   # The engine: physics, scheduling, graph model (dep-free)
layout-gui/    # egui/eframe desktop frontend, built on layout-core
docs/wiki/     # This wiki
bin/           # Repo scripts on PATH (e.g. `main`)
nix/           # Nix dev shell, loaded by direnv (.envrc)
```

## Start here

- **[Architecture](architecture.md)** — crates, the core/frontend boundary,
  module map, the wasm plan.
- **[Physics](physics.md)** — the force model, Barnes–Hut, alpha cooling, and
  the research it's based on.
- **[Scheduling](scheduling.md)** — budgeted stepping: fixed FPS on huge
  graphs with per-round fairness.
- **[Edges & labels](edges-and-labels.md)** — how edges and labels avoid
  obscuring (and being obscured by) content.
- **[Clusters & flow](clusters-and-flow.md)** — nested containers that group
  nodes, and directed edges that flow in a chosen compass direction.
