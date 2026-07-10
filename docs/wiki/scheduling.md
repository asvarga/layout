# Scheduling: budgeted stepping and fairness

The requirement: keep a high, *consistent* frame rate on graphs with
thousands of elements — and when a frame can't afford to update everything,
update a subset, but give every element similar attention over time.

## The round

A **round** is one sweep over the whole world: every node slot (forces +
integration + that node's label), then every edge slot (waypoint routing +
that edge's label). Alpha decays once per completed round, so simulation
"time" advances per round, not per frame.

## The cursor

`Layout::step(budget)` does not restart from element 0 each call. The engine
keeps a persistent cursor `(phase, index)` into the round and consumes budget
from wherever the cursor stands, wrapping into the next round if budget
remains. When the budget runs out mid-round, the cursor simply stays put
until the next frame.

Fairness therefore holds **by construction**, not by heuristic: every element
is updated *exactly once per round*, no matter how small the per-frame budget
is. A starved element is impossible; a tiny budget just means rounds span
more frames, so the layout converges in slow motion while FPS stays flat.
(The `small_budgets_reach_every_element` test pins this down.)

## Budget flavors

| Budget | Use |
| --- | --- |
| `Budget::Time(d)` | The GUI default: "spend at most 4 ms of this frame on physics". Checked between 256-element chunks. |
| `Budget::Elements(n)` | Deterministic / wasm-safe variant (no `Instant`). |
| `Budget::FullRound` | Exactly one sweep — offline convergence loops and tests. |

## Consistency while sliced

Forces need positions of *other* elements, some of which were already moved
earlier in the same round. Springs and clamps read live positions; the
Barnes–Hut quadtree and the label field are **snapshots rebuilt once per
round start**. Mid-round they are at most one round stale — well inside the
error Barnes–Hut already accepts (it's an approximation with `theta`), and in
exchange tree builds cost O(n·log n) once per round instead of once per
frame-slice.

## Sleep

When alpha anneals below `alpha_min`, `step()` returns immediately with
`settled = true` and the GUI stops requesting repaints. An idle layout costs
zero CPU; any interaction (`reheat`, `set_interacting`, dragging) wakes it.

## Measured

Release build, M-series laptop (`cargo test -p layout-core --release --
--ignored --nocapture`):

- 5000 nodes + 7498 edges ≈ **9.4 ms per full round** — a 4 ms budget spreads
  a round over ~2.4 frames and the app stays at display refresh rate.
- A 4 ms `Budget::Time` slice returns in ~4.3 ms (one chunk of overshoot, by
  design).
