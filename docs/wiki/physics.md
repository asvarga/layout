# Physics

The engine is a force-directed layout in the lineage of Fruchterman–Reingold,
ForceAtlas2, and d3-force, chosen after surveying how the mature tools do it.
This page describes the model and cites the sources; `layout-core/src/layout.rs`
implements it.

## Forces on nodes

| Force | Form | Why |
| --- | --- | --- |
| Repulsion | `k_r · m_a · m_b / d` between all pairs | ForceAtlas2's degree-weighted linear repulsion: hubs (`mass = 1 + degree`) claim more space, which stabilizes dense centers. Approximated with Barnes–Hut (below). |
| Springs | `k_s · (d − L)` along each edge | Classic Fruchterman–Reingold-style attraction toward an ideal length `L`; more intuitive to tune than FA2's raw linear attraction. |
| Gravity | a spring toward the center, `k_g · (center − p) / L` (linear in distance) | Gives the layout a compact, stable equilibrium and keeps disconnected components from drifting off. A *constant-magnitude* pull (the FA2 choice) balances the `1/d` repulsion only at a radius that grows with node count, so the graph balloons and re-annealing a settled layout keeps spreading it apart (issue #7); a spring holds node density roughly constant (radius ~ √n) and returns a re-heated layout to the same size. Its pull still fades to nothing at the center, so nodes there don't jitter. |
| Overlap separation | linear in overlap depth, short range only | Keeps node discs (plus padding) from intersecting. Exact, because Barnes–Hut always opens nearby cells fully. |
| Cluster cohesion | pull toward each ancestor container's center, decaying up the chain | Keeps a [container](clusters-and-flow.md)'s members grouped and sub-clusters inside their parent. A no-op for unparented nodes. |
| Directed-edge flow | axial spring toward one `ideal_edge_length` `dir`-ward of the source | Biases [directed edges](clusters-and-flow.md) to flow N/S/E/W (like Graphviz `rankdir`), constraining only the flow axis so the graph still spreads sideways. |

(Sibling containers also push apart once per round — see
[Clusters & flow](clusters-and-flow.md).)

## Barnes–Hut approximation

All-pairs repulsion is O(n²) — the thing that kills naive implementations
beyond a few hundred nodes. The engine builds a quadtree over the nodes each
round and treats far-away cells as single point masses at their center of
mass (Barnes & Hut 1986). The `theta` parameter is the standard opening
criterion (`cell_width / distance < theta` ⇒ aggregate): 0 is exact O(n²),
0.9 (default) is the usual speed/quality sweet spot. This is the same
mechanism ForceAtlas2 and d3-force use to reach tens of thousands of nodes.

Coincident points (common when a frontend spawns nodes at one spot) are
handled twice over: the tree chains bodies that can't be separated by
subdivision, and the force pass substitutes a deterministic pseudo-random
direction when a distance underflows — so piles of stacked nodes explode
apart instead of producing NaNs.

## Integration and cooling

Semi-implicit Euler with velocity damping, following d3-force's design:

```
v ← (v + F·α / m) · damping     (clamped to max_speed)
x ← x + v
```

`α` (alpha) is a global annealing temperature. It starts at 1, decays a
fixed fraction per round toward a target of 0, and once it falls below
`alpha_min` the simulation reports itself *settled* and `step()` becomes a
no-op — the frontend can stop repainting entirely. Interaction changes the
temperature, exactly like d3-force's `alphaTarget` idiom:

- `reheat()` — back to α = 1 (structural changes, parameter changes).
- `set_interacting(true)` — hold α at a 0.3 simmer while dragging, so the
  graph flows around the pointer; `set_interacting(false)` lets it cool.

Locked nodes (`Node::locked`) are skipped by the integrator but stay in the
quadtree, so they repel neighbors and the layout arranges itself *around*
them. Their labels keep simulating — occlusion avoidance never sleeps while
the layout is awake.

## Default tuning

Defaults in `LayoutParams::default()` are calibrated for node radii ≈ 8 and
`ideal_edge_length = 60` world units: a connected pair settles at ~1.2·L
(repulsion pushes slightly past the spring's rest length, as in every
force-directed system). Everything scales with `ideal_edge_length`; the GUI
exposes the interesting knobs live.

## Sources

- Jacomy, Venturini, Heymann, Bastian, ["ForceAtlas2, a Continuous Graph
  Layout Algorithm for Handy Network Visualization Designed for the Gephi
  Software"](https://journals.plos.org/plosone/article?id=10.1371/journal.pone.0098679),
  PLOS ONE 2014 — degree-weighted repulsion, Barnes–Hut integration,
  adaptive speed; "designed for 10 to 10 000 nodes, workable to 100 000".
- Barnes & Hut, "A hierarchical O(N log N) force-calculation algorithm",
  Nature 324 (1986).
- Fruchterman & Reingold, "Graph Drawing by Force-directed Placement",
  Software: Practice & Experience 21(11), 1991.
- [d3-force](https://d3js.org/d3-force) — velocity Verlet + alpha cooling +
  `alphaTarget` interaction idiom this engine's integrator mirrors.
- Dwyer, Marriott, Wybrow, ["Integrating Edge Routing into Force-Directed
  Layout"](https://link.springer.com/chapter/10.1007/978-3-540-70904-6_3),
  Graph Drawing 2006 — routing edges *during* layout rather than as
  post-processing (see [Edges & labels](edges-and-labels.md)).
- Yifan Hu, ["Visualizing Graphs with Node and Edge
  Labels"](https://arxiv.org/abs/0911.0626), 2009 — treating labels as layout
  citizens that must not overlap.
- Holten & van Wijk, "Force-Directed Edge Bundling for Graph Visualization",
  EuroVis 2009 — surveyed; bundling is a candidate future feature, not
  implemented.
