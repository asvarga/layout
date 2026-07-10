# Clusters and flow

Two ways to impose *structure* on an otherwise free force-directed layout:
**containers** group nodes into nested regions, and **directed edges** bias
their targets to flow in one compass direction. Both are physics — simulated
under the same budgeted round as everything else — so they update live and
degrade gracefully. `layout-core/src/layout.rs` implements them;
`layout-core/src/graph.rs` holds the model.

## Containers (clusters / groups)

A [`Container`](../../layout-core/src/graph.rs) owns a set of member nodes and,
recursively, child containers — so containers nest arbitrarily deep. A
container has **no independent position**: its rectangle is *derived*. Each
round the engine recomputes the box as the bounding box of everything inside
it (member discs and nested child boxes), grown by the container's `padding`,
bottom-up so a parent always encloses its children. `Graph::recompute_container_bounds`
does this in O(nodes + containers); a frontend can call it before painting a
settled graph.

Membership is a single parent pointer per element: `Node::parent` and
`Container::parent` (set with `Graph::set_container_parent`, which refuses
cycles). Removing a container **dissolves** it — its members and child
containers are re-homed one level up rather than orphaned. A stale container
id (its slot was freed and the generation bumped) resolves to "no container",
so a dangling `parent` never binds a node to an unrelated recycled slot.

### Forces

Two forces, both tuned by [`LayoutParams`](../../layout-core/src/layout.rs):

- **Cohesion** (`cluster_cohesion`) pulls each node toward the center of every
  container in its ancestor chain, weaker the higher up the chain
  (`weight · 0.5^level`), so members clump and sub-clusters stay inside their
  parent. It is a no-op for an unparented node.
- **Sibling separation** (`cluster_separation`) pushes overlapping *sibling*
  containers apart (same parent, both non-empty) along the axis of least
  overlap — the standard rectangle-overlap resolution. A child never separates
  from its own parent; it lives inside it.

Separation is computed **once per round** into a per-container translation, then
every descendant node reads its ancestors' translations during the node pass —
so a whole cluster slides together, and the work fits the budgeted, per-node
scheduler exactly like the Barnes–Hut snapshot does. The pairwise pass is
O(containers²), fine for the tens of clusters a graph usually has.

### Rendering

The engine only produces geometry (`Container::bounds`, `Container::center`,
`Container::has_content`); the GUI paints containers as translucent panels
behind the graph, outermost first so nested boxes stack and read as nesting,
and tucks each container's label into the top-left corner.

## Directed edges and flow

Any edge can be marked **directed** (`Edge::directed`, or built with
`Graph::add_directed_edge`). A directed edge `a → b` is drawn with an arrowhead
at `b` and, when a global flow direction is set, is biased so `b` sits
"downstream" of `a`. Directed and undirected edges mix freely in one graph;
undirected edges never feel flow.

The flow direction is a single global knob, `LayoutParams::flow`, one of
`Direction::{North, South, East, West}` or `None` (an undirected layout) — the
same idea as Graphviz's `rankdir`. World +y is down, so *south* means the
target settles below its source.

### The flow force

For a directed edge with flow direction `d` (a unit vector), the engine adds an
**axial** spring: it enforces only the component *along* `d`, nudging the target
to sit one `ideal_edge_length` downstream of the source, and leaves the
perpendicular spread to the ordinary edge spring and repulsion. Concretely, for
a node at one end with the other end at `delta` away,

```
along = delta · d
want  = ±ideal_edge_length      // + if this node is the source, − if the target
force += d · flow_strength · (along − want)
```

Both endpoints get the (opposite-signed) push from their own node passes, so
the pair rotates and spaces itself along the flow axis. Because only the axial
component is constrained, a directed graph still spreads naturally sideways
instead of collapsing onto a line — this is the same trick DAG-layout forces
(e.g. d3's `forceY` for layering) use, reduced to one parameter per edge.

`flow_strength` tunes how firmly directed edges layer; `flow = None` disables
the bias entirely (arrowheads still draw, so directedness stays visible).

## Known limits (future work)

- Cohesion/separation give **soft** grouping, not hard containment: a stray
  node is pulled back, not clamped. Constraint-based containment (à la WebCola)
  would guarantee non-overlap but abandon the pure-force model.
- Sibling separation is O(containers²) per round — cheap for tens of clusters,
  not thousands.
- Flow is a single global direction. Per-edge or per-subgraph flow axes, and
  true layered (Sugiyama) ranking, are natural extensions.

## Sources

- Dwyer, Marriott, Wybrow, "Constraint-Based Layout of Nested Groups" and the
  WebCola line of work — nested groups with non-overlap constraints, the
  constraint-solver counterpart to the soft forces here.
- Sugiyama, Tagawa, Toda, "Methods for Visual Understanding of Hierarchical
  System Structures", IEEE SMC 1981 — the classic layered/rank layout that
  directional flow approximates in a force setting.
- [d3-force](https://d3js.org/d3-force) `forceX`/`forceY` — positioning forces
  along an axis, the model this engine's flow force mirrors.
