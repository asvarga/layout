# Edges & labels: occlusion avoidance

Edges and labels are not decoration painted after layout — they are physics
bodies simulated alongside the nodes, so avoidance updates live and degrades
gracefully under the same frame budget as everything else.

## Edge routing

Every edge owns a **waypoint**: the point its curve must pass through at the
halfway mark. Renderers draw a quadratic Bézier whose control point is derived
from it (`C = 2W − (A+B)/2`, so `B(0.5) = W`).

Forces on a waypoint (see `Layout::update_edge_slot`):

- **Straightening spring** toward the segment midpoint — an unobstructed edge
  is a straight line, which is the right default.
- **Node avoidance**: any non-endpoint node whose disc (plus `edge_clearance`)
  contains the waypoint pushes it out, so the curve bends around obstacles
  instead of tunneling beneath them. Found with a quadtree range query, so
  it's cheap even on large graphs. This is the Dwyer–Marriott–Wybrow idea of
  routing *during* force-directed layout, reduced to one control point per
  edge — a deliberate trade: it can't route around long node *chains*, but it
  handles the overwhelmingly common case (a node sitting on/near an edge) at
  a cost that scales to thousands of edges.
- **Lane offset**: parallel edges (same endpoints) get resting positions
  offset perpendicular to the edge, fanning them apart; self-loops rest above
  their node. The graph renumbers lanes automatically on edge add/remove.

## Label placement

A label is a rectangle owned by a node or an edge; the *frontend* measures
the text and sets the rectangle's world size, the engine simulates its
`offset` from the owner:

- **Tether spring** to a preferred spot (beside a node; just off an edge's
  midpoint on the side the curve bulges).
- **Separation forces** push it out of node discs, other labels, and edge
  waypoints (a stand-in for "don't sit on an edge"). Rectangle overlaps
  resolve along the axis of least overlap — the standard cheap rect-repulsion
  from label-overlap-removal literature (cf. Yifan Hu 2009).
- **Leash**: the offset is clamped to `label_max_offset` from the preferred
  spot, so a label can never wander far enough to read as unattached.

Because labels of locked nodes keep simulating, pinning part of the graph
never freezes decluttering for the rest.

## Rendering-side decluttering

The engine keeps geometry from overlapping; the GUI adds the perceptual
half: labels only draw once they'd be legible (≥ 8 px tall at the current
zoom), everything off-viewport is culled, and label pills get a translucent
background so incidental crossings under them stay readable.

## Known limits (future work)

- One waypoint per edge ⇒ an edge bends, but with a single inflection; dense
  obstacle fields would need multi-segment routing or visibility graphs.
- No edge–edge repulsion (crossings are not minimized) and no bundling
  (Holten & van Wijk) — both are candidates once needed.
- Label–edge avoidance is approximated by waypoint proximity, not true
  curve–rectangle distance.
