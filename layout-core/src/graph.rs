//! The graph model the engine lays out.
//!
//! Nodes and edges live in generational arenas: ids stay valid across removals
//! of *other* elements, and a stale id (to a removed element) can never alias a
//! newer one because the slot's generation is bumped on reuse. This is what
//! lets a frontend hold `NodeId`s across frames of a live, mutating graph.
//!
//! Geometry conventions:
//! - Node positions are centers, in world units; a node occupies a disc of
//!   `radius`.
//! - Every edge carries a *waypoint*: the point its curve should pass through
//!   at the halfway mark. The engine simulates the waypoint so edges bend
//!   around obstacles; renderers turn it into a control point via
//!   [`Graph::edge_control_point`].
//! - Labels are rectangles tethered to their owner (a node or an edge
//!   waypoint) by a simulated `offset`. The *frontend* measures text and sets
//!   `size` in world units; the engine only pushes rectangles apart.

use crate::math::Vec2;

/// Stable handle to a node. Survives removals of other nodes; using it after
/// its own node is removed simply returns `None` from the accessors.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct NodeId {
    index: u32,
    generation: u32,
}

/// Stable handle to an edge (same guarantees as [`NodeId`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct EdgeId {
    index: u32,
    generation: u32,
}

impl NodeId {
    pub(crate) fn index(self) -> u32 {
        self.index
    }
}

/// A text label owned by a node or an edge.
///
/// `offset` is simulated by the engine (label placement is physics too); the
/// label's world position is `owner_anchor + offset`. `size` must be set by
/// the frontend after measuring the rendered text.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Label {
    pub text: String,
    /// Rectangle size in world units (frontend-measured).
    pub size: Vec2,
    /// Simulated offset from the owner's anchor point.
    pub offset: Vec2,
    pub(crate) vel: Vec2,
}

impl Label {
    #[must_use]
    pub fn new(text: impl Into<String>, size: Vec2) -> Self {
        Self {
            text: text.into(),
            size,
            offset: Vec2::ZERO,
            vel: Vec2::ZERO,
        }
    }
}

/// A node: a disc of `radius` centered at `pos`.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Node {
    pub pos: Vec2,
    pub vel: Vec2,
    pub radius: f32,
    /// Locked nodes are never moved by the engine (they still repel others).
    pub locked: bool,
    pub label: Option<Label>,
    /// Maintained by the graph as edges are added/removed.
    pub(crate) degree: u32,
}

impl Node {
    #[must_use]
    pub fn new(pos: Vec2) -> Self {
        Self {
            pos,
            vel: Vec2::ZERO,
            radius: 8.0,
            locked: false,
            label: None,
            degree: 0,
        }
    }

    #[must_use]
    pub fn with_radius(mut self, radius: f32) -> Self {
        self.radius = radius;
        self
    }

    #[must_use]
    pub fn with_label(mut self, label: Label) -> Self {
        self.label = Some(label);
        self
    }

    #[must_use]
    pub fn degree(&self) -> u32 {
        self.degree
    }

    /// Mass used by the physics: `1 + degree`, following `ForceAtlas2` — hubs
    /// repel more and move less, which stabilizes dense centers.
    #[must_use]
    pub fn mass(&self) -> f32 {
        1.0 + self.degree as f32
    }
}

/// An edge between two nodes, drawn as a curve through its waypoint.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Edge {
    pub a: NodeId,
    pub b: NodeId,
    /// The point the curve passes through at t = 0.5 (simulated).
    pub waypoint: Vec2,
    pub(crate) waypoint_vel: Vec2,
    pub label: Option<Label>,
    /// Among the parallel edges sharing this edge's endpoints: which one this
    /// is (0-based) and how many there are. Lets the engine fan them out.
    pub(crate) multi_index: u16,
    pub(crate) multi_count: u16,
}

impl Edge {
    /// The lane this edge occupies among parallel edges with the same
    /// endpoints, as a signed offset in "lanes" from the centerline
    /// (0 for a lone edge; -0.5/+0.5 for a pair; …).
    #[must_use]
    pub fn parallel_lane(&self) -> f32 {
        f32::from(self.multi_index) - f32::from(self.multi_count.saturating_sub(1)) / 2.0
    }
}

#[derive(Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
struct Slot<T> {
    generation: u32,
    value: Option<T>,
}

/// The graph: generational arenas of nodes and edges plus adjacency.
#[derive(Clone, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Graph {
    nodes: Vec<Slot<Node>>,
    node_free: Vec<u32>,
    edges: Vec<Slot<Edge>>,
    edge_free: Vec<u32>,
    /// Per node slot: ids of incident edges.
    adjacency: Vec<Vec<EdgeId>>,
    node_count: usize,
    edge_count: usize,
    /// Largest node radius ever seen; a cheap conservative bound used to size
    /// spatial queries. Never shrinks (fine: it only widens broad-phases).
    max_radius: f32,
}

impl Graph {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    #[must_use]
    pub fn node_count(&self) -> usize {
        self.node_count
    }

    #[must_use]
    pub fn edge_count(&self) -> usize {
        self.edge_count
    }

    #[must_use]
    pub fn max_radius(&self) -> f32 {
        self.max_radius
    }

    pub fn add_node(&mut self, node: Node) -> NodeId {
        self.max_radius = self.max_radius.max(node.radius);
        self.node_count += 1;
        if let Some(index) = self.node_free.pop() {
            let slot = &mut self.nodes[index as usize];
            slot.value = Some(node);
            self.adjacency[index as usize].clear();
            NodeId {
                index,
                generation: slot.generation,
            }
        } else {
            let index = self.nodes.len() as u32;
            self.nodes.push(Slot {
                generation: 0,
                value: Some(node),
            });
            self.adjacency.push(Vec::new());
            NodeId {
                index,
                generation: 0,
            }
        }
    }

    /// Remove a node and all its incident edges. No-op on a stale id.
    pub fn remove_node(&mut self, id: NodeId) {
        if self.node(id).is_none() {
            return;
        }
        let incident: Vec<EdgeId> = self.adjacency[id.index as usize].clone();
        for edge_id in incident {
            self.remove_edge(edge_id);
        }
        let slot = &mut self.nodes[id.index as usize];
        slot.value = None;
        slot.generation += 1;
        self.node_free.push(id.index);
        self.node_count -= 1;
    }

    /// Add an edge between two live nodes. Returns `None` if either id is
    /// stale. Self-loops are allowed. The waypoint starts at the midpoint.
    pub fn add_edge(&mut self, a: NodeId, b: NodeId) -> Option<EdgeId> {
        let pa = self.node(a)?.pos;
        let pb = self.node(b)?.pos;
        let edge = Edge {
            a,
            b,
            waypoint: (pa + pb) / 2.0,
            waypoint_vel: Vec2::ZERO,
            label: None,
            multi_index: 0,
            multi_count: 1,
        };
        let id = if let Some(index) = self.edge_free.pop() {
            let slot = &mut self.edges[index as usize];
            slot.value = Some(edge);
            EdgeId {
                index,
                generation: slot.generation,
            }
        } else {
            let index = self.edges.len() as u32;
            self.edges.push(Slot {
                generation: 0,
                value: Some(edge),
            });
            EdgeId {
                index,
                generation: 0,
            }
        };
        self.adjacency[a.index as usize].push(id);
        if a != b {
            self.adjacency[b.index as usize].push(id);
        }
        self.nodes[a.index as usize].value.as_mut().unwrap().degree += 1;
        self.nodes[b.index as usize].value.as_mut().unwrap().degree += 1;
        self.edge_count += 1;
        self.renumber_parallel(a, b);
        Some(id)
    }

    /// Remove an edge. No-op on a stale id.
    pub fn remove_edge(&mut self, id: EdgeId) {
        let Some(edge) = self.edge(id) else { return };
        let (a, b) = (edge.a, edge.b);
        self.adjacency[a.index as usize].retain(|&e| e != id);
        if a != b {
            self.adjacency[b.index as usize].retain(|&e| e != id);
        }
        if let Some(node) = self.nodes[a.index as usize].value.as_mut() {
            node.degree -= 1;
        }
        if let Some(node) = self.nodes[b.index as usize].value.as_mut() {
            node.degree -= 1;
        }
        let slot = &mut self.edges[id.index as usize];
        slot.value = None;
        slot.generation += 1;
        self.edge_free.push(id.index);
        self.edge_count -= 1;
        self.renumber_parallel(a, b);
    }

    /// Reassign `multi_index`/`multi_count` for every edge between `a` and
    /// `b`, so parallel edges fan out into distinct lanes.
    fn renumber_parallel(&mut self, a: NodeId, b: NodeId) {
        let parallel: Vec<EdgeId> = self.adjacency[a.index as usize]
            .iter()
            .copied()
            .filter(|&e| {
                self.edge(e).is_some_and(|edge| {
                    (edge.a == a && edge.b == b) || (edge.a == b && edge.b == a)
                })
            })
            .collect();
        let count = parallel.len() as u16;
        for (i, edge_id) in parallel.into_iter().enumerate() {
            let edge = self.edges[edge_id.index as usize].value.as_mut().unwrap();
            edge.multi_index = i as u16;
            edge.multi_count = count;
        }
    }

    #[must_use]
    pub fn node(&self, id: NodeId) -> Option<&Node> {
        let slot = self.nodes.get(id.index as usize)?;
        if slot.generation == id.generation {
            slot.value.as_ref()
        } else {
            None
        }
    }

    pub fn node_mut(&mut self, id: NodeId) -> Option<&mut Node> {
        let slot = self.nodes.get_mut(id.index as usize)?;
        if slot.generation == id.generation {
            slot.value.as_mut()
        } else {
            None
        }
    }

    #[must_use]
    pub fn edge(&self, id: EdgeId) -> Option<&Edge> {
        let slot = self.edges.get(id.index as usize)?;
        if slot.generation == id.generation {
            slot.value.as_ref()
        } else {
            None
        }
    }

    pub fn edge_mut(&mut self, id: EdgeId) -> Option<&mut Edge> {
        let slot = self.edges.get_mut(id.index as usize)?;
        if slot.generation == id.generation {
            slot.value.as_mut()
        } else {
            None
        }
    }

    /// The quadratic-Bézier control point that makes the curve from `a` to `b`
    /// pass through the edge's waypoint at t = 0.5.
    #[must_use]
    pub fn edge_control_point(&self, id: EdgeId) -> Option<Vec2> {
        let edge = self.edge(id)?;
        let pa = self.node(edge.a)?.pos;
        let pb = self.node(edge.b)?.pos;
        // Quadratic Bézier: B(0.5) = (A + 2C + B) / 4  =>  C = 2W - (A+B)/2.
        Some(edge.waypoint * 2.0 - (pa + pb) / 2.0)
    }

    pub fn node_ids(&self) -> impl Iterator<Item = NodeId> + '_ {
        self.nodes.iter().enumerate().filter_map(|(i, slot)| {
            slot.value.as_ref().map(|_| NodeId {
                index: i as u32,
                generation: slot.generation,
            })
        })
    }

    pub fn edge_ids(&self) -> impl Iterator<Item = EdgeId> + '_ {
        self.edges.iter().enumerate().filter_map(|(i, slot)| {
            slot.value.as_ref().map(|_| EdgeId {
                index: i as u32,
                generation: slot.generation,
            })
        })
    }

    /// Ids of the edges incident to `id` (empty for a stale id).
    #[must_use]
    pub fn incident_edges(&self, id: NodeId) -> &[EdgeId] {
        if self.node(id).is_some() {
            &self.adjacency[id.index as usize]
        } else {
            &[]
        }
    }

    // ---- Slot-indexed access for the engine (crate-internal). ----
    // The scheduler walks raw slot indices so a round is a plain array sweep;
    // these accessors skip generation checks because the index came from the
    // sweep itself.

    pub(crate) fn node_slot_count(&self) -> usize {
        self.nodes.len()
    }

    pub(crate) fn edge_slot_count(&self) -> usize {
        self.edges.len()
    }

    pub(crate) fn node_at_slot(&self, index: usize) -> Option<&Node> {
        self.nodes.get(index)?.value.as_ref()
    }

    pub(crate) fn node_at_slot_mut(&mut self, index: usize) -> Option<&mut Node> {
        self.nodes.get_mut(index)?.value.as_mut()
    }

    pub(crate) fn edge_at_slot(&self, index: usize) -> Option<&Edge> {
        self.edges.get(index)?.value.as_ref()
    }

    pub(crate) fn edge_at_slot_mut(&mut self, index: usize) -> Option<&mut Edge> {
        self.edges.get_mut(index)?.value.as_mut()
    }

    pub(crate) fn adjacency_at_slot(&self, index: usize) -> &[EdgeId] {
        &self.adjacency[index]
    }
}

#[cfg(test)]
mod tests {
    use super::{Graph, Node};
    use crate::math::Vec2;

    #[test]
    fn add_and_remove_nodes_and_edges() {
        let mut g = Graph::new();
        let a = g.add_node(Node::new(Vec2::new(0.0, 0.0)));
        let b = g.add_node(Node::new(Vec2::new(10.0, 0.0)));
        let e = g.add_edge(a, b).unwrap();
        assert_eq!(g.node_count(), 2);
        assert_eq!(g.edge_count(), 1);
        assert_eq!(g.node(a).unwrap().degree(), 1);

        g.remove_node(b);
        assert_eq!(g.node_count(), 1);
        assert_eq!(g.edge_count(), 0, "incident edge removed with the node");
        assert!(g.edge(e).is_none());
        assert_eq!(g.node(a).unwrap().degree(), 0);
    }

    #[test]
    fn stale_ids_do_not_alias_reused_slots() {
        let mut g = Graph::new();
        let a = g.add_node(Node::new(Vec2::ZERO));
        g.remove_node(a);
        let b = g.add_node(Node::new(Vec2::new(1.0, 1.0)));
        assert!(g.node(a).is_none(), "stale id must not resolve");
        assert!(g.node(b).is_some());
        assert_ne!(a, b);
    }

    #[test]
    fn parallel_edges_get_distinct_lanes() {
        let mut g = Graph::new();
        let a = g.add_node(Node::new(Vec2::ZERO));
        let b = g.add_node(Node::new(Vec2::new(10.0, 0.0)));
        let e1 = g.add_edge(a, b).unwrap();
        let e2 = g.add_edge(b, a).unwrap();
        let e3 = g.add_edge(a, b).unwrap();
        let lanes: Vec<f32> = [e1, e2, e3]
            .iter()
            .map(|&e| g.edge(e).unwrap().parallel_lane())
            .collect();
        assert_eq!(lanes, vec![-1.0, 0.0, 1.0]);

        g.remove_edge(e2);
        let lanes: Vec<f32> = [e1, e3]
            .iter()
            .map(|&e| g.edge(e).unwrap().parallel_lane())
            .collect();
        assert_eq!(lanes, vec![-0.5, 0.5], "lanes renumbered after removal");
    }

    #[test]
    fn waypoint_starts_at_midpoint_and_control_point_matches() {
        let mut g = Graph::new();
        let a = g.add_node(Node::new(Vec2::ZERO));
        let b = g.add_node(Node::new(Vec2::new(20.0, 0.0)));
        let e = g.add_edge(a, b).unwrap();
        assert_eq!(g.edge(e).unwrap().waypoint, Vec2::new(10.0, 0.0));
        // Waypoint at the midpoint => control point also at the midpoint
        // (straight line).
        assert_eq!(g.edge_control_point(e).unwrap(), Vec2::new(10.0, 0.0));
    }

    #[test]
    fn mass_follows_degree() {
        let mut g = Graph::new();
        let a = g.add_node(Node::new(Vec2::ZERO));
        let b = g.add_node(Node::new(Vec2::new(1.0, 0.0)));
        let c = g.add_node(Node::new(Vec2::new(0.0, 1.0)));
        g.add_edge(a, b);
        g.add_edge(a, c);
        assert!((g.node(a).unwrap().mass() - 3.0).abs() < f32::EPSILON);
        assert!((g.node(b).unwrap().mass() - 2.0).abs() < f32::EPSILON);
    }
}

#[cfg(all(test, feature = "serde"))]
mod serde_tests {
    use super::{Graph, Label, Node};
    use crate::math::Vec2;

    /// A full round-trip preserves the graph *and* the generational arena, so
    /// handles held before the save still resolve — and stale ones still don't.
    #[test]
    fn round_trip_preserves_graph_and_handles() {
        let mut g = Graph::new();
        let a = g.add_node(
            Node::new(Vec2::new(1.0, 2.0))
                .with_radius(10.0)
                .with_label(Label::new("a", Vec2::new(20.0, 8.0))),
        );
        let b = g.add_node(Node::new(Vec2::new(3.0, 4.0)));
        g.node_mut(b).unwrap().locked = true;
        // Parallel edges so the multi-index/lane bookkeeping is exercised.
        let e1 = g.add_edge(a, b).unwrap();
        let _e2 = g.add_edge(b, a).unwrap();
        // Free a slot (bumps a generation) so the arena isn't trivially dense.
        let ghost = g.add_node(Node::new(Vec2::ZERO));
        g.remove_node(ghost);

        let json = serde_json::to_string(&g).expect("serialize");
        let g2: Graph = serde_json::from_str(&json).expect("deserialize");

        assert_eq!(g2.node_count(), g.node_count());
        assert_eq!(g2.edge_count(), g.edge_count());

        // Handles created before the round-trip still resolve to their data.
        let na = g2.node(a).expect("live node id survives round-trip");
        assert_eq!(na.pos, Vec2::new(1.0, 2.0));
        assert!((na.radius - 10.0).abs() < f32::EPSILON);
        assert_eq!(na.label.as_ref().unwrap().text, "a");
        assert!(g2.node(b).unwrap().locked, "lock flag persisted");
        assert_eq!(na.degree(), g.node(a).unwrap().degree());
        assert!(
            (g2.edge(e1).unwrap().parallel_lane() - g.edge(e1).unwrap().parallel_lane()).abs()
                < f32::EPSILON,
            "parallel-edge lanes preserved"
        );

        // A stale handle (its slot was freed and reused) must still not resolve.
        assert!(g2.node(ghost).is_none(), "stale handle stays stale");

        // The restored graph is still a working arena: it keeps counting and
        // renumbering correctly as it mutates.
        let mut g2 = g2;
        let e3 = g2.add_edge(a, b).unwrap();
        assert_eq!(g2.edge_count(), 3);
        assert!((g2.edge(e3).unwrap().parallel_lane() - 1.0).abs() < f32::EPSILON);
    }

    #[test]
    fn empty_graph_round_trips() {
        let g = Graph::new();
        let json = serde_json::to_string(&g).unwrap();
        let g2: Graph = serde_json::from_str(&json).unwrap();
        assert_eq!(g2.node_count(), 0);
        assert_eq!(g2.edge_count(), 0);
    }
}
