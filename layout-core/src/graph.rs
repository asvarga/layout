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

/// Stable handle to a container (same generational guarantees as [`NodeId`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ContainerId {
    index: u32,
    generation: u32,
}

impl NodeId {
    pub(crate) fn index(self) -> u32 {
        self.index
    }
}

/// A compass direction, used to orient the flow of directed edges.
///
/// World +y points *down* (the screen convention the engine's frontends use),
/// so [`Direction::North`] is `-y` and [`Direction::South`] is `+y`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Direction {
    North,
    South,
    East,
    West,
}

impl Direction {
    /// Unit vector pointing this way in world space.
    #[must_use]
    pub fn unit(self) -> Vec2 {
        match self {
            Direction::North => Vec2::new(0.0, -1.0),
            Direction::South => Vec2::new(0.0, 1.0),
            Direction::East => Vec2::new(1.0, 0.0),
            Direction::West => Vec2::new(-1.0, 0.0),
        }
    }

    /// The four directions, in N/S/E/W order — handy for building UI pickers.
    #[must_use]
    pub fn all() -> [Direction; 4] {
        [
            Direction::North,
            Direction::South,
            Direction::East,
            Direction::West,
        ]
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
    /// The container this node belongs to, if any. A stale id (its container
    /// was removed) is treated as no container. See [`Container`].
    #[cfg_attr(feature = "serde", serde(default))]
    pub parent: Option<ContainerId>,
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
            parent: None,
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

    /// Place this node inside `container`.
    #[must_use]
    pub fn with_container(mut self, container: ContainerId) -> Self {
        self.parent = Some(container);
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
    /// A directed edge (drawn `a → b`) is pulled to flow along the layout's
    /// global [`LayoutParams::flow`](crate::LayoutParams) direction, so `b`
    /// ends up "downstream" of `a`. Undirected edges (`false`, the default)
    /// ignore flow. Directed and undirected edges mix freely in one graph.
    #[cfg_attr(feature = "serde", serde(default))]
    pub directed: bool,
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

/// A container (a.k.a. cluster or group): a region that owns a set of member
/// nodes and, recursively, child containers — so containers nest arbitrarily
/// deep.
///
/// A container has no independent position: its rectangle is *derived*. The
/// engine recomputes `min`/`max` each round as the bounding box of everything
/// inside it (nodes' discs and nested child containers), grown by `padding`,
/// so the box always hugs its contents. Renderers draw it as a panel behind
/// the nodes. Physics keeps a container's members clustered ([cohesion])
/// and keeps sibling containers from overlapping ([separation]) — see
/// [`LayoutParams`](crate::LayoutParams).
///
/// [cohesion]: crate::LayoutParams::cluster_cohesion
/// [separation]: crate::LayoutParams::cluster_separation
#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Container {
    /// The enclosing container, if this one is nested. Set via
    /// [`Graph::set_container_parent`] (which refuses cycles).
    pub(crate) parent: Option<ContainerId>,
    pub label: Option<Label>,
    /// Clearance kept between the members and the container's edge.
    pub padding: f32,
    // Derived geometry, refreshed by [`Graph::recompute_container_bounds`]
    // (which the engine calls each round). Meaningless when `!has_content`.
    pub(crate) min: Vec2,
    pub(crate) max: Vec2,
    pub(crate) has_content: bool,
}

impl Default for Container {
    fn default() -> Self {
        Self::new()
    }
}

impl Container {
    #[must_use]
    pub fn new() -> Self {
        Self {
            parent: None,
            label: None,
            padding: 12.0,
            min: Vec2::ZERO,
            max: Vec2::ZERO,
            has_content: false,
        }
    }

    #[must_use]
    pub fn with_label(mut self, label: Label) -> Self {
        self.label = Some(label);
        self
    }

    #[must_use]
    pub fn with_padding(mut self, padding: f32) -> Self {
        self.padding = padding;
        self
    }

    /// The enclosing container, if this one is nested.
    #[must_use]
    pub fn parent(&self) -> Option<ContainerId> {
        self.parent
    }

    /// The derived bounding box `(min, max)`. Only meaningful when
    /// [`has_content`](Self::has_content) is true.
    #[must_use]
    pub fn bounds(&self) -> (Vec2, Vec2) {
        (self.min, self.max)
    }

    /// Center of the derived bounding box.
    #[must_use]
    pub fn center(&self) -> Vec2 {
        (self.min + self.max) / 2.0
    }

    /// True once the container holds at least one (transitive) node; false for
    /// an empty container, which has no box to draw.
    #[must_use]
    pub fn has_content(&self) -> bool {
        self.has_content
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
    /// Containers (clusters/groups) live in their own generational arena, like
    /// nodes and edges. `#[serde(default)]` so graphs saved before containers
    /// existed still load.
    #[cfg_attr(feature = "serde", serde(default))]
    containers: Vec<Slot<Container>>,
    #[cfg_attr(feature = "serde", serde(default))]
    container_free: Vec<u32>,
    node_count: usize,
    edge_count: usize,
    #[cfg_attr(feature = "serde", serde(default))]
    container_count: usize,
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
    pub fn container_count(&self) -> usize {
        self.container_count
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

    /// Add an undirected edge between two live nodes. Returns `None` if either
    /// id is stale. Self-loops are allowed. The waypoint starts at the midpoint.
    pub fn add_edge(&mut self, a: NodeId, b: NodeId) -> Option<EdgeId> {
        self.add_edge_impl(a, b, false)
    }

    /// Add a directed edge `a → b` between two live nodes. Directed edges are
    /// pulled to flow along [`LayoutParams::flow`](crate::LayoutParams); they
    /// mix freely with undirected ones. Returns `None` if either id is stale.
    pub fn add_directed_edge(&mut self, a: NodeId, b: NodeId) -> Option<EdgeId> {
        self.add_edge_impl(a, b, true)
    }

    fn add_edge_impl(&mut self, a: NodeId, b: NodeId, directed: bool) -> Option<EdgeId> {
        let pa = self.node(a)?.pos;
        let pb = self.node(b)?.pos;
        let edge = Edge {
            a,
            b,
            waypoint: (pa + pb) / 2.0,
            waypoint_vel: Vec2::ZERO,
            label: None,
            directed,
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

    // ---- Containers (clusters / groups). ----

    /// Add a container. It starts empty; place nodes in it by setting
    /// [`Node::parent`] (e.g. [`Node::with_container`]) and nest it under
    /// another with [`Graph::set_container_parent`].
    pub fn add_container(&mut self, container: Container) -> ContainerId {
        self.container_count += 1;
        if let Some(index) = self.container_free.pop() {
            let slot = &mut self.containers[index as usize];
            slot.value = Some(container);
            ContainerId {
                index,
                generation: slot.generation,
            }
        } else {
            let index = self.containers.len() as u32;
            self.containers.push(Slot {
                generation: 0,
                value: Some(container),
            });
            ContainerId {
                index,
                generation: 0,
            }
        }
    }

    /// Remove a container, *dissolving* it: its member nodes and child
    /// containers are re-homed to this container's own parent (one level up)
    /// rather than orphaned. No-op on a stale id.
    pub fn remove_container(&mut self, id: ContainerId) {
        let Some(container) = self.container(id) else {
            return;
        };
        let new_parent = container.parent;
        for slot in &mut self.nodes {
            if let Some(node) = slot.value.as_mut() {
                if node.parent == Some(id) {
                    node.parent = new_parent;
                }
            }
        }
        for slot in &mut self.containers {
            if let Some(c) = slot.value.as_mut() {
                if c.parent == Some(id) {
                    c.parent = new_parent;
                }
            }
        }
        let slot = &mut self.containers[id.index as usize];
        slot.value = None;
        slot.generation += 1;
        self.container_free.push(id.index);
        self.container_count -= 1;
    }

    #[must_use]
    pub fn container(&self, id: ContainerId) -> Option<&Container> {
        let slot = self.containers.get(id.index as usize)?;
        if slot.generation == id.generation {
            slot.value.as_ref()
        } else {
            None
        }
    }

    pub fn container_mut(&mut self, id: ContainerId) -> Option<&mut Container> {
        let slot = self.containers.get_mut(id.index as usize)?;
        if slot.generation == id.generation {
            slot.value.as_mut()
        } else {
            None
        }
    }

    pub fn container_ids(&self) -> impl Iterator<Item = ContainerId> + '_ {
        self.containers.iter().enumerate().filter_map(|(i, slot)| {
            slot.value.as_ref().map(|_| ContainerId {
                index: i as u32,
                generation: slot.generation,
            })
        })
    }

    /// Set (or clear, with `None`) a container's enclosing parent. Ignored if
    /// either id is stale or if the change would create a cycle.
    pub fn set_container_parent(&mut self, child: ContainerId, parent: Option<ContainerId>) {
        if self.container(child).is_none() {
            return;
        }
        if let Some(p) = parent {
            // Reject a stale parent or one that would form a cycle (walking up
            // from `p` reaches `child`).
            let mut cur = Some(p);
            let mut guard = 0;
            while let Some(c) = cur {
                if c == child {
                    return;
                }
                let Some(container) = self.container(c) else {
                    return;
                };
                cur = container.parent;
                guard += 1;
                if guard > self.containers.len() {
                    return;
                }
            }
        }
        self.containers[child.index as usize]
            .value
            .as_mut()
            .unwrap()
            .parent = parent;
    }

    /// Slot index of a container id if it is live, else `None` (stale ids and
    /// removed containers resolve to `None`, i.e. "no container").
    pub(crate) fn container_slot_of(&self, id: ContainerId) -> Option<usize> {
        let slot = self.containers.get(id.index as usize)?;
        (slot.generation == id.generation && slot.value.is_some()).then_some(id.index as usize)
    }

    /// Refresh every container's derived bounding box from the current
    /// positions of everything it contains, bottom-up so a parent's box
    /// encloses its children's. Cheap — O(nodes + containers) plus a sort of
    /// the (usually few) containers. The engine calls this once per round; a
    /// frontend can call it before painting a settled graph.
    pub fn recompute_container_bounds(&mut self) {
        let cn = self.containers.len();
        if cn == 0 {
            return;
        }
        let inf = Vec2::new(f32::INFINITY, f32::INFINITY);
        // Raw (unpadded) accumulators per container slot.
        let mut raw_min = vec![inf; cn];
        let mut raw_max = vec![-inf; cn];
        let mut has = vec![false; cn];

        // Member nodes contribute their disc to their direct container.
        for slot in &self.nodes {
            let Some(node) = slot.value.as_ref() else {
                continue;
            };
            let Some(cid) = node.parent else { continue };
            let Some(ci) = self.container_slot_of(cid) else {
                continue;
            };
            let r = Vec2::new(node.radius, node.radius);
            raw_min[ci] = raw_min[ci].min_components(node.pos - r);
            raw_max[ci] = raw_max[ci].max_components(node.pos + r);
            has[ci] = true;
        }

        // Finalize children before parents, so a child's padded box can be
        // folded into its parent's accumulator. Deeper containers first.
        let mut order: Vec<usize> = (0..cn)
            .filter(|&i| self.containers[i].value.is_some())
            .collect();
        order.sort_by_key(|&i| std::cmp::Reverse(self.container_depth(i)));

        for ci in order {
            if !has[ci] {
                if let Some(c) = self.containers[ci].value.as_mut() {
                    c.has_content = false;
                }
                continue;
            }
            let pad = self.containers[ci].value.as_ref().unwrap().padding;
            let pad = Vec2::new(pad, pad);
            let cmin = raw_min[ci] - pad;
            let cmax = raw_max[ci] + pad;
            {
                let c = self.containers[ci].value.as_mut().unwrap();
                c.min = cmin;
                c.max = cmax;
                c.has_content = true;
            }
            if let Some(pid) = self.containers[ci].value.as_ref().unwrap().parent {
                if let Some(pi) = self.container_slot_of(pid) {
                    raw_min[pi] = raw_min[pi].min_components(cmin);
                    raw_max[pi] = raw_max[pi].max_components(cmax);
                    has[pi] = true;
                }
            }
        }
    }

    /// Depth of a container slot in the nesting tree (0 = top level). Guards
    /// against a corrupt cycle by capping the walk.
    fn container_depth(&self, slot: usize) -> u32 {
        let mut depth = 0;
        let mut cur = slot;
        let mut guard = 0;
        while let Some(parent) = self.containers[cur].value.as_ref().and_then(|c| c.parent) {
            let Some(pi) = self.container_slot_of(parent) else {
                break;
            };
            cur = pi;
            depth += 1;
            guard += 1;
            if guard > self.containers.len() {
                break;
            }
        }
        depth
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

    pub(crate) fn container_slot_count(&self) -> usize {
        self.containers.len()
    }

    pub(crate) fn container_at_slot(&self, index: usize) -> Option<&Container> {
        self.containers.get(index)?.value.as_ref()
    }
}

#[cfg(test)]
mod tests {
    use super::{Container, Graph, Node};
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

    #[test]
    fn edges_carry_a_directed_flag() {
        let mut g = Graph::new();
        let a = g.add_node(Node::new(Vec2::ZERO));
        let b = g.add_node(Node::new(Vec2::new(10.0, 0.0)));
        let undirected = g.add_edge(a, b).unwrap();
        let directed = g.add_directed_edge(a, b).unwrap();
        assert!(!g.edge(undirected).unwrap().directed);
        assert!(g.edge(directed).unwrap().directed);
        // Direction and undirectedness coexist as parallel edges.
        assert_eq!(g.edge(directed).unwrap().multi_count, 2);
    }

    #[test]
    fn direction_unit_vectors_point_the_right_way() {
        use super::Direction;
        assert_eq!(Direction::North.unit(), Vec2::new(0.0, -1.0));
        assert_eq!(Direction::South.unit(), Vec2::new(0.0, 1.0));
        assert_eq!(Direction::East.unit(), Vec2::new(1.0, 0.0));
        assert_eq!(Direction::West.unit(), Vec2::new(-1.0, 0.0));
    }

    #[test]
    fn container_bounds_enclose_members_with_padding() {
        let mut g = Graph::new();
        let group = g.add_container(Container::new().with_padding(5.0));
        let left = g.add_node(
            Node::new(Vec2::new(0.0, 0.0))
                .with_radius(4.0)
                .with_container(group),
        );
        let right = g.add_node(
            Node::new(Vec2::new(20.0, 10.0))
                .with_radius(4.0)
                .with_container(group),
        );
        g.recompute_container_bounds();
        let (min, max) = g.container(group).unwrap().bounds();
        assert!(g.container(group).unwrap().has_content());
        // Tight box over the two discs (radius 4) is [-4,-4]..[24,14], grown by
        // the 5-unit padding.
        assert!((min.x - (-9.0)).abs() < 1e-3, "min.x = {}", min.x);
        assert!((min.y - (-9.0)).abs() < 1e-3, "min.y = {}", min.y);
        assert!((max.x - 29.0).abs() < 1e-3, "max.x = {}", max.x);
        assert!((max.y - 19.0).abs() < 1e-3, "max.y = {}", max.y);
        // Every member disc lies inside the box.
        for id in [left, right] {
            let node = g.node(id).unwrap();
            let half = Vec2::new(node.radius, node.radius);
            assert!((node.pos - half).x >= min.x && (node.pos + half).x <= max.x);
            assert!((node.pos - half).y >= min.y && (node.pos + half).y <= max.y);
        }
    }

    #[test]
    fn nested_container_box_encloses_its_child() {
        let mut g = Graph::new();
        let outer = g.add_container(Container::new().with_padding(6.0));
        let inner = g.add_container(Container::new().with_padding(3.0));
        g.set_container_parent(inner, Some(outer));
        // A node directly in the outer container, plus one in the inner.
        g.add_node(
            Node::new(Vec2::new(-30.0, 0.0))
                .with_radius(3.0)
                .with_container(outer),
        );
        g.add_node(
            Node::new(Vec2::new(40.0, 5.0))
                .with_radius(3.0)
                .with_container(inner),
        );
        g.recompute_container_bounds();

        let (omin, omax) = g.container(outer).unwrap().bounds();
        let (imin, imax) = g.container(inner).unwrap().bounds();
        assert!(g.container(inner).unwrap().has_content());
        // The outer box must fully contain the inner box.
        assert!(
            omin.x <= imin.x && omin.y <= imin.y,
            "{omin:?} !<= {imin:?}"
        );
        assert!(
            omax.x >= imax.x && omax.y >= imax.y,
            "{omax:?} !>= {imax:?}"
        );
    }

    #[test]
    fn empty_container_reports_no_content() {
        let mut g = Graph::new();
        let c = g.add_container(Container::new());
        g.recompute_container_bounds();
        assert!(!g.container(c).unwrap().has_content());
    }

    #[test]
    fn set_container_parent_refuses_cycles() {
        let mut g = Graph::new();
        let a = g.add_container(Container::new());
        let b = g.add_container(Container::new());
        g.set_container_parent(b, Some(a)); // b under a — fine.
        g.set_container_parent(a, Some(b)); // would make a↔b a cycle — refused.
        assert_eq!(g.container(b).unwrap().parent(), Some(a));
        assert_eq!(g.container(a).unwrap().parent(), None);
    }

    #[test]
    fn removing_a_container_dissolves_it_upward() {
        let mut g = Graph::new();
        let outer = g.add_container(Container::new());
        let inner = g.add_container(Container::new());
        g.set_container_parent(inner, Some(outer));
        let n = g.add_node(Node::new(Vec2::ZERO).with_container(inner));

        g.remove_container(inner);
        assert!(g.container(inner).is_none());
        assert_eq!(g.container_count(), 1);
        // The node and any child containers get re-homed one level up.
        assert_eq!(g.node(n).unwrap().parent, Some(outer));
    }

    #[test]
    fn stale_container_id_is_treated_as_unparented() {
        let mut g = Graph::new();
        let c = g.add_container(Container::new());
        g.remove_container(c);
        // Adding a container reuses the freed slot with a bumped generation, so
        // `c` is now stale (its generation no longer matches).
        let c2 = g.add_container(Container::new());
        assert!(g.container(c).is_none(), "old id must be stale");
        // A node still holding the stale id must not bind to the new container.
        let n = g.add_node(Node::new(Vec2::ZERO));
        g.node_mut(n).unwrap().parent = Some(c);
        g.recompute_container_bounds();
        assert!(
            !g.container(c2).unwrap().has_content(),
            "a stale membership must be ignored, not aliased to the reused slot"
        );
    }
}

#[cfg(all(test, feature = "serde"))]
mod serde_tests {
    use super::{Container, Graph, Label, Node};
    use crate::math::Vec2;

    /// A full round-trip preserves the graph *and* the generational arena, so
    /// handles held before the save still resolve — and stale ones still don't.
    #[test]
    fn round_trip_preserves_graph_and_handles() {
        let mut g = Graph::new();
        // A container holding node `a`, exercising membership + nesting.
        let group = g.add_container(Container::new().with_padding(7.0));
        let a = g.add_node(
            Node::new(Vec2::new(1.0, 2.0))
                .with_radius(10.0)
                .with_label(Label::new("a", Vec2::new(20.0, 8.0)))
                .with_container(group),
        );
        let b = g.add_node(Node::new(Vec2::new(3.0, 4.0)));
        g.node_mut(b).unwrap().locked = true;
        // Parallel edges — one undirected, one directed — so the multi-index
        // bookkeeping *and* the directed flag are both exercised.
        let e1 = g.add_edge(a, b).unwrap();
        let e2 = g.add_directed_edge(a, b).unwrap();
        // Free a slot (bumps a generation) so the arena isn't trivially dense.
        let ghost = g.add_node(Node::new(Vec2::ZERO));
        g.remove_node(ghost);

        let json = serde_json::to_string(&g).expect("serialize");
        let g2: Graph = serde_json::from_str(&json).expect("deserialize");

        assert_eq!(g2.node_count(), g.node_count());
        assert_eq!(g2.edge_count(), g.edge_count());
        assert_eq!(g2.container_count(), 1);

        // Handles created before the round-trip still resolve to their data.
        let na = g2.node(a).expect("live node id survives round-trip");
        assert_eq!(na.pos, Vec2::new(1.0, 2.0));
        assert!((na.radius - 10.0).abs() < f32::EPSILON);
        assert_eq!(na.label.as_ref().unwrap().text, "a");
        assert_eq!(na.parent, Some(group), "container membership persisted");
        assert!(g2.node(b).unwrap().locked, "lock flag persisted");
        assert_eq!(na.degree(), g.node(a).unwrap().degree());
        assert!(
            (g2.edge(e1).unwrap().parallel_lane() - g.edge(e1).unwrap().parallel_lane()).abs()
                < f32::EPSILON,
            "parallel-edge lanes preserved"
        );
        assert!(!g2.edge(e1).unwrap().directed, "undirected flag persisted");
        assert!(g2.edge(e2).unwrap().directed, "directed flag persisted");
        assert!(
            (g2.container(group).unwrap().padding - 7.0).abs() < f32::EPSILON,
            "container padding persisted"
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
        assert_eq!(g2.container_count(), 0);
    }

    /// A graph serialized before containers / directed edges existed — its
    /// JSON lacks the new node/edge/graph fields — still deserializes, thanks
    /// to `#[serde(default)]`, and comes back as a plain undirected graph.
    #[test]
    fn legacy_graph_without_new_fields_still_loads() {
        let mut g = Graph::new();
        let a = g.add_node(Node::new(Vec2::new(1.0, 1.0)));
        let b = g.add_node(Node::new(Vec2::new(2.0, 2.0)));
        g.add_edge(a, b);
        let json = serde_json::to_string(&g).unwrap();

        // Strip every field added by this feature, mimicking an older save.
        let legacy = json
            .replace(",\"parent\":null", "")
            .replace(",\"directed\":false", "")
            .replace(",\"containers\":[],\"container_free\":[]", "")
            .replace(",\"container_count\":0", "");
        assert!(!legacy.contains("directed"), "test should strip the fields");

        let g2: Graph = serde_json::from_str(&legacy).expect("legacy graph still loads");
        assert_eq!(g2.node_count(), 2);
        assert_eq!(g2.edge_count(), 1);
        assert_eq!(g2.container_count(), 0);
        assert!(!g2.edge(g2.edge_ids().next().unwrap()).unwrap().directed);
        assert_eq!(g2.node(a).unwrap().parent, None);
    }
}
