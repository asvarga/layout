//! The live layout engine: forces, integration, cooling, and the budgeted
//! scheduler.
//!
//! # The force model
//!
//! A blend of the two best-studied force-directed schemes:
//!
//! - **Repulsion** between every node pair, `k_r · m_a · m_b / d` (`ForceAtlas2`'s
//!   degree-weighted linear repulsion), approximated in O(n·log n) with a
//!   Barnes–Hut quadtree ([`crate::quadtree`]). Short range is exact, and an
//!   extra separation force kicks in when discs overlap.
//! - **Springs** along edges, `k_s · (d − L)` toward an ideal length `L`
//!   (Fruchterman–Reingold style; more intuitive to tune than FA2's pure
//!   attraction).
//! - **Gravity**: a spring pulling each node toward the center, so the layout
//!   has a compact, stable equilibrium and keeps disconnected components from
//!   drifting apart. It's linear in distance (fading to nothing at the center,
//!   to avoid jitter there); unlike a constant-magnitude pull it holds node
//!   density roughly constant as the graph grows, instead of letting the graph
//!   balloon — and re-annealing a settled layout returns it to the same size
//!   rather than spreading it further apart.
//!
//! Integration is semi-implicit Euler with velocity damping, à la d3-force:
//! forces are scaled by a global *alpha* that decays each round, so the layout
//! starts hot and organically anneals to stillness. Interaction (dragging,
//! graph edits) re-raises alpha and the simulation wakes back up.
//!
//! # Budgeted, fair stepping
//!
//! [`Layout::step`] takes a [`Budget`]. A *round* is one sweep over every
//! node, then every edge. The scheduler keeps a cursor into the round and
//! processes as many elements as the budget allows, resuming where it left
//! off on the next call. Every element is therefore updated **exactly once
//! per round** no matter how small the per-frame budget is — fairness is by
//! construction, and frame rate stays fixed while convergence slows down
//! gracefully.
//!
//! The quadtrees are rebuilt once per round and hold a snapshot of positions;
//! mid-round the snapshot is at most one round stale, which Barnes–Hut (an
//! approximation to begin with) absorbs without visible artifacts.
//!
//! # Edges and labels are physics too
//!
//! Each edge owns a *waypoint* — the point its curve passes through halfway.
//! The waypoint is a light body: a spring pulls it to the segment midpoint
//! (so unobstructed edges are straight), nearby non-endpoint nodes push it
//! away (so edges bend around obstacles instead of tunneling under them), and
//! parallel edges are fanned into distinct lanes. This follows Dwyer et al.,
//! "Integrating Edge Routing into Force-Directed Layout" (GD 2006).
//!
//! Labels are rectangles tethered to their owner. A spring holds them at a
//! preferred offset; overlap forces push them off other labels, nodes, and
//! edge waypoints (cf. Yifan Hu, "Visualizing Graphs with Node and Edge
//! Labels", 2009). Locked nodes keep their labels live — occlusion avoidance
//! never sleeps while the layout is awake. Label physics dominates the
//! per-round cost on a fully labeled large graph, so it can be switched off
//! wholesale via [`LayoutParams::simulate_labels`] — frontends should clear
//! it whenever labels are too small to read at the current zoom, and call
//! [`Layout::wake`] on re-enabling so labels frozen mid-overlap resolve.
//!
//! # Parallelism (optional)
//!
//! With the `parallel` cargo feature, the force passes fan out across threads
//! via rayon: forces for a range of elements are computed concurrently against
//! the immutable start-of-range state, then applied. That turns the sweep from
//! Gauss–Seidel (serial builds: each element sees earlier elements' fresh
//! positions through its springs) into Jacobi within a range — a difference
//! the annealed integrator absorbs the same way it absorbs the one-round-stale
//! quadtree snapshot. The default build stays dependency-free.

use std::time::{Duration, Instant};

use crate::graph::{Direction, Graph, Label};
use crate::math::Vec2;
use crate::quadtree::{Body, ForceSource, QuadTree};

/// Tunable physics parameters. The defaults are calibrated for node radii
/// around 8 world units; everything scales with `ideal_edge_length`.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct LayoutParams {
    /// Pairwise repulsion strength (`k_r` in `k_r·m_a·m_b/d`).
    pub repulsion: f32,
    /// Spring stiffness along edges (`k_s` in `k_s·(d−L)`).
    pub spring_stiffness: f32,
    /// Ideal edge length `L` in world units.
    pub ideal_edge_length: f32,
    /// Strength of the spring pulling each node toward `center` (per unit of
    /// `ideal_edge_length` away). Linear in distance, so the layout keeps a
    /// compact, stable size instead of ballooning.
    pub gravity: f32,
    /// Where gravity pulls to.
    pub center: Vec2,
    /// Fraction of velocity retained per round (0..1). Lower = more viscous.
    pub damping: f32,
    /// Barnes–Hut accuracy: cells with `width/dist < theta` are aggregated.
    /// 0 = exact O(n²); 0.9 is a good speed/quality trade-off.
    pub theta: f32,
    /// Hard cap on per-round displacement, for stability.
    pub max_speed: f32,
    /// Extra clearance kept between node discs.
    pub collision_padding: f32,
    /// Strength of the short-range separation force when discs overlap.
    pub overlap_strength: f32,
    /// Spring pulling an edge waypoint to its resting position.
    pub edge_stiffness: f32,
    /// How far edge curves keep from non-endpoint node discs.
    pub edge_clearance: f32,
    /// Strength of the node → edge-waypoint avoidance force.
    pub edge_node_repulsion: f32,
    /// Lane spacing for parallel (same-endpoints) edges.
    pub parallel_edge_spacing: f32,
    /// Spring holding a label at its preferred offset.
    pub label_tether: f32,
    /// Strength of label ↔ label/node/edge separation forces.
    pub label_repulsion: f32,
    /// Gap between a node disc and its label's preferred position.
    pub label_gap: f32,
    /// How far a label may stray from its preferred offset.
    pub label_max_offset: f32,
    /// Master switch for label physics (tether + occlusion avoidance).
    /// Roughly two thirds of the per-round cost on a fully labeled large
    /// graph, and pure waste while labels are too small to read — frontends
    /// should clear this when labels aren't legible at the current zoom.
    /// After re-enabling, call [`Layout::wake`] so labels that froze
    /// mid-overlap resolve.
    pub simulate_labels: bool,
    /// Global flow direction for directed edges: `Some(dir)` biases every
    /// [directed edge](crate::Edge::directed) so its target sits `dir`-ward of
    /// its source (à la Graphviz `rankdir`). `None` disables the bias — an
    /// undirected layout. Undirected edges never feel it.
    #[cfg_attr(feature = "serde", serde(default))]
    pub flow: Option<Direction>,
    /// Strength of the directed-edge flow bias (only used when `flow` is set).
    #[cfg_attr(feature = "serde", serde(default = "default_flow_strength"))]
    pub flow_strength: f32,
    /// How strongly a container's member nodes are drawn toward its center, so
    /// clusters stay compact. 0 disables clustering cohesion.
    #[cfg_attr(feature = "serde", serde(default = "default_cluster_cohesion"))]
    pub cluster_cohesion: f32,
    /// How strongly overlapping sibling containers push apart, so nested boxes
    /// stay legible. 0 lets containers overlap freely.
    #[cfg_attr(feature = "serde", serde(default = "default_cluster_separation"))]
    pub cluster_separation: f32,
    /// Per-round decay of alpha toward its target (0..1).
    pub alpha_decay: f32,
    /// Below this alpha the simulation is considered settled and sleeps.
    pub alpha_min: f32,
}

#[cfg(feature = "serde")]
fn default_flow_strength() -> f32 {
    0.15
}

#[cfg(feature = "serde")]
fn default_cluster_cohesion() -> f32 {
    0.02
}

#[cfg(feature = "serde")]
fn default_cluster_separation() -> f32 {
    0.5
}

impl Default for LayoutParams {
    fn default() -> Self {
        Self {
            repulsion: 50.0,
            spring_stiffness: 0.15,
            ideal_edge_length: 60.0,
            gravity: 0.6,
            center: Vec2::ZERO,
            damping: 0.6,
            theta: 0.9,
            max_speed: 20.0,
            collision_padding: 4.0,
            overlap_strength: 3.0,
            edge_stiffness: 0.2,
            edge_clearance: 10.0,
            edge_node_repulsion: 0.6,
            parallel_edge_spacing: 14.0,
            label_tether: 0.08,
            label_repulsion: 0.2,
            label_gap: 5.0,
            label_max_offset: 80.0,
            simulate_labels: true,
            flow: None,
            flow_strength: 0.15,
            cluster_cohesion: 0.02,
            cluster_separation: 0.5,
            alpha_decay: 0.02,
            alpha_min: 0.005,
        }
    }
}

/// How much work one [`Layout::step`] call may do.
#[derive(Clone, Copy, Debug)]
pub enum Budget {
    /// One full round: every node and edge updated exactly once.
    FullRound,
    /// Up to this many element slots, resuming next call. Fairness holds:
    /// the cursor carries over, so every element is visited once per round.
    Elements(usize),
    /// Up to this much wall-clock time (checked between small chunks).
    /// Uses [`std::time::Instant`] — on `wasm32-unknown-unknown` use
    /// [`Budget::Elements`] instead.
    Time(Duration),
}

/// What a [`Layout::step`] call did.
#[derive(Clone, Copy, Debug, Default)]
pub struct StepStats {
    /// Elements (nodes + edges) processed by this call.
    pub updated: usize,
    /// Total full rounds completed since construction.
    pub rounds: u64,
    /// Current annealing temperature (1 = hot, 0 = still).
    pub alpha: f32,
    /// True if the simulation is asleep (alpha below `alpha_min`).
    pub settled: bool,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase {
    Nodes,
    Edges,
}

/// Identity of a label body in the label tree, for self-skipping.
#[derive(Clone, Copy, PartialEq, Eq)]
enum LabelOwner {
    NodeLabel(u32),
    EdgeLabel(u32),
    /// An edge waypoint (a point on the curve labels should avoid covering).
    EdgePoint(u32),
}

struct LabelInfo {
    owner: LabelOwner,
    half: Vec2,
}

struct LabelField {
    tree: QuadTree,
    infos: Vec<LabelInfo>,
    /// Largest half-diagonal among label rects; pads broad-phase queries.
    max_reach: f32,
}

/// Forces for one node slot, handed from the read-only compute pass to the
/// mutating apply pass (the split that lets computes run in parallel).
struct NodeUpdate {
    /// Net force on the disc; `None` for a locked node.
    force: Option<Vec2>,
    /// Net force on the node's label, when label physics is on.
    label_force: Option<Vec2>,
}

/// Forces for one edge slot (see [`NodeUpdate`]).
struct EdgeUpdate {
    /// Net force on the waypoint.
    force: Vec2,
    /// Net force on the edge's label, when label physics is on.
    label_force: Option<Vec2>,
}

/// Per-round, per-container scratch the node compute pass reads. Rebuilt at
/// each round start alongside the quadtrees, so container forces stay
/// consistent for the whole round (like the Barnes–Hut snapshot) and remain
/// safe to read from the parallel compute pass.
#[derive(Clone, Copy, Default)]
struct ContainerScratch {
    /// Center of the container's box (cohesion attractor).
    center: Vec2,
    /// Translation from sibling-overlap separation, applied to every member.
    sep_force: Vec2,
    /// Parent container slot, for walking a node's ancestor chain.
    parent_slot: Option<usize>,
    has_content: bool,
}

/// The engine: owns the graph, the parameters, and all simulation state.
pub struct Layout {
    pub graph: Graph,
    pub params: LayoutParams,
    alpha: f32,
    alpha_target: f32,
    phase: Phase,
    cursor: usize,
    rounds: u64,
    node_tree: QuadTree,
    labels: LabelField,
    /// Indexed by container slot; see [`ContainerScratch`].
    container_scratch: Vec<ContainerScratch>,
}

/// Elements per chunk between budget checks. Larger when the force passes run
/// in parallel, so each fan-out has enough work to amortize the dispatch.
const CHUNK: usize = if cfg!(feature = "parallel") {
    1024
} else {
    256
};

/// Minimum elements per rayon task: below this, splitting further costs more
/// in scheduling than it buys in parallelism.
#[cfg(feature = "parallel")]
const PAR_MIN_LEN: usize = 32;

impl Default for Layout {
    fn default() -> Self {
        Self::new()
    }
}

impl Layout {
    #[must_use]
    pub fn new() -> Self {
        Self::with_params(LayoutParams::default())
    }

    #[must_use]
    pub fn with_params(params: LayoutParams) -> Self {
        Self {
            graph: Graph::new(),
            params,
            alpha: 1.0,
            alpha_target: 0.0,
            phase: Phase::Nodes,
            cursor: 0,
            rounds: 0,
            node_tree: QuadTree::default(),
            labels: LabelField {
                tree: QuadTree::default(),
                infos: Vec::new(),
                max_reach: 0.0,
            },
            container_scratch: Vec::new(),
        }
    }

    /// Current annealing temperature.
    #[must_use]
    pub fn alpha(&self) -> f32 {
        self.alpha
    }

    /// True if the simulation is asleep. A settled layout costs nothing:
    /// frontends can stop requesting repaints until something reheats it.
    #[must_use]
    pub fn is_settled(&self) -> bool {
        self.alpha < self.params.alpha_min && self.alpha_target < self.params.alpha_min
    }

    /// Re-anneal from full temperature. Call after structural changes
    /// (adding/removing nodes or edges) or big parameter changes.
    pub fn reheat(&mut self) {
        self.alpha = 1.0;
    }

    /// Gently re-anneal: raise alpha to at least `alpha` (clamped to 0..=1)
    /// without the full blast of [`Self::reheat`]. Use for small disturbances
    /// — e.g. re-enabling [`LayoutParams::simulate_labels`] so labels that
    /// froze mid-overlap can resolve without upheaving the whole layout.
    pub fn wake(&mut self, alpha: f32) {
        self.alpha = self.alpha.max(alpha.clamp(0.0, 1.0));
    }

    /// Put the simulation to sleep immediately (alpha → 0), leaving every
    /// position untouched. Use it right after loading a persisted graph whose
    /// nodes are already laid out: without it the fresh engine would start hot
    /// and re-anneal, scrambling the restored positions. Any interaction —
    /// a drag, a graph edit, [`Layout::reheat`], or [`Layout::set_interacting`]
    /// — wakes it back up.
    pub fn cool(&mut self) {
        self.alpha = 0.0;
        self.alpha_target = 0.0;
    }

    /// Keep the simulation warm while the user interacts (e.g. drags a
    /// node): `true` holds alpha at a simmer, `false` lets it cool again.
    pub fn set_interacting(&mut self, interacting: bool) {
        if interacting {
            self.alpha_target = 0.3;
            self.alpha = self.alpha.max(0.3);
        } else {
            self.alpha_target = 0.0;
        }
    }

    /// Axis-aligned bounds of all node discs, if any nodes exist.
    #[must_use]
    pub fn bounding_box(&self) -> Option<(Vec2, Vec2)> {
        let mut ids = self.graph.node_ids();
        let first = self.graph.node(ids.next()?)?;
        let mut min = first.pos - Vec2::new(first.radius, first.radius);
        let mut max = first.pos + Vec2::new(first.radius, first.radius);
        for id in ids {
            if let Some(n) = self.graph.node(id) {
                let r = Vec2::new(n.radius, n.radius);
                min = min.min_components(n.pos - r);
                max = max.max_components(n.pos + r);
            }
        }
        Some((min, max))
    }

    /// Advance the simulation by up to `budget` worth of work.
    ///
    /// Call once per frame with a time budget for a fixed-fps live layout;
    /// call with [`Budget::FullRound`] in a loop for offline convergence.
    pub fn step(&mut self, budget: Budget) -> StepStats {
        let total_slots = self.graph.node_slot_count() + self.graph.edge_slot_count();
        let mut stats = StepStats {
            updated: 0,
            rounds: self.rounds,
            alpha: self.alpha,
            settled: self.is_settled(),
        };
        if stats.settled || total_slots == 0 || self.graph.node_count() == 0 {
            return stats;
        }

        // `Instant::now` aborts at runtime on `wasm32-unknown-unknown`, so only
        // sample the clock when the budget actually consults it — this is what
        // makes `FullRound`/`Elements` safe on wasm, as [`Budget`] promises.
        let started = matches!(budget, Budget::Time(_)).then(Instant::now);
        let slot_budget = match budget {
            Budget::FullRound => total_slots,
            Budget::Elements(n) => n.max(1),
            Budget::Time(_) => usize::MAX,
        };

        let mut processed = 0;
        while processed < slot_budget {
            let chunk = CHUNK.min(slot_budget - processed);
            processed += self.process_chunk(chunk);
            if self.is_settled() {
                break;
            }
            if let (Budget::Time(limit), Some(started)) = (budget, started) {
                if started.elapsed() >= limit {
                    break;
                }
            }
        }

        stats.updated = processed;
        stats.rounds = self.rounds;
        stats.alpha = self.alpha;
        stats.settled = self.is_settled();
        stats
    }

    /// Process up to `max` element slots from the cursor, handling phase and
    /// round transitions. Returns slots consumed (at least 1 unless empty).
    fn process_chunk(&mut self, max: usize) -> usize {
        let mut consumed = 0;
        while consumed < max {
            match self.phase {
                Phase::Nodes => {
                    if self.cursor == 0 {
                        self.rebuild_trees();
                    }
                    let end = self.graph.node_slot_count();
                    if self.cursor >= end {
                        self.phase = Phase::Edges;
                        self.cursor = 0;
                        continue;
                    }
                    let stop = end.min(self.cursor + (max - consumed));
                    self.update_node_range(self.cursor..stop);
                    consumed += stop - self.cursor;
                    self.cursor = stop;
                    // Transition eagerly so round accounting is exact even
                    // when the budget runs out on the last slot.
                    if self.cursor >= end {
                        self.phase = Phase::Edges;
                        self.cursor = 0;
                        if self.graph.edge_slot_count() == 0 {
                            self.finish_round();
                            if self.is_settled() {
                                break;
                            }
                        }
                    }
                }
                Phase::Edges => {
                    let end = self.graph.edge_slot_count();
                    if self.cursor >= end {
                        self.finish_round();
                        if self.is_settled() {
                            break;
                        }
                        continue;
                    }
                    let stop = end.min(self.cursor + (max - consumed));
                    self.update_edge_range(self.cursor..stop);
                    consumed += stop - self.cursor;
                    self.cursor = stop;
                    if self.cursor >= end {
                        self.finish_round();
                        if self.is_settled() {
                            break;
                        }
                    }
                }
            }
            // A graph with slots but nothing occupied would spin: bail once a
            // wrap consumed nothing.
            if consumed == 0 && self.phase == Phase::Nodes && self.cursor == 0 {
                break;
            }
        }
        consumed
    }

    fn finish_round(&mut self) {
        self.rounds += 1;
        self.alpha += (self.alpha_target - self.alpha) * self.params.alpha_decay;
        self.phase = Phase::Nodes;
        self.cursor = 0;
    }

    /// Snapshot positions into the Barnes–Hut tree and the label field.
    /// Done once per round; queries during the round read this snapshot.
    fn rebuild_trees(&mut self) {
        let mut bodies = Vec::with_capacity(self.graph.node_count());
        for i in 0..self.graph.node_slot_count() {
            if let Some(n) = self.graph.node_at_slot(i) {
                bodies.push(Body {
                    pos: n.pos,
                    mass: n.mass(),
                    radius: n.radius,
                    id: i as u32,
                });
            }
        }
        self.node_tree = QuadTree::build(bodies);

        // Container geometry + forces refresh every round, independent of label
        // physics, so cluster boxes stay accurate even with labels off.
        self.rebuild_container_scratch();

        // The label field only exists to push labels around: skip building it
        // (edge waypoints included) when label physics is off or the graph has
        // no labels at all.
        let any_labels = (0..self.graph.node_slot_count())
            .filter_map(|i| self.graph.node_at_slot(i))
            .any(|n| n.label.is_some())
            || (0..self.graph.edge_slot_count())
                .filter_map(|j| self.graph.edge_at_slot(j))
                .any(|e| e.label.is_some());
        if !(self.params.simulate_labels && any_labels) {
            self.labels = LabelField {
                tree: QuadTree::default(),
                infos: Vec::new(),
                max_reach: 0.0,
            };
            return;
        }

        let mut infos = Vec::new();
        let mut label_bodies = Vec::new();
        let mut max_reach = 0.0f32;
        let mut push = |infos: &mut Vec<LabelInfo>,
                        bodies: &mut Vec<Body>,
                        owner: LabelOwner,
                        pos: Vec2,
                        half: Vec2| {
            let id = infos.len() as u32;
            let reach = half.length();
            max_reach = max_reach.max(reach);
            infos.push(LabelInfo { owner, half });
            bodies.push(Body {
                pos,
                mass: 1.0,
                radius: reach,
                id,
            });
        };
        for i in 0..self.graph.node_slot_count() {
            if let Some(n) = self.graph.node_at_slot(i) {
                if let Some(label) = &n.label {
                    push(
                        &mut infos,
                        &mut label_bodies,
                        LabelOwner::NodeLabel(i as u32),
                        n.pos + label.offset,
                        label.size / 2.0,
                    );
                }
            }
        }
        for j in 0..self.graph.edge_slot_count() {
            if let Some(e) = self.graph.edge_at_slot(j) {
                push(
                    &mut infos,
                    &mut label_bodies,
                    LabelOwner::EdgePoint(j as u32),
                    e.waypoint,
                    Vec2::new(2.0, 2.0),
                );
                if let Some(label) = &e.label {
                    push(
                        &mut infos,
                        &mut label_bodies,
                        LabelOwner::EdgeLabel(j as u32),
                        e.waypoint + label.offset,
                        label.size / 2.0,
                    );
                }
            }
        }
        self.labels = LabelField {
            tree: QuadTree::build(label_bodies),
            infos,
            max_reach,
        };
    }

    /// Refresh container bounds and the per-container scratch (centers, parent
    /// links, and the sibling-separation translation). Runs once per round.
    fn rebuild_container_scratch(&mut self) {
        let cn = self.graph.container_slot_count();
        self.container_scratch.clear();
        if cn == 0 {
            return;
        }
        self.graph.recompute_container_bounds();

        let mut scratch = vec![ContainerScratch::default(); cn];
        for (i, s) in scratch.iter_mut().enumerate() {
            if let Some(c) = self.graph.container_at_slot(i) {
                if c.has_content() {
                    s.has_content = true;
                    s.center = c.center();
                    s.parent_slot = c.parent().and_then(|p| self.graph.container_slot_of(p));
                }
            }
        }

        // Push overlapping *sibling* containers apart (same parent, both
        // non-empty). O(k²) over containers — fine for the tens of clusters a
        // graph typically has. The push is stored as a per-container force and
        // applied to every member during the node pass, so the whole cluster
        // slides together.
        let sep = self.params.cluster_separation;
        if sep > 0.0 {
            let live: Vec<usize> = (0..cn).filter(|&i| scratch[i].has_content).collect();
            for a in 0..live.len() {
                for b in (a + 1)..live.len() {
                    let (i, j) = (live[a], live[b]);
                    if scratch[i].parent_slot != scratch[j].parent_slot {
                        continue; // Only siblings separate; a child sits inside its parent.
                    }
                    let (imin, imax) = self.graph.container_at_slot(i).unwrap().bounds();
                    let (jmin, jmax) = self.graph.container_at_slot(j).unwrap().bounds();
                    let push = rect_separation(
                        (imin + imax) / 2.0,
                        (imax - imin) / 2.0,
                        (jmin + jmax) / 2.0,
                        (jmax - jmin) / 2.0,
                        0.0,
                    );
                    if let Some(push) = push {
                        let f = push * (sep * 0.5);
                        scratch[i].sep_force += f;
                        scratch[j].sep_force -= f;
                    }
                }
            }
        }

        self.container_scratch = scratch;
    }

    /// Accumulated container force on a node at `pos` whose ancestor container
    /// chain starts at slot `start`: cohesion toward each ancestor's center
    /// (weaker higher up) plus each ancestor's separation translation (full
    /// weight, so nested clusters move rigidly with their parents).
    fn container_force(&self, pos: Vec2, start: Option<usize>) -> Vec2 {
        let mut force = Vec2::ZERO;
        let mut cur = start;
        let mut level = 0i32;
        let mut guard = 0;
        while let Some(ci) = cur {
            let Some(sc) = self.container_scratch.get(ci) else {
                break;
            };
            if sc.has_content {
                let weight = self.params.cluster_cohesion * 0.5f32.powi(level);
                force += (sc.center - pos) * weight;
                force += sc.sep_force;
            }
            cur = sc.parent_slot;
            level += 1;
            guard += 1;
            if guard > 64 {
                break;
            }
        }
        force
    }

    /// Update a contiguous range of node slots.
    ///
    /// Serial builds sweep in order; with the `parallel` feature the forces
    /// for the whole range are computed concurrently from start-of-range
    /// state, then applied (see the module docs on Jacobi vs Gauss–Seidel).
    fn update_node_range(&mut self, range: std::ops::Range<usize>) {
        #[cfg(feature = "parallel")]
        {
            use rayon::prelude::*;
            let this: &Self = self;
            let updates: Vec<(usize, NodeUpdate)> = range
                .into_par_iter()
                .with_min_len(PAR_MIN_LEN)
                .filter_map(|i| this.compute_node_update(i).map(|u| (i, u)))
                .collect();
            for (i, update) in &updates {
                self.apply_node_update(*i, update);
            }
        }
        #[cfg(not(feature = "parallel"))]
        for i in range {
            if let Some(update) = self.compute_node_update(i) {
                self.apply_node_update(i, &update);
            }
        }
    }

    /// Update a contiguous range of edge slots (same scheme as
    /// [`Self::update_node_range`]).
    fn update_edge_range(&mut self, range: std::ops::Range<usize>) {
        #[cfg(feature = "parallel")]
        {
            use rayon::prelude::*;
            let this: &Self = self;
            let updates: Vec<(usize, EdgeUpdate)> = range
                .into_par_iter()
                .with_min_len(PAR_MIN_LEN)
                .filter_map(|j| this.compute_edge_update(j).map(|u| (j, u)))
                .collect();
            for (j, update) in &updates {
                self.apply_edge_update(*j, update);
            }
        }
        #[cfg(not(feature = "parallel"))]
        for j in range {
            if let Some(update) = self.compute_edge_update(j) {
                self.apply_edge_update(j, &update);
            }
        }
    }

    /// The read-only half of a node update: every force, no mutation.
    fn compute_node_update(&self, slot: usize) -> Option<NodeUpdate> {
        let node = self.graph.node_at_slot(slot)?;
        let (pos, radius, mass, locked) = (node.pos, node.radius, node.mass(), node.locked);
        let parent = node.parent;
        let params = &self.params;

        let force = if locked {
            None
        } else {
            let mut force = Vec2::ZERO;

            // Repulsion (+ exact short-range separation) via Barnes–Hut.
            self.node_tree
                .for_each_force_source(pos, params.theta, |src| {
                    let (src_pos, src_mass, contact) = match src {
                        ForceSource::Aggregate {
                            center_of_mass,
                            mass,
                        } => (center_of_mass, mass, None),
                        ForceSource::Body(b) => {
                            if b.id as usize == slot {
                                return;
                            }
                            (b.pos, b.mass, Some(b.radius))
                        }
                    };
                    let delta = pos - src_pos;
                    let dist = delta.length();
                    let dir = if dist > 1e-4 {
                        delta / dist
                    } else {
                        jitter_dir(slot as u64, self.rounds)
                    };
                    let dist = dist.max(1e-2);
                    force += dir * (params.repulsion * mass * src_mass / dist);
                    if let Some(r_other) = contact {
                        let clearance = radius + r_other + params.collision_padding;
                        if dist < clearance {
                            force += dir * (params.overlap_strength * (clearance - dist));
                        }
                    }
                });

            // Springs along incident edges.
            for &edge_id in self.graph.adjacency_at_slot(slot) {
                let Some(edge) = self.graph.edge(edge_id) else {
                    continue;
                };
                let other = if edge.a.index() as usize == slot {
                    edge.b
                } else {
                    edge.a
                };
                if other.index() as usize == slot {
                    continue; // Self-loop: no spring.
                }
                let Some(other_node) = self.graph.node(other) else {
                    continue;
                };
                let delta = other_node.pos - pos;
                let dist = delta.length();
                if dist > 1e-4 {
                    force += delta / dist
                        * (params.spring_stiffness * (dist - params.ideal_edge_length));
                }

                // Directional flow: bias a directed edge so its target sits one
                // edge length `dir`-ward of its source. Enforced only along the
                // flow axis; the isotropic spring/repulsion handle the spread
                // perpendicular to it. Undirected edges skip this entirely.
                if edge.directed {
                    if let Some(dir) = params.flow {
                        let d = dir.unit();
                        let this_is_source = edge.a.index() as usize == slot;
                        // Where `other` should sit along `d`, relative to us.
                        let want = if this_is_source {
                            params.ideal_edge_length
                        } else {
                            -params.ideal_edge_length
                        };
                        let along = delta.dot(d);
                        force += d * (params.flow_strength * (along - want));
                    }
                }
            }

            // Gravity: a linear spring toward `center`. A constant-magnitude
            // pull (the FA2 choice) balances the 1/d repulsion only at a
            // radius that grows with the node count, so the graph balloons and
            // every re-anneal spreads a settled layout further apart (#7). A
            // spring gives a compact equilibrium that re-heating returns to
            // unchanged, and holds node density roughly constant as the graph
            // grows (layout radius ~ sqrt(n)). Its pull still fades to nothing
            // at the center, so nodes there don't jitter.
            force += (params.center - pos) * (params.gravity * mass / params.ideal_edge_length);

            // Container cohesion + sibling separation, summed over the node's
            // ancestor container chain (a no-op for an unparented node).
            let start = parent.and_then(|c| self.graph.container_slot_of(c));
            force += self.container_force(pos, start);

            Some(force)
        };

        // The label simulates even when its node is locked.
        let label_force = if params.simulate_labels {
            node.label.as_ref().map(|label| {
                let preferred = Vec2::new(radius + params.label_gap + label.size.x / 2.0, 0.0);
                self.label_force(
                    pos,
                    label,
                    preferred,
                    LabelOwner::NodeLabel(slot as u32),
                    &[slot],
                )
            })
        } else {
            None
        };

        Some(NodeUpdate { force, label_force })
    }

    /// The mutating half of a node update: integrate the forces.
    fn apply_node_update(&mut self, slot: usize, update: &NodeUpdate) {
        let (alpha, rounds) = (self.alpha, self.rounds);
        let Some(node) = self.graph.node_at_slot_mut(slot) else {
            return;
        };
        if let Some(force) = update.force {
            let mass = node.mass();
            node.vel = ((node.vel + force * (alpha / mass)) * self.params.damping)
                .clamped_length(self.params.max_speed);
            node.pos += node.vel;
            if !node.pos.is_finite() {
                node.pos = jitter_dir(slot as u64, rounds) * 10.0;
                node.vel = Vec2::ZERO;
            }
        }
        if let Some(force) = update.label_force {
            let radius = node.radius;
            if let Some(label) = node.label.as_mut() {
                let preferred = Vec2::new(radius + self.params.label_gap + label.size.x / 2.0, 0.0);
                Self::integrate_label(label, preferred, force, alpha, &self.params);
            }
        }
    }

    /// The read-only half of an edge update: every force, no mutation.
    fn compute_edge_update(&self, slot: usize) -> Option<EdgeUpdate> {
        let edge = self.graph.edge_at_slot(slot)?;
        let (a, b, lane) = (edge.a, edge.b, edge.parallel_lane());
        let waypoint = edge.waypoint;
        let (na, nb) = (self.graph.node(a)?, self.graph.node(b)?);
        let (pa, pb, ra) = (na.pos, nb.pos, na.radius);
        let params = &self.params;

        // Resting position: the midpoint, offset sideways into this edge's
        // lane when several edges share the endpoints. Self-loops rest above
        // their node instead.
        let target = if a == b {
            pa + Vec2::new(0.0, -(ra * 3.0 + lane * params.parallel_edge_spacing))
        } else {
            let mid = (pa + pb) / 2.0;
            let axis = (pb - pa).normalized_or_zero().perp();
            mid + axis * (lane * params.parallel_edge_spacing)
        };
        let mut force = (target - waypoint) * params.edge_stiffness;

        // Push the waypoint out of any non-endpoint node's clearance zone so
        // the curve bends around obstacles.
        let search = self.graph.max_radius() + params.edge_clearance;
        let (ai, bi) = (a.index(), b.index());
        self.node_tree.for_each_in_circle(waypoint, search, |body| {
            if body.id == ai || body.id == bi {
                return;
            }
            let delta = waypoint - body.pos;
            let dist = delta.length();
            let clearance = body.radius + params.edge_clearance;
            if dist < clearance {
                let dir = if dist > 1e-4 {
                    delta / dist
                } else {
                    jitter_dir(slot as u64 + 7, self.rounds)
                };
                force += dir * (params.edge_node_repulsion * (clearance - dist));
            }
        });

        // Edge label: tethered just off the curve's midpoint, on the side the
        // waypoint currently bulges (or above, for a straight edge).
        let label_force = if params.simulate_labels {
            edge.label.as_ref().map(|label| {
                let (axis, side) = edge_label_side(pa, pb, waypoint);
                let preferred = axis * side * (label.size.y / 2.0 + params.label_gap + 2.0);
                self.label_force(
                    waypoint,
                    label,
                    preferred,
                    LabelOwner::EdgeLabel(slot as u32),
                    &[a.index() as usize, b.index() as usize],
                )
            })
        } else {
            None
        };

        Some(EdgeUpdate { force, label_force })
    }

    /// The mutating half of an edge update: integrate the forces.
    fn apply_edge_update(&mut self, slot: usize, update: &EdgeUpdate) {
        let alpha = self.alpha;
        let Some(edge) = self.graph.edge_at_slot(slot) else {
            return;
        };
        let (a, b) = (edge.a, edge.b);
        let (Some(na), Some(nb)) = (self.graph.node(a), self.graph.node(b)) else {
            return;
        };
        let (pa, pb) = (na.pos, nb.pos);

        let edge = self.graph.edge_at_slot_mut(slot).unwrap();
        edge.waypoint_vel = ((edge.waypoint_vel + update.force * alpha) * self.params.damping)
            .clamped_length(self.params.max_speed);
        edge.waypoint += edge.waypoint_vel;
        if !edge.waypoint.is_finite() {
            edge.waypoint = (pa + pb) / 2.0;
            edge.waypoint_vel = Vec2::ZERO;
        }

        if let Some(force) = update.label_force {
            let (axis, side) = edge_label_side(pa, pb, edge.waypoint);
            if let Some(label) = edge.label.as_mut() {
                let preferred = axis * side * (label.size.y / 2.0 + self.params.label_gap + 2.0);
                Self::integrate_label(label, preferred, force, alpha, &self.params);
            }
        }
    }

    /// Forces on a label rectangle: tether to its preferred offset, plus
    /// separation from node discs, other labels, and edge waypoints.
    fn label_force(
        &self,
        anchor: Vec2,
        label: &Label,
        preferred: Vec2,
        owner: LabelOwner,
        skip_node_slots: &[usize],
    ) -> Vec2 {
        let params = &self.params;
        let center = anchor + label.offset;
        let half = label.size / 2.0;
        let mut force = (preferred - label.offset) * params.label_tether;

        // Keep clear of node discs (approximated as squares for the overlap
        // test — cheap and adequate at label scale).
        let search = half.length() + self.graph.max_radius() + params.label_gap;
        self.node_tree.for_each_in_circle(center, search, |body| {
            if skip_node_slots.contains(&(body.id as usize)) {
                return;
            }
            let disc_half = Vec2::new(body.radius, body.radius);
            if let Some(push) = rect_separation(center, half, body.pos, disc_half, params.label_gap)
            {
                force += push * params.label_repulsion;
            }
        });

        // Keep clear of other labels and of edge midpoints.
        let search = half.length() + self.labels.max_reach + params.label_gap;
        self.labels.tree.for_each_in_circle(center, search, |body| {
            let info = &self.labels.infos[body.id as usize];
            if info.owner == owner {
                return;
            }
            if let Some(push) = rect_separation(center, half, body.pos, info.half, params.label_gap)
            {
                // Both parties move, so each takes half the correction.
                force += push * (params.label_repulsion * 0.5);
            }
        });
        force
    }

    fn integrate_label(
        label: &mut Label,
        preferred: Vec2,
        force: Vec2,
        alpha: f32,
        params: &LayoutParams,
    ) {
        label.vel = ((label.vel + force * alpha) * params.damping).clamped_length(params.max_speed);
        label.offset += label.vel;
        // Leash: never stray so far the label reads as unattached.
        let excess = label.offset - preferred;
        label.offset = preferred + excess.clamped_length(params.label_max_offset);
        if !label.offset.is_finite() {
            label.offset = preferred;
            label.vel = Vec2::ZERO;
        }
    }
}

/// Which side of edge `a→b` its label should sit on: the edge's perpendicular
/// axis, and the sign of the side the waypoint currently bulges toward
/// (positive for a straight edge).
fn edge_label_side(pa: Vec2, pb: Vec2, waypoint: Vec2) -> (Vec2, f32) {
    let axis = (pb - pa).normalized_or_zero().perp();
    let side = if axis.dot(waypoint - (pa + pb) / 2.0) >= 0.0 {
        1.0
    } else {
        -1.0
    };
    (axis, side)
}

/// Overlap resolution between two axis-aligned rectangles (with `pad` slack):
/// the push to apply to `a`, along the axis of least overlap. `None` when
/// clear of each other.
fn rect_separation(
    center_a: Vec2,
    half_a: Vec2,
    center_b: Vec2,
    half_b: Vec2,
    pad: f32,
) -> Option<Vec2> {
    let dx = (half_a.x + half_b.x + pad) - (center_a.x - center_b.x).abs();
    let dy = (half_a.y + half_b.y + pad) - (center_a.y - center_b.y).abs();
    if dx <= 0.0 || dy <= 0.0 {
        return None;
    }
    if dx < dy {
        let sign = if center_a.x >= center_b.x { 1.0 } else { -1.0 };
        Some(Vec2::new(sign * dx, 0.0))
    } else {
        let sign = if center_a.y >= center_b.y { 1.0 } else { -1.0 };
        Some(Vec2::new(0.0, sign * dy))
    }
}

/// Deterministic pseudo-random unit vector, used to break exact ties
/// (coincident points have no repulsion direction).
fn jitter_dir(seed: u64, round: u64) -> Vec2 {
    let mut h = seed
        .wrapping_mul(0x9E37_79B9_7F4A_7C15)
        .wrapping_add(round.wrapping_mul(0xBF58_476D_1CE4_E5B9));
    h ^= h >> 31;
    let angle = (h as f32 / u64::MAX as f32) * std::f32::consts::TAU;
    Vec2::new(angle.cos(), angle.sin())
}

#[cfg(test)]
mod tests {
    use super::{Budget, Layout, LayoutParams};
    use crate::graph::{Container, Direction, Label, Node, NodeId};
    use crate::math::Vec2;

    fn settle(layout: &mut Layout, max_rounds: usize) {
        for _ in 0..max_rounds {
            if layout.step(Budget::FullRound).settled {
                break;
            }
        }
    }

    #[test]
    fn connected_pair_settles_near_ideal_length() {
        let mut layout = Layout::new();
        let a = layout.graph.add_node(Node::new(Vec2::new(-5.0, 0.0)));
        let b = layout.graph.add_node(Node::new(Vec2::new(5.0, 1.0)));
        layout.graph.add_edge(a, b);
        settle(&mut layout, 1000);

        let d = layout
            .graph
            .node(a)
            .unwrap()
            .pos
            .distance(layout.graph.node(b).unwrap().pos);
        let ideal = layout.params.ideal_edge_length;
        assert!(
            d > ideal * 0.5 && d < ideal * 2.5,
            "settled distance {d} should be near the ideal length {ideal}"
        );
    }

    #[test]
    fn disconnected_nodes_repel() {
        let mut layout = Layout::new();
        let a = layout.graph.add_node(Node::new(Vec2::new(-1.0, 0.0)));
        let b = layout.graph.add_node(Node::new(Vec2::new(1.0, 0.0)));
        settle(&mut layout, 500);
        let d = layout
            .graph
            .node(a)
            .unwrap()
            .pos
            .distance(layout.graph.node(b).unwrap().pos);
        assert!(d > 20.0, "unconnected nodes should spread apart, got {d}");
    }

    #[test]
    fn locked_nodes_do_not_move() {
        let mut layout = Layout::new();
        let pinned_at = Vec2::new(100.0, 100.0);
        let a = layout.graph.add_node(Node::new(pinned_at));
        layout.graph.node_mut(a).unwrap().locked = true;
        let b = layout.graph.add_node(Node::new(Vec2::new(105.0, 100.0)));
        layout.graph.add_edge(a, b);
        settle(&mut layout, 500);
        assert_eq!(layout.graph.node(a).unwrap().pos, pinned_at);
        assert_ne!(layout.graph.node(b).unwrap().pos, Vec2::new(105.0, 100.0));
    }

    /// The core fairness promise: with a tiny per-step budget, every node
    /// still gets integrated — nobody is starved.
    #[test]
    fn small_budgets_reach_every_element() {
        let mut layout = Layout::new();
        let n = 100;
        let ids: Vec<_> = (0..n)
            .map(|i| {
                layout.graph.add_node(Node::new(Vec2::new(
                    (i % 10) as f32 * 0.1,
                    (i / 10) as f32 * 0.1,
                )))
            })
            .collect();
        let before: Vec<Vec2> = ids
            .iter()
            .map(|&id| layout.graph.node(id).unwrap().pos)
            .collect();
        // Budget far below one round: 100 nodes, 17 slots per step.
        for _ in 0..60 {
            layout.step(Budget::Elements(17));
        }
        for (i, &id) in ids.iter().enumerate() {
            let moved = layout.graph.node(id).unwrap().pos.distance(before[i]);
            assert!(moved > 1.0, "node {i} was starved (moved {moved})");
        }
    }

    #[test]
    fn budgeted_stepping_matches_round_accounting() {
        let mut layout = Layout::new();
        for i in 0..50 {
            layout
                .graph
                .add_node(Node::new(Vec2::new(i as f32, -(i as f32))));
        }
        let total_slots = 50;
        let mut rounds_seen = 0;
        for _ in 0..total_slots {
            rounds_seen = layout.step(Budget::Elements(1)).rounds;
        }
        assert_eq!(
            rounds_seen, 1,
            "50 slots at 1 element each must complete exactly one round"
        );
    }

    #[test]
    fn simulation_settles_and_sleeps() {
        let mut layout = Layout::new();
        let a = layout.graph.add_node(Node::new(Vec2::new(-5.0, 0.0)));
        let b = layout.graph.add_node(Node::new(Vec2::new(5.0, 0.0)));
        layout.graph.add_edge(a, b);
        settle(&mut layout, 2000);
        assert!(layout.is_settled());

        let pos = layout.graph.node(a).unwrap().pos;
        let stats = layout.step(Budget::FullRound);
        assert!(stats.settled);
        assert_eq!(stats.updated, 0, "a settled layout does no work");
        assert_eq!(layout.graph.node(a).unwrap().pos, pos);

        layout.reheat();
        assert!(!layout.is_settled());
    }

    #[test]
    fn edge_waypoint_bends_around_an_obstacle() {
        let mut layout = Layout::new();
        let a = layout.graph.add_node(Node::new(Vec2::new(-60.0, 0.0)));
        let b = layout.graph.add_node(Node::new(Vec2::new(60.0, 0.0)));
        // A fat locked obstacle exactly on the segment midpoint.
        let obstacle = layout
            .graph
            .add_node(Node::new(Vec2::ZERO).with_radius(15.0));
        layout.graph.node_mut(obstacle).unwrap().locked = true;
        layout.graph.node_mut(a).unwrap().locked = true;
        layout.graph.node_mut(b).unwrap().locked = true;
        let e = layout.graph.add_edge(a, b).unwrap();

        settle(&mut layout, 1000);
        let waypoint = layout.graph.edge(e).unwrap().waypoint;
        let clearance = waypoint.distance(Vec2::ZERO);
        assert!(
            clearance > 15.0,
            "waypoint should be pushed off the obstacle disc, got {clearance}"
        );
    }

    #[test]
    fn straight_edge_stays_straight() {
        let mut layout = Layout::new();
        let a = layout.graph.add_node(Node::new(Vec2::new(-40.0, 0.0)));
        let b = layout.graph.add_node(Node::new(Vec2::new(40.0, 0.0)));
        layout.graph.node_mut(a).unwrap().locked = true;
        layout.graph.node_mut(b).unwrap().locked = true;
        let e = layout.graph.add_edge(a, b).unwrap();
        settle(&mut layout, 500);
        let waypoint = layout.graph.edge(e).unwrap().waypoint;
        assert!(
            waypoint.distance(Vec2::ZERO) < 2.0,
            "unobstructed waypoint should rest at the midpoint, got {waypoint:?}"
        );
    }

    #[test]
    fn overlapping_labels_separate() {
        let mut layout = Layout::new();
        let size = Vec2::new(40.0, 12.0);
        // Two locked nodes so close their labels must fight for space.
        let a = layout
            .graph
            .add_node(Node::new(Vec2::new(0.0, -2.0)).with_label(Label::new("alpha", size)));
        let b = layout
            .graph
            .add_node(Node::new(Vec2::new(0.0, 2.0)).with_label(Label::new("beta", size)));
        layout.graph.node_mut(a).unwrap().locked = true;
        layout.graph.node_mut(b).unwrap().locked = true;
        settle(&mut layout, 1000);

        let center = |layout: &Layout, id| {
            let n = layout.graph.node(id).unwrap();
            n.pos + n.label.as_ref().unwrap().offset
        };
        let (ca, cb) = (center(&layout, a), center(&layout, b));
        let overlap_x = size.x - (ca.x - cb.x).abs();
        let overlap_y = size.y - (ca.y - cb.y).abs();
        assert!(
            overlap_x <= 1.0 || overlap_y <= 1.0,
            "labels still overlap: {ca:?} vs {cb:?}"
        );
    }

    /// With `simulate_labels` off, labels are inert — and once re-enabled
    /// (plus a gentle wake), overlap resolution picks up where it left off.
    #[test]
    fn label_physics_can_be_gated_off_and_resumed() {
        let mut layout = Layout::new();
        let size = Vec2::new(40.0, 12.0);
        let a = layout
            .graph
            .add_node(Node::new(Vec2::new(0.0, -2.0)).with_label(Label::new("alpha", size)));
        let b = layout
            .graph
            .add_node(Node::new(Vec2::new(0.0, 2.0)).with_label(Label::new("beta", size)));
        layout.graph.node_mut(a).unwrap().locked = true;
        layout.graph.node_mut(b).unwrap().locked = true;

        layout.params.simulate_labels = false;
        settle(&mut layout, 500);
        for id in [a, b] {
            let offset = layout
                .graph
                .node(id)
                .unwrap()
                .label
                .as_ref()
                .unwrap()
                .offset;
            assert_eq!(offset, Vec2::ZERO, "gated-off label moved: {offset:?}");
        }

        layout.params.simulate_labels = true;
        layout.wake(0.3);
        assert!(!layout.is_settled(), "wake must re-arm the simulation");
        settle(&mut layout, 1000);

        let center = |layout: &Layout, id| {
            let n = layout.graph.node(id).unwrap();
            n.pos + n.label.as_ref().unwrap().offset
        };
        let (ca, cb) = (center(&layout, a), center(&layout, b));
        let overlap_x = size.x - (ca.x - cb.x).abs();
        let overlap_y = size.y - (ca.y - cb.y).abs();
        assert!(
            overlap_x <= 1.0 || overlap_y <= 1.0,
            "labels still overlap after re-enabling: {ca:?} vs {cb:?}"
        );
    }

    #[test]
    fn wake_reanneals_without_full_reheat() {
        let mut layout = Layout::new();
        let a = layout.graph.add_node(Node::new(Vec2::new(-5.0, 0.0)));
        let b = layout.graph.add_node(Node::new(Vec2::new(5.0, 0.0)));
        layout.graph.add_edge(a, b);
        settle(&mut layout, 2000);
        assert!(layout.is_settled());

        layout.wake(0.2);
        assert!(!layout.is_settled());
        assert!(
            layout.alpha() >= 0.19 && layout.alpha() < 1.0,
            "wake should simmer, not reheat: alpha = {}",
            layout.alpha()
        );
        assert!(layout.step(Budget::FullRound).updated > 0);
    }

    #[test]
    fn no_nans_on_a_pathological_graph() {
        let mut layout = Layout::with_params(LayoutParams::default());
        // Everything coincident, self-loop, parallel edges.
        let ids: Vec<_> = (0..20)
            .map(|_| layout.graph.add_node(Node::new(Vec2::ZERO)))
            .collect();
        layout.graph.add_edge(ids[0], ids[0]);
        layout.graph.add_edge(ids[0], ids[1]);
        layout.graph.add_edge(ids[0], ids[1]);
        for w in ids.windows(2) {
            layout.graph.add_edge(w[0], w[1]);
        }
        settle(&mut layout, 300);
        for id in &ids {
            let n = layout.graph.node(*id).unwrap();
            assert!(n.pos.is_finite(), "non-finite position: {:?}", n.pos);
        }
        // Coincident nodes must have separated.
        let d = layout
            .graph
            .node(ids[0])
            .unwrap()
            .pos
            .distance(layout.graph.node(ids[19]).unwrap().pos);
        assert!(d > 1.0);
    }

    /// Regression for #7: interacting must not make the graph "spread further
    /// and further apart". A settled layout has to be a stable fixed point —
    /// re-annealing it (which every drag/edit does) returns it to roughly the
    /// same size instead of ratcheting it larger each time. With the old
    /// constant-magnitude gravity this span grew without bound (~2.5x and
    /// climbing over these cycles); the linear spring holds it compact.
    #[test]
    fn reannealing_a_settled_layout_does_not_spread_it() {
        let mut layout = Layout::new();
        // A deterministic connected graph (no rand dependency): each node
        // links back to a pseudo-random earlier node, giving the sprawling,
        // sparsely-connected structure whose equilibrium the old constant
        // gravity could not contain.
        let n = 120;
        let mut rng: u64 = 0x1234_5678;
        let mut next = || {
            rng ^= rng << 13;
            rng ^= rng >> 7;
            rng ^= rng << 17;
            rng
        };
        let ids: Vec<_> = (0..n)
            .map(|i| {
                let a = i as f32 * 0.7;
                layout
                    .graph
                    .add_node(Node::new(Vec2::new(a.cos() * 40.0, a.sin() * 40.0)))
            })
            .collect();
        for i in 1..n {
            let j = (next() as usize) % i;
            layout.graph.add_edge(ids[i], ids[j]);
        }
        settle(&mut layout, 3000);

        let span = |l: &Layout| {
            let (min, max) = l.bounding_box().unwrap();
            (max - min).length()
        };
        let base = span(&layout);

        // Re-anneal from full temperature many times over, as repeated
        // interaction would. The size must stay bounded, not keep climbing.
        for _ in 0..10 {
            layout.reheat();
            settle(&mut layout, 3000);
        }
        let after = span(&layout);
        assert!(
            after < base * 1.6,
            "settled layout spread on re-annealing: {base:.0} -> {after:.0} \
             ({:.2}x); a settled layout should be a stable fixed point",
            after / base
        );
    }

    // Lock a source at the origin, connect a free target with one *directed*
    // edge, settle under `dir`, and return (target - source).
    fn settle_directed(dir: Direction) -> Vec2 {
        let mut layout = Layout::new();
        layout.params.flow = Some(dir);
        let a = layout.graph.add_node(Node::new(Vec2::ZERO));
        layout.graph.node_mut(a).unwrap().locked = true;
        // Start the target off-axis so the flow has to actively move it.
        let b = layout.graph.add_node(Node::new(Vec2::new(30.0, -30.0)));
        layout.graph.add_directed_edge(a, b);
        settle(&mut layout, 2000);
        layout.graph.node(b).unwrap().pos - layout.graph.node(a).unwrap().pos
    }

    #[test]
    fn directed_edge_flows_in_the_configured_direction() {
        // World +y is down, so "south" means the target settles below.
        let south = settle_directed(Direction::South);
        assert!(
            south.y > 20.0,
            "target should sit south of source: {south:?}"
        );
        let east = settle_directed(Direction::East);
        assert!(east.x > 20.0, "target should sit east of source: {east:?}");
        let north = settle_directed(Direction::North);
        assert!(
            north.y < -20.0,
            "target should sit north of source: {north:?}"
        );
    }

    #[test]
    fn undirected_edges_ignore_flow() {
        // Same flow, but an *undirected* edge: the bias must not apply. Start
        // the free node due east; it should stay roughly east, not swing south.
        let mut layout = Layout::new();
        layout.params.flow = Some(Direction::South);
        let a = layout.graph.add_node(Node::new(Vec2::ZERO));
        layout.graph.node_mut(a).unwrap().locked = true;
        let b = layout.graph.add_node(Node::new(Vec2::new(60.0, 0.0)));
        layout.graph.add_edge(a, b); // undirected
        settle(&mut layout, 2000);
        let d = layout.graph.node(b).unwrap().pos - layout.graph.node(a).unwrap().pos;
        assert!(d.x.abs() > 20.0, "undirected node kept its spread: {d:?}");
        assert!(
            d.y.abs() < d.x.abs(),
            "flow must not drag an undirected edge south: {d:?}"
        );
    }

    #[test]
    fn container_members_cluster_and_siblings_separate() {
        let mut layout = Layout::new();
        layout.params.cluster_cohesion = 0.1;
        layout.params.cluster_separation = 1.0;
        let c1 = layout.graph.add_container(Container::new());
        let c2 = layout.graph.add_container(Container::new());
        // Interleave both clusters' nodes tightly around the origin, so only
        // the container forces can pull them into two groups.
        let mut m1 = Vec::new();
        let mut m2 = Vec::new();
        for i in 0..6 {
            let t = i as f32;
            m1.push(
                layout.graph.add_node(
                    Node::new(Vec2::new(t.cos() * 5.0, t.sin() * 5.0)).with_container(c1),
                ),
            );
            m2.push(
                layout.graph.add_node(
                    Node::new(Vec2::new(t.sin() * 5.0, t.cos() * 5.0)).with_container(c2),
                ),
            );
        }
        settle(&mut layout, 3000);

        let centroid = |layout: &Layout, ids: &[NodeId]| {
            let mut sum = Vec2::ZERO;
            for &id in ids {
                sum += layout.graph.node(id).unwrap().pos;
            }
            sum / ids.len() as f32
        };
        let spread = |layout: &Layout, ids: &[NodeId], c: Vec2| {
            ids.iter()
                .map(|&id| layout.graph.node(id).unwrap().pos.distance(c))
                .fold(0.0, f32::max)
        };
        let c1c = centroid(&layout, &m1);
        let c2c = centroid(&layout, &m2);
        let gap = c1c.distance(c2c);
        assert!(
            gap > 40.0,
            "sibling clusters should separate, gap only {gap}"
        );
        assert!(
            spread(&layout, &m1, c1c) < gap && spread(&layout, &m2, c2c) < gap,
            "each cluster should be tighter than the gap between them"
        );
    }

    #[test]
    fn nested_container_boxes_stay_enclosed_after_settling() {
        let mut layout = Layout::new();
        let outer = layout.graph.add_container(Container::new());
        let inner = layout.graph.add_container(Container::new());
        layout.graph.set_container_parent(inner, Some(outer));
        for i in 0..4 {
            let t = i as f32;
            layout
                .graph
                .add_node(Node::new(Vec2::new(t * 3.0, -t * 3.0)).with_container(outer));
            layout
                .graph
                .add_node(Node::new(Vec2::new(-t * 3.0, t * 3.0)).with_container(inner));
        }
        settle(&mut layout, 1500);
        layout.graph.recompute_container_bounds();
        let (omin, omax) = layout.graph.container(outer).unwrap().bounds();
        let (imin, imax) = layout.graph.container(inner).unwrap().bounds();
        assert!(
            omin.x <= imin.x && omin.y <= imin.y && omax.x >= imax.x && omax.y >= imax.y,
            "outer box {omin:?}..{omax:?} must enclose inner {imin:?}..{imax:?}"
        );
    }

    /// Scale smoke test, excluded from normal runs. Run with:
    /// `cargo test -p layout-core --release -- --ignored --nocapture`
    #[test]
    #[ignore = "perf smoke test; run manually in release mode"]
    fn perf_five_thousand_nodes() {
        let mut layout = Layout::new();
        let n = 5000;
        let ids: Vec<_> = (0..n)
            .map(|i| {
                layout.graph.add_node(Node::new(Vec2::new(
                    (i % 71) as f32 * 10.0,
                    (i / 71) as f32 * 10.0,
                )))
            })
            .collect();
        // Sparse local + long-range links: ~1.5 edges per node.
        for i in 1..n {
            layout.graph.add_edge(ids[i], ids[i / 2]);
            if i % 2 == 0 {
                layout.graph.add_edge(ids[i], ids[(i * 37) % n]);
            }
        }

        let start = std::time::Instant::now();
        let rounds = 20;
        for _ in 0..rounds {
            layout.step(Budget::FullRound);
        }
        let per_round = start.elapsed() / rounds;
        println!(
            "5000 nodes / {} edges: {per_round:?} per full round",
            layout.graph.edge_count()
        );

        // A 4 ms slice must always return promptly (the fixed-fps promise).
        let start = std::time::Instant::now();
        layout.step(Budget::Time(std::time::Duration::from_millis(4)));
        let slice = start.elapsed();
        println!("4 ms budget honored in {slice:?}");
        assert!(
            slice < std::time::Duration::from_millis(12),
            "time-budgeted step overshot: {slice:?}"
        );
    }
}
