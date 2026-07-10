//! Demo graph generator: clustered, scale-free-ish graphs at selectable sizes,
//! so the layout engine has something interesting to chew on out of the box.
//!
//! Structure: nodes are split into clusters seeded around a circle; each node
//! links to one or two earlier nodes in its cluster (giving hubs and chains),
//! and a few long-range edges tie clusters together. Every node gets a label;
//! a sprinkling of edges get labels too, to exercise label avoidance.
//!
//! Clusters become real [`Container`]s — and, on larger graphs, are grouped
//! under super-containers so nesting is on display. Intra-cluster links are
//! *directed* (earlier → later, so hubs flow outward) while the long-range
//! links stay undirected, exercising the mix; pick a flow direction in the GUI
//! to watch the directed edges arrange into layers.
//!
//! Both of those structural features are optional (see [`DemoOptions`]), so the
//! GUI can regenerate a plain force-directed graph to compare against.

use layout_core::{Container, ContainerId, Label, Layout, Node, NodeId, Vec2};
use serde::{Deserialize, Serialize};

/// Which cluster each node belongs to, for coloring.
pub struct DemoGraph {
    pub clusters: Vec<(NodeId, usize)>,
}

/// Which structure-imposing features the demo should include, so the GUI can
/// regenerate with or without them. Persisted with the rest of the app state.
#[derive(Clone, Copy, Serialize, Deserialize)]
pub struct DemoOptions {
    /// Group clusters into nested [`Container`]s. When off, nodes carry no
    /// container and the layout is a plain force-directed graph.
    #[serde(default = "yes")]
    pub containers: bool,
    /// Make intra-cluster links directed (earlier → later), so a `flow`
    /// direction can arrange them into layers. When off, every edge is
    /// undirected and `flow` has nothing to bias.
    #[serde(default = "yes")]
    pub directed: bool,
}

/// Serde default for the toggles: on, matching the pre-toggle demo.
fn yes() -> bool {
    true
}

impl Default for DemoOptions {
    /// Both features on — the full demo.
    fn default() -> Self {
        Self {
            containers: true,
            directed: true,
        }
    }
}

/// Build a demo graph of `n` nodes into `layout` (replacing nothing — call on
/// a fresh `Layout`). `measure` maps label text to its world-unit rectangle
/// (the frontend measures text; the engine only knows sizes). `options` picks
/// which structure — nested containers, directed edges — to impose.
pub fn generate(
    layout: &mut Layout,
    n: usize,
    seed: u64,
    options: DemoOptions,
    measure: impl Fn(&str) -> Vec2,
) -> DemoGraph {
    let mut rng = fastrand::Rng::with_seed(seed);
    let cluster_count = (n / 60).clamp(3, 24);
    let spread = layout.params.ideal_edge_length;
    let ring_radius = spread * (n as f32).sqrt() / 3.0;

    // Plan the structure first so radii can reflect final degrees. Each planned
    // edge is `(source, target, directed)`.
    let cluster_of = |i: usize| i * cluster_count / n.max(1);
    let cluster_start = |c: usize| (c * n).div_ceil(cluster_count);
    let mut planned_edges: Vec<(usize, usize, bool)> = Vec::new();
    let mut degree = vec![0u32; n];
    for i in 1..n {
        let c = cluster_of(i);
        let start = cluster_start(c);
        // One or two links back into this cluster (earlier nodes only, so
        // early nodes become hubs). Directed earlier → later when enabled.
        let intra_links = 1 + usize::from(rng.f32() < 0.3);
        for _ in 0..intra_links {
            if i > start {
                let j = start + rng.usize(..(i - start));
                planned_edges.push((j, i, options.directed));
                degree[i] += 1;
                degree[j] += 1;
            }
        }
        // Occasional long-range edge to anywhere earlier — left undirected.
        if rng.f32() < 0.06 {
            let j = rng.usize(..i);
            planned_edges.push((i, j, false));
            degree[i] += 1;
            degree[j] += 1;
        }
    }

    let cluster_containers = build_containers(layout, cluster_count, options, &measure);

    let mut ids: Vec<NodeId> = Vec::with_capacity(n);
    let mut clusters = Vec::with_capacity(n);
    for (i, &deg) in degree.iter().enumerate() {
        let c = cluster_of(i);
        let angle = c as f32 / cluster_count as f32 * std::f32::consts::TAU;
        let center = Vec2::new(angle.cos(), angle.sin()) * ring_radius;
        let jitter = Vec2::new(rng.f32() - 0.5, rng.f32() - 0.5) * spread * 4.0;
        let radius = (4.5 + (deg as f32).sqrt() * 1.5).min(14.0);
        let text = format!("n{i}");
        let label = Label::new(text.clone(), measure(&text));
        let mut node = Node::new(center + jitter)
            .with_radius(radius)
            .with_label(label);
        if options.containers {
            node = node.with_container(cluster_containers[c]);
        }
        let id = layout.graph.add_node(node);
        ids.push(id);
        clusters.push((id, c));
    }

    for (k, &(src, dst, directed)) in planned_edges.iter().enumerate() {
        let edge_id = if directed {
            layout.graph.add_directed_edge(ids[src], ids[dst])
        } else {
            layout.graph.add_edge(ids[src], ids[dst])
        };
        let Some(edge_id) = edge_id else {
            continue;
        };
        // Label a sprinkling of edges to exercise edge-label avoidance.
        if k % 12 == 0 {
            let text = format!("e{k}");
            let size = measure(&text);
            if let Some(edge) = layout.graph.edge_mut(edge_id) {
                edge.label = Some(Label::new(text, size));
            }
        }
    }

    layout.reheat();
    DemoGraph { clusters }
}

/// Build a [`Container`] per cluster and, on larger graphs, group them under a
/// handful of super-containers so the nesting is visible. Returns the
/// per-cluster container ids. Empty when containers are disabled, in which case
/// nodes stay uncontained and the layout is a flat force-directed graph.
fn build_containers(
    layout: &mut Layout,
    cluster_count: usize,
    options: DemoOptions,
    measure: &impl Fn(&str) -> Vec2,
) -> Vec<ContainerId> {
    if !options.containers {
        return Vec::new();
    }
    let super_count = (cluster_count / 3).clamp(1, 6);
    let make_supers = super_count >= 2;
    let supers: Vec<ContainerId> = if make_supers {
        (0..super_count)
            .map(|s| {
                let text = format!("group {s}");
                let label = Label::new(text.clone(), measure(&text));
                layout
                    .graph
                    .add_container(Container::new().with_padding(22.0).with_label(label))
            })
            .collect()
    } else {
        Vec::new()
    };
    let super_of = |c: usize| (c * super_count) / cluster_count.max(1);
    (0..cluster_count)
        .map(|c| {
            let text = format!("c{c}");
            let label = Label::new(text.clone(), measure(&text));
            let id = layout
                .graph
                .add_container(Container::new().with_padding(10.0).with_label(label));
            if make_supers {
                layout
                    .graph
                    .set_container_parent(id, Some(supers[super_of(c)]));
            }
            id
        })
        .collect()
}
