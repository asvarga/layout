//! Demo graph generator: clustered, scale-free-ish graphs at selectable sizes,
//! so the layout engine has something interesting to chew on out of the box.
//!
//! Structure: nodes are split into clusters seeded around a circle; each node
//! links to one or two earlier nodes in its cluster (giving hubs and chains),
//! and a few long-range edges tie clusters together. Every node gets a label;
//! a sprinkling of edges get labels too, to exercise label avoidance.

use layout_core::{Label, Layout, Node, NodeId, Vec2};

/// Which cluster each node belongs to, for coloring.
pub struct DemoGraph {
    pub clusters: Vec<(NodeId, usize)>,
}

/// Build a demo graph of `n` nodes into `layout` (replacing nothing — call on
/// a fresh `Layout`). `measure` maps label text to its world-unit rectangle
/// (the frontend measures text; the engine only knows sizes).
pub fn generate(
    layout: &mut Layout,
    n: usize,
    seed: u64,
    measure: impl Fn(&str) -> Vec2,
) -> DemoGraph {
    let mut rng = fastrand::Rng::with_seed(seed);
    let cluster_count = (n / 60).clamp(3, 24);
    let spread = layout.params.ideal_edge_length;
    let ring_radius = spread * (n as f32).sqrt() / 3.0;

    // Plan the structure first so radii can reflect final degrees.
    let cluster_of = |i: usize| i * cluster_count / n.max(1);
    let cluster_start = |c: usize| (c * n).div_ceil(cluster_count);
    let mut planned_edges: Vec<(usize, usize)> = Vec::new();
    let mut degree = vec![0u32; n];
    for i in 1..n {
        let c = cluster_of(i);
        let start = cluster_start(c);
        // One or two links back into this cluster (earlier nodes only, so
        // early nodes become hubs).
        let intra_links = 1 + usize::from(rng.f32() < 0.3);
        for _ in 0..intra_links {
            if i > start {
                let j = start + rng.usize(..(i - start));
                planned_edges.push((i, j));
                degree[i] += 1;
                degree[j] += 1;
            }
        }
        // Occasional long-range edge to anywhere earlier.
        if rng.f32() < 0.06 {
            let j = rng.usize(..i);
            planned_edges.push((i, j));
            degree[i] += 1;
            degree[j] += 1;
        }
    }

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
        let id = layout.graph.add_node(
            Node::new(center + jitter)
                .with_radius(radius)
                .with_label(label),
        );
        ids.push(id);
        clusters.push((id, c));
    }

    for (k, &(i, j)) in planned_edges.iter().enumerate() {
        let Some(edge_id) = layout.graph.add_edge(ids[i], ids[j]) else {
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
