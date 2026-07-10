//! A Barnes–Hut quadtree.
//!
//! Pairwise repulsion is O(n²); the quadtree cuts it to O(n·log n) by treating
//! far-away clusters of bodies as a single point mass at their center of mass
//! (Barnes & Hut 1986 — the same trick `ForceAtlas2` and d3-force use to scale
//! to tens of thousands of nodes). The `theta` parameter trades accuracy for
//! speed: a cell of width `w` at distance `d` is aggregated when `w / d <
//! theta`. Nearby cells are always opened all the way down, so short-range
//! interactions (including overlap resolution) are exact.
//!
//! The tree is rebuilt from scratch each simulation round — construction is a
//! small fraction of the force pass, and immutability keeps queries trivially
//! correct while positions move.

use crate::math::Vec2;

const NONE: u32 = u32::MAX;
/// Beyond this depth, coincident (or nearly so) bodies stop subdividing and
/// chain in one leaf instead — subdividing can't separate them anyway.
const MAX_DEPTH: u32 = 32;

/// A point body inserted into the tree.
#[derive(Clone, Copy, Debug)]
pub struct Body {
    pub pos: Vec2,
    pub mass: f32,
    /// Collision radius; used by callers for exact short-range forces.
    pub radius: f32,
    /// Caller-defined identity (e.g. a node slot index), used to skip self.
    pub id: u32,
}

/// A far-field aggregate or an exact body, as seen from a query point.
pub enum ForceSource<'a> {
    /// A far-away cell, collapsed to its center of mass.
    Aggregate { center_of_mass: Vec2, mass: f32 },
    /// An exact body (always used at short range).
    Body(&'a Body),
}

struct Cell {
    center: Vec2,
    half: f32,
    /// Sum of body masses in this subtree.
    mass: f32,
    /// Sum of `mass * pos` (divide by `mass` for the center of mass).
    weighted_pos: Vec2,
    count: u32,
    /// Index of the first of 4 contiguous children, or `NONE` for a leaf.
    first_child: u32,
    /// Head of this leaf's body chain (`NONE` if empty or internal).
    first_body: u32,
}

impl Cell {
    fn new(center: Vec2, half: f32) -> Self {
        Self {
            center,
            half,
            mass: 0.0,
            weighted_pos: Vec2::ZERO,
            count: 0,
            first_child: NONE,
            first_body: NONE,
        }
    }

    fn center_of_mass(&self) -> Vec2 {
        if self.mass > 0.0 {
            self.weighted_pos / self.mass
        } else {
            self.center
        }
    }
}

/// The Barnes–Hut quadtree. Build once per round, query many times.
#[derive(Default)]
pub struct QuadTree {
    cells: Vec<Cell>,
    bodies: Vec<Body>,
    /// `next_body[i]` chains bodies that share a leaf.
    next_body: Vec<u32>,
}

impl QuadTree {
    /// Build a tree over `bodies`. An empty slice yields an empty tree.
    #[must_use]
    pub fn build(bodies: Vec<Body>) -> Self {
        if bodies.is_empty() {
            return Self::default();
        }
        let mut min = bodies[0].pos;
        let mut max = bodies[0].pos;
        for b in &bodies {
            min = min.min_components(b.pos);
            max = max.max_components(b.pos);
        }
        let center = (min + max) / 2.0;
        let half = ((max.x - min.x).max(max.y - min.y) / 2.0).max(1.0) * 1.001;

        let mut tree = Self {
            cells: vec![Cell::new(center, half)],
            next_body: vec![NONE; bodies.len()],
            bodies,
        };
        for i in 0..tree.bodies.len() {
            tree.insert(0, i as u32, 0);
        }
        tree
    }

    fn insert(&mut self, mut cell: u32, body: u32, mut depth: u32) {
        let pos = self.bodies[body as usize].pos;
        let mass = self.bodies[body as usize].mass;
        loop {
            let c = &mut self.cells[cell as usize];
            c.mass += mass;
            c.weighted_pos += pos * mass;
            c.count += 1;

            if c.first_child != NONE {
                cell = Self::child_for(c.center, c.first_child, pos);
                depth += 1;
                continue;
            }
            if c.first_body == NONE {
                c.first_body = body;
                return;
            }
            if depth >= MAX_DEPTH {
                // Chain onto the leaf: bodies here are (near-)coincident.
                self.next_body[body as usize] = c.first_body;
                self.cells[cell as usize].first_body = body;
                return;
            }
            self.subdivide(cell);
            // Descend one level by hand: this cell's aggregates already
            // include the new body, so re-running the loop on it would
            // double-count.
            let c = &self.cells[cell as usize];
            cell = Self::child_for(c.center, c.first_child, pos);
            depth += 1;
        }
    }

    /// Split a leaf into 4 children and push its body chain down one level.
    fn subdivide(&mut self, cell: u32) {
        let (center, half, mut chain) = {
            let c = &self.cells[cell as usize];
            (c.center, c.half, c.first_body)
        };
        let first_child = self.cells.len() as u32;
        let quarter = half / 2.0;
        for dy in [-1.0f32, 1.0] {
            for dx in [-1.0f32, 1.0] {
                self.cells.push(Cell::new(
                    center + Vec2::new(dx * quarter, dy * quarter),
                    quarter,
                ));
            }
        }
        let c = &mut self.cells[cell as usize];
        c.first_child = first_child;
        c.first_body = NONE;

        while chain != NONE {
            let next = self.next_body[chain as usize];
            self.next_body[chain as usize] = NONE;
            let b = self.bodies[chain as usize];
            let child = Self::child_for(center, first_child, b.pos);
            let cc = &mut self.cells[child as usize];
            cc.mass += b.mass;
            cc.weighted_pos += b.pos * b.mass;
            cc.count += 1;
            // Children start as leaves; chain everything and let later
            // inserts subdivide further if needed.
            self.next_body[chain as usize] = cc.first_body;
            cc.first_body = chain;
            chain = next;
        }
    }

    fn child_for(center: Vec2, first_child: u32, pos: Vec2) -> u32 {
        let ix = u32::from(pos.x >= center.x);
        let iy = u32::from(pos.y >= center.y);
        first_child + iy * 2 + ix
    }

    /// Visit everything that exerts force on a body at `from`: far cells as
    /// aggregates, near bodies exactly. The caller is responsible for skipping
    /// itself (compare [`Body::id`]).
    pub fn for_each_force_source(&self, from: Vec2, theta: f32, mut f: impl FnMut(ForceSource)) {
        if self.cells.is_empty() {
            return;
        }
        let mut stack: Vec<u32> = vec![0];
        while let Some(cell) = stack.pop() {
            let c = &self.cells[cell as usize];
            if c.count == 0 {
                continue;
            }
            let is_leaf = c.first_child == NONE;
            if is_leaf {
                let mut body = c.first_body;
                while body != NONE {
                    f(ForceSource::Body(&self.bodies[body as usize]));
                    body = self.next_body[body as usize];
                }
                continue;
            }
            let dist = c.center_of_mass().distance(from).max(1e-3);
            if (c.half * 2.0) / dist < theta {
                f(ForceSource::Aggregate {
                    center_of_mass: c.center_of_mass(),
                    mass: c.mass,
                });
            } else {
                for i in 0..4 {
                    stack.push(c.first_child + i);
                }
            }
        }
    }

    /// Visit every body within `radius` of `center` (broad-phase: the body's
    /// own radius is *not* added — pad `radius` accordingly).
    pub fn for_each_in_circle(&self, center: Vec2, radius: f32, mut f: impl FnMut(&Body)) {
        if self.cells.is_empty() {
            return;
        }
        let r_sq = radius * radius;
        let mut stack: Vec<u32> = vec![0];
        while let Some(cell) = stack.pop() {
            let c = &self.cells[cell as usize];
            if c.count == 0 {
                continue;
            }
            // Reject cells whose square lies entirely outside the circle.
            let dx = (center.x - c.center.x).abs() - c.half;
            let dy = (center.y - c.center.y).abs() - c.half;
            let (dx, dy) = (dx.max(0.0), dy.max(0.0));
            if dx * dx + dy * dy > r_sq {
                continue;
            }
            if c.first_child == NONE {
                let mut body = c.first_body;
                while body != NONE {
                    let b = &self.bodies[body as usize];
                    if b.pos.distance(center) <= radius {
                        f(b);
                    }
                    body = self.next_body[body as usize];
                }
            } else {
                for i in 0..4 {
                    stack.push(c.first_child + i);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{Body, ForceSource, QuadTree};
    use crate::math::Vec2;

    /// Deterministic pseudo-random points (no rand dependency).
    fn scatter(n: usize) -> Vec<Body> {
        let mut state = 0x9E37_79B9_u64;
        let mut next = move || {
            state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1);
            ((state >> 33) as f32 / u32::MAX as f32) * 2.0 - 1.0
        };
        (0..n)
            .map(|i| Body {
                pos: Vec2::new(next() * 500.0, next() * 500.0),
                mass: 1.0 + (i % 3) as f32,
                radius: 5.0,
                id: i as u32,
            })
            .collect()
    }

    /// 1/d repulsion summed through the tree stays close to the brute-force
    /// sum — the Barnes–Hut approximation must not distort the field.
    #[test]
    fn approximates_brute_force_repulsion() {
        let bodies = scatter(400);
        let tree = QuadTree::build(bodies.clone());
        for probe in [Vec2::new(0.0, 0.0), Vec2::new(300.0, -200.0)] {
            let mut exact = Vec2::ZERO;
            for b in &bodies {
                let d = probe - b.pos;
                let dist = d.length().max(1e-3);
                exact += d / dist * (b.mass / dist);
            }
            let mut approx = Vec2::ZERO;
            tree.for_each_force_source(probe, 0.9, |src| {
                let (pos, mass) = match src {
                    ForceSource::Aggregate {
                        center_of_mass,
                        mass,
                    } => (center_of_mass, mass),
                    ForceSource::Body(b) => (b.pos, b.mass),
                };
                let d = probe - pos;
                let dist = d.length().max(1e-3);
                approx += d / dist * (mass / dist);
            });
            let err = (approx - exact).length() / exact.length().max(1e-3);
            assert!(err < 0.05, "relative error {err} too large");
        }
    }

    /// Every body must be visited exactly once per traversal (as an aggregate
    /// member or exactly) — mass conservation.
    #[test]
    fn traversal_conserves_mass() {
        let bodies = scatter(257);
        let total: f32 = bodies.iter().map(|b| b.mass).sum();
        let tree = QuadTree::build(bodies);
        let mut seen = 0.0;
        tree.for_each_force_source(Vec2::ZERO, 0.9, |src| match src {
            ForceSource::Aggregate { mass, .. } => seen += mass,
            ForceSource::Body(b) => seen += b.mass,
        });
        assert!((seen - total).abs() / total < 1e-3);
    }

    #[test]
    fn range_query_matches_brute_force() {
        let bodies = scatter(300);
        let tree = QuadTree::build(bodies.clone());
        let center = Vec2::new(50.0, 50.0);
        let radius = 120.0;
        let mut expected: Vec<u32> = bodies
            .iter()
            .filter(|b| b.pos.distance(center) <= radius)
            .map(|b| b.id)
            .collect();
        let mut found: Vec<u32> = Vec::new();
        tree.for_each_in_circle(center, radius, |b| found.push(b.id));
        expected.sort_unstable();
        found.sort_unstable();
        assert_eq!(expected, found);
        assert!(!found.is_empty(), "test should exercise a non-empty circle");
    }

    /// Coincident bodies must not hang the build (they chain at max depth).
    #[test]
    fn coincident_bodies_terminate() {
        let bodies: Vec<Body> = (0..50)
            .map(|i| Body {
                pos: Vec2::new(1.0, 1.0),
                mass: 1.0,
                radius: 5.0,
                id: i,
            })
            .collect();
        let tree = QuadTree::build(bodies);
        let mut count = 0;
        tree.for_each_force_source(Vec2::ZERO, 0.9, |_| count += 1);
        // All 50 land in one chained leaf; theta aggregates or visits them,
        // either way total visited mass is 50.
        let mut mass = 0.0;
        tree.for_each_force_source(Vec2::ZERO, 0.9, |src| match src {
            super::ForceSource::Aggregate { mass: m, .. } => mass += m,
            super::ForceSource::Body(b) => mass += b.mass,
        });
        assert!((mass - 50.0).abs() < 1e-3);
        assert!(count >= 1);
    }

    #[test]
    fn empty_tree_is_fine() {
        let tree = QuadTree::build(Vec::new());
        let mut visited = false;
        tree.for_each_force_source(Vec2::ZERO, 0.9, |_| visited = true);
        tree.for_each_in_circle(Vec2::ZERO, 10.0, |_| visited = true);
        assert!(!visited);
    }
}
