//! Tests for the two vertex-seeded passes - the collapse
//! ([`MeshGraph::collapse_until_edges_above_min_length_around`]) and the subdivision
//! ([`MeshGraph::subdivide_until_edges_below_max_length_around`]).
//!
//! Three separate promises, which fail independently:
//!
//! 1. **Containment** - a pass seeded in one cluster leaves another one alone. That is what
//!    makes it cheap: it measures the seed's edges, not the mesh's.
//! 2. **Growth** - whatever the pass itself creates is picked up again: a collapse makes
//!    neighbouring edges short, a split leaves halves that can still be too long. A pass
//!    that only ever looks at the seed's edges stops at the first rim.
//! 3. **Convergence of the region** - after the pass, no edge it could reach is out of band.

use crate::hash::HashSet;
use crate::utils::{build_grid, mesh_invariant_violations};
use crate::{EdgeLengthCleanup, MeshGraph, Selection, VertexId};
use glam::Vec3;

/// `build_grid`'s vertex ids in insertion order, row by row.
fn grid_ids(mesh: &MeshGraph, n: usize) -> Vec<VertexId> {
    assert_eq!(mesh.vertices.len(), (n + 1) * (n + 1));
    mesh.vertices.keys().collect()
}

/// Unit grid with each `(x0, y0, x1, y1)` block squeezed towards its own center by
/// `factor`: one connected cluster of short edges per block, in otherwise unit geometry.
fn squeezed_grid(n: usize, blocks: &[(usize, usize, usize, usize)], factor: f32) -> MeshGraph {
    let mut mesh = build_grid(n);
    let ids = grid_ids(&mesh, n);
    for &(x0, y0, x1, y1) in blocks {
        let center = Vec3::new((x0 + x1) as f32 * 0.5, (y0 + y1) as f32 * 0.5, 0.0);
        for j in y0..=y1 {
            for i in x0..=x1 {
                let v = ids[j * (n + 1) + i];
                mesh.positions[v] = center + (mesh.positions[v] - center) * factor;
            }
        }
    }
    mesh
}

/// Edges below `threshold`, counted once per pair.
fn short_edges(mesh: &MeshGraph, threshold: f32) -> usize {
    mesh.halfedges
        .iter()
        .filter(|(he_id, he)| {
            let Some(twin_id) = he.twin else {
                return false;
            };
            *he_id < twin_id && he.length_squared(mesh) < threshold
        })
        .count()
}

/// Short edges incident to any of `vertices`, counted once per pair.
fn short_edges_at(mesh: &MeshGraph, vertices: &[VertexId], threshold: f32) -> usize {
    let mut seen = HashSet::default();
    for v in vertices {
        for &he_id in mesh.outgoing_halfedges.get(*v).into_iter().flatten() {
            let Some(he) = mesh.halfedges.get(he_id) else {
                continue;
            };
            if he.length_squared(mesh) < threshold {
                seen.insert(he_id.min(he.twin.unwrap_or(he_id)));
            }
        }
    }
    seen.len()
}

/// The seed is one vertex of the cluster; against it, the same seed as a fixed selection.
struct Squeezed {
    mesh: MeshGraph,
    seed: VertexId,
    threshold: f32,
}

fn squeezed() -> Squeezed {
    const N: usize = 10;
    let mesh = squeezed_grid(N, &[(3, 3, 7, 7)], 0.3);
    // 0.3 spacing inside the block, so 0.36 catches the block's edges and nothing of the
    // unit geometry around it.
    Squeezed {
        seed: grid_ids(&mesh, N)[5 * (N + 1) + 5],
        mesh,
        threshold: 0.36,
    }
}

#[test]
fn test_local_collapse_converges_the_region_it_reaches() {
    let fixture = squeezed();
    let base_short = short_edges(&fixture.mesh, fixture.threshold);
    assert!(base_short > 0, "fixture has no short edges");

    // The pass the caller should use: seeded from one vertex, it keeps whatever its own
    // collapses make short.
    let mut around = fixture.mesh.clone();
    let outcome = around.collapse_until_edges_above_min_length_around(
        [fixture.seed],
        fixture.threshold,
        &mut HashSet::default(),
        &mut HashSet::default(),
    );
    assert!(mesh_invariant_violations(&around).is_empty());

    // The same seed as a *fixed* selection: by contract it may not touch an edge outside
    // it, so it stops at the rim of one vertex's fan.
    let mut fixed = fixture.mesh.clone();
    let mut selection = Selection {
        vertices: [fixture.seed].into_iter().collect(),
        ..Default::default()
    };
    fixed.collapse_selected_until_edges_above_min_length(
        &mut selection,
        fixture.threshold,
        &mut HashSet::default(),
    );
    assert!(mesh_invariant_violations(&fixed).is_empty());

    let around_short = short_edges(&around, fixture.threshold);
    let fixed_short = short_edges(&fixed, fixture.threshold);

    assert!(
        around_short < fixed_short,
        "the growing pass left as many short edges as the fixed one \
         ({around_short} against {fixed_short} of {base_short}): growth did not carry"
    );
    assert!(
        around.faces.len() < fixed.faces.len(),
        "the growing pass removed no more faces than the fixed one"
    );

    // A whole-mesh pass afterwards is what a caller does next (or waits for); it must find
    // less to do than it would after the fixed pass.
    let mut around_then_whole = around.clone();
    around_then_whole
        .collapse_until_edges_above_min_length(fixture.threshold, &mut HashSet::default());
    let mut fixed_then_whole = fixed.clone();
    fixed_then_whole
        .collapse_until_edges_above_min_length(fixture.threshold, &mut HashSet::default());
    assert!(
        around_then_whole.faces.len() <= fixed_then_whole.faces.len(),
        "the follow-up whole-mesh pass found more work after the growing pass \
         ({} faces) than after the fixed one ({})",
        around_then_whole.faces.len(),
        fixed_then_whole.faces.len()
    );

    // `Converged` would mean "nothing this pass could reach"; the pass is allowed to report
    // `Stalled` instead (a refused collapse), so only the mesh state above is asserted.
    let _ = outcome;
}

/// The pass reports every vertex it moved: a collapse moves the survivor to the midpoint, and
/// a following pass (the subdivision above all) has to be seeded where the collapse worked, not
/// only where the caller did.
#[test]
fn test_local_collapse_reports_what_it_moved() {
    let fixture = squeezed();
    let mut mesh = fixture.mesh.clone();
    let first_faces = mesh.faces.len();
    let positions_before: Vec<(VertexId, Vec3)> =
        mesh.positions.iter().map(|(v, p)| (v, *p)).collect();
    let mut moved: HashSet<VertexId> = HashSet::default();

    mesh.collapse_until_edges_above_min_length_around(
        [fixture.seed],
        fixture.threshold,
        &mut HashSet::default(),
        &mut moved,
    );

    assert!(
        mesh.faces.len() < first_faces,
        "the fixture is vacuous: nothing collapsed"
    );
    for v in &moved {
        assert!(
            mesh.vertices.contains_key(*v),
            "reported a vertex it destroyed"
        );
    }

    // Every vertex whose position changed is in the report.
    let changed: HashSet<VertexId> = positions_before
        .iter()
        .filter(|(v, before)| mesh.positions.get(*v).is_some_and(|after| after != before))
        .map(|(v, _)| *v)
        .collect();
    assert!(!changed.is_empty(), "the fixture moved nothing");
    let unreported: Vec<VertexId> = changed.difference(&moved).copied().collect();
    assert!(
        unreported.is_empty(),
        "the pass moved {unreported:?} without reporting them"
    );
}

#[test]
fn test_local_collapse_leaves_a_separate_cluster_alone() {
    const N: usize = 16;
    // Two clusters, far apart; the seed is in the left one.
    let mut mesh = squeezed_grid(N, &[(1, 1, 5, 5), (10, 10, 14, 14)], 0.3);
    let threshold = 0.36;
    let ids = grid_ids(&mesh, N);
    let seed = ids[3 * (N + 1) + 3];

    // Nothing about the right block may change: not one of its vertices, not its positions.
    let right_vertices: Vec<VertexId> = (10..=14)
        .flat_map(|j| (10..=14).map(move |i| (i, j)))
        .map(|(i, j)| ids[j * (N + 1) + i])
        .collect();
    let right_positions: Vec<Vec3> = right_vertices.iter().map(|v| mesh.positions[*v]).collect();
    let right_short_before = short_edges_at(&mesh, &right_vertices, threshold);
    assert!(
        right_short_before > 0,
        "the untouched cluster has no short edges"
    );
    let faces = mesh.faces.len();

    mesh.collapse_until_edges_above_min_length_around(
        [seed],
        threshold,
        &mut HashSet::default(),
        &mut HashSet::default(),
    );

    assert!(mesh_invariant_violations(&mesh).is_empty());
    assert!(
        mesh.faces.len() < faces,
        "the pass collapsed nothing in the seeded cluster"
    );
    for (v, before) in right_vertices.iter().zip(&right_positions) {
        assert!(
            mesh.vertices.contains_key(*v),
            "the pass deleted a vertex of the untouched cluster"
        );
        assert_eq!(
            mesh.positions[*v], *before,
            "the pass moved a vertex of the untouched cluster"
        );
    }
    // The seeded cluster lost short edges; the untouched one still holds every one of its own.
    assert_eq!(
        short_edges_at(&mesh, &right_vertices, threshold),
        right_short_before,
        "the untouched cluster's short edges changed"
    );
}

#[test]
fn test_local_collapse_on_an_in_band_mesh_does_nothing() {
    let mesh = build_grid(6);
    let mut mesh = mesh;
    let seed = grid_ids(&mesh, 6)[3 * 7 + 3];
    let faces = mesh.faces.len();
    let vertices = mesh.vertices.len();

    let outcome = mesh.collapse_until_edges_above_min_length_around(
        [seed],
        0.5,
        &mut HashSet::default(),
        &mut HashSet::default(),
    );

    assert_eq!(outcome, EdgeLengthCleanup::Converged);
    assert_eq!(mesh.faces.len(), faces);
    assert_eq!(mesh.vertices.len(), vertices);
}

#[test]
fn test_local_collapse_skips_dead_seed_ids() {
    let mut mesh = build_grid(6);
    // A collapse absorbs one endpoint, so a caller's list of moved vertices can name one the
    // previous pass destroyed.
    let live_before: Vec<VertexId> = mesh.vertices.keys().collect();
    mesh.collapse_until_edges_above_min_length(1.5, &mut HashSet::default());
    let dead: Vec<VertexId> = live_before
        .into_iter()
        .filter(|v| !mesh.vertices.contains_key(*v))
        .collect();
    assert!(!dead.is_empty(), "the fixture absorbed no vertex");

    let faces = mesh.faces.len();
    let outcome = mesh.collapse_until_edges_above_min_length_around(
        dead,
        1.5,
        &mut HashSet::default(),
        &mut HashSet::default(),
    );

    assert_eq!(outcome, EdgeLengthCleanup::Converged);
    assert_eq!(mesh.faces.len(), faces);
    assert!(mesh_invariant_violations(&mesh).is_empty());
}

// ------------------------------------------------------------ subdivision

/// Longest edge incident to `v`, squared.
fn longest_edge_at(mesh: &MeshGraph, v: VertexId) -> f32 {
    mesh.outgoing_halfedges
        .get(v)
        .into_iter()
        .flatten()
        .copied()
        .filter(|he_id| mesh.halfedges.contains_key(*he_id))
        .map(|he_id| mesh.halfedges[he_id].length_squared(mesh))
        .fold(0.0f32, f32::max)
}

#[test]
fn test_local_subdivide_splits_what_the_move_stretched() {
    const N: usize = 10;
    let mut mesh = build_grid(N);
    let ids = grid_ids(&mesh, N);
    let moved = ids[5 * (N + 1) + 5];
    // Pull one vertex out by 1.4: its four incident edges go from 1.0 to ~1.72, above the
    // 1.2 threshold, while the rest of the grid stays below it.
    let p = mesh.positions[moved];
    mesh.positions[moved] = p + Vec3::new(1.4, 1.4, 0.0);

    let max_sqr = 1.2f32 * 1.2;
    let far_positions: Vec<Vec3> = ids.iter().map(|v| mesh.positions[*v]).collect();
    let before = mesh.halfedges.len();

    let outcome = mesh.subdivide_until_edges_below_max_length_around(
        [moved],
        max_sqr,
        &mut HashSet::default(),
        &mut HashSet::default(),
        &mut HashSet::default(),
    );

    assert_eq!(outcome, EdgeLengthCleanup::Converged);
    assert!(mesh_invariant_violations(&mesh).is_empty());
    assert!(
        mesh.halfedges.len() > before,
        "nothing was split, the fixture is vacuous"
    );
    assert!(
        longest_edge_at(&mesh, moved) <= max_sqr,
        "the moved vertex still has an edge of {:?} (squared) against a {max_sqr} bound",
        longest_edge_at(&mesh, moved)
    );
    // Splitting moves no existing vertex.
    for (v, before_pos) in ids.iter().zip(&far_positions) {
        assert_eq!(mesh.positions[*v], *before_pos, "a split moved {v:?}");
    }
}

#[test]
fn test_local_subdivide_refines_deeply_enough() {
    const N: usize = 8;
    let mut mesh = build_grid(N);
    let ids = grid_ids(&mesh, N);
    let moved = ids[4 * (N + 1) + 4];
    // Eight times the threshold: one split is not enough, so the halves a split creates have
    // to be queued again.
    let p = mesh.positions[moved];
    mesh.positions[moved] = p + Vec3::new(7.0, 0.0, 0.0);

    let max_sqr = 1.2f32 * 1.2;
    let outcome = mesh.subdivide_until_edges_below_max_length_around(
        [moved],
        max_sqr,
        &mut HashSet::default(),
        &mut HashSet::default(),
        &mut HashSet::default(),
    );

    assert_eq!(outcome, EdgeLengthCleanup::Converged);
    assert!(
        longest_edge_at(&mesh, moved) <= max_sqr,
        "deep refinement stopped early: {:?} left",
        longest_edge_at(&mesh, moved)
    );
}

#[test]
fn test_local_subdivide_leaves_a_separate_stretched_cluster_alone() {
    const N: usize = 16;
    let mut mesh = build_grid(N);
    let ids = grid_ids(&mesh, N);
    let (seeded, other) = (ids[4 * (N + 1) + 4], ids[12 * (N + 1) + 12]);
    let max_sqr = 1.2f32 * 1.2;
    for (v, delta) in [
        (seeded, Vec3::new(1.4, 1.4, 0.0)),
        (other, Vec3::new(-1.4, -1.4, 0.0)),
    ] {
        let p = mesh.positions[v];
        mesh.positions[v] = p + delta;
    }
    let other_positions: Vec<Vec3> = ids.iter().map(|v| mesh.positions[*v]).collect();
    let other_before = longest_edge_at(&mesh, other);

    mesh.subdivide_until_edges_below_max_length_around(
        [seeded],
        max_sqr,
        &mut HashSet::default(),
        &mut HashSet::default(),
        &mut HashSet::default(),
    );

    assert!(mesh_invariant_violations(&mesh).is_empty());
    assert!(
        longest_edge_at(&mesh, seeded) <= max_sqr,
        "the seeded vertex was not refined"
    );
    assert_eq!(
        longest_edge_at(&mesh, other),
        other_before,
        "the untouched vertex's edges changed"
    );
    for (v, before_pos) in ids.iter().zip(&other_positions) {
        assert_eq!(
            mesh.positions[*v], *before_pos,
            "a vertex outside the seed moved"
        );
    }
}

#[test]
fn test_local_subdivide_on_an_in_band_mesh_does_nothing() {
    let mut mesh = build_grid(6);
    let ids = grid_ids(&mesh, 6);
    let halfedges = mesh.halfedges.len();

    // The grid's diagonals are sqrt(2) long, so 2.0 squared leaves every edge in band.
    let outcome = mesh.subdivide_until_edges_below_max_length_around(
        [ids[3 * 7 + 3]],
        2.0,
        &mut HashSet::default(),
        &mut HashSet::default(),
        &mut HashSet::default(),
    );

    assert_eq!(outcome, EdgeLengthCleanup::Converged);
    assert_eq!(mesh.halfedges.len(), halfedges);
}

/// The report is "every vertex this pass created", and it is not the caller's protection set.
///
/// The two used to be the same variable, so a split of an edge whose half was *not* marked
/// reported nothing — the caller then had no way to seed a collapse over the geometry the
/// split made, and no way to give the new vertex a collider.
#[test]
fn subdivision_reports_every_vertex_it_creates() {
    let mut mesh = build_grid(2);
    let before: HashSet<VertexId> = mesh.vertices.keys().collect();

    // Long enough that every internal edge splits, and an empty protection set, so nothing
    // this pass creates goes into it.
    let mut marked_halfedges = HashSet::default();
    let mut marked_vertices = HashSet::default();
    let mut created: HashSet<VertexId> = HashSet::default();
    let outcome = mesh.subdivide_until_edges_below_max_length_reporting(
        1.0,
        &mut marked_halfedges,
        &mut marked_vertices,
        &mut created,
    );

    assert!(outcome.converged());
    let added: HashSet<VertexId> = mesh
        .vertices
        .keys()
        .filter(|v| !before.contains(v))
        .collect();
    assert_eq!(
        created.len(),
        added.len(),
        "the report has to be exactly the vertices that appeared"
    );
    assert_eq!(created, added);
    assert!(
        marked_vertices.is_empty(),
        "nothing was marked, so the protection set stays empty"
    );
}

/// The same for the seeded variant: a split is reported even when its half was not marked.
#[test]
fn seeded_subdivision_reports_created_vertices_even_unmarked() {
    let mut mesh = build_grid(2);
    let ids = grid_ids(&mesh, 2);
    let seeded = ids[0];

    let mut marked_halfedges = HashSet::default();
    let mut marked_vertices = HashSet::default();
    let mut created: HashSet<VertexId> = HashSet::default();
    let outcome = mesh.subdivide_until_edges_below_max_length_around(
        [seeded],
        0.5,
        &mut marked_halfedges,
        &mut marked_vertices,
        &mut created,
    );

    assert!(!created.is_empty(), "the seeded edges had to split");
    assert!(outcome.converged());
    assert!(
        marked_vertices.is_empty(),
        "nothing was marked, so the protection set stays empty"
    );
    for v_id in &created {
        assert!(mesh.vertices.contains_key(*v_id));
    }
}
