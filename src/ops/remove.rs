use itertools::Itertools;
use tracing::{error, instrument};

use crate::{FaceId, HalfedgeId, MeshGraph, VertexId};

/// Append `id` unless it is already in `list`. Used where a small collection has
/// to stay free of duplicates *and* keep a deterministic order (a `HashSet`
/// would give the first but not the second).
pub(crate) fn push_unique<T: PartialEq>(list: &mut Vec<T>, id: T) {
    if !list.contains(&id) {
        list.push(id);
    }
}

impl MeshGraph {
    /// Deletes a face from the mesh graph.
    ///
    /// It also deletes the vertices and halfedges that are no
    /// longer connected to any other faces.
    ///
    /// Returns the ids of the removed vertices and halfedges.
    #[instrument(skip(self))]
    pub fn remove_face(&mut self, face_id: FaceId) -> (Vec<VertexId>, Vec<HalfedgeId>) {
        if !self.faces.contains_key(face_id) {
            return (vec![], vec![]);
        }

        let halfedges = self
            .face_members(face_id)
            .into_iter()
            .map(|he_id| (he_id, self.halfedges[he_id]))
            .collect_vec();

        // The face's corners, in member order. Their seeds are re-pointed at a boundary
        // halfedge at the end.
        let mut corners: Vec<VertexId> = Vec::with_capacity(3);
        for (_, he) in &halfedges {
            push_unique(&mut corners, he.end_vertex);
        }

        #[cfg(feature = "instrumentation")]
        crate::record_op_trace!(
            "remove_face({face_id:?}) members={:?}",
            halfedges.iter().map(|(id, _)| id).collect_vec()
        );

        // Ordered, not a `HashSet`: this list decides the order in which the
        // halfedges are freed from the slotmap (and therefore which ids the
        // next allocations reuse), which vertices are visited below, and what
        // the caller gets back. Draining a set here would make all of that
        // depend on the set's iteration order rather than on the mesh. The
        // members come back in key order, so keeping that order makes them a
        // pure function of the mesh.
        let mut removed_halfedges: Vec<HalfedgeId> = Vec::with_capacity(4);
        for (he_id, he) in halfedges {
            // A twinless member (left over by a re-pair sever or a dangling-twin clear)
            // must not abort the face removal: remove the member itself. Same for a
            // member whose twin reference is dead.
            let Some(twin_id) = he.twin else {
                push_unique(&mut removed_halfedges, he_id);
                continue;
            };
            let Some(twin) = self.halfedges.get(twin_id) else {
                push_unique(&mut removed_halfedges, he_id);
                continue;
            };
            if twin.is_boundary() {
                push_unique(&mut removed_halfedges, he_id);
                push_unique(&mut removed_halfedges, twin_id);
            } else if twin.twin != Some(he_id) {
                push_unique(&mut removed_halfedges, he_id);
            } else {
                // already checked above
                self.halfedges[he_id].face = None;
                self.halfedges[he_id].next = None;
            }
        }

        #[cfg(feature = "rerun")]
        self.log_hes_rerun("deleted_by_face_deletion", &removed_halfedges);

        let mut removed_vertices = Vec::with_capacity(3);
        // Ordered for the same reason as `removed_halfedges`: the visit order
        // below decides which vertices are freed first and hence the returned
        // `removed_vertices` order.
        let mut touched_start_vertices: Vec<VertexId> = Vec::with_capacity(3);

        // Update connections from vertices to deleted halfedges
        for &he_id in &removed_halfedges {
            // The start of a removed member is derived from its twin; for a member
            // whose twin is missing/dead/twinless it cannot be resolved. Skipping the
            // cleanup leaves a stale entry in `outgoing_halfedges` that the periodic
            // `contains_key` retain passes purge; aborting the removal instead would
            // leave the face half-detached (some members already nulled) and break
            // its chain, which is the layer-4 corruption.
            let Some(start_v_id) = self.halfedges[he_id].start_vertex(self) else {
                continue;
            };
            if !touched_start_vertices.contains(&start_v_id) {
                touched_start_vertices.push(start_v_id);
            }
            if let Some(out_he_ids) = self.outgoing_halfedges.get_mut(start_v_id) {
                out_he_ids.retain(|&id| id != he_id);
            } else {
                error!("No outgoing halfedges found for vertex {start_v_id:?}");
            }
        }

        for start_v_id in touched_start_vertices.iter().copied() {
            // A vertex survives if it still has a live outgoing halfedge; in that
            // case refresh its seed pointer. Otherwise it is now isolated.
            let surviving_out_he = self
                .outgoing_halfedges
                .get(start_v_id)
                .and_then(|out_he_ids| out_he_ids.first().copied());

            if let Some(out_he_id) = surviving_out_he {
                if let Some(v) = self.vertices.get_mut(start_v_id) {
                    v.outgoing_halfedge = Some(out_he_id);
                } else {
                    error!("Vertex {start_v_id:?} not found");
                }
            } else {
                self.remove_only_vertex(start_v_id);
                removed_vertices.push(start_v_id);
            }
        }

        #[cfg(feature = "instrumentation")]
        self.probe_live_face_removal(&removed_halfedges, "remove_face_tail");

        for he_id in &removed_halfedges {
            self.halfedges.remove(*he_id);
        }

        // The seeds of the vertices at those halfedges were re-pointed above, but the entry
        // picked there can name a halfedge of the batch that was still live at the time, or
        // an interior one on a vertex this removal just put on the border.
        for start_v_id in touched_start_vertices.iter().copied() {
            self.repair_seed_after_removal(start_v_id);
        }

        // already checked at the start of the function
        self.forget_face_index(self.faces[face_id].index);
        self.faces.remove(face_id);
        #[cfg(feature = "instrumentation")]
        crate::record_face_death(face_id);

        // Every corner that survives now borders the hole this face leaves. Ring walks
        // (`outgoing_halfedges`, `faces`, `one_ring`, ...) rotate via `twin.next` and stop
        // at the first boundary halfedge, so they only see the whole fan when they start
        // from a boundary outgoing halfedge. The same goes for `Vertex::is_boundary`, which
        // only looks at the seed. A corner whose only face was this one went with it
        // (`removed_vertices` above) and has no seed left to point at the hole.
        for corner in corners {
            if self.vertices.contains_key(corner) {
                self.make_outgoing_halfedge_boundary_if_possible(corner);
            }
        }

        (removed_vertices, removed_halfedges)
    }

    /// All live halfedges whose `face` is `face_id`, sorted by key.
    ///
    /// Found locally rather than by scanning every halfedge, which made each face
    /// removal O(halfedges). The `next` chain from the face's seed halfedge finds
    /// the members of an intact face. A broken chain (twinless or dangling members,
    /// a `next` that leaves the face) can hide members from it, so the outgoing
    /// halfedges of every vertex the members touch, and their twins, are searched
    /// as well, growing the vertex set until no new member turns up. A member is
    /// missed only if it touches none of the face's vertices and the chain doesn't
    /// reach it. A seed that is dead or not a member leaves nothing to search from;
    /// only then are all halfedges scanned.
    ///
    /// Sorted by key so the result matches the slotmap-order scan this replaced:
    /// the callers free the members in this order, which decides which ids the
    /// next allocations reuse.
    pub(crate) fn face_members(&self, face_id: FaceId) -> Vec<HalfedgeId> {
        let mut members: Vec<HalfedgeId> = Vec::with_capacity(3);
        let mut vertices: Vec<VertexId> = Vec::with_capacity(3);

        let add =
            |he_id: HalfedgeId, members: &mut Vec<HalfedgeId>, vertices: &mut Vec<VertexId>| {
                let Some(he) = self.halfedges.get(he_id) else {
                    return false;
                };
                if he.face != Some(face_id) || members.contains(&he_id) {
                    return false;
                }
                members.push(he_id);
                push_unique(vertices, he.end_vertex);
                if let Some(twin) = he.twin.and_then(|t| self.halfedges.get(t)) {
                    push_unique(vertices, twin.end_vertex);
                }
                true
            };

        let mut he_id = self.faces.get(face_id).map(|f| f.halfedge);
        while let Some(id) = he_id {
            if !add(id, &mut members, &mut vertices) {
                break;
            }
            he_id = self.halfedges[id].next;
        }

        let scan = || {
            self.halfedges
                .iter()
                .filter(|(_, he)| he.face == Some(face_id))
                .map(|(he_id, _)| he_id)
                .collect_vec()
        };
        if members.is_empty() {
            return scan();
        }

        // `vertices` grows while it is walked.
        let mut i = 0;
        while let Some(&v_id) = vertices.get(i) {
            i += 1;
            let Some(out_he_ids) = self.outgoing_halfedges.get(v_id) else {
                continue;
            };
            for &out_he_id in out_he_ids {
                add(out_he_id, &mut members, &mut vertices);
                if let Some(twin_id) = self.halfedges.get(out_he_id).and_then(|he| he.twin) {
                    add(twin_id, &mut members, &mut vertices);
                }
            }
        }

        members.sort_unstable();

        #[cfg(feature = "instrumentation")]
        {
            let scanned = scan();
            if scanned != members {
                crate::mark_integrity_violation();
                eprintln!(
                    "FACE MEMBER SEARCH MISMATCH for face {face_id:?}: local {members:?}, scan {scanned:?}"
                );
            }
        }

        members
    }

    /// Drops a removed face's spatial index entries: its BVH leaf and its
    /// `index_to_face_id` entry. Without the latter the map grows with every face ever
    /// created and keeps naming dead faces.
    pub(crate) fn forget_face_index(&mut self, index: u32) {
        self.bvh.remove(index);
        self.index_to_face_id.remove(&index);
    }

    /// Deletes only a vertex, without deleting any faces or halfedges connected to it.
    pub fn remove_only_vertex(&mut self, vertex_id: VertexId) {
        self.outgoing_halfedges.remove(vertex_id);
        self.positions.remove(vertex_id);
        if let Some(normals) = &mut self.vertex_normals {
            normals.remove(vertex_id);
        }
        self.vertices.remove(vertex_id);
    }

    /// Deletes only a halfedge, without deleting any faces or vertices connected to it.
    /// No other halfedge is modified: the twin (if any) keeps its `twin` pointer,
    /// which now refers to a removed halfedge. The caller must re-pair the twin or
    /// remove it before its operation terminates (flap cleanup does both below).
    pub fn remove_only_halfedge(&mut self, he_id: HalfedgeId) {
        if let Some(he) = self.halfedges.get(he_id) {
            let start_v_id = he.start_vertex(self);
            if let Some(start_v_id) = start_v_id
                && let Some(hes) = self.outgoing_halfedges.get_mut(start_v_id)
            {
                hes.retain(|out_he_id| *out_he_id != he_id);
            }

            #[cfg(feature = "instrumentation")]
            self.probe_live_face_removal(&[he_id], "remove_only_halfedge");
            self.halfedges.remove(he_id);

            // The vertex that may have named it as its seed; see the helper's docs.
            if let Some(start_v_id) = start_v_id {
                self.repair_seed_after_removal(start_v_id);
            }
        }
    }

    pub fn remove_only_halfedge_and_twin(&mut self, he_id: HalfedgeId) {
        if let Some(he) = self.halfedges.get(he_id) {
            let start_v_id = he.start_vertex(self);
            if let Some(start_v_id) = start_v_id
                && let Some(hes) = self.outgoing_halfedges.get_mut(start_v_id)
            {
                hes.retain(|out_he_id| *out_he_id != he_id);
            }

            // Captured before the twin goes: its start is `he.end_vertex`, and the removal
            // below reseeds it.
            if let Some(twin_he_id) = he.twin {
                self.remove_only_halfedge(twin_he_id);
            }

            // The twin was just removed. `he_id`'s own twin pointer is left as-is
            // (dead reference inside this call); nothing else survives to re-pair.
            #[cfg(feature = "instrumentation")]
            self.probe_live_face_removal(&[he_id], "remove_only_halfedge_and_twin");
            self.halfedges.remove(he_id);

            if let Some(start_v_id) = start_v_id {
                self.repair_seed_after_removal(start_v_id);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use glam::{Mat4, vec3};

    use crate::{
        utils::{build_grid, extend_with, get_tracing_subscriber},
        *,
    };

    /// Removing a halfedge must not leave the seed of the vertex it started at dangling: the
    /// seed is a raw pointer into the halfedge slotmap, and only that vertex can have named
    /// it, so the removal is where it has to be repaired.
    #[test]
    fn removing_a_halfedge_repairs_the_seed_that_named_it() {
        let mut mesh = MeshGraph::new();
        mesh.add_face_from_positions(
            vec3(0.0, 0.0, 0.0),
            vec3(1.0, 0.0, 0.0),
            vec3(0.0, 1.0, 0.0),
        );
        mesh.rebuild_outgoing_halfedges();

        // A triangle corner has two outgoing halfedges, so after removing the one it is
        // seeded with there is still a live one to fall back to.
        let (v_id, seeded) = mesh
            .vertices
            .iter()
            .find_map(|(v_id, v)| {
                let out = mesh.outgoing_halfedges.get(v_id)?;
                let seed = v.outgoing_halfedge?;
                (out.len() >= 2).then_some((v_id, seed))
            })
            .expect("a corner with two outgoing halfedges");

        mesh.remove_only_halfedge(seeded);

        let seed = mesh.vertices[v_id].outgoing_halfedge;
        assert_ne!(
            seed,
            Some(seeded),
            "the seed still names the removed halfedge"
        );
        let seed = seed.expect("the vertex still has a live outgoing halfedge");
        assert!(
            mesh.halfedges.contains_key(seed),
            "the repaired seed {seed:?} is dead"
        );
        assert_eq!(
            mesh.halfedges[seed].start_vertex(&mesh),
            Some(v_id),
            "the repaired seed does not start at the vertex"
        );
    }

    /// A face of `mesh` none of whose edges lie on the boundary.
    fn interior_face(mesh: &MeshGraph) -> FaceId {
        mesh.faces
            .keys()
            .find(|&face_id| {
                mesh.faces[face_id].halfedges(mesh).all(|he_id| {
                    let twin_id = mesh.halfedges[he_id].twin.unwrap();
                    mesh.halfedges[twin_id].face.is_some()
                })
            })
            .unwrap()
    }

    fn has_member(mesh: &MeshGraph, face_id: FaceId) -> bool {
        mesh.halfedges.values().any(|he| he.face == Some(face_id))
    }

    /// The `next` chain stops after the seed and the last member is twinless, so
    /// the members after the seed are reachable only through the face's vertices.
    ///
    /// The twinless member is what the `rerun` logger sees first: it must skip a
    /// halfedge whose start vertex cannot be resolved instead of panicking.
    #[test]
    fn test_remove_face_broken_chain() {
        let mut mesh = build_grid(4);
        let face_id = interior_face(&mesh);
        let seed = mesh.faces[face_id].halfedge;
        let second = mesh.halfedges[seed].next.unwrap();
        let third = mesh.halfedges[second].next.unwrap();

        mesh.halfedges[seed].next = None;
        let twin = mesh.halfedges[third].twin.take().unwrap();
        mesh.halfedges[twin].twin = None;

        let (_, removed_halfedges) = mesh.remove_face(face_id);

        assert!(!mesh.faces.contains_key(face_id));
        assert!(!has_member(&mesh, face_id));
        // The twinless member is freed; the others become boundary halfedges of
        // their (interior) twins.
        assert_eq!(removed_halfedges, vec![third]);
        assert!(mesh.halfedges[seed].face.is_none());
        assert!(mesh.halfedges[second].face.is_none());
    }

    /// A seed that is not a member gives the local search nothing to start from.
    #[test]
    fn test_remove_face_foreign_seed() {
        let mut mesh = build_grid(4);
        let face_id = interior_face(&mesh);
        let other_face_id = mesh.faces.keys().find(|&f| f != face_id).unwrap();
        mesh.faces[face_id].halfedge = mesh.faces[other_face_id].halfedge;

        mesh.remove_face(face_id);

        assert!(!mesh.faces.contains_key(face_id));
        assert!(!has_member(&mesh, face_id));
        assert!(mesh.faces.contains_key(other_face_id));
    }

    #[test]
    fn test_remove_face() {
        get_tracing_subscriber();
        let mut meshgraph = MeshGraph::new();
        let p_c = vec3(0.0, 0.0, 0.0);
        let p_1 = vec3(0.0, 1.0, 0.0);
        let p_2 = vec3(-1.0, 0.5, 0.0);
        let p_3 = vec3(-1.0, -0.5, 0.0);
        let p_4 = vec3(0.0, -1.0, 0.0);
        let p_5 = vec3(1.0, -0.5, 0.0);
        let p_6 = vec3(1.0, 0.5, 0.0);

        let points = vec![p_c, p_1, p_2, p_3, p_4, p_5, p_6];
        let vertex_ids = extend_with(&mut meshgraph, &points.clone(), Mat4::default(), 5.0, 0);

        #[cfg(feature = "rerun")]
        {
            meshgraph.log_rerun();
            RR.flush_blocking().unwrap();
        }

        let face_count = meshgraph.faces.len();
        let face_id = meshgraph.vertices[vertex_ids[6]]
            .faces(&meshgraph)
            .next()
            .unwrap();
        meshgraph.remove_face(face_id);
        #[cfg(feature = "rerun")]
        {
            meshgraph.log_rerun();
            RR.flush_blocking().unwrap();
        }

        assert_eq!(meshgraph.faces.len(), face_count - 1);
    }
}

#[cfg(test)]
mod boundary_seed_tests {
    use crate::utils::build_grid;

    /// Ring walks rotate via `twin.next` and stop at the first boundary halfedge, so a
    /// vertex on a boundary has to be seeded with a boundary outgoing halfedge for the
    /// walk to see its whole fan (and for `Vertex::is_boundary` to answer correctly).
    /// Removing a face puts its corners on a boundary, so it must re-seed them.
    #[test]
    fn test_remove_face_seeds_corners_with_a_boundary_halfedge() {
        let base = build_grid(4);

        for face_id in base.faces.keys() {
            let mut mesh = base.clone();
            let corners: Vec<_> = mesh.faces[face_id].vertices(&mesh).collect();

            mesh.remove_face(face_id);

            for v in corners {
                if !mesh.vertices.contains_key(v) {
                    continue;
                }
                let boundary_out = mesh.outgoing_halfedges[v]
                    .iter()
                    .filter(|he_id| mesh.halfedges[**he_id].is_boundary())
                    .count();

                assert!(
                    mesh.vertices[v].is_boundary(&mesh),
                    "corner {v:?} of removed face {face_id:?} is not reported as boundary"
                );

                // With two boundary gaps (a corner already on the grid border) the
                // vertex has two fans and a walk can only see one of them.
                if boundary_out == 1 {
                    assert_eq!(
                        mesh.vertices[v].outgoing_halfedges(&mesh).count(),
                        mesh.outgoing_halfedges[v].len(),
                        "ring walk around {v:?} stopped early after removing {face_id:?}"
                    );
                }
            }
        }
    }
}

#[cfg(test)]
mod boundary_seed_after_ops_tests {
    use glam::vec3;

    use crate::MeshGraph;

    fn grid(n: usize, jitter: f32, seed: u64) -> MeshGraph {
        let mut s = seed;
        let mut rnd = move || {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            (s % 10000) as f32 / 10000.0 - 0.5
        };
        let mut positions = vec![];
        for j in 0..=n {
            for i in 0..=n {
                positions.push(vec3(
                    i as f32 + jitter * rnd(),
                    j as f32 + jitter * rnd(),
                    0.0,
                ));
            }
        }
        let id = |i: usize, j: usize| j * (n + 1) + i;
        let mut indices = vec![];
        for j in 0..n {
            for i in 0..n {
                indices.extend([id(i, j), id(i + 1, j), id(i + 1, j + 1)]);
                indices.extend([id(i, j), id(i + 1, j + 1), id(i, j + 1)]);
            }
        }
        MeshGraph::indexed_triangles(&positions, &indices)
    }

    /// Vertices that have a boundary outgoing halfedge but are not seeded with one.
    fn misseeded(mesh: &MeshGraph) -> usize {
        mesh.vertices
            .iter()
            .filter(|(v, vertex)| {
                mesh.boundary_outgoing_halfedge(*v).is_some() && !vertex.is_boundary(mesh)
            })
            .count()
    }

    #[test]
    fn test_collapse_leaves_boundary_vertices_seeded_with_a_boundary_halfedge() {
        let mut mesh = grid(4, 0.0, 1);
        mesh.collapse_until_edges_above_min_length(1.5 * 1.5, &mut Default::default());
        assert_eq!(misseeded(&mesh), 0);

        let mut mesh = grid(10, 0.6, 9 * 7919);
        mesh.collapse_until_edges_above_min_length(1.6 * 1.6, &mut Default::default());
        assert_eq!(misseeded(&mesh), 0);
    }

    #[test]
    fn test_subdivide_leaves_boundary_vertices_seeded_with_a_boundary_halfedge() {
        let mut mesh = grid(3, 0.0, 1);
        mesh.subdivide_until_edges_below_max_length(
            0.1,
            &mut Default::default(),
            &mut Default::default(),
        );
        assert_eq!(misseeded(&mesh), 0);
    }
}

/// The single-element operations (`flip_edge`, `collapse_edge`,
/// `merge_vertices_one_rings`) must leave every boundary vertex they touch seeded with a
/// boundary outgoing halfedge, like `remove_face` and the bulk ops do.
#[cfg(test)]
mod boundary_seed_single_op_tests {
    use glam::vec3;

    use crate::{HalfedgeId, MeshGraph, VertexId};

    const N: usize = 20;

    /// An `N x N` grid of unit quads, each split along the `(i, j)`-`(i + 1, j + 1)`
    /// diagonal, and the vertex ids by `(i, j)`.
    fn grid() -> (MeshGraph, Vec<VertexId>) {
        let mut positions = vec![];
        for j in 0..=N {
            for i in 0..=N {
                positions.push(vec3(i as f32, j as f32, 0.0));
            }
        }
        let mut indices = vec![];
        for j in 0..N {
            for i in 0..N {
                indices.extend([at(i, j), at(i + 1, j), at(i + 1, j + 1)]);
                indices.extend([at(i, j), at(i + 1, j + 1), at(i, j + 1)]);
            }
        }
        MeshGraph::indexed_triangles_and_vertex_ids(&positions, &indices)
    }

    fn at(i: usize, j: usize) -> usize {
        j * (N + 1) + i
    }

    fn he(mesh: &MeshGraph, v: &[VertexId], a: (usize, usize), b: (usize, usize)) -> HalfedgeId {
        mesh.halfedge_from_to(v[at(a.0, a.1)], v[at(b.0, b.1)])
            .expect("grid edge")
    }

    /// Vertices that have a boundary outgoing halfedge but are not seeded with one.
    fn misseeded(mesh: &MeshGraph) -> Vec<VertexId> {
        mesh.vertices
            .iter()
            .filter(|(v, vertex)| {
                mesh.boundary_outgoing_halfedge(*v).is_some() && !vertex.is_boundary(mesh)
            })
            .map(|(v, _)| v)
            .collect()
    }

    #[test]
    fn test_flip_edge_keeps_boundary_seeds() {
        for (a, b) in [((1, 0), (2, 1)), ((0, 1), (1, 1)), ((5, 5), (6, 6))] {
            let (mut mesh, v) = grid();
            assert!(misseeded(&mesh).is_empty());

            mesh.flip_edge(he(&mesh, &v, a, b));

            let (va, vb) = (v[at(a.0, a.1)], v[at(b.0, b.1)]);
            assert!(
                mesh.halfedge_from_to(va, vb).is_none(),
                "{a:?}-{b:?} not flipped"
            );

            assert_eq!(misseeded(&mesh), vec![], "flip {a:?}-{b:?}");
        }
    }

    /// Polling every edge as a candidate leaves the seeds untouched.
    ///
    /// `can_collapse_edge` used to seed the candidate's two endpoints (the ring walks its checks
    /// do), and a *rejected* candidate kept those seeds - so what the mesh was left with depended
    /// on the last edge polled: on the border, an interior seed on a boundary vertex, which
    /// stops `Vertex::is_boundary` and every ring walk short. The writes are gone (both checks
    /// take `&self`), and this is what keeps them gone.
    #[test]
    fn test_can_collapse_edge_leaves_boundary_seeds() {
        let (mesh, _) = grid();
        assert!(misseeded(&mesh).is_empty());

        let halfedges: Vec<HalfedgeId> = mesh.halfedges.iter().map(|(id, _)| id).collect();
        for he_id in halfedges {
            if !mesh.halfedges.contains_key(he_id) {
                continue;
            }
            mesh.can_collapse_edge(he_id);
            assert!(misseeded(&mesh).is_empty(), "polling {he_id:?}");
        }
    }

    #[test]
    fn test_collapse_edge_keeps_boundary_seeds() {
        for (a, b) in [((1, 1), (2, 1)), ((1, 0), (2, 0)), ((5, 5), (6, 5))] {
            let (mut mesh, v) = grid();
            let faces = mesh.faces.len();

            mesh.collapse_edge(he(&mesh, &v, a, b));

            assert!(mesh.faces.len() < faces, "{a:?}-{b:?} not collapsed");

            assert_eq!(misseeded(&mesh), vec![], "collapse {a:?}-{b:?}");
        }
    }

    #[test]
    fn test_merge_vertices_one_rings_keeps_boundary_seeds() {
        for (a, b) in [((0, 3), (2, 3)), ((5, 5), (7, 5))] {
            let (mut mesh, v) = grid();

            mesh.merge_vertices_one_rings(
                v[at(a.0, a.1)],
                v[at(b.0, b.1)],
                0.0,
                &mut Default::default(),
                &mut Default::default(),
            );

            assert!(
                !mesh.vertices.contains_key(v[at(b.0, b.1)]),
                "{a:?}-{b:?} not merged"
            );
            assert_eq!(misseeded(&mesh), vec![], "merge {a:?}-{b:?}");
        }
    }

    /// Raw `merge_vertices` re-seeds the survivor and its neighbours, next to the border
    /// and away from it.
    #[test]
    fn test_merge_vertices_keeps_boundary_seeds() {
        for (a, b) in [
            ((0, 3), (1, 3)),
            ((0, 3), (0, 4)),
            ((1, 0), (2, 1)),
            ((5, 0), (5, 1)),
            ((1, 1), (2, 1)),
            ((5, 5), (6, 6)),
        ] {
            let (mut mesh, v) = grid();

            let result = mesh.merge_vertices([v[at(a.0, a.1)], v[at(b.0, b.1)]]);

            assert!(
                !result.removed_vertices.is_empty(),
                "{a:?}-{b:?} not merged"
            );
            assert_eq!(misseeded(&mesh), vec![], "merge_vertices {a:?}-{b:?}");
        }
    }

    /// Welding two vertices next to the border only touches the faces around them. With
    /// boundary seeds kept, the border chain used to be followed all the way round and the
    /// whole border loop was welded into one vertex.
    #[test]
    fn test_merge_vertices_one_rings_near_border_stays_local() {
        for (a, b) in [
            ((0, 3), (1, 3)),
            ((0, 3), (0, 4)),
            ((0, 3), (2, 3)),
            ((5, 0), (5, 2)),
            ((5, 0), (5, 1)),
            ((10, 10), (12, 10)),
        ] {
            let (mut mesh, v) = grid();
            let (faces, vertices) = (mesh.faces.len(), mesh.vertices.len());

            mesh.merge_vertices_one_rings(
                v[at(a.0, a.1)],
                v[at(b.0, b.1)],
                0.0,
                &mut Default::default(),
                &mut Default::default(),
            );

            let removed_faces = faces as isize - mesh.faces.len() as isize;
            let removed_vertices = vertices as isize - mesh.vertices.len() as isize;
            assert!(
                (1..=12).contains(&removed_faces) && (1..=4).contains(&removed_vertices),
                "merge {a:?}-{b:?} removed {removed_faces} faces, {removed_vertices} vertices"
            );
            assert_eq!(misseeded(&mesh), vec![], "merge {a:?}-{b:?}");
        }
    }
}

/// The ops below leave a valid mesh but used to log at ERROR level: a corner that
/// `remove_face` had just deleted, a `halfedge_from_to` lookup of a vertex an earlier op
/// removed, and a weld refused because the vertex had only two edges left. Callers run
/// these hundreds of times per stroke, so anything they hit on purpose belongs at debug
/// level; a real fault still has to show up as an error.
#[cfg(test)]
mod log_noise_tests {
    use std::sync::{Arc, Mutex};

    use glam::vec3;
    use tracing::field::{Field, Visit};
    use tracing::{Event, Level, Subscriber};
    use tracing_subscriber::layer::{Context, Layer, SubscriberExt};

    use crate::{MeshGraph, VertexId};

    /// Collects the ERROR events emitted while it is the thread's default subscriber.
    #[derive(Clone, Default)]
    struct ErrorLog(Arc<Mutex<Vec<String>>>);

    struct Message(String);

    impl Visit for Message {
        fn record_debug(&mut self, field: &Field, value: &dyn std::fmt::Debug) {
            if field.name() == "message" {
                self.0 = format!("{value:?}");
            }
        }
    }

    impl<S: Subscriber> Layer<S> for ErrorLog {
        fn on_event(&self, event: &Event<'_>, _: Context<'_, S>) {
            if *event.metadata().level() != Level::ERROR {
                return;
            }
            let mut message = Message(String::new());
            event.record(&mut message);
            self.0
                .lock()
                .unwrap()
                .push(format!("{}: {}", event.metadata().target(), message.0));
        }
    }

    /// An `n x n` grid of unit quads, each split along the `(i, j)`-`(i + 1, j + 1)`
    /// diagonal.
    fn grid(n: usize) -> (MeshGraph, Vec<VertexId>) {
        let mut positions = vec![];
        for j in 0..=n {
            for i in 0..=n {
                positions.push(vec3(i as f32, j as f32, 0.0));
            }
        }
        let at = |i: usize, j: usize| j * (n + 1) + i;
        let mut indices = vec![];
        for j in 0..n {
            for i in 0..n {
                indices.extend([at(i, j), at(i + 1, j), at(i + 1, j + 1)]);
                indices.extend([at(i, j), at(i + 1, j + 1), at(i, j + 1)]);
            }
        }
        MeshGraph::indexed_triangles_and_vertex_ids(&positions, &indices)
    }

    /// Two 10x10 sheets whose facing borders are 0.1 apart.
    fn two_sheets() -> (MeshGraph, Vec<VertexId>) {
        let n = 10usize;
        let mut positions = vec![];
        for s in 0..2usize {
            for j in 0..=n {
                for i in 0..=n {
                    positions.push(vec3(i as f32 + s as f32 * (n as f32 + 0.1), j as f32, 0.0));
                }
            }
        }
        let at = |s: usize, i: usize, j: usize| s * (n + 1) * (n + 1) + j * (n + 1) + i;
        let mut indices = vec![];
        for s in 0..2 {
            for j in 0..n {
                for i in 0..n {
                    indices.extend([at(s, i, j), at(s, i + 1, j), at(s, i + 1, j + 1)]);
                    indices.extend([at(s, i, j), at(s, i + 1, j + 1), at(s, i, j + 1)]);
                }
            }
        }
        MeshGraph::indexed_triangles_and_vertex_ids(&positions, &indices)
    }

    #[test]
    fn test_merge_path_does_not_log_errors() {
        let log = ErrorLog::default();
        let subscriber = tracing_subscriber::registry().with(log.clone());
        let _guard = tracing::subscriber::set_default(subscriber);

        // Welding across the gap of two separate sheets: the rim runs into both borders,
        // so the planner refuses it and the repair path takes over. This is what used to
        // emit "Vertex not found" from `remove_face` and "Start vertex not found" from
        // `halfedge_from_to`, and "One rings are too small" once a weld had consumed the
        // faces of the next seam vertex.
        let (mut sheets, v) = two_sheets();
        for k in 1..4usize {
            sheets.merge_vertices_one_rings(
                v[k * 11 + 10],
                v[121 + k * 11],
                0.0,
                &mut Default::default(),
                &mut Default::default(),
            );
        }

        // Interior weld, border weld, collapse, flip and a raw merge on an open grid.
        let (mut mesh, v) = grid(20);
        let at = |i: usize, j: usize| v[j * 21 + i];
        mesh.merge_vertices_one_rings(
            at(10, 10),
            at(12, 10),
            0.0,
            &mut Default::default(),
            &mut Default::default(),
        );
        mesh.merge_vertices_one_rings(
            at(0, 3),
            at(1, 3),
            0.0,
            &mut Default::default(),
            &mut Default::default(),
        );
        let collapsed = mesh
            .halfedge_from_to(at(5, 5), at(6, 5))
            .expect("grid edge");
        mesh.collapse_edge(collapsed);
        mesh.merge_vertices([at(7, 7), at(9, 7)]);

        // A lookup of a vertex the collapse removed is "no edge", not an error.
        assert!(mesh.halfedge_from_to(at(6, 5), at(7, 5)).is_none());

        let errors = log.0.lock().unwrap();
        assert!(
            errors.is_empty(),
            "the merge path logged {} error(s): {:#?}",
            errors.len(),
            *errors
        );
    }
}

/// `flip_edge`'s precondition is a refusal, not a debug-only note.
///
/// It used to be a `debug_assert!`: a release build flipped anyway and left two edges between
/// the same two vertices, or a self-loop, which the halfedge structure cannot represent. The
/// predicate behind the refusal is public, so a caller can ask first instead of mirroring the
/// check and drifting from it.
#[cfg(test)]
mod flip_edge_precondition_tests {
    use glam::vec3;

    use crate::{HalfedgeId, MeshGraph, VertexId};

    const N: usize = 6;

    /// An `N x N` grid of unit quads, each split along the `(i, j)`-`(i + 1, j + 1)` diagonal.
    /// The diagonal of a quad has the quad's other two corners as its opposite pair, and they
    /// are *not* connected - so that one can be flipped. An axis-aligned edge of the grid has
    /// the diagonal as its opposite pair, and that edge exists - so it cannot.
    fn grid() -> (MeshGraph, Vec<VertexId>) {
        let mut positions = vec![];
        for j in 0..=N {
            for i in 0..=N {
                positions.push(vec3(i as f32, j as f32, 0.0));
            }
        }
        let mut indices = vec![];
        for j in 0..N {
            for i in 0..N {
                indices.extend([at(i, j), at(i + 1, j), at(i + 1, j + 1)]);
                indices.extend([at(i, j), at(i + 1, j + 1), at(i, j + 1)]);
            }
        }
        MeshGraph::indexed_triangles_and_vertex_ids(&positions, &indices)
    }

    fn at(i: usize, j: usize) -> usize {
        j * (N + 1) + i
    }

    fn he(mesh: &MeshGraph, v: &[VertexId], a: (usize, usize), b: (usize, usize)) -> HalfedgeId {
        mesh.halfedge_from_to(v[at(a.0, a.1)], v[at(b.0, b.1)])
            .expect("grid edge")
    }

    #[test]
    fn test_can_flip_edge_matches_what_flip_edge_does() {
        let (mut mesh, v) = grid();

        // The quad's other two corners are its own diagonal, so flipping this edge across
        // them would duplicate it.
        let across_the_diagonal = he(&mesh, &v, (0, 0), (1, 0));
        assert!(!mesh.can_flip_edge(across_the_diagonal));

        // The diagonal itself is fine: its opposite pair are the corners the diagonal does not
        // touch, and no edge joins them yet.
        let diagonal = he(&mesh, &v, (0, 0), (1, 1));
        assert!(mesh.can_flip_edge(diagonal));

        // A border edge has no second face to flip into.
        let border = he(&mesh, &v, (0, 0), (0, 1));
        assert!(!mesh.can_flip_edge(border));

        let faces_before = mesh.faces.len();
        let halfedges_before = mesh.halfedges.len();

        // The refusal leaves the mesh exactly as it was, in every build.
        mesh.flip_edge(across_the_diagonal);
        assert_eq!(mesh.faces.len(), faces_before);
        assert_eq!(mesh.halfedges.len(), halfedges_before);
        assert!(mesh.halfedge_from_to(v[at(0, 0)], v[at(1, 0)]).is_some());
        assert_eq!(
            crate::utils::mesh_invariant_violations(&mesh),
            Vec::<String>::new()
        );

        // The allowed flip happens.
        mesh.flip_edge(diagonal);
        assert!(mesh.halfedge_from_to(v[at(0, 0)], v[at(1, 1)]).is_none());
        assert_eq!(mesh.faces.len(), faces_before);
        assert_eq!(
            crate::utils::mesh_invariant_violations(&mesh),
            Vec::<String>::new()
        );
    }
}
