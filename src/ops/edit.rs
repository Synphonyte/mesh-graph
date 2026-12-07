use crate::hash::{HashMap, HashSet};
use glam::Vec3;
use itertools::Itertools;
use slotmap::SparseSecondaryMap;
use tracing::{error, instrument};

use super::remove::push_unique;
use crate::{FaceId, HalfedgeId, MeshGraph, VertexId, error_none, utils::unwrap_or_return};

pub struct MergeVertices {
    pub removed_vertices: Vec<VertexId>,
    pub removed_halfedges: Vec<HalfedgeId>,
    pub removed_faces: Vec<FaceId>,
}

impl MeshGraph {
    /// Merges the given vertices into a single vertex, reconnecting halfedges and faces as needed.
    #[instrument(skip_all)]
    pub fn merge_vertices(
        &mut self,
        vertices: impl IntoIterator<Item = VertexId>,
    ) -> MergeVertices {
        #[cfg(feature = "instrumentation")]
        crate::set_current_op("merge_vertices");
        #[cfg(feature = "instrumentation")]
        crate::probe_chain_begin(self);
        let vertex_ids: Vec<VertexId> = vertices
            .into_iter()
            .filter(|v| self.vertices.contains_key(*v))
            .unique()
            .collect();

        if vertex_ids.len() < 2 {
            return MergeVertices {
                removed_vertices: Vec::new(),
                removed_halfedges: Vec::new(),
                removed_faces: Vec::new(),
            };
        }

        let vertex_set: HashSet<VertexId> = vertex_ids.iter().copied().collect();
        let survivor_id = vertex_ids[0];

        // Compute average position
        let mut avg_pos = Vec3::ZERO;
        let mut count = 0.0;
        for &v_id in &vertex_ids {
            if let Some(&pos) = self.positions.get(v_id) {
                avg_pos += pos;
                count += 1.0;
            }
        }
        if count > 0.0 {
            avg_pos /= count;
        }

        // Find faces to remove: any face with 2+ vertices in the merge set becomes degenerate.
        //
        // Kept as a list next to the membership set: the order decides in which
        // order the faces and their halfedges are freed from the slotmaps (and
        // hence which ids the next allocations reuse) and what the caller gets
        // back in `removed_faces`. Draining a `HashSet` instead would tie all of
        // that to the set's iteration order, which follows the insertion history
        // rather than the mesh, so two equal meshes built in different orders
        // would take different repair paths.
        let mut faces_to_remove: Vec<FaceId> = Vec::new();
        let mut faces_to_remove_set: HashSet<FaceId> = HashSet::default();
        for &v_id in &vertex_ids {
            for face_id in self.vertex_adjacent_faces(v_id) {
                if faces_to_remove_set.contains(&face_id) {
                    continue;
                }
                if let Some(face) = self.faces.get(face_id) {
                    let merged_count = face
                        .vertices(self)
                        .filter(|v| vertex_set.contains(v))
                        .count();
                    if merged_count >= 2 {
                        faces_to_remove_set.insert(face_id);
                        faces_to_remove.push(face_id);
                    }
                }
            }
        }

        #[cfg(feature = "instrumentation")]
        crate::record_op_trace!(
            "merge_vertices({:?}): faces_to_remove={:?}",
            vertex_ids,
            faces_to_remove
        );

        // Determine which halfedges to remove vs make boundary (ordered, see above)
        let mut halfedges_to_remove: Vec<HalfedgeId> = Vec::new();
        let mut halfedges_to_remove_set: HashSet<HalfedgeId> = HashSet::default();
        for &face_id in &faces_to_remove {
            let face_hes: Vec<_> = self
                .halfedges
                .iter()
                .filter_map(|(he_id, he)| {
                    if he.face == Some(face_id) {
                        Some((he_id, *he))
                    } else {
                        None
                    }
                })
                .collect();

            for (he_id, he) in face_hes {
                if let Some(twin_id) = he.twin
                    && let Some(twin) = self.halfedges.get(twin_id)
                {
                    if twin.is_boundary()
                        || twin.face.is_some_and(|f| faces_to_remove_set.contains(&f))
                    {
                        if halfedges_to_remove_set.insert(he_id) {
                            halfedges_to_remove.push(he_id);
                        }
                        if halfedges_to_remove_set.insert(twin_id) {
                            halfedges_to_remove.push(twin_id);
                        }
                    } else {
                        // detach the surviving halfedge: it keeps its twin but no face
                        if let Some(he_mut) = self.halfedges.get_mut(he_id) {
                            he_mut.face = None;
                            he_mut.next = None;
                        }
                    }
                }
            }
        }

        // Remove faces from BVH and faces slotmap
        for &face_id in &faces_to_remove {
            if let Some(face) = self.faces.get(face_id) {
                let index = face.index;
                self.forget_face_index(index);
            }
            self.faces.remove(face_id);
        }

        // Collect outgoing halfedge cleanup info before removing halfedges
        // (start_vertex lookup needs the twin to be present)
        let mut outgoing_cleanup: Vec<(VertexId, HalfedgeId)> = Vec::new();
        for &he_id in &halfedges_to_remove {
            if let Some(he) = self.halfedges.get(he_id)
                && let Some(start_v_id) = he.start_vertex(self)
            {
                outgoing_cleanup.push((start_v_id, he_id));
            }
        }

        for (v_id, he_id) in outgoing_cleanup {
            if let Some(out_hes) = self.outgoing_halfedges.get_mut(v_id) {
                out_hes.retain(|id| *id != he_id);
            }
        }

        // Remove halfedges. The batch is symmetric: every removed halfedge's twin is
        // also in the batch (collected pairwise above), so no survivor references a
        // removed id.
        #[cfg(feature = "instrumentation")]
        self.probe_live_face_removal(&halfedges_to_remove, "merge_batch");
        for &he_id in &halfedges_to_remove {
            self.halfedges.remove(he_id);
        }

        let mut removed_vertices = Vec::with_capacity(vertex_ids.len() - 1);

        // Merge non-survivor vertices into survivor
        for &v_id in &vertex_ids[1..] {
            if !self.vertices.contains_key(v_id) {
                continue;
            }

            removed_vertices.push(v_id);

            // Get incoming halfedges to v_id (twins of outgoing halfedges from v_id)
            let incoming_he_ids: Vec<HalfedgeId> = self
                .outgoing_halfedges
                .get(v_id)
                .map(|out_hes| {
                    out_hes
                        .iter()
                        .filter_map(|he_id| self.halfedges.get(*he_id)?.twin)
                        .collect()
                })
                .unwrap_or_default();

            for he_id in incoming_he_ids {
                if let Some(he) = self.halfedges.get_mut(he_id) {
                    #[cfg(feature = "instrumentation")]
                    crate::record_op_trace!(
                        "merge_vertices: repoint end of {he_id:?} to {survivor_id:?}"
                    );
                    he.end_vertex = survivor_id;
                }
            }

            // Transfer outgoing halfedges to survivor
            let outgoing = self
                .outgoing_halfedges
                .get(v_id)
                .cloned()
                .unwrap_or_default();

            if let Some(entry) = self.outgoing_halfedges.entry(survivor_id) {
                entry.or_default().extend(outgoing);
            }

            self.remove_only_vertex(v_id);
        }

        let mut removed_halfedges: Vec<HalfedgeId> = halfedges_to_remove;
        let mut removed_faces: Vec<FaceId> = faces_to_remove;

        // Check if survivor still exists (could have been removed if all faces were removed)
        if !self.vertices.contains_key(survivor_id) {
            return MergeVertices {
                removed_vertices,
                removed_halfedges,
                removed_faces,
            };
        }

        // check just above
        self.positions[survivor_id] = avg_pos;

        // Clean up stale outgoing halfedges for survivor
        if let Some(out_hes) = self.outgoing_halfedges.get_mut(survivor_id) {
            out_hes.retain(|he_id| self.halfedges.contains_key(*he_id));
        }

        // Remove duplicate halfedges that now share the same edge after vertex merge
        {
            let out_hes = self
                .outgoing_halfedges
                .get(survivor_id)
                .cloned()
                .unwrap_or_default();

            let mut by_end: HashMap<VertexId, Vec<HalfedgeId>> = HashMap::default();
            // Distinct end vertices in `out_hes` order: the loop below frees
            // halfedges, so iterating the map itself would order those removals
            // by the map instead of by the star.
            let mut end_order: Vec<VertexId> = Vec::new();
            for &he_id in &out_hes {
                if let Some(he) = self.halfedges.get(he_id) {
                    let group = by_end.entry(he.end_vertex).or_default();
                    if group.is_empty() {
                        end_order.push(he.end_vertex);
                    }
                    group.push(he_id);
                }
            }

            let mut affected_vertices = HashSet::default();

            for end_v in end_order {
                let group = by_end[&end_v].clone();
                if group.len() < 2 {
                    continue;
                }

                // Pick best forward halfedge (prefer non-boundary)
                let best_fwd = group
                    .iter()
                    .copied()
                    .max_by_key(|&id| {
                        self.halfedges
                            .get(id)
                            .map_or(0u8, |h| if h.face.is_some() { 1 } else { 0 })
                    })
                    .unwrap();

                // Collect valid twins
                let twins: Vec<HalfedgeId> = group
                    .iter()
                    .filter_map(|&id| {
                        self.halfedges
                            .get(id)?
                            .twin
                            .filter(|t| self.halfedges.contains_key(*t))
                    })
                    .collect();

                // Pick best reverse halfedge (prefer non-boundary), but never the
                // forward halfedge itself: pairing a halfedge with itself writes a
                // self-twin, which strands it in later collapse re-pairs.
                let best_rev = twins
                    .iter()
                    .copied()
                    .filter(|&r| r != best_fwd)
                    .max_by_key(|&id| {
                        self.halfedges
                            .get(id)
                            .map_or(0u8, |h| if h.face.is_some() { 1 } else { 0 })
                    });

                // Update twin pointers
                if let Some(rev_id) = best_rev {
                    if let Some(he) = self.halfedges.get_mut(best_fwd) {
                        he.twin = Some(rev_id);
                    }
                    if let Some(he) = self.halfedges.get_mut(rev_id) {
                        he.twin = Some(best_fwd);
                    }
                }

                // A duplicate halfedge is a chain member of a live face, so removing it
                // in place would break that face's chain. Remove the affected faces first
                // (which detaches all their halfedges), then drop the leftover duplicates.
                //
                // `best_fwd`/`best_rev` are the survivors of the re-pair and must never
                // be dropped: after a merge re-points `end_vertex`s, a halfedge and its
                // own twin can share a group (zero-length edge), which puts the forward
                // halfedge into the twins list and the reverse halfedge into the group;
                // dropping either would strand the re-paired survivor twinless.
                let mut faces_to_drop: Vec<FaceId> = Vec::new();
                let mut duplicate_ids: Vec<HalfedgeId> = Vec::new();
                for &he_id in &group {
                    if he_id != best_fwd && Some(he_id) != best_rev {
                        push_unique(&mut duplicate_ids, he_id);
                        if let Some(he) = self.halfedges.get(he_id)
                            && let Some(face_id) = he.face
                            && !faces_to_drop.contains(&face_id)
                        {
                            faces_to_drop.push(face_id);
                        }
                    }
                }

                // Remove duplicate reverse halfedges
                for &twin_id in &twins {
                    if Some(twin_id) != best_rev && twin_id != best_fwd {
                        push_unique(&mut duplicate_ids, twin_id);
                        if let Some(he) = self.halfedges.get(twin_id)
                            && let Some(face_id) = he.face
                            && !faces_to_drop.contains(&face_id)
                        {
                            faces_to_drop.push(face_id);
                        }
                    }
                }

                for face_id in faces_to_drop {
                    let (v_ids, he_ids) = self.remove_face(face_id);
                    removed_faces.push(face_id);
                    removed_vertices.extend(v_ids);
                    for he_id in he_ids {
                        push_unique(&mut removed_halfedges, he_id);
                    }
                }

                // Drop any duplicates that survived the face removals (e.g. halfedges a
                // face removal keeps as detached boundary halves).
                let remaining: Vec<HalfedgeId> = duplicate_ids
                    .iter()
                    .copied()
                    .filter(|id| self.halfedges.contains_key(*id))
                    .collect();
                if !remaining.is_empty() {
                    // Duplicates whose partners are other duplicates in this same
                    // batch, or the re-paired `best_fwd`/`best_rev` pair (which point
                    // at each other) — nothing survives referencing a removed id.
                    #[cfg(feature = "instrumentation")]
                    self.probe_live_face_removal(&remaining, "merge_remaining");
                    for he_id in remaining {
                        self.halfedges.remove(he_id);
                        push_unique(&mut removed_halfedges, he_id);
                    }
                }

                affected_vertices.insert(end_v);
            }

            // Clean up outgoing halfedges for survivor
            if let Some(out_hes) = self.outgoing_halfedges.get_mut(survivor_id) {
                out_hes.retain(|he_id| self.halfedges.contains_key(*he_id));
            }

            // Clean up outgoing halfedges for affected adjacent vertices
            for v in affected_vertices {
                if let Some(out_hes) = self.outgoing_halfedges.get_mut(v) {
                    out_hes.retain(|he_id| self.halfedges.contains_key(*he_id));
                }
                let new_out = self
                    .outgoing_halfedges
                    .get(v)
                    .and_then(|hes| hes.first().copied());
                if let Some(vertex) = self.vertices.get_mut(v) {
                    vertex.outgoing_halfedge = new_out;
                }
            }
        }

        // Update outgoing_halfedge reference
        let new_outgoing = self
            .outgoing_halfedges
            .get(survivor_id)
            .and_then(|hes| hes.first().copied());

        if let Some(vertex) = self.vertices.get_mut(survivor_id) {
            vertex.outgoing_halfedge = new_outgoing;
        }

        // The removals and re-links leave arbitrary seeds on the survivor and its
        // neighbours, and they reach further than the `first()` reset above: re-pairing twins
        // can turn a neighbour's boundary seed into an interior one without the cleanup ever
        // touching that neighbour. Re-seed the survivor's whole ring, not just
        // `affected_vertices`.
        self.seed_boundary_around([survivor_id]);
        self.compute_vertex_normal(survivor_id);

        // Note: `merge_vertices` runs inside `merge_vertices_one_rings`; it is
        // validated but deliberately not pushed as a state-history step, so the
        // ring entries stay 1:1 with the host's journal steps (one
        // `merge_vertices_one_rings` = one step) and resume positions map
        // unambiguously to journal entries.
        #[cfg(feature = "instrumentation")]
        self.probe_chain_integrity("merge_vertices");

        MergeVertices {
            removed_vertices,
            removed_halfedges,
            removed_faces,
        }
    }

    /// Flips this edge so that it represents the other diagonal described by the quad formed by the two incident triangles.
    ///
    /// ```text
    ///     *                    *
    ///    / \                  / \
    ///   /   \                / ‖ \
    ///  /     \              /  ‖  \
    /// * ===== *     =>     *   ‖   *
    ///  \     /              \  ‖  /
    ///   \   /                \ ‖ /
    ///    \ /                  \ /
    ///     *                    *
    /// ```
    ///
    /// The edge must be interior (a face on both sides), and its two opposite vertices
    /// must be distinct and not connected already. On a boundary edge this does nothing. Flipping when
    /// the new edge already exists (e.g. an endpoint has only three neighbours) creates a
    /// duplicate edge; that is only checked in debug builds, since it costs a scan of a
    /// vertex's outgoing halfedges.
    #[instrument(skip(self))]
    /// Whether [`Self::flip_edge`] would give a valid mesh for this halfedge.
    ///
    /// `false` for an edge on the border (there is no second face to flip into), when the two
    /// opposite corners are the same vertex, or when they are already connected by an edge:
    /// flipping would create a second edge between them, which the halfedge structure cannot
    /// represent. [`Self::flip_edge`] refuses exactly these, and does nothing but log.
    pub fn can_flip_edge(&self, halfedge_id: HalfedgeId) -> bool {
        let Some(he) = self.halfedges.get(halfedge_id) else {
            return false;
        };
        let Some(twin_he) = he.twin.and_then(|twin_id| self.halfedges.get(twin_id)) else {
            return false;
        };
        let (Some(opposite_v_id), Some(twin_opposite_v_id)) = (
            he.next.and_then(|next_id| self.halfedges.get(next_id)),
            twin_he.next.and_then(|next_id| self.halfedges.get(next_id)),
        ) else {
            return false;
        };
        let (opposite_v_id, twin_opposite_v_id) =
            (opposite_v_id.end_vertex, twin_opposite_v_id.end_vertex);

        opposite_v_id != twin_opposite_v_id
            && self
                .halfedge_from_to(opposite_v_id, twin_opposite_v_id)
                .is_none()
    }

    pub fn flip_edge(&mut self, halfedge_id: HalfedgeId) {
        #[cfg(feature = "rerun")]
        self.log_he_rerun("flip", halfedge_id);

        #[cfg(feature = "instrumentation")]
        crate::record_op_trace!("flip_edge({halfedge_id:?})");

        let he = unwrap_or_return!(self.halfedges.get(halfedge_id), "Halfedge not found");

        let prev_he_id = unwrap_or_return!(he.prev(self), "Prev not found");
        let prev_he = unwrap_or_return!(self.halfedges.get(prev_he_id), "Prev not found");
        let start_v_id = prev_he.end_vertex;
        let prev_twin_he_id = unwrap_or_return!(prev_he.twin, "Prev twin not found");

        let next_he_id = unwrap_or_return!(he.next, "Next not found");
        let next_he = unwrap_or_return!(self.halfedges.get(next_he_id), "Next not found");
        let opposite_v_id = next_he.end_vertex;
        let next_twin_he_id = unwrap_or_return!(next_he.twin, "Next twin not found");

        let twin_he_id = unwrap_or_return!(he.twin, "Twin not found");
        let twin_he = unwrap_or_return!(self.halfedges.get(twin_he_id), "Twin not found");

        let twin_prev_he_id = unwrap_or_return!(twin_he.prev(self), "Prev not found");
        let twin_prev_he = unwrap_or_return!(self.halfedges.get(twin_prev_he_id), "Prev not found");
        let twin_start_v_id = twin_prev_he.end_vertex;
        let twin_prev_twin_he_id = unwrap_or_return!(twin_prev_he.twin, "Prev twin twin not found");

        let twin_next_he_id = unwrap_or_return!(twin_he.next, "Next not found");
        let twin_next_he = unwrap_or_return!(self.halfedges.get(twin_next_he_id), "Next not found");
        let twin_opposite_v_id = twin_next_he.end_vertex;
        let twin_next_twin_he_id = unwrap_or_return!(twin_next_he.twin, "Next twin twin not found");

        // The precondition used to be a `debug_assert!` only, so a release build performed the
        // flip and silently left two edges between the same two vertices - or a self-loop -
        // which the halfedge structure cannot represent. Ask first, then say so and stop: a
        // caller that wants to know before calling has `can_flip_edge`.
        if !self.can_flip_edge(halfedge_id) {
            error!(
                "flip_edge: {halfedge_id:?} cannot be flipped - it is a border edge, or the \
                 edge it would become ({opposite_v_id:?}-{twin_opposite_v_id:?}) is a self-loop \
                 or already exists"
            );
            debug_assert!(
                opposite_v_id != twin_opposite_v_id
                    && self
                        .halfedge_from_to(opposite_v_id, twin_opposite_v_id)
                        .is_none(),
                "flip_edge: the flipped edge {opposite_v_id:?}-{twin_opposite_v_id:?} is a self-loop or already exists"
            );
            return;
        }

        // checked at the start
        self.halfedges[halfedge_id].end_vertex = opposite_v_id;

        // checked above
        self.halfedges[prev_he_id].end_vertex = twin_opposite_v_id;
        self.make_twins(prev_he_id, twin_next_twin_he_id);
        // checked above
        self.halfedges[next_he_id].end_vertex = start_v_id;
        self.make_twins(next_he_id, prev_twin_he_id);

        self.remove_outgoing_halfedge(start_v_id, halfedge_id);
        self.remove_outgoing_halfedge(start_v_id, twin_next_he_id);
        self.add_outgoing_halfedge(start_v_id, prev_he_id);

        self.remove_outgoing_halfedge(opposite_v_id, prev_he_id);
        self.add_outgoing_halfedge(opposite_v_id, next_he_id);
        self.add_outgoing_halfedge(opposite_v_id, twin_he_id);

        // checked above
        self.halfedges[twin_he_id].end_vertex = twin_opposite_v_id;

        // checked above
        self.halfedges[twin_prev_he_id].end_vertex = opposite_v_id;
        self.make_twins(twin_prev_he_id, next_twin_he_id);

        // checked above
        self.halfedges[twin_next_he_id].end_vertex = twin_start_v_id;
        self.make_twins(twin_next_he_id, twin_prev_twin_he_id);

        self.remove_outgoing_halfedge(twin_start_v_id, twin_he_id);
        self.remove_outgoing_halfedge(twin_start_v_id, next_he_id);
        self.add_outgoing_halfedge(twin_start_v_id, twin_prev_he_id);

        self.remove_outgoing_halfedge(twin_opposite_v_id, twin_prev_he_id);
        self.add_outgoing_halfedge(twin_opposite_v_id, twin_next_he_id);
        self.add_outgoing_halfedge(twin_opposite_v_id, halfedge_id);

        // `add_outgoing_halfedge` just seeded all four corners with an interior halfedge.
        // On a corner that lies on the boundary, ring walks and `Vertex::is_boundary` need
        // a boundary seed instead.
        for v_id in [
            start_v_id,
            opposite_v_id,
            twin_start_v_id,
            twin_opposite_v_id,
        ] {
            self.make_outgoing_halfedge_boundary_if_possible(v_id);
        }

        // checked if halfedge exists above
        let face_id1 = unwrap_or_return!(self.halfedges[halfedge_id].face, "Face not found");
        let face1 = unwrap_or_return!(self.faces.get(face_id1), "Face not found");
        self.bvh
            .insert_or_update_partially(face1.aabb(self), face1.index, 0.0);

        // checked if halfedge exists above
        let face_id2 = unwrap_or_return!(self.halfedges[twin_he_id].face, "Face not found");
        let face2 = unwrap_or_return!(self.faces.get(face_id2), "Face not found");
        self.bvh
            .insert_or_update_partially(face2.aabb(self), face2.index, 0.0);
    }

    /// Makes two halfedges twins of each other. Doesn't change anything else
    pub fn make_twins(&mut self, he_id1: HalfedgeId, he_id2: HalfedgeId) {
        // Check both halfedges before writing any twin pointer, so a missing id cannot
        // leave a dangling half-pair behind.
        if !self.halfedges.contains_key(he_id1) || !self.halfedges.contains_key(he_id2) {
            error!("Halfedge not found in make_twins");
            return;
        }
        self.halfedges.get_mut(he_id1).unwrap().twin = Some(he_id2);
        self.halfedges.get_mut(he_id2).unwrap().twin = Some(he_id1);
    }

    /// Removes the outgoing halfedge from a vertex. Doesn't change anything else.
    #[instrument(skip(self))]
    pub fn remove_outgoing_halfedge(&mut self, vertex_id: VertexId, halfedge_id: HalfedgeId) {
        let outgoing_halfedges = unwrap_or_return!(
            self.outgoing_halfedges.get_mut(vertex_id),
            "No outgoing halfedges found"
        );

        outgoing_halfedges.retain(|he_id| *he_id != halfedge_id);
    }

    /// Adds the outgoing halfedge to a vertex and overrides the vertex.outgoing_halfedge
    #[instrument(skip(self))]
    pub fn add_outgoing_halfedge(&mut self, vertex_id: VertexId, outgoing_halfedge: HalfedgeId) {
        let vertex = unwrap_or_return!(self.vertices.get_mut(vertex_id), "Vertex not found");
        vertex.outgoing_halfedge = Some(outgoing_halfedge);

        let v_outgoing_halfedges = unwrap_or_return!(
            self.outgoing_halfedges.get_mut(vertex_id),
            "No outgoing halfedges found"
        );
        v_outgoing_halfedges.push(outgoing_halfedge);
    }

    /// Smooths the position of the vertex by computing the average of its own and its neighbors' positions and
    /// moving it there. Also called Laplacian Smoothing.
    #[instrument(skip_all)]
    pub fn smooth_vertices(&mut self, vertices: impl IntoIterator<Item = VertexId>) {
        let mut new_positions = SparseSecondaryMap::new();

        let mut affected_face_ids = HashSet::default();

        for vertex_id in vertices.into_iter() {
            let Some(pos) = self.compute_smoothed_vertex_pos(vertex_id) else {
                continue;
            };

            new_positions.insert(vertex_id, pos);

            // vertex checked if exists in `compute_smoothed_vertex_pos()`
            affected_face_ids.extend(self.vertices[vertex_id].faces(self));
        }

        for (vertex_id, &pos) in &new_positions {
            self.positions.insert(vertex_id, pos);
        }

        for vertex_id in new_positions.keys() {
            self.compute_vertex_normal(vertex_id);
        }

        for face_id in affected_face_ids {
            let Some(face) = self.faces.get(face_id) else {
                error!("Face {:?} does not exist", face_id);
                continue;
            };

            self.bvh
                .insert_or_update_partially(face.aabb(self), face.index, 0.0);
        }
    }

    /// Smooth the position of the vertex by computing the average of its own and its neighbors' positions and
    /// moving it there. Also called Laplacian Smoothing.
    ///
    /// > Note: If you want to smooth multiple vertices, use the `smooth_vertices` method instead of
    /// > calling this method multiple times.
    #[instrument(skip(self))]
    pub fn smooth_vertex(&mut self, vertex_id: VertexId) {
        let pos = unwrap_or_return!(
            self.compute_smoothed_vertex_pos(vertex_id),
            "Couldn't compute smoothed position"
        );

        self.positions.insert(vertex_id, pos);
        self.compute_vertex_normal(vertex_id);

        // vertex checked if exists in `compute_smoothed_vertex_pos()`
        for face_id in self.vertices[vertex_id].faces(self).collect_vec() {
            let Some(face) = self.faces.get(face_id) else {
                error!("Face {:?} does not exist", face_id);
                continue;
            };

            self.bvh
                .insert_or_update_partially(face.aabb(self), face.index, 0.0);
        }
    }

    #[instrument(skip(self))]
    fn compute_smoothed_vertex_pos(&mut self, vertex_id: VertexId) -> Option<Vec3> {
        let vertex = self.vertices.get(vertex_id)?;

        let mut pos = *self
            .positions
            .get(vertex_id)
            .or_else(error_none!("Position not found for id {vertex_id:?}"))?;

        let mut count = 1.0;
        for neighbor_v_id in vertex.neighbours(self) {
            let neighbor_pos = *self.positions.get(neighbor_v_id).or_else(error_none!(
                "Neighbor position not found for id {neighbor_v_id:?}"
            ))?;

            pos += neighbor_pos;
            count += 1.0;
        }

        pos /= count;

        Some(pos)
    }
}

#[cfg(test)]
mod tests {
    use glam::Vec3;

    use super::*;

    /// `merge_vertices` decides on the spot which faces and halfedges have to
    /// go, and the order it frees them in is visible afterwards: slotmap hands
    /// out the freed ids again to the next allocations, and the removal lists it
    /// returns drive the caller's bookkeeping. Collecting those into hash sets
    /// tied that order to the set's iteration order, so two equal meshes built
    /// in different orders left differently-keyed results.
    ///
    /// The hash seed is fixed, so the same mesh is rebuilt under keys of different
    /// versions instead (`mesh_with_key_generation`): same topology, different
    /// hashes, so any dependence on iteration order changes the result.
    #[test]
    fn test_merge_vertices_is_order_independent() {
        const GENERATIONS: u32 = 32;

        let mut fingerprints = std::collections::BTreeSet::new();

        for generation in 0..GENERATIONS {
            let mut mg = crate::utils::build_grid_into(
                crate::utils::mesh_with_key_generation(generation),
                4,
            );

            // Three mutually adjacent interior vertices: merging them collapses
            // a whole cluster of faces, so several halfedges are freed at once.
            let corners = [
                Vec3::new(1.0, 1.0, 0.0),
                Vec3::new(2.0, 1.0, 0.0),
                Vec3::new(2.0, 2.0, 0.0),
            ];
            let to_merge: Vec<VertexId> = corners
                .iter()
                .map(|target| {
                    mg.positions
                        .iter()
                        .find(|(_, pos)| *pos == target)
                        .map(|(v_id, _)| v_id)
                        .expect("grid vertex")
                })
                .collect();

            let removed = mg.merge_vertices(to_merge);

            // The freed slots are handed out again in reverse free order, so
            // allocating afterwards makes the removal order observable - that
            // is how it reaches the ops that run after this one.
            let reused: Vec<HalfedgeId> = (0..4)
                .map(|_| {
                    mg.halfedges.insert(crate::Halfedge {
                        twin: None,
                        next: None,
                        face: None,
                        end_vertex: VertexId::default(),
                    })
                })
                .collect();

            fingerprints.insert(crate::utils::strip_key_versions(&format!(
                "{} | removed {:?} {:?} {:?} | reused {reused:?}",
                crate::utils::topology_fingerprint(&mg),
                removed.removed_vertices,
                removed.removed_halfedges,
                removed.removed_faces,
            )));
        }

        assert_eq!(
            fingerprints.len(),
            1,
            "merge_vertices is not order-independent: the same input under \
             {GENERATIONS} key generations produced {} different results",
            fingerprints.len(),
        );
    }

    /// Merges `to_merge` and checks that the result lists exactly the vertices, halfedges
    /// and faces that are gone, each once.
    fn assert_merge_reports_its_removals(mg: &mut MeshGraph, to_merge: &[VertexId]) {
        let vertices_before: Vec<VertexId> = mg.vertices.keys().collect();
        let halfedges_before: Vec<HalfedgeId> = mg.halfedges.keys().collect();
        let faces_before: Vec<FaceId> = mg.faces.keys().collect();

        let removed = mg.merge_vertices(to_merge.iter().copied());

        fn check<K: slotmap::Key + std::fmt::Debug>(
            what: &str,
            reported: &[K],
            before: &[K],
            alive: impl Fn(K) -> bool,
        ) {
            let gone: HashSet<K> = before.iter().copied().filter(|&k| !alive(k)).collect();
            let reported_set: HashSet<K> = reported.iter().copied().collect();
            assert_eq!(
                reported.len(),
                reported_set.len(),
                "removed_{what} lists an id twice: {reported:?}"
            );
            assert_eq!(
                reported_set, gone,
                "removed_{what} doesn't match the {what} that are gone"
            );
        }

        check(
            "vertices",
            &removed.removed_vertices,
            &vertices_before,
            |v| mg.vertices.contains_key(v),
        );
        check(
            "halfedges",
            &removed.removed_halfedges,
            &halfedges_before,
            |he| mg.halfedges.contains_key(he),
        );
        check("faces", &removed.removed_faces, &faces_before, |f| {
            mg.faces.contains_key(f)
        });
    }

    fn vertex_at(mg: &MeshGraph, target: Vec3) -> VertexId {
        mg.positions
            .iter()
            .find(|(_, pos)| **pos == target)
            .map(|(v_id, _)| v_id)
            .expect("vertex at position")
    }

    /// Two grid vertices that share a neighbour but no face: after the merge, the survivor
    /// has two edges to that neighbour, and the duplicate-halfedge pass removes the faces
    /// on the dropped copies. Those must be reported like the degenerate ones.
    #[test]
    fn test_merge_vertices_reports_duplicate_edge_faces() {
        let mut mg = crate::utils::build_grid(4);
        let u = vertex_at(&mg, Vec3::new(1.0, 1.0, 0.0));
        let w = vertex_at(&mg, Vec3::new(1.0, 3.0, 0.0));

        assert_merge_reports_its_removals(&mut mg, &[u, w]);
    }

    /// Two triangles meeting only at `x`: merging their other corners `u` and `w` makes
    /// `u -> x` and `w -> x` duplicates, and dropping the second triangle leaves its third
    /// corner without an edge. That vertex is gone and must be reported.
    #[test]
    fn test_merge_vertices_reports_vertices_isolated_by_duplicate_removal() {
        let mut mg = MeshGraph::new();
        let x = mg.add_vertex(Vec3::new(0.0, 0.0, 0.0));
        let u = mg.add_vertex(Vec3::new(1.0, 0.0, 0.0));
        let p = mg.add_vertex(Vec3::new(1.0, 1.0, 0.0));
        let w = mg.add_vertex(Vec3::new(-1.0, 0.0, 0.0));
        let q = mg.add_vertex(Vec3::new(-1.0, -1.0, 0.0));
        mg.add_face_from_vertices(u, p, x).unwrap();
        mg.add_face_from_vertices(w, q, x).unwrap();

        assert_merge_reports_its_removals(&mut mg, &[u, w]);
        assert_eq!(mg.faces.len(), 1);
    }

    #[cfg(feature = "gltf")]
    #[test]
    fn test_merge_vertices_cube() {
        use crate::{integrations::gltf, utils::get_tracing_subscriber};

        get_tracing_subscriber();
        let mut meshgraph = gltf::load("src/ops/glb/cube.glb").unwrap();

        #[cfg(feature = "rerun")]
        meshgraph.log_rerun();

        let x0_vertices: Vec<VertexId> = meshgraph
            .positions
            .iter()
            .filter_map(|(v_id, pos)| if pos.x == 0.0 { Some(v_id) } else { None })
            .collect();

        let x0_count = x0_vertices.len();
        assert!(x0_count >= 2, "Expected at least 2 vertices with x=0");

        let MergeVertices {
            removed_vertices,
            removed_halfedges,
            removed_faces,
        } = meshgraph.merge_vertices(x0_vertices);

        #[cfg(feature = "rerun")]
        {
            meshgraph.log_rerun();
            crate::RR.flush_blocking().unwrap();
        }

        let remaining_x0: Vec<_> = meshgraph
            .positions
            .iter()
            .filter(|(_, pos)| pos.x == 0.0)
            .collect();

        assert_eq!(remaining_x0.len(), 1);

        assert_eq!(meshgraph.vertices.len(), 5);
        assert_eq!(meshgraph.halfedges.len(), 18);
        assert_eq!(meshgraph.faces.len(), 6);

        assert_eq!(removed_vertices.len(), 3);
        assert_eq!(removed_halfedges.len(), 18);
        assert_eq!(removed_faces.len(), 6);
    }

    #[cfg(feature = "gltf")]
    #[test]
    fn test_merge_vertices_cube_w_missing_triangle() {
        use crate::{integrations::gltf, utils::get_tracing_subscriber};

        get_tracing_subscriber();
        let mut meshgraph = gltf::load("src/ops/glb/cube_w_missing_triangle.glb").unwrap();

        #[cfg(feature = "rerun")]
        meshgraph.log_rerun();

        let x0_vertices: Vec<VertexId> = meshgraph
            .positions
            .iter()
            .filter_map(|(v_id, pos)| if pos.x == 0.0 { Some(v_id) } else { None })
            .collect();

        let x0_count = x0_vertices.len();
        assert!(x0_count >= 2, "Expected at least 2 vertices with x=0");

        let MergeVertices {
            removed_vertices,
            removed_halfedges,
            removed_faces,
        } = meshgraph.merge_vertices(x0_vertices);

        #[cfg(feature = "rerun")]
        {
            meshgraph.log_rerun();
            crate::RR.flush_blocking().unwrap();
        }

        let remaining_x0: Vec<_> = meshgraph
            .positions
            .iter()
            .filter(|(_, pos)| pos.x == 0.0)
            .collect();

        assert_eq!(remaining_x0.len(), 1);

        assert_eq!(meshgraph.vertices.len(), 5);
        assert_eq!(meshgraph.halfedges.len(), 18);
        assert_eq!(meshgraph.faces.len(), 6);

        assert_eq!(removed_vertices.len(), 3);
        assert_eq!(removed_halfedges.len(), 18);
        assert_eq!(removed_faces.len(), 5);
    }

    #[test]
    fn test_flip_edge() {
        let mut mesh_graph = MeshGraph::new();

        let v_id1 = mesh_graph.add_vertex(Vec3::new(-1.0, 1.0, 0.0));
        let v_id2 = mesh_graph.add_vertex(Vec3::new(-1.0, -1.0, 0.0));
        let v_id3 = mesh_graph.add_vertex(Vec3::new(1.0, -1.0, 0.0));
        let v_id4 = mesh_graph.add_vertex(Vec3::new(1.0, 1.0, 0.0));

        mesh_graph.add_face_from_vertices(v_id1, v_id2, v_id3);
        mesh_graph.add_face_from_vertices(v_id1, v_id3, v_id4);

        #[cfg(feature = "rerun")]
        mesh_graph.log_rerun();

        assert!(mesh_graph.halfedge_from_to(v_id2, v_id4).is_none());

        assert_eq!(mesh_graph.outgoing_halfedges[v_id1].len(), 3);
        assert_eq!(mesh_graph.outgoing_halfedges[v_id2].len(), 2);
        assert_eq!(mesh_graph.outgoing_halfedges[v_id3].len(), 3);
        assert_eq!(mesh_graph.outgoing_halfedges[v_id4].len(), 2);

        mesh_graph.flip_edge(mesh_graph.halfedge_from_to(v_id1, v_id3).unwrap());

        #[cfg(feature = "rerun")]
        {
            mesh_graph.log_rerun();
            crate::RR.flush_blocking().unwrap();
        }

        assert!(mesh_graph.halfedge_from_to(v_id1, v_id3).is_none());
        assert!(mesh_graph.halfedge_from_to(v_id2, v_id4).is_some());

        assert_eq!(mesh_graph.outgoing_halfedges[v_id1].len(), 2);
        assert_eq!(mesh_graph.outgoing_halfedges[v_id2].len(), 3);
        assert_eq!(mesh_graph.outgoing_halfedges[v_id3].len(), 2);
        assert_eq!(mesh_graph.outgoing_halfedges[v_id4].len(), 3);
    }
}
