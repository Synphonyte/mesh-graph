# Changelog

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [0.12.1] - 2026-12-07

- `plane_slice` matches the ends of neighbouring lines within a few ulps of the mesh's own
  scale instead of exactly. At a coordinate of 50 an f32 ulp is 4e-6, so two ends that reach the
  same place by different arithmetic - a snapped vertex against an interpolated crossing, a
  duplicate vertex against its twin - were left unjoined and one contour came back as two arcs.
  `HashGrid::tolerance_for_bounds_sqr` is the tolerance, and it stays far below the 1e-3 of
  distance the old default joined, so distinct crossings still stay distinct
- `flip_edge` refuses an invalid flip in every build instead of only asserting in debug and
  corrupting the mesh in release: a border edge, or a flip that would create a second edge
  between the two opposite corners. `MeshGraph::can_flip_edge` is the predicate, so a caller can
  ask before calling instead of mirroring the check

## [0.12.0] - 2026-12-07

- Added `collapse_until_edges_above_min_length_reporting`: the whole-mesh pass, reporting every
  vertex it moved or created. A caller that keeps per-vertex state next to the mesh (a collider,
  a cache) has to revisit exactly the vertices that changed; without the report it can only sync
  all of them. The seeded variant reports the same thing
- Added `subdivide_until_edges_below_max_length_around`: the subdivision half of the same
  story - a caller that moved a region made the edges incident to what it moved longer, so the
  pass is seeded there. It needs less growth than the collapse: a split moves no existing
  vertex, so only the halves a split creates can still be too long. Measured on a
  55,680-halfedge grid: 0.139 ms against 0.026 ms in band, and 0.213 against 0.037 ms for a
  stroke that stretches one vertex, with the same 18 halfedges added by both
- Added `subdivide_until_edges_below_max_length_reporting`: the whole-mesh subdivision,
  reporting every vertex it creates. A split leaves edges of its own - the halves, and the
  spokes to the opposite corners - and this pass only checks them against the maximum, so one
  can be shorter than the caller's minimum with nothing in the same cleanup noticing. Both
  reporting passes now fill their out-set unconditionally; the `marked_*` sets keep their
  conditional rule, which is the caller's protection set, not a change report
- `collapse_until_edges_above_min_length_around` now reports the vertices it moved and created
  (`moved_out`), pruned to live ids. A collapse to a midpoint lengthens some of the survivor's
  edges, so a pass that runs after it - the subdivision above all - has to be seeded where the
  collapse worked, not only where the caller did
- Added `collapse_until_edges_above_min_length_around`: the collapse pass seeded from the
  vertices a caller just changed, for the case that follows an initial whole-mesh pass (a brush
  stroke, a deformed patch, a weld's moved vertices). It measures the edges incident to the
  seeds instead of every edge of the mesh, and then keeps whatever its own work makes short:
  collapsing an edge moves its survivor, whose whole one-ring is re-measured and queued below
  the threshold, and a cleanup that splits a vertex contributes the split-off vertex's edges the
  same way. Unlike the `Selection`-scoped variant the region grows with the collapses, which is
  what lets it converge the region it reaches; geometry no collapse touches is never measured.
  Measured on a converged 55,680-halfedge grid, brush-stroke shaped work (30 strokes moving one
  vertex and its one-ring): 0.009 ms per stroke against 0.186 ms for the whole-mesh pass, with
  the same faces removed (18432 -> 18374 in both)
- `collapse_until_edges_above_min_length` no longer runs a whole-vertex seed pass. The seeds
  are maintained where they change: a removal repairs the vertex whose seed it can dangle, and
  `collapse_edge_inner` ends by re-seeding the survivor and anything the cleanup split off it
  (which is what `collapse_edge` already did as its wrapper, so both callers get it from the
  same place). `can_collapse_edge` and `can_collapse_edge_inner` no longer write the candidate's
  two seeds - they only did so for their own ring walks and never put them back, so a *rejected*
  candidate left the mesh with an interior seed on a boundary vertex and every later ring walk
  stopped short; both take `&self` now, which is a widening for callers. Measured on a 55,680-
  halfedge grid: a converged pass 0.183 -> 0.117 ms, at 118,160 halfedges 0.377 -> 0.250 ms; a
  run that collapses half the grid costs about 2-5% more (33.2 ms against 32.5 ms at 55,680),
  because the seed work is per collapse instead of once per run. The op's only remaining
  whole-mesh read is the candidate scan
- `collapse_until_edges_above_min_length` no longer scans the mesh to find the boundary and
  wires it opened. It records them where they form: before each collapse it takes the
  boundary around the collapsed edge's endpoints (the faces there are the only ones the
  collapse can remove), after it records the halves that region gained, and the closer's own
  removals are recorded the same way. That is two face-sized scans per collapse instead of a
  whole-mesh snapshot plus a whole-mesh boundary and wire scan per closer iteration; the ten
  recorded session replays went from 54-58 s to 44 s. The bookkeeping is by halfedge id, not
  by vertex pair, because the absorb and the cleanups' splits rewrite pairs but leave ids
  alone; the per-step "was it boundary before" comparison still uses pairs, through
  `VertexRenames`, so an edge rebuilt under a new id is not mistaken for one this op opened
- Removing a halfedge now repairs the seed of the vertex it started at: a seed is a raw
  pointer into the halfedge slotmap, so a removal anywhere left it dangling at a vertex
  whose own star need not have changed, and `Vertex::is_boundary` plus every ring walk
  then read the wrong fan until something rebuilt the whole mesh. Fixed at the removal
  sites (`remove_only_halfedge`, `remove_only_halfedge_and_twin`, `remove_face`,
  `remove_halfedge_face`, `collapse_edge`)
- `collapse_until_edges_above_min_length` only normalizes the vertex seeds instead of
  rebuilding every outgoing list: a converged pass went from 1.15 ms to 0.19 ms at
  58,016 halfedges, and the rebuild was ~80% of a brush stroke's collapse phase. The rebuild was re-imposing
  a canonical list order as well, and `merge_vertices_one_rings` read that order
  positionally, so the weld changed with it; those places choose by halfedge id now
- `merge_vertices_one_rings` no longer depends on the order of a vertex's outgoing list:
  the opened loop half, the region's breadth-first order and the face-removal batch are
  chosen by id rather than by list position, and the fan split in
  `split_disconnected_neighborhoods` starts its walks by id, so which fan keeps the
  original vertex id does not follow the list either. Pinned by
  `test_merge_one_ring_is_independent_of_outgoing_list_order`, which rotates every list
  before the merge and requires the same mesh back, ids included
- Added `MeshGraph::normalize_seeds`: the seed half of `rebuild_outgoing_halfedges`,
  11x cheaper (0.065 ms against 0.711 ms at 58,016 halfedges / 9,801 vertices) because
  it leaves the outgoing lists, which every removal already maintains, alone. Not a
  substitute where a consumer depends on the list *order* the rebuild imposes - the
  lists never differ in content, but ~800 of 1100 vertices differ in order per pass
- `seed_boundary_around` collects its centres in a set instead of scanning a `Vec` for
  each one, and re-seeds them through an uninstrumented helper: a caller that hands it a
  whole rebuilt star list paid a quadratic membership test and a tracing span per vertex
- Added `Selection::resolve_to_faces`: the explicit faces, plus the face of every
  selected halfedge and every face a selected vertex is a corner of. A halfedge covers
  the face it belongs to, not its twin's, so resolving a face to its halfedges and back
  does not grow the selection.
- The pending-edge scan behind `collapse_until_edges_above_min_length` and
  `subdivide_until_edges_below_max_length` is about 1.4x faster: it decides which half
  of an edge to measure from the twin's own pointer instead of asking the map whether
  the key is already there, and finds both endpoints with the ids it already has. A
  half-broken pair, one half live and the other's twin link gone, is still measured
  from the half that has the pointer. Measured from freestyle-sculpt: the scan's share
  of a 122,880-halfedge weld drops 4.3% -> 3.0%, and of 60 brush strokes on a
  58,230-halfedge sphere 12.9% -> 9.6%
- `project_local_point_and_get_location` decides which side of the surface a point is
  on from the vertex normals interpolated at the projection, not from one corner's
  normal. A single corner can point to the other side of the face near a sharp corner
  and invert inside/outside; without complete normals the face's own normal is used.
- Added `MeshGraph::cast_local_ray_and_get_face`: a ray cast that also names the face
  it hit. Callers used to cast a ray and then project the hit point back onto the mesh
  to find the face, which is a second BVH query and can name a face the ray did not
  hit.
- Documented that `merge_vertices_one_rings` does not join two vertices whose stars
  touch a border: it removes the faces around them and builds no band. To stitch two
  borders, use `merge_vertices` or `zip_coincident_patches`.
- Fixed `flip_edge`, `collapse_edge` and `merge_vertices_one_rings` leaving a
  boundary vertex next to the edited spot seeded with an interior halfedge, so
  `Vertex::is_boundary` returned `false` and ring walks stopped one step in.
  `merge_vertices` now re-seeds the survivor's neighbours as well.
- Fixed `merge_vertices_one_rings` next to the border of an open mesh welding the
  whole border loop into one vertex. It now only closes boundary loops the merge
  itself opened, and leaves the existing border alone.
- Fixed `remove_face` leaving the corners of the new hole seeded with an interior
  halfedge: ring walks (`faces`, `neighbours`, `one_ring`, ...) stopped part-way round
  them and `Vertex::is_boundary` returned `false`.
- Fixed `collapse_until_edges_above_min_length` collapsing edges far above the
  threshold (stale pending lengths) and missing faces in its inversion guard on
  boundary edges. Both turned faces inside out.
- Fixed `index_to_face_id` keeping an entry for every face ever created.
- Fixed `MeshGraph::triangles` merging positions up to ~3e-3 apart instead of 1e-5.
- Fixed `plane_slice` splitting outlines into stray pieces and duplicating edges that
  lie in the plane. `HashGrid` gained `with_match_tolerance_sqr`.
- `plane_slice` now scales `plane_constant` along with a non-unit `plane_normal`, so the
  plane is `plane_normal · p = plane_constant` as documented. Callers passing a non-unit
  normal with a constant meant for the normalized one must normalize the normal first.
- `rebuild_outgoing_halfedges` and `subdivide_edge` now seed boundary vertices with a
  boundary outgoing halfedge, like `remove_face`. After `collapse_until_*` and
  `subdivide_until_*`, `Vertex::is_boundary` and ring walks no longer miss part of a
  boundary vertex's fan.
- `make_outgoing_halfedge_boundary_if_possible` finds the boundary halfedge from any seed.
- `merge_vertices_one_rings` no longer flips a shared edge onto an existing edge.
- Documented the preconditions of the constructors, `add_face`, `flip_edge`,
  `plane_slice` and `apply_transform`, with debug-build checks where they are cheap.
- Added `zip_coincident_patches`: zips sheets that lie exactly face to face (both layers
  removed, coincident vertices fused). For welds, before merging. Never opens boundary
- Added `collapse_selected_until_edges_above_min_length` and
  `subdivide_selected_until_edges_below_max_length`, which restrict the edge-length
  cleanups to a `Selection` and keep that selection in step with the mesh they reshape:
  elements the operation destroys are dropped from it and elements it creates are added,
  so it never holds a dead id. The scope is `Selection::resolve_to_halfedges`, so a
  selected face puts all three of its edges in scope. The whole-mesh entry points are
  unchanged
- Added `ScopedCleanup`, returned by both scoped operations: the `EdgeLengthCleanup`
  outcome plus `added`/`removed` `SelectionEdit`s. Replaying `removed` then `added` onto
  the selection an operation started from reproduces the one it ended with, so a caller
  mirroring the selection elsewhere can follow along without re-scanning the mesh
- Added `Selection::retain_live`, which drops ids that no longer name a live element and
  returns exactly which ones. Removals are derived from the mesh's own keys rather than
  recorded per operation, so no removal site can be missed
- `SubdivideEdge`'s fields are now public and it derives `Debug`. The struct was public
  with private fields and no accessors, so `subdivide_edge` told external callers nothing
  about what it had created
- `merge_vertices_one_rings` plans its band from the boundary the star removals actually
  open (the rim), measured from the boundary it found at entry, and builds that plan when
  it consumes the whole rim. The old planner, which paired the pre-removal one-rings, is
  gone: where the rim plan applied it was rarely complete, and the cleanup already
  repairs the rest. It closes the extracted weld cases that used to leave
  holes. Its boundary bookkeeping covers only the region within three edges of the two
  vertices, so it adds no cost that grows with the mesh
- `merge_vertices_one_rings` no longer runs repair passes after the band (the hole
  closer and the parallel-edge weld): the band now closes what the removals open on its
  own. Where a lobe's zig-zag split would duplicate an existing edge, the planner falls
  back to a shortest-diagonal triangulation that avoids it, and failing that to a fan
  from a new vertex at the lobe's centroid; two disjoint rings whose seeded band clashes
  with existing edges get the shortest band that doesn't. Across 1,440 small-gap welds
  (40 merge orders) every one stays watertight and manifold, and a merge is slightly
  cheaper
- `merge_vertices_one_rings` now rejects a candidate face list that repeats a directed
  edge or carries a degenerate face, so a rim walk that visits a vertex twice (a
  pinched "bigon") falls back to the lobe planner, which splits it at the repeat, instead
  of planning the same rung twice. That duplicate made the plan incomplete and left the
  stars' rim open: a 0.25-gap weld at merge-order seed 12 ended with 9 boundary halfedges
- `merge_vertices_one_rings` leaves a rim that a coincident ring-vertex fusion opened to
  the band planner instead of taking the flip-and-collapse fast path, which collapses the
  merged edge but plans no faces and so could not close it. The 0.1-gap weld at n=10,
  merge-order seeds 5 and 30, ended with 15 and 35 boundary halfedges; the extracted
  gap-0.05 fixture closes as well
- `remove_face` finds the face's halfedges from the face itself instead of scanning
  every halfedge in the mesh, so its cost no longer grows with mesh size. Faces with
  broken `next` chains are still removed completely, and the removal order is
  unchanged. Together with the scoped boundary bookkeeping, a
  `merge_vertices_one_rings` call costs the same at every mesh size: about 0.1 ms on a
  983k-halfedge sphere, down from 10 ms
- `merge_vertices_one_rings` no longer leaves dead ids in the caller's marked sets, even
  when a set is kept across many calls, and no longer reports an id as both added and
  removed
- `collapse_until_edges_above_min_length` (and its selection-scoped variant) skips edges
  whose collapse would break the link condition, boundary edges included, and closes
  the holes its own removals open
- Every map and set in the crate uses a fixed-seed hasher, so the same input produces
  the same ids and the same mesh on every run. New dependency: `foldhash`
- Updated `bevy` to `0.20`, `parry3d` to `0.31` and `rerun` to `0.43`. The Bevy 0.20
  bump required no source changes; parry's composite point query now reports the
  sub-shape separately, so `MeshGraph`'s projections carry the triangle that answered
  in `PointProjection::subshape`
- `subdivide_edge` gives its new vertex a zero normal when the edge's endpoint normals
  are exact opposites, instead of writing NaN. Edges bridging two sheets that meet at a
  contact seam (welds) hit this: the NaN normal showed up in state dumps and, in callers
  that move vertices along normals without recomputing them, became a NaN position
- `Mesh::from(MeshGraph)` no longer inserts an empty `ATTRIBUTE_NORMAL` when the graph
  has no vertex normals; Bevy renders such a mesh with its default normal instead of
  receiving a normal attribute shorter than the vertex count
- Rerun logging skips a halfedge whose start vertex cannot be resolved (a twinless
  member of the face `remove_face` is freeing) instead of panicking, so the `rerun`
  feature no longer aborts a removal half-way and leaves the face half-detached

### Breaking Changes

- `faces_share_all_vertices` compares vertex ids instead of positions. Two faces of
  touching sheets over the same triangle, with distinct coincident vertices, are no
  longer a flap, so the neighborhood cleanup no longer deletes them (which opened a hole
  in both sheets)
- Every public `HashMap`/`HashSet` is now `mesh_graph::hash::HashMap`/`HashSet`
  (hashbrown with `foldhash::fast::FixedState`) instead of hashbrown's default-hasher
  types: the marked sets of `merge_vertices_one_rings`,
  `collapse_until_edges_above_min_length` and `subdivide_until_edges_below_max_length`,
  `Selection`'s fields and return values, `MeshGraph::index_to_face_id`,
  `halfedges_map` and the attribute maps of the integrations. Build them with
  `mesh_graph::hash::HashSet::default()` (or `HashMap::default()`); `new()` and
  `with_capacity()` do not exist for a non-default hasher

## [0.11.0] - 2026-09-13

- `collapse_until_edges_above_min_length` and `subdivide_until_edges_below_max_length`
  now pick the next edge from a binary heap, resolving equal-length ties
  deterministically and running 1.3–2.4x faster on production scans
- `collapse_until_edges_above_min_length` skips re-testing edges the inversion guard
  rejected unless an endpoint has moved, halving collapse time on the worst production
  mesh without losing any collapses
- `subdivide_until_edges_below_max_length` no longer panics on non-positive lengths, its
  work bound now scales with refinement depth, and it gained the tests it previously
  lacked
- Added a direct dependency on `ordered-float` (already in the tree via `parry3d`, no
  extra build)
- `collapse_until_edges_above_min_length` and `subdivide_until_edges_below_max_length`
  no longer hand back dead ids in their marked sets, so callers only receive live keys
- `Selection::resolve_to_halfedges` and `resolve_to_vertices` no longer panic on ids
  invalidated by an earlier operation; they skip and log instead
- `halfedges_map` no longer abandons the scan at the first twinless halfedge, which
  previously dropped edges from the caller's work set and could let a cleanup loop
  report `Converged` while the mesh still violated the threshold

### Breaking Changes

- `collapse_until_edges_above_min_length` and `subdivide_until_edges_below_max_length`
  now return `EdgeLengthCleanup` instead of `()`, reporting whether every edge ended up
  inside the length band

## [0.10.0] - 2026-09-10

- Hardened against panics and infinite loops.
- Fixed topology corruption in `collapse_until_edges_above_min_length`,
  `subdivide_until_edges_below_max_length` and `merge_vertices_one_rings`: dangling
  halfedge twins, faces with broken chains and holes left behind by one-ring merges.
- Added the optional `instrumentation` Cargo feature: topology validators, an op
  trace, a state-history ring and JSON state dump/resume (`MeshGraph::save_state` /
  `MeshGraph::load_state`) for debugging mesh corruption. Off by default; enabling
  the feature enables the validators. The costlier extras are opt-in at runtime with
  `MESH_GRAPH_STATE_HISTORY_LEN`, `MESH_GRAPH_HOLE_CHECK` and `MESH_GRAPH_TRACE`.

### Breaking Changes

- `MeshGraph::triangles` now returns `Option<Self>` instead of `Self`. It returns `None` if the number of vertex positions is not a multiple of 3 instead of panicking.
- `Face::normal_from_positions` now returns `Option<Vec3>` instead of `Vec3`. It returns `None` if there are fewer than 3 positions or the normal cannot be normalized.
- `Polygon2::terminal` now returns `Option<Vec2>` instead of `Vec2`. It returns `None` if the polygon is empty.

## [0.9.0] - 2026-08-31

- Updated dependencies `manifold-csg` to `0.4`, `parry3d` to `0.30` and `rerun` to `0.36`

## [0.8.0] - 2026-07-27

- Update dependencies `bevy` to `0.19` and `parry3d` to `0.29`

## [0.7.1] - 2026-07-27

- Added integration with `manifold-csg`
- Prevented potential endless loops

## [0.7.0] - 2026-06-17

- Updated dependencies rerun, parry3d, itertools and glam
- Fixed `merge_one_ring` edge cases
- A bunch of `edge` methods now return `Option<...>` because they can fail if given invalid `VertexId`s.
- Added `MeshGraph::merge_vertices`

## [0.6.0] - 2026-04-10

- Updated dependencies rerun and hashbrown

## [0.5.0] - 2026-03-14

- Updated parry and bevy dependencies
- All methods to add stuff to the mesh graph are now named `add_...`
- Similarly, all methods to remove stuff from the mesh graph are now named `remove_...`
- Added a bunch of methods to access and modify for example `merge_vertices_one_rings`

## [0.4.0] - 2025-12-22

- Changed the collapse edges to get min length edges to check if a potential edge collapse would
  lead to a self-intersection and then doesn't collapse it.
- Added `Face::normal()` and `Face::is_degenerate()`.
- Made `MeshGraph` construction from indexes vertices more robust.
  - To that end there is now a `MeshGraph::insert_or_get_edge()`.
  - And `MeshGraph::insert_face()` now requires all three halfedges as arguments.
- Implemented `MeshGraph::make_outgoing_halfedge_boundary_if_possible()` and added `MeshGraph::make_all_outgoing_halfedges_boundary_if_possible()`.

## [0.3.2] - 2025-10-16

- Fixed bevy integration (thanks to @madmaxio).
- Made `compute_transform_from_plane_into_xy` public.
- Added `Selection::grow()`.

## [0.3.1] - 2025-10-08

- Fixed BVH (re)building

## [0.3.0] (yanked) - 2025-10-07

- Made the mesh graph API a lot less prone to panic at the cost of some `Option` return types.
- Added `CircularHalfedgesIterator`.
- Updated dependencies

## [0.2.2] - 2025-07-22

- Added plane slicing

## [0.2.1] - 2025-06-23

- Added cleanup of zero faces when constructing a mesh graph from vertices

## [0.2.0] - 2025-05-29

- Added mesh graph creation from a triangle list
- Updated dependency parry3d to version 0.21
- Added serde support behind feature flag `serde`
- Renamed dissolve to collapse as it better describes the operation
- Fixed the cleanup algorithm after edge collapse

## [0.1.1] - 2025-05-14

- Walked back glam to version 0.29 to stay compatible with stuff

## [0.1.0] (yanked) - 2025-05-14

- Halfedge graph implementation
- Optional vertex normals
- Split edge
- Collapse edge
- Selection
- Bevy integration
- Rerun debug
