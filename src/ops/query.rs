use glam::Vec3;
use itertools::Itertools;
use parry3d::{
    math::Pose,
    partitioning::Bvh,
    query::{
        PointProjection, PointQuery, PointQueryWithLocation, Ray, RayCast, RayIntersection,
        details::NormalConstraints,
    },
    shape::{CompositeShape, CompositeShapeRef, FeatureId, Shape, Triangle, TypedCompositeShape},
};
use tracing::instrument;

use crate::{Face, MeshGraph, error_none, utils::unwrap_or_return};

impl PointQuery for MeshGraph {
    #[inline]
    #[instrument(skip(self))]
    fn project_local_point(&self, point: Vec3, solid: bool) -> PointProjection {
        self.project_local_point_and_get_location(point, solid).0
    }

    fn project_local_point_and_get_feature(&self, point: Vec3) -> (PointProjection, FeatureId) {
        let (proj, face) = self.project_local_point_and_get_location(point, false);
        (proj, FeatureId::Face(face.index))
    }
}

impl PointQueryWithLocation for MeshGraph {
    type Location = Face;

    #[inline]
    #[instrument(skip(self))]
    fn project_local_point_and_get_location(
        &self,
        point: Vec3,
        solid: bool,
    ) -> (PointProjection, Self::Location) {
        self.project_local_point_and_get_location_with_max_dist(point, solid, f32::MAX)
            .unwrap()
    }

    /// Projects a point on `self`, with a maximum projection distance.
    #[instrument(skip(self))]
    fn project_local_point_and_get_location_with_max_dist(
        &self,
        point: Vec3,
        solid: bool,
        max_dist: f32,
    ) -> Option<(PointProjection, Self::Location)> {
        let (shape_id, mut proj, _) =
            CompositeShapeRef(self).project_local_point_and_get_location(point, max_dist, solid)?;
        // `project_local_point_and_get_feature` takes the projection straight from here, so
        // name the triangle that answered the same way parry's own composite impls do.
        proj.subshape = shape_id;

        let face_id = self
            .index_to_face_id
            .get(&shape_id)
            .or_else(error_none!("Face not found"))?;
        let face = self
            .faces
            .get(*face_id)
            .or_else(error_none!("Face not found"))?;

        // The side a point is on follows the vertex normals, not the face's own normal:
        // they describe the smoothed surface the mesh stands for, and the flat triangle's
        // normal can disagree with it. Interpolating matters - one corner's normal is only
        // correct at that corner, and near a sharp corner the three corners' normals can
        // straddle the face plane, so reading a single one can put the point on the wrong
        // side. Without complete normals the flat face normal keeps at least the meaning
        // of the answer (which side of the surface) instead of parry's "lies on the mesh".
        let normal = self
            .interpolated_vertex_normal(face, proj.point)
            .or_else(|| self.triangle(face.index).normal());

        if let Some(normal) = normal {
            proj.is_inside = (point - proj.point).dot(normal) <= 0.0;
        }

        Some((proj, *face))
    }
}

impl MeshGraph {
    /// The vertex normals of `face` interpolated at `point`, which is expected to lie on
    /// the face.
    ///
    /// `None` when the mesh has no vertex normals, when one of the face's corners has
    /// none, or when the interpolated normal vanishes (corners pointing in opposite
    /// directions). The caller then uses the face's own normal: a partial sum would
    /// describe a surface none of the corners has.
    fn interpolated_vertex_normal(&self, face: &Face, point: Vec3) -> Option<Vec3> {
        let normals = self.vertex_normals.as_ref()?;

        let mut vertices = face.vertices(self);
        let (a, b, c) = (vertices.next()?, vertices.next()?, vertices.next()?);
        let (pos_a, pos_b, pos_c) = (
            *self.positions.get(a)?,
            *self.positions.get(b)?,
            *self.positions.get(c)?,
        );

        // `point` lies on the face, and parry's triangle point query already answers where
        // on it: its barycentric coordinates are in the order the triangle was built in, so
        // they weight the corners in the order `face.vertices` yields them.
        let triangle = Triangle::new(pos_a, pos_b, pos_c);
        let (_, location) = triangle.project_local_point_and_get_location(point, true);
        let [weight_a, weight_b, weight_c] = location.barycentric_coordinates()?;

        let normal =
            *normals.get(a)? * weight_a + *normals.get(b)? * weight_b + *normals.get(c)? * weight_c;

        // Only the direction is used to pick a side, and a cancelled-out normal has none.
        (normal.length_squared() > 1e-12).then_some(normal)
    }
}

impl RayCast for MeshGraph {
    #[inline]
    #[instrument(skip(self))]
    fn cast_local_ray(&self, ray: &Ray, max_time_of_impact: f32, solid: bool) -> Option<f32> {
        CompositeShapeRef(self)
            .cast_local_ray(ray, max_time_of_impact, solid)
            .map(|hit| hit.1)
    }

    #[inline]
    #[instrument(skip(self))]
    fn cast_local_ray_and_get_normal(
        &self,
        ray: &Ray,
        max_time_of_impact: f32,
        solid: bool,
    ) -> Option<RayIntersection> {
        CompositeShapeRef(self)
            .cast_local_ray_and_get_normal(ray, max_time_of_impact, solid)
            .map(|(_, res)| res)
    }
}

impl MeshGraph {
    /// Casts a ray and returns the face it hit, alongside the hit itself.
    ///
    /// [`RayCast::cast_local_ray_and_get_normal`] drops which triangle answered, so a
    /// caller that needs the face used to cast the ray and then project the hit point
    /// back onto the mesh. That second query is a full BVH query of its own, and it can
    /// name a different face than the ray hit - a hit on an edge shared by two faces, or
    /// a point equidistant from a sheet behind the hit.
    ///
    /// The returned hit reports the hit point's normal for the triangle that was hit, the
    /// same way [`RayCast`] does.
    pub fn cast_local_ray_and_get_face(
        &self,
        ray: &Ray,
        max_time_of_impact: f32,
        solid: bool,
    ) -> Option<(Face, RayIntersection)> {
        let (shape_id, hit) = CompositeShapeRef(self).cast_local_ray_and_get_normal(
            ray,
            max_time_of_impact,
            solid,
        )?;

        let face_id = self
            .index_to_face_id
            .get(&shape_id)
            .or_else(error_none!("Face not found"))?;
        let face = self
            .faces
            .get(*face_id)
            .or_else(error_none!("Face not found"))?;

        Some((*face, hit))
    }
}

impl CompositeShape for MeshGraph {
    #[instrument(skip(self, f))]
    fn map_part_at(
        &self,
        shape_id: u32,
        f: &mut dyn FnMut(Option<&Pose>, &dyn Shape, Option<&dyn NormalConstraints>),
    ) {
        let tri = self.triangle(shape_id);
        let normal_constraints = Default::default(); // self.triangle_normal_constraints(face_id);
        f(None, &tri, normal_constraints)
    }

    fn bvh(&self) -> &Bvh {
        &self.bvh
    }
}

impl TypedCompositeShape for MeshGraph {
    type PartShape = Triangle;
    type PartNormalConstraints = ();

    #[instrument(skip(self, f))]
    fn map_typed_part_at<T>(
        &self,
        shape_id: u32,
        mut f: impl FnMut(Option<&Pose>, &Self::PartShape, Option<&Self::PartNormalConstraints>) -> T,
    ) -> Option<T> {
        let tri = self.triangle(shape_id);
        let pseudo_normals = None; // self.triangle_normal_constraints(face_id);
        Some(f(None, &tri, pseudo_normals.as_ref()))
    }

    #[instrument(skip(self, f))]
    fn map_untyped_part_at<T>(
        &self,
        shape_id: u32,
        mut f: impl FnMut(Option<&Pose>, &dyn Shape, Option<&dyn NormalConstraints>) -> T,
    ) -> Option<T> {
        let tri = self.triangle(shape_id);
        let pseudo_normals = Default::default(); // self.triangle_normal_constraints(face_id);
        Some(f(None, &tri, pseudo_normals))
    }
}

impl MeshGraph {
    #[instrument(skip(self))]
    pub fn triangle(&self, shape_id: u32) -> Triangle {
        let face_id = unwrap_or_return!(
            self.index_to_face_id.get(&shape_id),
            "Index not found",
            Triangle::default()
        );

        let face = unwrap_or_return!(
            self.faces.get(*face_id),
            "Face not found",
            Triangle::default()
        );

        let pos = face
            .vertices(self)
            .filter_map(|v_id| {
                self.positions
                    .get(v_id)
                    .or_else(error_none!("Position not found"))
            })
            .collect_vec();

        if pos.len() < 3 {
            return Triangle::default();
        }

        Triangle::new(
            Vec3::new(pos[0].x, pos[0].y, pos[0].z),
            Vec3::new(pos[1].x, pos[1].y, pos[1].z),
            Vec3::new(pos[2].x, pos[2].y, pos[2].z),
        )
    }

    // TODO : is this necessary?
    // pub fn triangle_normal_constraints(&self, face_id: FaceId) -> Option<TrianglePseudoNormals> {
    //     if let Some(vertex_normals) = &self.vertex_normals {
    //         let triangle = self.triangle(face_id);
    //         let pseudo_normals = self.pseudo_normals.as_ref()?;
    //         let edges_pseudo_normals = pseudo_normals.edges_pseudo_normal[i as usize];

    //         // TODO: could the pseudo-normal be pre-normalized instead of having to renormalize
    //         //       every time we need them?
    //         Some(TrianglePseudoNormals {
    //             face: triangle.normal()?,
    //             edges: [
    //                 Unit::try_new(edges_pseudo_normals[0], 1.0e-6)?,
    //                 Unit::try_new(edges_pseudo_normals[1], 1.0e-6)?,
    //                 Unit::try_new(edges_pseudo_normals[2], 1.0e-6)?,
    //             ],
    //         })
    //     } else {
    //         None
    //     }
    // }
}

#[cfg(test)]
mod tests {
    use slotmap::SecondaryMap;

    use super::*;

    #[test]
    fn point_projection_names_the_triangle_that_answered() {
        let mut mesh_graph = MeshGraph::new();
        // Added first, so the triangle that answers gets a non-zero index: `subshape` is 0
        // by default and only a non-zero index proves it was filled in.
        mesh_graph.add_face_from_positions(
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(11.0, 0.0, 0.0),
            Vec3::new(10.0, 1.0, 0.0),
        );
        let face_id = mesh_graph
            .add_face_from_positions(
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
            )
            .face_id;
        mesh_graph.rebuild_bvh();

        let (projection, hit_face) =
            mesh_graph.project_local_point_and_get_location(Vec3::new(0.2, 0.2, 1.0), false);

        assert_eq!(
            mesh_graph.index_to_face_id.get(&hit_face.index),
            Some(&face_id)
        );
        assert_eq!(
            projection.subshape, hit_face.index,
            "the projection should name the triangle that answered"
        );
    }

    /// The side a projected point is on follows the normal interpolated at the projection
    /// over the face's three corner normals, not the normal of one corner.
    #[test]
    fn point_projection_interpolates_the_corner_normals() {
        let mut mesh_graph = MeshGraph::new();
        let face_id = mesh_graph
            .add_face_from_positions(
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
            )
            .face_id;
        mesh_graph.rebuild_bvh();

        let face = mesh_graph.faces[face_id];
        // The face winds counter-clockwise around +Z. Hand-set corner normals that
        // disagree: the corner the projection used to read (the face's first one) points
        // up, the other two point down. Interpolated at the centroid that is
        // `(Z - Z - Z) / 3`, so a point below the face is on the side the interpolated
        // normal points to - outside - while the read corner alone would call it inside.
        let mut normals = SecondaryMap::new();
        for (index, v_id) in face.vertices(&mesh_graph).enumerate() {
            normals.insert(v_id, if index == 0 { Vec3::Z } else { Vec3::NEG_Z });
        }
        mesh_graph.vertex_normals = Some(normals);

        let centroid = face.center(&mesh_graph);
        let below = centroid + Vec3::NEG_Z * 0.1;
        let (projection, _) = mesh_graph.project_local_point_and_get_location(below, true);

        assert!(
            (projection.point - centroid).length() < 1e-5,
            "the point below the centroid should project onto it, got {:?}",
            projection.point
        );
        assert!(
            !projection.is_inside,
            "the interpolated normal points down, so a point below the face is outside"
        );
    }

    /// With a corner normal missing there is nothing to interpolate, so the side test falls
    /// back to the face's own normal instead of a partial sum.
    #[test]
    fn point_projection_falls_back_to_the_face_normal_without_all_corner_normals() {
        let mut mesh_graph = MeshGraph::new();
        let face_id = mesh_graph
            .add_face_from_positions(
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
            )
            .face_id;
        mesh_graph.rebuild_bvh();

        let face = mesh_graph.faces[face_id];
        let mut normals = SecondaryMap::new();
        for (index, v_id) in face.vertices(&mesh_graph).enumerate() {
            if index < 2 {
                normals.insert(v_id, Vec3::Z);
            }
        }
        mesh_graph.vertex_normals = Some(normals);

        let centroid = face.center(&mesh_graph);
        let below = centroid + Vec3::NEG_Z * 0.1;
        let (projection, _) = mesh_graph.project_local_point_and_get_location(below, true);

        assert!(
            projection.is_inside,
            "the face normal points up, so a point below the face is inside"
        );
    }

    /// `cast_local_ray_and_get_face` names the triangle the ray hit, in the same query.
    #[test]
    fn ray_cast_names_the_face_it_hit() {
        let mut mesh_graph = MeshGraph::new();
        // A far and a near triangle, both facing +Z.
        mesh_graph.add_face_from_positions(
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        );
        let near = mesh_graph
            .add_face_from_positions(
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(1.0, 0.0, 1.0),
                Vec3::new(0.0, 1.0, 1.0),
            )
            .face_id;
        mesh_graph.rebuild_bvh();

        let ray = Ray::new(Vec3::new(0.2, 0.2, 5.0), Vec3::NEG_Z);
        let (face, hit) = mesh_graph
            .cast_local_ray_and_get_face(&ray, f32::MAX, true)
            .expect("the ray should hit the near triangle");

        assert_eq!(face.id, near);
        assert!((hit.time_of_impact - 4.0).abs() < 1e-5);
        assert!(
            hit.normal.z > 0.9,
            "the hit should report the normal of the triangle that answered, got {:?}",
            hit.normal
        );
    }
}
