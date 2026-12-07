use crate::hash::{HashMap, HashSet};
use glam::{IVec2, Vec2};
use slotmap::{SecondaryMap, SlotMap, new_key_type};
use tracing::{error, instrument};

use crate::plane_slice::{Polygon2, PolygonTerminal};
#[cfg(feature = "rerun")]
use crate::utils::vec2_array;

new_key_type! { pub struct PolygonId; }

#[derive(Debug, Clone)]
pub struct HashGrid {
    map: HashMap<IVec2, Vec<(PolygonTerminal, PolygonId)>>,
    min_bounds: Vec2,
    cell_fac: Vec2,
    polygons: SlotMap<PolygonId, Polygon2>,
    polygon_cells: SecondaryMap<PolygonId, HashSet<IVec2>>,
    /// Two points closer than this (squared) are the same polygon vertex.
    match_tolerance_sqr: f32,
}

impl Default for HashGrid {
    fn default() -> Self {
        HashGrid {
            map: HashMap::default(),
            min_bounds: Vec2::ZERO,
            cell_fac: Vec2::ZERO,
            polygons: SlotMap::default(),
            polygon_cells: SecondaryMap::default(),
            match_tolerance_sqr: Self::DEFAULT_MATCH_TOLERANCE_SQR,
        }
    }
}

impl HashGrid {
    pub fn new(min_bounds: Vec2, max_bounds: Vec2) -> Self {
        let width = (max_bounds.x - min_bounds.x).max(0.0001);
        let height = (max_bounds.y - min_bounds.y).max(0.0001);

        let grid_size_x = width.sqrt().ceil();
        let grid_size_y = height.sqrt().ceil();

        let cell_fac = Vec2::new(grid_size_x / width, grid_size_y / height);

        HashGrid {
            map: HashMap::default(),
            min_bounds,
            cell_fac,
            polygons: SlotMap::default(),
            polygon_cells: SecondaryMap::default(),
            match_tolerance_sqr: Self::DEFAULT_MATCH_TOLERANCE_SQR,
        }
    }

    /// The match tolerance [`Self::new`] uses: squared distance `1e-6`.
    pub const DEFAULT_MATCH_TOLERANCE_SQR: f32 = 1e-6;

    /// How many f32 ulps of the largest coordinate [`Self::tolerance_for_bounds_sqr`] allows.
    ///
    /// One is not enough: two computations of the same point - a vertex against the crossing
    /// of an edge through it, or a duplicated vertex against its twin - differ in more than
    /// the last bit. Eight is far below any distance that means "a different point" at the
    /// scale of the mesh.
    pub const MATCH_TOLERANCE_ULPS: f32 = 8.0;

    /// A match tolerance for a grid over these bounds: a few ulps of the largest coordinate.
    ///
    /// What counts as the same point is a question about the *scale* of the geometry, not
    /// about an absolute distance. Two ends that differ by one ulp at a coordinate of 50 are
    /// 4e-6 apart, which is the same point; the same 4e-6 at a coordinate of 1000 is a
    /// different point. An absolute tolerance is wrong at one end of that range or the
    /// other, and `0.0` is wrong whenever two ends reach the same place by different
    /// arithmetic: it splits one contour into two at a seam nobody can see.
    pub fn tolerance_for_bounds_sqr(min_bounds: Vec2, max_bounds: Vec2) -> f32 {
        let scale = min_bounds
            .abs()
            .max(max_bounds.abs())
            .max_element()
            .max(1.0);
        let distance = Self::MATCH_TOLERANCE_ULPS * f32::EPSILON * scale;
        distance * distance
    }

    /// Sets the squared distance below which two line ends count as the same point.
    ///
    /// `0.0` matches bit-identical points only. Prefer
    /// [`Self::tolerance_for_bounds_sqr`], which is the same point up to f32 rounding; `0.0`
    /// only holds together where every end is computed identically *and* nothing else in the
    /// pipeline rounds differently, which is not a property a caller can enforce.
    pub fn with_match_tolerance_sqr(mut self, match_tolerance_sqr: f32) -> Self {
        self.match_tolerance_sqr = match_tolerance_sqr;
        self
    }

    /// Takes the polygon terminal nearest to `point`, if one is within the match
    /// tolerance, out of the grid.
    ///
    /// The nearest one, not the first one found: near a vertex lying close to the plane
    /// several terminals can sit within the tolerance of each other, and taking an
    /// arbitrary one closed polygons early and left stray pieces beside them.
    ///
    /// The 3x3 block of cells around `point` is searched because a match within the
    /// tolerance can lie across a cell border. That covers tolerances up to a cell size.
    #[instrument(skip(self))]
    pub fn try_take_connecting_polygon(
        &mut self,
        point: Vec2,
    ) -> Option<(PolygonTerminal, PolygonId)> {
        let center = self.vec2_to_grid(point);

        // (distance squared, cell, index in the cell)
        let mut best: Option<(f32, IVec2, usize)> = None;
        for dy in -1..=1 {
            for dx in -1..=1 {
                let key = center + IVec2::new(dx, dy);
                let Some(entries) = self.map.get(&key) else {
                    continue;
                };
                for (i, (terminal, polygon_id)) in entries.iter().enumerate() {
                    let Some(polygon) = self.polygons.get(*polygon_id) else {
                        error!("Polygon not found");
                        continue;
                    };
                    let Some(existing_point) = polygon.terminal(*terminal) else {
                        error!("Empty polygon");
                        continue;
                    };

                    let dist_sqr = existing_point.distance_squared(point);
                    let within = if self.match_tolerance_sqr > 0.0 {
                        dist_sqr < self.match_tolerance_sqr
                    } else {
                        existing_point == point
                    };
                    if within && best.is_none_or(|(best_dist, _, _)| dist_sqr < best_dist) {
                        best = Some((dist_sqr, key, i));
                    }
                }
            }
        }

        let (_, key, index) = best?;
        let entries = self.map.get_mut(&key)?;
        let (terminal, polygon_id) = entries.remove(index);

        // check if the other end of the polygon is still in the cell
        if !entries.iter().any(|(_, id)| *id == polygon_id)
            && let Some(cells) = self.polygon_cells.get_mut(polygon_id)
        {
            cells.retain(|k| *k != key);
        }

        Some((terminal, polygon_id))
    }

    pub fn remove_polygon_from_cell(&mut self, polygon_id: PolygonId, cell: IVec2) {
        self.map.entry(cell).and_modify(|e| {
            e.retain(|(_, id)| *id != polygon_id);
        });
    }

    pub fn insert_polygon_by_terminal(
        &mut self,
        terminal: PolygonTerminal,
        polygon_id: PolygonId,
        terminal_point: Vec2,
    ) {
        let key = self.vec2_to_grid(terminal_point);

        self.map
            .entry(key)
            .or_default()
            .push((terminal, polygon_id));

        self.polygon_cells
            .entry(polygon_id)
            .unwrap()
            .or_default()
            .insert(key);
    }

    pub fn insert_line(&mut self, point1: Vec2, point2: Vec2) {
        #[cfg(feature = "rerun")]
        {
            crate::RR
                .log("insert_line", &rerun::Clear::recursive())
                .unwrap();
            crate::RR
                .log(
                    "insert_line/line",
                    &rerun::LineStrips3D::new([[vec2_array(point1), vec2_array(point2)]]),
                )
                .unwrap();
        }

        if let Some((terminal1, polygon_id1)) = self.try_take_connecting_polygon(point1) {
            #[cfg(feature = "rerun")]
            self.polygons[polygon_id1].log_rerun("insert_line/existing_poly1");

            if let Some((terminal2, polygon_id2)) = self.try_take_connecting_polygon(point2) {
                #[cfg(feature = "rerun")]
                self.polygons[polygon_id2].log_rerun("insert_line/another_existing_poly2");

                self.merge_polygons(polygon_id1, terminal1, polygon_id2, terminal2);
            } else {
                self.extend_polygon(polygon_id1, terminal1, point2);
            }
        } else if let Some((terminal2, polygon_id2)) = self.try_take_connecting_polygon(point2) {
            #[cfg(feature = "rerun")]
            self.polygons[polygon_id2].log_rerun("insert_line/existing_poly2");

            self.extend_polygon(polygon_id2, terminal2, point1);
        } else {
            let new_polygon = Polygon2 {
                vertices: [point1, point2].into(),
            };
            let new_polygon_id = self.polygons.insert(new_polygon);

            self.insert_polygon_by_terminal(PolygonTerminal::Start, new_polygon_id, point1);
            self.insert_polygon_by_terminal(PolygonTerminal::End, new_polygon_id, point2);
        }
    }

    fn merge_polygons(
        &mut self,
        polygon_id1: PolygonId,
        terminal1: PolygonTerminal,
        polygon_id2: PolygonId,
        terminal2: PolygonTerminal,
    ) {
        if polygon_id1 == polygon_id2 {
            // this method is only called with valid polygon ids
            let polygon = &mut self.polygons[polygon_id1];
            polygon.close();

            return;
        }

        for cell in self.polygon_cells[polygon_id2].clone() {
            self.remove_polygon_from_cell(polygon_id2, cell);
        }
        self.polygon_cells.remove(polygon_id2);
        let polygon2 = self.polygons.remove(polygon_id2).unwrap();

        for cell in self.polygon_cells[polygon_id1].clone() {
            self.remove_polygon_from_cell(polygon_id1, cell);
        }
        let polygon1 = &mut self.polygons[polygon_id1];

        polygon1.merge_polygon(terminal1, polygon2, terminal2);

        if polygon1.vertices.is_empty() {
            return;
        }

        // checked that the polygon is not empty => we can unwrap the terminal vertices
        let start_point = polygon1.terminal(PolygonTerminal::Start).unwrap();
        let end_point = polygon1.terminal(PolygonTerminal::End).unwrap();

        #[cfg(feature = "rerun")]
        {
            crate::RR
                .log("insert_line", &rerun::Clear::recursive())
                .unwrap();
            polygon1.log_rerun("insert_line/merged");
        }

        self.insert_polygon_by_terminal(PolygonTerminal::Start, polygon_id1, start_point);
        self.insert_polygon_by_terminal(PolygonTerminal::End, polygon_id1, end_point);
    }

    fn extend_polygon(
        &mut self,
        polygon_id: PolygonId,
        terminal: PolygonTerminal,
        new_point: Vec2,
    ) {
        let polygon = &mut self.polygons[polygon_id];
        polygon.extend_by_line(terminal, new_point);

        #[cfg(feature = "rerun")]
        {
            crate::RR
                .log("insert_line", &rerun::Clear::recursive())
                .unwrap();
            polygon.log_rerun("insert_line/extended");
        }

        self.insert_polygon_by_terminal(terminal, polygon_id, new_point);
    }

    #[inline]
    fn vec2_to_grid(&self, point: Vec2) -> IVec2 {
        ((point - self.min_bounds) * self.cell_fac)
            .floor()
            .as_ivec2()
    }

    pub fn into_polygons(self) -> impl Iterator<Item = Polygon2> {
        self.polygons.into_iter().map(|(_, polygon)| polygon)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn grid(min: Vec2, max: Vec2) -> HashGrid {
        HashGrid::new(min, max)
            .with_match_tolerance_sqr(HashGrid::tolerance_for_bounds_sqr(min, max))
    }

    /// Rounding joins, an absolute distance of 1e-3 does not.
    ///
    /// At a coordinate of 50 an f32 ulp is 3.8e-6. Two line ends that far apart are one point
    /// computed twice, and exact matching leaves them as two contours - the reported
    /// "splits one contour into two". The tolerance that used to be the default (1e-3 of
    /// distance) went the other way and joined ends that really are different points.
    #[test]
    fn tolerance_joins_rounding_but_not_distinct_points() {
        let min = Vec2::splat(-50.0);
        let max = Vec2::splat(50.0);
        let end = Vec2::new(50.0, 12.0);
        let one_ulp = Vec2::new(f32::from_bits(end.x.to_bits() + 1), end.y);
        assert!(one_ulp.x > end.x, "one ulp has to be representable here");

        let mut rounded = grid(min, max);
        rounded.insert_line(Vec2::new(0.0, 0.0), end);
        rounded.insert_line(one_ulp, Vec2::new(10.0, 10.0));
        assert_eq!(
            rounded.into_polygons().count(),
            1,
            "one point up to rounding has to join"
        );

        let mut distinct = grid(min, max);
        distinct.insert_line(Vec2::new(0.0, 0.0), end);
        distinct.insert_line(end + Vec2::new(1e-3, 0.0), Vec2::new(10.0, 10.0));
        assert_eq!(
            distinct.into_polygons().count(),
            2,
            "points a real distance apart have to stay apart"
        );
    }

    /// The tolerance follows the geometry's scale, not a fixed distance.
    #[test]
    fn the_tolerance_scales_with_the_bounds() {
        let unit = HashGrid::tolerance_for_bounds_sqr(Vec2::splat(-1.0), Vec2::splat(1.0));
        let thousand =
            HashGrid::tolerance_for_bounds_sqr(Vec2::splat(-1000.0), Vec2::splat(1000.0));
        assert!(thousand > unit * 100.0, "{unit} vs {thousand}");
        // Below the old default of 1e-6 squared everywhere here, which joined 1e-3 of distance.
        assert!(thousand < 1e-6, "{thousand}");
    }
}
