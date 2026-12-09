//! `assemble.settle_topology` of a domain on the exact plane under `PLANAR_POLYGONS_V1` (the law the materializer runs under
//! `SILHOUETTE_TOPOLOGY_V1`) as the tick reads it (MATERIALIZE_PREFIX_TICK_V1). On the exact plane the lift writes `(None, None)` for every vertex,
//! so no polygon is split (`_split_reason` answers `None`) and the polygons stay as the tessellation made them; what is left is the numbers of the
//! law, read from the tessellation's tally in the reference's order (the partition's only when they are not zero).

use cftuv_mesh::partition::{
    DIAGONALS, FACES_EMITTED, PIECES_EXACT, PIECES_GREEDY, PIECES_PARTITIONED, PIECES_REFUSED, REASON_AREA, REASON_NOT_A_SUBDIVISION, REASON_NO_GAIN,
    REASON_NO_PARTITION, REASON_NO_TRIANGULATION, REASON_UV_FOLD, REFUSED_PREFIX,
};
use cftuv_mesh::tally::Tally;

/// The numbers of `_settle_polygon_law` read from the tally, in its order.
const TALLIED: [&str; 16] = [
    "MATERIALIZE_POLYGON_FACES_EMITTED",
    "MATERIALIZE_POLYGON_FACES_CONCAVE_EMITTED",
    "MATERIALIZE_POLYGON_FACES_TRIANGULATED_NOT_SIMPLE",
    "MATERIALIZE_POLYGON_FACES_TRIANGULATED_UV_NOT_AFFINE",
    "MATERIALIZE_CURVED_STRIP_FACES_TRIANGULATED",
    "MATERIALIZE_MERGED_RUNS_SPLIT_AT_RUNGS",
    "MATERIALIZE_MERGED_RUNS_KEPT_WHOLE",
    "MATERIALIZE_FAN_FACES_CUT_BY_NEIGHBOUR",
    "MATERIALIZE_FAN_POLYGON_FACES_EMITTED",
    "MATERIALIZE_FAN_POLYGON_FACES_CONCAVE_EMITTED",
    "MATERIALIZE_FAN_FACES_TRIANGULATED_FROM_APEX",
    "MATERIALIZE_FAN_FACES_NOT_STAR_FROM_APEX",
    "MATERIALIZE_QUADS_UV_BILINEAR",
    "MATERIALIZE_QUADS_UV_BILINEAR_MAX_MILLI_ALPHA",
    "MATERIALIZE_POLYGONS_UV_BILINEAR",
    "MATERIALIZE_POLYGONS_UV_BILINEAR_MAX_MILLI_ALPHA",
];

/// `_settle_polygon_law(polygons, sources, tally)[1]` on the exact plane: the numbers of the law (no quad is split there).
pub fn planar_polygon_counters(tally: &Tally) -> Vec<(String, i64)> {
    let count = |name: &str| tally.get(name) as i64;
    let mut found = vec![
        ("MATERIALIZE_QUADS_REFUSED_NOT_CONVEX".to_owned(), count("MATERIALIZE_QUADS_REFUSED_NOT_CONVEX")),
        ("MATERIALIZE_QUADS_SPLIT_ACROSS_SOURCE_TRIANGLES".to_owned(), 0),
        ("MATERIALIZE_QUADS_SPLIT_OFFSET_NORMALS_DIFFER".to_owned(), 0),
    ];
    found.extend(TALLIED.iter().map(|name| ((*name).to_owned(), count(name))));
    // `partition_counters(tally)`: only the numbers that are not zero
    let reasons = [REASON_NO_TRIANGULATION, REASON_NO_PARTITION, REASON_NO_GAIN, REASON_NOT_A_SUBDIVISION, REASON_UV_FOLD, REASON_AREA];
    let partition = [PIECES_PARTITIONED, PIECES_EXACT, PIECES_GREEDY, FACES_EMITTED, DIAGONALS, PIECES_REFUSED]
        .iter()
        .map(|name| (*name).to_owned())
        .chain(reasons.iter().map(|reason| format!("{REFUSED_PREFIX}{reason}")));
    found.extend(partition.filter_map(|name| {
        let value = count(&name);
        (value != 0).then_some((name, value))
    }));
    found
}

#[cfg(test)]
mod tests {
    use cftuv_mesh::tally::Tally;

    use super::planar_polygon_counters;

    #[test]
    fn the_numbers_of_the_planar_law_keep_the_reference_order_and_the_partition_only_when_it_acted() {
        let mut tally = Tally::new();
        tally.add("MATERIALIZE_POLYGON_FACES_EMITTED", 3);
        let found = planar_polygon_counters(&tally);
        assert_eq!(found.len(), 19);
        assert_eq!(found[3], ("MATERIALIZE_POLYGON_FACES_EMITTED".to_owned(), 3));
        tally.add("MATERIALIZE_CONVEX_PARTITION_DIAGONALS", 2);
        let found = planar_polygon_counters(&tally);
        assert_eq!(found.last(), Some(&("MATERIALIZE_CONVEX_PARTITION_DIAGONALS".to_owned(), 2)));
    }
}