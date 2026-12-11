//! Orthogonal projection in the reduced integer lattice of the source plane.
use super::{
    exact::*,
    lift::{OwnerTriangle, Recipe},
    *,
};
use cftuv_prepared::{SurfaceNotes, Width};

fn bezout(x: &IBig, y: &IBig) -> (IBig, IBig, IBig) {
    let (mut a, mut b) = (x.clone(), y.clone());
    let (mut s, mut u) = (IBig::ONE, IBig::ZERO);
    let (mut t, mut v) = (IBig::ZERO, IBig::ONE);
    while b != IBig::ZERO {
        let k = floor(&a, &b);
        (a, b) = (b.clone(), a - &k * b);
        (s, u) = (u.clone(), s - &k * u);
        (t, v) = (v.clone(), t - k * v);
    }
    if a < IBig::ZERO {
        (-a, -s, -t)
    } else {
        (a, s, t)
    }
}

pub(super) fn reduced_basis([x, y, z]: &V3) -> [V3; 2] {
    let (mut a, mut b) = if x == &IBig::ZERO && y == &IBig::ZERO {
        (
            [IBig::ONE, IBig::ZERO, IBig::ZERO],
            [IBig::ZERO, IBig::ONE, IBig::ZERO],
        )
    } else {
        let (g, s, t) = bezout(x, y);
        ([y / &g, -(x / &g), IBig::ZERO], [-z * s, -z * t, g])
    };
    loop {
        let (m, n) = (dot(&a, &a), dot(&b, &b));
        if n < m || n == m && b < a {
            std::mem::swap(&mut a, &mut b);
        }
        let norm = m.min(n);
        let k = floor(&((dot(&a, &b) << 1usize) + &norm), &(&norm << 1usize));
        if k == IBig::ZERO {
            break;
        }
        b = std::array::from_fn(|i| &b[i] - &k * &a[i]);
    }
    [a, b].map(|v| {
        if v.iter().find(|x| sign(x) != 0).is_some_and(|x| sign(x) < 0) {
            v.map(|x| -x)
        } else {
            v
        }
    })
}

fn owner_triangles(scope: &Scope, triangles: &[Triangle]) -> Result<Vec<OwnerTriangle>> {
    let fail = |detail: String| refused("NEAR_PLANAR_OWNER_SURFACE_TRIANGLES_UNAVAILABLE", detail);
    let mut owned: Vec<_> = triangles
        .iter()
        .filter(|(_, face, _)| {
            scope
                .input
                .faces
                .binary_search_by(|f| f.key.cmp(face))
                .is_ok()
        })
        .collect();
    owned.sort_by_key(|t| &t.0);
    if owned.is_empty() {
        return Err(fail(
            "the owner Patch has no surface triangle to measure the width distortion on".into(),
        ));
    }
    owned
        .into_iter()
        .map(|(name, face, ids)| {
            let mut corners = [0usize; 3];
            let mut missing = Vec::new();
            for (i, id) in ids.iter().enumerate() {
                match scope.ids.binary_search(id) {
                    Ok(k) => corners[i] = k,
                    Err(_) => missing.push(format!("'{id}'")),
                }
            }
            if !missing.is_empty() {
                return Err(fail(format!(
                    "surface triangle {name} names vertices outside the owner Patch: [{}]",
                    missing.join(", ")
                )));
            }
            Ok(OwnerTriangle {
                name: name.clone(),
                face: face.clone(),
                corners,
            })
        })
        .collect()
}

fn width(source: &[V3], normal: &V3, triangles: &[OwnerTriangle], faces: &[FaceIn]) -> Width {
    let mut value = Width {
        law: "INTRINSIC_WIDTH_RELATIVE_V1".into(),
        budget: Rat::reduced(IBig::ONE, 50u32.into()),
        min_cos_squared: Rat::one(),
        measured: 0,
        worst: None,
        degenerate: 0,
        first_degenerate: None,
        folded: 0,
        first_folded: None,
    };
    let references: BTreeMap<_, _> = faces
        .iter()
        .map(|face| {
            let indices = cycle(face);
            let area = indices.iter().enumerate().fold(IBig::ZERO, |s, (i, &a)| {
                let b = indices[(i + 1) % indices.len()];
                s + dot(&cross(&source[a], &source[b]), normal)
            });
            (&face.key, sign(&area))
        })
        .collect();
    let squared = dot(normal, normal);
    for tri in triangles {
        let [a, b, c] = tri.corners.map(|i| &source[i]);
        let vector = cross(&sub(b, a), &sub(c, a));
        let area = dot(&vector, &vector);
        if area == IBig::ZERO {
            value.degenerate += 1;
            value
                .first_degenerate
                .get_or_insert_with(|| tri.name.clone());
            continue;
        }
        let projected = dot(&vector, normal);
        let cosine = Rat::reduced(&projected * &projected, magnitude(&(area * &squared)));
        value.measured += 1;
        if value.worst.is_none() || cosine < value.min_cos_squared {
            value.min_cos_squared = cosine;
            value.worst = Some((tri.name.clone(), tri.face.clone()));
        }
        if sign(&projected) * references[&tri.face] < 0 {
            value.folded += 1;
            value
                .first_folded
                .get_or_insert_with(|| (tri.name.clone(), tri.face.clone()));
        }
    }
    value
}

fn notes(record: &Width, residual: &Rat) -> Result<SurfaceNotes> {
    let min_cos = crate::covered::format_g(binary64(&record.min_cos_squared)?, 9);
    let budget = crate::covered::format_g(binary64(&record.budget)?, 6);
    let max_residual = crate::covered::format_g(binary64(residual)?, 6);
    let text=format!("min_cos_squared={min_cos} width_budget={budget} triangles_measured={} max_residual_squared={max_residual} (recorded, not judging; residual_budget=0.0125) ",record.measured);
    Ok(SurfaceNotes {
        head: ["NEAR_PLANAR_LIFT_ONTO_SOURCE_TRIANGLES".into(), text],
        ..Default::default()
    })
}

pub(super) fn project(
    identity: &Identity,
    scope: &Scope,
    source: &grid::Resolved,
    normal: &V3,
    triangles: &[Triangle],
) -> Result<Metric> {
    let [a, b] = reduced_basis(normal);
    let (xx, xy, yy) = (dot(&a, &a), dot(&a, &b), dot(&b, &b));
    let determinant = &xx * &yy - &xy * &xy;
    let scale = UBig::ONE << source.facts.exponent as usize;
    let squared = &scale * &scale;
    let origin = &source.snapped[0];
    let mut residual = IBig::ZERO;
    let mut projected = Vec::with_capacity(source.snapped.len());
    for point in &source.snapped {
        let q = sub(point, origin);
        let d = dot(&q, normal);
        residual = residual.max(&d * &d);
        // Both basis vectors are orthogonal to the removed component.
        let (u, v) = (dot(&q, &a), dot(&q, &b));
        projected.push([&yy * &u - &xy * &v, &xx * &v - &xy * &u]);
    }
    let orientation_sign = scope
        .input
        .faces
        .iter()
        .map(|f| area_sign(&projected, &cycle(f)))
        .find(|s| *s != 0)
        .ok_or_else(|| {
            refused(
                "NEAR_PLANAR_PROJECTION_RESOLVED_PLANE_BASIS_UNAVAILABLE",
                "resolved near-planar projection does not define a canonical source-vertex basis",
            )
        })?;
    let owned = owner_triangles(scope, triangles)?;
    let width = width(&source.snapped, normal, &owned, &scope.input.faces);
    let max_residual = Rat::reduced(residual, &squared * magnitude(&dot(normal, normal)));
    let notes = notes(&width, &max_residual)?;
    let admission = Admission {
        planar_metric: true,
        certificate: "NearPlanarProjectionCertificateV1".into(),
        planarity: Some("NEAR_PLANAR".into()),
        stretch: None,
        boundary_overlaps: 0,
        width: Some(width),
    };
    if let crate::admit::Verdict::Refused(outcome, detail) =
        crate::admit::admit(FRAME_KIND, &admission)?
    {
        return Err(refused(outcome, detail));
    }
    let boundary = edges(&scope.input.faces, true);
    if let Some(outcome) = projection::violation(
        scope,
        &source.snapped,
        normal,
        &projected,
        orientation_sign,
        &boundary,
    )? {
        return Err(refused(
            outcome,
            "near-planar projection did not preserve the source embedding",
        ));
    }
    let divisor = magnitude(&determinant);
    let world = |v: V3| v.map(|x| Rat::reduced(x, scale.clone()));
    let square = IBig::from(squared.clone());
    let affine = affine::Affine {
        origin: world(origin.clone()),
        basis_a: world(a),
        basis_b: world(b),
        gram: [xx.clone(), xy.clone(), yy.clone()].map(|x| Rat::reduced(x, squared.clone())),
        inverse: [yy, -xy, xx].map(|x| Rat::reduced(x * &square, divisor.clone())),
        coordinates: projected
            .iter()
            .map(|v| v.clone().map(|x| Rat::reduced(x, divisor.clone())))
            .collect(),
        orientation_sign,
    };
    let mut metric = planar(identity, scope, affine, source.facts.exponent, admission)?;
    metric.recipe = Some(Recipe {
        chart: projected,
        divisor: determinant,
        ids: scope.ids.clone(),
        boundary,
        triangles: owned,
        positions: source.snapped.iter().cloned().map(world).collect(),
        normals: None,
        notes,
    });
    Ok(metric)
}
