//! Exact contour-to-polygon bridge. The skeleton owns the lattice polygon type;
//! this stage supplies its coordinates, velocities and vertex fan supports.
use cftuv_core::{
    num::{from_sign_le_bytes, UBig},
    rat::Rat,
    sqrt_sum::SqrtSum,
};
use cftuv_skeleton::polygon::{FanSupport, Loop, Point, Polygon, VertexFan, COORDINATE_LIMIT};
use num_bigint::{BigInt, Sign};
use num_rational::BigRational as Q;
use num_traits::{One, Signed, ToPrimitive, Zero};
use serde::Deserialize;
use serde_json::json;
use std::collections::{BTreeMap, BTreeSet};

type P = [Q; 2];
pub(crate) type Contours = Vec<Vec<P>>;
type Side = (usize, usize);
type Line = [Q; 3];
type Result<T> = std::result::Result<T, String>;

#[derive(Deserialize)]
struct Facts {
    scale: String,
    laws: Vec<Law>,
    fans: Vec<Fan>,
}
#[derive(Deserialize)]
struct Law {
    name: String,
    n: [String; 2],
    c: String,
    ratio: String,
    span: Option<[[String; 2]; 2]>,
}
#[derive(Deserialize)]
struct Fan {
    name: String,
    p: [String; 2],
    supports: Vec<(String, String, String)>,
}

/// Exact arrival support on the bound chart, in domain units.
#[derive(Clone)]
pub struct ArrivalLaw {
    pub name: String,
    pub n: [Q; 2],
    pub c: Q,
    pub ratio: Q,
    pub span: Option<[P; 2]>,
    pub rescaled: bool,
}

#[derive(Clone)]
pub struct ArrivalFan {
    pub name: String,
    pub point: P,
    pub supports: Vec<crate::FanSupport>,
}

pub struct RegionBridge {
    pub polygon: Polygon,
    owners: BTreeMap<Vec<i64>, String>,
    walls: BTreeSet<Vec<i64>>,
    diagnostics: Option<BridgeDiagnostics>,
}

pub struct BridgeDiagnostics {
    pub ambiguous: BTreeSet<Vec<i64>>,
    pub matched: usize,
    pub weighted: usize,
    pub span_resolved: usize,
    pub residual: Q,
}

fn q(s: &str) -> Result<Q> {
    let (n, d) = s.split_once('/').unwrap_or((s, "1"));
    super::chart::ratio(n, d).ok_or_else(|| format!("invalid rational {s}"))
}

fn point(pair: &[String; 2]) -> Result<P> {
    Ok([q(&pair[0])?, q(&pair[1])?])
}

fn normalized(a: Q, b: Q, c: Q) -> Result<Line> {
    let scale = if a.is_zero() { b.abs() } else { a.abs() };
    if scale.is_zero() {
        return Err("zero line normal".into());
    }
    Ok([a / &scale, b / &scale, c / scale])
}

pub(crate) fn exact_ratio(v: &Q) -> Rat {
    let (sign, n) = v.numer().to_bytes_le();
    let (_, d) = v.denom().to_bytes_le();
    Rat::from_canonical(
        from_sign_le_bytes(sign == Sign::Minus, &n),
        UBig::from_le_bytes(&d),
    )
}

fn speed_text(v: &Rat) -> String {
    if v.denominator().is_one() {
        v.numerator().to_string()
    } else {
        format!("{}/{}", v.numerator(), v.denominator())
    }
}

impl RegionBridge {
    pub(super) fn include_binding_residual(&mut self, residual: &Q) {
        if let Some(row) = &mut self.diagnostics {
            if row.residual < *residual {
                row.residual.clone_from(residual);
            }
        }
    }

    pub fn owners(&self) -> &BTreeMap<Vec<i64>, String> {
        &self.owners
    }

    pub fn walls(&self) -> &BTreeSet<Vec<i64>> {
        &self.walls
    }

    pub fn diagnostics(&self) -> Option<&BridgeDiagnostics> {
        self.diagnostics.as_ref()
    }

    /// The source spec already resolved by the domain bridge, including fan fronts.
    pub fn owner_spec(&self, edge: &[i64]) -> Option<&str> {
        self.owners.get(edge).map(String::as_str)
    }

    /// A corrected polygon from the wall or hole resolver already has a complete bridge report.
    pub fn for_retry(
        polygon: Polygon,
        owners: BTreeMap<Vec<i64>, String>,
        walls: BTreeSet<Vec<i64>>,
    ) -> Self {
        Self {
            polygon,
            owners,
            walls,
            diagnostics: None,
        }
    }

    pub fn drop_creeping_faces(&self, result: &mut cftuv_skeleton::faces::Faces) {
        if self.diagnostics.is_none() && !self.walls.is_empty() {
            result
                .faces
                .retain(|face| !self.walls.contains(&face.owner));
            result.doubled_area = result
                .faces
                .iter()
                .fold(SqrtSum::zero(), |total, face| total.add(&face.doubled_area));
        }
    }

    pub fn fan_count(&self) -> usize {
        self.polygon.fans.iter().map(|f| f.supports.len()).sum()
    }
    pub fn response(&self) -> Vec<u8> {
        let Some(diag) = &self.diagnostics else {
            return br#"{"outcome":"REFERENCE_BRIDGE_INPUT","detail":"diagnostics belong to the supplied bridge report"}"#.to_vec();
        };
        let loops: Vec<_> = self.polygon.loops.iter().map(|l| &l.points).collect();
        let speeds: Vec<Vec<_>> = self
            .polygon
            .loops
            .iter()
            .map(|l| l.speeds.iter().map(speed_text).collect())
            .collect();
        let fans: Vec<_> = self
            .polygon
            .fans
            .iter()
            .map(|f| {
                (
                    f.point,
                    f.supports
                        .iter()
                        .map(|s| (s.normal.0, s.normal.1, speed_text(&s.speed)))
                        .collect::<Vec<_>>(),
                )
            })
            .collect();
        serde_json::to_vec(&json!({"outcome":"EXACT","loops":loops,"speeds":speeds,"fans":fans,
            "owners":self.owners.iter().collect::<Vec<_>>(),"ambiguous":diag.ambiguous,"walls":self.walls,
            "edge_count":self.polygon.vertex_count(),"matched_edge_count":diag.matched,"weighted_edge_count":diag.weighted,
            "span_resolved_edge_count":diag.span_resolved,"fan_edge_count":self.fan_count(),"residual":diag.residual.to_string()}))
            .expect("bridge projects only JSON primitives")
    }
}

fn snap(value: &Q, scale: &BigInt) -> Result<i64> {
    let node = (value * scale + Q::new(1.into(), 2.into()))
        .floor()
        .to_integer();
    node.to_i64()
        .filter(|x| x.unsigned_abs() < COORDINATE_LIMIT as u64)
        .ok_or_else(|| "lattice coordinate outside skeleton range".into())
}

fn endpoints(loops: &[Vec<P>], (l, i): Side) -> (&P, &P) {
    (&loops[l][i], &loops[l][(i + 1) % loops[l].len()])
}

struct Assignment<'a> {
    ratio: Q,
    owner: Option<&'a str>,
}
fn assign<'a>(
    contours: &[Vec<P>],
    laws: &'a [ArrivalLaw],
) -> Result<(BTreeMap<Side, Assignment<'a>>, usize)> {
    let mut edges: BTreeMap<Line, Vec<Side>> = BTreeMap::new();
    for (l, each) in contours.iter().enumerate() {
        for i in 0..each.len() {
            let (s, e) = endpoints(contours, (l, i));
            let a = &s[1] - &e[1];
            let b = &e[0] - &s[0];
            let c = &a * &s[0] + &b * &s[1];
            edges.entry(normalized(a, b, c)?).or_default().push((l, i));
        }
    }
    let mut groups: BTreeMap<Line, Vec<&ArrivalLaw>> = BTreeMap::new();
    for law in laws {
        groups
            .entry(normalized(
                law.n[0].clone(),
                law.n[1].clone(),
                law.c.clone(),
            )?)
            .or_default()
            .push(law);
    }
    let mut assigned = BTreeMap::new();
    let mut resolved = 0;
    for (line, group) in groups {
        let block = edges.get(&line).ok_or("unmatched arrival line")?;
        if group.len() > block.len() {
            return Err("surplus arrival laws".into());
        }
        if group.len() == block.len() {
            let ratio = group[0].ratio.clone();
            if group.iter().any(|law| law.ratio != ratio) {
                return Err("undetermined edge speed".into());
            }
            let owner = (group.len() == 1).then_some(group[0].name.as_str());
            for side in block {
                assigned.insert(
                    *side,
                    Assignment {
                        ratio: ratio.clone(),
                        owner,
                    },
                );
            }
        } else {
            for law in group {
                let [s, e] = law.span.as_ref().ok_or("partial line class without span")?;
                let side = block
                    .iter()
                    .copied()
                    .find(|&side| {
                        let (x, y) = endpoints(contours, side);
                        (x == s && y == e) || (x == e && y == s)
                    })
                    .ok_or("span outside line class")?;
                if assigned
                    .insert(
                        side,
                        Assignment {
                            ratio: law.ratio.clone(),
                            owner: Some(&law.name),
                        },
                    )
                    .is_some()
                {
                    return Err("repeated arrival span".into());
                }
                resolved += 1;
            }
        }
    }
    Ok((assigned, resolved))
}

type Corners = BTreeMap<Point, (Point, Point)>;
fn normal(s: Point, e: Point) -> Point {
    (s.1 - e.1, e.0 - s.0)
}
fn inside(a: Point, b: Point) -> bool {
    i128::from(a.0) * i128::from(b.1) < i128::from(a.1) * i128::from(b.0)
}
fn add_fans(
    facts: &[ArrivalFan],
    scale: &BigInt,
    mut corners: Corners,
    bridge: &mut RegionBridge,
) -> Result<()> {
    for fan in facts {
        let p = &fan.point;
        let anchor = (snap(&p[0], scale)?, snap(&p[1], scale)?);
        let (mut prev, next) = corners.remove(&anchor).ok_or("fan has no unique vertex")?;
        let mut supports = Vec::new();
        for (i, support) in fan.supports.iter().enumerate() {
            let small = |v: &BigInt| {
                v.to_i64()
                    .filter(|x| x.unsigned_abs() < 1u64 << 62)
                    .ok_or("fan normal outside skeleton range")
            };
            let n = (small(&support.a)?, small(&support.b)?);
            let speed = &support.q;
            if !speed.is_positive() || !inside(prev, n) {
                return Err("invalid moving fan support".into());
            }
            supports.push(FanSupport {
                normal: n,
                speed: exact_ratio(speed),
            });
            bridge.owners.insert(
                vec![anchor.0, anchor.1, anchor.0, anchor.1, (i + 1) as i64],
                fan.name.clone(),
            );
            prev = n;
        }
        if !inside(prev, next) {
            return Err("fan outside reflex sector".into());
        }
        bridge.polygon.fans.push(VertexFan {
            point: anchor,
            supports,
        });
    }
    Ok(())
}

pub(crate) fn prepare(contours: &Contours, facts: &[u8]) -> Result<RegionBridge> {
    let facts: Facts = serde_json::from_slice(facts).map_err(|e| e.to_string())?;
    let scale = facts.scale.parse::<BigInt>().map_err(|e| e.to_string())?;
    let laws = facts
        .laws
        .into_iter()
        .map(|law| {
            Ok(ArrivalLaw {
                name: law.name,
                n: point(&law.n)?,
                c: q(&law.c)?,
                ratio: q(&law.ratio)?,
                span: match law.span {
                    Some([a, b]) => Some([point(&a)?, point(&b)?]),
                    None => None,
                },
                rescaled: false,
            })
        })
        .collect::<Result<Vec<_>>>()?;
    let fans: Vec<_> = facts
        .fans
        .into_iter()
        .map(|fan| {
            let integer = |s: String| s.parse().map_err(|_| "fan normal outside skeleton range");
            let supports = fan
                .supports
                .into_iter()
                .map(|(x, y, speed)| {
                    Ok(crate::FanSupport {
                        a: integer(x)?,
                        b: integer(y)?,
                        q: q(&speed)?,
                        rescaled: false,
                    })
                })
                .collect::<Result<_>>()?;
            Ok(ArrivalFan {
                name: fan.name,
                point: point(&fan.p)?,
                supports,
            })
        })
        .collect::<Result<_>>()?;
    RegionBridge::build(contours, scale, &laws, &fans)
}

impl RegionBridge {
    pub fn build(
        contours: &[Vec<P>],
        scale: BigInt,
        laws: &[ArrivalLaw],
        fans: &[ArrivalFan],
    ) -> Result<RegionBridge> {
        if !scale.is_positive() || laws.is_empty() {
            return Err("grid or arrival laws absent".into());
        }
        let (assigned, span_resolved) = assign(contours, laws)?;
        let mut bridge = RegionBridge {
            polygon: Polygon {
                loops: vec![],
                fans: vec![],
            },
            owners: BTreeMap::new(),
            walls: BTreeSet::new(),
            diagnostics: None,
        };
        let mut diagnostics = BridgeDiagnostics {
            ambiguous: BTreeSet::new(),
            matched: assigned.len(),
            weighted: 0,
            span_resolved,
            residual: Q::zero(),
        };
        let mut corners = Corners::new();
        for (l, each) in contours.iter().enumerate() {
            if each.len() < 3 {
                return Err("short contour".into());
            }
            let mut points = Vec::with_capacity(each.len());
            for p in each {
                let x = snap(&p[0], &scale)?;
                let y = snap(&p[1], &scale)?;
                for (node, v) in [(x, &p[0]), (y, &p[1])] {
                    let delta = (Q::new(node.into(), scale.clone()) - v).abs();
                    if delta > diagnostics.residual {
                        diagnostics.residual = delta;
                    }
                }
                points.push((x, y));
            }
            let mut area = BigInt::zero();
            let mut speeds = Vec::with_capacity(each.len());
            for (i, &s) in points.iter().enumerate() {
                let e = points[(i + 1) % points.len()];
                let prev = points[(i + points.len() - 1) % points.len()];
                if corners.insert(s, (normal(prev, s), normal(s, e))).is_some() {
                    return Err("repeated lattice vertex".into());
                }
                area += i128::from(s.0) * i128::from(e.1) - i128::from(s.1) * i128::from(e.0);
                let key = vec![s.0, s.1, e.0, e.1];
                if let Some(law) = assigned.get(&(l, i)) {
                    if !law.ratio.is_positive() {
                        return Err("nonpositive arrival speed".into());
                    }
                    let (dx, dy) = (i128::from(e.0 - s.0), i128::from(e.1 - s.1));
                    speeds.push(exact_ratio(&(&law.ratio * BigInt::from(dx * dx + dy * dy))));
                    diagnostics.weighted += usize::from(!law.ratio.is_one());
                    if let Some(owner) = law.owner {
                        bridge.owners.insert(key, owner.to_string());
                    } else {
                        diagnostics.ambiguous.insert(key);
                    }
                } else {
                    speeds.push(Rat::zero());
                    bridge.walls.insert(key);
                }
            }
            if area.is_zero() || area.is_positive() != (l == 0) {
                return Err("snap changed contour orientation".into());
            }
            bridge.polygon.loops.push(Loop { points, speeds });
        }
        add_fans(fans, &scale, corners, &mut bridge)?;
        bridge.diagnostics = Some(diagnostics);
        Ok(bridge)
    }
}
