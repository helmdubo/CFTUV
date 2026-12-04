use serde_json::Value;
use std::collections::BTreeSet;

pub type Check<T> = Result<T, &'static str>;
pub const INVALID: &str = "REFERENCE_INPUT_CONTRACT_INVALID";
pub const WIRE: &str = "DOMAIN_INPUT_CONTRACT_UNSUPPORTED";
pub const SHAPE: &str = "PLANAR_SINGLE_STRAIGHT_DOMAIN_UNSUPPORTED";
pub fn require(test: bool, reason: &'static str) -> Check<()> {
    if test {
        Ok(())
    } else {
        Err(reason)
    }
}
pub fn rows<'a>(v: &'a Value, field: &str) -> &'a [Value] {
    v[field].as_array().map(Vec::as_slice).unwrap_or(&[])
}
pub fn one<'a>(v: &'a Value, field: &str) -> Check<&'a Value> {
    let [row] = rows(v, field) else {
        return Err(SHAPE);
    };
    Ok(row)
}
pub fn id(v: &Value) -> &str {
    v["value"].as_str().unwrap_or("")
}
pub fn ids<'a>(v: &'a Value, field: &str) -> Vec<&'a str> {
    rows(v, field).iter().map(id).collect()
}
pub fn set<T: Ord>(values: impl IntoIterator<Item = T>) -> BTreeSet<T> {
    values.into_iter().collect()
}

pub fn validate(value: &Value, kind: &str) -> Check<()> {
    let fields = include_str!("wire_shapes.txt")
        .lines()
        .find_map(|line| line.strip_prefix(kind)?.strip_prefix(' '))
        .ok_or(WIRE)?;
    let record = value.as_object().ok_or(WIRE)?;
    require(
        value["$type"] == kind && record.len() == fields.split_whitespace().count() + 1,
        WIRE,
    )?;
    for specification in fields.split_whitespace() {
        let (name, allowed) = specification
            .split_once(':')
            .expect("static field description");
        let item = record.get(name).ok_or(WIRE)?;
        if allowed.split('|').any(|t| t == "array") {
            for member in item.as_array().ok_or(WIRE)? {
                validate_member(member, allowed)?;
            }
        } else {
            validate_member(item, allowed)?;
        }
    }
    Ok(())
}
fn validate_member(item: &Value, allowed: &str) -> Check<()> {
    for rule in allowed.split('|') {
        let matches = match rule {
            "array" => false,
            "int" => item.as_i64().is_some(),
            "num" => item.as_f64().is_some_and(f64::is_finite),
            "str" => item.is_string(),
            "bool" => item.is_boolean(),
            "null" => item.is_null(),
            typed if typed.starts_with('@') => {
                item["$id_type"] == typed[1..]
                    && item.as_object().is_some_and(|r| r.len() == 2)
                    && !id(item).trim().is_empty()
            }
            record if item["$type"] == record => return validate(item, record),
            _ => false,
        };
        if matches {
            return Ok(());
        }
    }
    Err(WIRE)
}

// serde_json::Value normally keeps the last member when names collide. At a runtime
// boundary that would silently change a request or discard a conflicting source fact.
pub fn parse(bytes: &[u8]) -> Check<Value> {
    use serde::de::{self, Deserializer, MapAccess, SeqAccess, Visitor};
    use serde::Deserialize;
    struct Unique(Value);
    impl<'de> Deserialize<'de> for Unique {
        fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
            struct Read;
            impl<'de> Visitor<'de> for Read {
                type Value = Unique;
                fn expecting(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
                    f.write_str("a JSON value with unique member names")
                }
                fn visit_unit<E>(self) -> Result<Unique, E> {
                    Ok(Unique(Value::Null))
                }
                fn visit_bool<E>(self, v: bool) -> Result<Unique, E> {
                    Ok(Unique(v.into()))
                }
                fn visit_i64<E>(self, v: i64) -> Result<Unique, E> {
                    Ok(Unique(v.into()))
                }
                fn visit_u64<E>(self, v: u64) -> Result<Unique, E> {
                    Ok(Unique(v.into()))
                }
                fn visit_f64<E: de::Error>(self, v: f64) -> Result<Unique, E> {
                    Ok(Unique(
                        serde_json::Number::from_f64(v)
                            .ok_or_else(|| E::custom("invalid number"))?
                            .into(),
                    ))
                }
                fn visit_str<E>(self, v: &str) -> Result<Unique, E> {
                    Ok(Unique(v.into()))
                }
                fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<Unique, A::Error> {
                    let mut out = Vec::new();
                    while let Some(Unique(v)) = seq.next_element()? {
                        out.push(v);
                    }
                    Ok(Unique(out.into()))
                }
                fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Unique, A::Error> {
                    let mut out = serde_json::Map::new();
                    while let Some((key, Unique(value))) = map.next_entry::<String, Unique>()? {
                        if out.insert(key, value).is_some() {
                            return Err(de::Error::custom("duplicate member"));
                        }
                    }
                    Ok(Unique(out.into()))
                }
            }
            d.deserialize_any(Read)
        }
    }
    serde_json::from_slice::<Unique>(bytes)
        .map(|item| item.0)
        .map_err(|_| WIRE)
}
