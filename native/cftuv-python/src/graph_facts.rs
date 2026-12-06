//! `graph_facts(data, paths)` (SNAPSHOT_HANDLE_V1): answers about the graph a `graph_pack` buffer holds, read from its bytes without building it.
//!
//! The parent of the pool holds the snapshot of a cold domain as the worker's `graph_pack` bytes (`cftuv/envelope_snapshot_handle.py`) and reads the
//! few facts the cold press needs of it (the witness of the snapshot check, the band certificate of the scan memory) here, instead of unpickling it.
//! The oracle is the host's `envelope_snapshot_handle.evaluate_path` over the graph `graph_unpack(data)` builds; the differential test
//! (`tests/test_native_graph_facts.py`) holds the two equal and pins the oracle's source. The class table is resolved against the live classes exactly
//! as `graph_unpack` resolves it (`graph_pack::resolved_classes`: the same refusals, the same cache), so a buffer answered here is one `graph_unpack` builds.
//!
//! A path is a tuple of steps: a field name (that field of a record), `"*"` (each item of a tuple in its order, of a frozenset in the buffer's order:
//! the answer is a list, and over a frozenset the caller reads it as a multiset), and the terminal steps `"#"` (the length of a tuple, frozenset, str
//! or bytes), `"?"` (the lengths of the frozenset-valued fields of a record, in its field order) and `"@"` (`(module, qualname)` of a record or an enum
//! member; `None` for any other value and for a field the record does not have). Without a terminal step the leaf must be `None`, a bool, an int, a
//! float or a str, and is answered as itself. Anything else is a `ValueError` naming the step; nothing is built and nothing changes.

use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyBool, PyFloat, PyInt, PyList, PyString, PyTuple};

use crate::graph_pack::{
    malformed, resolved_classes, Reader, DEPTH_LIMIT, KIND_ENUM, KIND_RECORD, MAGIC, T_BYTES, T_DECIMAL, T_EMPTY_TUPLE, T_ENUM, T_FALSE, T_FLOAT,
    T_FROZENSET, T_INT, T_NONE, T_RECORD, T_REF, T_STR, T_TRUE, T_TUPLE,
};

/// The schema of `graph_facts` (the shim's gate).
pub const GRAPH_FACTS_SCHEMA: u32 = 1;

#[derive(Clone, Copy)]
enum Scalar<'a> {
    None,
    Bool(bool),
    Int(i64),
    Float(f64),
    Str(&'a str),
}

enum Node<'a> {
    Scalar(Scalar<'a>),
    Bytes(usize),
    Decimal,
    Tuple(Vec<u32>),
    Set(Vec<u32>),
    Enum(u32),
    Record(u32, Vec<u32>),
}

struct Class<'a> {
    kind: u8,
    module: &'a str,
    qualname: &'a str,
    names: Vec<&'a str>,
}

struct Graph<'a> {
    classes: Vec<Class<'a>>,
    nodes: Vec<Node<'a>>,
    memo: Vec<u32>,
}

fn refused(text: impl Into<String>) -> PyErr {
    PyValueError::new_err(format!("SNAPSHOT_HANDLE_V1: {}", text.into()))
}

impl<'a> Graph<'a> {
    /// The graph of `data` (its class table ends at `value_at`) and the index of its value.
    fn read(data: &'a [u8], value_at: usize) -> PyResult<(Graph<'a>, u32)> {
        let mut reader = Reader { data, at: MAGIC.len() };
        let count = reader.length()?;
        let mut classes = Vec::with_capacity(count);
        for _ in 0..count {
            let kind = reader.byte()?;
            let module = reader.text()?;
            let qualname = reader.text()?;
            let fields = reader.length()?;
            let mut names = Vec::with_capacity(fields);
            for _ in 0..fields {
                names.push(reader.text()?);
            }
            classes.push(Class { kind, module, qualname, names });
        }
        if reader.at != value_at {
            return Err(malformed("the class table reads differently"));
        }
        let mut graph = Graph { classes, nodes: Vec::with_capacity(data.len() / 8), memo: Vec::new() };
        let top = graph.value(&mut reader, 0)?;
        if reader.at != data.len() {
            return Err(malformed("bytes after the value"));
        }
        Ok((graph, top))
    }

    fn push(&mut self, node: Node<'a>) -> u32 {
        self.nodes.push(node);
        (self.nodes.len() - 1) as u32
    }

    /// A node pickle memoizes (the order of `graph_unpack`'s memo).
    fn remember(&mut self, node: Node<'a>) -> u32 {
        let at = self.push(node);
        self.memo.push(at);
        at
    }

    fn class(&self, index: u64, kind: u8) -> PyResult<u32> {
        let found = self.classes.get(index as usize).ok_or_else(|| malformed("a class index beyond the table"))?;
        if found.kind != kind {
            return Err(malformed(if kind == KIND_ENUM { "an enum member of a record class" } else { "a record of an enum class" }));
        }
        Ok(index as u32)
    }

    fn fixed(reader: &mut Reader<'a>, what: &str) -> PyResult<[u8; 8]> {
        reader.take(8)?.try_into().map_err(|_| malformed(format!("a short {what}")))
    }

    fn value(&mut self, reader: &mut Reader<'a>, depth: usize) -> PyResult<u32> {
        if depth > DEPTH_LIMIT {
            return Err(malformed("nesting deeper than the packer's limit"));
        }
        let tag = reader.byte()?;
        let scalar = match tag {
            T_NONE => Scalar::None,
            T_FALSE => Scalar::Bool(false),
            T_TRUE => Scalar::Bool(true),
            T_INT => Scalar::Int(i64::from_le_bytes(Self::fixed(reader, "int")?)),
            T_FLOAT => Scalar::Float(f64::from_bits(u64::from_le_bytes(Self::fixed(reader, "float")?))),
            T_EMPTY_TUPLE => return Ok(self.push(Node::Tuple(Vec::new()))),
            T_REF => {
                let index = reader.varint()?;
                return self.memo.get(index as usize).copied().ok_or_else(|| malformed("a reference beyond the memo"));
            }
            T_STR => {
                let text = reader.text()?;
                return Ok(self.remember(Node::Scalar(Scalar::Str(text))));
            }
            T_BYTES => {
                let count = reader.length()?;
                reader.take(count)?;
                return Ok(self.remember(Node::Bytes(count)));
            }
            T_TUPLE | T_FROZENSET => {
                let count = reader.length()?;
                let mut items = Vec::with_capacity(count);
                for _ in 0..count {
                    items.push(self.value(reader, depth + 1)?);
                }
                return Ok(self.remember(if tag == T_TUPLE { Node::Tuple(items) } else { Node::Set(items) }));
            }
            T_DECIMAL => {
                reader.text()?;
                return Ok(self.remember(Node::Decimal));
            }
            T_ENUM => {
                let class = self.class(reader.varint()?, KIND_ENUM)?;
                self.value(reader, depth + 1)?;
                return Ok(self.remember(Node::Enum(class)));
            }
            T_RECORD => {
                let class = self.class(reader.varint()?, KIND_RECORD)?;
                // a record is memoized before its fields (pickle's NEWOBJ before BUILD)
                let at = self.remember(Node::Record(class, Vec::new()));
                let count = self.classes[class as usize].names.len();
                let mut fields = Vec::with_capacity(count);
                for _ in 0..count {
                    fields.push(self.value(reader, depth + 1)?);
                }
                self.nodes[at as usize] = Node::Record(class, fields);
                return Ok(at);
            }
            other => return Err(malformed(format!("an unknown tag {other}"))),
        };
        Ok(self.push(Node::Scalar(scalar)))
    }

    fn kind_name(&self, node: u32) -> &'static str {
        match &self.nodes[node as usize] {
            Node::Scalar(_) => "scalar",
            Node::Bytes(_) => "bytes",
            Node::Decimal => "Decimal",
            Node::Tuple(_) => "tuple",
            Node::Set(_) => "frozenset",
            Node::Enum(_) => "enum member",
            Node::Record(..) => "record",
        }
    }

    /// The answer of `steps` at `node` (`None`: a field the record before it does not have).
    fn answer<'py>(&self, py: Python<'py>, node: Option<u32>, steps: &[String]) -> PyResult<Bound<'py, PyAny>> {
        let Some((step, rest)) = steps.split_first() else {
            let Some(node) = node else {
                return Err(refused("a path ends at a field the record does not have"));
            };
            return self.leaf(py, node);
        };
        let terminal = rest.is_empty();
        if step == "@" && terminal {
            return Ok(match node.map(|node| &self.nodes[node as usize]) {
                Some(Node::Record(class, _)) | Some(Node::Enum(class)) => {
                    let class = &self.classes[*class as usize];
                    PyTuple::new(py, [class.module, class.qualname])?.into_any()
                }
                _ => py.None().into_bound(py),
            });
        }
        let Some(node) = node else {
            return Err(refused(format!("the step {step:?} after a field the record does not have")));
        };
        match (step.as_str(), &self.nodes[node as usize]) {
            ("#", found) if terminal => {
                let count = match found {
                    Node::Tuple(items) | Node::Set(items) => items.len(),
                    Node::Scalar(Scalar::Str(text)) => text.chars().count(),
                    Node::Bytes(count) => *count,
                    _ => return Err(refused(format!("\"#\" of a {}", self.kind_name(node)))),
                };
                Ok(PyInt::new(py, count as u64).into_any())
            }
            ("?", Node::Record(_, fields)) if terminal => {
                let sizes: Vec<usize> = fields
                    .iter()
                    .filter_map(|field| match &self.nodes[*field as usize] {
                        Node::Set(items) => Some(items.len()),
                        _ => None,
                    })
                    .collect();
                Ok(PyTuple::new(py, sizes)?.into_any())
            }
            ("*", Node::Tuple(items)) | ("*", Node::Set(items)) => {
                let mut answers = Vec::with_capacity(items.len());
                for item in items {
                    answers.push(self.answer(py, Some(*item), rest)?);
                }
                Ok(PyList::new(py, answers)?.into_any())
            }
            ("@" | "#" | "?" | "*", _) => Err(refused(format!("the step {step:?} at a {}", self.kind_name(node)))),
            (name, Node::Record(class, fields)) => {
                let field = self.classes[*class as usize].names.iter().position(|found| *found == name).map(|at| fields[at]);
                self.answer(py, field, rest)
            }
            (name, _) => Err(refused(format!("the field {name:?} of a {}", self.kind_name(node)))),
        }
    }

    fn leaf<'py>(&self, py: Python<'py>, node: u32) -> PyResult<Bound<'py, PyAny>> {
        let Node::Scalar(scalar) = &self.nodes[node as usize] else {
            return Err(refused(format!("a path ends at a {}, not a scalar", self.kind_name(node))));
        };
        Ok(match *scalar {
            Scalar::None => py.None().into_bound(py),
            Scalar::Bool(value) => PyBool::new(py, value).to_owned().into_any(),
            Scalar::Int(value) => PyInt::new(py, value).into_any(),
            Scalar::Float(value) => PyFloat::new(py, value).into_any(),
            Scalar::Str(text) => PyString::new(py, text).into_any(),
        })
    }
}

/// `[the answer of each path]` on the graph of `data` (see the module); `ValueError` for a buffer `graph_unpack` refuses or a path it cannot answer.
#[pyfunction]
pub fn graph_facts<'py>(py: Python<'py>, data: &[u8], paths: &Bound<'py, PyAny>) -> PyResult<Bound<'py, PyList>> {
    let value_at = resolved_classes(py, data)?;
    let (graph, top) = Graph::read(data, value_at)?;
    let mut answers = Vec::new();
    for path in paths.try_iter()? {
        let path = path?;
        let Ok(path) = path.cast::<PyTuple>() else {
            return Err(refused("a path is not a tuple of steps"));
        };
        let steps = path.iter().map(|step| step.extract::<String>()).collect::<PyResult<Vec<String>>>()?;
        answers.push(graph.answer(py, Some(top), &steps)?);
    }
    PyList::new(py, answers)
}
