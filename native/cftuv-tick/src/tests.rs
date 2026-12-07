use super::*;

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|byte| format!("{byte:02x}")).collect()
}

fn texts(values: &[&str]) -> Vec<String> {
    values.iter().map(|value| (*value).to_owned()).collect()
}

/// The synthetic lean result of `tests/test_envelope_tick_buffers.py::_lean`, field for field.
fn lean() -> DomainTickBuffers {
    DomainTickBuffers {
        outcome: "MATERIALIZED".into(),
        detail: String::new(),
        step_path: "FAST_HIT".into(),
        clip_memo: "OFF".into(),
        chart_orientation: "COORDINATE_CCW".into(),
        offset_normal_law: String::new(),
        offset_normals_digest: "e3b0".into(),
        decal_topology_law: "SILHOUETTE_TOPOLOGY_V1".into(),
        structure_digest: "ab".repeat(20),
        uv_policy_id: "UV_DIRECT_STRIP_V1".into(),
        normal: Some([0.0, 0.0, 1.0]),
        source_normal: Some([0.0, -0.0, 1.0]),
        counters: vec![("A".into(), 1), ("B".into(), -2)],
        diagnostics: texts(&["line one", "строка два"]),
        alpha_interval: Some(AlphaInterval { status: "CERTIFIED".into(), reason: String::new(), alpha: 0.025, low: 0.02, high: None, events: 12, clip_events: 0 }),
        certificate: Some(Certificate {
            law: "AFFINE_DRAG_CERTIFICATE_V1".into(),
            alpha_numerator: "1".into(),
            alpha_denominator: "40".into(),
            scale: "7".into(),
            markers: Vec::new(),
            detail: String::new(),
            vertex_count: 2,
            loop_count: 1,
            position_slopes: vec![0.0, -0.0, 1.5, 2.0, 3.0, -4.25],
            loop_slopes: vec![0.5, 0.25],
            counters: vec![("PARAM_MOVING_VERTICES".into(), 1)],
            approximate: texts(&["PARAM_NON_AFFINE_DEVELOPABLE_OFFSET"]),
            approximate_rate: 0.5,
            memo: "HIT".into(),
            vertex_limit_widths: vec![f64::INFINITY, 0.03],
            vertex_floor_widths: vec![f64::NEG_INFINITY, 0.02],
        }),
        view: Some(b"CFVB-synthetic".to_vec()),
    }
}

/// The bytes the Python encoder writes for the same result (`encode_tick_buffers(_lean()).hex()`).
const LEAN_HEX: &str = concat!(
    "4346544b01001f000c0000004d4154455249414c495a45440000000008000000464153545f484954030000004f46460e000000434f4f5244494e4154455f4343",
    "570000000004000000653362301600000053494c484f55455454455f544f504f4c4f47595f563128000000616261626162616261626162616261626162616261",
    "626162616261626162616261626162616261621200000055565f4449524543545f53545249505f563100000000000000000000000000000000000000000000f0",
    "3f00000000000000000000000000000080000000000000f03f02000000010000004101000000000000000100000042feffffffffffffff02000000080000006c",
    "696e65206f6e6513000000d181d182d180d0bed0bad0b020d0b4d0b2d0b009000000434552544946494544000000009a9999999999993f7b14ae47e17a943f00",
    "00000000000000000c0000000000000000000000000000001a000000414646494e455f445241475f43455254494649434154455f563101000000310200000034",
    "3001000000370000000000000000020000000000000001000000000000000600000000000000000000000000000000000080000000000000f83f000000000000",
    "0040000000000000084000000000000011c002000000000000000000e03f000000000000d03f0100000015000000504152414d5f4d4f56494e475f5645525449",
    "43455301000000000000000100000023000000504152414d5f4e4f4e5f414646494e455f444556454c4f5041424c455f4f4646534554000000000000e03f0300",
    "000048495402000000000000000000f07fb81e85eb51b89e3f02000000000000000000f0ff7b14ae47e17a943f0e000000434656422d73796e746865746963",
);

#[test]
fn a_lean_result_writes_the_bytes_of_the_python_encoder() {
    assert_eq!(hex(&lean().to_bytes()), LEAN_HEX);
}

const REFUSAL_HEX: &str = concat!(
    "4346544b010000001b00000045584143545f574f524b5f4255444745545f4558484155535445440d0000004d4154455249414c495a4520780000000000000000",
    "0000000000000000000000000000000000000000000000000000000000000000",
);

#[test]
fn a_refusal_writes_the_bytes_of_the_python_encoder() {
    let refused = DomainTickBuffers { outcome: "EXACT_WORK_BUDGET_EXHAUSTED".into(), detail: "MATERIALIZE x".into(), ..DomainTickBuffers::default() };
    assert_eq!(
        hex(&refused.to_bytes()),
        REFUSAL_HEX,
    );
}

#[test]
fn a_decline_names_its_kind() {
    assert_eq!(Decline::Unsupported("UV_UNIFORM_TRIM_FAN_V1".into()).reason(), "UNSUPPORTED:UV_UNIFORM_TRIM_FAN_V1");
}

#[test]
fn blake2b_is_the_hash_of_hashlib() {
    use crate::blake2b::blake2b_hex;
    let long: Vec<u8> = (0..1000u32).map(|i| (i % 251) as u8).collect();
    let bytes: Vec<u8> = (0..=255u8).collect();
    assert_eq!(blake2b_hex(b"", 10), "6fa1d8fcfd719046d762");
    assert_eq!(blake2b_hex(&bytes[..3], 10), "3c8a6f54e989579b1f70");
    assert_eq!(blake2b_hex(&bytes[..128], 10), "754701d9cc88da44982d");
    assert_eq!(blake2b_hex(&bytes[..129], 10), "476d6a8d0e655bfd3229");
    assert_eq!(
        blake2b_hex(&bytes, 64),
        "1ecc896f34d3f9cac484c73f75f6a5fb58ee6784be41b35f46067b9c65c63a6794d3d744112c653f73dd7deb6666204c5a9bfa5b46081fc10fdbe7884fa5cbf8"
    );
    assert_eq!(blake2b_hex(&long, 10), "dc3fd0fb4cabdbcfe525");
}

/// `encode_view(view, structure_token(view)).hex()` of the synthetic view the test below writes from keyed faces.
const VIEW_HEX: &str = concat!(
    "43465642010000000700000000000000040000000200000006000000060000000100000001000000020000000200000004000000090000004300000000000000",
    "00000000000000006234376233313036313462666334613561643536000000000000000000000000000000000000000000000000000000000000f03f00000000",
    "000000000000000000000000000000000000f03f000000000000f03f00000000000000800000000000000000000000000000f03f000000000000e03f00000000",
    "000000000000000000000000000000000000f03f00000000000000000000000000000000000000000000f03f0000000000000000000000000000000000000000",
    "0000f03f00000000000000000000000000000000000000000000f03f00000000000000000000000000000000000000000000f03f000000000000000000000000",
    "0000f03f000000000000f03f00000000000000000000000000000000000000000000f03f000000000000f03f0000000000000000000000000000f03f00000000",
    "00000000010000000000000000000000030000000600000000000000010000000200000000000000020000000300000000000000020000000000000002000000",
    "03000000000000000000000002000000000000000100000003000000040000000000000002000000040000000500000006000000070000000800000000000000",
    "050000001300000021000000300000003f000000400000004100000042000000430000007265762d316c6f636174696f6e3a7372633a316c6f636174696f6e3a",
    "7372633a32626f756e646172793a4f50454e3a79626f756e646172793a57414c4c3a7863646162",
);

#[test]
fn a_view_writes_the_bytes_of_the_python_encoder() {
    use crate::view::{view_bytes, KeyedFace, ViewFaces, ViewInput, ViewVertex};
    use std::collections::HashMap;
    let vertex = |key: &str, position: [f64; 3], reference: Option<&str>| ViewVertex { key: key.into(), position, reference: reference.map(str::to_owned) };
    let vertices = vec![
        vertex("a", [0.0, 0.0, 0.0], None),
        vertex("b", [1.0, 0.0, 0.0], Some("location:src:1")),
        vertex("c", [1.0, 1.0, -0.0], Some("location:src:2")),
        vertex("d", [0.0, 1.0, 0.5], None),
    ];
    let faces = vec![
        KeyedFace { ring: texts(&["a", "b", "c"]), uvs: vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]], claim: "claim:0".into() },
        KeyedFace { ring: texts(&["a", "c", "d"]), uvs: vec![[0.0, 0.0], [1.0, 1.0], [0.0, 1.0]], claim: "claim:1".into() },
    ];
    let shifts = HashMap::new();
    let interface = vec![texts(&["a", "c"])];
    let input = ViewInput {
        patch_id: 7,
        revision: "rev-1",
        plane: [0.0, 0.0, 1.0],
        shifts: &shifts,
        source: Some([0.0, 0.0, 1.0]),
        vertices: &vertices,
        faces: ViewFaces::Keyed(&faces),
        interface_chains: &interface,
        boundary_chains: vec![("boundary:WALL:x".into(), texts(&["a", "b"])), ("boundary:OPEN:y".into(), texts(&["c", "d"]))],
    };
    assert_eq!(hex(&view_bytes(&input).expect("the view")), VIEW_HEX);
    let opposed = ViewInput { source: Some([0.0, 0.0, -1.0]), ..input };
    assert_eq!(view_bytes(&opposed).unwrap_err(), "the plane normal opposes the source (ADAPTER_NORMAL_OPPOSES_SOURCE)");
}
