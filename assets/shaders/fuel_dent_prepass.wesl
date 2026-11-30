// The prepass of a squeezed FUEL (fuel_dent.wesl): its depth, normals and motion, and its shadows,
// from the same flattened shape. Bevy's own prepass vertex shader (bevy_pbr prepass/prepass.wesl)
// otherwise, without its skinning and morph targets; the standard material's prepass fragment.
import bevy_pbr::{
    prepass::io::{Vertex, VertexOutput, decompress_vertex},
    render::{
        mesh_functions,
        view_transformations::position_world_to_clip,
    },
};

// (as fuel_dent.wesl has them)
@group(constants::MATERIAL_BIND_GROUP) @binding(103) var<storage, read> dents: array<vec4<f32>>;
// FUEL's radius (js constants.js FUEL.radius: 5.91in / 2)
const R: f32 = 0.0750570;
struct Squashed { p: vec3<f32>, n: vec3<f32> }
// one patch c (xyz its normal, w its distance from the center) on the point p (normal nrm)
fn squash1(c: vec4<f32>, p: vec3<f32>, nrm: vec3<f32>) -> Squashed {
    let k = 0.01 + 1.2 * max(0.0, R - c.w); // the blend band: wider for a deeper squash
    let h = dot(p, c.xyz);
    let q = max(k - abs(h - c.w), 0.0) / k;
    let hs = min(h, c.w) - q * q * k * 0.25;
    var out = Squashed(p, nrm);
    if (hs < h) {
        out.p = p - c.xyz * (h - hs);
        out.n = normalize(mix(c.xyz, nrm, clamp(0.5 + 0.5 * (c.w - h) / k, 0.0, 1.0)));
    }
    return out;
}
// FUEL tag's four patches (no patch: a plane beyond the ball, w 1)
fn squash(tag: u32, p: vec3<f32>, n: vec3<f32>) -> Squashed {
    var s = Squashed(p, n);
    for (var j = 0u; j < 4u; j++) { s = squash1(dents[4u * tag + j], s.p, s.n); }
    return s;
}

@vertex
fn vertex(vin: Vertex) -> VertexOutput {
    var out: VertexOutput;
    var vertex = decompress_vertex(vin, vin.instance_index);
    let tag = mesh_functions::get_tag(vin.instance_index);
@if(VERTEX_NORMALS) {
    let s = squash(tag, vertex.position, vertex.normal);
    vertex.position = s.p;
    vertex.normal = s.n;
}
@if(!VERTEX_NORMALS)
    vertex.position = squash(tag, vertex.position, vec3<f32>(0.0, 1.0, 0.0)).p;

    let world_from_local = mesh_functions::get_world_from_local(vin.instance_index);
    out.world_position = mesh_functions::mesh_position_local_to_world(world_from_local, vec4<f32>(vertex.position, 1.0));
    out.position = position_world_to_clip(out.world_position.xyz);
@if(UNCLIPPED_DEPTH_ORTHO_EMULATION) {
    out.unclipped_depth = out.position.z;
    out.position.z = min(out.position.z, 1.0); // Clamp depth to avoid clipping
}

@if(VERTEX_UVS_A)
    out.uv = vertex.uv;
@if(VERTEX_UVS_B)
    out.uv_b = vertex.uv_b;

@if(NORMAL_PREPASS_OR_DEFERRED_PREPASS) {
@if(VERTEX_NORMALS)
    out.world_normal = mesh_functions::mesh_normal_local_to_world(vertex.normal, vin.instance_index);
@if(VERTEX_TANGENTS)
    out.world_tangent = mesh_functions::mesh_tangent_local_to_world(world_from_local, vertex.tangent, vin.instance_index);
}

@if(VERTEX_COLORS)
    out.color = vertex.color;

    // (where it was last frame, for the motion vectors: flattened as it is now)
@if(MOTION_VECTOR_PREPASS) {
    let prev_model = mesh_functions::get_previous_world_from_local(vin.instance_index);
    out.previous_world_position = mesh_functions::mesh_position_local_to_world(prev_model, vec4<f32>(vertex.position, 1.0));
}

@if(VERTEX_OUTPUT_INSTANCE_INDEX)
    out.instance_index = vin.instance_index;

@if(VISIBILITY_RANGE_DITHER)
    out.visibility_range_dither = mesh_functions::get_visibility_range_dither_level(vin.instance_index, world_from_local[3]);

    return out;
}
