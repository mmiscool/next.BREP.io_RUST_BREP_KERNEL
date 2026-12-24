@group(0) @binding(0) var accumulated_color: texture_multisampled_2d<f32>;
@group(0) @binding(1) var accumulated_weight: texture_multisampled_2d<f32>;

@vertex
fn vs_fullscreen(@builtin(vertex_index) vertex: u32) -> @builtin(position) vec4<f32> {
    let corners = array(vec2(-1.0, -1.0), vec2(3.0, -1.0), vec2(-1.0, 3.0));
    return vec4(corners[vertex], 0.0, 1.0);
}

@fragment
fn fs_composite(
    @builtin(position) position: vec4<f32>,
    @builtin(sample_index) sample_index: u32,
) -> @location(0) vec4<f32> {
    // Composite each sample against its own opaque color before the final
    // resolve, preserving coverage at silhouettes and opaque intersections.
    let pixel = vec2<i32>(position.xy);
    let color = textureLoad(accumulated_color, pixel, i32(sample_index));
    let weight = textureLoad(accumulated_weight, pixel, i32(sample_index)).r;
    let opacity = 1.0 - color.a;
    return vec4(color.rgb / max(weight, 1e-6) * opacity, opacity);
}
