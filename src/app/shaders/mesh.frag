#version 450

layout(push_constant) uniform Push { mat4 view_proj; vec4 color; } pc;
layout(set = 0, binding = 0) uniform sampler2D base;
layout(location = 0) in vec3 in_normal;
layout(location = 1) in vec2 in_uv;
layout(location = 0) out vec4 out_color;

void main() {
  const vec3 light = normalize(vec3(0.4, 0.8, 0.5));
  // Two-sided: rigs often have single-sided cloth and inverted normals.
  const float lambert = abs(dot(normalize(in_normal), light));
  const vec4 tex = texture(base, in_uv);
  out_color = vec4(tex.rgb * pc.color.rgb * (0.35 + 0.65 * lambert), 1.0);
}
