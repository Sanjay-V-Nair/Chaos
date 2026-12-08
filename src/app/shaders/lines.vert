#version 450

layout(push_constant) uniform Push { mat4 view_proj; } pc;
layout(location = 0) in vec3 in_pos;
layout(location = 1) in vec4 in_color;  // unorm8x4
layout(location = 0) out vec4 out_color;

void main() {
  gl_Position = pc.view_proj * vec4(in_pos, 1.0);
  out_color = in_color;
}
