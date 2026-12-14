@vs scene_vs
layout(binding=0) uniform camera {
    vec4 eye;
    vec4 right;
    vec4 up;
    vec4 forward;
};
in vec3 point;
in vec3 normal;
in vec3 position;
in vec4 rotation;
in vec3 extent;
in vec4 tint;
out vec4 color;
vec3 rotate(vec3 v) {
    return v + 2.0 * cross(rotation.xyz, cross(rotation.xyz, v) + rotation.w * v);
}
void main() {
    vec3 v = rotate(point * extent) + position - eye.xyz;
    float z = dot(v, forward.xyz);
    gl_Position = vec4(dot(v, right.xyz), dot(v, up.xyz), z - 0.1, z);
    color = vec4(tint.rgb * (0.7 + 0.3 * dot(rotate(normal), vec3(0.4,0.8,0.4))), 1);
}
@end

@fs scene_fs
in vec4 color;
out vec4 frag;
void main() {
    frag = color;
}
@end
@program scene scene_vs scene_fs
