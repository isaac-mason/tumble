@block bayer
float threshold(vec2 pos) {
    ivec2 p = ivec2(pos) & 3;
    int a = p.x ^ p.y;
    return float((a&1)*8 + (p.y&1)*4 + (a&2) + ((p.y&2)>>1)) / 16.0 - 0.47;
}
@end

@vs scene_vs
layout(binding=0) uniform camera {
    vec4 eye;
    vec4 right;
    vec4 up;
    vec4 forward;
    vec4 truck;
};
in vec4 point;
in vec4 normal;
in vec3 position;
in vec4 rotation;
in vec3 extent;
in vec4 tint;
in uint mesh;
out vec3 local;
out vec3 n;
out vec4 paint;
out vec4 world;
out vec4 shadow;
flat out uint kind;
vec3 rotate(vec3 v) {
    return v + 2.0 * cross(rotation.xyz, cross(rotation.xyz, v) + rotation.w * v);
}
void main() {
    local = point.xyz;
    vec3 p = rotate(local * extent) + position;
    vec3 v = p - eye.xyz;
    float z = dot(v, forward.xyz);
    gl_Position = vec4(dot(v, right.xyz), dot(v, up.xyz), z - 0.1, z);
    world = vec4(p,z);
    n = rotate(normal.xyz * sign(extent));
    paint = vec4(tint.rgb, point.w * 128.0);
    kind = mesh;
    vec2 d = p.xz - truck.xy;
    shadow = vec4(dot(d,truck.zw),dot(d,vec2(-truck.w,truck.z)),length(eye.xyz-vec3(truck.x,1.15,truck.y)),dot(v,normalize(right.xyz)));
}
@end

@fs scene_fs
@include_block bayer
layout(binding=0) uniform texture2D colormap;
layout(binding=0) uniform sampler nearest_map;
in vec3 local;
in vec3 n;
in vec4 paint;
in vec4 world;
in vec4 shadow;
flat in uint kind;
layout(location=0) out vec4 frag;
layout(location=1) out vec4 geometry;
void main() {
    float d = threshold(gl_FragCoord.xy);
    float z = world.w;
    vec3 p = world.xyz;
    if (kind != 1u && kind != 2u && kind != 11u && z < shadow.z-3.2 && p.y > 0.04 && (abs(shadow.w)<1.95+d*0.32 || p.y>4.0 || abs(p.x)>23.8 || abs(p.z)>28.8)) discard;
    vec3 texel = texelFetch(sampler2D(colormap,nearest_map),ivec2(int(paint.w+0.5),0),0).rgb;
    vec3 color = paint.w < 0.5 ? paint.rgb : texel;
    float light = dot(n,normalize(vec3(-0.5,0.85,0.38))) + d*0.23;
    vec3 shade = light > 0.66 ? vec3(1.1,1.05,1.0) : light > 0.05 ? vec3(0.94,0.94,1) : vec3(0.63,0.65,0.82);
    if (kind == 11u) {
        vec2 grid = p.xz * 0.62;
        float tile = mod(floor(grid.x)+floor(grid.y),2.0);
        color = mix(vec3(0.94,0.89,0.79),vec3(0.74,0.84,0.81),tile);
        if (min(fract(grid.x),fract(grid.y)) < 0.018) color *= 0.88;
        float blob = length(max(abs(shadow.xy)-vec2(1.05,2.15),0.0));
        vec2 rack = abs(mod(p.xz,vec2(7,9))-vec2(3.5,4.5));
        float shelf = length(max(rack-vec2(0.53,2.8),0.0));
        if (abs(p.x)<21 && abs(p.z)<18) blob = min(blob,shelf+0.18);
        if (blob < 0.76+d*0.31) color *= vec3(0.52,0.56,0.7);
        if (blob < 0.45+d*0.22) color *= 0.68;
    }
    if (kind == 7u || kind == 3u) {
        float y = local.y;
        if (abs(y)<0.37) {
            if (abs(y+0.06)<0.075 || abs(y-0.29)<0.032) color = vec3(1,0.94,0.73);
            if (kind == 7u) {
                float ring = length(vec2(min(abs(local.x),abs(local.z)), y+0.14));
                if (abs(ring-0.18)<0.066) color = vec3(1,0.75,0.12);
            }
        }
    }
    if (kind == 1u && paint.w < 0.5 && abs(abs(local.x)-0.24)<0.045) color=vec3(1.0,0.93,0.72);
    if (kind == 0u && (p.y>4.0 || abs(p.z)<17.0 && abs(n.z)>0.99)) shade=vec3(1);
    float fog = clamp((z-13.0)/89.0,0,0.66);
    fog = floor(fog*10.0+0.5+d)*0.1;
    frag = vec4(mix(color*shade,vec3(0.68,0.79,0.96),fog),1);
    geometry = vec4(n*0.5+0.5,log2(1.0+z)/8.0);
}
@end
@program scene scene_vs scene_fs

@vs post_vs
out vec2 uv;
void main() {
    vec2 p = vec2((gl_VertexIndex << 1)&2,gl_VertexIndex&2);
    uv = vec2(p.x,1.0-p.y);
    gl_Position = vec4(p*2.0-1.0,0,1);
}
@end

@fs post_fs
@include_block bayer
layout(binding=0) uniform texture2D source;
layout(binding=1) uniform texture2D normals;
layout(binding=2) uniform texture2D hud;
layout(binding=0) uniform sampler pixels;
in vec2 uv;
out vec4 frag;
float edge(vec4 a,vec4 b) {
    float dz = a.w-b.w;
    return max(step(0.014,dz), step(0.61,length(a.xyz-b.xyz))*0.62);
}
void main() {
    vec2 size = vec2(textureSize(sampler2D(normals,pixels),0));
    vec2 pixel = 1.0/size;
    vec3 c = texture(sampler2D(source,pixels),uv).rgb;
    vec4 a = texture(sampler2D(normals,pixels),uv);
    float ink = max(edge(a,texture(sampler2D(normals,pixels),uv+vec2(pixel.x,0))),
                    edge(a,texture(sampler2D(normals,pixels),uv+vec2(0,pixel.y))));
    ink = max(ink, step(0.014,a.w-min(texture(sampler2D(normals,pixels),uv-vec2(pixel.x,0)).w,
                                        texture(sampler2D(normals,pixels),uv-vec2(0,pixel.y)).w)));
    c = mix(c,vec3(0.08,0.065,0.17),ink*0.8*(1.0-smoothstep(0.38,0.66,a.w)*0.8));
    c = floor(c*23.0 + 0.5 + 0.48*threshold(uv*size))/23.0;
    ivec2 at = ivec2(uv*size)-ivec2(8);
    if(at.y>=328) at.y-=312;
    else if(at.y>=16) at.y=32;
    if(at.x>=0 && at.x<512 && at.y>=0 && at.y<32) {
        vec4 overlay = texelFetch(sampler2D(hud,pixels),at,0);
        c = mix(c,overlay.rgb,overlay.a);
    }
    frag = vec4(c,1);
}
@end
@program post post_vs post_fs
