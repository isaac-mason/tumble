@block materials
const uint CUBE = 0u;
const uint TRUCK = 1u;
const uint WHEEL = 2u;
const uint CAN = 3u;
const uint CEREAL = 7u;
const uint BASKET = 9u;
const uint FLOOR = 11u;
const uint BAG = 24u;
const uint SACK = 25u;
const uint AWNING = 30u;
const uint WRAP = 31u;
const uint ROUND_FRUIT = 32u;
const uint TOY = 33u;
const uint PANEL = 34u;
const uint SHADOW = 35u;
const uint DECAL = 36u;
const uint MOTES = 37u;
const uint LAMP = 1u;
const uint HOUSING = 2u;
const uint COLD = 3u;
const uint EXIT_LIGHT = 4u;
const uint UNLIT_LAMP = 5u;
const uint PRICE_RAIL = 6u;
@end

@block bayer
float threshold(vec2 pos) {
    ivec2 p = ivec2(pos) & 3;
    int a = p.x ^ p.y;
    return float((a & 1) * 8 + (p.y & 1) * 4 + (a & 2) + ((p.y & 2) >> 1)) / 16.0 - 0.47;
}
@end

@block lamps
vec2 swing(vec2 at, vec4 pulse) {
    vec2 offset = at - pulse.xy;
    float strength = max(0.0, 1.0 - length(offset) / 14.0) * pulse.w;
    float t = pulse.z;
    float bend = strength * sin(15.0 * t) * max(0.0, 1.0 - t * .78);
    float blink = t < .42 && (t < .078 || (t > .18 && t < .29)) ? strength : 0.0;
    return vec2(bend, blink);
}
@end

@vs scene_vs
@include_block materials
@include_block lamps
layout(binding = 0) uniform camera {
    vec4 eye;
    vec4 right;
    vec4 up;
    vec4 forward;
    vec4 jolt;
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
flat out uint kind;
flat out uint surface;

vec3 rotate(vec3 v) { return v + 2.0 * cross(rotation.xyz, cross(rotation.xyz, v) + rotation.w * v); }

void main() {
    surface = uint(tint.a * 255.0 + .5);
    local = point.xyz;
    vec3 p;
    if (mesh == SHADOW) {
        vec2 axis = rotation.xy;
        local.xz *= 2.0 * (extent.xz + rotation.z);
        p = position + vec3(local.x * axis + local.z * vec2(-axis.y, axis.x), 0.0).xzy;
        n = vec3(0, 1, 0);
        paint = vec4(extent.xz, rotation.zw);
    } else if (mesh == DECAL) {
        vec2 axis = rotation.xy;
        vec2 xy = local.xz * extent.xz;
        p = position + vec3(xy.x * axis + xy.y * vec2(-axis.y, axis.x), 0.0).xzy;
        n = vec3(0, 1, 0);
        paint = vec4(tint.rgb, rotation.z);
        local.y = rotation.w;
    } else if (mesh == MOTES) {
        p = position + normalize(right.xyz) * local.x * extent.x + normalize(up.xyz) * local.z * extent.y;
        n = vec3(0, 1, 0);
        paint = vec4(tint.rgb, rotation.x);
        local.y = rotation.y;
    } else {
        if (mesh == PANEL) local.xy = sign(local.xy) * .5;
        if (mesh == FLOOR) local.y = .5;
        p = rotate(local * extent) + position;
        if (surface == LAMP || surface == HOUSING) {
            vec2 motion = swing(position.xz, jolt);
            p.x += motion.x * (10.0 - p.y) * .94;
            p.y += motion.x * local.x * extent.x * .58;
            if (surface == LAMP && motion.y > .12) surface = UNLIT_LAMP;
        }
        n = rotate(normal.xyz * sign(extent));
        paint = vec4(tint.rgb, point.w * 128.0);
    }
    vec3 v = p - eye.xyz;
    float z = dot(v, forward.xyz);
    gl_Position = vec4(dot(v, right.xyz), dot(v, up.xyz), 0.35, z);
    world = vec4(p, z);
    kind = mesh;
}
@end

@fs scene_fs
@include_block materials
@include_block bayer
@include_block lamps
layout(binding = 1) uniform lighting {
    vec4 rig;
    vec4 pulse;
    vec4 options;
};
layout(binding = 0) uniform texture2D colormap;
layout(binding = 0) uniform sampler nearest_map;
in vec3 local;
in vec3 n;
in vec4 paint;
in vec4 world;
flat in uint kind;
flat in uint surface;
layout(location = 0) out vec4 frag;
layout(location = 1) out vec4 geometry;
vec3 decal_color(float density) {
    vec2 uv = local.xz * 2.0;
    vec3 color = paint.rgb;
    float edge = 1.0;
    if (paint.w < .5) {
        edge = (1.0 - smoothstep(.67, 1.0, abs(uv.y))) * .84;
        if (abs(uv.y) < .09) edge *= .52;
    } else {
        float r = length(uv) + .10 * sin(uv.x * 11.0 + local.y * 6.0) * cos(uv.y * 9.0);
        edge = 1.0 - smoothstep(.77, 1.0, r);
        if (paint.w > 2.5) edge *= .67;
        else if (paint.w > 1.5 && length(uv - vec2(.12, -.08)) < .39) color = vec3(1, .59, .03);
        else if (r < .73 && r > .58 && uv.y < -.2) color = mix(color, vec3(1), .46);
    }
    if (density >= edge) discard;
    return color;
}

vec3 particle_color(float density) {
    float age = local.y;
    vec2 uv = local.xz * 2.0;
    float r = length(uv);
    float coverage = 1.0 - age * age;
    if (paint.w < .5) {
        coverage = .54 * (1.0 - age) * (1.0 - smoothstep(.44, 1.0, r));
    } else if (paint.w < 1.5) {
        coverage *= step(r, .96);
    } else coverage *= step(abs(uv.x) + abs(uv.y), 1.14);
    if (density >= coverage) discard;
    return paint.rgb * (paint.w < .5 ? 1.0 : r < .58 ? 1.08 : .88);
}

vec3 floor_color(vec3 p, float density) {
    vec2 grid = p.xz * 0.62;
    float tile = mod(floor(grid.x) + floor(grid.y), 2.0);
    vec3 color = mix(vec3(0.94, 0.89, 0.79), vec3(0.74, 0.84, 0.81), tile);
    if (p.x < -8.0 && p.z > 24.0) color *= vec3(0.77, 1.0, 0.81);
    if (p.x > 8.0 && p.z > 25.0) color *= vec3(0.97, 0.82, 0.87);
    if (p.z < -34.0 || p.x > 34.0 && p.z < 6.0) color *= vec3(0.74, 0.92, 1.0);
    vec2 lane = abs(p.xz + vec2(0.0, 4.5)) - vec2(30.5, 26.0);
    float loop = length(max(lane + 3.5, vec2(0.0))) + min(max(lane.x, lane.y) + 3.5, 0.0) - 3.5;
    if (abs(loop) < 3.28) color *= vec3(0.91, 0.96, 1.0);
    if (abs(abs(loop) - 3.2) < .086) color = vec3(0.15, 0.56, 0.59);
    if (min(fract(grid.x), fract(grid.y)) < 0.018) color *= 0.88;
    if (kind == SHADOW) {
        vec2 q = abs(local.xz) - paint.xy + paint.z;
        float distance = length(max(q, vec2(0))) + min(max(q.x, q.y), 0.0);
        float coverage = .82 * paint.w * (1.0 - smoothstep(0.0, 2.0 * paint.z, distance));
        if (coverage <= density) discard;
        color *= vec3(.80, .83, .90);
    }
    return color;
}

vec3 product_color(vec3 color) {
    if (surface == PRICE_RAIL && abs(fract(local.x * 3.0 + .5) - .5) < .126) color = vec3(1, .79, .21);
    if (kind == BASKET && paint.w < .5 && local.y > -.399) {
        float u = min(abs(local.x), abs(local.z));
        vec2 wire = abs(fract(vec2(u * 7.0, local.y * 4.0) + .5) - .5);
        if (u < .47 && local.y < .399 && wire.x > .12 && wire.y > .105) discard;
    }
    if (kind == CEREAL || kind == CAN) {
        float y = local.y;
        if (abs(y) < 0.37) {
            if (abs(y + 0.06) < 0.075 || abs(y - 0.29) < 0.032) color = vec3(1, 0.94, 0.73);
            if (kind == CEREAL) {
                float ring = length(vec2(min(abs(local.x), abs(local.z)), y + 0.14));
                if (abs(ring - 0.18) < 0.066) color = vec3(1, 0.75, 0.12);
            }
        }
    }
    if (kind == BAG || kind == SACK) {
        float r = length(vec2(min(abs(local.x), abs(local.z)), local.y + .06));
        if (r < .25) color = r < .17 ? vec3(1.0, .79, .25) : vec3(1.0, .97, .82);
        if (abs(local.y) > .37) color *= .68;
    }
    if (kind == AWNING && mod(floor((local.z + .5) * 12.0), 2.0) == 0.0) color = vec3(1.0, .93, .72);
    if (kind == WRAP) {
        if (local.y > .24 || local.y < -.32) color = mix(color, vec3(.69, .91, 1.0), .71);
        if (abs(local.y + .04 + .1 * sin((local.x + local.z) * 8.0)) < .06) color = vec3(.92, 1.0, 1.0);
    }
    if (kind == ROUND_FRUIT && cos(atan(local.x, local.z) * 9.0) > .33) color *= vec3(.37, .57, .42);
    if (kind == TOY && (abs(local.y) < .09 || abs(local.x) < .07)) color = vec3(1.0, .95, .76);
    if (kind == TRUCK && paint.w < 0.5 && abs(abs(local.x) - 0.24) < 0.045) color = vec3(1.0, 0.93, 0.72);
    return color;
}

vec3 night_lighting(vec3 lit, vec3 color, vec3 p, bool ground, float density) {
    vec2 delta = p.xz - rig.xy;
    float ahead = dot(delta, rig.zw) - 2.45;
    float side = abs(dot(delta, vec2(-rig.w, rig.z)));
    float width = 1.0 + .275 * max(0.0, ahead);
    float reach = 1.0 - smoothstep(8.0, 25.0, ahead);
    float beam = (1.0 - smoothstep(.48, 1.0, abs(side - .98) / width)) * reach;
    beam *= step(-.15, ahead) * (1.0 - smoothstep(1.0, 3.8, p.y));
    vec3 blue = lit * vec3(.22, .30, .54) + vec3(.028, .026, .102);
    if (kind == TRUCK || kind == WHEEL) blue = lit * vec3(.8, .62, .79) + vec3(.026, .028, .08);
    if (kind == MOTES) blue = lit * vec3(.78, .77, .91);
    if (ground) {
        float back = clamp((-p.z - 39.0) * .19, 0.0, 1.0) * step(p.x, 24.0);
        float wall = clamp((p.x - 40.0) * .21, 0.0, 1.0) * step(p.z, 5.5) * step(-31.0, p.z);
        if (max(back, wall) > density) blue += vec3(.02, .15, .22);
    }
    lit = beam > density ? lit * vec3(1.22, 1.02, .62) + vec3(.08, .05, .01) : blue;
    if (kind == TRUCK && local.z > .47 && abs(local.x) > .37 && abs(local.y + .035) < .095) lit = vec3(1, .11, .08);
    if (surface == LAMP) lit = vec3(.42, .73, 1);
    if (surface == COLD) lit = color * vec3(.83, 1.16, 1.28) + vec3(.02, .13, .2);
    if (surface == EXIT_LIGHT) lit = color * 1.24 + vec3(.05, .22, .08);
    if (kind == TRUCK && local.z < -.44 && abs(abs(local.x) - .34) < .097 && abs(local.y) < .099)
        lit = vec3(1, .95, .68);
    return lit;
}

void main() {
    float d = threshold(gl_FragCoord.xy);
    float z = world.w;
    vec3 p = world.xyz;
    vec3 texel = texelFetch(sampler2D(colormap, nearest_map), ivec2(int(paint.w + 0.5), 0), 0).rgb;
    vec3 color = paint.w < 0.5 ? paint.rgb : texel;
    float light = dot(n, normalize(vec3(-0.5, 0.85, 0.38))) + d * 0.23;
    vec3 shade = light > 0.66 ? vec3(1.1, 1.05, 1.0) : light > 0.05 ? vec3(0.94, 0.94, 1) : vec3(0.63, 0.65, 0.82);
    float density = d + .5;
    if (kind == DECAL) color = decal_color(density);
    else if (kind == MOTES) {
        color = particle_color(density);
        shade = vec3(1);
    } else if (kind == FLOOR || kind == SHADOW) color = floor_color(p, density);
    color = product_color(color);
    if (kind == PANEL || kind == CUBE && (p.y > 4.0 || abs(p.z) < 17.0 && abs(n.z) > 0.99)) shade = vec3(1);
    vec3 lit = color * shade;
    bool night = options.x > .5;
    bool ground = kind == FLOOR || kind == SHADOW || kind == DECAL;
    if (ground) {
        vec2 cell = vec2(5.5, 8);
        vec2 lamp = round(p.xz / cell) * cell;
        vec2 motion = swing(lamp, pulse);
        vec2 delta = (p.xz - lamp - vec2(motion.x * 1.5, 0.0)) / vec2(2.85, 4.65);
        float pool = (1.0 - smoothstep(.27, 1.0, length(delta))) * (1.0 - motion.y);
        if (abs(lamp.y) > 40.0) pool = 0.0;
        if (night) lit *= .72 + .48 * step(density, pool);
        else lit *= .96 + .105 * step(density, pool);
    }
    if (night) lit = night_lighting(lit, color, p, ground, density);
    if (surface == UNLIT_LAMP) lit = night ? vec3(.09, .14, .24) : vec3(.48, .61, .73);
    float fog = clamp((z - 13.0) / 89.0, 0, 0.66);
    fog = floor(fog * 10.0 + 0.5 + d) * 0.1;
    frag = vec4(mix(lit, night ? vec3(.055, .074, .19) : vec3(.68, .79, .96), fog), 1);
    geometry = kind == MOTES ? vec4(1) : vec4(n * 0.5 + 0.5, log2(1.0 + z) / 8.0);
}
@end
@program scene scene_vs scene_fs

@vs outline_vs
out vec2 uv;
void main() {
    vec2 p = vec2((gl_VertexIndex << 1) & 2, gl_VertexIndex & 2);
    uv = vec2(p.x, 1.0 - p.y);
    gl_Position = vec4(p * 2.0 - 1.0, 0, 1);
}
@end

@fs outline_fs
@include_block bayer
layout(binding = 0) uniform texture2D source;
layout(binding = 1) uniform texture2D normals;
layout(binding = 2) uniform texture2D hud;
layout(binding = 0) uniform sampler pixels;
in vec2 uv;
out vec4 frag;

float edge(vec4 a, vec4 b) {
    if (b.w == 1.0) return 0.0;
    float dz = a.w - b.w;
    return max(step(0.014, dz), step(0.61, length(a.xyz - b.xyz)) * 0.62);
}

void main() {
    vec2 size = vec2(textureSize(sampler2D(normals, pixels), 0));
    vec2 pixel = 1.0 / size;
    vec3 c = texture(sampler2D(source, pixels), uv).rgb;
    vec4 a = texture(sampler2D(normals, pixels), uv);
    float ink = max(edge(a, texture(sampler2D(normals, pixels), uv + vec2(pixel.x, 0))),
                    edge(a, texture(sampler2D(normals, pixels), uv + vec2(0, pixel.y))));
    ink = max(ink, step(0.014, a.w - min(texture(sampler2D(normals, pixels), uv - vec2(pixel.x, 0)).w,
                                         texture(sampler2D(normals, pixels), uv - vec2(0, pixel.y)).w)));
    if (a.w == 1.0) ink = 0.0;
    c = mix(c, vec3(0.08, 0.065, 0.17), ink * 0.8 * (1.0 - smoothstep(0.38, 0.66, a.w) * 0.8));
    c = floor(c * 23.0 + 0.5 + 0.48 * threshold(uv * size)) / 23.0;
    ivec2 at = ivec2(uv * size) - ivec2(8);
    if (at.y >= 328) at.y -= 312;
    else if (at.y >= 16) at.y = 32;
    if (at.x >= 0 && at.x < 512 && at.y >= 0 && at.y < 32) {
        vec4 overlay = texelFetch(sampler2D(hud, pixels), at, 0);
        c = mix(c, overlay.rgb, overlay.a);
    }
    frag = vec4(c, 1);
}
@end
@program outline outline_vs outline_fs
