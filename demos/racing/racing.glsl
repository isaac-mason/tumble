@block ids
const uint BLOCK = 0u;
const uint RACER = 1u;
const uint WHEEL = 2u;
const uint ROAD = 3u;
const uint CURVE = 4u;
const uint INCLINE = 6u;
const uint HUMP = 7u;
const uint ARROW = 8u;
const uint PYLON = 11u;
const uint ARCH = 13u;
const uint FLAG = 14u;
const uint RUBBER = 15u;
const uint DRUM = 16u;
const uint SHADOW = 18u;
const uint SKID = 19u;
const uint SMOKE = 20u;
const uint CHECKERS = 1u;
const uint PAD = 2u;
const uint LIT = 3u;
const uint GHOST = 4u;
const uint WOOD = 5u;
const uint BODY = 6u;
const uint LIGHTS = 7u;
const uint EXHAUST = 8u;
const uint GRASS = 9u;
const uint ROAD_EDGE = 10u;
@end
@block bayer
float threshold(vec2 pos) {
    ivec2 p = ivec2(pos) & 3;
    int a = p.x ^ p.y;
    return float((a & 1) * 8 + (p.y & 1) * 4 + (a & 2) + ((p.y & 2) >> 1)) / 16.0 - 0.47;
}
@end

@vs scene_vs
@include_block ids
layout(binding = 0) uniform camera {
    vec4 eye;
    vec4 right;
    vec4 up;
    vec4 forward;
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
    vec3 p = rotate(local * extent) + position;
    n = rotate(normal.xyz * sign(extent));
    paint = vec4(tint.rgb, point.w * 128.0);
    if (mesh == SMOKE) {
        p = position + normalize(right.xyz) * local.x * extent.x + normalize(up.xyz) * local.z * extent.y;
        local.y = extent.z;
    }
    vec3 v = p - eye.xyz;
    float z = dot(v, forward.xyz);
    gl_Position = vec4(dot(v, right.xyz), dot(v, up.xyz), .25, z);
    if (eye.w > .5) gl_Position.zw = vec2(1.0 - z / 200.0, 1);
    world = vec4(p, z);
    kind = mesh;
}
@end

@fs scene_fs
@include_block ids
@include_block bayer
layout(binding = 1) uniform lighting {
    vec4 rigs[5];
    vec4 heights[5];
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

vec3 road_color(vec3 color) {
    if (paint.w < .5) return color;
    if (color.r > .86) {
        if (kind == ARROW && abs(local.x) < .16) return vec3(1,.84,.25);
        float stripe = kind == CURVE ? atan(.5 - local.z, .5 - local.x) * 10.19 : local.z * 12.0;
        return mod(floor(stripe), 2.0) < 1.0 ? vec3(.96,.21,.26) : vec3(1,.96,.8);
    }
    if (kind == INCLINE && fract(local.z * 5.0 - abs(local.x) * 2.4) < .22) return vec3(1,.62,.12);
    if (kind == HUMP && abs(local.z) < .18) return vec3(.87,.46,.2);
    if (kind == ROAD && abs(local.x) < .005 && fract(local.z * 3.0) < .42) return vec3(.87,.8,.69);
    float lane = kind == CURVE ? length(.5 - local.xz) - .5 : local.x;
    return color * (abs(lane) > .305 ? .78 : 1.0);
}

vec3 finish_color() {
    vec2 p = abs(n.y) > .5 ? local.xz : local.xy;
    vec2 squares = kind == FLAG ? vec2(7, 12) : vec2(22, 3);
    float check = mod(floor((p.x + .5) * squares.x) + floor((p.y + .5) * squares.y), 2.0);
    return check < 1.0 ? vec3(.095,.084,.18) : vec3(1,.98,.85);
}

vec3 details(vec3 color) {
    if (surface == ROAD_EDGE) return road_color(color);
    if (surface == CHECKERS) return finish_color();
    if (surface == GRASS) {
        vec2 tile = floor(world.xz / 6.5);
        return color * (.94 + .055 * mod(tile.x + tile.y, 2.0));
    }
    if (surface == PAD) {
        float arrow = fract(local.z * 3.0 - abs(local.x) * 1.4);
        return abs(local.x) > .46 || arrow < .35 ? paint.rgb : vec3(.05,.31,.45);
    }
    if (surface == WOOD) {
        vec2 p = abs(n.y) > .6 ? local.xz : vec2(min(abs(local.x), abs(local.z)), local.y);
        p = abs(p);
        if (max(p.x,p.y) > .46) return color * .47;
        if (max(p.x,p.y) > .37 || abs(p.x - p.y) < .065) return color * 1.29;
        return color * .83;
    }
    if (kind == PYLON && abs(local.y - .072) < .105) return vec3(1,.95,.83);
    if (kind == DRUM && abs(abs(local.y) - .26) < .075) return vec3(.94,.94,.85);
    if (kind == RUBBER && abs(local.y) > .39) return color * .72;
    if (surface == BODY && paint.w < .5) {
        if (paint.g > .7 && abs(local.x) < .09) return vec3(.14,.10,.23);
        if (paint.b > .7 && abs(local.x) > .26) return vec3(.93,.96,1);
        if (paint.g < .7 && abs(abs(local.x) - .12) < .034) return vec3(1,.92,.72);
    }
    return color;
}

float headlight(vec4 rig, float height) {
    vec2 delta = world.xz - rig.xy;
    float z = dot(delta, rig.zw) - 1.95;
    float x = abs(dot(delta, vec2(-rig.w,rig.z)));
    float beam = 1.0 - smoothstep(.24, 1.0, abs(x - .82) / (.74 + .31 * max(z,0.0)));
    beam *= step(0.0, z) * (1.0 - smoothstep(10.0, 38.0, z));
    return beam * (1.0 - smoothstep(1.0, 4.0, world.y - height));
}

vec3 headlights(vec3 lit, float d) {
    float beam = 0.0;
    for (int i = 0; i < int(options.w); ++i)
        beam = max(beam, headlight(rigs[i], heights[i].x));
    vec3 dark = lit * vec3(.25,.33,.58) + vec3(.012,.018,.08);
    if (kind == RACER || kind == WHEEL) dark = lit * vec3(.86,.62,.81) + vec3(.05,.04,.1);
    float level = floor(beam * 4.0 + d) * .25;
    return mix(dark, lit * vec3(1.38,1.25,.84) + vec3(.11,.07,.02), level);
}

void main() {
    float d = threshold(gl_FragCoord.xy);
    float coverage = d + .5;
    vec3 texel = texelFetch(sampler2D(colormap, nearest_map), ivec2(int(paint.w + .5), 0), 0).rgb;
    vec3 color = details(paint.w < .5 ? paint.rgb : texel);
    float sun = dot(normalize(n), normalize(vec3(-.6,.9,.3))) + .19 * d;
    vec3 shade = sun > .62 ? vec3(1.12,1.05,1.0) : sun > .08 ? vec3(.93,.91,1) : vec3(.6,.62,.81);
    vec3 lit = color * shade;
    bool night = options.x > .5;
    if (night) lit = headlights(lit, coverage);
    if (surface == PAD || surface == LIT || surface == LIGHTS || surface == EXHAUST) lit = color * 1.2;
    if (surface == GHOST) {
        if (coverage > .45) discard;
        lit = vec3(.42,1,1);
    }
    if (kind == SHADOW && coverage > .76 - smoothstep(.32,.54,length(local.xz))) discard;
    if (kind == SKID && coverage > .88) discard;
    if (kind == SMOKE && coverage > .44 * local.y * (1.0 - smoothstep(.24,.5,length(local.xz)))) discard;
    float fog = options.y > .5 ? 0.0 : smoothstep(22.0,168.0,world.w);
    fog = floor(fog * 12.0 + .5 + d) / 12.0;
    frag = vec4(mix(lit, night ? vec3(.13,.13,.32) : vec3(.95,.82,.73), fog), 1);
    geometry = vec4(n * .5 + .5, log2(1.0 + world.w) / 9.0);
    if (kind == SMOKE || kind == SHADOW || kind == SKID || surface == GHOST) geometry = vec4(.5,.5,.5,.98);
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
layout(binding = 2) uniform display { vec4 output_size; };
layout(binding = 0) uniform texture2D source;
layout(binding = 1) uniform texture2D normals;
layout(binding = 2) uniform texture2D hud;
layout(binding = 0) uniform sampler pixels;
in vec2 uv;
out vec4 frag;

vec3 skyline(vec2 pixel, vec2 size) {
    bool night = output_size.x > .5;
    vec3 forward = output_size.yzw;
    vec3 right = normalize(cross(forward, vec3(0,1,0)));
    vec2 plane = (pixel - size * .5) / (size.y * .89);
    vec3 ray = normalize(forward + plane.x * right - plane.y * cross(right, forward));
    float x = atan(ray.x,-ray.z);
    float d = threshold(pixel);
    vec3 horizon = night ? vec3(.38,.2,.54) : vec3(1,.87,.72);
    vec3 zenith = night ? vec3(.04,.05,.22) : vec3(.17,.63,.95);
    float t = clamp(ray.y * 2.9,0.0,1.0);
    vec3 color = mix(horizon,zenith,floor(t * 12.0 + .5 + d) / 12.0);
    if (night && fract(sin(dot(floor(ray.xy * 250.0),vec2(19.4,37.9))) * 2653.7) > .996) color = vec3(.87,.86,1);
    float disc = length(ray - normalize(vec3(.39,.183,-1.0)));
    if (disc < .068) color = night ? vec3(.83,.91,1) : vec3(1,.99,.78);
    float ridge = .084 + .065 * sin(8.0 * x) + .06 * abs(sin(17.0 * x)) + .012 * sin(49.0 * x);
    if (ray.y < ridge) {
        color = night ? vec3(.18,.15,.37) : vec3(.62,.56,.76);
        if (ray.y > .165 + .012 * sin(x * 63.0)) color += night ? .12 : .28;
    }
    float hill = .062 + .055 * sin(11.0*x + .7) + .015 * sin(32.0*x);
    if (ray.y < hill) color = night ? vec3(.12,.1,.27) : vec3(.33,.54,.63);
    return color;
}

float edge(vec4 a, vec4 b) {
    if (b.w > .96) return 0.0;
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
    if (a.w > .96) ink = 0.0;
    if (a.w == 1.0) c = skyline(floor(uv * size), size);
    c = mix(c, vec3(0.08, 0.065, 0.17), ink * 0.8 * (1.0 - smoothstep(0.38, 0.66, a.w) * 0.8));
    c = floor(c * 23.0 + 0.5 + 0.48 * threshold(uv * size)) / 23.0;
    vec4 overlay = texture(sampler2D(hud, pixels), uv);
    frag = vec4(mix(c, overlay.rgb, overlay.a), 1);
}
@end
@program outline outline_vs outline_fs
