@block materials
const uint FLOOR = 3u;
const uint SHADOW = 4u;
const uint MOTES = 5u;
const uint MATTE = 0u;
const uint WINDOW = 1u;
const uint BRICKS = 2u;
const uint GLOW = 3u;
const uint SKY = 4u;
const uint WOOD = 6u;
const uint BARREL = 7u;
const uint BANNER = 8u;
const uint CANOPY = 9u;
const uint PLASTER = 10u;
const uint FLAME = 11u;
const uint SPARK = 12u;
const uint RING = 13u;
const uint VORTEX = 14u;
const uint TILES = 5u;
const uint CRYSTAL = 15u;
const uint HOURGLASS = 16u;
const uint STAR = 17u;
const uint LANTERN = 18u;
const uint STRAW = 19u;
const uint RUNES = 20u;
@end

@block bayer
float threshold(vec2 pos) {
    ivec2 p = ivec2(pos) & 3;
    int a = p.x ^ p.y;
    return float((a & 1) * 8 + (p.y & 1) * 4 + (a & 2) + ((p.y & 2) >> 1)) / 16.0 - 0.47;
}
@end

@vs scene_vs
@include_block materials
layout(binding = 0) uniform camera {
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
    local = point;
    paint = vec4(tint.rgb, 1);
    vec3 p;
    if (mesh == MOTES) {
        vec3 x = normalize(right.xyz), y = normalize(up.xyz);
        if (surface == RING) {
            p = position + vec3(local.x, 0, local.z) * extent.x;
        } else if (surface == SPARK) {
            vec2 v = vec2(dot(rotation.xyz, x), dot(rotation.xyz, y));
            vec2 across = vec2(-v.y, v.x) / max(.01, length(v));
            vec2 offset = across * extent.x * local.x + v * local.z * rotation.w;
            p = position + x * offset.x + y * offset.y;
        } else p = position + x * local.x * extent.x + y * local.z * extent.y;
        n = vec3(0, 1, 0);
        paint.w = extent.z;
    } else {
        p = rotate(local * extent) + position;
        n = rotate(normal);
    }
    vec3 v = p - eye.xyz;
    float z = dot(v, forward.xyz);
    gl_Position = vec4(dot(v, right.xyz), dot(v, up.xyz), 0.06, z);
    world = vec4(p, z);
    kind = mesh;
}
@end

@fs scene_fs
@include_block materials
@include_block bayer
layout(binding = 1) uniform lighting {
    vec4 viewer;
    vec4 fire;
    vec4 hue;
    vec4 lamps[6];
};
in vec3 local;
in vec3 n;
in vec4 paint;
in vec4 world;
flat in uint kind;
flat in uint surface;
layout(location = 0) out vec4 frag;
layout(location = 1) out vec4 geometry;

vec3 cel(vec3 n, float d) {
    float light = dot(n, normalize(vec3(-0.5, 0.85, 0.38))) + d * 0.23;
    return light > 0.66 ? vec3(1.1, 1.05, 1.0) : light > 0.05 ? vec3(0.94, 0.94, 1) : vec3(0.63, 0.65, 0.82);
}

vec3 sky(vec3 ray, bool night, float d) {
    vec3 low = night ? vec3(.44, .22, .48) : vec3(1, .85, .68);
    vec3 high = night ? vec3(.055, .07, .24) : vec3(.13, .49, .84);
    float t = floor(clamp(ray.y * 1.65, 0, 1) * 12.0 + .5 + d) / 12.0;
    vec3 color = mix(low, high, t);
    vec2 p = floor(ray.xz * 54.0 / max(.05, ray.y));
    float wisps = sin(p.x * .09) + cos(p.y * .22) + .5 * cos(p.y * .52 + p.x * .16);
    if (wisps > 1.25 && ray.y > .09)
        color = mix(color, night ? vec3(.26, .23, .48) : vec3(1, .97, .88), wisps > 1.45 ? .72 : .38);
    float sun = length(ray - normalize(vec3(.33, .64, -1)));
    if (sun < .086) color = night ? vec3(.86, 1, 1) : vec3(1, .98, .68);
    else if (sun < .14 && d < -.16) color += vec3(.16, .12, .07);
    if (night && fract(sin(dot(floor(ray * 220.0), vec3(43.1, 57.7, 31.7))) * 1031.2) > .998) color = vec3(.9, .92, 1);
    float a = atan(ray.z, ray.x);
    float hills = .15 + .095 * sin(11.0 * a) + .046 * sin(23.0 * a) + .027 * sin(51.0 * a);
    if (ray.y < hills) color = ray.y > hills - .044 ? vec3(1, .87, .77) : vec3(.57, .55, .74);
    if (ray.y < hills * .45 - .07 * sin(15.0 * a)) color = vec3(.27, .51, .59);
    if (ray.y < -.07) color = vec3(.34, .66, .76);
    if (night && ray.y < hills) color *= vec3(.3, .29, .54);
    return color;
}

float noise(vec2 p) {
    return fract(sin(dot(p, vec2(23.416, 74.73))) * 1062.29);
}

vec3 courtyard(vec2 p, float d) {
    vec2 cell = floor(p * 3.0);
    float value = noise(cell);
    float lane = min(abs(p.x) - 2.28, abs(p.y - 4.0) - 1.38);
    if (lane > .46 * value) {
        vec3 grass = mix(vec3(.35,.57,.25), vec3(.64,.76,.27), noise(floor(p * .65)));
        if (value > .965 && world.w < 14.0) return vec3(1,.89,.47);
        return grass * (.95 + .14 * value + .05 * d);
    }
    vec2 stone = p * vec2(1.12, 1.8);
    stone.x += .5 * mod(floor(stone.y), 2.0);
    vec2 seam = abs(fract(stone) - .5);
    vec3 color = mix(vec3(.67,.49,.42), vec3(.93,.77,.55), noise(floor(stone)));
    if (world.w < 17.0 && max(seam.x, seam.y) > .465 + d * .035) color *= .76;
    return color;
}

vec3 particle_color(float d) {
    vec2 uv = local.xz * 2.0;
    float r = length(uv);
    vec3 color = paint.rgb;
    float ridge = sin(uv.x * 9.0 + uv.y * 4.0) * cos(uv.y * 7.0) * .07;
    float coverage = paint.w * (1.0 - smoothstep(.76, 1.0, r + ridge));
    if (surface == RING) coverage = paint.w * (1.0 - smoothstep(.012, .05, abs(r - .87)));
    if (surface == SPARK) coverage = paint.w;
    if (surface == STAR) coverage *= step(abs(uv.x * uv.y), .13);
    if (surface == VORTEX) {
        coverage = step(r, .95 + d * .1);
        color = r < .60 ? vec3(.055,.012,.12) : r < .72 ? vec3(1,.81,1) : paint.rgb;
    }
    if (surface == HOURGLASS) {
        coverage = step(r, 1.0) * (.065 + .87 * pow(r, 22.0));
        if (r > .98) color = vec3(.83,1,1);
    }
    if (coverage <= d + .5) discard;
    if (surface == FLAME) {
        if (r + ridge < .47 + d * .12) color = min(vec3(1), color + vec3(.19, .23, .025));
        else if (r + ridge > .76 + d * .09) color *= vec3(.97, .62, .65);
    }
    return color;
}

vec3 surface_color(vec3 p, bool night, float d) {
    vec3 color = paint.rgb;
    float u = abs(local.x) > .499 ? local.z : local.x;
    vec2 uv = vec2(u, local.y);
    if (kind == FLOOR || kind == SHADOW) {
        color = courtyard(p.xz, d);
        if (kind == SHADOW) {
            if (length(local.xz) > .50 + d * .09) discard;
            color *= vec3(.56, .58, .74);
        }
    }
    if (surface == WINDOW) {
        if (abs(u) < .045 || abs(u) > .35 || abs(uv.y) > .31 || abs(uv.y) < .03) color = vec3(.31,.18,.22);
        else color = night ? vec3(1,.75,.32) : color + vec3(.04,.11,.16);
    }
    if (surface == PLASTER && (abs(u) > .39 || abs(uv.y) > .41 || abs(u - uv.y) < .08)) color = vec3(.43,.22,.17);
    if (surface == BRICKS || surface == RUNES) {
        if (max(abs(uv.x),abs(uv.y)) > .468) color *= .72;
        if (uv.y > .39) color *= 1.12;
    }
    if (surface == TILES && local.y < -.19) color *= .7;
    if (surface == WOOD && (abs(abs(u) - abs(uv.y)) < .065 || max(abs(u), abs(uv.y)) > .41)) color *= .53;
    if (surface == BARREL && abs(abs(local.y) - .31) < .074) color = vec3(.29,.22,.28);
    if (surface == STRAW && abs(abs(u) - .29) < .04) color *= .55;
    if (surface == BANNER) {
        float diamond = abs(u) + abs(uv.y) * 1.26;
        if (abs(diamond - .28) < .051 || diamond < .12 || abs(u) > .43) color = vec3(1,.8,.24);
    }
    if (surface == CANOPY && local.y < -.2) color *= .78;
    return color;
}

void main() {
    float d = threshold(gl_FragCoord.xy);
    bool night = viewer.w > .5;
    vec3 p = world.xyz;
    float z = world.w;
    geometry = vec4(n * .5 + .5, log2(1.0 + z) / 8.0);
    if (surface == SKY) {
        frag = vec4(sky(normalize(p - viewer.xyz), night, d), 1);
        geometry = vec4(1);
        return;
    }
    if (kind == MOTES) {
        frag = vec4(particle_color(d), 1);
        geometry = vec4(1);
        return;
    }
    vec3 color = surface_color(p, night, d);
    vec3 lit = color * cel(n, d);
    if (night) {
        lit = lit * vec3(.26, .36, .59) + vec3(.025, .018, .067);
        if (surface == WINDOW) lit = color * vec3(1,.93,.85);
        for (int i = 0; i < 6; ++i) {
            float falloff = max(0.0, 1.0 - length(p - lamps[i].xyz) / 5.4);
            lit += vec3(.25, .126, .036) * floor(5.0 * falloff * falloff + .5 + d);
        }
    }
    if (surface == GLOW || surface == LANTERN) lit = color;
    if (surface == RUNES) {
        vec2 rune = abs(local.xy);
        if (abs(rune.x + rune.y - .26) < .037 || rune.x < .03 || max(rune.x, rune.y) > .45) lit = vec3(1,.75,.27);
    }
    if (surface == CRYSTAL) lit = color + vec3(.25 * n.y + .15) + vec3(.32) * step(.34, local.y);
    float glow = max(0.0, 1.0 - length(p - fire.xyz) / max(.01, fire.w));
    lit += hue.rgb * floor(glow * 5.0 + .5 + d) * (night ? .24 : .14);
    float fog = floor(clamp((z - 21.0) / 180.0, 0, .82) * 12.0 + .5 + d) / 12.0;
    frag = vec4(mix(lit, night ? vec3(.17, .13, .34) : vec3(.71, .78, .93), fog), 1);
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
    if (output_size.z > .5) {
        vec2 delta = abs(gl_FragCoord.xy - output_size.xy * .5);
        float along = max(delta.x, delta.y);
        float across = min(delta.x, delta.y);
        if (along <= 6.0 && across <= 2.0) c = vec3(.05, .04, .09);
        if (along <= 5.0 && across <= 1.0) c = vec3(1);
    }
    frag = vec4(c, 1);
}
@end
@program outline outline_vs outline_fs
