@block bayer
float threshold(vec2 pos) {
    ivec2 p = ivec2(pos) & 3;
    int a = p.x ^ p.y;
    return float((a&1)*8 + (p.y&1)*4 + (a&2) + ((p.y&2)>>1)) / 16.0 - 0.47;
}
@end

@block cel
vec3 cel(vec3 n, float d) {
    float light = dot(n,normalize(vec3(-0.5,0.85,0.38))) + d*0.23;
    return light > 0.66 ? vec3(1.1,1.05,1.0) : light > 0.05 ? vec3(0.94,0.94,1) : vec3(0.63,0.65,0.82);
}
@end

@block project
    vec3 v = p - eye.xyz;
    float z = dot(v, forward.xyz);
    gl_Position = vec4(dot(v, right.xyz), dot(v, up.xyz), 0.06, z);
    world = vec4(p,z);
    kind = mesh;
@end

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
layout(binding=2) uniform display {
    vec4 output_size;
};
layout(binding=0) uniform texture2D source;
layout(binding=1) uniform texture2D normals;
layout(binding=2) uniform texture2D hud;
layout(binding=0) uniform sampler pixels;
in vec2 uv;
out vec4 frag;
float edge(vec4 a,vec4 b) {
    if (b.w==1.0) return 0.0;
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
    if(a.w==1.0) ink=0.0;
    c = mix(c,vec3(0.08,0.065,0.17),ink*0.8*(1.0-smoothstep(0.38,0.66,a.w)*0.8));
    c = floor(c*23.0 + 0.5 + 0.48*threshold(uv*size))/23.0;
    ivec2 at = ivec2(uv*size)-ivec2(8);
    if(at.y>=328) at.y-=312;
    else if(at.y>=16) at.y=32;
    if(at.x>=0 && at.x<512 && at.y>=0 && at.y<32) {
        vec4 overlay = texelFetch(sampler2D(hud,pixels),at,0);
        c = mix(c,overlay.rgb,overlay.a);
    }
    if (output_size.z > .5) {
        vec2 delta = abs(gl_FragCoord.xy - output_size.xy * .5);
        float along = max(delta.x,delta.y);
        float across = min(delta.x,delta.y);
        if (along <= 6.0 && across <= 2.0) c = vec3(.05,.04,.09);
        if (along <= 5.0 && across <= 1.0) c = vec3(1);
    }
    frag = vec4(c,1);
}
@end
@program post post_vs post_fs
