@include shading.glsl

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
in uint mesh;
out vec3 local;
out vec3 n;
out vec4 paint;
out vec4 world;
flat out uint kind;
flat out uint surface;
vec3 rotate(vec3 v) {
    return v + 2.0 * cross(rotation.xyz, cross(rotation.xyz, v) + rotation.w * v);
}
void main() {
    surface = uint(tint.a*255.0+.5);
    local = point;
    paint = vec4(tint.rgb,1);
    vec3 p;
    if (mesh == 5u) {
        vec3 x = normalize(right.xyz), y = normalize(up.xyz);
        if (surface==13u) {
            p=position+vec3(local.x,0,local.z)*extent.x;
        } else if(surface==12u) {
            vec2 v=vec2(dot(rotation.xyz,x),dot(rotation.xyz,y));
            vec2 across=vec2(-v.y,v.x)/max(.01,length(v));
            vec2 offset=across*extent.x*local.x+v*local.z*rotation.w;
            p=position+x*offset.x+y*offset.y;
        } else p=position+x*local.x*extent.x+y*local.z*extent.y;
        n = vec3(0,1,0);
        paint.w = extent.z;
    } else {
        p = rotate(local * extent) + position;
        n = rotate(normal);
    }
@include_block project
}
@end

@fs scene_fs
@include_block bayer
@include_block cel
layout(binding=1) uniform lighting {
    vec4 viewer;
    vec4 fire;
};
in vec3 local;
in vec3 n;
in vec4 paint;
in vec4 world;
flat in uint kind;
flat in uint surface;
layout(location=0) out vec4 frag;
layout(location=1) out vec4 geometry;

vec3 sky(vec3 ray, bool night, float d) {
    vec3 low = night ? vec3(.44,.22,.48) : vec3(1,.85,.68);
    vec3 high = night ? vec3(.055,.07,.24) : vec3(.19,.57,.87);
    float t = floor(clamp(ray.y*1.65,0,1)*12.0+.5+d)/12.0;
    vec3 color = mix(low,high,t);
    vec2 p = floor(ray.xz*54.0/max(.05,ray.y));
    float wisps = sin(p.x*.09)+cos(p.y*.22)+.5*cos(p.y*.52+p.x*.16);
    if (wisps>1.25 && ray.y>.09) color=mix(color,night?vec3(.26,.23,.48):vec3(1,.97,.88),wisps>1.45?.72:.38);
    float sun = length(ray-normalize(vec3(.02,.84,-1)));
    if (sun<.086) color=night?vec3(.86,1,1):vec3(1,.98,.68);
    else if (sun<.14 && d<-.16) color+=vec3(.16,.12,.07);
    if(night && fract(sin(dot(floor(ray*220.0),vec3(43.1,57.7,31.7)))*1031.2)>.998) color=vec3(.9,.92,1);
    return color;
}

vec3 street(vec2 p) {
    vec2 block = abs(mod(p-vec2(0,6)+22.0,44.0)-22.0);
    vec2 road = vec2(22.0-block.x,block.y);
    float lane = min(road.x,road.y);
    float across = max(road.x,road.y);
    if(lane>5.6) {
        vec2 seam=abs(fract(p*.5)-.5);
        if(lane<5.94) return vec3(.97,.84,.64);
        if(max(seam.x,seam.y)>.48 && world.w<18.0) return vec3(.54,.54,.59);
        return vec3(.79,.72,.67);
    }
    if(across>8.0 && abs(lane-.15)<.067) return vec3(1,.69,.2);
    if(across>8.0 && abs(lane-4.7)<.085) return vec3(.95,.92,.76);
    if(abs(across-6.72)<1.05 && lane<5.0 && fract(lane*.85)<.58) return vec3(.93,.87,.74);
    return vec3(.29,.31,.4);
}

void main() {
    float d = threshold(gl_FragCoord.xy);
    bool night = viewer.w>.5;
    vec3 p = world.xyz;
    float z = world.w;
    geometry=vec4(n*.5+.5,log2(1.0+z)/8.0);
    if (surface==4u) {
        frag=vec4(sky(normalize(p-viewer.xyz),night,d),1);
        geometry=vec4(1);
        return;
    }
    if (kind==5u) {
        vec2 uv=local.xz*2.0;
        float r=length(uv);
        vec3 color=paint.rgb;
        float ridge=sin(uv.x*9.0+uv.y*4.0)*cos(uv.y*7.0)*.07;
        float coverage=paint.w*(1.0-smoothstep(.76,1.0,r+ridge));
        if(surface==13u) coverage=paint.w*(1.0-smoothstep(.025,.10,abs(r-.87)));
        if(surface==12u) coverage=paint.w;
        if(coverage<=d+.5) discard;
        if(surface==11u) {
            if(r+ridge<.47+d*.12) color=min(vec3(1),color+vec3(.19,.23,.025));
            else if(r+ridge>.76+d*.09) color*=vec3(.97,.62,.65);
        } else if(surface==14u) {
            if(night) color*=vec3(.47,.50,.73);
            float heat=max(0.0,1.0-length(p-fire.xyz)/max(.01,fire.w));
            color+=vec3(1,.41,.09)*step(uv.y+d*.28,heat-.1)*heat;
            color*=uv.y>.12+d*.25?1.15:.81;
        } else if(surface==0u && night) color*=vec3(.56,.51,.69);
        frag=vec4(color,1);
        geometry=vec4(1);
        return;
    }

    vec3 color=paint.rgb;
    float u = abs(local.x)>.499 ? local.z : local.x;
    vec2 uv=vec2(u,local.y);
    if (kind==3u || kind==4u) {
        color=street(p.xz);
        if(kind==4u) {
            if(length(local.xz)>.50+d*.09) discard;
            color*=vec3(.56,.58,.74);
        }
    }
    bool window = surface==1u || surface==10u;
    if (window) {
        if (abs(u)<.020 || abs(local.y)>.46) color*=.47;
        else if (night && surface==10u) color=vec3(1,.74,.36);
        else {
            float streak=abs(uv.x+.30*uv.y+.2);
            if(streak<.09 || abs(streak-.15)<.017) color+=vec3(.13,.17,.16);
            if(uv.y>.28) color*=.76;
        }
    }
    if(surface==2u) {
        vec2 brick=uv*vec2(6,4);
        brick.x+=.5*mod(floor(brick.y),2.0);
        if(fract(brick.x)<.06 || fract(brick.y)<.08) color*=.78;
    }
    if(surface==6u && (abs(abs(u)-abs(uv.y))<.065 || max(abs(u),abs(uv.y))>.41)) color*=.63;
    if(surface==7u && abs(abs(local.y)-.24)<.065) color=vec3(1,.86,.56);
    if(surface==8u && abs(local.y)<.25) color=vec3(1,.77,.14);
    if(surface==9u && local.y<-.2) color*=.78;

    vec3 lit=color*cel(n,d);
    if(night) {
        lit=lit*vec3(.26,.36,.59)+vec3(.025,.018,.067);
        if(surface==10u) lit=color*vec3(1,.93,.85);
        if(kind==3u || kind==4u) {
            float pool=length(vec2(abs(abs(p.x)-15.0),mod(p.z+21.0,44.0)-22.0));
            if(pool<4.8+d*1.1) lit+=vec3(.36,.23,.12);
        }
    }
    if(surface==3u) lit=color;
    if(surface>=16u && local.z>.499) {
        const int letters[30] = int[30](1,1,127,1,1, 63,64,64,64,63, 127,2,12,2,127,
                                        127,73,73,73,54, 127,64,64,64,64, 127,73,73,73,65);
        ivec2 cell=ivec2(floor(vec2(local.x,-local.y)*vec2(7,9)+vec2(2.5,3.5)));
        if(cell.x>=0 && cell.x<5 && cell.y>=0 && cell.y<7) {
            int bits=letters[(int(surface)-16)*5+cell.x];
            if((bits & (1<<cell.y))!=0) lit=vec3(1,.94,.72);
        }
    }
    float glow=max(0.0,1.0-length(p-fire.xyz)/max(.01,fire.w));
    lit+=vec3(1,.36,.06)*floor(glow*5.0+.5+d)*(night?.32:.19);
    float fog=floor(clamp((z-21.0)/180.0,0,.82)*12.0+.5+d)/12.0;
    frag=vec4(mix(lit,night?vec3(.17,.13,.34):vec3(.71,.78,.93),fog),1);
}
@end
@program scene scene_vs scene_fs
