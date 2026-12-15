@include ../common/shading.glsl

@block lamps
vec2 swing(vec2 at, vec4 pulse) {
    vec2 offset = at-pulse.xy;
    float strength = max(0.0,1.0-length(offset)/14.0)*pulse.w;
    float t = pulse.z;
    float bend = strength*sin(15.0*t)*max(0.0,1.0-t*.78);
    float blink = t < .42 && (t < .078 || (t > .18 && t < .29)) ? strength : 0.0;
    return vec2(bend,blink);
}
@end

@vs scene_vs
@include_block lamps
layout(binding=0) uniform camera {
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
vec3 rotate(vec3 v) {
    return v + 2.0 * cross(rotation.xyz, cross(rotation.xyz, v) + rotation.w * v);
}
void main() {
    surface = uint(tint.a*255.0+.5);
    local = point.xyz;
    vec3 p;
    if (mesh == 35u) {
        vec2 axis = rotation.xy;
        local.xz *= 2.0*(extent.xz + rotation.z);
        p = position + vec3(local.x*axis + local.z*vec2(-axis.y,axis.x),0.0).xzy;
        n = vec3(0,1,0);
        paint = vec4(extent.xz,rotation.zw);
    } else if (mesh == 36u) {
        vec2 axis = rotation.xy;
        vec2 xy = local.xz*extent.xz;
        p = position+vec3(xy.x*axis+xy.y*vec2(-axis.y,axis.x),0.0).xzy;
        n = vec3(0,1,0);
        paint = vec4(tint.rgb,rotation.z);
        local.y = rotation.w;
    } else if(mesh == 37u) {
        p = position + normalize(right.xyz)*local.x*extent.x + normalize(up.xyz)*local.z*extent.y;
        n = vec3(0,1,0);
        paint = vec4(tint.rgb,rotation.x);
        local.y = rotation.y;
    } else {
        if (mesh == 34u) local.xy = sign(local.xy)*.5;
        if (mesh == 11u) local.y = .5;
        p = rotate(local * extent) + position;
        if (surface==1u || surface==2u) {
            vec2 motion = swing(position.xz,jolt);
            p.x += motion.x*(10.0-p.y)*.94;
            p.y += motion.x*local.x*extent.x*.58;
            if(surface==1u && motion.y>.12)surface=5u;
        }
        n = rotate(normal.xyz * sign(extent));
        paint = vec4(tint.rgb, point.w * 128.0);
    }
@include_block project
}
@end

@fs scene_fs
@include_block cel
@include_block bayer
@include_block lamps
layout(binding=1) uniform lighting {
    vec4 rig;
    vec4 pulse;
    vec4 options;
};
layout(binding=0) uniform texture2D colormap;
layout(binding=0) uniform sampler nearest_map;
in vec3 local;
in vec3 n;
in vec4 paint;
in vec4 world;
flat in uint kind;
flat in uint surface;
layout(location=0) out vec4 frag;
layout(location=1) out vec4 geometry;
void main() {
    float d = threshold(gl_FragCoord.xy);
    float z = world.w;
    vec3 p = world.xyz;
    vec3 texel = texelFetch(sampler2D(colormap,nearest_map),ivec2(int(paint.w+0.5),0),0).rgb;
    vec3 color = paint.w < 0.5 ? paint.rgb : texel;
    vec3 shade = cel(n,d);
    float density=d+.5;
    if(kind==36u) {
        vec2 uv=local.xz*2.0;
        color=paint.rgb;
        float edge=1.0;
        if(paint.w<.5) {
            edge=(1.0-smoothstep(.67,1.0,abs(uv.y)))*.84;
            if(abs(uv.y)<.09)edge*=.52;
        } else {
            float r=length(uv)+.10*sin(uv.x*11.0+local.y*6.0)*cos(uv.y*9.0);
            edge=1.0-smoothstep(.77,1.0,r);
            if(paint.w>2.5)edge*=.67;
            else if(paint.w>1.5 && length(uv-vec2(.12,-.08))<.39)color=vec3(1,.59,.03);
            else if(r<.73 && r>.58 && uv.y<-.2)color=mix(color,vec3(1),.46);
        }
        if(density>=edge)discard;
    }
    if(kind==37u) {
        float age=local.y;
        vec2 uv=local.xz*2.0;
        float r=length(uv);
        float coverage=1.0-age*age;
        if(paint.w<.5) {
            coverage=.54*(1.0-age)*(1.0-smoothstep(.44,1.0,r));
        } else if(paint.w<1.5) {
            coverage*=step(r,.96);
        } else coverage*=step(abs(uv.x)+abs(uv.y),1.14);
        if(density>=coverage)discard;
        color=paint.rgb*(paint.w<.5?1.0:r<.58?1.08:.88);
        shade=vec3(1);
    }
    if (kind == 11u || kind == 35u) {
        vec2 grid = p.xz * 0.62;
        float tile = mod(floor(grid.x)+floor(grid.y),2.0);
        color = mix(vec3(0.94,0.89,0.79),vec3(0.74,0.84,0.81),tile);
        if (p.x < -8.0 && p.z > 24.0) color *= vec3(0.77,1.0,0.81);
        if (p.x > 8.0 && p.z > 25.0) color *= vec3(0.97,0.82,0.87);
        if (p.z < -34.0 || p.x > 34.0 && p.z < 6.0) color *= vec3(0.74,0.92,1.0);
        vec2 lane = abs(p.xz+vec2(0.0,4.5))-vec2(30.5,26.0);
        float loop = length(max(lane+3.5,vec2(0.0)))+min(max(lane.x,lane.y)+3.5,0.0)-3.5;
        if(abs(loop)<3.28) color *= vec3(0.91,0.96,1.0);
        if(abs(abs(loop)-3.2)<.086) color=vec3(0.15,0.56,0.59);
        if (min(fract(grid.x),fract(grid.y)) < 0.018) color *= 0.88;
        if (kind == 35u) {
            vec2 q = abs(local.xz) - paint.xy + paint.z;
            float distance = length(max(q,vec2(0)))+min(max(q.x,q.y),0.0);
            float coverage = .82*paint.w*(1.0-smoothstep(0.0,2.0*paint.z,distance));
            if (coverage <= d+.5) discard;
            color *= vec3(.80,.83,.90);
        }
    }
    if (surface==6u && abs(fract(local.x*3.0+.5)-.5)<.126) color=vec3(1,.79,.21);
    if (kind==9u && paint.w<.5 && local.y>-.399) {
        float u=min(abs(local.x),abs(local.z));
        vec2 wire=abs(fract(vec2(u*7.0,local.y*4.0)+.5)-.5);
        if(u<.47 && local.y<.399 && wire.x>.12 && wire.y>.105) discard;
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
    if(kind==24u || kind==25u) {
        float r = length(vec2(min(abs(local.x),abs(local.z)),local.y+.06));
        if(r<.25) color = r<.17 ? vec3(1.0,.79,.25) : vec3(1.0,.97,.82);
        if(abs(local.y)>.37) color *= .68;
    }
    if(kind==30u && mod(floor((local.z+.5)*12.0),2.0)==0.0) color=vec3(1.0,.93,.72);
    if(kind==31u) {
        if(local.y>.24 || local.y<-.32) color=mix(color,vec3(.69,.91,1.0),.71);
        if(abs(local.y+.04+.1*sin((local.x+local.z)*8.0))<.06) color=vec3(.92,1.0,1.0);
    }
    if(kind==32u && cos(atan(local.x,local.z)*9.0)>.33) color*=vec3(.37,.57,.42);
    if(kind==33u && (abs(local.y)<.09 || abs(local.x)<.07)) color=vec3(1.0,.95,.76);
    if (kind == 1u && paint.w < 0.5 && abs(abs(local.x)-0.24)<0.045) color=vec3(1.0,0.93,0.72);
    if (kind == 34u || kind == 0u && (p.y>4.0 || abs(p.z)<17.0 && abs(n.z)>0.99)) shade=vec3(1);
    vec3 lit=color*shade;
    bool night=options.x>.5;
    bool ground=kind==11u||kind==35u||kind==36u;
    if(ground){
        vec2 cell=vec2(5.5,8);
        vec2 lamp=round(p.xz/cell)*cell;
        vec2 motion=swing(lamp,pulse);
        vec2 delta=(p.xz-lamp-vec2(motion.x*1.5,0.0))/vec2(2.85,4.65);
        float pool=(1.0-smoothstep(.27,1.0,length(delta)))*(1.0-motion.y);
        if(abs(lamp.y)>40.0)pool=0.0;
        if(night) lit*=.72+.48*step(density,pool);
        else lit*=.96+.105*step(density,pool);
    }
    if(night) {
        vec2 delta=p.xz-rig.xy;
        float ahead=dot(delta,rig.zw)-2.45;
        float side=abs(dot(delta,vec2(-rig.w,rig.z)));
        float width=1.0+.275*max(0.0,ahead);
        float reach=1.0-smoothstep(8.0,25.0,ahead);
        float beam=(1.0-smoothstep(.48,1.0,abs(side-.98)/width))*reach;
        beam*=step(-.15,ahead)*(1.0-smoothstep(1.0,3.8,p.y));
        vec3 blue=lit*vec3(.22,.30,.54)+vec3(.028,.026,.102);
        if(kind==1u || kind==2u)blue=lit*vec3(.8,.62,.79)+vec3(.026,.028,.08);
        if(kind==37u)blue=lit*vec3(.78,.77,.91);
        if(ground) {
            float back=clamp((-p.z-39.0)*.19,0.0,1.0)*step(p.x,24.0);
            float wall=clamp((p.x-40.0)*.21,0.0,1.0)*step(p.z,5.5)*step(-31.0,p.z);
            if(max(back,wall)>density)blue+=vec3(.02,.15,.22);
        }
        lit=beam>density ? lit*vec3(1.22,1.02,.62)+vec3(.08,.05,.01) : blue;
        if(kind==1u && local.z>.47 && abs(local.x)>.37 && abs(local.y+.035)<.095)lit=vec3(1,.11,.08);
        if(surface==1u)lit=vec3(.42,.73,1);
        if(surface==3u)lit=color*vec3(.83,1.16,1.28)+vec3(.02,.13,.2);
        if(surface==4u)lit=color*1.24+vec3(.05,.22,.08);
        if(kind==1u && local.z<-.44 && abs(abs(local.x)-.34)<.097 && abs(local.y)<.099)lit=vec3(1,.95,.68);
    }
    if(surface==5u)lit=night?vec3(.09,.14,.24):vec3(.48,.61,.73);
    float fog = clamp((z-13.0)/89.0,0,0.66);
    fog = floor(fog*10.0+0.5+d)*0.1;
    frag = vec4(mix(lit,night?vec3(.055,.074,.19):vec3(.68,.79,.96),fog),1);
    geometry = kind == 37u ? vec4(1) : vec4(n*0.5+0.5,log2(1.0+z)/8.0);
}
@end
@program scene scene_vs scene_fs
