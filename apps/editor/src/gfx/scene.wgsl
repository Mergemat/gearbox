struct Globals {
    view_proj: mat4x4<f32>,
    inverse_vp: mat4x4<f32>,
    eye: vec4<f32>,
    light: vec4<f32>,
    fog: vec4<f32>,
    sky: vec4<f32>,
    origin: vec4<f32>,
};

struct Inst {
    m: mat4x4<f32>,
    tint: vec4<f32>,
};

@group(0) @binding(0) var<uniform> g: Globals;
@group(0) @binding(1) var<storage, read> store: array<Inst>;
@group(0) @binding(2) var<storage, read> ids: array<u32>;
@group(1) @binding(0) var tex: texture_2d<f32>;
@group(1) @binding(1) var samp: sampler;

struct VIn {
    @location(0) pos: vec3<f32>,
    @location(1) normal: vec4<f32>,
    @location(2) color: vec4<f32>,
    @location(3) uv: vec2<f32>,
};

struct VOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) color: vec4<f32>,
    @location(1) normal: vec4<f32>,
    @location(2) world: vec3<f32>,
    @location(3) uv: vec2<f32>,
    @location(4) local: vec3<f32>,
};

fn to_linear(c: vec3<f32>) -> vec3<f32> {
    return pow(c, vec3<f32>(2.2));
}

@vertex
fn vs_mesh(v: VIn, @builtin(instance_index) ii: u32) -> VOut {
    let inst = store[ids[ii]];
    let m = inst.m;
    let a = m * vec4<f32>(v.pos, 1.0);
    let w = vec4<f32>(a.xyz - g.origin.xyz, 1.0);
    var o: VOut;
    o.clip = g.view_proj * w;
    o.color = vec4<f32>(to_linear(v.color.rgb * inst.tint.rgb), v.color.a * inst.tint.a);
    o.normal = vec4<f32>((m * vec4<f32>(v.normal.xyz, 0.0)).xyz, v.normal.w);
    o.world = w.xyz;
    o.uv = v.uv;
    o.local = v.pos;
    return o;
}

fn shade(i: VOut, base: vec3<f32>) -> vec3<f32> {
    if (i.normal.w < -0.5) {
        return base;
    }
    var n: vec3<f32>;
    if (i.normal.w > 0.5) {
        n = normalize(i.normal.xyz);
    } else {
        n = normalize(cross(dpdx(i.world), dpdy(i.world)));
    }
    let to_eye = g.eye.xyz - i.world;
    if (dot(n, to_eye) < 0.0) {
        n = -n;
    }
    let key = max(dot(n, g.light.xyz), 0.0);
    let sky = 0.5 + 0.5 * n.y;
    return base * (0.22 + 0.16 * sky + 0.72 * key) * g.light.w;
}

fn fog(i: VOut, c: vec3<f32>) -> vec3<f32> {
    let d = length(i.world - g.eye.xyz);
    let f = clamp((d - g.fog.x) / (g.fog.y - g.fog.x), 0.0, g.fog.z);
    return mix(c, g.sky.rgb, f);
}

struct SkyOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) ray: vec3<f32>,
};

@vertex
fn vs_sky(@builtin(vertex_index) id: u32) -> SkyOut {
    let xy = vec2<f32>(f32((id << 1u) & 2u), f32(id & 2u)) * 2.0 - 1.0;
    var o: SkyOut;
    o.clip = vec4<f32>(xy, 0.0, 1.0);
    o.ray = (g.inverse_vp * o.clip).xyz;
    return o;
}

fn daylight(ray: vec3<f32>) -> vec3<f32> {
    let height = sqrt(clamp(ray.y, 0.0, 1.0));
    let sun = max(0.0, dot(ray, g.light.xyz));
    return mix(g.sky.rgb, vec3<f32>(0.055, 0.26, 0.65), height)
        + vec3<f32>(1.0, 0.88, 0.64) * (0.16 * pow(sun, 10.0) + 1.4 * pow(sun, 900.0));
}

@fragment
fn fs_sky(i: SkyOut) -> @location(0) vec4<f32> {
    return vec4<f32>(daylight(normalize(i.ray)), 1.0);
}

@fragment
fn fs_paint(i: VOut) -> @location(0) vec4<f32> {
    // The stock paint maps are tint masks. Shade the clear coat separately
    // from the rubber, trim, glass and the other textured parts.
    let texel = textureSample(tex, samp, i.uv).rgb;
    let view = normalize(-i.world);
    let n = normalize(i.normal.xyz);
    let reflected = reflect(-view, n);
    let fresnel = pow(1.0 - clamp(abs(dot(view, n)), 0.0, 1.0), 4.0);
    let env = mix(vec3<f32>(0.035, 0.045, 0.06), daylight(reflected), smoothstep(-0.06, 0.08, reflected.y));
    let glint = pow(max(dot(reflected, g.light.xyz), 0.0), 90.0);
    let x = abs(i.local.x);
    let stripe = 1.0 - smoothstep(0.023, 0.032, abs(x - 0.265));
    let paint = mix(vec3<f32>(0.012, 0.22, 0.56), vec3<f32>(0.82, 0.94, 1.0), stripe);
    let base = paint * clamp(texel.r * 3.0, 0.35, 1.2) * i.color.rgb;
    let color = shade(i, base) + env * (0.09 + 0.5 * fresnel) + vec3<f32>(glint);
    return vec4<f32>(fog(i, color), 1.0);
}

@fragment
fn fs_mesh(i: VOut) -> @location(0) vec4<f32> {
    let t = textureSample(tex, samp, i.uv);
    let base = i.color.rgb * t.rgb;
    return vec4<f32>(fog(i, shade(i, base)), i.color.a * t.a);
}

@fragment
fn fs_cutout(i: VOut) -> @location(0) vec4<f32> {
    let t = textureSample(tex, samp, i.uv);
    if (t.a < 0.5) {
        discard;
    }
    let base = i.color.rgb * t.rgb;
    return vec4<f32>(fog(i, shade(i, base)), 1.0);
}

fn light_fade(i: VOut) -> f32 {
    let d = length(i.world - g.eye.xyz);
    return (1.0 - clamp((d - g.fog.x) / (g.fog.y - g.fog.x), 0.0, 1.0)) * smoothstep(1.5, 8.0, d);
}

@fragment
fn fs_holo(i: VOut) -> @location(0) vec4<f32> {
    let t = textureSample(tex, samp, i.uv).rgb;
    let rim = smoothstep(0.45, 0.95, max(t.r, max(t.g, t.b)));
    var n: vec3<f32>;
    if (i.normal.w > 0.5) {
        n = normalize(i.normal.xyz);
    } else {
        n = normalize(cross(dpdx(i.world), dpdy(i.world)));
    }
    let v = normalize(g.eye.xyz - i.world);
    let fresnel = pow(1.0 - abs(dot(n, v)), 3.0);
    let y = i.world.y + g.origin.y;
    let scan = 0.78 + 0.22 * sin(y * 7.0 - g.fog.w * 1.6);
    let a = i.color.a * (0.07 + 0.55 * rim + 0.30 * fresnel) * scan * light_fade(i);
    return vec4<f32>(i.color.rgb, a);
}

@fragment
fn fs_glow(i: VOut) -> @location(0) vec4<f32> {
    let t = textureSample(tex, samp, i.uv).rgb;
    return vec4<f32>(i.color.rgb * t, i.color.a * light_fade(i));
}

struct LIn {
    @location(0) pos: vec3<f32>,
    @location(1) color: vec4<f32>,
};

struct LOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) color: vec4<f32>,
};

@vertex
fn vs_line(v: LIn) -> LOut {
    var o: LOut;
    o.clip = g.view_proj * vec4<f32>(v.pos - g.origin.xyz, 1.0);
    o.color = vec4<f32>(to_linear(v.color.rgb), v.color.a);
    return o;
}

@fragment
fn fs_line(i: LOut) -> @location(0) vec4<f32> {
    return i.color;
}
