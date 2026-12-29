/// Metal source, compiled when the renderer starts.
let roadShaderSource = """
#include <metal_stdlib>
using namespace metal;

struct Vertex { float4 position; float4 normal; float4 info; }; // position.w = mode, normal.w = alpha, info = lateral, along, ahead, turn
struct Uniforms { float4x4 matrix; float4 sun; float4 screen; float4 params; float4 tone; float4 lead; float4 scene; float4 tip; };
// screen = scale.xy, viewport.xy; params = time, range, hasMask; scene = has picture, old colour matrix;
// tip = where the line ends, length of its rounded end, where it begins, length of its rounded start (metres along it)
struct Varying { float4 clip [[position]]; float3 normal; float4 info; float alpha; float depth; int mode [[flat]]; };

vertex Varying roadVertex(uint id [[vertex_id]], const device Vertex *v [[buffer(0)]], constant Uniforms &u [[buffer(1)]]) {
    Varying o;
    o.clip = u.matrix * float4(v[id].position.xyz, 1);
    o.normal = v[id].normal.xyz; o.alpha = v[id].normal.w; o.info = v[id].info;
    o.depth = o.clip.w; o.mode = int(v[id].position.w + 0.5);
    return o;
}

struct PictureVarying { float4 clip [[position]]; float2 uv; };

vertex PictureVarying pictureVertex(uint id [[vertex_id]], constant float4 &shape [[buffer(0)]]) {
    float2 p = float2((id << 1) & 2, id & 2);
    PictureVarying o;
    o.clip = float4(p * float2(2, -2) + float2(-1, 1), 1, 1);
    o.uv = (p - 0.5) * shape.xy + 0.5;
    return o;
}

static float3 picture(texture2d<float> luma, texture2d<float> chroma, float2 uv, float old) {
    constexpr sampler s(filter::linear, address::clamp_to_edge);
    float y = 1.164 * (luma.sample(s, uv).r - 0.0627);
    float2 c = chroma.sample(s, uv).rg - 0.502;
    float3 rgb = old > 0.5 ? float3(y + 1.596 * c.y, y - 0.392 * c.x - 0.813 * c.y, y + 2.017 * c.x)
                           : float3(y + 1.793 * c.y, y - 0.213 * c.x - 0.533 * c.y, y + 2.112 * c.x);
    return saturate(rgb);
}

fragment float4 pictureFragment(PictureVarying in [[stage_in]], constant float4 &shape [[buffer(0)]],
                                texture2d<float> luma [[texture(0)]], texture2d<float> chroma [[texture(1)]]) {
    return float4(picture(luma, chroma, in.uv, shape.z), 1);
}

// The line's blue at brightness y: as blue as that brightness allows, paler only where it has to be.
static float3 lit(float y) {
    float3 c = float3(0.16, 0.56, 1.0) / 0.49 * y;
    float m = max(c.r, max(c.g, c.b));
    return m > 1 ? y + (c - y) * (1 - y) / (m - y) : c;
}

static float2 along(float2 p, float2 a, float2 b) { // how far from a piece of line, and how far along it
    float2 d = b - a; float t = clamp(dot(p - a, d) / dot(d, d), 0.0, 1.0);
    return float2(length(p - a - d * t), t);
}

// The arrow that goes up, round and back down: how much of it is here, and how far along it, 0 to 1.
static float2 bentArrow(float2 p, float px) {
    float2 up = along(p, float2(-0.78, -1.0), float2(-0.78, 0.22)), down = along(p, float2(0.78, 0.22), float2(0.78, -0.35));
    float2 q = p - float2(0.0, 0.22);
    float bow = q.y > 0 ? abs(length(q) - 0.78) : 9.0, d = min(min(up.x, down.x), bow) - 0.25;
    // The head points down, toward the driver's way back.
    float2 h = p - float2(0.78, -1.05);
    float head = max(-h.y * 0.72 + abs(h.x) * 0.70 - 0.0, h.y - 0.86);
    d = min(d, head);
    float t = bow < min(up.x, down.x) ? 0.36 + 0.36 * (1 - atan2(q.y, q.x) / 3.1416) : up.x < down.x ? 0.36 * up.y : 0.72 + 0.28 * clamp((0.22 - p.y) / 1.27, 0.0, 1.0);
    return float2(1 - smoothstep(-px, px, d), t);
}

static float chevron(float2 p, float middle, float px) {
    float d = abs(p.x - middle + 0.62 * abs(p.y) - 0.31) - 0.29;
    return (1 - smoothstep(-px, px, d)) * (1 - smoothstep(1.0 - px, 1.0 + px, abs(p.y)));
}

fragment float4 roadFragment(Varying in [[stage_in]], constant Uniforms &u [[buffer(1)]], texture2d<float> cars [[texture(0)]],
                            texture2d<float> luma [[texture(1)]], texture2d<float> chroma [[texture(2)]], texture2d<float> light [[texture(3)]]) {
    constexpr sampler smooth(filter::linear, address::clamp_to_edge);
    float2 soft = 1.3 / float2(448, 448);
    float2 uv = (in.clip.xy / u.screen.zw - 0.5) * u.screen.xy + 0.5, view = uv;
    float visible = 1;
    bool sign = in.mode == 2 || in.mode == 4;
    if (u.params.z > 0.5) {
        // Blue marks anything standing in front of the road. Everything drawn lies on the road, so it goes behind.
        constexpr sampler exact(filter::nearest, address::clamp_to_edge);
        // A vehicle hides only what lies beyond its wheels. One that seems to stand on the hood is really road that
        // was taken for a car, and hides nothing.
        // The outline is a little old; since then the car has turned, and everything has slid across the picture.
        float2 hoodAt = uv;
        uv.x += u.tone.z;
        float foot = cars.sample(exact, uv).g * 200;
        float car = foot > 4.2 && (sign ? in.info.z > foot + 0.3 : in.normal.y > foot * 0.5) ? 1.0 : 0.0;
        float2 s = cars.sample(smooth, uv).rb * 2;
        s += cars.sample(smooth, uv + soft * float2(1, 1)).rb + cars.sample(smooth, uv + soft * float2(-1, 1)).rb
           + cars.sample(smooth, uv + soft * float2(1, -1)).rb + cars.sample(smooth, uv - soft).rb;
        // What stands beyond the junction is behind the arrows. A vehicle hides them only where one is known to be in between.
        float known = 1 - mix(in.normal.x, in.normal.y, smoothstep(-1.3, 1.3, in.info.x));
        // An outline that stands clearly nearer hides the posts by itself; the arrows are carried over the roofs.
        if (in.info.y < -1.02 && foot > 4.2 && foot < in.info.z * 0.72) { known = 1; }
        s.x *= sign ? known : 1.0;
        s.y *= sign ? 0.0 : 1.0;
        float hide = max(smoothstep(0.25, 0.75, max(s.x * car, s.y) / 6), smoothstep(0.35, 0.65, cars.sample(smooth, hoodAt).a));
        // Right in front of the car a single look is not believed: there the tracked vehicles alone end the line.
        if (in.mode == 0 || in.mode == 5) { hide *= smoothstep(8.0, 10.0, in.info.z); }
        visible = 1 - hide;
    }
    // Behind the car ahead: its outline comes from the driving model and is always up to date.
    if ((in.mode == 0 || in.mode == 3 || in.mode == 5) && u.params.w > 0.5) {
        float2 at = in.clip.xy / u.screen.zw, size = u.lead.zw - u.lead.xy, rim = max(size * 0.05, 1.5 / u.screen.zw);
        float2 in1 = smoothstep(u.lead.xy - rim, u.lead.xy + rim, at) * (1 - smoothstep(u.lead.zw - rim, u.lead.zw + rim, at));
        visible *= 1 - in1.x * in1.y * smoothstep(0.2, 1.0, in.normal.y - u.params.w);
    }
    if (visible <= 0.003) { discard_fragment(); }

    float time = u.params.x, range = u.params.y;
    float3 color = 0; float a = 0;
    float hw = max(in.normal.x, 0.01), x = in.info.x / hw, e = abs(x), ahead = in.info.z;
    float px = max(fwidth(x), 0.004), py = max(fwidth(in.info.y), 0.004);
    float inside = 1 - smoothstep(1.0 - px, 1.0 + px, e), outside = max(0.0, abs(in.info.x) - hw);
    float hold = u.tone.x;
    if (in.mode == 2) { // chevrons over the junction
        float side = in.info.w < 0 ? -1.0 : 1.0;
        bool bent = abs(in.info.w) > 1.5;
        float2 p = float2(in.info.x * side, in.info.y);
        float soft = max(length(float2(fwidth(in.info.x), fwidth(in.info.y))) * 0.8, 0.01);
        // Two slim posts carry them; far away they are kept from getting too thin to see.
        float wide = max(0.05, fwidth(in.info.x) * 0.8), edge = fwidth(in.info.x) * 0.8;
        float post = 1 - smoothstep(wide - edge, wide + edge, abs(abs(in.info.x) - (bent ? 0.78 : 1.25)));
        post *= smoothstep(in.normal.z - 0.06, in.normal.z + 0.02, in.info.y) * (1 - smoothstep(-0.1, 0.0, in.info.y));
        a = post * 0.95; color = float3(0.62, 0.72, 0.86) * a;
        if (bent) {
            float2 back = bentArrow(p - float2(-0.13, -0.07), soft), face = bentArrow(p, soft);
            float beat = pow(0.5 + 0.5 * cos((time * 0.8 - face.y * 0.75) * 6.2832), 2.0) * (1 - hold);
            color = mix(color, float3(0.05, 0.12, 0.42) * 0.95, back.x); a = max(a, back.x * 0.95);
            color = mix(color, mix(float3(0.93, 0.97, 1.0), float3(0.30, 0.66, 1.0), beat), face.x); a = max(a, face.x);
        }
        for (int i = 0; i < (bent ? 0 : 3); i++) {
            float middle = (float(i) - 1.0) * 1.25;
            // A wave of colour runs toward the turn, and rests while waiting at a light.
            float beat = pow(0.5 + 0.5 * cos((time * 0.8 - float(i) * 0.22) * 6.2832), 2.0) * (1 - hold);
            float back = chevron(p - float2(-0.13, -0.07), middle, soft), face = chevron(p, middle, soft);
            color = mix(color, float3(0.05, 0.12, 0.42) * 0.95, back); a = max(a, back * 0.95);
            color = mix(color, mix(float3(0.93, 0.97, 1.0), float3(0.30, 0.66, 1.0), beat), face); a = max(a, face);
        }
        float k = in.alpha * mix(1.0, 0.6, hold) * visible;
        return float4(color * k, a * k);
    }
    if (in.mode == 4) { // the shade where they stand
        float r = length(in.info.xy);
        a = 0.42 * (1 - smoothstep(0.15, 1.0, r)) * in.alpha * visible;
        return float4(float3(0.01, 0.02, 0.05) * a, a);
    }
    if (in.mode == 3) { // where to wait
        float2 q = float2(abs(in.info.x), abs(in.info.y)), w = max(float2(fwidth(in.info.x), fwidth(in.info.y)), 0.004);
        float body = (1 - smoothstep(1.0 - w.x, 1.0 + w.x, q.x)) * (1 - smoothstep(1.0 - w.y, 1.0 + w.y, q.y));
        body *= 1 - 0.35 * smoothstep(0.75, 1.0, q.x);
        float3 tint = mix(float3(1.0, 0.72, 0.22), float3(0.96, 0.27, 0.25), u.tone.y);
        a = body * 0.88 * in.alpha * visible * smoothstep(3.0, 5.0, ahead);
        return float4(tint * a, a);
    }
    if (in.mode == 5) { // the band as wide as the car: a thin film of blue light, so the road shows through
        float lat = abs(in.info.x), mpx = max(fwidth(in.info.x), 1e-4);
        // Its sides run straight along the road; only the corners at the far end are rounded. It goes by fading.
        float from = saturate((ahead - u.tip.z) / 1.6), to = saturate((u.tip.x - ahead) / max(u.tip.y * 1.3, 3.0));
        float corner = saturate((u.tip.x - ahead) / max(u.tip.y * 0.35, 0.9));
        float ends = 0.72 + 0.28 * sqrt(1 - (1 - corner) * (1 - corner));
        float H = hw * ends, side = 1 - smoothstep(-max(0.10 / mpx, 1.5), 0.5, (lat - H) / mpx);
        float sure = in.alpha * in.alpha * (3 - 2 * in.alpha);
        float along = smoothstep(0.0, 1.0, from) * smoothstep(0.0, 1.0, to) * sure * smoothstep(1.5, 2.6, u.tip.x - u.tip.z);
        float here = 0.22, around = 0.22;
        if (u.scene.x > 0.5) {
            here = dot(picture(luma, chroma, view, u.scene.y), float3(0.299, 0.587, 0.114));
            around = max(0.0, 1.164 * (light.sample(smooth, view).r - 0.0627));
        }
        float later = in.info.w * hold;
        // A little stronger toward its sides, so that its width reads at a glance.
        float rim = smoothstep(H - 0.34, H - 0.04, lat);
        a = side * along * (0.34 + 0.22 * rim) * mix(1.0, 0.4, later);
        color = lit(clamp(min(0.26 + 0.55 * around, 0.56) + 0.8 * (here - around) + 0.10 * rim, 0.05, 0.75)) * a;
        return float4(color, a) * visible;
    }
    if (in.mode == 0) { // the line: blue light lying on the road
        float lat = in.info.x, mpx = max(fwidth(lat), 1e-4);
        // It begins on the road beyond the hood and ends before whatever hides it, both times rounded and dissolving, so
        // nothing ever cuts it straight across. The start keeps its full width, rounded only as much as a painted line
        // would be, and comes in softly: narrowing toward the car it would look like something hovering. The far end
        // narrows to a point, the way everything on a road does.
        float from = saturate((ahead - u.tip.z) / u.tip.w), to = saturate((u.tip.x - ahead) / u.tip.y);
        float ends = sqrt(1 - (1 - from) * (1 - from)) * sqrt(1 - (1 - to) * (1 - to));
        float H = hw * ends, across = abs(lat) / max(H, 1e-4);
        // Soft sides, a third of the half width and never sharper than the picture itself.
        float body = 1 - smoothstep(-max(0.34 * H / mpx, 1.5), 0.5, (abs(lat) - H) / mpx);
        float sure = in.alpha * in.alpha * (3 - 2 * in.alpha);
        float along = smoothstep(0.0, 1.4, ahead - u.tip.z) * smoothstep(0.0, 1.0, (u.tip.x - ahead) / u.tip.y) * sure
                    * (1 - smoothstep(range * 0.55, range, ahead)) * smoothstep(0.2, 0.6, hw / mpx);
        // With hardly any road between the hood and the car ahead there is no room for a line: none, instead of a blot.
        along *= smoothstep(1.5, 2.1, u.tip.x - u.tip.z);
        // The picture under the line, and how bright the road is around it.
        float here = 0.22, around = 0.22;
        if (u.scene.x > 0.5) {
            here = dot(picture(luma, chroma, view, u.scene.y), float3(0.299, 0.587, 0.114));
            float2 t = 0.5 / float2(32, 24);
            around = light.sample(smooth, view + t).r + light.sample(smooth, view - t).r
                   + light.sample(smooth, view + float2(t.x, -t.y)).r + light.sample(smooth, view + float2(-t.x, t.y)).r;
            around = max(0.0, 1.164 * (around * 0.25 - 0.0627));
        }
        // Beyond a red or yellow light the way on is only hinted at.
        float later = in.info.w * hold;
        // As bright as suits the light it lies in: clearly brighter than a dark road, bluer rather than brighter on a pale one.
        // What the road shows at this spot (paint, cracks, shade, grain) stays in it, and its middle is brighter.
        float middle = 0.10 * exp(-across * across * 4.0) + 0.11 * exp(-across * across * 16.0);
        float y = clamp(min(0.30 + 0.55 * around, 0.60) + 0.9 * (here - around) + middle * (1 - later), 0.05, 0.78);
        a = body * 0.90 * along * mix(1.0, 0.45, later);
        color = lit(y) * a;
        // A little of the light spills onto the asphalt beside it, most where it is dark.
        float spill = exp(-max(0.0, abs(lat) - H * 0.7) / 0.14) * (1 - body) * along * ends * (1 - later);
        color += float3(0.12, 0.45, 1.0) * spill * (0.03 + 0.22 * (1 - around) * (1 - around)) * clamp(here / max(around, 0.03), 0.5, 2.0);
        return float4(color, a) * visible;
    } else { // the lane to move into, with arrows painted flat on the road
        float side = in.info.w < 0 ? -1.0 : 1.0, cue = abs(in.info.w);
        float across = in.info.x * side; // metres toward the outside of the move
        // Arrows painted flat on the road, stretched along it the way real lane markings are. Each drifts across the
        // lane, appearing from nothing at one side and gone before it starts over, one row after the other.
        float line = in.info.y / 13.0, row = fract(line) * 13.0 - 6.5, wide = px * hw;
        float beat = fract(time * 0.55 - floor(line) * 0.3);
        float u = across - (beat - 0.5) * 1.5; // 0 at the middle of the arrow, positive toward its tip
        float inHead = smoothstep(-0.02, 0.06 + wide, u + 0.05) * smoothstep(-0.02, 0.10 + py, (1.0 - u) * 2.76 - abs(row));
        float inShaft = smoothstep(-0.02, 0.06 + wide, u + 0.95) * (1 - smoothstep(0.0, 0.04 + wide, u)) * smoothstep(-0.02, 0.08 + py, 0.95 - abs(row));
        float mark = max(inHead, inShaft);
        mark *= smoothstep(0.0, 0.30, beat) * (1 - smoothstep(0.62, 0.97, beat));
        // Each arrow comes and goes as a whole, by where its middle is, and never half faded.
        float middle = ahead - row;
        mark *= inside * (1 - smoothstep(1.6, 4.0, py)) * smoothstep(11.0, 15.0, middle) * (1 - smoothstep(38.0, 50.0, middle));
        float edge = smoothstep(0.80, 0.98, e) * inside;
        float base = inside * (0.20 + 0.03 * cos(time * 3.4)) + edge * 0.22;
        float halo = exp(-outside * 9.0) * (1 - inside);
        float fade = smoothstep(5.0, 11.0, ahead) * (1 - smoothstep(34.0, 56.0, ahead));
        color = float3(0.05, 0.80, 0.38) * (base + halo * 0.18) * fade; a = max(base, halo * 0.10) * fade;
        color = mix(color, float3(0.62, 1.0, 0.76), mark); a = max(a, mark * 0.95);
        color *= cue; a *= cue;
    }
    float k = visible * in.alpha;
    return float4(color * k, a * k);
}
"""
