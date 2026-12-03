#import "Common/ShaderLib/GLSLCompat.glsllib"
#import "Common/ShaderLib/MultiSample.glsllib"

// Pass 2: Depth-aware bilateral upsample of the half-resolution volumetric godrays buffer,
// composited in linear HDR space before tone mapping and FXAA.

uniform COLORTEXTURE m_Texture;
uniform DEPTHTEXTURE m_DepthTexture;
uniform sampler2D m_GodRaysMap;
uniform mat4 g_ViewProjectionMatrixInverse;
uniform vec2 g_Resolution;
uniform vec2 m_HalfTexelSize;
uniform vec3 m_CameraPosition;

varying vec2 texCoord;

const float DEPTH_ENCODE_RANGE = 500.0;

vec3 getPosition(in float depth, in vec2 uv) {
    vec4 pos = vec4(uv, depth, 1.0) * 2.0 - 1.0;
    pos = g_ViewProjectionMatrixInverse * pos;
    return pos.xyz / pos.w;
}

// Sub-LSB triangular dither prevents 8-bit quantization banding in deep-water dark blue gradients
// if any downstream pass runs in RGBA8 before sRGB conversion.
vec3 screenDither(in vec2 pixel) {
    float n1 = fract(52.9829189 * fract(dot(pixel, vec2(0.06711056, 0.00583715))));
    float n2 = fract(52.9829189 * fract(dot(pixel + vec2(17.0, 31.0), vec2(0.06711056, 0.00583715))));
    return vec3((n1 + n2 - 1.0) * (0.5 / 255.0));
}

void main() {
    vec4 sceneColor = getColor(m_Texture, texCoord);
    // Use sample 0 rather than averaging MSAA depth samples across silhouette edges, which would
    // invent phantom intermediate depths matching neither hull nor background.
    float rawDepth = fetchTextureSample(m_DepthTexture, texCoord, 0).r;
    float isFar = step(0.99998, rawDepth);
    float dist = length(getPosition(rawDepth, texCoord) - m_CameraPosition);
    float centerDepth = clamp(mix(min(dist, DEPTH_ENCODE_RANGE), DEPTH_ENCODE_RANGE, isFar) / DEPTH_ENCODE_RANGE,
            0.0, 1.0);

    // 3x3 bilateral tent upsample: smooths the half-res raymarch IGN jitter while respecting
    // depth discontinuities at submarine hulls, sails, control surfaces, torpedoes, and cliffs.
    float depthSigma = max(0.003, 0.065 * centerDepth);
    vec3 sumRays = vec3(0.0);
    float sumWeight = 0.0;

    for (int dy = -1; dy <= 1; dy++) {
        float wy = (dy == 0) ? 2.0 : 1.0;
        for (int dx = -1; dx <= 1; dx++) {
            float wx = (dx == 0) ? 2.0 : 1.0;
            vec2 offset = vec2(float(dx), float(dy)) * m_HalfTexelSize;
            vec4 tap = texture2D(m_GodRaysMap, clamp(texCoord + offset, vec2(0.0005), vec2(0.9995)));
            float wSpatial = wx * wy;
            float wDepth = exp(-abs(tap.a - centerDepth) / depthSigma);
            float w = wSpatial * (0.015 + 0.985 * wDepth);
            sumRays += tap.rgb * w;
            sumWeight += w;
        }
    }

    vec3 godRays = sumRays / max(sumWeight, 0.0001);
    vec3 combined = max(vec3(0.0), sceneColor.rgb + godRays + screenDither(texCoord * g_Resolution));
    gl_FragColor = vec4(combined, sceneColor.a);
}
