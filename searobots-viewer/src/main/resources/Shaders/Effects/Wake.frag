#import "Common/ShaderLib/GLSLCompat.glsllib"

uniform sampler2D m_Texture;
#ifdef HAS_WAVE_LENS
uniform sampler2D m_WaveLensMap;
#endif
#ifdef HAS_TERRAIN_MAP
uniform sampler2D m_TerrainHeightMap;
uniform vec4 m_TerrainBounds;
#endif
#ifdef HAS_OCEAN_CASCADES
uniform sampler2D m_WaveCascade0;
uniform sampler2D m_WaveCascade1;
uniform vec3 m_CascadePatchSizes;
#endif

uniform vec3 g_CameraPosition;
uniform float m_WaterHeight;
uniform float m_WaterDensity;
uniform float m_FogDensity;
uniform float m_SurfaceEnabled;
uniform float m_SurfaceDensity;
uniform float m_SunShaftBoost;
uniform float m_Time;
uniform float m_MaxAmplitude;
uniform vec2 m_WindDirection;
uniform vec3 m_LightDir;
uniform vec4 m_LightColor;

#ifdef HAS_HULL_OCCLUDERS
const int MAX_HULLS = 8;
uniform int m_HullCount;
uniform vec4 m_HullCenters[8];
uniform vec4 m_HullAxes[8];
#endif

varying vec4 particleColor;
varying vec2 texCoord;
varying vec3 worldPosition;

const float TERRAIN_MIN_ELEV = -200.0;
const float TERRAIN_ELEV_SPAN = 280.0;

#ifdef HAS_TERRAIN_MAP
float sampleTerrainElevation(in vec2 worldXZ) {
    vec2 uv = (worldXZ - m_TerrainBounds.xy) * m_TerrainBounds.zw;
    if (uv.x <= 0.001 || uv.x >= 0.999 || uv.y <= 0.001 || uv.y >= 0.999) {
        return TERRAIN_MIN_ELEV;
    }
    return TERRAIN_MIN_ELEV + texture2D(m_TerrainHeightMap, uv).r * TERRAIN_ELEV_SPAN;
}

float terrainSunVisibility(in vec3 samplePos, in vec3 towardSun, in float depthBelowSurface) {
    float toSurface = depthBelowSurface / max(towardSun.y, 0.25);
    vec2 surfXZ = samplePos.xz + towardSun.xz * toSurface;
    float islandVis = 1.0 - smoothstep(m_WaterHeight - 0.8, m_WaterHeight + 2.2, sampleTerrainElevation(surfXZ));
    vec3 midPos = samplePos + towardSun * (0.5 * toSurface);
    float ridgeVis = 1.0 - smoothstep(midPos.y + 0.25, midPos.y + 2.6, sampleTerrainElevation(midPos.xz));
    return islandVis * ridgeVis;
}
#endif

#ifdef HAS_HULL_OCCLUDERS
float hullShadowFactor(in vec3 samplePos, in vec3 towardSun, in vec4 centerLen, in vec4 axisRad) {
    vec3 d = samplePos - centerLen.xyz;
    float halfLen = centerLen.w;
    float radius = axisRad.w;
    vec3 axis = axisRad.xyz;
    float uCenter = -dot(d, towardSun);
    if (uCenter < -halfLen - radius || uCenter > 140.0) {
        return 1.0;
    }
    float da = dot(towardSun, axis);
    float denom = max(1.0 - da * da, 0.0001);
    float w = clamp((dot(d, axis) - da * dot(d, towardSun)) / denom, -halfLen, halfLen);
    vec3 toSeg = (centerLen.xyz + axis * w) - samplePos;
    float u = dot(toSeg, towardSun);
    if (u <= 0.0) {
        return 1.0;
    }
    vec3 closest = toSeg - towardSun * u;
    float distSq = dot(closest, closest);
    float outerR = radius * (1.15 + 0.010 * u);
    if (distSq >= outerR * outerR) {
        return 1.0;
    }
    float rawShadow = 1.0 - smoothstep(radius * 0.48, outerR, sqrt(distSq));
    return 1.0 - 0.90 * rawShadow * smoothstep(radius * 0.65, radius * 1.65, u) * exp(-u / 85.0);
}
#endif

void main() {
    vec4 particle = texture2D(m_Texture, texCoord) * particleColor;
    if (particle.a <= 0.001) {
        discard;
    }

    vec3 ray = worldPosition - g_CameraPosition;
    float rayLength = length(ray);
    float cameraDepth = m_WaterHeight - g_CameraPosition.y;
    float particleDepth = m_WaterHeight - worldPosition.y;

    // Fraction of this particular camera-to-particle segment below the water plane.
    // Both submerged: the whole path; opposite sides: only the submerged part.
    float waterFraction = clamp(max(cameraDepth, particleDepth)
            / max(abs(cameraDepth - particleDepth), 0.0001), 0.0, 1.0);
    float waterPath = rayLength * waterFraction;
    float fog = rayLength * m_FogDensity;

    // Attenuate the additive contribution, leaving the already fogged background intact.
    // Water removes red first, so distant white bubbles gently take on the water's blue tint.
    vec3 transmission = exp(-waterPath * m_WaterDensity * vec3(1.35, 1.0, 0.8));
    transmission *= exp(-fog * fog);

    // A crossing of the surface loses light at grazing angles. Rays entirely underwater
    // never get the sky's or waves' opacity, which was the original disappearing-wake bug.
    if (m_SurfaceEnabled > 0.5 && cameraDepth * particleDepth < 0.0) {
        float incidence = abs(ray.y) / max(rayLength, 0.0001);
        float reflection = 0.02 + 0.98 * pow(1.0 - incidence, 5.0);
        // Match the stronger absorption of a wake seen through the water surface.
        transmission *= (1.0 - reflection) * exp(-waterPath * m_SurfaceDensity);
    }

    // Sunbeam-lit forward Mie scattering on submerged cavitation bubbles:
    // Bubbles crossing a focused caustic shaft or backlit toward the sun flare silver-turquoise,
    // while bubbles inside island or hull shadow lanes settle to cool submerged ambient.
    vec3 sunModulation = vec3(1.0);
    #ifdef HAS_WAVE_LENS
    if (m_SunShaftBoost > 0.01 && particleDepth > 0.0) {
        vec3 airLight = normalize(m_LightDir);
        float sunElev = max(0.0, -airLight.y);
        if (sunElev > 0.003) {
            vec3 sunUnderWater = normalize(refract(airLight, vec3(0.0, 1.0, 0.0), 1.0 / 1.333));
            vec3 towardSun = -sunUnderWater;
            vec2 wind = length(m_WindDirection) > 0.001 ? normalize(m_WindDirection) : vec2(0.0, -1.0);
            vec2 crossWind = vec2(-wind.y, wind.x);

            float occlusion = 1.0;
            #ifdef HAS_TERRAIN_MAP
            occlusion *= terrainSunVisibility(worldPosition, towardSun, particleDepth);
            #endif
            #ifdef HAS_HULL_OCCLUDERS
            if (m_HullCount > 0 && occlusion > 0.01) {
                for (int h = 0; h < MAX_HULLS; h++) {
                    if (h >= m_HullCount) {
                        break;
                    }
                    occlusion *= hullShadowFactor(worldPosition, towardSun, m_HullCenters[h], m_HullAxes[h]);
                }
            }
            #endif

            vec2 surf0 = worldPosition.xz - (particleDepth / (-sunUnderWater.y)) * sunUnderWater.xz;
            vec2 tiltShift = vec2(0.0);
            float liveFocusBoost = 1.0;
            #ifdef HAS_OCEAN_CASCADES
                float ampScale = clamp(m_MaxAmplitude / 0.45, 0.25, 2.5);
                vec4 c0 = texture2D(m_WaveCascade0, surf0 / m_CascadePatchSizes.x);
                vec4 c1 = texture2D(m_WaveCascade1, surf0 / m_CascadePatchSizes.y);
                vec2 waveSlope = (c0.xy * 1.15 + c1.xy * 0.78) * ampScale;
                float crestLens = (c0.w * 0.42 + c1.w * 0.70) * ampScale;
                float pivotLever = 36.0 * (1.0 - exp(-particleDepth / 36.0));
                tiltShift = -waveSlope * (pivotLever * 0.85);
                liveFocusBoost = clamp(1.0 + 0.56 * crestLens, 0.50, 1.92);
            #endif

            vec2 s0 = surf0 + tiltShift;
            vec2 drift2Dir = normalize(wind * 0.72 + crossWind * 0.69);
            float fine = texture2D(m_WaveLensMap, s0 * (1.0 / 28.0) + wind * (m_Time * 0.068)).r;
            float mid = texture2D(m_WaveLensMap, s0 * (1.0 / 70.0) + wind * (m_Time * 0.045)).g;
            float mid2 = texture2D(m_WaveLensMap, s0 * (1.0 / 86.0) + drift2Dir * (m_Time * 0.036)).g;
            float shaftRaw = mix(0.32 * (mid + mid2) + 1.45 * mid * mid2, fine * 1.35, exp(-particleDepth / 22.0));
            float shaftFocus = pow(clamp((shaftRaw - 0.22) / 0.78, 0.0, 1.5), 1.55) * liveFocusBoost * occlusion;

            vec3 viewDir = ray / max(rayLength, 0.0001);
            float mieForward = 0.68 + 1.35 * pow(clamp(0.5 + 0.5 * dot(viewDir, towardSun), 0.0, 1.0), 4.0);
            float sunPath = particleDepth / max(towardSun.y, 0.22);
            vec3 sunTint = exp(-sunPath / vec3(20.0, 92.0, 175.0)) * m_LightColor.rgb * sunElev;

            vec3 ambientSubmerged = vec3(0.56, 0.68, 0.78) * (0.55 + 0.45 * exp(-particleDepth / 140.0));
            vec3 sunlitFlare = vec3(0.86, 1.00, 1.06) * sunTint * (shaftFocus * mieForward * 1.95);
            sunModulation = mix(vec3(1.0), ambientSubmerged + sunlitFlare, m_SunShaftBoost);
        }
    }
    #endif

    gl_FragColor = vec4(particle.rgb * sunModulation * transmission, particle.a);
}
