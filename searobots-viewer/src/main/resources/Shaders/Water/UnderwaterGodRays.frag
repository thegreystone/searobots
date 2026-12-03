#import "Common/ShaderLib/GLSLCompat.glsllib"
#import "Common/ShaderLib/MultiSample.glsllib"

// Volumetric underwater godrays: wave-refracted sunlight shafts marching through the water column,
// paired with smooth backlit Snell's-window sky/sun transmission overhead.
// Pass 1 renders at half resolution into RGBA16F, storing linear HDR in-scattered light in RGB
// and normalized scene distance in A for depth-aware bilateral upsampling in Pass 2.

uniform DEPTHTEXTURE m_DepthTexture;
uniform sampler2D m_WaveLensMap;
uniform sampler2D m_HeightMap;
#ifdef HAS_TERRAIN_MAP
uniform sampler2D m_TerrainHeightMap;
uniform vec4 m_TerrainBounds; // (originX, minZ, invWidth, invDepth) in jME world coordinates
#endif

uniform mat4 g_ViewProjectionMatrixInverse;
uniform vec3 m_CameraPosition;
uniform float m_Time;
uniform float m_WaterHeight;
uniform float m_MaxAmplitude;
uniform float m_WaveScale;
uniform vec2 m_WindDirection;
uniform vec3 m_LightDir;
uniform vec4 m_LightColor;
uniform vec4 m_WaterColor;
uniform vec4 m_DeepWaterColor;
uniform vec3 m_ColorExtinction;
uniform float m_WaterTransparency;
uniform float m_UnderWaterFogDistance;
uniform float m_Intensity;

#ifdef HAS_HULL_OCCLUDERS
const int MAX_HULLS = 8;
uniform int m_HullCount;
uniform vec4 m_HullCenters[8]; // xyz = world center, w = capsule segment half-length
uniform vec4 m_HullAxes[8];    // xyz = world unit fore-aft axis, w = hull shadow radius
#endif

varying vec2 texCoord;

const int MARCH_STEPS = 40;
const float MAX_MARCH_DISTANCE = 195.0;
const float MAX_SUNLIT_DEPTH = 265.0;
const float DEPTH_ENCODE_RANGE = 500.0;
const float TERRAIN_MIN_ELEV = -200.0;
const float TERRAIN_ELEV_SPAN = 280.0;

float saturate(in float v) {
    return clamp(v, 0.0, 1.0);
}

vec3 getPosition(in float depth, in vec2 uv) {
    vec4 pos = vec4(uv, depth, 1.0) * 2.0 - 1.0;
    pos = g_ViewProjectionMatrixInverse * pos;
    return pos.xyz / pos.w;
}

float interleavedGradientNoise(in vec2 pixel) {
    return fract(52.9829189 * fract(dot(pixel, vec2(0.06711056, 0.00583715))));
}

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
    float surfElev = sampleTerrainElevation(surfXZ);
    float islandVis = 1.0 - smoothstep(m_WaterHeight - 1.5, m_WaterHeight + 3.5, surfElev);

    vec3 midPos = samplePos + towardSun * (0.5 * toSurface);
    float midElev = sampleTerrainElevation(midPos.xz);
    float ridgeVis = 1.0 - smoothstep(midPos.y - 3.0, midPos.y + 4.5, midElev);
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
    float dd = dot(d, towardSun);
    float de = dot(d, axis);

    float w = clamp((de - da * dd) / denom, -halfLen, halfLen);
    vec3 segPt = centerLen.xyz + axis * w;
    vec3 toSeg = segPt - samplePos;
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
    float dist = sqrt(distSq);
    float innerR = radius * 0.48;
    float rawShadow = 1.0 - smoothstep(innerR, outerR, dist);
    float selfClearance = smoothstep(radius * 0.55, radius * 1.35, u);
    float dispersal = exp(-u / 85.0);
    return 1.0 - 0.94 * rawShadow * selfClearance * dispersal;
}
#endif

float evaluateWaveShafts(
    in vec3 pos,
    in float depth,
    in float stepSpan,
    in vec3 sunUnderWater,
    in vec3 rayDir1,
    in vec3 rayDir2,
    in vec2 wind,
    in vec2 crossWind
) {
    vec2 surf0 = pos.xz - (depth / (-sunUnderWater.y)) * sunUnderWater.xz;
    vec2 surf1 = pos.xz - (depth / (-rayDir1.y)) * rayDir1.xz;
    vec2 surf2 = pos.xz - (depth / (-rayDir2.y)) * rayDir2.xz;

    vec2 drift2Dir = normalize(wind * 0.76 + crossWind * 0.65);
    float wavePhase = m_Time;

    // Channel R: slender surface-ripple ribbons (~30 m tile), Nyquist-limited by ray step span.
    vec2 fineUV1 = surf0 * (1.0 / 30.0) + wind * (wavePhase * 0.040);
    vec2 fineUV2 = vec2(surf1.x * 0.86 - surf1.y * 0.50, surf1.x * 0.50 + surf1.y * 0.86) * (1.0 / 36.0)
            + drift2Dir * (wavePhase * 0.032);
    float fine1 = texture2D(m_WaveLensMap, fineUV1).r;
    float fine2 = texture2D(m_WaveLensMap, fineUV2).r;
    float fineShafts = 0.36 * (fine1 + fine2) + 1.20 * fine1 * fine2;

    // Channel G: medium wind-wave curtains (~76 m tile), the hero shafts across submarine hulls.
    vec2 midUV1 = surf1 * (1.0 / 76.0) + wind * (wavePhase * 0.027);
    vec2 midUV2 = vec2(surf2.x * 0.92 + surf2.y * 0.39, -surf2.x * 0.39 + surf2.y * 0.92) * (1.0 / 92.0)
            + drift2Dir * (wavePhase * 0.021);
    float mid1 = texture2D(m_WaveLensMap, midUV1).g;
    float mid2 = texture2D(m_WaveLensMap, midUV2).g;
    float midShafts = 0.34 * (mid1 + mid2) + 1.30 * mid1 * mid2;

    // Channel B + WaterFilter HeightMap: broad swell cathedral beams (~185 m tile) reaching deep.
    vec2 swellUV1 = surf1 * (1.0 / 185.0) + wind * (wavePhase * 0.016);
    vec2 swellUV2 = surf2 * (1.0 / 225.0) - crossWind * (wavePhase * 0.011) + wind * (wavePhase * 0.012);
    float swell1 = texture2D(m_WaveLensMap, swellUV1).b;
    float swell2 = texture2D(m_WaveLensMap, swellUV2).b;
    vec2 macroUV = surf0 * m_WaveScale + wind * (wavePhase * 0.03);
    float macroWave = texture2D(m_HeightMap, macroUV).r;
    float macroGate = smoothstep(0.20, 0.80, macroWave);
    float swellShafts = (0.38 * (swell1 + swell2) + 1.00 * swell1 * swell2) * (0.50 + 0.70 * macroGate);

    float nyquistFine = exp(-stepSpan / 2.8);
    float nyquistMid = exp(-stepSpan / 9.5);
    float fineWeight = exp(-depth / 30.0) * nyquistFine;
    float midWeight = exp(-depth / 98.0) * nyquistMid;
    float swellWeight = exp(-depth / 195.0);

    // Small ripples ride on the backs of larger wind swells: modulate fine striations inside
    // sunlit swell/wind-wave curtains so beams split into delicate fingers near the surface
    // while calm troughs between sheaves remain rich, clean ocean blue.
    float fineModulation = mix(1.0, 0.58 + 0.95 * fineShafts, fineWeight);
    float structuredMid = midShafts * fineModulation;

    float raw = fineShafts * (0.28 * fineWeight)
            + structuredMid * (1.08 * midWeight)
            + swellShafts * (0.68 * swellWeight);
    float normWeight = max(0.28 * fineWeight + 1.08 * midWeight + 0.68 * swellWeight, 0.001);
    float normalized = raw / normWeight;

    float contrasted = max(0.0, normalized - 0.19);
    float focused = pow(contrasted, 1.55) * 2.45;

    // Angular solar-disc dispersal gently softens beam contrast with depth while Beer-Lambert
    // sunExtinctionLen in main() handles physical spectral absorption across the 265 m photic zone.
    float dispersal = (0.76 + 0.34 * fineWeight) * exp(-depth / 210.0)
            * smoothstep(MAX_SUNLIT_DEPTH, MAX_SUNLIT_DEPTH - 45.0, depth);
    return focused * dispersal;
}

void main() {
    float sceneDepth = fetchTextureSample(m_DepthTexture, texCoord, 0).r;
    vec3 scenePos = getPosition(sceneDepth, texCoord);
    vec3 rawDelta = scenePos - m_CameraPosition;
    float rawDist = length(rawDelta);
    vec3 viewDir = rawDelta / max(rawDist, 0.0001);
    float isFar = step(0.99998, sceneDepth);
    float sceneDist = mix(rawDist, 100000.0, isFar);
    float encodedDepth = clamp(min(sceneDist, DEPTH_ENCODE_RANGE) / DEPTH_ENCODE_RANGE, 0.0, 1.0);

    vec3 airLight = normalize(m_LightDir);
    float sunElev = max(0.0, -airLight.y);
    if (sunElev <= 0.002 || m_Intensity <= 0.001 || m_CameraPosition.y > m_WaterHeight + m_MaxAmplitude) {
        gl_FragColor = vec4(0.0, 0.0, 0.0, encodedDepth);
        return;
    }

    vec3 sunUnderWater = normalize(refract(airLight, vec3(0.0, 1.0, 0.0), 1.0 / 1.333));
    vec3 towardSun = -sunUnderWater;
    vec2 wind = length(m_WindDirection) > 0.001 ? normalize(m_WindDirection) : vec2(0.0, -1.0);
    vec2 crossWind = vec2(-wind.y, wind.x);

    float tEnd = min(sceneDist, MAX_MARCH_DISTANCE);

    if (viewDir.y > 0.0002) {
        float level = m_WaterHeight;
        float tFlat = max(0.0, (level - m_CameraPosition.y) / viewDir.y);
        vec2 surfXZ = m_CameraPosition.xz + viewDir.xz * tFlat;
        vec2 waveUV = (surfXZ + viewDir.xz) * m_WaveScale + m_Time * 0.03 * m_WindDirection;
        level += texture2D(m_HeightMap, waveUV).r * m_MaxAmplitude;
        float tSurface = max(0.0, (level - m_CameraPosition.y) / viewDir.y);
        tEnd = min(tEnd, tSurface);
    } else if (viewDir.y < -0.001) {
        float minSunY = m_WaterHeight - MAX_SUNLIT_DEPTH;
        float tBottom = (m_CameraPosition.y - minSunY) / (-viewDir.y);
        if (tBottom <= 0.0) {
            gl_FragColor = vec4(0.0, 0.0, 0.0, encodedDepth);
            return;
        }
        tEnd = min(tEnd, tBottom);
    } else if (m_CameraPosition.y < m_WaterHeight - MAX_SUNLIT_DEPTH) {
        gl_FragColor = vec4(0.0, 0.0, 0.0, encodedDepth);
        return;
    }

    if (tEnd <= 0.15) {
        gl_FragColor = vec4(0.0, 0.0, 0.0, encodedDepth);
        return;
    }

    vec3 rayDir1 = normalize(sunUnderWater
            + vec3(wind.x * 0.044 + crossWind.x * 0.018, 0.0, wind.y * 0.044 + crossWind.y * 0.018));
    vec3 rayDir2 = normalize(sunUnderWater
            + vec3(-wind.x * 0.032 + crossWind.x * 0.042, 0.0, -wind.y * 0.032 + crossWind.y * 0.042));

    vec3 raySunCross = cross(viewDir, towardSun);
    float crossLen = length(raySunCross);

    #ifdef HAS_HULL_OCCLUDERS
    bool anyHullOnRay = false;
    vec3 raySunPlaneNormal = crossLen > 0.0005 ? (raySunCross / crossLen) : vec3(0.0);
    if (m_HullCount > 0) {
        for (int h = 0; h < MAX_HULLS; h++) {
            if (h >= m_HullCount) {
                break;
            }
            vec3 rel = m_HullCenters[h].xyz - m_CameraPosition;
            float halfLen = m_HullCenters[h].w;
            float rad = m_HullAxes[h].w * 2.6;
            if (crossLen > 0.0005) {
                float planeDist = abs(dot(rel, raySunPlaneNormal));
                float maxReach = halfLen * abs(dot(m_HullAxes[h].xyz, raySunPlaneNormal)) + rad;
                if (planeDist <= maxReach) {
                    anyHullOnRay = true;
                }
            } else {
                anyHullOnRay = true;
            }
        }
    }
    #endif

    float cosTheta = dot(viewDir, towardSun);
    const float g = 0.70;
    float denomHG = max(1.0 + g * g - 2.0 * g * cosTheta, 0.035);
    float mieForward = (1.0 - g * g) / (4.0 * 3.14159265 * pow(denomHG, 1.5));
    float phase = 0.36 + 0.60 * min(mieForward, 2.2);

    float fresnelEntry = 1.0 - (0.02 + 0.98 * pow(1.0 - sunElev, 5.0));
    float horizonFade = smoothstep(0.0, 0.14, sunElev);

    // Jerlov Type I clear oceanic spectral penetration: warm red dies in ~17 m, teal-cyan reaches
    // ~95 m, and deep cobalt-sapphire cathedral shafts reach ~170-230 m where submarines hunt.
    vec3 sunExtinctionLen = vec3(
            max(m_ColorExtinction.x * 2.8, 12.0),
            max(m_ColorExtinction.y * 5.2, 52.0),
            max(m_ColorExtinction.z * 6.5, 95.0));
    // Realistic ~50 m volumetric shaft visibility keeps nearby shafts crisp while fading smoothly
    // before MAX_MARCH_DISTANCE, preventing any horizon step where grazing rays meet the surface.
    float clarityScale = clamp(0.65 + 2.2 * m_WaterTransparency, 0.5, 2.2)
            * clamp(376.0 / max(m_UnderWaterFogDistance, 80.0), 0.45, 2.5);
    vec3 viewExtinction = clarityScale * vec3(1.0 / 38.0, 1.0 / 52.0, 1.0 / 64.0);

    float submergenceFade = smoothstep(m_WaterHeight + m_MaxAmplitude, m_WaterHeight - 0.15, m_CameraPosition.y);

    float jitter = interleavedGradientNoise(gl_FragCoord.xy);
    vec3 accumScatter = vec3(0.0);
    float prevT = 0.0;

    for (int i = 0; i < MARCH_STEPS; i++) {
        float u = (float(i) + jitter) / float(MARCH_STEPS);
        float t = tEnd * (0.42 * u + 0.58 * u * u);
        float nextU = (float(i) + 1.0) / float(MARCH_STEPS);
        float nextT = tEnd * (0.42 * nextU + 0.58 * nextU * nextU);
        float dt = nextT - prevT;
        prevT = nextT;

        vec3 samplePos = m_CameraPosition + viewDir * t;
        float depth = m_WaterHeight - samplePos.y;
        if (depth <= 0.0 || depth >= MAX_SUNLIT_DEPTH) {
            continue;
        }

        float stepSpan = dt * crossLen;
        float shaft = evaluateWaveShafts(
                samplePos, depth, stepSpan, sunUnderWater, rayDir1, rayDir2, wind, crossWind);
        if (shaft <= 0.0005) {
            continue;
        }

        #ifdef HAS_TERRAIN_MAP
        shaft *= terrainSunVisibility(samplePos, towardSun, depth);
        if (shaft <= 0.0005) {
            continue;
        }
        #endif

        #ifdef HAS_HULL_OCCLUDERS
        if (anyHullOnRay) {
            for (int h = 0; h < MAX_HULLS; h++) {
                if (h >= m_HullCount) {
                    break;
                }
                shaft *= hullShadowFactor(samplePos, towardSun, m_HullCenters[h], m_HullAxes[h]);
            }
        }
        #endif

        float sunPath = depth / max(towardSun.y, 0.25);
        vec3 sunTrans = exp(-sunPath / sunExtinctionLen);
        vec3 viewTrans = exp(-t * viewExtinction);
        float nearRamp = smoothstep(0.6, 5.0, t);
        float farFade = 1.0 - smoothstep(MAX_MARCH_DISTANCE * 0.62, MAX_MARCH_DISTANCE, t);

        accumScatter += shaft * sunTrans * viewTrans * (nearRamp * farFade * dt);
    }

    vec3 waterScatterTint = mix(vec3(1.0), normalize(m_WaterColor.rgb + vec3(0.06, 0.22, 0.28)) * 1.55, 0.50);
    vec3 sunRadiance = m_LightColor.rgb * waterScatterTint * (fresnelEntry * horizonFade);

    vec3 volumetric = accumScatter * sunRadiance * (phase * 0.046);
    vec3 result = volumetric * (submergenceFade * m_Intensity);
    gl_FragColor = vec4(max(result, vec3(0.0)), encodedDepth);
}
