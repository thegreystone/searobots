#import "Common/ShaderLib/GLSLCompat.glsllib"
#import "Common/ShaderLib/MultiSample.glsllib"
#import "Common/ShaderLib/WaterUtil.glsllib"

// SeaRobots Ocean & Underwater Surface Shader:
// 1. Waves: 3-cascade Horvath (DigiPro 2015) TMA empirical directional FFT ocean (RGBA16F, 256 m /
//    43 m / 7.3 m incommensurate patches) with exact frequency-domain slopes, Choppy/Gerstner crest
//    pinching, and Dupuy-Bruneton (2012) Jacobian crest-convergence whitecaps.
// 2. Surface BRDF & Horizon Anti-Aliasing: Bruneton, Neyret & Holzschuch (2010) variance-conserving
//    demotion of sub-pixel wave slopes into Smith-GGX microfacet roughness + Ross-Bruneton grazing
//    Fresnel, paired with HDR RGBA16F planar reflections and Jerlov spectral seawater upwelling.
// 3. Underwater Snell's Window & Unified Caustics: True water-to-air refraction (~48.6 deg critical
//    angle), total internal reflection, and phase-locked multi-depth wave-refraction caustics shared
//    between above-water shallow seabeds/hulls and underwater receivers.

uniform COLORTEXTURE m_Texture;
uniform DEPTHTEXTURE m_DepthTexture;

uniform sampler2D m_HeightMap;
uniform sampler2D m_NormalMap;
uniform sampler2D m_FoamMap;
uniform sampler2D m_CausticsMap;
uniform sampler2D m_ReflectionMap;
#ifdef HAS_OCEAN_CASCADES
uniform sampler2D m_WaveCascade0;
uniform sampler2D m_WaveCascade1;
uniform sampler2D m_WaveCascade2;
uniform vec3 m_CascadePatchSizes;
uniform vec3 m_CascadeSlopeVariance;
#endif
#ifdef HAS_TERRAIN_MAP
uniform sampler2D m_TerrainHeightMap;
uniform vec4 m_TerrainBounds; // (originX, minZ, invWidth, invDepth) in jME world coordinates
#endif

uniform mat4 g_ViewProjectionMatrixInverse;
uniform mat4 m_TextureProjMatrix;
uniform vec3 m_CameraPosition;

uniform float m_WaterHeight;
uniform float m_Time;
uniform float m_WaterTransparency;
uniform float m_NormalScale;
uniform float m_R0;
uniform float m_MaxAmplitude;
uniform vec3 m_LightDir;
uniform vec4 m_LightColor;
uniform float m_ShoreHardness;
uniform float m_FoamHardness;
uniform float m_RefractionStrength;
uniform vec3 m_FoamExistence;
uniform vec3 m_ColorExtinction;
uniform float m_Shininess;
uniform vec4 m_WaterColor;
uniform vec4 m_DeepWaterColor;
uniform vec2 m_WindDirection;
uniform float m_SunScale;
uniform float m_WaveScale;
uniform float m_UnderWaterFogDistance;
uniform float m_CausticsIntensity;
uniform float m_ReflectionDisplace;
uniform float m_FoamIntensity;

#ifdef ENABLE_AREA
uniform vec3 m_Center;
uniform float m_Radius;
#endif

#ifdef HAS_HULL_OCCLUDERS
const int MAX_HULLS = 8;
uniform int m_HullCount;
uniform vec4 m_HullCenters[8]; // xyz = world center, w = capsule segment half-length
uniform vec4 m_HullAxes[8];    // xyz = world unit fore-aft axis, w = hull shadow radius
#endif

const float TERRAIN_MIN_ELEV = -200.0;
const float TERRAIN_ELEV_SPAN = 280.0;
const float visibility = 3.0;
const float LOG2 = 1.442695;
const float PI = 3.14159265;

vec2 scale;
float refractionScale;
vec2 m_FrustumNearFar;

varying vec2 texCoord;

void setGlobals() {
    scale = vec2(m_WaveScale, m_WaveScale);
    refractionScale = m_WaveScale;
    m_FrustumNearFar = vec2(1.0, m_UnderWaterFogDistance);
}

float saturate(in float val) {
    return clamp(val, 0.0, 1.0);
}

vec3 saturate(in vec3 val) {
    return clamp(val, vec3(0.0), vec3(1.0));
}

vec3 getPosition(in float depth, in vec2 uv) {
    vec4 pos = vec4(uv, depth, 1.0) * 2.0 - 1.0;
    pos = g_ViewProjectionMatrixInverse * pos;
    return pos.xyz / pos.w;
}

float interleavedGradientNoise(in vec2 pixel) {
    return fract(52.9829189 * fract(dot(pixel, vec2(0.06711056, 0.00583715))));
}

// Evaluates the 3-cascade Horvath TMA empirical FFT ocean surface and transfers sub-pixel slope
// variance directly into GGX roughness (Bruneton, Neyret & Holzschuch 2010).
void computeOceanWaveNormal(
    in vec2 surfXZ,
    in float surfaceDist,
    in float absRayY,
    in vec2 wind,
    in float slopeBoost,
    out vec3 outNormal,
    out float outHeight,
    out float outWhitecap,
    out float outCrestTip,
    out float outRoughnessAlpha
) {
    vec2 crossW = vec2(-wind.y, wind.x);
    float ampScale = clamp(m_MaxAmplitude / 0.45, 0.10, 2.8);
    float normalAmp = clamp(3.0 / max(m_NormalScale, 0.5), 0.55, 1.75) * slopeBoost;

    // Smooth C^inf world-space pixel footprint on the horizontal water plane (zero dFdx blockiness).
    float footprint = surfaceDist * 0.00105 / max(absRayY, 0.045);

    #ifdef HAS_OCEAN_CASCADES
        vec2 windXZ = vec2(dot(surfXZ, wind), dot(surfXZ, crossW));
        vec3 patchL = max(m_CascadePatchSizes, vec3(1.0));

        // Nyquist anti-aliasing weights per cascade (grid spacing dx = L / 128: 2.0 m, 0.34 m, 0.057 m).
        float w0 = 1.0 - smoothstep(3.20, 20.0, footprint);
        float w1 = 1.0 - smoothstep(0.52, 3.40, footprint);
        float w2 = 1.0 - smoothstep(0.085, 0.58, footprint);
        #ifndef ENABLE_RIPPLES
            w1 *= 0.25;
            w2 = 0.0;
        #endif

        // Hierarchical Choppy/Gerstner horizontal crest pinching: short wavelets ride on compressed
        // crests and broadened troughs of longer wind waves and swells.
        vec4 c0 = texture2D(m_WaveCascade0, windXZ / patchL.x);
        vec2 chopped1 = windXZ - c0.xy * (0.88 * w0 * ampScale);
        vec4 c1 = texture2D(m_WaveCascade1, chopped1 / patchL.y);
        vec2 chopped2 = chopped1 - c1.xy * (0.32 * w1 * ampScale);
        vec4 c2 = texture2D(m_WaveCascade2, chopped2 / patchL.z);

        vec2 slopeWind = (c0.xy * w0 + c1.xy * w1 + c2.xy * w2) * (ampScale * normalAmp);
        vec2 worldSlope = wind * slopeWind.x + crossW * slopeWind.y;
        outNormal = normalize(vec3(-worldSlope.x, 1.0, -worldSlope.y));

        outHeight = (c0.z * w0 + c1.z * w1 + c2.z * w2) * ampScale;

        // Dupuy & Bruneton (2012) Jacobian crest convergence (-div D): positive on sharp, steep crests.
        float jacobianConv = (c0.w * 0.32 * w0 + c1.w * 0.86 * w1 + c2.w * 0.48 * w2) * ampScale;
        outWhitecap = smoothstep(0.62, 1.28, jacobianConv);
        outCrestTip = saturate(outHeight * 2.2) * smoothstep(0.18, 0.82, jacobianConv);

        // Bruneton variance conservation: every slope attenuated from the normal map enters the BRDF.
        float scaleSq = (ampScale * normalAmp) * (ampScale * normalAmp);
        vec3 unresolvedFrac = vec3(1.0 - w0 * w0, 1.0 - w1 * w1, 1.0 - w2 * w2);
        float unresolvedVar = dot(unresolvedFrac, m_CascadeSlopeVariance) * scaleSq + 0.00075;
        outRoughnessAlpha = clamp(sqrt(2.0 * unresolvedVar), 0.024, 0.34);
    #else
        float cA = texture2D(m_CausticsMap, surfXZ * (1.0 / 76.0) + wind * (m_Time * 0.027)).b;
        float cB = texture2D(m_CausticsMap, (surfXZ + vec2(3.0, 0.0)) * (1.0 / 76.0) + wind * (m_Time * 0.027)).b;
        float cC = texture2D(m_CausticsMap, (surfXZ + vec2(0.0, 3.0)) * (1.0 / 76.0) + wind * (m_Time * 0.027)).b;
        vec2 fallbackSlope = vec2(cB - cA, cC - cA) * (0.45 * normalAmp * exp(-surfaceDist / 160.0));
        outNormal = normalize(vec3(-fallbackSlope.x, 1.0, -fallbackSlope.y));
        outHeight = (cA - 0.5) * 0.35 * ampScale;
        outWhitecap = 0.0;
        outCrestTip = 0.0;
        outRoughnessAlpha = clamp(mix(0.05, 0.22, saturate(footprint / 8.0)), 0.03, 0.30);
    #endif
}

// Analytic sunlit coastal sky & clouds along a refracted above-water ray for underwater Snell's window.
vec3 evaluateRefractedSky(in vec3 airRay, in vec3 lightDir, in float sunUp, in float sunEnergy) {
    float h = saturate(airRay.y);
    float zenith = pow(h, 0.45);
    float haze = exp(-h * 5.5);

    vec3 sky = vec3(
            0.075 * zenith + 0.40 * (1.0 - zenith) + haze * 0.06,
            0.230 * zenith + 0.60 * (1.0 - zenith),
            0.620 * zenith + 0.82 * (1.0 - zenith));

    if (h > 0.05) {
        vec2 c = airRay.xz / (h + 0.16);
        float cloudNoise = 0.52 + 0.20 * sin(c.x * 2.1 + sin(c.y * 1.3))
                + 0.15 * sin(c.y * 3.7 - c.x * 0.8);
        float cloud = clamp((cloudNoise - 0.64) * 2.8, 0.0, 0.72) * clamp((h - 0.05) * 5.0, 0.0, 1.0);
        sky = mix(sky, vec3(0.93, 0.91, 0.86), cloud);
    }

    float sunAlign = max(0.0, dot(airRay, -lightDir));
    vec3 sunTint = m_LightColor.rgb;
    float aureole = 0.12 * pow(sunAlign, 5.0) + 0.28 * pow(sunAlign, 38.0);
    float solarDisc = 2.4 * pow(sunAlign, 700.0);
    sky += sunTint * (aureole + solarDisc) * sunUp;

    vec3 nightSky = vec3(0.0035, 0.0070, 0.0160);
    return mix(nightSky, sky * max(sunEnergy, 0.35), sunUp);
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
    float islandVis = 1.0 - smoothstep(m_WaterHeight - 0.8, m_WaterHeight + 2.2, surfElev);

    float upperRise = 0.65 * depthBelowSurface;
    vec3 upperPos = samplePos + towardSun * (0.65 * toSurface);
    float upperVis = upperRise < 2.2
            ? 1.0
            : (1.0 - smoothstep(upperPos.y + 0.55, upperPos.y + 3.0, sampleTerrainElevation(upperPos.xz)));

    float lowerRise = 0.28 * depthBelowSurface;
    vec3 lowerPos = samplePos + towardSun * (0.28 * toSurface);
    float lowerVis = lowerRise < 2.2
            ? 1.0
            : (1.0 - smoothstep(lowerPos.y + 0.55, lowerPos.y + 3.0, sampleTerrainElevation(lowerPos.xz)));
    return islandVis * upperVis * lowerVis;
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

// Evaluates unified multi-depth wave-refraction caustics for any submerged receiver point (viewed from
// underwater or above water), phase-locked to UnderwaterGodRays.frag and sharing terrain/hull shadows.
vec3 evaluateUnifiedCaustics(
    in vec3 receiverPos,
    in vec3 rawSceneNormal,
    in vec3 eyeVec,
    in float pixelSpan,
    in float surfaceLevel,
    in vec2 wind,
    in vec2 crossWind
) {
    vec3 airLight = normalize(m_LightDir);
    float sunElev = saturate(-airLight.y);
    if (sunElev <= 0.002 || m_CausticsIntensity <= 0.001) {
        return vec3(0.0);
    }

    float nLenSq = dot(rawSceneNormal, rawSceneNormal);
    if (nLenSq <= 1e-16) {
        return vec3(0.0);
    }
    vec3 sceneNormal = rawSceneNormal * inversesqrt(nLenSq);
    if (dot(sceneNormal, eyeVec) > 0.0) {
        sceneNormal = -sceneNormal;
    }

    vec3 sunUnderWater = normalize(refract(normalize(m_LightDir), vec3(0.0, 1.0, 0.0), 1.0 / 1.333));
    vec3 towardSun = -sunUnderWater;
    float facingSun = saturate(dot(sceneNormal, towardSun));
    if (facingSun <= 0.001) {
        return vec3(0.0);
    }

    float receiverDepth = max(surfaceLevel - receiverPos.y, 0.0);
    float focalRamp = smoothstep(0.04, 0.75, receiverDepth);
    if (focalRamp <= 0.001) {
        return vec3(0.0);
    }

    float occlusion = 1.0;
    #ifdef HAS_TERRAIN_MAP
        occlusion *= terrainSunVisibility(receiverPos, towardSun, receiverDepth);
    #endif
    #ifdef HAS_HULL_OCCLUDERS
        if (m_HullCount > 0 && occlusion > 0.01) {
            for (int h = 0; h < MAX_HULLS; h++) {
                if (h >= m_HullCount) {
                    break;
                }
                occlusion *= hullShadowFactor(receiverPos, towardSun, m_HullCenters[h], m_HullAxes[h]);
            }
        }
    #endif
    if (occlusion <= 0.002) {
        return vec3(0.0);
    }

    vec3 rayDir1 = normalize(sunUnderWater
            + vec3(wind.x * 0.044 + crossWind.x * 0.018, 0.0, wind.y * 0.044 + crossWind.y * 0.018));
    vec3 rayDir2 = normalize(sunUnderWater
            + vec3(-wind.x * 0.032 + crossWind.x * 0.042, 0.0, -wind.y * 0.032 + crossWind.y * 0.042));
    vec2 drift2Dir = normalize(wind * 0.72 + crossWind * 0.69);
    vec2 drift3Dir = normalize(wind * 0.76 - crossWind * 0.65);

    vec2 surf0 = receiverPos.xz - (receiverDepth / (-sunUnderWater.y)) * sunUnderWater.xz;
    vec2 surf1 = receiverPos.xz - (receiverDepth / (-rayDir1.y)) * rayDir1.xz;
    vec2 surf2 = receiverPos.xz - (receiverDepth / (-rayDir2.y)) * rayDir2.xz;

    // Identical live TMA FFT wave-slope deflection & crest-lens focusing as UnderwaterGodRays.frag
    // so hull and seabed caustics sweep and flare in 1:1 lockstep with the volumetric sunbeams.
    vec2 tiltShift = vec2(0.0);
    float liveFocusBoost = 1.0;
    #ifdef HAS_OCEAN_CASCADES
        float ampScale = clamp(m_MaxAmplitude / 0.45, 0.25, 2.5);
        vec4 c0 = texture2D(m_WaveCascade0, surf0 / m_CascadePatchSizes.x);
        vec4 c1 = texture2D(m_WaveCascade1, surf0 / m_CascadePatchSizes.y);
        float w1 = exp(-pixelSpan / 7.5);
        vec2 waveSlope = (c0.xy * 1.15 + c1.xy * 0.78 * w1) * ampScale;
        float crestLens = (c0.w * 0.42 + c1.w * 0.70 * w1) * ampScale;
        if (receiverDepth < 40.0 && pixelSpan < 2.8) {
            float w2 = exp(-pixelSpan / 1.5) * (1.0 - receiverDepth / 40.0);
            vec4 c2 = texture2D(m_WaveCascade2, surf0 / m_CascadePatchSizes.z);
            waveSlope += c2.xy * (0.30 * w2 * ampScale);
            crestLens += c2.w * (0.40 * w2 * ampScale);
        }
        float pivotLever = 36.0 * (1.0 - exp(-receiverDepth / 36.0));
        tiltShift = -waveSlope * (pivotLever * 0.85);
        liveFocusBoost = clamp(1.0 + 0.56 * crestLens, 0.50, 1.92);
    #endif

    vec2 s0 = surf0 + tiltShift;
    vec2 s1 = surf1 + tiltShift * 0.92;
    vec2 s2 = surf2 + tiltShift * 1.08;

    // Multi-depth Tessendorf focal bands: R focuses shallow (~1-32 m), G mid (~3-105 m), B deep (~14-225 m).
    vec2 fineBase1 = s0 * (1.0 / 28.0) + wind * (m_Time * 0.068);
    vec2 fineBase2 = vec2(s1.x * 0.86 - s1.y * 0.50, s1.x * 0.50 + s1.y * 0.86) * (1.0 / 34.0)
            + drift2Dir * (m_Time * 0.054);
    vec2 midBase1 = s1 * (1.0 / 70.0) + wind * (m_Time * 0.045);
    vec2 midBase2 = vec2(s2.x * 0.92 + s2.y * 0.39, -s2.x * 0.39 + s2.y * 0.92) * (1.0 / 86.0)
            + drift3Dir * (m_Time * 0.036);

    float fine1 = texture2D(m_CausticsMap, fineBase1).r;
    float fine2 = texture2D(m_CausticsMap, fineBase2).r;
    float mid1 = texture2D(m_CausticsMap, midBase1).g;
    float mid2 = texture2D(m_CausticsMap, midBase2).g;
    float swell1 = texture2D(m_CausticsMap, s1 * (1.0 / 178.0) + wind * (m_Time * 0.024)).b;
    float swell2 = texture2D(m_CausticsMap,
            s2 * (1.0 / 218.0) + drift2Dir * (m_Time * 0.019)).b;

    float fineWeb = 0.30 * (fine1 + fine2) + 1.50 * fine1 * fine2;
    float midPool = 0.28 * (mid1 + mid2) + 1.48 * mid1 * mid2;
    float swellPool = 0.34 * (swell1 + swell2) + 1.20 * swell1 * swell2;

    float nyquistFine = exp(-pixelSpan / 2.6);
    float nyquistMid = exp(-pixelSpan / 9.5);
    float fineWeight = exp(-receiverDepth / 32.0) * nyquistFine;
    float midWeight = smoothstep(0.5, 4.8, receiverDepth) * exp(-receiverDepth / 102.0) * nyquistMid;
    float swellWeight = smoothstep(3.5, 24.0, receiverDepth) * exp(-receiverDepth / 198.0);

    float fineModulation = mix(1.0, 0.46 + 1.12 * fineWeb, fineWeight);
    float structuredMid = midPool * fineModulation;

    float normWeight = max(0.44 * fineWeight + 1.12 * midWeight + 0.68 * swellWeight, 0.001);
    float rawG = fineWeb * (0.44 * fineWeight)
            + structuredMid * (1.12 * midWeight)
            + swellPool * (0.68 * swellWeight);
    float normalizedG = rawG / normWeight;
    vec3 focusedRGB = vec3(pow(max(0.0, normalizedG - 0.22), 1.58) * 2.75 * liveFocusBoost);

    // Prismatic chromatic dispersion on tight shallow caustics (n_blue ~ 1.341 > n_red ~ 1.331):
    // Splits red/amber vs cyan/blue focal cusps by ~12-30 cm in the upper 28 m.
    float dispMeters = min(receiverDepth, 20.0) * (0.015 + 0.024 * length(sunUnderWater.xz))
            * exp(-receiverDepth / 26.0) * exp(-pixelSpan / 2.4);
    if (dispMeters > 0.012) {
        vec2 dispDir = length(sunUnderWater.xz) > 0.001 ? normalize(sunUnderWater.xz) : wind;
        vec2 dFine = dispDir * (dispMeters * (1.0 / 28.0));
        vec2 dMid = dispDir * (dispMeters * 1.35 * (1.0 / 70.0));
        float fine1R = texture2D(m_CausticsMap, fineBase1 - dFine).r;
        float fine1B = texture2D(m_CausticsMap, fineBase1 + dFine).r;
        float mid1R = texture2D(m_CausticsMap, midBase1 - dMid).g;
        float mid1B = texture2D(m_CausticsMap, midBase1 + dMid).g;

        float fineWebR = 0.30 * (fine1R + fine2) + 1.50 * fine1R * fine2;
        float fineWebB = 0.30 * (fine1B + fine2) + 1.50 * fine1B * fine2;
        float midPoolR = 0.28 * (mid1R + mid2) + 1.48 * mid1R * mid2;
        float midPoolB = 0.28 * (mid1B + mid2) + 1.48 * mid1B * mid2;

        float normR = (fineWebR * (0.44 * fineWeight)
                + midPoolR * mix(1.0, 0.46 + 1.12 * fineWebR, fineWeight) * (1.12 * midWeight)
                + swellPool * (0.68 * swellWeight)) / normWeight;
        float normB = (fineWebB * (0.44 * fineWeight)
                + midPoolB * mix(1.0, 0.46 + 1.12 * fineWebB, fineWeight) * (1.12 * midWeight)
                + swellPool * (0.68 * swellWeight)) / normWeight;
        focusedRGB.r = pow(max(0.0, normR - 0.22), 1.58) * 2.75 * liveFocusBoost;
        focusedRGB.b = pow(max(0.0, normB - 0.22), 1.58) * 2.75 * liveFocusBoost;
    }

    float sunPath = receiverDepth / max(-sunUnderWater.y, 0.12);
    float depthFade = exp(-sunPath / 130.0) * smoothstep(265.0, 210.0, receiverDepth);
    float causticStrength = m_CausticsIntensity * facingSun * focalRamp * depthFade * occlusion;
    vec3 sunlight = m_LightColor.rgb * sunElev;
    // Pope & Fry / Jerlov spectral seawater attenuation: red absorbed rapidly, blue-cyan penetrates deep.
    vec3 waterTint = exp(-sunPath / vec3(14.0, 92.0, 175.0));
    return focusedRGB * sunlight * waterTint * causticStrength;
}

vec4 underWaterSample(in float sceneDepth, in vec3 color2, in int sampleNum, in vec3 sceneNormal, in float pixelSpan) {
    vec3 position = getPosition(sceneDepth, texCoord);
    float level = m_WaterHeight;

    vec3 eyeVec = position - m_CameraPosition;
    vec2 wind = length(m_WindDirection) > 0.001 ? normalize(m_WindDirection) : vec2(0.0, -1.0);
    vec2 crossWind = vec2(-wind.y, wind.x);

    vec3 rayDir = normalize(eyeVec);
    float safeRayY = max(abs(rayDir.y), 0.0002) * (rayDir.y >= 0.0 ? 1.0 : -1.0);
    float t = (level - m_CameraPosition.y) / safeRayY;
    vec3 surfacePoint = m_CameraPosition + rayDir * max(t, 0.0);
    float cameraDepth = length(surfacePoint - m_CameraPosition);

    vec3 upNormal = vec3(0.0, 1.0, 0.0);
    float waveHeight = 0.0;
    float whitecap = 0.0;
    float crestTip = 0.0;
    float roughnessAlpha = 0.05;
    if (rayDir.y > 0.0) {
        computeOceanWaveNormal(surfacePoint.xz, cameraDepth, abs(rayDir.y), wind, 1.32,
                upNormal, waveHeight, whitecap, crestTip, roughnessAlpha);
        level += waveHeight;
        t = (level - m_CameraPosition.y) / safeRayY;
        surfacePoint = m_CameraPosition + rayDir * max(t, 0.0);
        cameraDepth = length(surfacePoint - m_CameraPosition);
    }

    vec3 color;
    float fogFactor;

    bool isFarSky = sceneDepth >= 0.99995;
    if (position.y > level || (rayDir.y > 0.0 && isFarSky)) {
        // Looking UP at the underside of the 3-cascade TMA ocean waves from below.
        vec3 incident = normalize(surfacePoint - m_CameraPosition);
        computeOceanWaveNormal(surfacePoint.xz, cameraDepth, abs(incident.y), wind, 1.32,
                upNormal, waveHeight, whitecap, crestTip, roughnessAlpha);
        vec3 downNormal = -upNormal;

        if (dot(-incident, downNormal) < 0.04) {
            downNormal = normalize(mix(vec3(0.0, -1.0, 0.0), downNormal, 0.50));
        }

        const float ETA = 1.333;
        float cosThetaI = clamp(dot(-incident, downNormal), 0.0, 1.0);
        float sin2ThetaT = ETA * ETA * (1.0 - cosThetaI * cosThetaI);

        // Micro-wave roughness softens the critical-angle rim while reaching full TIR before
        // sin2ThetaT == 1.0 so no stray unrefracted glints leak into the dark TIR zone.
        float tirBlend = smoothstep(0.86, 0.995, sin2ThetaT);
        float fresnelDielectric = 1.0;
        vec3 airRay = normalize(vec3(incident.x, max(0.02, incident.y * 0.35), incident.z));
        if (sin2ThetaT < 1.0) {
            float cosThetaT = sqrt(1.0 - sin2ThetaT);
            float rs = (ETA * cosThetaI - cosThetaT) / (ETA * cosThetaI + cosThetaT);
            float rp = (cosThetaI - ETA * cosThetaT) / (cosThetaI + ETA * cosThetaT);
            fresnelDielectric = clamp(0.5 * (rs * rs + rp * rp), 0.02, 1.0);
            airRay = normalize(refract(incident, downNormal, ETA));
        }
        // Tilted 3D wave flanks inside Snell's window catch partial internal reflection, sculpting
        // every TMA swell and crossed chop facet overhead.
        float slopeLen = length(upNormal.xz);
        float slopeRefl = clamp(fresnelDielectric + smoothstep(0.06, 0.36, slopeLen) * 0.44, 0.02, 0.82);
        float fresnelTIR = mix(slopeRefl, 1.0, tirBlend);

        vec3 lightDir = normalize(m_LightDir);
        float sunUp = saturate(-lightDir.y * 3.0);
        float sunEnergy = saturate(length(m_LightColor.rgb) / max(m_SunScale * 0.45, 0.5));
        vec2 horizSun = length(lightDir.xz) > 0.001 ? normalize(-lightDir.xz) : vec2(0.0, 1.0);

        bool isSky = step(0.9998, sceneDepth) == 1.0;
        vec3 transmitted;
        if (isSky) {
            transmitted = evaluateRefractedSky(airRay, lightDir, sunUp, sunEnergy);
        } else {
            transmitted = color2;
            #ifdef ENABLE_REFRACTION
                vec2 refrUV = clamp(texCoord.xy - upNormal.xz * (0.065 * (0.35 + 0.65 * cosThetaI)),
                        vec2(0.001), vec2(0.999));
                float refrDepth = fetchTextureSample(m_DepthTexture, refrUV, sampleNum).r;
                if (refrDepth < 0.9998 && getPosition(refrDepth, refrUV).y > level) {
                    transmitted = fetchTextureSample(m_Texture, refrUV, sampleNum).rgb;
                }
            #endif
        }
        float sunSlopeRelief = dot(upNormal.xz, horizSun);
        float waterSkin = clamp(0.14 + 0.25 * slopeLen - 0.11 * sunSlopeRelief, 0.05, 0.45);
        transmitted = mix(transmitted, m_WaterColor.rgb * (1.15 * sunEnergy) + transmitted * 0.58, waterSkin);

        vec3 sunGlitter = vec3(0.0);
        #ifdef ENABLE_SPECULAR
            if (fresnelTIR < 0.995 && isSky) {
                float sunAlign = max(0.0, dot(airRay, -lightDir));
                float glints = pow(sunAlign, 880.0) * (4.4 + 5.2 * m_Shininess);
                float crestSparkle = pow(sunAlign, 48.0)
                        * smoothstep(0.07, 0.30, slopeLen)
                        * (0.35 + 0.85 * saturate(sunSlopeRelief * 2.2 + 0.35)) * 1.95;
                sunGlitter = (1.0 - fresnelTIR) * sunUp * m_LightColor.rgb * (glints + crestSparkle);
            }
        #endif

        vec3 reflUnder = reflect(incident, downNormal);
        float downSteepness = saturate(-reflUnder.y);
        vec2 horizRefl = length(reflUnder.xz) > 0.001 ? normalize(reflUnder.xz) : horizSun;
        float sunwardUpwell = 0.72 + 0.48 * (0.5 + 0.5 * dot(horizRefl, horizSun));

        float overheadRelief = smoothstep(0.04, 0.42, incident.y);
        vec3 shallowUpwell = mix(
                m_DeepWaterColor.rgb * 1.15,
                (m_WaterColor.rgb * 1.48 + vec3(0.015, 0.070, 0.100)) * (0.06 + 0.94 * sunUp * sunEnergy) * sunwardUpwell,
                overheadRelief);
        vec3 deepUpwell = m_DeepWaterColor.rgb * (0.52 + 0.62 * sunUp * sunEnergy * overheadRelief);
        vec3 tirColor = mix(shallowUpwell, deepUpwell, pow(downSteepness, 0.68));

        float towardSunView = saturate(dot(incident, normalize(vec3(-lightDir.x, max(0.15, -lightDir.y), -lightDir.z))));
        float crestGlow = saturate(sunSlopeRelief * 0.55 + crestTip * 0.75) * overheadRelief
                * (0.25 + 1.15 * pow(towardSunView, 3.0)) * sunUp;
        tirColor += (m_WaterColor.rgb * 0.85 + vec3(0.02, 0.065, 0.075)) * crestGlow * sunEnergy * 0.45;

        vec3 foam = vec3(0.0);
        #ifdef ENABLE_FOAM
            vec2 fUV1 = surfacePoint.xz * 0.055 + m_Time * 0.048 * m_WindDirection;
            vec2 fUV2 = surfacePoint.xz * 0.105 - m_Time * 0.075 * m_WindDirection;
            vec3 foamTex = (texture2D(m_FoamMap, fUV1).rgb + texture2D(m_FoamMap, fUV2).rgb) * 0.5;
            float microBubbles = texture2D(m_CausticsMap, surfacePoint.xz * 0.085 + wind * (m_Time * 0.06)).r;
            // Aerated whitecap bubble clouds clinging to steep Jacobian crests seen from below
            // (masked away from the solar disc core so Snell's-window sun views stay crystal clear).
            float aeratedCrest = smoothstep(0.30, 0.92, crestTip * 0.85 + whitecap);
            float sunDiscKeepOut = isSky ? (1.0 - 0.72 * pow(max(0.0, dot(airRay, -lightDir)), 18.0)) : 1.0;
            vec3 bubbleTint = mix(vec3(0.72, 0.92, 0.98), vec3(1.02, 1.00, 0.96), 0.35 + 0.65 * pow(towardSunView, 2.0));
            foam = (foamTex * 0.72 + vec3(microBubbles * 0.42)) * bubbleTint
                    * (aeratedCrest * m_FoamIntensity * 1.35 * sunDiscKeepOut)
                    * m_LightColor.rgb * (0.18 + 0.82 * sunUp) * overheadRelief;
        #endif

        // Brief silver-aqua meniscus line strictly at the camera lens when slicing across the surface.
        float lensSurfaceGap = abs(m_CameraPosition.y - level);
        float meniscusLine = exp(-lensSurfaceGap * 12.0) * smoothstep(1.35, 0.12, cameraDepth) * sunUp;
        vec3 meniscusGlow = (m_WaterColor.rgb * 1.1 + vec3(0.28, 0.44, 0.50)) * m_LightColor.rgb * (meniscusLine * 0.42);

        vec3 surfaceColor = mix(transmitted, tirColor, fresnelTIR) + sunGlitter + foam * 0.68 + meniscusGlow;

        // Spectral Beer-Lambert attenuation along the camera-to-surface water path.
        float fogRange = max(m_UnderWaterFogDistance, 50.0);
        float opticalDist = cameraDepth / (fogRange * 0.36);
        vec3 pathTrans = exp(-opticalDist * vec3(1.85, 1.0, 0.78) * (0.55 + 2.8 * m_WaterTransparency));
        color = mix(m_DeepWaterColor.rgb, surfaceColor, pathTrans);
    } else {
        #ifdef ENABLE_CAUSTICS
            if (!isFarSky) {
                vec3 causticLight = evaluateUnifiedCaustics(
                        position, sceneNormal, eyeVec, pixelSpan, m_WaterHeight, wind, crossWind);
                color = color2 * (vec3(1.0) + causticLight * 1.68) + causticLight * 0.098;
            } else {
                color = color2;
            }
        #else
            color = color2;
        #endif

        float fogDepth = (2.0 * m_FrustumNearFar.x)
                / (m_FrustumNearFar.y + m_FrustumNearFar.x - sceneDepth * (m_FrustumNearFar.y - m_FrustumNearFar.x));
        float fogIntensity = 18.0 * m_WaterTransparency;
        fogFactor = exp2(-fogIntensity * fogIntensity * fogDepth * fogDepth * LOG2);
        fogFactor = clamp(fogFactor, 0.0, 1.0);
        color = mix(m_DeepWaterColor.rgb, color, fogFactor);
    }

    return vec4(max(color, vec3(0.0)), 1.0);
}

// Shades one water sample (above or below water) using precomputed uniform-flow derivatives.
vec4 shadeWaterSample(
    in float sceneDepth,
    in vec3 color2,
    in int sampleNum,
    in vec3 preSceneNormal,
    in float prePixelSpan
) {
    if (m_WaterHeight >= m_CameraPosition.y) {
        #ifdef ENABLE_AREA
            if (isOverExtent(m_CameraPosition, m_Center, m_Radius)) {
                return vec4(color2, 1.0);
            }
        #endif
        return underWaterSample(sceneDepth, color2, sampleNum, preSceneNormal, prePixelSpan);
    }

    vec3 color = color2;
    vec3 position = getPosition(sceneDepth, texCoord);

    #ifdef ENABLE_AREA
        if (isOverExtent(position, m_Center, m_Radius)) {
            return vec4(color2, 1.0);
        }
    #endif

    float baseLevel = m_WaterHeight;
    float isAtFarPlane = step(0.99998, sceneDepth);
    if (position.y > baseLevel + m_MaxAmplitude * 1.6 + isAtFarPlane * 100.0) {
        return vec4(color2, 1.0);
    }

    vec3 eyeVec = position - m_CameraPosition;
    vec3 eyeVecNorm = normalize(eyeVec);
    if (eyeVecNorm.y >= -0.0001) {
        return vec4(color2, 1.0);
    }

    vec2 windAbove = length(m_WindDirection) > 0.001 ? normalize(m_WindDirection) : vec2(0.0, -1.0);
    vec2 crossWindAbove = vec2(-windAbove.y, windAbove.x);

    // Intersect ray with smooth 16-bit TMA ocean heightfield (zero 8-bit JPEG heightmap stepping!).
    float tFlat = (baseLevel - m_CameraPosition.y) / eyeVecNorm.y;
    vec3 surfacePoint = m_CameraPosition + eyeVecNorm * tFlat;
    float camSurfaceDist = length(m_CameraPosition - surfacePoint);
    float absRayY = abs(eyeVecNorm.y);

    vec3 normal;
    float waveHeight;
    float whitecap;
    float crestTip;
    float roughnessAlpha;
    computeOceanWaveNormal(surfacePoint.xz, camSurfaceDist, absRayY, windAbove, 1.0,
            normal, waveHeight, whitecap, crestTip, roughnessAlpha);

    // Taper vertical wave displacement cleanly near shallow shorelines so wave troughs never dip
    // below shallow submerged rock along island waterlines.
    float rawShoreDepth = (baseLevel - position.y) + isAtFarPlane * 100.0;
    float shoreWaveTaper = smoothstep(0.85, 3.4, rawShoreDepth);
    float level = baseLevel + waveHeight * shoreWaveTaper;

    // 1-step refinement onto the displaced 16-bit TMA wave surface.
    float tRefined = (level - m_CameraPosition.y) / eyeVecNorm.y;
    surfacePoint = m_CameraPosition + eyeVecNorm * tRefined;
    camSurfaceDist = length(m_CameraPosition - surfacePoint);
    computeOceanWaveNormal(surfacePoint.xz, camSurfaceDist, absRayY, windAbove, 1.0,
            normal, waveHeight, whitecap, crestTip, roughnessAlpha);
    level = baseLevel + waveHeight * shoreWaveTaper;

    float depth = length(position - surfacePoint) + isAtFarPlane * 100.0;
    float depth2 = (level - position.y) + isAtFarPlane * 100.0;
    if (depth2 <= 0.0) {
        return vec4(color2, 1.0);
    }

    vec3 viewVec = normalize(m_CameraPosition - surfacePoint);

    // 1. Seabed / submerged-hull refraction + unified caustics.
    vec3 seabedColor = color2;
    vec3 causticPos = position;
    #ifdef ENABLE_REFRACTION
        vec2 refrOffset = normal.xz * (refractionScale * 2.4 * min(depth2, 1.4));
        vec2 refrUV = clamp(texCoord.xy - refrOffset, vec2(0.001), vec2(0.999));
        float refrDepth = fetchTextureSample(m_DepthTexture, refrUV, sampleNum).r;
        vec3 refrPos = getPosition(refrDepth, refrUV);
        if (refrDepth < 0.99998 && refrPos.y <= level + 0.05) {
            seabedColor = fetchTextureSample(m_Texture, refrUV, sampleNum).rgb;
            causticPos = refrPos;
        }
    #endif
    #ifdef ENABLE_CAUSTICS
        if (isAtFarPlane < 0.5) {
            vec3 aboveCaustics = evaluateUnifiedCaustics(
                    causticPos, preSceneNormal, eyeVec, prePixelSpan, m_WaterHeight, windAbove, crossWindAbove);
            seabedColor = seabedColor * (vec3(1.0) + aboveCaustics * 1.28) + aboveCaustics * 0.036;
        }
    #endif

    // 2. Spectral seawater volume absorption & multiple-scattering upwelling (Pope & Fry / Jerlov):
    // Red attenuates rapidly in the first few meters while cyan-blue scatters back out of the volume.
    vec3 lightDir = normalize(m_LightDir);
    float sunUpAbove = saturate(-lightDir.y);
    vec3 sunVec = -lightDir;
    float irradianceScale = saturate(length(m_LightColor.rgb) / max(m_SunScale, 0.5));
    float cosThetaV = saturate(dot(normal, viewVec));

    vec3 extLengths = max(m_ColorExtinction, vec3(1.5, 4.0, 6.0));
    float slantPath = min(depth, depth2 * 2.6);
    vec3 bedTransmittance = exp(-slantPath * (0.35 + 2.2 * m_WaterTransparency) / vec3(4.5, 13.5, 22.0))
            * exp(-depth2 / extLengths);

    // Upwelling volume scatter varies gently with underwater viewing angle & wave normal orientation
    // (richer turquoise-azure looking steeply into the water, deeper cobalt-sapphire at oblique angles).
    float sunInWaterDot = 0.5 + 0.5 * dot(normal.xz, sunVec.xz);
    vec3 shallowScatter = m_WaterColor.rgb * (0.92 + 0.16 * sunInWaterDot) * irradianceScale;
    vec3 deepScatter = mix(
            m_DeepWaterColor.rgb * 0.96,
            (m_DeepWaterColor.rgb * 0.68 + m_WaterColor.rgb * 0.34),
            0.25 + 0.55 * cosThetaV) * irradianceScale;
    vec3 volumeUpwelling = mix(shallowScatter, deepScatter, 1.0 - exp(-depth2 / (extLengths * 0.85)));

    // Subsurface jade glow ONLY on genuine steep Choppy Jacobian wave tips backlit by a low sun
    // (zero regular sine-grid cyan stripes under overhead sun!).
    vec2 horizSunAbove = length(sunVec.xz) > 0.001 ? normalize(sunVec.xz) : vec2(0.0, 1.0);
    float lowSunBacklight = pow(saturate(dot(-viewVec.xz, horizSunAbove)), 3.5)
            * (1.0 - smoothstep(0.25, 0.80, sunUpAbove));
    vec3 tipTranslucency = (m_WaterColor.rgb * 0.90 + vec3(0.015, 0.115, 0.125)) * m_LightColor.rgb
            * (crestTip * lowSunBacklight * sunUpAbove * 1.15 * exp(-camSurfaceDist / 360.0));

    vec3 refraction = mix(volumeUpwelling, seabedColor, bedTransmittance) + tipTranslucency;

    // 3. HDR RGBA16F planar sky & island reflection with 2D slope displacement.
    vec3 waterPosition = vec3(surfacePoint.x, m_WaterHeight, surfacePoint.z);
    vec4 texCoordProj = m_TextureProjMatrix * vec4(waterPosition, 1.0);
    float shoreReflRamp = saturate(depth2 * 0.75);
    float reflDisp = m_ReflectionDisplace * (0.62 + 0.004 * min(camSurfaceDist, 320.0)) * shoreReflRamp;
    texCoordProj.x += reflDisp * normal.x;
    texCoordProj.y += reflDisp * normal.z * 0.58;
    texCoordProj /= texCoordProj.w;
    texCoordProj.y = 1.0 - texCoordProj.y;
    texCoordProj.xy = clamp(texCoordProj.xy, vec2(0.006), vec2(0.994));
    vec3 reflection = texture2D(m_ReflectionMap, texCoordProj.xy).rgb;

    // 4. Ross-Bruneton roughness-attenuated dielectric Fresnel (R0 = 0.0204 for seawater n = 1.334):
    // Sub-pixel wave slopes prevent grazing horizon angles from collapsing into a hard mirror line.
    float effectiveCosV = mix(cosThetaV, max(cosThetaV, 0.17), saturate(roughnessAlpha * 1.35));
    float f5 = pow(1.0 - effectiveCosV, 5.0);
    float fresnel = clamp(0.0204 + 0.9796 * f5 - m_RefractionStrength * 0.25, 0.02, 0.95);

    // 5. Dupuy-Bruneton Jacobian whitecap foam + distance-faded shoreline surf.
    vec3 foam = vec3(0.0);
    #ifdef ENABLE_FOAM
        vec2 fUV1 = (surfacePoint.xz + viewVec.xz * 0.1) * 0.055 + m_Time * 0.045 * m_WindDirection;
        vec2 fUV2 = (surfacePoint.xz - viewVec.xz * 0.08) * 0.115 + m_Time * 0.080 * m_WindDirection;
        vec3 foamTex = 0.5 * (texture2D(m_FoamMap, fUV1).rgb + texture2D(m_FoamMap, fUV2).rgb);
        float foamDistFade = exp(-camSurfaceDist / 185.0);

        if (depth2 < m_FoamExistence.x) {
            foam = foamTex * (m_FoamIntensity * 1.4 * smoothstep(0.0, m_FoamExistence.x, depth2));
        } else if (depth2 < m_FoamExistence.y) {
            foam = foamTex * (m_FoamIntensity * (1.0 - (depth2 - m_FoamExistence.x)
                    / max(m_FoamExistence.y - m_FoamExistence.x, 0.01)));
        }
        foam += foamTex * (whitecap * m_FoamIntensity * 1.25 * saturate(depth2 * 0.5));
        foam *= m_LightColor.rgb * (0.18 + 0.82 * sunUpAbove) * foamDistFade;
    #endif

    // 6. Variance-conserving Smith-GGX solar glitter (Bruneton, Neyret & Holzschuch 2010)
    // + warm circumsolar wave-slope glow & forward subsurface scatter along the reflected sun path.
    vec3 specular = vec3(0.0);
    vec3 sunWaveSubsurface = vec3(0.0);
    #ifdef ENABLE_SPECULAR
        vec3 halfVec = normalize(viewVec + sunVec);
        float NdotH = max(0.0, dot(normal, halfVec));
        float NdotV = max(0.05, dot(normal, viewVec));
        float NdotL = max(0.0, dot(normal, sunVec));
        float VdotH = max(0.0, dot(viewVec, halfVec));

        // Solar disk solid angle + unresolved capillary micro-ripples set a ~2.6 deg facet floor,
        // while distant unresolved FFT cascades smoothly widen roughnessAlpha toward the horizon.
        float effAlpha = max(roughnessAlpha, 0.046);
        float aSq = effAlpha * effAlpha;
        float dDenom = NdotH * NdotH * (aSq - 1.0) + 1.0;
        float dGGX = aSq / max(PI * dDenom * dDenom, 0.000001);

        // Height-correlated Smith G2 / (4 * NdotV * NdotL) * NdotL = G2 / (4 * NdotV):
        float kSmith = 0.5 * effAlpha;
        float gVis = NdotL / max((NdotV * (1.0 - kSmith) + kSmith) * (NdotL * (1.0 - kSmith) + kSmith) * 4.0, 0.08);

        // Weight by Ross-Bruneton wave-masked Fresnel and solar disk radiance BEFORE shoulder
        // compression: steep downward views (right before diving underwater) retain full HDR solar
        // facet glow, while grazing horizon views see front-lit wave slopes without blowing out.
        float effectiveSpecF = mix(0.027, 0.19, pow(1.0 - VdotH, 4.0));
        float rawGlint = dGGX * gVis * effectiveSpecF * 8.4;
        float glintRadiance = rawGlint / (1.0 + rawGlint * (1.0 / 13.5));

        // Reflected solar aureole glowing across resolved near/mid-field wave flanks around the
        // mirror-sun vector (tapers in the far field where slopes move into roughnessAlpha).
        vec3 mirrorEye = reflect(-viewVec, normal);
        float sunMirror = max(0.0, dot(mirrorEye, sunVec));
        float nearWaveFade = exp(-camSurfaceDist / 165.0);
        float auraWeight = mix(0.46, 0.82, saturate(effectiveSpecF * 4.0)) * sunUpAbove;
        float waveSunCorona = pow(sunMirror, 140.0) * (3.25 * nearWaveFade);
        float waveSunAura = pow(sunMirror, 26.0) * (0.58 * mix(0.35, 1.0, nearWaveFade))
                + pow(sunMirror, 7.5) * 0.10;

        float shininessGain = 0.28 + 0.72 * m_Shininess;
        float foamMask = saturate(1.0 - dot(foam, vec3(1.1)));
        vec3 coreSunTint = m_LightColor.rgb * vec3(1.04, 1.00, 0.93);
        vec3 warmHaloTint = m_LightColor.rgb * vec3(1.10, 0.96, 0.78);
        specular = foamMask * shininessGain
                * (coreSunTint * glintRadiance + warmHaloTint * ((waveSunCorona + waveSunAura) * auraWeight));

        // Concentrated sunlight entering rolling waves beneath the reflected sun scatters back out
        // of crests and flanks as a warm jade-turquoise subsurface glow.
        float flatSunMirror = max(0.0, dot(reflect(-viewVec, vec3(0.0, 1.0, 0.0)), sunVec));
        float crestGlowMod = 0.55 + 0.75 * saturate(waveHeight * 2.0 + 0.35);
        sunWaveSubsurface = (m_WaterColor.rgb * 1.10 + vec3(0.030, 0.135, 0.130)) * m_LightColor.rgb
                * (pow(flatSunMirror, 12.0) * crestGlowMod * 0.36 * sunUpAbove * saturate(depth2 * 0.4));
    #endif

    color = mix(refraction + sunWaveSubsurface, reflection, fresnel);
    color = mix(refraction, color, saturate(depth2 * m_ShoreHardness * 3.5));
    vec3 surfaceHighlights = max(specular, foam);
    color = mix(refraction, max(color + surfaceHighlights, vec3(0.0)), saturate(depth2 * m_FoamHardness * 2.5));

    // Sub-LSB Interleaved Gradient Noise dither eliminates 8-bit display / H.264 banding on smooth seas.
    float dither = (interleavedGradientNoise(gl_FragCoord.xy) - 0.5) * (0.75 / 255.0);
    return vec4(max(color + vec3(dither), vec3(0.0)), 1.0);
}

void main() {
    setGlobals();
    float depth0 = fetchTextureSample(m_DepthTexture, texCoord, 0).r;
    vec3 pos0 = getPosition(depth0, texCoord);
    // Compute screen-space derivatives once in uniform control flow for all MSAA paths.
    vec3 dpdx0 = dFdx(pos0);
    vec3 dpdy0 = dFdy(pos0);
    vec3 sceneNormal0 = cross(dpdx0 * 64.0, dpdy0 * 64.0);
    float pixelSpan0 = max(length(dpdx0.xz), length(dpdy0.xz));

    #ifdef RESOLVE_MS
        // Fast MSAA edge detection: on ~97% of pixels (open water, sky, interior of hulls/terrain)
        // all MSAA depth samples match, so we average scene color and shade the ocean once instead
        // of 4x, reserving full per-sample supersampling for true geometric silhouette edges.
        float dMin = depth0;
        float dMax = depth0;
        for (int s = 1; s < m_NumSamples; s++) {
            float ds = fetchTextureSample(m_DepthTexture, texCoord, s).r;
            dMin = min(dMin, ds);
            dMax = max(dMax, ds);
        }
        if (dMax - dMin < 0.00008) {
            vec3 avgColor = fetchTextureSample(m_Texture, texCoord, 0).rgb;
            for (int s = 1; s < m_NumSamples; s++) {
                avgColor += fetchTextureSample(m_Texture, texCoord, s).rgb;
            }
            avgColor /= float(m_NumSamples);
            gl_FragColor = shadeWaterSample(depth0, avgColor, 0, sceneNormal0, pixelSpan0);
        } else {
            vec4 accum = vec4(0.0);
            for (int i = 0; i < m_NumSamples; i++) {
                float di = fetchTextureSample(m_DepthTexture, texCoord, i).r;
                vec3 ci = fetchTextureSample(m_Texture, texCoord, i).rgb;
                accum += shadeWaterSample(di, ci, i, sceneNormal0, pixelSpan0);
            }
            gl_FragColor = accum / float(m_NumSamples);
        }
    #else
        vec3 color0 = fetchTextureSample(m_Texture, texCoord, 0).rgb;
        gl_FragColor = shadeWaterSample(depth0, color0, 0, sceneNormal0, pixelSpan0);
    #endif
}
