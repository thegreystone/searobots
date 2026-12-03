#import "Common/ShaderLib/GLSLCompat.glsllib"
#import "Common/ShaderLib/MultiSample.glsllib"
#import "Common/ShaderLib/WaterUtil.glsllib"

// Water pixel shader
// Copyright (C) JMonkeyEngine 3.0
// by Remy Bouquet (nehon) for JMonkeyEngine 3.0
// original HLSL version by Wojciech Toman 2009
//
// SeaRobots: copy of jME 3.8.1's Common/MatDefs/Water/Water.frag with unified wave-refraction optics:
// 1. Physically grounded underwater wave underside (position.y > level): domain-warped multi-octave
//    normal-mapped ocean swells and ripples, water-to-air Snell's window refraction into an
//    unfogged sky/cloud/sun dome, critical-angle total internal reflection (~48.6 deg), and
//    seamless horizon extinction.
// 2. Unified surface caustics (both underwater and shallow seabed/hulls viewed from above water):
//    surface-facing, depth-attenuated sunlight projected along the exact Snell-refracted sun vectors
//    and 3-band optical WaveLensMap + macro HeightMap as the volumetric godrays, occluded by the
//    same island/ridge terrain heightmap and submarine/surface-ship hull capsules.

uniform COLORTEXTURE m_Texture;
uniform DEPTHTEXTURE m_DepthTexture;


uniform sampler2D m_HeightMap;
uniform sampler2D m_NormalMap;
uniform sampler2D m_FoamMap;
uniform sampler2D m_CausticsMap;
uniform sampler2D m_ReflectionMap;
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

vec2 scale; // = vec2(m_WaveScale, m_WaveScale);
float refractionScale; // = m_WaveScale;

// Modifies 4 sampled normals. Increase first values to have more
// smaller "waves" or last to have more bigger "waves"
const vec4 normalModifier = vec4(3.0, 2.0, 4.0, 10.0);
// Strength of displacement along normal.
uniform float m_ReflectionDisplace;
// Water transparency along eye vector.
const float visibility = 3.0;
// foam intensity
uniform float m_FoamIntensity ;

vec2 m_FrustumNearFar; //=vec2(1.0,m_UnderWaterFogDistance);
const float LOG2 = 1.442695;


varying vec2 texCoord;

void setGlobals(){
scale = vec2(m_WaveScale, m_WaveScale);
refractionScale = m_WaveScale;
m_FrustumNearFar=vec2(1.0,m_UnderWaterFogDistance);
}

mat3 MatrixInverse(in mat3 inMatrix){
    float det = dot(cross(inMatrix[0], inMatrix[1]), inMatrix[2]);
    mat3 T = transpose(inMatrix);
    return mat3(cross(T[1], T[2]),
        cross(T[2], T[0]),
        cross(T[0], T[1])) / det;
}


mat3 computeTangentFrame(in vec3 N, in vec3 P, in vec2 UV) {
    vec3 dp1 = dFdx(P);
    vec3 dp2 = dFdy(P);
    vec2 duv1 = dFdx(UV);
    vec2 duv2 = dFdy(UV);

    // solve the linear system
    vec3 dp1xdp2 = cross(dp1, dp2);
    mat2x3 inverseM = mat2x3(cross(dp2, dp1xdp2), cross(dp1xdp2, dp1));

    vec3 T = inverseM * vec2(duv1.x, duv2.x);
    vec3 B = inverseM * vec2(duv1.y, duv2.y);

    // construct tangent frame
    float maxLength = max(length(T), length(B));
    T = T / maxLength;
    B = B / maxLength;

    return mat3(T, B, N);
}

float saturate(in float val){
    return clamp(val,0.0,1.0);
}

vec3 saturate(in vec3 val){
    return clamp(val,vec3(0.0),vec3(1.0));
}

vec3 getPosition(in float depth, in vec2 uv){
    vec4 pos = vec4(uv, depth, 1.0) * 2.0 - 1.0;
    pos = g_ViewProjectionMatrixInverse * pos;
    return pos.xyz / pos.w;
}

// Function calculating fresnel term.
// - normal - normalized normal vector
// - eyeVec - normalized eye vector
float fresnelTerm(in vec3 normal,in vec3 eyeVec){
    float angle = 1.0 - max(0.0, dot(normal, eyeVec));
    float fresnel = angle * angle;
    fresnel = fresnel * fresnel;
    fresnel = fresnel * angle;
    return saturate(fresnel * (1.0 - saturate(m_R0)) + m_R0 - m_RefractionStrength);
}

vec2 rotate2D(in vec2 v, in float c, in float s) {
    return vec2(v.x * c - v.y * s, v.x * s + v.y * c);
}

// Domain-warped 2D multi-octave wave normal for the underwater surface: irregular 3D ocean swells,
// cross-chop, and fine ripples with zero 1D corduroy striping or JPEG heightmap blockiness.
vec3 computeUnderWaterWaveNormal(in vec2 surfXZ, in float surfaceDist, in vec2 wind) {
    vec2 crossWind = vec2(-wind.y, wind.x);
    vec2 swellDirB = normalize(wind * 0.74 + crossWind * 0.67);
    vec2 chopDirC = normalize(wind * 0.58 - crossWind * 0.81);

    // Wide-kernel heightmap gradient captures broad (~160 m) ocean undulations smoothly.
    vec2 hUV = surfXZ * scale + m_Time * 0.03 * m_WindDirection;
    float stepUV = 4.0 / 256.0;
    float hL = texture2D(m_HeightMap, hUV + vec2(-stepUV, 0.0)).r;
    float hR = texture2D(m_HeightMap, hUV + vec2( stepUV, 0.0)).r;
    float hD = texture2D(m_HeightMap, hUV + vec2(0.0, -stepUV)).r;
    float hU = texture2D(m_HeightMap, hUV + vec2(0.0,  stepUV)).r;
    vec2 macroSlope = vec2(hL - hR, hD - hU) * (0.38 * m_MaxAmplitude);

    vec2 rippleSlope = vec2(0.0);
    #ifdef ENABLE_RIPPLES
        float swellFade = exp(-surfaceDist / 165.0);
        float midFade = exp(-surfaceDist / 105.0);
        float fineFade = exp(-surfaceDist / 52.0);

        // Octave 0 (~38 m ocean swell) gently warps the medium octaves so wave crests curve organically.
        vec3 nSwellA = 2.0 * texture2D(m_NormalMap, surfXZ * 0.026 + wind * (m_Time * 0.065)).xyz - 1.0;
        vec3 nSwellB = 2.0 * texture2D(m_NormalMap,
                rotate2D(surfXZ, 0.82, 0.57) * 0.039 + swellDirB * (m_Time * 0.088)).xyz - 1.0;
        vec2 warp = (nSwellA.xy + nSwellB.xy) * 1.35;

        // Octaves 1-2 (~13 m & ~6 m wind waves)
        vec3 nMidA = 2.0 * texture2D(m_NormalMap,
                (surfXZ + warp) * 0.078 + wind * (m_Time * 0.19)).xyz - 1.0;
        vec3 nMidB = 2.0 * texture2D(m_NormalMap,
                rotate2D(surfXZ - warp * 0.7, 0.64, -0.77) * 0.145 + chopDirC * (m_Time * 0.31)).xyz - 1.0;

        // Octaves 3-4 (~2.8 m & ~1.2 m crisp surface chop overhead)
        vec3 nFineA = 2.0 * texture2D(m_NormalMap,
                surfXZ * 0.34 + wind * (m_Time * 0.58)).xyz - 1.0;
        vec3 nFineB = 2.0 * texture2D(m_NormalMap,
                rotate2D(surfXZ, 0.91, 0.41) * 0.72 - crossWind * (m_Time * 0.95)).xyz - 1.0;

        rippleSlope = (nSwellA.xy * 0.24 + nSwellB.xy * 0.20) * swellFade
                + (nMidA.xy * 0.22 + nMidB.xy * 0.17) * midFade
                + (nFineA.xy * 0.13 + nFineB.xy * 0.09) * fineFade;
    #else
        // Fallback smooth 2D wave normal from the WaveLensMap if ripples are disabled.
        float cA = texture2D(m_CausticsMap, surfXZ * (1.0 / 76.0) + wind * (m_Time * 0.027)).b;
        float cB = texture2D(m_CausticsMap, (surfXZ + vec2(3.0, 0.0)) * (1.0 / 76.0) + wind * (m_Time * 0.027)).b;
        float cC = texture2D(m_CausticsMap, (surfXZ + vec2(0.0, 3.0)) * (1.0 / 76.0) + wind * (m_Time * 0.027)).b;
        rippleSlope = vec2(cA - cB, cA - cC) * 0.45 * exp(-surfaceDist / 120.0);
    #endif

    float normalAmp = clamp(3.0 / max(m_NormalScale, 0.5), 0.50, 1.75);
    vec2 totalSlope = (macroSlope + rippleSlope) * normalAmp;
    return normalize(vec3(totalSlope.x, 1.0, totalSlope.y));
}

// Analytic sunlit coastal sky & clouds along a refracted above-water ray. FogFilter runs before
// WaterFilter and replaces far-plane sky pixels with dark underwater fog when the camera is
// submerged, so Snell's window reconstructs the true sky dome directly along airRay.
vec3 evaluateRefractedSky(in vec3 airRay, in vec3 lightDir, in float sunUp, in float sunEnergy) {
    float h = saturate(airRay.y);
    float zenith = pow(h, 0.45);
    float haze = exp(-h * 5.5);

    // Palette matched to CoastalSky.java (linear HDR sky dome).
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

    // Solar forward scattering aureole in the sky around the sun.
    float sunAlign = max(0.0, dot(airRay, -lightDir));
    vec3 sunTint = m_LightColor.rgb * 0.55;
    sky += sunTint * (0.28 * pow(sunAlign, 4.0) + 0.85 * pow(sunAlign, 22.0)) * sunUp;

    // Modulate from dark night sky to full daylight.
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

// Evaluates unified wave-refraction caustics for any submerged receiver point (viewed from either
// underwater or above water), phase-locked to UnderwaterGodRays.frag and sharing its terrain/hull shadows.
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
    vec2 drift2Dir = normalize(wind * 0.76 + crossWind * 0.65);

    vec2 surf0 = receiverPos.xz - (receiverDepth / (-sunUnderWater.y)) * sunUnderWater.xz;
    vec2 surf1 = receiverPos.xz - (receiverDepth / (-rayDir1.y)) * rayDir1.xz;
    vec2 surf2 = receiverPos.xz - (receiverDepth / (-rayDir2.y)) * rayDir2.xz;

    // Identical 3-band WaveLensMap + macro HeightMap projection as UnderwaterGodRays.frag:
    // R = crisp capillary cusps (~30 m), G = hero wind-wave curtains (~76 m), B = broad swells (~185 m).
    float fine1 = texture2D(m_CausticsMap, surf0 * (1.0 / 30.0) + wind * (m_Time * 0.040)).r;
    float fine2 = texture2D(m_CausticsMap,
            vec2(surf1.x * 0.86 - surf1.y * 0.50, surf1.x * 0.50 + surf1.y * 0.86) * (1.0 / 36.0)
                    + drift2Dir * (m_Time * 0.032)).r;
    float mid1 = texture2D(m_CausticsMap, surf1 * (1.0 / 76.0) + wind * (m_Time * 0.027)).g;
    float mid2 = texture2D(m_CausticsMap,
            vec2(surf2.x * 0.92 + surf2.y * 0.39, -surf2.x * 0.39 + surf2.y * 0.92) * (1.0 / 92.0)
                    + drift2Dir * (m_Time * 0.021)).g;
    float swell1 = texture2D(m_CausticsMap, surf1 * (1.0 / 185.0) + wind * (m_Time * 0.016)).b;
    float swell2 = texture2D(m_CausticsMap,
            surf2 * (1.0 / 225.0) - crossWind * (m_Time * 0.011) + wind * (m_Time * 0.012)).b;
    vec2 macroUV = surf0 * m_WaveScale + wind * (m_Time * 0.03);
    float macroGate = smoothstep(0.20, 0.80, texture2D(m_HeightMap, macroUV).r);

    float fineWeb = 0.36 * (fine1 + fine2) + 1.45 * fine1 * fine2;
    float midPool = 0.34 * (mid1 + mid2) + 1.35 * mid1 * mid2;
    float swellPool = (0.38 * (swell1 + swell2) + 1.05 * swell1 * swell2) * (0.50 + 0.70 * macroGate);

    float nyquistFine = exp(-pixelSpan / 2.2);
    float nyquistMid = exp(-pixelSpan / 8.5);
    float fineWeight = exp(-receiverDepth / 30.0) * nyquistFine;
    float midWeight = exp(-receiverDepth / 98.0) * nyquistMid;
    float swellWeight = exp(-receiverDepth / 195.0);

    float fineModulation = mix(1.0, 0.52 + 1.05 * fineWeb, fineWeight);
    float structuredMid = midPool * fineModulation;

    float raw = fineWeb * (0.34 * fineWeight)
            + structuredMid * (1.08 * midWeight)
            + swellPool * (0.68 * swellWeight);
    float normWeight = max(0.34 * fineWeight + 1.08 * midWeight + 0.68 * swellWeight, 0.001);
    float normalized = raw / normWeight;
    float focusedCaustic = pow(max(0.0, normalized - 0.18), 1.42) * 2.35;

    float sunPath = receiverDepth / max(-sunUnderWater.y, 0.12);
    float depthFade = exp(-sunPath / 130.0) * smoothstep(265.0, 210.0, receiverDepth);
    float causticStrength = m_CausticsIntensity * facingSun * focalRamp * depthFade * occlusion;
    vec3 sunlight = m_LightColor.rgb * sunElev;
    vec3 waterTint = exp(-sunPath / vec3(22.0, 96.0, 168.0));
    return vec3(focusedCaustic) * sunlight * waterTint * causticStrength;
}

vec4 underWater(int sampleNum){
    float sceneDepth = fetchTextureSample(m_DepthTexture, texCoord, sampleNum).r;
    vec3 color2 = fetchTextureSample(m_Texture, texCoord, sampleNum).rgb;

    vec3 position = getPosition(sceneDepth, texCoord);
    float level = m_WaterHeight;

    vec3 eyeVec = position - m_CameraPosition;
    // SeaRobots: scene normal and world footprint from the depth buffer, taken here where control
    // flow is still uniform so screen-space derivatives are well defined.
    vec3 dpdx = dFdx(position);
    vec3 dpdy = dFdy(position);
    vec3 sceneNormal = cross(dpdx * 64.0, dpdy * 64.0);
    float pixelSpan = max(length(dpdx.xz), length(dpdy.xz));

    vec2 wind = length(m_WindDirection) > 0.001 ? normalize(m_WindDirection) : vec2(0.0, -1.0);
    vec2 crossWind = vec2(-wind.y, wind.x);

    vec3 rayDir = normalize(eyeVec);
    float safeRayY = max(abs(rayDir.y), 0.0002) * (rayDir.y >= 0.0 ? 1.0 : -1.0);
    float t = (level - m_CameraPosition.y) / safeRayY;
    vec3 surfacePoint = m_CameraPosition + rayDir * max(t, 0.0);
    vec2 texC = (surfacePoint.xz + rayDir.xz) * scale + m_Time * 0.03 * m_WindDirection;
    float bias = texture2D(m_HeightMap, texC).r;
    level += bias * m_MaxAmplitude;
    t = (level - m_CameraPosition.y) / safeRayY;
    surfacePoint = m_CameraPosition + rayDir * max(t, 0.0);
    float cameraDepth = length(surfacePoint - m_CameraPosition);

    vec3 color;
    float fogFactor;

    if (position.y > level) {
        // Looking UP at the underside of the ocean waves from below.
        vec3 incident = normalize(surfacePoint - m_CameraPosition);
        vec3 upNormal = computeUnderWaterWaveNormal(surfacePoint.xz, cameraDepth, wind);
        vec3 downNormal = -upNormal;

        if (dot(-incident, downNormal) < 0.04) {
            downNormal = normalize(mix(vec3(0.0, -1.0, 0.0), downNormal, 0.50));
        }

        const float ETA = 1.333;
        float cosThetaI = clamp(dot(-incident, downNormal), 0.0, 1.0);
        float sin2ThetaT = ETA * ETA * (1.0 - cosThetaI * cosThetaI);

        // Micro-wave roughness softens the critical-angle singularity over a narrow ~2.5 deg band
        // so Snell's window has a liquid, anti-aliased rim rather than harsh pixel steps.
        float tirBlend = smoothstep(0.91, 1.03, sin2ThetaT);
        float fresnelDielectric = 1.0;
        vec3 airRay = normalize(vec3(incident.x, max(0.02, incident.y * 0.35), incident.z));
        if (sin2ThetaT < 1.0) {
            float cosThetaT = sqrt(1.0 - sin2ThetaT);
            float rs = (ETA * cosThetaI - cosThetaT) / (ETA * cosThetaI + cosThetaT);
            float rp = (cosThetaI - ETA * cosThetaT) / (cosThetaI + ETA * cosThetaT);
            fresnelDielectric = clamp(0.5 * (rs * rs + rp * rp), 0.02, 1.0);
            airRay = normalize(refract(incident, downNormal, ETA));
        }
        float fresnelTIR = mix(fresnelDielectric, 1.0, tirBlend);

        vec3 lightDir = normalize(m_LightDir);
        float sunUp = saturate(-lightDir.y * 3.0);
        float sunEnergy = saturate(length(m_LightColor.rgb) / max(m_SunScale * 0.45, 0.5));

        // 1. Transmitted light through Snell's window: true sky dome for far-plane sky pixels,
        // or wave-refracted above-water island geometry when an island stands above the surface.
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
        // Thin turquoise water-skin tint across transmitted sky light.
        transmitted = mix(transmitted, m_WaterColor.rgb * (1.25 * sunEnergy) + transmitted * 0.68, 0.16);

        // 2. Refractive solar glitter on wave facets whose refracted airRay catches the sun disc.
        vec3 sunGlitter = vec3(0.0);
        #ifdef ENABLE_SPECULAR
            if (fresnelTIR < 0.995 && isSky) {
                float sunAlign = max(0.0, dot(airRay, -lightDir));
                float glints = pow(sunAlign, 190.0) * (3.8 + 5.0 * m_Shininess);
                float shimmer = pow(sunAlign, 22.0) * 0.55;
                sunGlitter = (1.0 - fresnelTIR) * sunUp * m_LightColor.rgb * (glints + shimmer);
            }
        #endif

        // 3. Total Internal Reflection: each wave facet reflects upwelling underwater light.
        // Grazing views near the horizon ease smoothly toward DeepWaterColor so the wave ceiling
        // melts seamlessly into the horizontal water background with no horizon brightness jump.
        vec3 reflUnder = reflect(incident, downNormal);
        float downSteepness = saturate(-reflUnder.y);
        vec2 horizSun = length(lightDir.xz) > 0.001 ? normalize(-lightDir.xz) : vec2(0.0, 1.0);
        vec2 horizRefl = length(reflUnder.xz) > 0.001 ? normalize(reflUnder.xz) : horizSun;
        float sunwardUpwell = 0.72 + 0.48 * (0.5 + 0.5 * dot(horizRefl, horizSun));

        float overheadRelief = smoothstep(0.04, 0.42, incident.y);
        vec3 shallowUpwell = mix(
                m_DeepWaterColor.rgb * 1.15,
                (m_WaterColor.rgb * 1.42 + vec3(0.015, 0.065, 0.095)) * (0.06 + 0.94 * sunUp * sunEnergy) * sunwardUpwell,
                overheadRelief);
        vec3 deepUpwell = m_DeepWaterColor.rgb * (0.55 + 0.65 * sunUp * sunEnergy * overheadRelief);
        vec3 tirColor = mix(shallowUpwell, deepUpwell, pow(downSteepness, 0.68));

        // Subtle jade subsurface translucency through steep sun-facing wave crests overhead.
        float crestGlow = saturate(dot(upNormal.xz, horizSun)) * overheadRelief * (1.0 - incident.y) * sunUp;
        tirColor += (m_WaterColor.rgb * 0.75 + vec3(0.01, 0.045, 0.055)) * crestGlow * sunEnergy * 0.45;

        // 4. Translucent surface foam flecks on wave crests.
        vec3 foam = vec3(0.0);
        #ifdef ENABLE_FOAM
            vec2 fUV1 = (surfacePoint.xz + incident.xz * 0.1) * 0.05 + m_Time * 0.05 * m_WindDirection
                    + sin(m_Time * 0.001 + position.x) * 0.005;
            vec2 fUV2 = (surfacePoint.xz + incident.xz * 0.1) * 0.05 + m_Time * 0.1 * m_WindDirection
                    + sin(m_Time * 0.001 + position.z) * 0.005;
            if (m_MaxAmplitude - m_FoamExistence.z > 0.0001) {
                foam = ((texture2D(m_FoamMap, fUV1) + texture2D(m_FoamMap, fUV2))
                        * m_FoamIntensity * m_FoamIntensity * 0.3
                        * saturate((level - (m_WaterHeight + m_FoamExistence.z))
                                / (m_MaxAmplitude - m_FoamExistence.z))).rgb;
            }
            foam *= m_LightColor.rgb * (0.15 + 0.85 * sunUp) * overheadRelief;
        #endif

        vec3 surfaceColor = mix(transmitted, tirColor, fresnelTIR) + sunGlitter + foam * 0.60;

        // Spectral Beer-Lambert attenuation along the camera-to-surface water path.
        float fogRange = max(m_UnderWaterFogDistance, 50.0);
        float opticalDist = cameraDepth / (fogRange * 0.36);
        vec3 pathTrans = exp(-opticalDist * vec3(1.55, 1.0, 0.82) * (0.55 + 2.8 * m_WaterTransparency));
        color = mix(m_DeepWaterColor.rgb, surfaceColor, pathTrans);
    } else {
        #ifdef ENABLE_CAUSTICS
            vec3 causticLight = evaluateUnifiedCaustics(
                    position, sceneNormal, eyeVec, pixelSpan, m_WaterHeight, wind, crossWind);
            // Modulate surface albedo while adding a subtle wet-hull micro-sheen so focused sunbeams
            // read clearly even on dark anechoic hull tiles without lifting shaded troughs.
            color = color2 * (vec3(1.0) + causticLight) + causticLight * 0.032;
        #else
            color = color2;
        #endif

        float fogDepth = (2.0 * m_FrustumNearFar.x) / (m_FrustumNearFar.y + m_FrustumNearFar.x - sceneDepth * (m_FrustumNearFar.y - m_FrustumNearFar.x));
        float fogIntensity = 18.0 * m_WaterTransparency;
        fogFactor = exp2(-fogIntensity * fogIntensity * fogDepth * fogDepth * LOG2);
        fogFactor = clamp(fogFactor, 0.0, 1.0);
        color = mix(m_DeepWaterColor.rgb, color, fogFactor);
    }

    return vec4(max(color, vec3(0.0)), 1.0);
}


// NOTE: This will be called even for single-sampling
vec4 main_multiSample(int sampleNum){
    // If we are underwater let's call the underwater function
    if(m_WaterHeight >= m_CameraPosition.y){
        #ifdef ENABLE_AREA      
            if(isOverExtent(m_CameraPosition, m_Center, m_Radius)){            
                return fetchTextureSample(m_Texture, texCoord, sampleNum);
            }   
        #endif
        return underWater(sampleNum);
    }

    float sceneDepth = fetchTextureSample(m_DepthTexture, texCoord, sampleNum).r;
    vec3 color2 = fetchTextureSample(m_Texture, texCoord, sampleNum).rgb;

    vec3 color = color2;
    vec3 position = getPosition(sceneDepth, texCoord);
    // Screen-space derivatives for above-water shallow seabed/hull caustics (taken in uniform flow).
    vec3 dpdxAbove = dFdx(position);
    vec3 dpdyAbove = dFdy(position);
    vec3 sceneNormalAbove = cross(dpdxAbove * 64.0, dpdyAbove * 64.0);
    float pixelSpanAbove = max(length(dpdxAbove.xz), length(dpdyAbove.xz));

    #ifdef ENABLE_AREA               
        if(isOverExtent(position, m_Center, m_Radius)){         
            return vec4(color2, 1.0);
        }
    #endif

    float level = m_WaterHeight;
    
    float isAtFarPlane = step(0.99998, sceneDepth);
    //#ifndef ENABLE_RIPPLES
    // This optimization won't work on NVIDIA cards if ripples are enabled
    if(position.y > level + m_MaxAmplitude + isAtFarPlane * 100.0){

        return vec4(color2, 1.0);
    }
    //#endif

    vec3 eyeVec = position - m_CameraPosition;    
    float cameraDepth = m_CameraPosition.y - position.y;

    // Find intersection with water surface
    vec3 eyeVecNorm = normalize(eyeVec);
    float t = (level - m_CameraPosition.y) / eyeVecNorm.y;
    vec3 surfacePoint = m_CameraPosition + eyeVecNorm * t;

    vec2 texC = vec2(0.0);
    int samples = 1;
    #ifdef ENABLE_HQ_SHORELINE
        samples = 10;
    #endif

    float biasFactor = 1.0 / float(samples);
    for (int i = 0; i < samples; i++){
        texC = (surfacePoint.xz + eyeVecNorm.xz * biasFactor) * scale + m_Time * 0.03 * m_WindDirection;

        float bias = texture2D(m_HeightMap, texC).r;

        bias *= biasFactor;
        level += bias * m_MaxAmplitude;
        t = (level - m_CameraPosition.y) / eyeVecNorm.y;
        surfacePoint = m_CameraPosition + eyeVecNorm * t;
    }

    float depth = length(position - surfacePoint);
    float depth2 = surfacePoint.y - position.y;

    // XXX: HACK ALERT: Increase water depth to infinity if at far plane
    // Prevents "foam on horizon" issue
    // For best results, replace the "100.0" below with the
    // highest value in the m_ColorExtinction vec3
    depth  += isAtFarPlane * 100.0;
    depth2 += isAtFarPlane * 100.0;

    eyeVecNorm = normalize(m_CameraPosition - surfacePoint);

    #if __VERSION__ >= 130
        // Find normal of water surface
        float normal1 = textureOffset(m_HeightMap, texC, ivec2(-1.0,  0.0)).r;
        float normal2 = textureOffset(m_HeightMap, texC, ivec2( 1.0,  0.0)).r;
        float normal3 = textureOffset(m_HeightMap, texC, ivec2( 0.0, -1.0)).r;
        float normal4 = textureOffset(m_HeightMap, texC, ivec2( 0.0,  1.0)).r;
    #else
        // Find normal of water surface
        float normal1 = texture2D(m_HeightMap, (texC + vec2(-1.0, 0.0) / 256.0)).r;
        float normal2 = texture2D(m_HeightMap, (texC + vec2(1.0, 0.0) / 256.0)).r;
        float normal3 = texture2D(m_HeightMap, (texC + vec2(0.0, -1.0) / 256.0)).r;
        float normal4 = texture2D(m_HeightMap, (texC + vec2(0.0, 1.0) / 256.0)).r;
    #endif

    vec3 myNormal = normalize(vec3((normal1 - normal2) * m_MaxAmplitude,m_NormalScale,(normal3 - normal4) * m_MaxAmplitude));
    vec3 normal = vec3(0.0);

    #ifdef ENABLE_RIPPLES
        texC = surfacePoint.xz * 0.8 + m_WindDirection * m_Time* 1.6;
        mat3 tangentFrame = computeTangentFrame(myNormal, eyeVecNorm, texC);
        vec3 normal0a = normalize(tangentFrame*(2.0 * texture2D(m_NormalMap, texC).xyz - 1.0));

        texC = surfacePoint.xz * 0.4 + m_WindDirection * m_Time* 0.8;
        tangentFrame = computeTangentFrame(myNormal, eyeVecNorm, texC);
        vec3 normal1a = normalize(tangentFrame*(2.0 * texture2D(m_NormalMap, texC).xyz - 1.0));

        texC = surfacePoint.xz * 0.2 + m_WindDirection * m_Time * 0.4;
        tangentFrame = computeTangentFrame(myNormal, eyeVecNorm, texC);
        vec3 normal2a = normalize(tangentFrame*(2.0 * texture2D(m_NormalMap, texC).xyz - 1.0));

        texC = surfacePoint.xz * 0.1 + m_WindDirection * m_Time * 0.2;
        tangentFrame = computeTangentFrame(myNormal, eyeVecNorm, texC);
        vec3 normal3a = normalize(tangentFrame*(2.0 * texture2D(m_NormalMap, texC).xyz - 1.0));

        normal = normalize(normal0a * normalModifier.x + normal1a * normalModifier.y +normal2a * normalModifier.z + normal3a * normalModifier.w);

         #if  __VERSION__ >= 130 && !defined GL_ES
            // XXX: Here's another way to fix the terrain edge issue,
            // But it requires GLSL 1.3 and still looks kinda incorrect
            // around edges
            normal = isnan(normal.x) ? myNormal : normal;
        #else
            // To make the shader 1.2 compatible we use a trick :
            // we clamp the x value of the normal and compare it to it's former value instead of using isnan.
            normal = clamp(normal.x,0.0,1.0)!=normal.x ? myNormal : normal;
        #endif

    #else
        normal = myNormal;
    #endif

    vec3 refraction = color2;
    vec3 causticPos = position;
    #ifdef ENABLE_REFRACTION
        texC = texCoord.xy;
        texC += sin(m_Time * 1.8 + 3.0 * abs(position.y)) * (refractionScale * min(depth2, 1.0));
        texC = clamp(texC, vec2(0.0), vec2(0.999));
        float refrDepth = fetchTextureSample(m_DepthTexture, texC, sampleNum).r;
        vec3 refrPos = getPosition(refrDepth, texC);
        if (refrDepth < 0.99998 && refrPos.y <= level + 0.05) {
            refraction = fetchTextureSample(m_Texture, texC, sampleNum).rgb;
            causticPos = refrPos;
        }
    #endif
    #ifdef ENABLE_CAUSTICS
        if (isAtFarPlane < 0.5 && depth2 > 0.0) {
            vec2 windAbove = length(m_WindDirection) > 0.001 ? normalize(m_WindDirection) : vec2(0.0, -1.0);
            vec2 crossWindAbove = vec2(-windAbove.y, windAbove.x);
            vec3 aboveCaustics = evaluateUnifiedCaustics(
                    causticPos, sceneNormalAbove, eyeVec, pixelSpanAbove, m_WaterHeight, windAbove, crossWindAbove);
            refraction = refraction * (vec3(1.0) + aboveCaustics * 1.28) + aboveCaustics * 0.036;
        }
    #endif
    vec3 waterPosition = surfacePoint.xyz;
    waterPosition.y -= (level - m_WaterHeight);
    vec4 texCoordProj = m_TextureProjMatrix * vec4(waterPosition, 1.0);

    texCoordProj.x = texCoordProj.x + m_ReflectionDisplace * normal.x;
    texCoordProj.z = texCoordProj.z + m_ReflectionDisplace * normal.z;
    texCoordProj /= texCoordProj.w;
    texCoordProj.y = 1.0 - texCoordProj.y;

    vec3 reflection = texture2D(m_ReflectionMap, texCoordProj.xy).rgb;

    float fresnel = fresnelTerm(normal, eyeVecNorm);

    float depthN = depth * m_WaterTransparency;
    float waterCol = saturate(length(m_LightColor.rgb) / m_SunScale);
    refraction = mix(mix(refraction, m_WaterColor.rgb * waterCol, saturate(depthN / visibility)),
        m_DeepWaterColor.rgb * waterCol, saturate(depth2 / m_ColorExtinction));


    vec3 foam = vec3(0.0);
    #ifdef ENABLE_FOAM
        texC = (surfacePoint.xz + eyeVecNorm.xz * 0.1) * 0.05 + m_Time * 0.05 * m_WindDirection + sin(m_Time * 0.001 + position.x) * 0.005;
        vec2 texCoord2 = (surfacePoint.xz + eyeVecNorm.xz * 0.1) * 0.05 + m_Time * 0.1 * m_WindDirection + sin(m_Time * 0.001 + position.z) * 0.005;

        vec4 foam1 = texture2D(m_FoamMap, texC);
        vec4 foam2 = texture2D(m_FoamMap, texCoord2);

        if(depth2 < m_FoamExistence.x){
            foam = (foam1.r + foam2).rgb * vec3(m_FoamIntensity);
        }else if(depth2 < m_FoamExistence.y){
            foam = mix((foam1 + foam2) * m_FoamIntensity , vec4(0.0),
                (depth2 - m_FoamExistence.x) / (m_FoamExistence.y - m_FoamExistence.x)).rgb;
        }

        
        if(m_MaxAmplitude - m_FoamExistence.z> 0.0001){
            foam += ((foam1 + foam2) * m_FoamIntensity  * m_FoamIntensity * 0.3 *
               saturate((level - (m_WaterHeight + m_FoamExistence.z)) / (m_MaxAmplitude - m_FoamExistence.z))).rgb;
        }
        foam *= m_LightColor.rgb;
    #endif

    vec3 specular = vec3(0.0);
    #ifdef ENABLE_SPECULAR
        vec3 lightDir=normalize(m_LightDir);
        vec3 mirrorEye = (2.0 * dot(eyeVecNorm, normal) * normal - eyeVecNorm);
        float dotSpec = saturate(dot(mirrorEye.xyz, -lightDir) * 0.5 + 0.5);
        specular = vec3((1.0 - fresnel) * saturate(-lightDir.y) * ((pow(dotSpec, 512.0)) * (m_Shininess * 1.8 + 0.2)));
        specular += specular * 25.0 * saturate(m_Shininess - 0.05);
        //foam does not shine
        specular=specular * m_LightColor.rgb - (5.0 * foam);
    #endif

    color = mix(refraction, reflection, fresnel);
    color = mix(refraction, color, saturate(depth * m_ShoreHardness));
    color = saturate(color + max(specular, foam ));
    color = mix(refraction, color, saturate(depth* m_FoamHardness));


    // XXX: HACK ALERT:
    // We trick the GeForces to think they have
    // to calculate the derivatives for all these pixels by using step()!
    // That way we won't get pixels around the edges of the terrain,
    // Where the derivatives are undefined
    return vec4(mix(color, color2, step(level, position.y)), 1.0);
}

void main(){
    setGlobals();
    #ifdef RESOLVE_MS
        vec4 color = vec4(0.0);
        for (int i = 0; i < m_NumSamples; i++){
            color += main_multiSample(i);
        }
        gl_FragColor = color / float(m_NumSamples);
    #else
        gl_FragColor = main_multiSample(0);
    #endif
}
