#import "Common/ShaderLib/GLSLCompat.glsllib"
#import "Common/ShaderLib/MultiSample.glsllib"

// Volumetric underwater godrays (Tessendorf wave-lens + Fournier-Forand / TTHG seawater volume):
// - Multi-depth flux-conserving wave-refraction caustics (short ripples focus in metres, wind waves
//   at mid-depth, long swells deep into the photic zone), aligned with CausticWater.frag.
// - Tessendorf per-sample optical bookkeeping: collimated beam extinction c(lambda) along the sun
//   entry path, Two-Term Henyey-Greenstein (Fournier-Forand stand-in) scattering at the sample, and
//   gentler diffuse attenuation K_d(lambda) < c(lambda) back to the camera so mid-range shafts do
//   not over-darken, layered over a smooth depth-decaying downwelling irradiance veil.

uniform DEPTHTEXTURE m_DepthTexture;
uniform sampler2D m_WaveLensMap;
uniform sampler2D m_HeightMap;
#ifdef HAS_TERRAIN_MAP
uniform sampler2D m_TerrainHeightMap;
uniform vec4 m_TerrainBounds; // (originX, minZ, invWidth, invDepth) in jME world coordinates
#endif
#ifdef HAS_OCEAN_CASCADES
uniform sampler2D m_WaveCascade0;
uniform sampler2D m_WaveCascade1;
uniform sampler2D m_WaveCascade2;
uniform vec3 m_CascadePatchSizes;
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
const float MAX_MARCH_DISTANCE = 132.0;
const float MAX_SUNLIT_DEPTH = 265.0;
const float DEPTH_ENCODE_RANGE = 500.0;
const float TERRAIN_MIN_ELEV = -200.0;
const float TERRAIN_ELEV_SPAN = 280.0;
const float PI = 3.14159265;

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
    float islandVis = 1.0 - smoothstep(m_WaterHeight - 0.8, m_WaterHeight + 2.2, surfElev);

    vec3 upperPos = samplePos + towardSun * (0.65 * toSurface);
    float upperElev = sampleTerrainElevation(upperPos.xz);
    float upperVis = 1.0 - smoothstep(upperPos.y + 0.25, upperPos.y + 2.6, upperElev);

    vec3 lowerPos = samplePos + towardSun * (0.28 * toSurface);
    float lowerElev = sampleTerrainElevation(lowerPos.xz);
    float lowerVis = 1.0 - smoothstep(lowerPos.y + 0.25, lowerPos.y + 2.6, lowerElev);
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

vec3 evaluateWaveShafts(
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

    // Live dispersive TMA FFT wave-slope refraction & crest-lens focusing:
    // Tilting surface swells and wind waves pivot the underwater ray angle about z = 0 so shafts
    // sweep, fan, and cross fluidly as real waves pass overhead, while positive Jacobian crest
    // convergence (-div D in .w) flares individual bundles as wave crests focus sunlight.
    vec2 tiltShift = vec2(0.0);
    float liveFocusBoost = 1.0;
    #ifdef HAS_OCEAN_CASCADES
        float ampScale = clamp(m_MaxAmplitude / 0.45, 0.25, 2.5);
        vec4 c0 = texture2D(m_WaveCascade0, surf0 / m_CascadePatchSizes.x);
        vec4 c1 = texture2D(m_WaveCascade1, surf0 / m_CascadePatchSizes.y);
        float w1 = exp(-stepSpan / 7.5);
        vec2 waveSlope = (c0.xy * 1.15 + c1.xy * 0.78 * w1) * ampScale;
        float crestLens = (c0.w * 0.42 + c1.w * 0.70 * w1) * ampScale;

        if (depth < 40.0 && stepSpan < 2.8) {
            float w2 = exp(-stepSpan / 1.5) * (1.0 - depth / 40.0);
            vec4 c2 = texture2D(m_WaveCascade2, surf0 / m_CascadePatchSizes.z);
            waveSlope += c2.xy * (0.30 * w2 * ampScale);
            crestLens += c2.w * (0.40 * w2 * ampScale);
        }

        // Depth lever pinned to 0 right at the wave surface so rays hinge directly from wave crests.
        float pivotLever = 36.0 * (1.0 - exp(-depth / 36.0));
        tiltShift = -waveSlope * (pivotLever * 0.85);
        liveFocusBoost = clamp(1.0 + 0.56 * crestLens, 0.50, 1.92);
    #endif

    vec2 s0 = surf0 + tiltShift;
    vec2 s1 = surf1 + tiltShift * 0.92;
    vec2 s2 = surf2 + tiltShift * 1.08;

    vec2 drift2Dir = normalize(wind * 0.72 + crossWind * 0.69);
    vec2 drift3Dir = normalize(wind * 0.76 - crossWind * 0.65);
    float wavePhase = m_Time;

    // Channel R: shallow-focusing capillary/chop pencil shafts (~1-32 m), crossing & scissoring.
    vec2 fineUV1 = s0 * (1.0 / 28.0) + wind * (wavePhase * 0.068);
    vec2 fineUV2 = vec2(s1.x * 0.86 - s1.y * 0.50, s1.x * 0.50 + s1.y * 0.86) * (1.0 / 34.0)
            + drift2Dir * (wavePhase * 0.054);
    float fine1 = texture2D(m_WaveLensMap, fineUV1).r;
    float fine2 = texture2D(m_WaveLensMap, fineUV2).r;
    float fineShafts = 0.30 * (fine1 + fine2) + 1.45 * fine1 * fine2;

    // Channel G: mid-depth wind-wave curtains (~3-105 m), hero shafts sweeping across hulls & cliffs.
    vec2 midUV1 = s1 * (1.0 / 70.0) + wind * (wavePhase * 0.045);
    vec2 midUV2 = vec2(s2.x * 0.92 + s2.y * 0.39, -s2.x * 0.39 + s2.y * 0.92) * (1.0 / 86.0)
            + drift3Dir * (wavePhase * 0.036);
    float mid1 = texture2D(m_WaveLensMap, midUV1).g;
    float mid2 = texture2D(m_WaveLensMap, midUV2).g;
    float midShafts = 0.28 * (mid1 + mid2) + 1.50 * mid1 * mid2;

    // Channel B: long TMA swell cathedral beams (~14-225 m).
    vec2 swellUV1 = s1 * (1.0 / 178.0) + wind * (wavePhase * 0.024);
    vec2 swellUV2 = s2 * (1.0 / 218.0) + drift2Dir * (wavePhase * 0.019);
    float swell1 = texture2D(m_WaveLensMap, swellUV1).b;
    float swell2 = texture2D(m_WaveLensMap, swellUV2).b;
    float swellShafts = 0.34 * (swell1 + swell2) + 1.24 * swell1 * swell2;

    float nyquistFine = exp(-stepSpan / 2.1);
    float nyquistPencil = exp(-stepSpan / 0.78);
    float nyquistMid = exp(-stepSpan / 9.5);
    // Multi-depth focal envelopes: short ripples focus within metres, long swells focus much deeper.
    float fineWeight = exp(-depth / 32.0) * nyquistFine;
    float pencilWeight = exp(-depth / 30.0) * nyquistPencil;
    float midWeight = smoothstep(0.5, 4.8, depth) * exp(-depth / 102.0) * nyquistMid;
    float swellWeight = smoothstep(3.5, 24.0, depth) * exp(-depth / 198.0);

    float fineModulation = mix(1.0, 0.46 + 1.12 * fineShafts, fineWeight);
    float structuredMid = midShafts * fineModulation;

    float raw = fineShafts * (0.44 * fineWeight)
            + structuredMid * (1.12 * midWeight)
            + swellShafts * (0.68 * swellWeight);
    float normWeight = max(0.44 * fineWeight + 1.12 * midWeight + 0.68 * swellWeight, 0.001);
    float normalized = raw / normWeight;

    // Sculpt distinct curtains with deep ocean shadow gaps + Nyquist-filtered fine pencil streaks inside.
    float contrasted = max(0.0, normalized - 0.245);
    float curtain = pow(contrasted, 1.78) * 3.35;
    float pencilG = pow(max(0.0, fine1 * fine2 - 0.14), 1.50) * 3.2 * pencilWeight;
    vec3 pencilRGB = vec3(pencilG);

    // Subtle prismatic dispersion along razor-sharp shallow ray rims (< 26 m).
    if (depth < 26.0 && stepSpan < 1.5) {
        vec2 dispDir = length(sunUnderWater.xz) > 0.001 ? normalize(sunUnderWater.xz) : wind;
        float dispMeters = min(depth, 16.0) * (0.015 + 0.022 * length(sunUnderWater.xz))
                * (1.0 - depth / 26.0) * (1.0 - stepSpan / 1.5);
        vec2 dFine = dispDir * (dispMeters * (1.0 / 28.0));
        float fine1R = texture2D(m_WaveLensMap, fineUV1 - dFine).r;
        float fine1B = texture2D(m_WaveLensMap, fineUV1 + dFine).r;
        pencilRGB.r = pow(max(0.0, fine1R * fine2 - 0.14), 1.50) * 3.2 * pencilWeight;
        pencilRGB.b = pow(max(0.0, fine1B * fine2 - 0.14), 1.50) * 3.2 * pencilWeight;
    }

    vec3 focused = (vec3(curtain) * (vec3(1.0) + 0.55 * pencilRGB) + pencilRGB * 0.18) * liveFocusBoost;

    // Refracted wave rays require ~1.2-2.8 m propagation below z = 0 to converge into caustic bundles.
    float surfaceFocusRamp = smoothstep(0.15, 2.8, depth);
    vec3 shaped = mix(vec3(0.20 * liveFocusBoost), focused, surfaceFocusRamp);

    float dispersal = (0.78 + 0.34 * fineWeight) * exp(-depth / 210.0)
            * smoothstep(MAX_SUNLIT_DEPTH, MAX_SUNLIT_DEPTH - 45.0, depth);
    return shaped * dispersal;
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
        float tSurface = max(0.0, (m_WaterHeight - m_CameraPosition.y) / viewDir.y);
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

    // Two-Term Henyey-Greenstein approximation to the Fournier-Forand seawater phase function
    // (Haltrin 2002): asymmetric forward hydrosol lobe (g1 = 0.82) + molecular backscatter (g2 = -0.28).
    float cosTheta = dot(viewDir, towardSun);
    const float g1 = 0.82;
    const float g2 = -0.28;
    float denom1 = max(1.0 + g1 * g1 - 2.0 * g1 * cosTheta, 0.045);
    float denom2 = max(1.0 + g2 * g2 - 2.0 * g2 * cosTheta, 0.10);
    float hgForward = (1.0 - g1 * g1) / (4.0 * PI * pow(denom1, 1.5));
    float hgBack = (1.0 - g2 * g2) / (4.0 * PI * pow(denom2, 1.5));

    // Smoothly enable extra circumsolar forward boost only inside steep upward Snell's-window cones
    // (C^1 continuous everywhere across viewDir.y == 0 with zero horizon step!).
    float snellConeBoost = smoothstep(0.18, 0.58, viewDir.y);
    float tthg = 0.84 * min(hgForward, 1.85 + 1.05 * snellConeBoost) + 0.16 * hgBack;
    float phase = 0.34 + 0.60 * tthg;
    float axialCoronaBlend = smoothstep(0.962, 0.996, cosTheta);

    float fresnelEntry = 1.0 - (0.0204 + 0.9796 * pow(1.0 - sunElev, 5.0));
    float horizonFade = smoothstep(0.0, 0.14, sunElev);

    // Tessendorf optical bookkeeping:
    // - Direct collimated beam attenuation c(lambda) along sunPath (Pope & Fry red rapid loss,
    //   cyan-blue deep penetration).
    // - Diffuse attenuation K_d(lambda) < c(lambda) back to camera so scattered shafts stay luminous
    //   without over-darkening mid-range water.
    vec3 beamExtinctionLen = vec3(
            max(m_ColorExtinction.x * 2.4, 10.5),
            max(m_ColorExtinction.y * 5.2, 54.0),
            max(m_ColorExtinction.z * 6.8, 102.0));
    float clarityScale = clamp(0.62 + 2.1 * m_WaterTransparency, 0.48, 2.1)
            * clamp(376.0 / max(m_UnderWaterFogDistance, 80.0), 0.45, 2.4);
    vec3 diffuseCameraK = clarityScale * vec3(1.0 / 52.0, 1.0 / 74.0, 1.0 / 92.0);

    float submergenceFade = smoothstep(m_WaterHeight + m_MaxAmplitude, m_WaterHeight - 0.15, m_CameraPosition.y);

    float jitter = interleavedGradientNoise(gl_FragCoord.xy);
    vec3 accumShafts = vec3(0.0);
    vec3 accumAmbient = vec3(0.0);
    float prevT = 0.0;

    for (int i = 0; i < MARCH_STEPS; i++) {
        float u = (float(i) + jitter) / float(MARCH_STEPS);
        float t = tEnd * (0.28 * u + 0.72 * u * u);
        float nextU = (float(i) + 1.0) / float(MARCH_STEPS);
        float nextT = tEnd * (0.28 * nextU + 0.72 * nextU * nextU);
        float dt = nextT - prevT;
        prevT = nextT;

        vec3 samplePos = m_CameraPosition + viewDir * t;
        float depth = m_WaterHeight - samplePos.y;
        if (depth <= 0.0 || depth >= MAX_SUNLIT_DEPTH) {
            continue;
        }

        float occlusion = 1.0;
        #ifdef HAS_TERRAIN_MAP
        occlusion *= terrainSunVisibility(samplePos, towardSun, depth);
        if (occlusion <= 0.001) {
            continue;
        }
        #endif

        #ifdef HAS_HULL_OCCLUDERS
        if (anyHullOnRay) {
            for (int h = 0; h < MAX_HULLS; h++) {
                if (h >= m_HullCount) {
                    break;
                }
                occlusion *= hullShadowFactor(samplePos, towardSun, m_HullCenters[h], m_HullAxes[h]);
            }
        }
        #endif
        if (occlusion <= 0.001) {
            continue;
        }

        float stepSpan = dt * crossLen;
        vec3 shaft = evaluateWaveShafts(
                samplePos, depth, stepSpan, sunUnderWater, rayDir1, rayDir2, wind, crossWind);
        shaft = mix(shaft, vec3(0.36), axialCoronaBlend * 0.78);

        float sunPath = depth / max(towardSun.y, 0.25);
        vec3 beamTrans = exp(-sunPath / beamExtinctionLen);
        vec3 diffuseDownwelling = exp(-depth / (beamExtinctionLen * 1.45));
        vec3 cameraTrans = exp(-t * diffuseCameraK);

        float nearRamp = smoothstep(0.4, 3.6, t);
        float farFade = 1.0 - smoothstep(MAX_MARCH_DISTANCE * 0.62, MAX_MARCH_DISTANCE, t);
        float weight = occlusion * nearRamp * farFade * dt;

        // Small-angle forward multiple scattering blurs distant caustic shafts (> 50 m from lens) into
        // smooth ambient downwelling, concentrating shaft contrast in the 2-48 m 3D camera-parallax zone.
        float shaftCoherence = exp(-t / 48.0);
        accumShafts += shaft * shaftCoherence * beamTrans * cameraTrans * weight;
        accumAmbient += diffuseDownwelling * cameraTrans * (weight * (0.0085 + 0.0065 * (1.0 - shaftCoherence)));
    }

    vec3 waterScatterTint = mix(vec3(1.0), normalize(m_WaterColor.rgb + vec3(0.05, 0.21, 0.29)) * 1.55, 0.52);
    vec3 sunRadiance = m_LightColor.rgb * waterScatterTint * (fresnelEntry * horizonFade);

    vec3 volumetric = (accumShafts * (phase * 1.68) + accumAmbient * (0.45 + 0.30 * snellConeBoost))
            * sunRadiance * 0.042;
    vec3 result = volumetric * (submergenceFade * m_Intensity);
    gl_FragColor = vec4(max(result, vec3(0.0)), encodedDepth);
}
