#import "Common/ShaderLib/GLSLCompat.glsllib"

uniform sampler2D m_WaveLensMap;
#ifdef HAS_TERRAIN_MAP
uniform sampler2D m_TerrainHeightMap;
uniform vec4 m_TerrainBounds;
#endif
#ifdef HAS_OCEAN_CASCADES
uniform sampler2D m_WaveCascade0;
uniform sampler2D m_WaveCascade1;
uniform vec3 m_CascadePatchSizes;
#endif

uniform float m_Time;
uniform float m_WaterHeight;
uniform float m_MaxAmplitude;
uniform vec2 m_WindDirection;
uniform vec3 m_LightDir;
uniform vec4 m_LightColor;
uniform vec4 m_WaterColor;
uniform float m_WaterDensity;
uniform float m_FogDensity;
uniform float m_Intensity;

#ifdef HAS_HULL_OCCLUDERS
const int MAX_HULLS = 8;
uniform int m_HullCount;
uniform vec4 m_HullCenters[8];
uniform vec4 m_HullAxes[8];
#endif

varying vec2 vQuadUV;
varying vec3 vMoteWorld;
varying vec3 vToCamDir;
varying float vCamDist;
varying float vPhase;
varying float vKind;
varying float vBokehMix;
varying float vEdgeFade;

const float TERRAIN_MIN_ELEV = -200.0;
const float TERRAIN_ELEV_SPAN = 280.0;

float saturate(in float v) {
    return clamp(v, 0.0, 1.0);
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
    float upperVis = 1.0 - smoothstep(upperPos.y + 0.25, upperPos.y + 2.6, sampleTerrainElevation(upperPos.xz));

    vec3 lowerPos = samplePos + towardSun * (0.28 * toSurface);
    float lowerVis = 1.0 - smoothstep(lowerPos.y + 0.25, lowerPos.y + 2.6, sampleTerrainElevation(lowerPos.xz));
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
    float rawShadow = 1.0 - smoothstep(radius * 0.48, outerR, sqrt(distSq));
    return 1.0 - 0.96 * rawShadow * smoothstep(radius * 0.55, radius * 1.35, u) * exp(-u / 85.0);
}
#endif

void main() {
    float r2 = dot(vQuadUV, vQuadUV);
    if (r2 > 1.0) {
        discard;
    }

    float depth = m_WaterHeight - vMoteWorld.y;
    if (depth <= 0.02) {
        discard;
    }

    #ifdef HAS_TERRAIN_MAP
    if (vMoteWorld.y < sampleTerrainElevation(vMoteWorld.xz) + 0.20) {
        discard;
    }
    #endif

    vec3 airLight = normalize(m_LightDir);
    float sunElev = max(0.0, -airLight.y);
    vec3 sunUnderWater = normalize(refract(airLight, vec3(0.0, 1.0, 0.0), 1.0 / 1.333));
    vec3 towardSun = -sunUnderWater;
    vec2 wind = length(m_WindDirection) > 0.001 ? normalize(m_WindDirection) : vec2(0.0, -1.0);
    vec2 crossWind = vec2(-wind.y, wind.x);

    float r = sqrt(r2);
    float fog = vCamDist * m_FogDensity;
    vec3 camTrans = exp(-vCamDist * m_WaterDensity * vec3(1.35, 1.0, 0.80)) * exp(-fog * fog);

    if (vKind >= 1.5) {
        // Surface-plunge bubble rush: mostly pinpoint micro-bubbles + wobbling translucent air bells
        // with an asymmetric sunlit upper crescent (never uniform opaque white rings).
        float bellFactor = pow(fract(vPhase * 13.71), 3.4);
        vec2 wobUV = vQuadUV;
        wobUV.y *= 1.0 + 0.22 * bellFactor * (1.0 + 0.35 * sin(m_Time * 10.5 + vPhase * 18.0));
        float rw2 = dot(wobUV, wobUV);
        if (rw2 > 1.0) {
            discard;
        }
        float rw = sqrt(rw2);
        vec2 unitUV = wobUV / max(rw, 0.001);

        float microPoint = exp(-rw2 * 6.2) * 1.15;
        float hairlineRim = smoothstep(0.68, 0.90, rw) * (1.0 - smoothstep(0.90, 1.0, rw)) * 0.34;
        float topCrescent = pow(saturate(dot(unitUV, vec2(-0.26, 0.965))), 5.5)
                * smoothstep(0.32, 0.84, rw) * (1.0 - smoothstep(0.86, 1.0, rw)) * 2.25;
        float bottomCaustic = pow(saturate(dot(unitUV, vec2(0.24, -0.97))), 9.0)
                * smoothstep(0.45, 0.86, rw) * (1.0 - smoothstep(0.88, 1.0, rw)) * 0.85;
        float airBell = 0.03 * (1.0 - rw2) + hairlineRim + topCrescent + bottomCaustic;

        float bubbleShape = mix(microPoint, airBell, smoothstep(0.08, 0.45, bellFactor));
        bubbleShape = mix(bubbleShape, bubbleShape * 0.45, vBokehMix);
        float sunLift = 0.25 + 0.75 * smoothstep(0.0, 0.35, sunElev);
        vec3 bubbleCol = (m_WaterColor.rgb * 0.85 + vec3(0.55, 0.84, 0.96)) * m_LightColor.rgb
                * (bubbleShape * sunLift * 0.95) * camTrans;
        gl_FragColor = vec4(bubbleCol, saturate(vEdgeFade * 0.52));
        return;
    }

    // 1. Direct sun visibility (island cliffs, underwater ridges, submarine/ship hulls).
    float occlusion = step(0.003, sunElev);
    #ifdef HAS_TERRAIN_MAP
    if (occlusion > 0.01) {
        occlusion *= terrainSunVisibility(vMoteWorld, towardSun, depth);
    }
    #endif
    #ifdef HAS_HULL_OCCLUDERS
    if (m_HullCount > 0 && occlusion > 0.01) {
        for (int h = 0; h < MAX_HULLS; h++) {
            if (h >= m_HullCount) {
                break;
            }
            occlusion *= hullShadowFactor(vMoteWorld, towardSun, m_HullCenters[h], m_HullAxes[h]);
        }
    }
    #endif

    // 2. Evaluate exact live TMA wave-slope sweeping beam focus at this 3D mote's position.
    float tightBeam = 0.0;
    vec3 prismTint = vec3(1.0);
    if (occlusion > 0.005 && depth < 190.0) {
        vec3 rayDir1 = normalize(sunUnderWater
                + vec3(wind.x * 0.044 + crossWind.x * 0.018, 0.0, wind.y * 0.044 + crossWind.y * 0.018));
        vec3 rayDir2 = normalize(sunUnderWater
                + vec3(-wind.x * 0.032 + crossWind.x * 0.042, 0.0, -wind.y * 0.032 + crossWind.y * 0.042));
        vec2 drift2Dir = normalize(wind * 0.72 + crossWind * 0.69);
        vec2 drift3Dir = normalize(wind * 0.76 - crossWind * 0.65);

        vec2 surf0 = vMoteWorld.xz - (depth / (-sunUnderWater.y)) * sunUnderWater.xz;
        vec2 surf1 = vMoteWorld.xz - (depth / (-rayDir1.y)) * rayDir1.xz;
        vec2 surf2 = vMoteWorld.xz - (depth / (-rayDir2.y)) * rayDir2.xz;

        vec2 tiltShift = vec2(0.0);
        float liveFocusBoost = 1.0;
        #ifdef HAS_OCEAN_CASCADES
            float ampScale = clamp(m_MaxAmplitude / 0.45, 0.25, 2.5);
            vec4 c0 = texture2D(m_WaveCascade0, surf0 / m_CascadePatchSizes.x);
            vec4 c1 = texture2D(m_WaveCascade1, surf0 / m_CascadePatchSizes.y);
            vec2 waveSlope = (c0.xy * 1.15 + c1.xy * 0.78) * ampScale;
            float crestLens = (c0.w * 0.42 + c1.w * 0.70) * ampScale;
            float pivotLever = 36.0 * (1.0 - exp(-depth / 36.0));
            tiltShift = -waveSlope * (pivotLever * 0.85);
            liveFocusBoost = clamp(1.0 + 0.56 * crestLens, 0.50, 1.92);
        #endif

        vec2 s0 = surf0 + tiltShift;
        vec2 s1 = surf1 + tiltShift * 0.92;
        vec2 s2 = surf2 + tiltShift * 1.08;

        float fine1 = texture2D(m_WaveLensMap, s0 * (1.0 / 28.0) + wind * (m_Time * 0.068)).r;
        float fine2 = texture2D(m_WaveLensMap,
                vec2(s1.x * 0.86 - s1.y * 0.50, s1.x * 0.50 + s1.y * 0.86) * (1.0 / 34.0)
                        + drift2Dir * (m_Time * 0.054)).r;
        float mid1 = texture2D(m_WaveLensMap, s1 * (1.0 / 70.0) + wind * (m_Time * 0.045)).g;
        float mid2 = texture2D(m_WaveLensMap,
                vec2(s2.x * 0.92 + s2.y * 0.39, -s2.x * 0.39 + s2.y * 0.92) * (1.0 / 86.0)
                        + drift3Dir * (m_Time * 0.036)).g;
        float swell1 = texture2D(m_WaveLensMap, s1 * (1.0 / 178.0) + wind * (m_Time * 0.024)).b;
        float swell2 = texture2D(m_WaveLensMap, s2 * (1.0 / 218.0) + drift2Dir * (m_Time * 0.019)).b;

        float fineShafts = 0.30 * (fine1 + fine2) + 1.45 * fine1 * fine2;
        float midShafts = 0.28 * (mid1 + mid2) + 1.50 * mid1 * mid2;
        float swellShafts = 0.34 * (swell1 + swell2) + 1.24 * swell1 * swell2;

        float fineWeight = exp(-depth / 32.0);
        float midWeight = smoothstep(0.5, 4.8, depth) * exp(-depth / 102.0);
        float swellWeight = smoothstep(3.5, 24.0, depth) * exp(-depth / 198.0);
        float structuredMid = midShafts * mix(1.0, 0.46 + 1.12 * fineShafts, fineWeight);

        float normWeight = max(0.44 * fineWeight + 1.12 * midWeight + 0.68 * swellWeight, 0.001);
        float normalized = (fineShafts * (0.44 * fineWeight)
                + structuredMid * (1.12 * midWeight)
                + swellShafts * (0.68 * swellWeight)) / normWeight;

        // Steep threshold: completely invisible in dark lanes (< 0.34), igniting only inside tight beams
        // in the upper caustic-focusing photic zone (tapering smoothly into calm deep water).
        float gated = saturate((normalized - 0.34) / 0.44);
        float pencilBoost = 1.0 + 1.05 * pow(max(0.0, fine1 * fine2 - 0.15), 1.35) * fineWeight;
        float causticFocusZone = exp(-depth / 36.0);
        tightBeam = occlusion * pow(gated, 2.35) * liveFocusBoost * pencilBoost * causticFocusZone;

        // Subtle warm-gold to cyan prismatic sparkle shift across mote phases in shallow beams.
        float prismShift = sin(vPhase * 18.85 + normalized * 6.0) * exp(-depth / 30.0);
        prismTint = vec3(1.0 + 0.26 * prismShift, 1.0 + 0.05 * prismShift, 1.0 - 0.20 * prismShift);
    }

    // 3. Tumbling micro-facet specular twinkle + Fournier-Forand / Mie forward scattering.
    float tumbleRate = 1.35 + 1.9 * fract(vPhase * 7.13);
    float tA = m_Time * tumbleRate + vPhase * 6.2831853;
    float tB = m_Time * (0.85 * tumbleRate) + vPhase * 15.70796;
    vec3 facetNormal = normalize(vec3(sin(tA) * cos(tB), 0.55 + 0.45 * sin(tB), cos(tA) * cos(tB)));
    vec3 halfVec = normalize(vToCamDir + towardSun);
    float facetGlint = pow(max(0.0, dot(facetNormal, halfVec)), 7.0) * 5.4;

    float cosScatter = dot(-vToCamDir, towardSun);
    float mieForward = 0.42 + 1.65 * pow(saturate(0.5 + 0.5 * cosScatter), 4.2);

    float sunPath = depth / max(towardSun.y, 0.22);
    vec3 spectralSun = exp(-sunPath / vec3(18.0, 92.0, 175.0)) * sunElev;
    float distAtten = 1.0 / (1.0 + 0.014 * vCamDist * vCamDist);

    // Direct Tyndall glitter inside tight beams + subtle near-camera out-of-focus bokeh motes.
    float beamSparkle = tightBeam * (0.62 * mieForward + facetGlint * (0.45 + 0.55 * mieForward)) * 5.8 * distAtten;
    float ambientBokeh = vBokehMix * (0.024 * exp(-depth / 65.0) + 0.24 * tightBeam);
    if (beamSparkle + ambientBokeh <= 0.0015) {
        discard;
    }

    // Crisp Airy glint + silky micro-halo for mid-range specks; soft ring-edged disc for near bokeh.
    float airyPoint = exp(-r2 * 7.0) + 0.28 * exp(-r2 * 2.0) * (1.0 - r2);
    float bokehDisc = (0.34 + 0.66 * smoothstep(0.38, 0.86, r)) * (1.0 - smoothstep(0.82, 1.0, r));
    float psf = mix(airyPoint, bokehDisc * 0.38, vBokehMix);

    vec3 scatterBase = mix(vec3(1.0), normalize(m_WaterColor.rgb + vec3(0.08, 0.28, 0.36)) * 1.65, 0.42);
    vec3 beamColor = m_LightColor.rgb * scatterBase * prismTint * spectralSun * beamSparkle;
    vec3 ambientColor = (m_WaterColor.rgb * 1.4 + vec3(0.03, 0.09, 0.16)) * ambientBokeh;

    vec3 finalRGB = (beamColor + ambientColor) * psf * camTrans * m_Intensity;
    gl_FragColor = vec4(max(finalRGB, vec3(0.0)), saturate(vEdgeFade));
}
