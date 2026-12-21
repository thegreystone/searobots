#import "Common/ShaderLib/GLSLCompat.glsllib"

uniform vec3 g_CameraPosition;

#ifdef HAS_NOISE_VOLUME
uniform sampler3D m_NoiseVolume;
#endif

uniform float m_Age;
uniform float m_Phase;
uniform float m_Glow;
uniform float m_Heat;
uniform float m_Quench;
uniform float m_CoreReach;
uniform float m_RollOffset;
uniform float m_Opacity;
uniform float m_Dissolve;
uniform float m_Collapse;
uniform float m_Froth;
uniform float m_AboveWater;
uniform float m_IsInferno;
uniform float m_IsCore;
uniform float m_IsCavity;
uniform float m_WaterHeight;
uniform vec3 m_LightDir;
uniform vec3 m_AsymDir;
uniform vec4 m_BaseColor;
uniform vec4 m_CoreColor;

#ifdef HAS_MULTI_FRONTS
uniform vec4 m_FrontDirs[8];
#endif
#ifdef HAS_SUB_PULSES
uniform vec4 m_SubPulses[8];
uniform vec4 m_SubParams[8];
#endif

varying vec3 vWorldPos;
varying vec3 vWorldNormal;
varying vec3 vGeomNormal;
varying vec3 vLocalDir;
varying vec3 vLocalPos;
varying vec3 vLocalRayDir;
varying vec3 vWorldUpRow;
varying float vWorldCenterY;
varying float vDisplacement;

float hash3(in vec3 p) {
    return fract(sin(dot(p, vec3(127.1, 311.7, 74.7))) * 43758.5453123);
}

float valueNoise3(in vec3 p) {
    vec3 i = floor(p);
    vec3 f = fract(p);
    vec3 u = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);

    float n000 = hash3(i + vec3(0.0, 0.0, 0.0));
    float n100 = hash3(i + vec3(1.0, 0.0, 0.0));
    float n010 = hash3(i + vec3(0.0, 1.0, 0.0));
    float n110 = hash3(i + vec3(1.0, 1.0, 0.0));
    float n001 = hash3(i + vec3(0.0, 0.0, 1.0));
    float n101 = hash3(i + vec3(1.0, 0.0, 1.0));
    float n011 = hash3(i + vec3(0.0, 1.0, 1.0));
    float n111 = hash3(i + vec3(1.0, 1.0, 1.0));

    float nx00 = mix(n000, n100, u.x);
    float nx10 = mix(n010, n110, u.x);
    float nx01 = mix(n001, n101, u.x);
    float nx11 = mix(n011, n111, u.x);

    float nxy0 = mix(nx00, nx10, u.y);
    float nxy1 = mix(nx01, nx11, u.y);
    return mix(nxy0, nxy1, u.z);
}

float fbm3(in vec3 p) {
    float sum = 0.0;
    float amp = 0.55;
    float norm = 0.0;
    for (int o = 0; o < 3; o++) {
        sum += amp * valueNoise3(p);
        norm += amp;
        p = vec3(
            p.x * 1.65 + p.z * 1.15,
            p.y * 1.92 - p.x * 0.52,
            p.z * 1.60 - p.y * 0.94
        ) + vec3(11.3, 5.7, 17.9);
        amp *= 0.5;
    }
    return smoothstep(0.25, 0.75, sum / norm);
}

float smax(in float a, in float b, in float k) {
    float h = max(k - abs(a - b), 0.0) / max(k, 1e-4);
    return max(a, b) + h * h * k * 0.25;
}

// Broad, irregular multi-front main fireball envelope (excluding budding subfires, which are
// raymarched directly in 3D space as connected irregular cauliflower sub-fireballs).
float mainFrontReach(in vec3 dir) {
    if (m_AboveWater > 0.5) {
        return 1.0;
    }
    float reach = m_CoreReach;
    #ifdef HAS_MULTI_FRONTS
    float frontEnv = 0.0;
    float sumFront = 0.0;
    for (int k = 0; k < 8; k++) {
        float a = max(0.0, dot(dir, m_FrontDirs[k].xyz));
        float a2 = a * a;
        float a4 = a2 * a2;
        float lobe;
        if (k == 0) {
            lobe = a2 * a;
        } else if (k == 1) {
            lobe = a4;
        } else if (k < 4) {
            lobe = a4 * a;
        } else if (k < 6) {
            lobe = a4 * a2 * a;
        } else {
            lobe = a4 * a4;
        }
        float c = m_FrontDirs[k].w * lobe;
        frontEnv = smax(frontEnv, c, 0.10);
        sumFront += c;
    }
    reach = m_CoreReach + frontEnv + 0.04 * sumFront;
    #endif
    return clamp(reach, 0.25, 1.38);
}

// Maps a 3D ray sample point into star-shaped & collapse-indented normalized main-blast coordinates
// so u = 0 at the blast heart and u = 1 on every asymmetric main front and collapse torus-cup boundary.
float normalizedEnvelopeU(in vec3 sp, out vec3 spHat, out float frontReach) {
    float rRaw = length(sp);
    vec3 rawDir = rRaw > 1e-4 ? sp / rRaw : vec3(0.0, 1.0, 0.0);
    frontReach = mainFrontReach(rawDir);
    if (m_Collapse <= 0.001) {
        spHat = rawDir;
        return rRaw / frontReach;
    }
    vec3 asym = length(m_AsymDir) > 0.001 ? normalize(m_AsymDir) : vec3(0.0, 1.0, 0.0);
    vec3 refAxis = abs(asym.y) < 0.9 ? vec3(0.0, 1.0, 0.0) : vec3(1.0, 0.0, 0.0);
    vec3 ortho1 = normalize(cross(refAxis, asym));
    vec3 ortho2 = cross(asym, ortho1);

    float c = clamp(m_Collapse, 0.0, 1.0);
    float uAxis = dot(rawDir, asym);
    float x = dot(rawDir, ortho1);
    float y = dot(rawDir, ortho2);
    float jetCup = smoothstep(0.24, -0.95, uAxis);
    float quadAsym = (x * x - y * y) * cos(m_Phase) + (2.0 * x * y) * sin(m_Phase);
    float radial = max(0.32, 1.0 - 0.36 * c * jetCup + 0.11 * c * (1.0 - uAxis * uAxis) + 0.16 * c * quadAsym);

    vec3 shifted = sp - asym * (0.24 * c * jetCup * frontReach * clamp(rRaw / max(frontReach, 0.15), 0.0, 1.2));
    float rShift = length(shifted);
    spHat = rShift > 1e-4 ? shifted / rShift : rawDir;
    return rShift / max(0.12, frontReach * radial);
}

void main() {
    vec3 toCam = g_CameraPosition - vWorldPos;
    float camDist = length(toCam);
    vec3 V = toCam / max(camDist, 0.0001);
    vec3 N = normalize(vWorldNormal);
    vec3 geomN = normalize(vGeomNormal);
    vec3 dir = normalize(vLocalDir);
    vec3 sunDir = length(m_LightDir) > 0.001 ? normalize(-m_LightDir) : vec3(0.3, 0.85, 0.42);

    // Drive silhouette opacity strictly from the smooth geometric outward normal so displaced lobes
    // never create bright pointy triangles at grazing angles, and dissolve softly near the camera lens.
    float geomNdotV = clamp(dot(geomN, V), 0.0, 1.0);
    float camNearFade = smoothstep(3.5, 14.5, camDist);

    // Unified connected 22-step front-to-back Beer-Lambert volumetric raymarcher inside an exact
    // analytical ray-sphere interval [t0, t1] (zero proxy-mesh vertex bumps or Fresnel contour rings):
    // Sculpted Worley cauliflower billows erupt in an irregular multi-lobed flash, sprout compact
    // oblate multi-floret expanding secondary subfires rooted deep inside the solid core (zero detachment,
    // zero elongated fingers), quench progressively from outer crowns inward, and aerate into rebound froth.
    if (m_IsInferno > 0.5) {
        vec3 camLocal = vLocalPos - vLocalRayDir;
        vec3 rayDir = length(vLocalRayDir) > 1e-5 ? normalize(vLocalRayDir) : -dir;
        float rBound = 1.21;
        float bRay = dot(camLocal, rayDir);
        float cRay = dot(camLocal, camLocal) - rBound * rBound;
        float disc = bRay * bRay - cRay;
        if (disc <= 0.0) {
            discard;
        }
        float sqrtDisc = sqrt(disc);
        float t0 = max(0.0, -bRay - sqrtDisc);
        float t1 = -bRay + sqrtDisc;
        float marchLen = t1 - t0;
        if (marchLen <= 0.03) {
            discard;
        }
        float stepLen = marchLen / 22.0;

        vec3 midLocal = camLocal + rayDir * (t0 + 0.5 * marchLen);
        float midWorldY = vWorldCenterY + dot(vWorldUpRow, midLocal);
        float surfaceTransInf = 1.0;
        if (g_CameraPosition.y > m_WaterHeight) {
            float subDepth = max(0.5, m_WaterHeight - min(midWorldY, m_WaterHeight - 0.5));
            float inc = clamp(V.y, 0.06, 1.0);
            float fres = 0.02 + 0.98 * pow(1.0 - inc, 5.0);
            surfaceTransInf = (1.0 - fres) * exp(-(subDepth / inc) / 14.5);
            if (surfaceTransInf <= 0.003) {
                discard;
            }
        }

        float q = clamp(m_Quench, 0.0, 1.0);
        float froth = clamp(m_Froth, 0.0, 1.0);
        float depthTint = exp(min(0.0, midWorldY) / 195.0);
        float ign = fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715))));

        vec3 accumLight = vec3(0.0);
        float transmittance = 1.0;
        float warp = 0.5;

        for (int i = 0; i < 22; i++) {
            if (transmittance < 0.010) {
                break;
            }
            float tStep = t0 + (float(i) + 0.30 + 0.40 * ign) * stepLen;
            vec3 sp = camLocal + rayDir * tStep;
            float spWorldY = vWorldCenterY + dot(vWorldUpRow, sp);
            float voxelWaterClip = smoothstep(m_WaterHeight + 0.12, m_WaterHeight - 1.9, spWorldY);
            if (voxelWaterClip <= 0.003) {
                continue;
            }

            vec3 spHat;
            float frontReach;
            float u = normalizedEnvelopeU(sp, spHat, frontReach);

            // Local outward billowing roll accelerated inside active little subfires
            float subRollAcc = 0.0;
            #ifdef HAS_SUB_PULSES
            for (int k = 0; k < 8; k++) {
                float subRoll = m_SubParams[k].w;
                float subR = m_SubPulses[k].w;
                if (subRoll > 0.002 && subR > 0.005) {
                    float dH = length(sp - m_SubPulses[k].xyz);
                    subRollAcc += subRoll * smoothstep(subR * 1.45, 0.0, dH);
                }
            }
            #endif

            if (u < 1.48) {
                float frontBoost = clamp((frontReach - m_CoreReach) / 0.46, 0.0, 1.25);
                float flowCycle = m_RollOffset * (0.42 + 0.24 * frontBoost) + subRollAcc * 0.50;
                float ph0 = fract(flowCycle);
                float ph1 = fract(flowCycle + 0.5);
                float flowBlend = smoothstep(0.0, 1.0, abs(2.0 * ph0 - 1.0));
                vec3 upCurl = (vec3(0.0, 1.0, 0.0) - spHat * spHat.y) * (0.14 * smoothstep(0.25, 1.0, min(u, 1.1)));
                vec3 swirl = cross(spHat, vec3(0.24, 0.92, -0.31)) * (0.08 * smoothstep(0.20, 0.95, min(u, 1.1)));
                vec3 baseP = sp + spHat * 0.20 - upCurl + swirl;
                vec3 pFlow0 = baseP * exp(-0.42 * ph0);
                vec3 pFlow1 = baseP * exp(-0.42 * ph1) + vec3(0.41, 0.29, 0.63);

                float pw = 0.55;
                float cauliLo = 0.55;
                float cauliHi = 0.55;
                float crinkle = 0.35;
                vec3 pRot0 = vec3(pFlow0.x * 0.80 + pFlow0.z * 0.60, pFlow0.y * 0.92 - pFlow0.x * 0.24,
                        pFlow0.z * 0.80 - pFlow0.y * 0.38);
                #ifdef HAS_NOISE_VOLUME
                vec3 offLo = vec3(m_Phase * 0.19, 0.11 - m_Age * 0.09, m_Phase * 0.31) + (warp - 0.5) * 0.16;
                vec4 nLo0 = texture3D(m_NoiseVolume, pFlow0 * 0.62 + offLo);
                vec4 nLo1 = texture3D(m_NoiseVolume, pFlow1 * 0.62 + offLo);
                vec4 nLo = mix(nLo0, nLo1, flowBlend);

                vec3 pRot1 = vec3(pFlow1.x * 0.80 + pFlow1.z * 0.60, pFlow1.y * 0.92 - pFlow1.x * 0.24,
                        pFlow1.z * 0.80 - pFlow1.y * 0.38);
                vec3 offHi = vec3(0.37 + m_Phase * 0.11, 0.17 - m_Age * 0.13, 0.23) + (nLo.a - 0.5) * 0.20;
                vec4 nHi0 = texture3D(m_NoiseVolume, pRot0 * 1.48 + offHi);
                vec4 nHi1 = texture3D(m_NoiseVolume, pRot1 * 1.48 + offHi);
                vec4 nHi = mix(nHi0, nHi1, flowBlend);

                warp = nLo.a;
                pw = nLo.r;
                cauliLo = nLo.g;
                cauliHi = nHi.g;
                crinkle = clamp(0.54 * nLo.b + 0.54 * nHi.b, 0.0, 1.0);
                #else
                pw = mix(fbm3(pFlow0 * 2.4 + vec3(m_Phase)), fbm3(pFlow1 * 2.4 + vec3(m_Phase)), flowBlend);
                cauliLo = mix(fbm3(pFlow0 * 4.6), fbm3(pFlow1 * 4.6), flowBlend);
                cauliHi = mix(fbm3(pFlow0 * 8.4), fbm3(pFlow1 * 8.4), flowBlend);
                crinkle = smoothstep(0.50, 0.90, 1.0 - abs(cauliHi - 0.5) * 2.0);
                #endif

                // Full-bodied irregular macro-headlands + multi-scale Worley cauliflower billows:
                // u <= 0.50 is an unconditionally solid connected core so nothing can ever detach.
                float macroAsym = smoothstep(0.18, 0.84, pw);
                float billow = pow(smoothstep(0.15, 0.86, 0.42 * cauliLo + 0.38 * cauliHi + 0.20 * pw), 0.78);
                float surfaceU = 0.50 + 0.14 * macroAsym + 0.34 * billow;
                float uEff = u + m_Dissolve * 0.52;
                float mainSignedDepth = surfaceU - uEff;
                float mainDensity = smoothstep(-0.036, 0.13, mainSignedDepth);

                // Compact, oblate multi-floret expanding little subfires (k = 0..6) + collapse flash (k = 7):
                // Each subfire has a deep inward root (1.68 * subR) fused into the solid u <= 0.50 core, a broad
                // lateral cauliflower shoulder (1.20 * subR), and a compact outward crown (0.78 * subR) carved into
                // crisp 2.45x miniature Worley florets so it billows as a clustered subfire (never a long finger).
                float subDensity = 0.0;
                float maxSubDepth = -1.0;
                float subHeatBoost = 0.0;
                float collapseFlashTemp = 0.0;
                float bestSubFloret = billow;
                float bestSubCrinkle = crinkle;
                #ifdef HAS_SUB_PULSES
                for (int k = 0; k < 8; k++) {
                    float heatAmp = m_SubParams[k].x;
                    float bulgeW = m_SubParams[k].y;
                    vec3 sCenter = m_SubPulses[k].xyz;
                    float subR = m_SubPulses[k].w;
                    float dCenterLen = length(sCenter);

                    if (dCenterLen < 0.005) {
                        if (heatAmp > 0.002 && subR > 0.01) {
                            float dOrig = length(sp);
                            float cFlash = heatAmp * smoothstep(subR, 0.02, dOrig)
                                    * (0.55 + 0.65 * (1.0 - billow));
                            collapseFlashTemp = max(collapseFlashTemp, cFlash);
                        }
                    } else if ((bulgeW > 0.004 || heatAmp > 0.004) && subR > 0.01) {
                        vec3 sAxis = sCenter / dCenterLen;
                        vec3 dVec = sp - sCenter;
                        float axial = dot(dVec, sAxis);
                        float perpApprox = length(dVec - sAxis * axial);
                        if (axial > -subR * 2.15 && axial < subR * 1.30 && perpApprox < subR * 1.75) {
                            vec3 subWarp = (vec3(pw, cauliLo, warp) - vec3(0.5)) * (0.36 * subR);
                            vec3 dWarped = dVec + subWarp;
                            float axW = dot(dWarped, sAxis);
                            vec3 tangW = dWarped - sAxis * axW;
                            float axScale = axW < 0.0 ? (subR * 1.68) : (subR * 0.78);
                            float latFlare = 1.20 + 0.24 * clamp(-axW / max(0.04, subR * 1.4), 0.0, 1.0);
                            float latScale = subR * latFlare;
                            float dSubNorm = length(vec2(axW / max(0.03, axScale),
                                    length(tangW) / max(0.03, latScale)));
                            if (dSubNorm < 1.14) {
                                float subMini = cauliHi;
                                float subCrinkle = crinkle;
                                #ifdef HAS_NOISE_VOLUME
                                float subRoll = m_SubParams[k].w;
                                vec3 pSub = pRot0 * 2.45 - sAxis * (subRoll * 0.55)
                                        + vec3(float(k) * 0.37, m_Phase * 0.23, 0.19);
                                vec4 nSub = texture3D(m_NoiseVolume, pSub);
                                subMini = nSub.g;
                                subCrinkle = clamp(0.42 * crinkle + 0.66 * nSub.b, 0.0, 1.0);
                                #endif
                                float subFloretK = pow(smoothstep(0.14, 0.86,
                                        0.24 * cauliLo + 0.34 * cauliHi + 0.42 * subMini), 0.76);
                                float subSurf = 0.46 + 0.50 * subFloretK;
                                float dSubEff = dSubNorm + m_Dissolve * 0.52;
                                float rawSubDepth = subSurf - dSubEff;
                                float sDens = bulgeW * smoothstep(-0.042, 0.14, rawSubDepth);
                                if (sDens > subDensity) {
                                    subDensity = sDens;
                                    bestSubFloret = subFloretK;
                                    bestSubCrinkle = subCrinkle;
                                }
                                maxSubDepth = max(maxSubDepth, rawSubDepth * bulgeW);

                                if (heatAmp > 0.003 && rawSubDepth > -0.02) {
                                    float subDepthPos = max(0.0, rawSubDepth);
                                    float subCrease = clamp(0.62 * (1.0 - subFloretK) + 0.50 * subCrinkle, 0.0, 1.0);
                                    float sBoost = heatAmp
                                            * (0.80 * smoothstep(0.0, 0.25, subDepthPos)
                                                    + 0.72 * subCrease * smoothstep(0.0, 0.13, subDepthPos));
                                    subHeatBoost = max(subHeatBoost, sBoost);
                                }
                            }
                        }
                    }
                }
                #endif

                float localDensity = max(mainDensity, subDensity) * voxelWaterClip;

                if (localDensity > 0.005) {
                    // Unified depth from the true exterior seawater skin of the combined main + subfire cloud
                    float unionDepth = max(0.0, smax(mainSignedDepth, maxSubDepth, 0.08));
                    float uThermal = min(u, max(0.14, 0.92 - unionDepth));
                    float subMix = clamp(subDensity * 0.76, 0.0, 0.76);
                    float unionBillow = mix(billow, bestSubFloret, subMix);
                    float unionCrinkle = mix(crinkle, bestSubCrinkle, subMix);
                    float crownMask = smoothstep(0.30, 0.78, unionBillow);
                    float crease = clamp(0.64 * (1.0 - unionBillow) + 0.52 * unionCrinkle * (1.0 - 0.40 * crownMask),
                            0.0, 1.0);

                    float deepCore = smoothstep(mix(0.80, 0.34, q), 0.04, uThermal);
                    float domeBody = smoothstep(0.0, mix(0.20, 0.32, q), unionDepth) * (1.0 - 0.74 * q);
                    float creaseFire = pow(crease, 1.20) * smoothstep(mix(1.04, 0.56, q), 0.06, uThermal)
                            * (1.0 - 0.44 * q);
                    float outerTip = smoothstep(mix(0.18, 0.34, q), 0.0, unionDepth)
                            * smoothstep(mix(0.42, 0.18, q), mix(0.90, 0.52, q), uThermal);
                    float coldCrown = (0.48 + 1.24 * q) * outerTip * crownMask;

                    float baseTemp = m_Heat
                            * (1.04 * deepCore + 0.68 * domeBody + 1.08 * creaseFire - 0.96 * coldCrown);
                    float activeTemp = baseTemp + subHeatBoost * (1.0 - 0.54 * outerTip * crownMask);
                    float temp = max(max(0.0, activeTemp), collapseFlashTemp);

                    float sunDot = clamp(0.50 + 0.50 * dot(spHat, sunDir), 0.0, 1.0);
                    float upLight = clamp(0.46 + 0.54 * spHat.y, 0.0, 1.0);
                    float shellExposure = smoothstep(0.32, 0.96, min(uThermal, 1.15));
                    float sunWrap = (0.36 + 0.64 * sunDot) * (0.46 + 0.54 * upLight);
                    float smokeSculpt = 0.52 + 0.48 * (0.55 * cauliHi + 0.45 * unionBillow);

                    float activeFire = clamp(m_Glow, 0.0, 1.0);
                    vec3 pyroCharcoal = (vec3(0.020, 0.028, 0.042)
                            + m_BaseColor.rgb * (0.065 + 0.17 * sunWrap * shellExposure * smokeSculpt))
                            * (0.46 + 0.54 * depthTint);
                    vec3 smokySteam = (vec3(0.13, 0.21, 0.29) + m_BaseColor.rgb * (0.26 + 0.34 * sunWrap))
                            * (0.45 + 0.55 * shellExposure) * smokeSculpt * (0.46 + 0.54 * depthTint);
                    vec3 sootBase = mix(smokySteam, pyroCharcoal, 0.42 + 0.58 * activeFire);
                    vec3 frothBase = vec3(0.76, 0.90, 0.98) * (0.38 + 0.62 * sunWrap)
                            * (0.38 + 0.62 * shellExposure) * (0.44 + 0.56 * depthTint) * (0.64 + 0.44 * smokeSculpt);
                    vec3 mediumCol = mix(sootBase, frothBase, froth);

                    // High-relief HDR blackbody fire: deep golden-white fissures & rich orange-amber cauliflower
                    // domes so even early flash frames show sculpted billowing folds rather than flat cream clipping
                    float floretRelief = 0.54 + 0.62 * (0.54 * (1.0 - unionBillow) + 0.46 * unionCrinkle);
                    vec3 crimson = vec3(1.18, 0.095, 0.010);
                    vec3 volcanicOrange = vec3(2.48, 0.64, 0.055);
                    vec3 whiteGold = vec3(4.15, 2.68, 0.98);

                    float tShaded = temp * floretRelief;
                    vec3 fireEmit = crimson * smoothstep(0.05, 0.26, tShaded);
                    fireEmit = mix(fireEmit, volcanicOrange, smoothstep(0.24, 0.82, tShaded));
                    fireEmit = mix(fireEmit, whiteGold, smoothstep(0.94, 2.12, tShaded));
                    fireEmit *= mix(vec3(1.0), m_CoreColor.rgb, 0.14);

                    float fireMix = smoothstep(0.04, 0.25, temp) * (1.0 - 0.74 * froth);
                    vec3 emit = mix(mediumCol, fireEmit, fireMix);

                    // Multi-step volumetric absorption: smooth outer rind gradient with >99.5% core opacity
                    float sigma = localDensity * (0.72 + 0.56 * cauliHi) * mix(13.2, 7.2, froth);
                    float stepTrans = exp(-sigma * stepLen);
                    accumLight += transmittance * (1.0 - stepTrans) * emit;
                    transmittance *= stepTrans;
                }
            }
        }

        float coverage = 1.0 - transmittance;
        float infAlpha = coverage * m_Opacity * surfaceTransInf;
        if (infAlpha <= 0.003) {
            discard;
        }
        vec3 infCol = accumLight / max(coverage, 0.015);
        if (g_CameraPosition.y > m_WaterHeight) {
            infCol *= vec3(0.72, 0.90, 0.97);
        }
        gl_FragColor = vec4(infCol, clamp(infAlpha, 0.0, 0.97));
        return;
    }

    if (m_IsCore > 0.5) {
        float waterClipCore = smoothstep(m_WaterHeight + 0.1, m_WaterHeight - 2.2, vWorldPos.y);
        float surfaceTransCore = 1.0;
        if (g_CameraPosition.y > m_WaterHeight) {
            float subDepth = max(0.0, m_WaterHeight - vWorldPos.y);
            float inc = clamp(V.y, 0.06, 1.0);
            float fres = 0.02 + 0.98 * pow(1.0 - inc, 5.0);
            surfaceTransCore = (1.0 - fres) * exp(-(subDepth / inc) / 11.0);
        }
        float tongues = fbm3(dir * 3.2 - dir * (m_RollOffset * 0.9) + vec3(m_Phase, -m_Age * 0.5, m_Phase * 0.6));
        float coreFalloff = pow(geomNdotV, 3.3) * (0.45 + 0.55 * tongues);
        float coreAlpha = m_Opacity * coreFalloff * waterClipCore * surfaceTransCore * camNearFade;
        if (coreAlpha <= 0.003) {
            discard;
        }
        vec3 hotCenter = mix(m_CoreColor.rgb, m_BaseColor.rgb, pow(geomNdotV, 1.55));
        if (g_CameraPosition.y > m_WaterHeight) {
            hotCenter *= vec3(0.65, 0.88, 0.96);
        }
        gl_FragColor = vec4(hotCenter, clamp(coreAlpha, 0.0, 1.0));
        return;
    }

    // Leading 3D hydrodynamic pressure front & wet gas-water meniscus ("blastCavity"):
    // Pushes outward in front of the surging asymmetric fireball billows during expansion with a
    // glassy refractive Fresnel limb and firelight caustics, then settles onto the collapsing bubble.
    if (m_IsCavity > 0.5) {
        float waterClipCav = smoothstep(m_WaterHeight + 0.05, m_WaterHeight - 2.4, vWorldPos.y);
        if (waterClipCav <= 0.003) {
            discard;
        }
        float surfaceTransCav = 1.0;
        if (g_CameraPosition.y > m_WaterHeight) {
            float subDepth = max(0.0, m_WaterHeight - vWorldPos.y);
            float inc = clamp(V.y, 0.06, 1.0);
            float fres = 0.02 + 0.98 * pow(1.0 - inc, 5.0);
            surfaceTransCav = (1.0 - fres) * exp(-(subDepth / inc) / 12.0);
            if (surfaceTransCav <= 0.004) {
                discard;
            }
        }

        float cavNearFade = smoothstep(2.0, 9.5, camDist);
        float outerFeather = smoothstep(0.02, 0.26, geomNdotV);
        float limb = pow(clamp(1.0 - geomNdotV, 0.0, 1.0), 3.45) * outerFeather;

        float skinPattern;
        float voronoiFoamWeb;
        #ifdef HAS_NOISE_VOLUME
        vec3 cavAdv = dir * (0.56 - 0.14 * m_RollOffset) + vec3(m_Phase * 0.15, -m_Age * 0.18, m_Phase * 0.21);
        vec3 cavRot = vec3(dir.x * 0.78 - dir.z * 0.62, dir.y * 0.90 + dir.x * 0.30, dir.z * 0.78 + dir.y * 0.34);
        vec4 cLo = texture3D(m_NoiseVolume, cavAdv);
        vec4 cHi = texture3D(m_NoiseVolume, cavRot * 1.18 - dir * (0.24 * m_RollOffset)
                + vec3(0.27, -m_Age * 0.28, m_Phase * 0.19) + (cLo.a - 0.5) * 0.22);
        skinPattern = 0.54 * cLo.g + 0.46 * cHi.g;
        voronoiFoamWeb = clamp(0.60 * cLo.b + 0.56 * cHi.b, 0.0, 1.0);
        #else
        float ripple = fbm3(dir * 5.4 - dir * m_RollOffset + vec3(m_Phase, -m_Age * 0.6, m_Age * 0.4));
        float blister = fbm3(dir * 11.2 - dir * (m_RollOffset * 1.4) - vec3(0.4, m_Age * 0.9, m_Phase));
        skinPattern = 0.54 * ripple + 0.46 * blister;
        voronoiFoamWeb = skinPattern;
        #endif

        float caustic = pow(smoothstep(0.22, 0.88, skinPattern), 1.55);
        float erode = smoothstep(m_Dissolve * 0.78, m_Dissolve * 0.78 + 0.24,
                mix(skinPattern, voronoiFoamWeb, 0.35));

        float froth = clamp(m_Froth, 0.0, 1.0);
        float foamLace = pow(voronoiFoamWeb, 1.45);
        float centerShimmer = (0.010 * caustic + 0.036 * froth * max(caustic, foamLace)) * outerFeather;
        float shellAlpha = m_Opacity * clamp(1.32 * limb * (0.50 + 0.50 * caustic) + centerShimmer, 0.0, 1.0)
                * erode * waterClipCav * surfaceTransCav * cavNearFade;
        if (shellAlpha <= 0.003) {
            discard;
        }

        float depthTint = exp(min(0.0, vWorldPos.y) / 210.0);
        float upSheen = clamp(0.35 + 0.65 * N.y, 0.0, 1.0);
        vec3 refl = reflect(-V, N);
        float sunSpec = pow(max(dot(refl, sunDir), 0.0), 16.0) * (0.4 + 0.6 * depthTint);

        vec3 waterSheen = vec3(0.46, 0.82, 0.98) * (0.42 + 0.58 * upSheen) * (0.48 + 0.52 * depthTint);
        vec3 specularHighlight = vec3(0.95, 1.06, 1.14) * (0.55 * sunSpec + 0.26 * caustic * upSheen);
        vec3 fireRefraction = m_CoreColor.rgb * (m_Glow * (0.28 + 0.52 * max(caustic, 0.5 * foamLace)));
        vec3 turbulentFoam = vec3(0.86, 0.95, 1.0) * (froth * (0.30 + 0.60 * max(caustic, foamLace)));

        vec3 cavityCol = waterSheen + specularHighlight + fireRefraction + turbulentFoam;
        gl_FragColor = vec4(cavityCol, clamp(shellAlpha, 0.0, 0.68));
        return;
    }

    float rimSoft = pow(geomNdotV, 2.35);

    if (m_AboveWater > 0.5) {
        if (g_CameraPosition.y < m_WaterHeight - 0.05 || vWorldPos.y < m_WaterHeight - 0.1) {
            discard;
        }
        float fine = fbm3(vec3(dir.x * 5.5, dir.y * 2.8 - m_Age * 2.8, dir.z * 5.5) + vec3(m_Phase));
        float streaks = fbm3(vec3(dir.x * 11.0, dir.y * 4.2 - m_Age * 4.2, dir.z * 11.0));
        float frothDensity = clamp(0.40 + 0.38 * fine + 0.25 * streaks + vDisplacement * 0.9, 0.0, 1.15);

        float footFade = smoothstep(0.0, 0.26, max(dir.y, 0.0));
        float crownOpen = 1.0 - m_Dissolve * smoothstep(0.38, 0.94, max(dir.y, 0.0));
        float erode = smoothstep(m_Dissolve * 0.55, m_Dissolve * 0.55 + 0.38, frothDensity);
        float alpha = m_Opacity * rimSoft * footFade * crownOpen * erode * camNearFade;
        if (alpha <= 0.004) {
            discard;
        }

        float sunWrap = clamp(0.55 + 0.45 * dot(N, sunDir), 0.0, 1.0);
        vec3 shadowWater = vec3(0.38, 0.54, 0.64);
        vec3 sunlitFroth = vec3(0.96, 0.99, 1.02);
        vec3 domeCol = mix(shadowWater, sunlitFroth, pow(sunWrap, 0.85) * (0.65 + 0.35 * frothDensity));
        gl_FragColor = vec4(domeCol, clamp(alpha, 0.0, 0.90));
        return;
    }

    discard;
}
