#import "Common/ShaderLib/GLSLCompat.glsllib"

uniform mat4 g_ViewProjectionMatrix;
uniform vec3 g_CameraPosition;
uniform vec3 g_CameraDirection;
uniform vec3 g_CameraLeft;
uniform vec3 g_CameraUp;
uniform vec2 g_Resolution;

uniform float m_Time;
uniform float m_WaterHeight;
uniform float m_MaxAmplitude;
uniform vec2 m_WindDirection;
uniform float m_Intensity;
uniform float m_PlungeProgress;
uniform vec3 m_PlungeOrigin;

// inPosition = unit lattice seed [0, 1)^3
// inTexCoord = quad corner [-1, +1]^2
// inNormal   = (randomPhase [0,1), sizeScale [0.5, 1.6], kind: <1.0 mote, >=1.5 plunge bubble)
attribute vec3 inPosition;
attribute vec2 inTexCoord;
attribute vec3 inNormal;

varying vec2 vQuadUV;
varying vec3 vMoteWorld;
varying vec3 vToCamDir;
varying float vCamDist;
varying float vPhase;
varying float vKind;
varying float vBokehMix;
varying float vEdgeFade;

void main() {
    vQuadUV = inTexCoord;
    vPhase = inNormal.x;
    float sizeScale = inNormal.y;
    vKind = inNormal.z;

    if (m_Intensity <= 0.001 || g_CameraPosition.y > m_WaterHeight + m_MaxAmplitude + 0.35) {
        gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
        return;
    }

    vec2 wind = length(m_WindDirection) > 0.001 ? normalize(m_WindDirection) : vec2(0.0, -1.0);
    vec2 crossWind = vec2(-wind.y, wind.x);
    vec3 worldPos;
    float radiusWorld;
    vBokehMix = 0.0;
    vEdgeFade = 1.0;

    if (vKind >= 1.5) {
        // Surface-plunge micro-bubble rush triggered when camera dives across z = WaterHeight.
        if (m_PlungeProgress <= 0.002) {
            gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
            return;
        }
        float elapsed = 1.0 - m_PlungeProgress;
        float bellFactor = pow(fract(vPhase * 13.71), 3.4);
        float ribbon = floor(inPosition.x * 7.0) * 0.8976
                + sin(inPosition.y * 7.5 + elapsed * 4.2 + vPhase * 6.283) * 0.42;
        float radial = (0.38 + 2.65 * pow(inPosition.z, 0.65)) * (0.80 + 0.42 * elapsed);
        float startDepth = 0.18 + 3.25 * inPosition.y;
        float buoyantRise = elapsed * (1.55 + 2.35 * (0.45 + bellFactor));
        float swirl = sin(elapsed * 6.5 + vPhase * 12.0) * 0.16;

        worldPos = vec3(
                m_PlungeOrigin.x + cos(ribbon) * radial + wind.x * swirl,
                min(m_WaterHeight - 0.06, m_PlungeOrigin.y - startDepth + buoyantRise),
                m_PlungeOrigin.z + sin(ribbon) * radial + wind.y * swirl);

        vec3 toCam = g_CameraPosition - worldPos;
        vCamDist = length(toCam);
        if (vCamDist < 0.28 || dot(-toCam, g_CameraDirection) <= 0.0) {
            gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
            return;
        }
        vToCamDir = toCam / vCamDist;
        // Power-law bubble distribution: 85% tiny pinpoint micro-bubbles, 15% shimmering air bells.
        float physBubbleR = 0.0038 + 0.0055 * sizeScale + 0.026 * bellFactor;
        float minBubbleWorld = vCamDist * (1.55 / max(g_Resolution.y, 540.0));
        radiusWorld = max(physBubbleR, minBubbleWorld);
        if (vCamDist < 1.8) {
            float nearF = 1.0 - vCamDist / 1.8;
            vBokehMix = nearF * nearF;
            radiusWorld += 0.024 * vBokehMix * (0.35 + 0.65 * bellFactor);
        }
        vEdgeFade = smoothstep(0.0, 0.25, m_PlungeProgress) * smoothstep(0.28, 0.78, vCamDist);
    } else {
        // Persistent world-locked 3D toroidal mote volume around camera + forward view cone.
        const vec3 boxSize = vec3(38.0, 26.0, 38.0);
        vec3 boxCenter = g_CameraPosition + g_CameraDirection * 12.5;
        boxCenter.y = min(boxCenter.y, m_WaterHeight - 0.5 * boxSize.y + 1.2);
        vec3 boxMin = boxCenter - 0.5 * boxSize;

        vec3 baseSeed = inPosition * boxSize;
        float verticalSpeed = vKind > 0.80 ? (0.14 * sizeScale) : (-0.024 * sizeScale);
        vec3 drift = vec3(
                (wind.x * 0.16 + crossWind.x * 0.05 * sin(vPhase * 6.283)) * m_Time,
                verticalSpeed * m_Time,
                (wind.y * 0.16 + crossWind.y * 0.05 * cos(vPhase * 6.283)) * m_Time);

        vec3 wrapped = boxMin + mod(baseSeed + drift - boxMin, boxSize);

        // Depth-attenuated circular wave-orbital surge motion (strong near surface, calm at depth).
        float approxDepth = max(0.0, m_WaterHeight - wrapped.y);
        float orbAmp = m_MaxAmplitude * 1.15 * exp(-approxDepth / 15.0);
        float orbPhase = m_Time * 1.62 - dot(wrapped.xz, wind) * 0.13 + vPhase * 6.2831853;
        wrapped += vec3(wind.x * cos(orbPhase), 0.78 * sin(orbPhase), wind.y * cos(orbPhase)) * orbAmp;

        if (wrapped.y > m_WaterHeight - 0.08) {
            gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
            return;
        }

        vec3 relBox = abs(wrapped - boxCenter) / (0.5 * boxSize);
        float maxAxis = max(relBox.x, max(relBox.y, relBox.z));
        vEdgeFade = 1.0 - smoothstep(0.76, 0.99, maxAxis);
        if (vEdgeFade <= 0.002) {
            gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
            return;
        }

        vec3 toCam = g_CameraPosition - wrapped;
        vCamDist = length(toCam);
        if (vCamDist < 0.36 || dot(-toCam, g_CameraDirection) <= 0.0) {
            gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
            return;
        }
        vToCamDir = toCam / vCamDist;
        vEdgeFade *= smoothstep(0.36, 0.90, vCamDist);

        float physRadius = (0.008 + 0.012 * sizeScale);
        if (vCamDist < 2.4) {
            float nearF = 1.0 - vCamDist / 2.4;
            vBokehMix = nearF * nearF;
        }
        float bokehRadius = 0.042 * vBokehMix;
        float minPixelWorld = vCamDist * (1.85 / max(g_Resolution.y, 540.0));
        radiusWorld = max(physRadius, minPixelWorld) + bokehRadius;
        worldPos = wrapped;
    }

    vMoteWorld = worldPos;
    vec3 right = -g_CameraLeft;
    vec3 up = g_CameraUp;
    vec3 cornerWorld = worldPos + (right * inTexCoord.x + up * inTexCoord.y) * radiusWorld;
    gl_Position = g_ViewProjectionMatrix * vec4(cornerWorld, 1.0);
}
