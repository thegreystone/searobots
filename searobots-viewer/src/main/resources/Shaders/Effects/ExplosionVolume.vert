#import "Common/ShaderLib/GLSLCompat.glsllib"

uniform mat4 g_WorldViewProjectionMatrix;
uniform mat4 g_WorldMatrix;
uniform vec3 g_CameraPosition;
uniform vec3 g_CameraDirection;

uniform float m_Age;
uniform float m_Phase;
uniform float m_Turbulence;
uniform float m_CoreReach;
uniform float m_RollOffset;
uniform float m_Collapse;
uniform float m_AboveWater;
uniform float m_IsInferno;
uniform float m_IsCavity;
uniform vec3 m_AsymDir;

#ifdef HAS_MULTI_FRONTS
uniform vec4 m_FrontDirs[8];
#endif

attribute vec3 inPosition;
attribute vec3 inNormal;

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

// Quintic C2-continuous 3D value noise: smooth second derivatives prevent planar lattice creases
// when computing displaced surface normals.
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

// Strictly low-frequency 2-octave smooth noise (well below sphere mesh Nyquist) for rounded lobes.
float smoothSwell(in vec3 p) {
    float n0 = valueNoise3(p);
    vec3 p1 = vec3(
        p.x * 1.45 + p.z * 0.95,
        p.y * 1.62 - p.x * 0.42,
        p.z * 1.42 - p.y * 0.84
    ) + vec3(13.7, 7.3, 19.1);
    float n1 = valueNoise3(p1);
    float raw = 0.68 * n0 + 0.32 * n1;
    return smoothstep(0.28, 0.72, raw);
}

float smax(in float a, in float b, in float k) {
    float h = max(k - abs(a - b), 0.0) / max(k, 1e-4);
    return max(a, b) + h * h * k * 0.25;
}

// Smooth star-shaped multi-front envelope for the broken outer gas-water meniscus shell (IsCavity).
// Note: the 3D volumetric raymarcher (IsInferno) uses a pure smooth bounding sphere of radius 1.22
// with analytical ray-sphere entry/exit so proxy-mesh normals and vertex bumps can never introduce
// contour rings or Fresnel moats across the interior of the fireball.
float multiFrontReach(in vec3 dir) {
    if (m_AboveWater > 0.5) {
        return 1.0;
    }
    if (m_IsInferno > 0.5) {
        return 1.22;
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
    return clamp(reach, 0.25, 1.32);
}

// Smooth analytic asymmetric contraction during underwater bubble collapse: hydrostatic pressure
// indents the lower pole upward (re-entrant water jet) while pinching the waist asymmetrically.
vec3 smoothCollapseShape(in vec3 dir) {
    if (m_IsInferno > 0.5 && m_AboveWater < 0.5) {
        return dir * 1.22;
    }
    float reach = multiFrontReach(dir);
    if (m_AboveWater > 0.5 || m_Collapse <= 0.001) {
        return dir * reach;
    }
    vec3 asym = length(m_AsymDir) > 0.001 ? normalize(m_AsymDir) : vec3(0.0, 1.0, 0.0);
    vec3 refAxis = abs(asym.y) < 0.9 ? vec3(0.0, 1.0, 0.0) : vec3(1.0, 0.0, 0.0);
    vec3 ortho1 = normalize(cross(refAxis, asym));
    vec3 ortho2 = cross(asym, ortho1);

    float c = clamp(m_Collapse, 0.0, 1.0);
    float u = dot(dir, asym);
    float x = dot(dir, ortho1);
    float y = dot(dir, ortho2);

    float jetCup = smoothstep(0.24, -0.95, u);
    float quadAsym = (x * x - y * y) * cos(m_Phase) + (2.0 * x * y) * sin(m_Phase);
    float radial = 1.0 - 0.36 * c * jetCup + 0.11 * c * (1.0 - u * u) + 0.16 * c * quadAsym;
    return dir * (reach * radial) + asym * (0.24 * c * jetCup * reach);
}

float displacementAt(in vec3 dir) {
    if (m_AboveWater > 0.5) {
        vec3 q = vec3(dir.x * 2.2, dir.y * 1.4 - m_Age * 1.8, dir.z * 2.2) + vec3(m_Phase);
        float swell = smoothSwell(q);
        float taper = smoothstep(0.0, 0.28, max(dir.y, 0.0));
        return (swell - 0.5) * m_Turbulence * taper;
    }
    vec3 base = smoothCollapseShape(dir);
    float baseLen = max(0.20, length(base));
    if (m_IsInferno > 0.5) {
        return 0.0;
    }
    float freq = m_IsCavity > 0.5 ? 1.58 : 1.48;
    vec3 q = base * freq - dir * (m_RollOffset * 0.54) + vec3(0.0, -m_Age * 0.30, m_Phase);
    float swell = smoothSwell(q);
    return baseLen * (swell - 0.36) * m_Turbulence;
}

vec3 displacedPoint(in vec3 dir) {
    vec3 base = smoothCollapseShape(dir);
    vec3 outDir = length(base) > 0.0001 ? normalize(base) : dir;
    return base + outDir * displacementAt(dir);
}

void main() {
    vec3 dir = length(inPosition) > 0.0001 ? normalize(inPosition) : normalize(inNormal);
    vec3 baseCenter = smoothCollapseShape(dir);
    float disp = displacementAt(dir);
    vec3 outDir = length(baseCenter) > 0.0001 ? normalize(baseCenter) : dir;
    vec3 displaced = baseCenter + outDir * disp;

    vec3 helper = abs(dir.y) < 0.92 ? vec3(0.0, 1.0, 0.0) : vec3(1.0, 0.0, 0.0);
    vec3 t1 = normalize(cross(helper, dir));
    vec3 t2 = cross(dir, t1);
    float eps = 0.06;
    vec3 d1 = normalize(dir + t1 * eps);
    vec3 d2 = normalize(dir + t2 * eps);

    // Noise-free smooth silhouette normal for artifact-free grazing Fresnel falloff
    vec3 b1 = smoothCollapseShape(d1);
    vec3 b2 = smoothCollapseShape(d2);
    vec3 geomLocalNormal = normalize(cross(b2 - baseCenter, b1 - baseCenter));
    if (dot(geomLocalNormal, dir) < 0.0) {
        geomLocalNormal = -geomLocalNormal;
    }

    vec3 p1 = displacedPoint(d1);
    vec3 p2 = displacedPoint(d2);
    vec3 perturbedNormal = normalize(cross(p2 - displaced, p1 - displaced));
    if (dot(perturbedNormal, geomLocalNormal) < 0.0) {
        perturbedNormal = -perturbedNormal;
    }
    float normalBlend = m_IsCavity > 0.5 ? 0.50 : 0.40;
    vec3 softLocalNormal = normalize(mix(geomLocalNormal, perturbedNormal, normalBlend));

    vec4 worldPos4 = g_WorldMatrix * vec4(displaced, 1.0);
    vWorldPos = worldPos4.xyz;

    // Cofactor adjugate of the 3x3 world transform: exact normal transform under non-uniform
    // axial scaling and exact world-to-local ray transform without requiring GLSL 150 inverse().
    mat3 worldM = mat3(g_WorldMatrix[0].xyz, g_WorldMatrix[1].xyz, g_WorldMatrix[2].xyz);
    vec3 c0 = cross(worldM[1], worldM[2]);
    vec3 c1 = cross(worldM[2], worldM[0]);
    vec3 c2 = cross(worldM[0], worldM[1]);
    float det = dot(worldM[0], c0);
    float invDet = abs(det) > 1e-8 ? 1.0 / det : 0.0;
    float signDet = det < 0.0 ? -1.0 : 1.0;

    vec3 wn = (c0 * softLocalNormal.x + c1 * softLocalNormal.y + c2 * softLocalNormal.z) * signDet;
    vec3 gn = (c0 * geomLocalNormal.x + c1 * geomLocalNormal.y + c2 * geomLocalNormal.z) * signDet;
    vWorldNormal = length(wn) > 1e-8 ? normalize(wn) : vec3(0.0, 1.0, 0.0);
    vGeomNormal = length(gn) > 1e-8 ? normalize(gn) : vWorldNormal;

    vec3 worldRay = vWorldPos - g_CameraPosition;
    vec3 localRay = vec3(dot(c0, worldRay), dot(c1, worldRay), dot(c2, worldRay)) * invDet;
    // When the camera flies inside the 1.22 bounding sphere, project front-hemisphere vertices
    // with eyeZ < 1.35 m onto the z_eye = 1.35 m plane so front faces never near-clip while
    // preserving normal front-face hardware depth occlusion against submerged hulls.
    if (m_IsInferno > 0.5 && m_AboveWater < 0.5 && length(g_CameraDirection) > 0.5) {
        vec3 camFwd = normalize(g_CameraDirection);
        float eyeZ = dot(worldRay, camFwd);
        if (eyeZ < 1.35) {
            vec3 camLocal = displaced - localRay;
            worldRay += camFwd * (1.35 - eyeZ);
            vWorldPos = g_CameraPosition + worldRay;
            localRay = vec3(dot(c0, worldRay), dot(c1, worldRay), dot(c2, worldRay)) * invDet;
            displaced = camLocal + localRay;
        }
    }
    vWorldUpRow = vec3(g_WorldMatrix[0].y, g_WorldMatrix[1].y, g_WorldMatrix[2].y);
    vWorldCenterY = g_WorldMatrix[3].y;
    vLocalDir = dir;
    vLocalPos = displaced;
    vLocalRayDir = localRay;
    vDisplacement = disp;
    gl_Position = g_WorldViewProjectionMatrix * vec4(displaced, 1.0);
}
