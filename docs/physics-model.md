# Submarine Physics Model

## Overview

The physics engine is a simplified Fossen 6-DOF model, reduced to the
axes that matter for gameplay. The core equation is:

    M * v_dot + C(v) * v + D(v) * v + g(eta) = tau

See `SubmarinePhysics.java` for the implementation and `VehicleConfig`
for tunable parameters.

## References

- Fossen "Handbook of Marine Craft Hydrodynamics" 2nd ed 2021 (canonical formulation)
- Thune "Simulation of Submarine Manoeuvring" KTH/FOI 2015 (practical implementation, verified against FOI software)
- Prestero MIT thesis on REMUS AUV (coefficient derivation for torpedo-shaped hulls)
- Gertler & Hagen 1967 NSRDC Report 2510 (classic coefficient dataset)
- Turning circle reference: https://oe3036.hydratech.in/ch_06/ch_06_turning_circle.html
- Practical turning data: https://captsschaudhari.com/2020/05/14/turning-circle/

## Implemented Features

### Surge (forward motion)

- Quadratic drag: `dragCoeff * v * |v|`
- Thrust with first-order lag (slew-limited throttle)
- Reverse thrust at reduced effectiveness (0.3x)
- Windmilling prop drag at zero throttle

### Yaw (turning)

- Rudder lift: `0.5 * rho * v^2 * A * Cl(alpha) * arm`
- Lift coefficient with stall (linear below stallAngle, reduced above)
- **First-order yaw rate filter**: yaw rate exponentially approaches
  the steady-state value with time constant tau. This gives:
    - Gradual buildup when rudder is applied
    - Smooth decay when rudder is centered
    - Realistic overshoot in zigzag maneuvers
    - Unconditionally stable (no oscillation risk)
- Speed-dependent effective inertia: centrifugal resistance at high
  speed creates wider turning circles (matching real submarine data)
- Time constant: tau ~ I / (D * v), giving ~8s at patrol speed, ~15s at low speed

### Pitch (depth control via stern planes)

- Same lift model as rudder
- Same first-order filter as yaw
- Hydrostatic restoring moment: `mass * g * BG * sin(pitch)`
  (metacentric height ~1.0m pulls pitch back to level)

### Heave (vertical motion)

- Ballast buoyancy: 0.5 = neutral, <0.5 = heavy (sink), >0.5 = light (rise)
- Ballast slew rate (takes ~2.5s for emergency blow from neutral to full)
- Vertical drag: quadratic, large cross-section

### Noise model

- Base source level in dB
- Speed-dependent flow noise
- Cavitation (speed + depth dependent)
- Reverse thrust cavitation
- Hull scraping noise on terrain contact
- Surface proximity noise
- Ballast change noise
- Clutch-disengaged noise reduction

### Control surface slew rate (2026-03-20)

Rudder and stern planes slew at 0.57/s (full sweep -1 to +1 in ~3.5 seconds).
Prevents instant rudder snapping and rewards planning turns ahead.

### Control surface flow noise (2026-03-20)

Deflected rudder/planes create turbulent wake noise proportional to
`speed^2 * deflection^2`. Up to ~8 dB at flank speed with full deflection.
Creates a stealth-vs-agility trade-off: hard maneuvering at speed is loud.

| Speed  | Rudder 10% | Rudder 35% | Rudder 56% | Rudder 100% |
|--------|------------|------------|------------|-------------|
| 3 m/s  | +0.0 dB    | +0.0 dB    | +0.1 dB    | +0.3 dB     |
| 7 m/s  | +0.0 dB    | +0.2 dB    | +0.6 dB    | +1.7 dB     |
| 15 m/s | +0.1 dB    | +1.0 dB    | +2.5 dB    | +8.0 dB     |

## Not Yet Implemented

These are listed in priority order for future development:

### Tier 1: High gameplay impact

- **Speed loss during turns**: The increased drift angle creates drag that
  slows the sub 25-33% during hard turns. Would make aggressive turning
  costly and reward smooth navigation.
- **Sway dynamics / drift angle**: The sub doesn't travel where it points
  during turns. Needed for zigzag test overshoot (currently zero) and
  more realistic turning trajectory.

### Tier 2: Medium gameplay impact

- **Cross-flow drag along hull**: The dominant source of non-linear turning
  resistance. Integral of local drag forces along hull strips. Creates
  speed loss and more accurate turning dynamics.
- **Roll dynamics**: Heel during turns (submarines heel opposite to surface
  ships due to sail). Mostly cosmetic for the 3D viewer. Restoring
  moment from metacentric height.
- **Depth-dependent buoyancy**: Hull compression at depth reduces
  displacement slightly, making the sub marginally heavy. Small effect
  but makes deep water feel more dangerous.

### Tier 3: Full model (if needed)

- **Full Fossen 6x6 matrix**: Off-diagonal added mass, full Coriolis
  matrix C(v), 6x6 damping matrix. Only if diagonal approximation
  produces visible artifacts.
- **Propeller wash on rudder**: Increased rudder effectiveness at high
  thrust (prop wash accelerates flow over rudder).
- **Non-linear yaw damping**: Nr|r| * r * |r| term for large yaw rates.
- **Horse-shoe vortex from sail**: Trailing vortex creates additional
  yaw moment (Thune thesis Section 4.4).

## Hull Geometry (2026-03-20)

75m attack submarine (scaled from 132m model to 75m x 12m x 10m):

| Parameter   | Value          | Notes                                 |
|-------------|----------------|---------------------------------------|
| Length      | 75m            | hullHalfLength = 37.5m                |
| Beam        | 12m            | hullHalfBeam = 6.0m                   |
| Height      | ~10m           | Non-uniform scale from original model |
| Dry mass    | 2,500 tonnes   |                                       |
| Max speed   | 15 m/s (29 kn) | sqrt(thrust/drag)                     |
| Rudder arm  | 30m            | Rudder near stern                     |
| Rudder area | 6 m^2          |                                       |

**3D model**: `submarine-hybrid.obj` scaled non-uniformly (X/Z=0.4, Y=0.567).
Rudders and prop duct compressed 60% to correct distortion from non-uniform scale.
Pivot points adjusted for new geometry.

## Characterization Results

Run `PhysicsCharacterization.java`, `TurnCircleMatrix.java`, and
`TurnRadiusTableTest.java` for comprehensive verification.

**STATUS: Physics retuning in progress (2026-03-20).** The VehicleConfig
was updated for the 75m hull but turn radius and other characteristics
have not been fully validated. The turn radius table below is from the
PREVIOUS 65m hull and needs regeneration.

### Turn radius table (previous 65m hull, optimal rudder 0.35)

Measured with `TurnRadiusTableTest.java`:

| Speed  | Turn Radius | Turn Rate  |
|--------|-------------|------------|
| 2 m/s  | 648m        | 0.15 deg/s |
| 5 m/s  | 416m        | 0.66 deg/s |
| 7 m/s  | 403m        | 0.98 deg/s |
| 10 m/s | 433m        | 1.32 deg/s |
| 15 m/s | 530m        | 1.62 deg/s |

These radii are too large (should be ~150-300m for a 75m sub per
research: 2-4x hull length). The main lever is `rudderArm` (now 30m
for the 75m hull vs 12m for the old 65m hull).

### Target characterization (75m hull)

- Turn radius at patrol speed (~7 m/s): 150-300m
- Turn radius at max speed (15 m/s): 300-400m
- Tactical diameter: 2-4x hull length (150-300m)

### Speed

| Throttle | Speed    | Knots  |
|----------|----------|--------|
| 10%      | ~4.6 m/s | ~9 kn  |
| 25%      | ~7.5 m/s | ~15 kn |
| 40%      | ~9.5 m/s | ~18 kn |
| 100%     | 15.0 m/s | 29 kn  |

### Pitch equilibrium

| Planes | Equilibrium Pitch |
|--------|-------------------|
| 10%    | 7 deg             |
| 25%    | 18 deg            |
| 50%    | 37 deg            |
| 100%   | 24 deg (stall)    |

### Emergency ballast blow

From -200m: surfaces in ~3.5 minutes. Ballast reaches full in 2.5s.
Terminal vertical speed: 0.88 m/s.
