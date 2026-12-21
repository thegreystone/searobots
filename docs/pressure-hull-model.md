# Pressure-hull model

`HullPressureModel` applies gradual pressure damage, deterministic catastrophic
failure risk and an absolute depth limit during submarine physics. `SimulationLoop`
passes the match's depth limits and seed to `SubmarinePhysics`; direct construction
of `SubmarinePhysics` uses the default limits and seed zero.

## Intended behavior

- At or above rated depth, there is no pressure damage or implosion risk.
- Below rated depth, damage starts immediately but accumulates gradually. Brief,
  shallow excursions remain practical.
- Approaching the hull's collapse range raises catastrophic implosion risk sharply.
- Existing combat damage and pressure damage weaken the hull, making deep operation
  increasingly dangerous.
- Reaching the configured absolute crush depth destroys the submarine immediately.
- Returning to safe depth stops further pressure damage and risk accumulation; it
  does not repair HP or erase exposure history.
- Torpedoes, surface-locked vehicles and vehicles without ballast are unaffected.
- Dead or forfeited submarines accumulate no further pressure damage or risk;
  existing wreck physics continues normally.

## Physical basis and deliberate simplifications

Hydrostatic pressure increases approximately linearly with depth, so depth can serve
as a pressure proxy without introducing another pressure simulation.
[NOAA explains the depth-pressure relationship](https://oceanservice.noaa.gov/facts/pressure.html).

Operating depth and collapse depth are distinct engineering limits. Pressure-hull
safety margins account for fabrication defects, operational deterioration and
time-dependent material strength. This supports a safe operating rating with a
weakened collapse margin when the hull is damaged.
[Turk Loydu submarine rules, Section 5 B.2](https://www.turkloydu.org/pdf-files/turk-loydu-kurallari/cilt-e/Chapter-111-naval-ship-technology-Submarines-2022.pdf).

The formulas below are gameplay calibration inspired by those principles, rather
than measured failure probabilities. Aggregate HP stands in for pressure-hull
condition, and rated depth remains safe even when damaged. Damage does not recover
simply because the submarine ascends.

## Formulas

Use positive depths in metres: `d = -z`, `R = -ratedDepth`, `C = -crushDepth`.
The defaults are `R = 400 m`, `C = 700 m`, and `maxHP = 1000`.

If `d >= C`, set HP to zero immediately. Otherwise calculate:

```text
effectiveHP = max(0, HP - fractionalPressureDamage)
damageFraction = clamp(1 - effectiveHP / maxHP, 0, 1)
collapseScale = R + (C - R) * (1 - 0.35 * damageFraction)
stress = max(0, (d - R) / (collapseScale - R))

pressureDamageRate = maxHP * 0.01 * stress^2       # HP per second
implosionHazard = (ln(2) / 5) * stress^8           # inverse seconds
```

`collapseScale` is a characteristic hazard depth, not a second hard cutoff. It is
700 m for an undamaged submarine and 647.5 m at half HP. A damaged submarine can
briefly exceed this scale and still escape; 700 m remains the absolute limit.

Damage rises quadratically. Implosion risk rises much more steeply: halving stress
reduces hazard by a factor of 256, while increasing it by 10% roughly doubles hazard.
At stress 1 and constant hull condition, median time to implosion is five seconds.
Ongoing damage further increases the hazard. Both ordinary HP loss and the retained
fractional pressure damage reduce effective hull strength.

Accumulate `pressureDamageRate * dt` as fractional damage. Deduct whole HP when the
accumulator crosses an integer, retaining the remainder. Do not round or impose a
minimum one-HP loss every tick: that would respectively erase mild damage or make
it depend heavily on tick rate.

## Reproducible catastrophic failure

Each submarine has a dedicated deterministic failure threshold derived from the
match seed and entity ID. Draw one uniform value `U` strictly between zero and one:

```text
failureThreshold = -ln(U)
accumulatedHazard = 0

each living-submarine physics step:
    accumulatedHazard += implosionHazard * dt
    if accumulatedHazard >= failureThreshold:
        HP = 0
```

This produces the usual continuous-time probability
`P(implosion) = 1 - exp(-integratedHazard)`. It avoids consuming random numbers on
every tick, isolates pressure randomness from sonar/world randomness, and keeps
outcomes reproducible for the same seed and controls. Rates are per second, with
ordinary integration error as timestep changes.

Keep both accumulated hazard and fractional damage across dives. At safe depth,
hazard and damage rates are zero. Persistent HP loss raises the hazard on later
dives; elapsed hazardous exposure contributes to total failure probability. A
separate recovering "fatigue" timer is unnecessary.

## Initial calibration

These are approximate results for holding a fixed depth for ten seconds with no
previous hazardous exposure. They include pressure damage weakening the hull during
the excursion. HP losses are conditional on surviving the random implosion and
are rounded; integer accounting can differ by one HP.

| Depth | HP lost, initially healthy | Implosion risk, initially healthy | HP lost, initially 50% HP | Implosion risk, initially 50% HP |
|---|---:|---:|---:|---:|
| 450 m | 3 | <0.001% | 4 | <0.001% |
| 500 m | 11 | 0.02% | 16 | 0.10% |
| 550 m | 25 | 0.56% | 37 | 2.65% |
| 600 m | 45 | 5.60% | 67 | 24.66% |
| 650 m | 71 | 30.01% | 107 | 83.65% |
| 690 m | 97 | 70.30% | 146 | 99.83% |
| 700 m or deeper | Immediate destruction | 100% | Immediate destruction | 100% |

This makes a 450-500 m excursion a small cost, 550-600 m a tactical gamble, and
650-690 m an emergency decision that becomes particularly dangerous after damage.
The depth limits are configured through `MatchConfig`; the damage rate, weakening
coefficient and hazard curve are engine calibration constants.

## Implementation and verification

The package-private `HullPressureModel` is owned by `SubmarinePhysics`. Its per-entity
state retains fractional damage, integrated hazard and the seeded failure threshold.
Depth uses the submarine centre, consistently with the public API. The physics step
passes the deeper of the starting centre position and the proposed centre position
after movement, before terrain correction. Terrain repositioning therefore cannot
hide a pressure excursion or rescue a submarine that reaches absolute crush depth.

The initial regression tests isolate pressure through `SimulationLoop`: no current,
no propulsion, neutral ballast, deep flat terrain and one submarine. They check:

1. Ten seconds at rated depth leaves HP unchanged.
2. Ten seconds 50 m below rated depth causes damage while remaining survivable for
   the fixed test seed.
3. Reaching absolute crush depth destroys the hull on that tick.
4. Match-specific rated and crush depths are respected.
5. Crossing crush depth during movement is fatal before terrain correction, and a
   submarine starting beyond crush depth cannot escape within the same tick.

Helper verification checks increasing damage/hazard with depth and existing damage,
fractional damage accumulation, seeded-threshold implosion, repeated excursions,
vehicle exemptions, non-default depth limits and timestep convergence. Rate and
threshold assertions avoid flaky empirical random-death counts.
