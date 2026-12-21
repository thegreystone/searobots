# Developer, Sparring & Profiling Guide

Reference for building SeaRobots from source, developing and sparring external or built-in
submarine controllers, running full competitions, and profiling the engine with JDK Flight Recorder.

- To compete in the monthly tournament without touching engine internals, start from
  [`searobots-template`](https://github.com/thegreystone/searobots-template) and register in
  [`searobots-league`](https://github.com/thegreystone/searobots-league).
- Live brackets, standings, and downloadable `.srl` match replays are at
  [searobots.hirt.se](https://searobots.hirt.se).

---

## Building from Source

Requires **Java 25+** and **Maven 3.9+**.

```bash
mvn clean install
```

To run only the headless engine test suite:

```bash
mvn test -pl searobots-engine
```

### Code Formatting (Spotless)

Java formatting is enforced during the Maven `validate` phase by
[Spotless](https://github.com/diffplug/spotless) using the Eclipse JDT profile in
`config/formatter/searobots-formatting.xml` (borrowed from OpenJDK Mission Control: tabs, 120
columns). Unformatted code fails the build; fix formatting automatically with:

```bash
mvn spotless:apply
```

- **IntelliJ IDEA:** *Settings > Editor > Code Style > Java > Import Scheme > Eclipse XML Profile*
- **Eclipse:** *Preferences > Java > Code Style > Formatter > Import*

---

## Developing a Submarine Controller

Submarines implement `se.hirt.searobots.api.SubmarineController` (and optionally supply a custom
`TorpedoController` via `createTorpedoController()`) against `se.hirt.searobots:searobots-api` on
Maven Central:

```xml
<dependency>
    <groupId>se.hirt.searobots</groupId>
    <artifactId>searobots-api</artifactId>
    <version>0.1.5</version>
</dependency>
```

1. **Standalone repository (recommended for the Open League):** Create a repo from
   [`searobots-template`](https://github.com/thegreystone/searobots-template). League submissions
   compile cleanly with `javac --release 25 -proc:none` against `searobots-api` and standard JDK
   math/collections/time APIs only (no third-party dependencies, reflection, threads, I/O, or
   engine internals).
2. **Built-in engine controller:** Add a subpackage under `se.hirt.searobots.engine.ships`,
   implement `name()`, `shortName()`, `onMatchStart()`, `onTick()`, and optional
   `createTorpedoController()`, add tests extending `SurvivalTest` and `WorldNavigationTest`, and
   register the controller in `ControllerLoader.BUILT_INS`.

Torpedoes exit four fixed forward launch tubes in the submarine's current heading and pitch and
operate autonomously after ejection using the `TorpedoLaunchCommand` mission string. Your submarine
and all of its active torpedoes share the same per-tick and per-match CPU budget.

---

## Local Sparring (`LeagueSparringRunner`)

`LeagueSparringRunner` runs reproducible, multi-threaded Best-of-N combat series (default 33 games)
with alternating spawn slots, league CPU/exception guardrails
(`SimulationLoop.ControllerLimits.leagueDefaults()`), optional clinch early-exit, and automatic
`.srl` replay recording:

```bash
# Spar 33 games against Claude and save .srl replays of any losses
java -cp searobots-api/target/classes:searobots-engine/target/classes \
  se.hirt.searobots.engine.LeagueSparringRunner \
  --sub com.example.MySubmarine \
  --extra-cp ../my-sub/target/my-sub-1.0-SNAPSHOT.jar \
  --vs claude --games 33 --record-losses target/replays

# Run a full gauntlet against all built-in combat subs (default, gemini, claude, codex)
java -cp searobots-api/target/classes:searobots-engine/target/classes \
  se.hirt.searobots.engine.LeagueSparringRunner \
  --sub com.example.MySubmarine \
  --extra-cp ../my-sub/target/my-sub-1.0-SNAPSHOT.jar \
  --vs all --seed deadbeef --record-losses target/replays
```

*(On Windows PowerShell / `cmd.exe`, separate `-cp` entries with `;` instead of `:`, or pass
`--extra-cp` which accepts commas, `;`, or `:`.)*

Key options:

- `--sub <FQCN|alias>`: challenger controller to evaluate
- `--vs <claude|codex|gemini|default|drone|all|FQCN>`: opponent or full built-in gauntlet (`all`)
- `--games <N>` (default `33`), `--clinch` (stop once Best-of-N is decided), `--seed <hex>`
- `--combat-minutes <M>` (default `120`), `--threads <N>`, `--no-league-limits`
- `--record-losses <dir>` or `--record-all <dir>`: write `.srl` replays you can drop straight into
  the 3D viewer. Recorded sparring matches continue for 25 seconds after the deciding tick to show
  the aftermath, while freezing the match outcome and telemetry at the deciding tick.

---

## League Pre-Flight Check (`LeaguePreflight`)

Before opening a registration PR to
[`searobots-league`](https://github.com/thegreystone/searobots-league), run `LeaguePreflight` from
your submarine repository root to verify standalone `javac --release 25 -proc:none` compilation,
scan bytecode via JDK 25 `java.lang.classfile` for forbidden APIs, run a guarded 2-seed smoke
check, and print a ready-to-paste `entries/<slug>.json` manifest:

```bash
java -cp /path/to/searobots-api.jar:/path/to/searobots-engine.jar \
  se.hirt.searobots.engine.LeaguePreflight \
  --sub com.example.MySubmarine --manifest
```

---

## Two-Phase Competition Harness (`SubmarineCompetition`)

`SubmarineCompetition` evaluates navigation and head-to-head combat across 5 deterministic seeds
derived from a master seed:

```bash
# Random master seed
mvn exec:java -pl searobots-engine \
  -Dexec.mainClass=se.hirt.searobots.engine.SubmarineCompetition

# Reproducible master seed
mvn exec:java -pl searobots-engine \
  -Dexec.mainClass=se.hirt.searobots.engine.SubmarineCompetition \
  -Dexec.args="deadbeef"

# Combat phase only (skip navigation for faster iteration)
mvn exec:java -pl searobots-engine \
  -Dexec.mainClass=se.hirt.searobots.engine.SubmarineCompetition \
  -Dexec.args="deadbeef --combat-only"
```

- **Navigation phase** (5 seeds, 40 minutes each): solo runs through two mandatory waypoints per
  seed, scored head-to-head on objectives reached (`1 pt` first WP, `+3 pt` second WP), stealth
  (operating depth and noise), efficiency, and survival. *(Note: `SubmarineCompetition` currently
  computes head-to-head navigation points when `competitors.size() == 2`.)*
- **Combat phase** (same 5 seeds, up to 2 hours each, 8 torpedoes per sub): every pair fights on
  each seed. Killing the enemy awards `5 pts` and surviving awards `5 pts` (timeout draw = `5/5`,
  mutual kill = `5/5`). A match terminates early as soon as at most one submarine is alive and no
  torpedoes remain running in the water.

---

## Programmatic Headless Combat Test

To step or assert on a match inside JUnit, drive `SimulationLoop` directly on the calling thread:

```java
@Test
void mySubVsDefault() {
	long seed = 0x1e001L;
	var world = new WorldGenerator().generate(MatchConfig.withDefaults(seed));

	var sim = new SimulationLoop();
	sim.setSpeedMultiplier(1_000_000); // unthrottled (1x paces to real-time 50 Hz)

	var controllers = List.<SubmarineController>of(new MySubmarine(), new DefaultAttackSub());
	var configs = List.of(VehicleConfig.submarine(), VehicleConfig.submarine());

	sim.run(world, controllers, configs, new SimulationListener() {
		@Override
		public void onTick(long tick, List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps) {
			if (tick % 5_000 == 0 && subs.size() >= 2) {
				System.out.printf("tick=%d  %s hp=%d  %s hp=%d  torps=%d%n",
						tick, subs.get(0).name(), subs.get(0).hp(),
						subs.get(1).name(), subs.get(1).hp(), torps.size());
			}
			if (tick >= 30_000) { // cap at 10 simulated minutes
				sim.stop();
			}
		}

		@Override
		public void onMatchEnd() {
		}
	});
}
```

- `MatchConfig.withDefaults(seed)` configures 50 Hz ticks, 8 torpedoes, 1000 HP, 50 m blast radius,
  -400 m rated depth, and -700 m crush depth in a 7 km radius circular battle area.
- Open the same hex seed in the 3D viewer (**F2**) to inspect maneuvers and torpedo trajectories
  visually.

---

## JDK Flight Recorder (JFR) Profiling

The simulation engine emits low-overhead custom JFR events (`1 ms` default threshold, stack traces
disabled, zero event allocation when no recording is active):

- `se.hirt.searobots.SimulationTick`: per-tick work duration (excluding pacing sleeps and pauses),
  `correlationId`, `worldSeed`, `tick`, `vehicleCount`, and `torpedoCount`.
- `se.hirt.searobots.SimulationPhase`: per-stage durations (`controller`, `sonar`, `physics`,
  `collision`, `listeners`) with entity ID, owner ID, controller class, HP, and world position.
- `se.hirt.searobots.TerrainMotion`: swept hull-terrain contact and seabed support solver counts,
  HP delta, start/end coordinates, and remaining tick time.

Record a headless sparring run and open `/tmp/searobots.jfr` in **JDK Mission Control** (or inspect
with `jfr print`) to correlate slow ticks with execution samples, allocations, and GC:

```bash
java -XX:StartFlightRecording=filename=/tmp/searobots.jfr,settings=profile,dumponexit=true \
  -cp searobots-api/target/classes:searobots-engine/target/classes \
  se.hirt.searobots.engine.LeagueSparringRunner \
  --sub codex --vs claude --games 4 --threads 1 --seed deadbeef
```

To capture every context event including sub-millisecond ticks, create a zero-threshold `.jfc`
configuration:

```bash
jfr configure --input profile.jfc --output /tmp/searobots-context.jfc \
  '+se.hirt.searobots.SimulationTick#enabled=true' \
  '+se.hirt.searobots.SimulationTick#threshold=0ns' \
  '+se.hirt.searobots.SimulationPhase#enabled=true' \
  '+se.hirt.searobots.SimulationPhase#threshold=0ns' \
  '+se.hirt.searobots.TerrainMotion#enabled=true' \
  '+se.hirt.searobots.TerrainMotion#threshold=0ns'
```
