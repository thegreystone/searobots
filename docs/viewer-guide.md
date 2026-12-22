# Viewer Guide

Complete reference for launching `searobots-viewer`, replaying `.srl` combat logs, keyboard and
mouse controls, camera modes, and command-line ship configuration.

For procedural island scenery, PBR materials, underwater godrays, and visual asset tools, see
[Viewer Rendering](viewer-rendering.md). For native binary builds, the Windows installer, and
Authenticode signing, see [Native Viewer & Installer](native-viewer.md).

---

## Launching the Viewer

### Native Executables (Windows & Linux, no Java required)

Download the native installer or portable archive from the
[latest release](https://github.com/thegreystone/searobots/releases/latest):

- **Windows installer:** `searobots-viewer-<version>-windows-x86_64-setup.exe` (associates `.srl`
  combat logs so double-clicking any replay opens it directly in 3D)
- **Windows portable:** `searobots-viewer-<version>-windows-x86_64.zip`
- **Linux portable:** `searobots-viewer-<version>-linux-x86_64.tar.gz`

### Cross-Platform Standalone JAR (Java 25+)

Use `searobots-<version>.jar` from the
[latest release](https://github.com/thegreystone/searobots/releases/latest) on macOS, or on any
platform when dynamically loading external controller JARs via `--extra-cp`:

```bash
# macOS
java -XstartOnFirstThread -XX:+UseZGC -Xmx2g -jar searobots-<version>.jar

# Linux / Windows
java -XX:+UseZGC -Xmx2g -jar searobots-<version>.jar
```

Generational ZGC (`-XX:+UseZGC` on Java 25) keeps garbage-collection pauses short. Pass a hex seed
(as displayed in the window title bar and the **F2** dialog) to start on a specific ocean, e.g.
`java -jar searobots-<version>.jar 2c`, or pass a `.srl` path to replay a recorded match.

### From Source

```bash
mvn clean install -DskipTests
mvn exec:exec -pl searobots-viewer
```

Source launches automatically enable `-XX:+UseZGC -Xmx2g` (and `-XstartOnFirstThread` on macOS).
In IntelliJ IDEA, run the shared **SeaRobots Viewer (Maven)** configuration (uses Java 25+ as the
Maven runner JRE and builds changed modules automatically).

> **Note:** From a local build, `searobots-viewer/target/searobots-viewer-<version>-standalone.jar`
> is the self-contained shaded JAR. The primary `searobots-viewer-<version>.jar` published to Maven
> Central is a thin JAR whose dependencies are resolved by Maven.

---

## Replaying `.srl` Combat Logs

Live matches in the viewer are automatically recorded to `./replays` (when running from a checkout)
or to your OS user-data directory (`%LOCALAPPDATA%\SeaRobots\replays`,
`~/.local/share/searobots/replays`, or `~/Library/Application Support/SeaRobots/replays`).

You can open any `.srl` replay or multi-match `.zip` archive (including tournament series bundles
downloaded from [searobots.hirt.se](https://searobots.hirt.se)):

1. **Drag and drop** a `.srl` file — or a `.zip` replay archive — straight onto an open viewer
   window. Multi-match `.zip` archives open an in-viewer match picker showing game outcomes,
   durations, final HP, and spectacle scores (when `manifest.txt` is present), and can be reopened
   anytime via **Esc**.
2. **Double-click** a `.srl` file in Explorer (when installed with the Windows `.srl` file
   association) or drag a `.srl` / `.zip` file onto `searobots-viewer.exe`.
3. **Command palette:** press **Esc** and select **Load latest replay** (or **Select match from
   `<archive>.zip`...** when a series archive is loaded).
4. **Command line:** pass `path/to/match.srl`, `path/to/replays.zip`, or `--replay <path>`.

While a replay is playing, clicking the `REPLAY:` label in the lower-left corner copies its file
path to the clipboard. See [Replay Format](replay-format.md) for the `.srl` specification.

---

## Controls

### Simulation & Playback

| Key   | Action                                                                                   |
|-------|------------------------------------------------------------------------------------------|
| Space | New random map (or skip to next match during an interactive competition)                 |
| P     | Pause / resume                                                                           |
| N     | Step one tick (when paused)                                                              |
| 1-6   | Playback speed: `1x`, `2x`, `4x`, `8x`, `16x`, `24x`                                     |
| 0     | Maximum speed                                                                            |
| .     | Fast-forward at max speed to the next enabled pause event (`D` / `F` / `L`)              |
| F2    | Configure simulation (mode, vessel roster, colors, speed, hex seed)                      |
| F3    | Render settings (water, caustics, godrays, fog, atmosphere)                              |
| F11   | Toggle fullscreen                                                                        |
| Esc   | Command palette (new map, re-run seed, load latest replay, scenarios, toggles, quit)     |

### Camera

| Key        | Action                                                                                                     |
|------------|------------------------------------------------------------------------------------------------------------|
| V          | Cycle camera mode (`Orbit`, `Chase`, `Target`, `Periscope`, `Free Look`, `Fly-by`, `Island Orbit`, `Director`) |
| Tab        | Follow next entity (submarines + active torpedoes). Exits `Director` to `Orbit`; flies to next island in `Island Orbit`. |
| Mouse drag | Orbit / pan (in `Orbit`, `Free Look`, `Island Orbit`, or when the 2D map overlay is open)                  |
| Scroll     | Zoom (in `Orbit`, `Free Look`, `Island Orbit`, or when the 2D map overlay is open)                         |

### Overlays & Event Triggers

| Key   | Action                                                                                       |
|-------|----------------------------------------------------------------------------------------------|
| M     | Toggle 2D tactical map overlay (use mouse wheel or `=` / `-` to zoom, drag to pan)           |
| S     | Toggle sonar pings (2D + 3D expanding acoustic spheres)                                      |
| H     | Show / hide full on-screen controls reference                                                |
| I     | Toggle side telemetry/tactical panels and competition scores (hidden by default)             |
| T     | Toggle recent motion trails                                                                  |
| R     | Toggle full route history                                                                    |
| E     | Toggle submarine contact estimates                                                           |
| W     | Toggle A* navigation waypoints                                                               |
| G     | Toggle high-level strategic waypoints                                                        |
| B     | Toggle debug hull collision volumes                                                          |
| D     | Toggle pause on ship death                                                                   |
| F     | Toggle pause on torpedo firing solution                                                      |
| L     | Toggle pause on torpedo launch                                                               |

### Clipboard

| Key    | Action                             |
|--------|------------------------------------|
| Ctrl+C | Copy current hex seed to clipboard |
| Ctrl+V | Paste hex seed (in the `F2` dialog)|

---

## Camera Modes

- **Director** *(default)*: automatic TV-broadcast camera with event-driven cuts. Cycles through
  low bow-quarter hero passes, close broadside orbits, fly-bys, and periodic north-up tactical
  overviews, while cutting automatically to torpedo launches, terminal approaches, near misses,
  detonations, and sinking wrecks.
- **Orbit**: free spherical orbit around the selected submarine or torpedo (starts 100 m out; clamps
  above the seabed).
- **Chase**: trailing camera behind the vessel along its heading.
- **Target**: chase camera aimed toward the vessel's tracked sonar contact.
- **Periscope**: first-person view from the submarine's sail.
- **Free Look**: detached manual camera preserving your last orbit position.
- **Fly-by**: stationary camera placed ahead of the selected vessel to watch it pass.
- **Island Orbit**: scenic orbit centered on island peaks; press **Tab** for a smooth fly-over to
  the next island.

---

## Vessel Roster & CLI Configuration

Press **F2** to configure matches interactively:

- **Modes:** **Free-for-all** (1 to 12 vessels in the water simultaneously, with quick presets for
  **Duel**, **3-Way FFA**, and **3-Way + 2 Ships**) or **Competition (2-way)**.
- **Built-in vessels:**
  - **Gemini**: Gemini-authored attack submarine and custom torpedo AI *(default slot 1, Green)*
  - **Claude**: Claude-authored attack submarine and custom torpedo AI *(default slot 2, Red)*
  - **Codex**: Codex-authored attack submarine and custom torpedo AI
  - **Default**: reference attack submarine implementation
  - **Sub Drone**: non-combat patrol submarine
  - **Ship Drone (surface)**: noisy surface vessel for target practice or acoustic clutter

Selections persist across map changes and restarts.

### Command-Line Options

| Option               | Description                                                                                      |
|----------------------|--------------------------------------------------------------------------------------------------|
| `<hex-seed>`         | Positional hex seed (e.g. `2c`)                                                                  |
| `<file.srl\|.zip>`   | Positional `.srl` replay file or `.zip` replay archive to play back                              |
| `--seed <hex>`       | Explicit hex world seed (with or without `0x`)                                                   |
| `--replay <file>`    | Explicit `.srl` replay file or `.zip` replay archive path                                        |
| `--ships <spec>`     | Comma-separated roster `name[:color][*count]`, e.g. `"Gemini:green,Claude:red,Codex:blue,Ship Drone*2"` |
| `--ship1 <spec>`     | Slot 1 controller alias, display name, or fully-qualified `SubmarineController` class name       |
| `--ship2 <spec>`     | Slot 2 controller alias, display name, or fully-qualified `SubmarineController` class name       |
| `--extra-cp <paths>` | Comma- or OS-path-separator-delimited JARs or class directories for external controllers (JVM JAR) |
| `--speed <mult>`     | Initial speed multiplier (`1`, `2`, `4`, `8`, `16`)                                              |
| `--graphics <tier>`  | Graphics preset: `high` *(default on hardware GPUs)* or `low` *(auto-selected on software OpenGL such as `llvmpipe`)* — 1280×720, FXAA without MSAA, 256px water reflections, skips shadows/SSAO/godrays/bloom, and disables island trees by default |
| `--no-trees` / `--trees` | Disable or force-enable procedural island trees at startup (also toggleable live via **F3** / **Esc**) |
| `--showreel ...`     | Run offline showreel scouting and video rendering (see [Showreel](showreel.md))                  |

### Loading an External Submarine JAR

With the standalone JVM JAR (`searobots-<version>.jar`), test any compiled controller against the
built-in submarines without rebuilding SeaRobots:

```bash
java -XX:+UseZGC -Xmx2g -jar searobots-<version>.jar \
  --extra-cp ../my-sub/target/my-sub-1.0-SNAPSHOT.jar \
  --ship1 com.example.MySubmarine --ship2 claude --seed 2c
```

Controllers listed in `META-INF/services/se.hirt.searobots.api.SubmarineController` inside an
`--extra-cp` entry are also discovered automatically and added to the **F2** vessel picker.
