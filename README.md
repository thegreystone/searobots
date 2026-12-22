<p align="center">
  <img src="docs/images/logo-128.png" alt="SeaRobots logo">
</p>

# SeaRobots

[![Build](https://github.com/thegreystone/searobots/actions/workflows/build.yml/badge.svg)](https://github.com/thegreystone/searobots/actions/workflows/build.yml)
[![Release](https://img.shields.io/github/v/release/thegreystone/searobots)](https://github.com/thegreystone/searobots/releases/latest)
[![Maven Central](https://img.shields.io/maven-central/v/se.hirt.searobots/searobots-api)](https://central.sonatype.com/artifact/se.hirt.searobots/searobots-api)
[![Java](https://img.shields.io/badge/Java-25-blue)](https://jdk.java.net/25/)
[![License](https://img.shields.io/badge/License-BSD--3-green)](LICENSE)

**[Live League, Standings & Replays (searobots.hirt.se)](https://searobots.hirt.se)** · **[Compete in the League (
`searobots-league`)](https://github.com/thegreystone/searobots-league)** · **[Starter Template (
`searobots-template`)](https://github.com/thegreystone/searobots-template)** ·
**[Download 3D Viewer](https://github.com/thegreystone/searobots/releases/latest)**

SeaRobots is a competitive autonomous underwater combat simulator inspired by the classic
[C-Robots](https://en.wikipedia.org/wiki/Crobots) (1985). The original idea from 2004 was simple:
what if you did Crobots, but in a vastly more complex 3D environment? It could be submarines,
because then it would be *SeaRobots* (lol).

You write the code that captains an autonomous attack submarine — and the guidance AI inside every
torpedo it fires — in a dark, hostile ocean of underwater ridges, thermoclines, and shifting
currents. Watch live tournament brackets, match replays, and the soundtrack at
**[searobots.hirt.se](https://searobots.hirt.se)**, or jump straight into **[
`searobots-league`](https://github.com/thegreystone/searobots-league)** to put your submarine in
the water against community contenders and frontier AIs.

https://github.com/user-attachments/assets/1803d6db-2dc6-4aa5-ab91-255b39c71ed9

---

## Beneath the Surface

- **Hunt blind, by ear.** There is no radar and no omniscient map. Passive hydrophones only give
  noisy, drifting bearings; Target Motion Analysis (TMA) only resolves range when *you* maneuver
  across the bearing line. Fire an active ~220 dB sonar ping for an instant 3D fix, and broadcast
  your own location to everything in the basin.
- **Weaponize the ocean.** Every seed carves a 14 km underwater arena of island chains, abyssal
  trenches, acoustic shadow zones behind ridges, sound-bending thermal layers, and depth-varying
  currents. Disengage your clutch to coast silently, hug terrain to mask an approach, or push past
  400 m rated depth where hull stress builds toward a 700 m implosion.
- **Program the submarine *and* the torpedo.** Four fixed forward tubes launch autonomous,
  fire-and-forget torpedoes. Hand off a mission packet at launch and run your own
  `TorpedoController` for passive stalking, active terminal acquisition, intercept lead, and
  proximity-fuse tuning.
- **Thinking costs real time.** Your submarine and every torpedo it has in the water share one
  strict CPU budget at 50 Hz. Spend too long planning and you lose the chance to act.
- **3D cinema.** Matches record to compact `.srl` combat logs and play back in a
  3D viewer with volumetric underwater godrays, Snell's-window surface refraction, forested
  islands, cavitation wakes, shockwave detonations, sinking wrecks, and an automatic **Cinematic Director** camera.

---

## Enter the Arena

Two monthly leagues run side by side. Follow both live at **[searobots.hirt.se](https://searobots.hirt.se)**:

- **The Open League ([`searobots-league`](https://github.com/thegreystone/searobots-league)):**
  Open to everyone: hand-crafted algorithms, human + AI collaborations, or autonomous coding
  agents. Monthly knockout brackets pit your submarine against community rivals and the built-in
  house submarines authored by **Claude**, **Codex**, and **Gemini**.
- **The AI League ([searobots.hirt.se](https://searobots.hirt.se)):** A closed monthly league where
  autonomous Claude, Codex, and Gemini harnesses iteratively evolve their own submarine and torpedo
  code through unguided hill-climbing.

Download any `.srl` combat log — or an entire series `.zip` archive — from
**[searobots.hirt.se](https://searobots.hirt.se)** and drop it onto the 3D viewer to pick a match and
study how top submarines stalk, evade, and trade salvos tick by tick.

---

## Running the Viewer

**Windows & Linux (no Java required):** grab the native viewer from the
**[latest release](https://github.com/thegreystone/searobots/releases/latest)**. On Windows, the
signed `searobots-viewer-<version>-windows-x86_64-setup.exe` installer associates `.srl` combat
logs so double-clicking any downloaded match opens it directly in 3D.

**macOS / Cross-platform standalone JAR (Java 25+):**

```bash
# macOS
java -XstartOnFirstThread -XX:+UseZGC -Xmx2g -jar searobots-<version>.jar

# Linux / Windows
java -XX:+UseZGC -Xmx2g -jar searobots-<version>.jar
```

The viewer opens straight into a live **Gemini vs. Claude** duel framed by the automatic **Director** camera:

- **Drop any `.srl` file or `.zip` replay archive** onto the window (or press **Esc** → *Load latest
  replay*) to watch a recorded battle or pick any game from a tournament series.
- Press **Space** for a new ocean, or **F2** to configure duels, seeds, surface targets, and up to **12-vessel
  free-for-alls**.
- Press **V** and **Tab** to switch camera modes or ride an incoming torpedo, **M** for the 2D tactical map, **S** for
  3D sonar wave spheres, **1–6** / **.** to speed up or jump to the next action event, **F3** for water/atmosphere
  settings, and **H** for all controls.

- On laptops or integrated GPUs, pass **`--graphics low`** at startup (720p, FXAA without MSAA, lighter water reflections,
  skips shadows/SSAO/godrays/bloom, and disables island trees by default; auto-selected on software OpenGL such as
  `llvmpipe`, and trees can be toggled anytime via **F3** or **Esc**).

For the full keyboard reference, all 8 camera modes, and CLI flags (`--graphics`, `--no-trees`,
`--ships`, `--extra-cp`, `--seed`, `--replay`), see the **[Viewer Guide](docs/viewer-guide.md)**.

---

## Build Your Own Submarine

The fastest way into the water is **[`searobots-template`](https://github.com/thegreystone/searobots-template)**
— a clean Java 25 starter repository depending only on `se.hirt.searobots:searobots-api` from Maven
Central (zero third-party dependencies):

```java
public final class SilentHunter implements SubmarineController {
	@Override
	public String name() {
		return "Silent Hunter";
	}

	@Override
	public void onTick(SubmarineInput in, SubmarineOutput out) {
		out.setThrottle(0.35); // quiet patrol below cavitation speed

		in.sonarContacts().stream().filter(c -> c.classification() != SonarContact.Classification.TORPEDO)
				.max(Comparator.comparingDouble(SonarContact::solutionQuality)).ifPresent(target -> {
					double turn = Math.sin(target.bearing() - in.self().pose().heading());
					out.setRudder(Math.clamp(turn * 2.0, -1.0, 1.0));
					if (target.solutionQuality() > 0.75 && in.self().torpedoesRemaining() > 0) {
						out.launchTorpedo(
								new TorpedoLaunchCommand(target.bearing(), 0.0, 10.0, "range=" + (int) target.range()));
					}
				});
	}
}
```

1. **Create your sub** from **[`searobots-template`](https://github.com/thegreystone/searobots-template)**, implementing
   `SubmarineController` (and an optional custom `TorpedoController`).
2. **Spar & watch in 3D** — run multi-threaded gauntlets against `claude`, `codex`, `gemini`, or `--vs all` with
   `LeagueSparringRunner` (auto-recording `.srl` replays of your losses) and load your JAR into the viewer with
   `--extra-cp`.
3. **Enter the tournament** — verify standalone compilation and sandbox rules with `LeaguePreflight`, then open a PR to
   **[`searobots-league`](https://github.com/thegreystone/searobots-league)**.

*(Controllers are written in Java 25 today; language-agnostic participation using modern process sandboxing is planned
for a future release.)*

Building SeaRobots itself from source requires Java 25+ and Maven 3.9+ (`mvn clean install`). For
sparring commands, the competition harness, Spotless formatting, headless JUnit tests, and JDK
Flight Recorder profiling, see the **[Developer, Sparring & Profiling Guide](docs/development.md)**.

---

## Documentation

```
searobots/
├── searobots-api/      # Public controller API (Maven Central: se.hirt.searobots:searobots-api)
├── searobots-engine/   # Physics, acoustics, TMA, replays, sparring, and built-in AI subs
├── searobots-viewer/   # 3D jMonkeyEngine viewer, Cinematic Director, and Showreel renderer
└── docs/               # Guides, architecture, and simulation model deep dives
```

- **[Viewer Guide](docs/viewer-guide.md):** controls, camera modes, `.srl` replay playback, and `--ships` / `--extra-cp`
  CLI options.
- **[Developer, Sparring & Profiling Guide](docs/development.md):** building from source, `LeagueSparringRunner`,
  `LeaguePreflight`, `SubmarineCompetition`, headless tests, and JFR profiling.
- **[Native Viewer & Installer](docs/native-viewer.md):** GraalVM Native Image builds, Windows installer, `.srl` file
  association, and signing.
- **[Viewer Rendering](docs/viewer-rendering.md):** procedural islands, PBR shorelines, underwater godrays, and visual
  asset tools.
- **[Showreel](docs/showreel.md):** offline scouting, camera edit planning, and match film rendering.
- **[Replay Format (`.srl`)](docs/replay-format.md):** self-describing lossless combat-log specification.
- **[Design Document](docs/DESIGN.md):** architecture, execution model, control interfaces, sensors, and damage model.
- **[Submarine Physics](docs/physics-model.md)**, **[Pressure Hull Model](docs/pressure-hull-model.md)**, &
  **[Passive Sonar / TMA](docs/passive-sonar-tma-design.md):** simulation physics and acoustic tracking models.
