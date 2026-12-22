# Native Viewer, Windows Installer & Code Signing

`searobots-viewer` can be compiled ahead-of-time into a standalone native executable using
**GraalVM for JDK 25** (`native-image`), packaged into a Windows installer with `.srl` combat-log
file association via **Inno Setup 6**, and Authenticode-signed with **Certum SimplySign**.

## Contents

- [Viewing Combat Logs](#viewing-combat-logs)
- [Linux Desktop Integration](#linux-desktop-integration)
- [Building Locally](#building-locally)
- [Windows Installer (Inno Setup)](#windows-installer-inno-setup)
- [Signing Windows Artifacts (SimplySign)](#signing-windows-artifacts-simplysign)
- [Windows SmartScreen Notes](#windows-smartscreen-notes)
- [Architecture & Subsystem Notes](#architecture--subsystem-notes)
- [Refreshing Reachability Metadata](#refreshing-reachability-metadata)

## Viewing Combat Logs

Once installed (or extracted from the portable `.zip` / `.tar.gz`), open a `.srl` combat log in any
of five ways:

1. **Double-click in Explorer**: when installed with the `.srl` file association (enabled by default
   in the Windows installer), double-clicking any `.srl` file opens it directly in SeaRobots Viewer.
2. **Drag into a running window**: drag any `.srl` file or `.zip` replay archive from
   Explorer/Finder onto an open viewer window to switch immediately to that replay (or pick a game
   from a multi-match tournament archive).
3. **Drag onto executable**: drag a `.srl` file or `.zip` replay archive onto
   `searobots-viewer.exe`.
4. **Command line**:
   ```bash
   searobots-viewer path/to/match.srl
   searobots-viewer path/to/final-replays.zip
   ```
5. **Command palette**: press `Esc` and click **Load latest replay** (reads newest `.srl` from
   `./replays` when present, or `%LOCALAPPDATA%\SeaRobots\replays` / `~/.local/share/searobots/replays`
   in installed native builds).

## Linux Desktop Integration

The Linux viewer identifies its window as `SeaRobots` (Wayland `app_id` and X11 `WM_CLASS`), so
GNOME and other desktops show **SeaRobots** in the top bar, Alt-Tab and any "not responding"
dialog. To also get the SeaRobots icon and an application-menu entry that opens `.srl` files and
`.zip` replay archives, run this once from the unpacked `.tar.gz`:

```bash
./install-desktop-entry.sh
```

It writes `~/.local/share/applications/searobots-viewer.desktop` (or under `$XDG_DATA_HOME`)
pointing at the folder it was run from, so run it again if you move the folder. To remove the
entry, delete that file.

## Building Locally

### Prerequisites

- **Oracle GraalVM for JDK 25** (`25.0.4+` recommended) set via `GRAALVM_HOME` (or installed under
  `C:\Java\JDKs\graalvm-jdk-25*` on Windows)
- **Maven 3.9+**
- Host C/C++ toolchain:
  - **Windows**: Visual Studio 2022+ / Build Tools with the *Desktop development with C++* workload
  - **Linux**: `gcc`, `glibc-devel`, `zlib-devel`, `freetype-devel`, `fontconfig-devel`, OpenGL/X11/ALSA headers
- **Windows installer (optional)**: [Inno Setup 6](https://jrsoftware.org/isdl.php) (`winget install JRSoftware.InnoSetup`)

### Windows Helper Scripts

From the repository root in `cmd.exe` (or `.ps1` in PowerShell):

```bat
REM Build GUI-subsystem searobots-viewer.exe + portable .zip
scripts\build-native

REM Also compile installer\Output\searobots-viewer-<ver>-windows-x86_64-setup.exe
scripts\build-native -BuildInstaller

REM Debug build with /SUBSYSTEM:CONSOLE so stdout/stderr stay attached to the terminal
scripts\build-native -Console
```

`scripts/build-native.ps1` automatically locates Visual Studio via `vswhere.exe`, loads `vcvars64.bat`,
finds GraalVM 25, refreshes `searobots-viewer.res` (`VS_VERSION_INFO` + embedded multi-size
`installer/searobots.ico`) via `rc.exe`, runs Maven, stages the bundle into `installer/app/`, and
packs `searobots-viewer/target/searobots-viewer-<version>-windows-x86_64.zip`.

### Direct Maven Build (Windows / Linux)

```bash
mvn package -Pnative -DskipTests
```

For console-attached output on Windows without `build-native.ps1`:

```bash
mvn package -Pnative,native-console -DskipTests
```

## Windows Installer (Inno Setup)

[`installer/searobots-viewer.iss`](../installer/searobots-viewer.iss) builds a single-file LZMA2
installer (`searobots-viewer-<version>-windows-x86_64-setup.exe`, ~79 MiB):

- Opens with a borderless fade-in/fade-out splash screen ([`splash.png`](../installer/splash.png),
  click/key-skippable and automatically bypassed in `/SILENT` mode) followed by a dark abyssal-ocean
  wizard (`WizardStyle=modern dark`, `WizardBackColor=#061521`, [`wizard-sidebar.png`](../installer/wizard-sidebar.png),
  and [`wizard-small.png`](../installer/wizard-small.png)) styled to match [searobots.hirt.se](https://searobots.hirt.se/).
- Installs `searobots-viewer.exe` (linked with `/SUBSYSTEM:WINDOWS`, embedded submarine icon, and
  Windows `VersionInfo` metadata), its companion Java2D/AWT DLLs, and a sample combat log
  (`samples\headless-d.srl`).
- Supports both administrative (`Program Files`) and per-user (`%LOCALAPPDATA%\Programs`) install
  modes via `PrivilegesRequiredOverridesAllowed=dialog` and `HKA` registry keys.
- Registers `.srl` (`SeaRobots.Replay` — *SeaRobots Combat Log*) with the SeaRobots icon and
  `"Open with SeaRobots Viewer"` handler (`ChangesAssociations=yes`).
- Adds Start Menu entries for **SeaRobots Viewer**, **Sample Combat Log**, and **Uninstall**, plus
  an optional Desktop shortcut.

## Signing Windows Artifacts (SimplySign)

Pushing a `v*` tag triggers [`.github/workflows/release.yml`](../.github/workflows/release.yml),
which builds and publishes:

- `searobots-<version>.jar` (cross-platform standalone JAR) + Maven Central artifacts
- `searobots-viewer-<version>-linux-x86_64.tar.gz`
- `searobots-viewer-<version>-windows-x86_64.zip` (unsigned from CI)

As in `diskspace`, Windows Authenticode signing and Inno Setup packaging happen post-release on the
maintainer's machine via [`scripts/sign-release.ps1`](../scripts/sign-release.ps1) because Certum
cloud signing requires **SimplySign Desktop** + mobile OTP approval, and building the installer
*after* signing ensures every `.exe` and `.dll` extracted into `Program Files` carries a valid
timestamped signature (satisfying both SmartScreen and Windows 11 Smart App Control).

Note on companion DLLs: Oracle GraalVM's 7 JDK libraries (`awt.dll`, `fontmanager.dll`,
`freetype.dll`, `javaaccessbridge.dll`, `javajpeg.dll`, `jawt.dll`, `lcms.dll`) already carry
Oracle's valid DigiCert-timestamped signature, whereas SubstrateVM generates 2 unsigned shim DLLs
(`java.dll`, `jvm.dll`) at link time. `sign-release.ps1` preserves Oracle's existing valid
signatures and signs `searobots-viewer.exe`, `java.dll`, `jvm.dll`, and the outer `-setup.exe`
installer with your Certum certificate.

### One-Time Signing Setup

1. Install **SimplySign Desktop** and pair the **SimplySign** mobile app with your Certum account.
2. Install **Inno Setup 6** (`winget install JRSoftware.InnoSetup`) and the **Windows SDK**
   (`signtool.exe` under `C:\Program Files (x86)\Windows Kits\10\bin\...\x64`).
3. Install and authenticate the **GitHub CLI** (`gh auth login`).
4. Set `CERTUM_SIGN_THUMBPRINT` in your shell startup (`startup.cmd` / `$PROFILE`) or Windows User
   environment:

   ```bat
   set CERTUM_SIGN_THUMBPRINT=<SHA1 thumbprint of your Certum certificate>
   ```

   Always pin by SHA1 thumbprint rather than `signtool /a` so stray dev certs in `Cert:\CurrentUser\My`
   can never be selected accidentally.

### Per-Release Signing

1. Push the `v*` tag and wait for the GitHub Release workflow to finish.
2. Open **SimplySign Desktop** and log in with your mobile OTP.
3. Run:

   ```bat
   scripts\sign-release -Tag v0.1.5
   ```

   This downloads the unsigned Windows `.zip`, signs `searobots-viewer.exe` + unsigned shim DLLs,
   repacks the signed portable `.zip`, builds `searobots-viewer-0.1.5-windows-x86_64-setup.exe`
   wrapping the signed binaries, signs the installer, verifies every signature + timestamp
   (`http://time.certum.pl`), and uploads both back to the GitHub Release (`--clobber`).

### Local Signing (Without GitHub Releases)

To sign a local build in `searobots-viewer/target/` and produce a signed local installer:

```bat
scripts\build-native
scripts\sign-release -Local
```

## Windows SmartScreen Notes

Even when signed with an Open Source Developer certificate (publisher shown as
**Open Source Developer Marcus Hirt** rather than *Unknown*), fresh releases may prompt Edge /
Defender SmartScreen until download reputation accumulates:

- **Microsoft Edge**: click **`⋯`** next to the download → **Keep** → click the **`▼`** caret next
  to *Delete* → **Keep anyway**.
- **Windows SmartScreen**: click **More info**, verify publisher reads **Open Source Developer
  Marcus Hirt**, then click **Run anyway**.

## Architecture & Subsystem Notes

All native-image configuration lives under:

- [`searobots-viewer/pom.xml`](../searobots-viewer/pom.xml) (`native`, `windows`, `linux`, and
  `native-console` profiles)
- [`reachability-metadata.json`](../searobots-viewer/src/main/resources/META-INF/native-image/se.hirt.searobots/searobots-viewer/reachability-metadata.json)
- [`searobots-viewer.rc`](../searobots-viewer/src/windows/searobots-viewer.rc) / `searobots-viewer.res`

Key runtime details:

1. **GUI Subsystem & Heap Ergonomics**: Windows native builds link with `/SUBSYSTEM:WINDOWS` and
   `/ENTRY:mainCRTStartup` (no console window) and cap SubstrateVM's Serial GC heap at
   `-R:MaxHeapSize=2g` / `-R:MinHeapSize=512m` so full-GC pauses stay short on high-RAM machines
   while avoiding heap-expansion Full GCs during initial terrain and tree-scatter generation.
   Build-host JVMs use `-J-XX:-UsePerfData` and `-J-XX:+DisableAttachMechanism` so running JMC or
   IDE attach probes cannot trigger RMI initialization during image generation.
2. **Self-Contained Font Configuration**: `SubmarineScene3D.configureNativeAwt()` runs Java2D in
   headless mode and, when `java.home` is unset, extracts an embedded `fontconfig.bfc` to
   `${java.io.tmpdir}/searobots-native/lib/fontconfig.bfc` so submarine hull decals (`SubmarineDecals`)
   render with zero JDK installed.
3. **Replay Directory Fallback**: `SimulationManager.replayDirectory()` uses `./replays` when it
   exists (git checkouts) and falls back to `%LOCALAPPDATA%\SeaRobots\replays` (or XDG / Application
   Support) in installed native builds so launching from `Program Files` never hits read-only errors.
4. **macOS & Single-File Binary Opportunity**: Oracle GraalVM Native Image supports AWT on Windows
   and Linux, but not on macOS (`libawt_lwawt`). Replacing the four offscreen Java2D/ImageIO call
   sites (`AWTLoader`, `loadIcons`, `SubmarineDecals`, and screenshot saving) with `lwjgl-stb`
   (`STBImage`, `STBImageWrite`, `STBTruetype`) would unlock **macOS Native Image** and eliminate
   the 9 companion AWT DLLs on Windows/Linux.

## Refreshing Reachability Metadata

If new jME shaders, asset types, or Lemur widgets are added, merge updated metadata using the
GraalVM tracing agent:

```bash
mvn package -DskipTests
"$GRAALVM_HOME/bin/java" \
  --enable-native-access=ALL-UNNAMED \
  -agentlib:native-image-agent=config-merge-dir=searobots-viewer/src/main/resources/META-INF/native-image/se.hirt.searobots/searobots-viewer \
  -jar searobots-viewer/target/searobots-viewer-0.1.5-SNAPSHOT-standalone.jar \
  replays/headless-d.srl
```
