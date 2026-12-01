# Native Viewer (GraalVM Native Image)

`searobots-viewer` can be compiled ahead-of-time into a standalone native executable using
**GraalVM for JDK 25** (`native-image`), allowing users to open and replay `.srl` combat logs
(or watch built-in submarine matches) without installing Java.

## Building

Prerequisites:

- **GraalVM for JDK 25** (`25.0.4+` recommended) set via `GRAALVM_HOME` (or `JAVA_HOME`)
- **Maven 3.9+**
- Native C toolchain for the host OS:
  - **Windows**: Visual Studio 2022+ / Build Tools with the *Desktop development with C++* workload
  - **Linux**: `gcc`, `glibc-devel`, `zlib-devel`, `freetype-devel`

From the repository root:

```bash
mvn package -Pnative -DskipTests
```

This produces the native executable and its companion Java2D/AWT shared libraries in
`searobots-viewer/target/`:

- Windows: `searobots-viewer.exe` (~121.6 MB) + 9 JDK AWT/font DLLs (~3.8 MB total, ~81.6 MiB zipped)
- Linux: `searobots-viewer` + companion `.so` libraries

> [!IMPORTANT]
> Keep `searobots-viewer.exe` and the generated `*.dll` (or `*.so`) files in the same directory
> when distributing as a `.zip` / `.tar.gz` archive. No JDK or `JAVA_HOME` is required on the
> target machine.

## Viewing Combat Logs

Open a `.srl` combat log in any of four ways:

1. **Command line**:
   ```bash
   searobots-viewer path/to/match.srl
   ```
2. **Drag onto executable / "Open with"**: drag a `.srl` file onto `searobots-viewer.exe` in
   Explorer (or associate `.srl` files with `searobots-viewer.exe`).
3. **Drag into a running window**: launch `searobots-viewer` and drag any `.srl` file directly
   onto the 3D window to switch immediately to that replay.
4. **Command palette**: press `Esc` and click **Load latest replay** (reads newest `.srl` from
   `replays/`).

Standard SubstrateVM runtime flags (such as `-Xmx2g` or `-Dfps=true`) are still accepted before
positional arguments.

## Architecture & Reachability Metadata

All native-image configuration lives under:

- `searobots-viewer/pom.xml` (`-Pnative` profile using `org.graalvm.buildtools:native-maven-plugin`)
- `searobots-viewer/src/main/resources/META-INF/native-image/se.hirt.searobots/searobots-viewer/reachability-metadata.json`

Normal builds (`mvn clean install` and `-Pcentral-release`) are unaffected and introduce no extra
compile dependencies.

### Subsystem Notes

1. **LWJGL 3.3.6 (`org.lwjgl.*`)**:
   - `MemoryUtil` scans `java.nio.Buffer` / `Direct*Buffer*` field offsets via `sun.misc.Unsafe`
     and allocates buffer views with `Unsafe.allocateInstance`; all seven `Direct*Buffer*` classes
     are marked `"unsafeAllocated": true`.
   - Target-OS native libraries (`glfw`, `lwjgl`, `jemalloc`, `openal`, `lwjgl_opengl`) are
     selected via `-H:IncludeResources=^(META-INF/)?${lwjgl.native.os}/(x64|arm64)/org/lwjgl/.*$`
     so foreign-OS binaries are not embedded.
2. **jMonkeyEngine 3.8.1**:
   - Registers `JmeDesktopSystem`, `LwjglDisplay`, OpenAL classes, `AssetConfig` loaders/locators,
     and `CloneableSmartAsset` clone methods.
   - Resource globs include `Common/**`, `Shaders/**`, and SeaRobots' own models/textures while
     excluding ~165 MB of unused demo assets from `jme3-testdata`.
3. **Lemur 1.16.0**:
   - SeaRobots uses Lemur's programmatic default styles (no Groovy runtime scripts). Reflection
     metadata covers `@StyleDefaults` and `@StyleAttribute` methods on `Button`, `Container`,
     `Label`, `Panel`, `Slider`, and `TextField`.
4. **Offscreen Java2D & JDK 25 Font Shaping**:
   - `SubmarineScene3D` runs Java2D in headless mode (`java.awt.headless=true`) so AWT never starts
     a competing OS event thread alongside GLFW.
   - JDK 25's HarfBuzz font shaper (`sun.font.HBShaper`) uses Panama FFM; its `foreign` downcall
     and direct-upcall descriptors are recorded in `reachability-metadata.json`.
   - Because `SunFontManager` requires `java.home` (and `${java.home}/lib/fontconfig.bfc` on
     Windows) to resolve logical fonts for `SubmarineDecals`, the `-Pnative` profile embeds
     `fontconfig.bfc` and `SubmarineScene3D.configureNativeAwt()` extracts it once to
     `${java.io.tmpdir}/searobots-native/lib/fontconfig.bfc` when `java.home` is unset.

## Limitations & Future Opportunities

- **macOS Native Image & Single-File Executables**: Oracle GraalVM Native Image supports AWT on
  Windows and Linux, but not on macOS (`libawt_lwawt` is unsupported). In addition, AWT is the only
  reason for the 9 companion JDK shared libraries on Windows/Linux. Because the viewer already uses
  GLFW, Lemur, and `NativeMapState` (no Swing or AWT windows), only four offscreen places touch
  `java.desktop` raster/font APIs: `AWTLoader` (PNG/JPG texture loading), `SubmarineScene3D.loadIcons`,
  `SubmarineDecals.textImage`, and `JmeDesktopSystem.writeImageFile` (screenshots). Replacing those
  with `org.lwjgl:lwjgl-stb` (`STBImage`, `STBImageWrite`, `STBTruetype`) would enable **macOS
  Native Image** and collapse Windows/Linux builds into a **single zero-DLL executable**.
- **Closed-World Class Loading (`--extra-cp`)**: Replay of *any* `.srl` combat log works regardless
  of what submarine code produced the log (since `.srl` records state, not controller bytecode),
  and all built-in controllers work in live matches. Loading external third-party controller JARs
  at runtime via `--extra-cp` (`URLClassLoader`) requires the JVM distribution.
- **Garbage Collector**: On Windows, SubstrateVM uses the serial GC (which has minimal pause impact
  during `.srl` replay playback). On Linux x64/aarch64 with Oracle GraalVM, `<buildArg>--gc=G1</buildArg>`
  can be enabled for lower GC pauses during long live simulations.

## Refreshing Metadata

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
