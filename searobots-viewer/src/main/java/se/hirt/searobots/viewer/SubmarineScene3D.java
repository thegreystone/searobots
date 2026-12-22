/*
 * Copyright (C) 2026 Marcus Hirt
 *
 * This software is free:
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. The name of the author may not be used to endorse or promote products
 *    derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESSED OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT
 * NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */
package se.hirt.searobots.viewer;

import com.jme3.app.SimpleApplication;
import com.jme3.app.state.ScreenshotAppState;
import com.jme3.asset.AssetManager;
import com.jme3.effect.ParticleEmitter;
import com.jme3.effect.ParticleMesh;
import com.jme3.environment.EnvironmentCamera;
import com.jme3.environment.LightProbeFactory;
import com.jme3.environment.generation.JobProgressAdapter;
import com.jme3.font.BitmapText;
import com.jme3.input.KeyInput;
import com.jme3.input.MouseInput;
import com.jme3.input.controls.*;
import com.jme3.light.AmbientLight;
import com.jme3.light.DirectionalLight;
import com.jme3.light.LightProbe;
import com.jme3.material.Material;
import com.jme3.material.RenderState;
import com.jme3.material.TechniqueDef;
import com.jme3.math.ColorRGBA;
import com.jme3.math.FastMath;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector3f;
import com.jme3.post.FilterPostProcessor;
import com.jme3.post.filters.FogFilter;
import com.jme3.post.filters.FXAAFilter;
import com.jme3.post.filters.ToneMapFilter;
import com.jme3.post.ssao.SSAOFilter;
import com.jme3.renderer.Caps;
import com.jme3.renderer.Renderer;
import com.jme3.renderer.queue.RenderQueue;
import com.jme3.scene.*;
import com.jme3.scene.control.BillboardControl;
import com.jme3.scene.shape.Box;
import com.jme3.scene.shape.Quad;
import com.jme3.shadow.DirectionalLightShadowFilter;
import com.jme3.shadow.EdgeFilteringMode;
import com.jme3.system.AppSettings;
import com.jme3.texture.Image;
import com.jme3.texture.Texture2D;
import com.jme3.texture.image.ColorSpace;
import com.jme3.util.BufferUtils;
import se.hirt.searobots.viewer.shoreline.CoastalSky;
import com.jme3.water.WaterFilter;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.VehicleConfig;
import se.hirt.searobots.api.Vec3;
import se.hirt.searobots.api.Waypoint;
import se.hirt.searobots.engine.GeneratedWorld;
import se.hirt.searobots.engine.HullGeometry;
import se.hirt.searobots.engine.SubmarineSnapshot;
import se.hirt.searobots.engine.TorpedoSnapshot;

import java.nio.ByteBuffer;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * 3D submarine scene using jMonkeyEngine. Standalone application with Lemur GUI, 2D map overlay,
 * and full keyboard/mouse controls.
 */
public final class SubmarineScene3D extends SimpleApplication implements se.hirt.searobots.engine.SimulationListener {

	private Node modelNode; // submarine template, loaded at init
	private Node shipModelNode; // surface ship template, loaded at init
	// Propeller hub positions in model (OBJ) coordinates: X across, Y fore-aft (stern at +Y), Z up.
	// Used both as the propeller pivot and as the cavitation bubble source.
	private static final Vector3f SUB_PROP_LOCAL = new Vector3f(0f, 37f, 0.11f);
	private static final Vector3f SHIP_PROP_LOCAL = new Vector3f(0f, 67.9f, -5.0f);
	// Ship rudder stock (hinge axis is vertical, so only X and Y matter)
	private static final Vector3f SHIP_RUDDER_LOCAL = new Vector3f(0f, 71.6f, -3.9f);

	// Submarine X-tail: four fins at 45 degrees, each with a flap hinged behind it, swinging about a swept hinge line
	// (a point on the line and its direction from root to tip). Values from SubmarineModelGenerator, which prints them.
	private record TailFlap(String name, Vector3f hinge, Vector3f axis) {
	}

	private static final List<TailFlap> TAIL_FLAPS = List.of(
			new TailFlap("tailflap_pu", new Vector3f(0.177f, 33.559f, 0.287f), new Vector3f(0.6678f, 0.3289f, 0.6678f)),
			new TailFlap("tailflap_su", new Vector3f(-0.177f, 33.559f, 0.287f),
					new Vector3f(-0.6678f, 0.3289f, 0.6678f)),
			new TailFlap("tailflap_sl", new Vector3f(-0.177f, 33.559f, -0.067f),
					new Vector3f(-0.6678f, 0.3289f, -0.6678f)),
			new TailFlap("tailflap_pl", new Vector3f(0.177f, 33.559f, -0.067f),
					new Vector3f(0.6678f, 0.3289f, -0.6678f)));
	// Full rudder and full stern planes swing a flap this far (radians); mixed, a flap goes no further than the limit
	private static final float RUDDER_THROW = 0.4f, PLANES_THROW = 0.3f, FLAP_LIMIT = 0.5f;
	// Torpedo tube doors (TubeDoor1..4: port upper, starboard upper, port lower, starboard lower) are shutters that
	// open by turning about the hull's centreline, sliding under the skin. Pivot on the centreline at the muzzle and
	// signed opening angle about the model's +Y axis, from SubmarineModelGenerator; each tube's offset in the
	// submarine's frame (to starboard, up) as in the engine's TorpedoTubes, to tell which tube a new torpedo is in
	private static final String[] TUBE_DOORS = {"TubeDoor1", "TubeDoor2", "TubeDoor3", "TubeDoor4"};
	private static final Vector3f[] TUBE_DOOR_PIVOTS = {new Vector3f(0f, -33.161f, 0.11f),
			new Vector3f(0f, -33.161f, 0.11f), new Vector3f(0f, -32.601f, 0.11f), new Vector3f(0f, -32.601f, 0.11f)};
	private static final float[] TUBE_DOOR_OPEN_ANGLES = {-0.3840f, 0.3840f, -0.8639f, 0.8639f};
	private static final double[][] TUBE_OFFSETS = {{-1.7, -0.6}, {1.7, -0.6}, {-1.25, -1.45}, {1.25, -1.45}};
	// Doors take this long to slide open or shut, and stay open this long after the torpedo appears, which covers
	// its time in the tube (TorpedoTubes) with a little to spare
	private static final float TUBE_DOOR_SLIDE_SECONDS = 0.8f, TUBE_DOOR_HOLD_SECONDS = 4.5f;
	private final java.util.Set<Integer> seenTorpedoes = new java.util.HashSet<>();
	private final Map<Integer, float[]> tubeDoorOpenUntil = new HashMap<>(), tubeDoorAngle = new HashMap<>();
	private float tubeDoorClock;
	private Spatial terrainGeometry;
	private Node trees;
	private Node islandScenery;
	private com.jme3.terrain.geomipmap.TerrainQuad terrainQuad;
	private TerrainMap displayedTerrain;
	private Spatial sky;
	private Geometry sunBillboard;
	private final java.util.concurrent.atomic.AtomicReference<GeneratedWorld> pendingWorld = new java.util.concurrent.atomic.AtomicReference<>();
	// Auto-screenshot: enabled with -Dscreenshots=true
	private static final boolean AUTO_SCREENSHOTS = Boolean.getBoolean("screenshots");
	// Frame-rate tracking: enabled with -Dfps=true (shows the counter, lifts the 60 fps cap, logs every 5 s)
	private static final boolean TRACK_FPS = Boolean.getBoolean("fps");
	private double fpsWindowSeconds;
	private int fpsWindowFrames;
	private float fpsWorstFrameSeconds;
	private ScreenshotAppState screenshotState;
	private int screenshotCountdown = -1;
	private int screenshotsTaken = 0;
	private int screenshotCount = 9;
	private boolean screenshotTacticalMode = false;
	// Island orbit camera state (peak finding, transitions, orbit center)
	private IslandOrbitState islandOrbitState;

	// Vehicle tracking
	private final Map<Integer, Node> subNodes = new HashMap<>();
	// Torpedo 3D state
	private Node torpedoModelNode; // template, loaded at init
	private final Map<Integer, Node> torpedoNodes = new HashMap<>();
	private final Map<Integer, Geometry> torpedoCollisionGeoms = new HashMap<>();
	private volatile List<TorpedoSnapshot> latestTorpedoSnapshots = List.of();

	// 3D explosion effects (torpedo detonations)
	private ExplosionEffects explosions;
	// A detonation this close (metres) to a submarine counts as a hit on it, as in CinematicDirector
	private static final double EXPLOSION_HIT_RANGE = 80;

	// Torpedo detonations from the sim thread, with the submarines as they were on that tick
	private record Detonation(long tick, TorpedoSnapshot torpedo, List<SubmarineSnapshot> submarines) {
	}

	private final java.util.Queue<Detonation> pendingDetonations = new java.util.concurrent.ConcurrentLinkedQueue<>();
	private static final long DETONATION_MAX_AGE_TICKS = 150; // 3 s of sim time
	// Above this speed (fast-forward), detonations older than that are skipped rather than shown late
	private static final double DETONATION_SKIP_SPEED = 100;
	// Scripted screenshots of explosions, when started with -Dsearobots.capture.dir (see ExplosionCapture)
	private ExplosionCapture capture;
	// Offline showreel recording (see Showreel), or null
	private Showreel showreel;
	// While recording a showreel: vehicle smoothing for the next frames (1 snaps to the simulation), or -1
	private float vehicleLerpOverride = -1;
	// With -Dsearobots.fastForwardTo=TICK, the match runs fast until that tick, then at normal speed (0: done)
	private volatile long fastForwardTo = Long.getLong("searobots.fastForwardTo", 0L);
	private WreckEmissions wrecks; // oil and bubbles from dead submarines
	private Material wakeMaterial;
	private SonarPingEffects sonarPings;
	private final Map<Integer, ParticleEmitter> torpedoBubbles = new HashMap<>(); // torpedo wake
	private final Map<Integer, Float> deathPropSpin = new HashMap<>(); // decaying prop spin rate
	// Team lights: the row of small lights along each flank (model group TeamLights) shine in the submarine's colour,
	// at this fraction of it so they stay discreet, with this much of it again as glow for the bloom filter. They
	// go out when the submarine dies.
	private static final float TEAM_LIGHT_LEVEL = 0.85f, TEAM_LIGHT_GLOW = 1.0f;
	// Torpedoes carry a band of light in the team colour, lit like the team lights, between these stations along the
	// torpedo model's body (nose at -11.6, cylindrical from -10 to 4): mid-body
	private static final float[] TORPEDO_RING = {-3.6f, -2.4f};
	private final java.util.Set<Integer> teamLightsOut = new java.util.HashSet<>();

	// Torpedo collision cylinder dimensions (visual, shrunk from physical hull)
	// Torpedo visual cylinder matches physics: VehicleConfig.torpedo() hullHalfLength/hullHalfBeam
	private static final float TORP_HALF_LENGTH = 2.5f; // 5m total (matches physics)
	private static final float TORP_RADIUS = 0.25f; // 0.5m diameter (matches physics)
	// Torpedo intercept marker (3D diamond at published target)
	private Geometry interceptMarker;

	// Cinematic director (automatic camera)
	private CinematicDirector cinematicDirector;
	private volatile List<SubmarineSnapshot> latestSnapshots = List.of();
	private volatile long latestTick;
	/**
	 * The last tick whose submarines, torpedoes and detonations have all been taken in; -1 before
	 * any.
	 */
	private volatile long completedTick = -1;
	/** The showreel's exact simulation time this frame, in ticks, between ticks; NaN otherwise. */
	private double showreelTickTime = Double.NaN;
	private int selectedSubId = 0;
	private static final float LERP_SPEED = 8f; // higher = snappier tracking
	private static final float SURFACE_SPEED = 2f; // control surface actuator lerp rate
	private BitmapText hudText;
	private BitmapText tacticalText;
	private BitmapText keysText;
	private BitmapText controlsText;
	private HudPanel hudPanel, tacticalPanel, playbackPanel, controlsPanel, helpPanel, togglePanel;
	private HudPanel scorePanel, phasePanel, detailPanel;
	private boolean hudHelpVisible;
	private boolean hudInfoVisible = false;
	private LoadingOverlay loadingOverlay;
	private final java.util.concurrent.ExecutorService loadingWorker = java.util.concurrent.Executors
			.newSingleThreadExecutor(Thread.ofPlatform().daemon().name("viewer-setup").factory());

	private record SetupStep(float progress, String message, Runnable action, boolean background) {
	}

	private record LoadingStatus(float progress, String message) {
	}

	private record PreparedTerrain(GeneratedWorld world, com.jme3.terrain.geomipmap.TerrainQuad quad, Node forest,
			IslandOrbitState islands, java.awt.image.BufferedImage mapImage) implements AutoCloseable {
		@Override
		public void close() {
			if (forest != null)
				forest.getControl(IslandForestControl.class).close();
		}
	}

	private final java.util.ArrayDeque<SetupStep> setupSteps = new java.util.ArrayDeque<>();
	private SetupStep setupStep;
	private java.util.concurrent.Future<?> setupWork;
	private long setupStepFrame;
	private boolean sceneReady;
	private volatile LoadingStatus loadingStatus = new LoadingStatus(0f, "Opening SeaRobots...");
	private java.util.concurrent.Future<PreparedTerrain> terrainWork;
	private boolean worldInstalled;
	private boolean resumeAfterLoading;
	private boolean waitingForFirstTick;
	private long loadingFinishedFrame = -1;
	private volatile boolean sourceLoading;
	private boolean loadingFailed;
	private BitmapText speedText;
	private BitmapText replayLabel; // lower-left "REPLAY: <file>" indicator, clickable to copy path
	private BitmapText toggleStatusText;
	private BitmapText competitionScoreText; // compact score at top
	private BitmapText competitionPhaseText; // current phase label below score
	private BitmapText competitionDetailText; // detailed breakdown, toggleable
	private final java.util.concurrent.CopyOnWriteArrayList<String> competitionDetailLines = new java.util.concurrent.CopyOnWriteArrayList<>();
	private CompetitionRunner activeCompetition;
	private MapRenderer standaloneMapRenderer;
	private volatile java.util.function.Supplier<se.hirt.searobots.engine.SimulationLoop.State> simStateSupplier = () -> se.hirt.searobots.engine.SimulationLoop.State.RUNNING;

	// 3D overlays: shared config so 2D and 3D views stay in sync
	private final OverlayConfig overlayConfig = new OverlayConfig();
	private final Map<Integer, java.util.Deque<Vector3f>> trailBuffers = new HashMap<>();
	private final Map<Integer, Node> trailNodes = new HashMap<>();
	private final Map<Integer, Node> waypointNodes = new HashMap<>(); // A* nav waypoints
	private final Map<Integer, List<Waypoint>> renderedWaypoints = new HashMap<>();
	private final Map<Integer, java.awt.Color> renderedWaypointColors = new HashMap<>();
	private final Map<Integer, Node> strategicNodes = new HashMap<>(); // strategic waypoints
	private final Map<Integer, List<SubmarineSnapshot.StrategicWaypointViz>> renderedStrategicWaypoints = new HashMap<>();
	private final Map<Integer, Node> routeNodes = new HashMap<>();
	private static final int MAX_TRAIL_POINTS = 750; // ~30 seconds at 25 samples/sec
	private static final int TRAIL_SAMPLE_INTERVAL = 2; // every 2 ticks (25 Hz)
	private final Map<Integer, java.util.List<Vector3f>> routeBuffers = new HashMap<>();
	private static final int ROUTE_SAMPLE_INTERVAL = 100; // ~2 seconds between samples

	// Debug collision ellipsoid + terrain collision points
	private boolean showCollisionEllipsoids = false;
	private final Map<Integer, Geometry> ellipsoidGeoms = new HashMap<>();
	private final Map<Integer, Geometry[]> terrainPointGeoms = new HashMap<>();
	private long lastTrailTick = -1;

	// Bubble emitters (cavitation noise visualization)
	private final Map<Integer, ParticleEmitter> bubbleEmitters = new HashMap<>();

	// Firing solution crosshair
	private Geometry crosshairGeom;
	private Node crosshairNode;

	enum GraphicsQuality {
		HIGH, LOW;

		static GraphicsQuality parse(String raw) {
			if (raw == null || raw.isBlank())
				throw new IllegalArgumentException("Missing value for --graphics (expected 'low' or 'high')");
			return switch (raw.trim().toLowerCase(java.util.Locale.ROOT)) {
			case "low" -> LOW;
			case "high" -> HIGH;
			default -> throw new IllegalArgumentException(
					"Unknown --graphics preset '" + raw + "' (expected 'low' or 'high')");
			};
		}
	}

	// Lighting and atmosphere
	private DirectionalLight sun;
	private DirectionalLight fill;
	private AmbientLight ambient;
	private final EnvironmentCamera environmentCamera = new EnvironmentCamera(128, new Vector3f(0, 100, 0));
	private Node skyEnvironment;
	private LightProbe islandProbe;
	private GraphicsQuality graphicsQuality = GraphicsQuality.HIGH;
	// Standalone launch without --graphics: drop to LOW on a software OpenGL renderer.
	private boolean autoGraphics;
	private Boolean treesOverride;
	private volatile boolean treesEnabled = true;
	private volatile boolean treesLoading;
	private DirectionalLightShadowFilter islandShadows;
	private SSAOFilter islandOcclusion;
	private boolean probeRequested;
	private FogFilter fogFilter;
	private AtmosphereWaterFilter waterFilter;
	private UnderwaterGodRaysFilter godRaysFilter;
	private UnderwaterParticles underwaterParticles;
	private FilterPostProcessor fpp;
	private volatile boolean atmosphereEnabled = true;
	private volatile boolean godRaysEnabled = true;
	private volatile boolean debugMode = false;

	// Sun simulation: time of day = config.startTime + elapsed tick time
	private java.time.LocalTime startTime = java.time.LocalTime.NOON;
	private float sunHour = 12f;

	// Camera modes
	private enum CameraMode {
		ORBIT, CHASE, TARGET, PERISCOPE, FREE_LOOK, FLY_BY, ISLAND_ORBIT, DIRECTOR;

		private static final CameraMode[] VALUES = values();

		CameraMode next() {
			return VALUES[(ordinal() + 1) % VALUES.length];
		}

		String label() {
			return switch (this) {
			case ORBIT -> "Orbit";
			case CHASE -> "Chase";
			case TARGET -> "Target";
			case PERISCOPE -> "Periscope";
			case FREE_LOOK -> "Free Look";
			case FLY_BY -> "Fly-by";
			case ISLAND_ORBIT -> "Island Orbit";
			case DIRECTOR -> "Director";
			};
		}
	}

	private CameraMode cameraMode = CameraMode.DIRECTOR;

	// Orbit camera state
	static final float MAX_ORBIT_ELEVATION = FastMath.HALF_PI - 0.01f;
	static final float MIN_ISLAND_ORBIT_ELEVATION = -0.2f;
	static final float MIN_ORBIT_DISTANCE = 5f;
	static final float SEABED_CAMERA_CLEARANCE = 1.5f;
	private final Vector3f orbitCenter = new Vector3f();
	private float orbitAzimuth = FastMath.QUARTER_PI;
	private float orbitElevation = 0.4f;
	private static final float DEFAULT_ORBIT_DISTANCE = 100f;
	private float orbitDistance = DEFAULT_ORBIT_DISTANCE;
	private boolean dragging;

	// Chase camera state
	private final Vector3f chasePos = new Vector3f();
	private boolean chaseInitialized = false;

	// Free Look state
	private float freeLookAzimuth;
	private float freeLookElevation;
	private float freeLookDistance;
	private final Vector3f freeLookCenter = new Vector3f();

	// Fly-by state
	private final Vector3f flyByStation = new Vector3f();
	private static final float FLY_BY_REPOSITION_DIST = 500f;

	// Tab transition: phase 1 = rotate to face target, phase 2 = move to target
	private float transitionTimer = 0f;
	private static final float LOOK_PHASE_DURATION = 0.6f;

	// Mode transition (smooth lerp between camera positions)
	private final Vector3f modeTransFromPos = new Vector3f();
	private final Vector3f modeTransFromLookAt = new Vector3f();
	private float modeTransTimer = 0f;
	private static final float MODE_TRANS_DURATION = 0.5f;

	/**
	 * Standalone entry point: launches a full JME window (no Swing). Works on macOS with
	 * -XstartOnFirstThread.
	 */
	public static void main(String[] args) {
		configureNativeAwt();

		// --showreel renders the README film offline instead (see Showreel)
		if (args.length > 0 && args[0].equals("--showreel")) {
			try {
				Showreel.main(java.util.Arrays.copyOfRange(args, 1, args.length));
			} catch (Exception e) {
				System.err.println("Showreel failed: " + e);
				e.printStackTrace(System.err);
			}
			return;
		}

		LaunchOptions launch;
		try {
			launch = parseLaunchArgs(args);
		} catch (IllegalArgumentException e) {
			System.err.println(e.getMessage());
			System.exit(2);
			return;
		}
		SimConfigState.applyCliOverrides(launch.ships(), launch.ship1(), launch.ship2(), launch.extraCp(),
				launch.speedMultiplier());

		String replayPath = launch.replayPath();
		ReplayArchive startupArchive = null;
		ReplayArchive.MatchEntry startupArchiveEntry = null;
		long seed;
		if (replayPath != null && isZipArchivePath(replayPath)) {
			try {
				startupArchive = ReplayArchive.inspect(java.nio.file.Path.of(replayPath));
				seed = startupArchive.entries().get(0).seed();
				if (startupArchive.entries().size() == 1) {
					startupArchiveEntry = startupArchive.entries().get(0);
				}
			} catch (java.io.IOException | RuntimeException e) {
				System.err.println("Cannot read replay archive " + replayPath + ": " + e);
				return;
			}
		} else if (replayPath != null) {
			try {
				seed = new se.hirt.searobots.engine.replay.ReplayReader(java.nio.file.Path.of(replayPath)).header()
						.seed();
			} catch (java.io.IOException | RuntimeException e) {
				System.err.println("Cannot read replay " + replayPath + ": " + e);
				return;
			}
		} else {
			seed = launch.seed() != null ? launch.seed() : java.util.concurrent.ThreadLocalRandom.current().nextLong();
		}

		var app = new SubmarineScene3D();
		app.standalone = true;
		app.graphicsQuality = launch.graphicsQuality();
		app.autoGraphics = !launch.graphicsExplicit();
		app.treesOverride = launch.treesOverride();
		app.treesEnabled = launch.treesEnabled();
		if (app.isLowGraphics())
			app.godRaysEnabled = false;
		if (startupArchive != null) {
			app.activeReplayArchive = startupArchive;
			if (startupArchiveEntry != null) {
				app.initialArchiveEntry = startupArchiveEntry;
				app.activeArchiveEntryName = startupArchiveEntry.entryName();
				app.replayPath = startupArchive.zipPath().toString();
				app.replayDisplayLabel = formatArchiveReplayLabel(startupArchive, startupArchiveEntry);
			} else {
				app.openArchivePickerOnStartup = true;
			}
		} else {
			app.replayPath = replayPath;
		}

		var settings = new AppSettings(true);
		settings.setWidth(app.isLowGraphics() ? 1280 : 1920);
		settings.setHeight(app.isLowGraphics() ? 720 : 1080);
		String initialTitle;
		if (startupArchive != null && startupArchiveEntry == null) {
			initialTitle = "SeaRobots [archive: " + new java.io.File(replayPath).getName() + "]";
		} else if (app.replayDisplayLabel != null) {
			initialTitle = "SeaRobots [replay: " + app.replayDisplayLabel + "]";
		} else if (replayPath != null) {
			initialTitle = "SeaRobots [replay: " + new java.io.File(replayPath).getName() + "]";
		} else {
			initialTitle = "SeaRobots [seed: " + Long.toHexString(seed) + "]";
		}
		settings.setTitle(initialTitle);
		settings.setFrameRate(TRACK_FPS ? -1 : 60);
		settings.setVSync(!TRACK_FPS);
		settings.setSamples(app.isLowGraphics() ? 0 : 4);
		settings.setGammaCorrection(true);
		settings.setResizable(true);
		loadIcons(settings);
		app.setSettings(settings);
		app.setShowSettings(false);
		app.setPauseOnLostFocus(false);

		// Open the window before generating the world so setup can display progress.
		app.standaloneSeed = seed;
		app.initialSpeedMultiplier = launch.speedMultiplier();
		app.standaloneGenerator = new se.hirt.searobots.engine.WorldGenerator();

		LinuxDesktopIntegration.installWindowIdentity();
		app.start();
	}

	record LaunchOptions(String replayPath, Long seed, String ships, String ship1, String ship2, String extraCp,
			Integer speedMultiplier, GraphicsQuality graphicsQuality, boolean graphicsExplicit, Boolean treesOverride,
			boolean treesEnabled) {
	}

	static LaunchOptions parseLaunchArgs(String[] args) {
		String replayPath = null;
		Long seed = null;
		String ships = null;
		String ship1 = null;
		String ship2 = null;
		String extraCp = null;
		Integer speed = null;
		String graphicsProp = System.getProperty("searobots.graphics");
		boolean graphicsExplicit = graphicsProp != null && !graphicsProp.isBlank();
		GraphicsQuality graphics = graphicsExplicit ? GraphicsQuality.parse(graphicsProp) : GraphicsQuality.HIGH;
		String treesProp = System.getProperty("searobots.trees");
		Boolean treesOverride = (treesProp != null && !treesProp.isBlank()) ? Boolean.parseBoolean(treesProp.trim())
				: null;

		for (int i = 0; i < args.length; i++) {
			String arg = args[i];
			if (arg == null || arg.isBlank()) {
				continue;
			}
			if (arg.startsWith("--graphics=")) {
				graphics = GraphicsQuality.parse(arg.substring("--graphics=".length()));
				graphicsExplicit = true;
				continue;
			}
			switch (arg) {
			case "--graphics" -> {
				if (i + 1 >= args.length)
					throw new IllegalArgumentException("Missing value for --graphics (expected 'low' or 'high')");
				graphics = GraphicsQuality.parse(args[++i]);
				graphicsExplicit = true;
			}
			case "--trees" -> treesOverride = Boolean.TRUE;
			case "--no-trees" -> treesOverride = Boolean.FALSE;
			case "--ships" -> {
				if (i + 1 < args.length && !args[i + 1].isBlank()) {
					ships = args[++i];
				} else if (i + 1 < args.length) {
					i++;
				}
			}
			case "--ship1" -> {
				if (i + 1 < args.length && !args[i + 1].isBlank()) {
					ship1 = args[++i];
				} else if (i + 1 < args.length) {
					i++;
				}
			}
			case "--ship2" -> {
				if (i + 1 < args.length && !args[i + 1].isBlank()) {
					ship2 = args[++i];
				} else if (i + 1 < args.length) {
					i++;
				}
			}
			case "--seed" -> {
				if (i + 1 < args.length) {
					String val = args[++i];
					if (!val.isBlank()) {
						seed = SimConfigState.parseSeed(val);
					}
				}
			}
			case "--replay" -> {
				if (i + 1 < args.length) {
					String val = args[++i];
					if (!val.isBlank()) {
						replayPath = val;
					}
				}
			}
			case "--extra-cp" -> {
				if (i + 1 < args.length) {
					String val = args[++i];
					if (!val.isBlank()) {
						extraCp = val;
					}
				}
			}
			case "--speed" -> {
				if (i + 1 < args.length) {
					String val = args[++i];
					if (!val.isBlank()) {
						speed = Integer.parseInt(val.trim());
					}
				}
			}
			default -> {
				if (isReplayFilePath(arg) || isZipArchivePath(arg)) {
					replayPath = arg;
				} else if (!arg.startsWith("--") && seed == null) {
					seed = SimConfigState.parseSeed(arg);
				}
			}
			}
		}
		boolean treesEnabled = treesOverride != null ? treesOverride : graphics != GraphicsQuality.LOW;
		return new LaunchOptions(replayPath, seed, ships, ship1, ship2, extraCp, speed, graphics, graphicsExplicit,
				treesOverride, treesEnabled);
	}

	private static final List<String> SOFTWARE_RENDERERS = List.of("llvmpipe", "softpipe", "swrast", "lavapipe",
			"apple software renderer", "microsoft basic render driver", "gdi generic");

	/** True for an OpenGL GL_RENDERER string from a CPU rasterizer (Mesa llvmpipe and friends). */
	static boolean isSoftwareRenderer(String glRenderer) {
		if (glRenderer == null)
			return false;
		String renderer = glRenderer.toLowerCase(java.util.Locale.ROOT);
		return SOFTWARE_RENDERERS.stream().anyMatch(renderer::contains);
	}

	static boolean isReplayFilePath(String path) {
		return path != null && path.trim().toLowerCase(java.util.Locale.ROOT).endsWith(".srl");
	}

	static boolean isZipArchivePath(String path) {
		return path != null && path.trim().toLowerCase(java.util.Locale.ROOT).endsWith(".zip");
	}

	private static String formatArchiveReplayLabel(ReplayArchive archive, ReplayArchive.MatchEntry entry) {
		var zipName = archive.zipPath().getFileName();
		return (zipName != null ? zipName.toString() : archive.zipPath().toString()) + " / " + entry.fileName();
	}

	/**
	 * Opens the viewer on a recorded match for {@link Showreel} to film: a fixed-size window, no
	 * frame cap or vsync (frames are paced by the recording, not the display).
	 */
	static void startShowreel(java.nio.file.Path replay, Showreel showreel, int width, int height) {
		configureNativeAwt();
		var app = new SubmarineScene3D();
		app.standalone = true;
		app.replayPath = replay.toString();
		app.showreel = showreel;
		showreel.attach(app);
		var settings = new AppSettings(true);
		settings.setWidth(width);
		settings.setHeight(height);
		settings.setTitle("SeaRobots showreel");
		settings.setFrameRate(-1);
		settings.setVSync(false);
		settings.setSamples(4);
		settings.setGammaCorrection(true);
		settings.setResizable(false);
		settings.setCenterWindow(false);
		settings.setAudioRenderer(null);
		boolean headlessDisplay = org.lwjgl.glfw.GLFW.glfwInit() && org.lwjgl.glfw.GLFW.glfwGetPrimaryMonitor() == 0L;
		if (headlessDisplay) {
			settings.setCustomRenderer(GodRaysRenderCheck.SleepSafeOffscreenBuffer.class);
		} else {
			loadIcons(settings);
		}
		app.setSettings(settings);
		app.setShowSettings(false);
		app.setPauseOnLostFocus(false);
		app.standaloneGenerator = new se.hirt.searobots.engine.WorldGenerator();
		if (headlessDisplay) {
			app.start(com.jme3.system.JmeContext.Type.OffscreenSurface);
		} else {
			app.start();
		}
	}

	// Standalone mode state (null/false when embedded in Swing)
	private boolean standalone;
	volatile boolean dialogOpen; // suppresses game key mappings when a text-input dialog is open
	private volatile String replayPath; // last .srl (or .zip) loaded; the replay UI shows only while isReplayActive()
	private volatile String replayDisplayLabel; // optional "archive.zip / match.srl" label override
	private ReplayArchive activeReplayArchive;
	private String activeArchiveEntryName;
	private ReplayArchive.MatchEntry initialArchiveEntry;
	private boolean openArchivePickerOnStartup;
	private long standaloneSeed;
	private Integer initialSpeedMultiplier;
	private se.hirt.searobots.engine.WorldGenerator standaloneGenerator;
	private volatile GeneratedWorld standaloneWorld;
	private SimulationManager standaloneSimManager;
	private org.lwjgl.glfw.GLFWDropCallback dropCallback;
	private long dropCallbackWindow;

	static FilterPostProcessor createFilterPostProcessor(AssetManager assets, Renderer renderer, int samples) {
		var processor = new FilterPostProcessor(assets);
		var caps = renderer.getCaps();
		// jME 3.8 can leave the scene texture null on core-profile renderers missing MSAA caps.
		// Use FXAA alone unless both multisampled framebuffer and texture support are reported.
		boolean multisampling = caps.contains(Caps.OpenGL32) && caps.contains(Caps.FrameBufferMultisample)
				&& caps.contains(Caps.TextureMultisample);
		processor.setNumSamples(multisampling ? Math.max(1, samples) : 1);
		return processor;
	}

	@Override
	public void simpleInitApp() {
		if (autoGraphics)
			autoSelectGraphicsForRenderer(org.lwjgl.opengl.GL11.glGetString(org.lwjgl.opengl.GL11.GL_RENDERER));
		setDisplayStatView(false);
		setDisplayFps(TRACK_FPS);
		flyCam.setEnabled(false);
		viewPort.setBackgroundColor(new ColorRGBA(0.02f, 0.04f, 0.12f, 1f));
		if (renderer.getCaps().contains(Caps.Srgb)) {
			renderer.setMainFrameBufferSrgb(true);
			renderer.setLinearizeSrgbImages(true);
		}
		// Select before loading materials: jME caches their lighting techniques on first use.
		renderManager.setPreferredLightMode(TechniqueDef.LightMode.SinglePass);
		renderManager.setSinglePassLightBatchSize(2);
		loadingOverlay = new LoadingOverlay(assetManager, guiFont);
		guiNode.attachChild(loadingOverlay);
		setupSteps.add(new SetupStep(.04f, "Preparing ocean and lighting...", this::setupEnvironment, false));
		setupSteps.add(new SetupStep(.12f, "Loading submarine...", this::loadSubmarineModel, false));
		setupSteps.add(new SetupStep(.19f, "Loading surface ship...", this::loadShipModel, false));
		setupSteps.add(new SetupStep(.24f, "Loading torpedoes...", this::loadTorpedoModel, false));
		setupSteps.add(new SetupStep(.28f, "Preparing viewer controls...", this::setupHud, false));
		if (standalone) {
			setupSteps.add(new SetupStep(.32f, "Generating ocean and islands...", () -> {
				if (activeReplayArchive != null && initialArchiveEntry != null) {
					standaloneSimManager = new SimulationManager();
					var replay = standaloneSimManager.startReplayFromZip(activeReplayArchive.zipPath(),
							initialArchiveEntry.entryName());
					if (replay == null)
						throw new IllegalStateException("Cannot load replay " + activeReplayArchive.zipPath() + "!"
								+ initialArchiveEntry.entryName());
					standaloneWorld = replay.world();
				} else if (replayPath != null) {
					standaloneSimManager = new SimulationManager();
					var replay = standaloneSimManager.startReplay(java.nio.file.Path.of(replayPath));
					if (replay == null)
						throw new IllegalStateException("Cannot load replay " + replayPath);
					standaloneWorld = replay.world();
				} else {
					int vesselCount = Math.max(2, SimConfigState.currentRosterSize());
					standaloneWorld = standaloneGenerator.generate(se.hirt.searobots.api.MatchConfig
							.withDefaults(standaloneSeed).withSubmarineCount(vesselCount));
				}
				standaloneMapRenderer = new MapRenderer(standaloneWorld, overlayConfig);
			}, true));
			setupSteps.add(new SetupStep(.38f, "Preparing simulation...", this::setupStandalone, false));
		}
	}

	private void updateSetup() {
		if (loadingFailed)
			return;
		try {
			if (setupStep == null) {
				setupStep = setupSteps.pollFirst();
				if (setupStep == null) {
					sceneReady = true;
					return;
				}
				loadingStatus = new LoadingStatus(setupStep.progress(), setupStep.message());
				setupStepFrame = frameCount;
				return; // Present the label before running a render-thread setup step.
			}
			if (frameCount <= setupStepFrame)
				return;
			if (setupStep.background()) {
				if (setupWork == null) {
					setupWork = loadingWorker.submit(setupStep.action());
					return;
				}
				if (!setupWork.isDone())
					return;
				setupWork.get();
				setupWork = null;
			} else {
				long started = System.nanoTime();
				setupStep.action().run();
				if (TRACK_FPS)
					System.out.printf("[setup] %s %d ms%n", setupStep.message(),
							(System.nanoTime() - started) / 1_000_000);
				LinuxDesktopIntegration.pumpEvents(this);
			}
			setupStep = null;
		} catch (Exception e) {
			failLoading(e);
		}
	}

	private void failLoading(Exception failure) {
		loadingFailed = true;
		sourceLoading = false;
		Throwable cause = failure.getCause() != null ? failure.getCause() : failure;
		loadingStatus = new LoadingStatus(loadingStatus.progress(),
				"Setup failed. Please close the viewer and try again.");
		System.err.println("Viewer setup failed: " + cause);
		cause.printStackTrace(System.err);
	}

	private void updateTerrainLoading() {
		try {
			if (terrainWork != null) {
				if (!terrainWork.isDone())
					return;
				var prepared = terrainWork.get();
				terrainWork = null;
				if (pendingWorld.get() != null) {
					prepared.close(); // A newer request superseded this detached scene.
				} else {
					loadingStatus = new LoadingStatus(.92f, "Preparing the scene...");
					long started = System.nanoTime();
					attachTerrain(prepared);
					if (TRACK_FPS)
						System.out.printf("[setup] attachTerrain %d ms%n", (System.nanoTime() - started) / 1_000_000);
					LinuxDesktopIntegration.pumpEvents(this);
					if (standaloneMapRenderer != null)
						standaloneMapRenderer.setWorld(prepared.world(), prepared.mapImage());
					worldInstalled = true;
					if (resumeAfterLoading && standaloneSimManager != null) {
						resumeAfterLoading = false;
						waitingForFirstTick = true;
						if (showreel == null) // a showreel steps the replay itself
							standaloneSimManager.play();
					}
					loadingFinishedFrame = -1;
					loadingStatus = new LoadingStatus(.97f, "Starting simulation...");
				}
			}
			var requested = pendingWorld.getAndSet(null);
			if (requested != null) {
				clearTransientBattleEffects();
				latestSnapshots = List.of();
				latestTorpedoSnapshots = List.of();
				worldInstalled = false;
				loadingFailed = false;
				loadingFinishedFrame = -1;
				loadingStatus = new LoadingStatus(.40f, "Building the terrain...");
				terrainWork = loadingWorker.submit(() -> prepareTerrain(requested));
			}
		} catch (Exception e) {
			terrainWork = null;
			failLoading(e);
		}
	}

	private PreparedTerrain prepareTerrain(GeneratedWorld world) {
		var quad = TerrainQuadBuilder.build(world.terrain(), assetManager, null, (progress, message) -> {
			if (Thread.currentThread().isInterrupted())
				throw new java.util.concurrent.CancellationException();
			loadingStatus = new LoadingStatus(.40f + .32f * progress, message);
		});
		Node forest = null;
		if (treesEnabled) {
			loadingStatus = new LoadingStatus(.76f, "Planting island forests...");
			forest = TreeScatter.prepare(world.terrain(), quad, assetManager, world.config().worldSeed());
		}
		try {
			loadingStatus = new LoadingStatus(.85f, "Finding island viewpoints...");
			var islands = new IslandOrbitState();
			islands.initFromTerrain(world.terrain());
			loadingStatus = new LoadingStatus(.88f, "Preparing the tactical map...");
			var mapImage = MapRenderer.prepareTerrainImage(world);
			if (loadingWorker.isShutdown())
				throw new java.util.concurrent.CancellationException();
			return new PreparedTerrain(world, quad, forest, islands, mapImage);
		} catch (RuntimeException | Error failure) {
			if (forest != null)
				forest.getControl(IslandForestControl.class).close();
			throw failure;
		}
	}

	private boolean isLoading() {
		return !sceneReady || sourceLoading || pendingWorld.get() != null || terrainWork != null || !worldInstalled
				|| waitingForFirstTick || loadingFailed;
	}

	private void updateLoading(float tpf) {
		if (loadingOverlay == null)
			return;
		if (worldInstalled && terrainWork == null && pendingWorld.get() == null && !sourceLoading && !loadingFailed) {
			var sim = getActiveSim();
			if (waitingForFirstTick && (!latestSnapshots.isEmpty() || sim == null || sim.isPaused()
					|| sim.getState() == se.hirt.searobots.engine.SimulationLoop.State.STOPPED))
				waitingForFirstTick = false;
			if (!waitingForFirstTick) {
				if (loadingFinishedFrame < 0) {
					loadingFinishedFrame = frameCount;
					loadingStatus = new LoadingStatus(1f, "Ready");
				}
			}
		}
		boolean visible = isLoading() || loadingFinishedFrame < 0 || frameCount - loadingFinishedFrame < 18;
		loadingOverlay.setVisible(visible);
		if (visible) {
			var status = loadingStatus;
			loadingOverlay.update(tpf, cam.getWidth(), cam.getHeight(), status.progress(), status.message());
		}
	}

	private void setupEnvironment() {
		setupInput();

		// Initialize Lemur GUI (must happen before any Lemur widget creation)
		// Note: Glass style requires Groovy which doesn't support Java 25 yet,
		// so we use Lemur's default style instead.
		if (standalone) {
			com.simsilica.lemur.GuiGlobals.initialize(this);
			// Lemur's default scene picking lazily builds collision trees for new terrain/forest
			// batches on the render thread. Only GUI widgets use Lemur's picking in this viewer.
			for (var type : java.util.List.of(com.simsilica.lemur.event.MouseAppState.class,
					com.simsilica.lemur.event.TouchAppState.class)) {
				var picker = stateManager.getState(type);
				if (picker != null) {
					picker.setIncludeDefaultCollisionRoots(false);
					picker.addCollisionRoot(guiViewPort, com.simsilica.lemur.event.PickState.PICK_LAYER_GUI);
				}
			}
		}

		// Lighting
		sun = new DirectionalLight();
		sun.setDirection(new Vector3f(-1, -1, -1).normalizeLocal());
		sun.setColor(ColorRGBA.White.mult(1.2f));
		rootNode.addLight(sun);

		fill = new DirectionalLight();
		fill.setDirection(new Vector3f(1, 0.5f, 1).normalizeLocal());
		fill.setColor(new ColorRGBA(0.3f, 0.4f, 0.5f, 1f));
		rootNode.addLight(fill);

		ambient = new AmbientLight();
		ambient.setColor(new ColorRGBA(0.3f, 0.35f, 0.4f, 1f));
		rootNode.addLight(ambient);

		// The visible sky follows the clock; keep a daylight copy for stable indirect lighting.
		sky = CoastalSky.create(assetManager);
		sky.setShadowMode(RenderQueue.ShadowMode.Off);
		rootNode.attachChild(sky);
		skyEnvironment = new Node("Island sky lighting");
		skyEnvironment.setShadowMode(RenderQueue.ShadowMode.Off);
		skyEnvironment.attachChild(sky.clone(true));
		skyEnvironment.updateGeometricState();
		stateManager.attach(environmentCamera);

		if (!isLowGraphics()) {
			// Keep shadows local even with the 17km world and long tactical-camera far plane.
			// All four samplers are bound for Apple core-profile driver validation.
			islandShadows = new DirectionalLightShadowFilter(assetManager, 2048, 4);
			islandShadows.setLight(sun);
			islandShadows.setLambda(0.75f);
			islandShadows.setShadowIntensity(0.65f);
			islandShadows.setShadowZExtend(260f);
			islandShadows.setShadowZFadeLength(45f);
			islandShadows.setEdgeFilteringMode(EdgeFilteringMode.PCFPOISSON);
			islandShadows.setEdgesThickness(2);
		}

		// Sun disc (billboard in Sky bucket, renders at sky depth)
		Quad sunQuad = new Quad(400, 400);
		sunBillboard = new Geometry("SunDisc", sunQuad);
		Material sunMat = new Material(assetManager, "Common/MatDefs/Misc/Unshaded.j3md");
		sunMat.setTexture("ColorMap", createSunGlowTexture());
		sunMat.getAdditionalRenderState().setBlendMode(RenderState.BlendMode.Additive);
		sunMat.getAdditionalRenderState().setDepthWrite(false);
		sunBillboard.setMaterial(sunMat);
		sunBillboard.setQueueBucket(RenderQueue.Bucket.Sky);
		sunBillboard.addControl(new BillboardControl());
		sunBillboard.setCullHint(Spatial.CullHint.Never);
		// Position along sun direction (opposite of light direction), offset to center the quad
		Vector3f sunPos = sun.getDirection().mult(-900f);
		sunBillboard.setLocalTranslation(sunPos.subtract(200, 200, 0));
		rootNode.attachChild(sunBillboard);

		// Water surface (after sky so reflections pick it up)
		fpp = createFilterPostProcessor(assetManager, renderer, isLowGraphics() ? 0 : settings.getSamples());
		waterFilter = new AtmosphereWaterFilter(rootNode, sun.getDirection().mult(-1));
		waterFilter.setWaterHeight(0f);
		waterFilter.setSpeed(0.45f);
		waterFilter.setWaveScale(0.006f);
		waterFilter.setMaxAmplitude(0.45f);
		// Blue open water with enough haze to soften distant terrain while keeping nearby hulls clear.
		waterFilter.setWaterColor(new ColorRGBA(0.025f, 0.17f, 0.28f, 1f));
		waterFilter.setDeepWaterColor(new ColorRGBA(0.006f, 0.045f, 0.12f, 1f));
		waterFilter.setWaterTransparency(0.16f);
		waterFilter.setUnderWaterFogDistance(376f);
		waterFilter.setColorExtinction(new Vector3f(6f, 18f, 26f));
		waterFilter.setSunScale(3f);
		waterFilter.setLightDirection(sun.getDirection());
		waterFilter.setLightColor(ColorRGBA.White);
		waterFilter.setCausticsIntensity(0.83f);
		WaterQualitySettings.configure(waterFilter, isLowGraphics());
		waterFilter.setFoamIntensity(0.25f);
		waterFilter.setFoamExistence(new Vector3f(0.05f, 1.1f, 0.3f));
		waterFilter.setFoamHardness(1.2f);
		waterFilter.setUseRipples(true);
		waterFilter.setUseSpecular(true);
		waterFilter.setUseRefraction(true);
		// Fog (depth-dependent, updated in updateAtmosphere)
		fogFilter = new FogFilter();
		fogFilter.setFogDistance(2000f);
		fogFilter.setFogDensity(1.0f);
		fogFilter.setFogColor(new ColorRGBA(0.02f, 0.04f, 0.12f, 1f));
		if (!isLowGraphics()) {
			fpp.addFilter(islandShadows);
			islandOcclusion = new SSAOFilter(2f, 1.4f, 0.25f, 0.12f);
			islandOcclusion.setApproximateNormals(true);
			fpp.addFilter(islandOcclusion);
		}
		fpp.addFilter(fogFilter);

		fpp.addFilter(waterFilter);
		if (!isLowGraphics()) {
			godRaysFilter = new UnderwaterGodRaysFilter();
			fpp.addFilter(godRaysFilter);
		}
		underwaterParticles = new UnderwaterParticles(assetManager);
		rootNode.attachChild(underwaterParticles.geometry());
		// Trails, underwater effects and bubble wakes draw after water and fog, which would otherwise
		// obscure them using the depth of the sky or seabed behind them.
		fpp.addFilter(new com.jme3.post.filters.TranslucentBucketFilter());
		if (!isLowGraphics()) {
			// Bloom on glowing objects only (the team lights), so the rest of the scene keeps its look
			var bloom = new SelectiveBloomFilter();
			bloom.setBloomIntensity(2.5f);
			bloom.setBlurScale(1.6f);
			fpp.addFilter(bloom);
		}
		fpp.addFilter(new ToneMapFilter(new Vector3f(4f, 4f, 4f)));
		// FXAA softens foliage silhouettes and provides antialiasing when filter MSAA is unavailable.
		var antialiasing = new FXAAFilter();
		antialiasing.setSubPixelShift(0f);
		fpp.addFilter(antialiasing);
		viewPort.addProcessor(fpp);

	}

	private void loadSubmarineModel() {
		// Load submarine model
		modelNode = new Node("submarineTemplate");
		try {
			Spatial hull = assetManager.loadModel("models/submarine-hybrid.obj");
			generateSmoothNormals(hull);
			SubmarineModelSupport.prepare(assetManager, hull);
			disableBackFaceCulling(hull);
			modelNode.attachChild(hull);
			// Set up pivot nodes for control surfaces (hinge at hull attachment)
			// OBJ coords: Y=fore-aft, X=left-right, Z=up-down
			// Generated model coordinates are already in metres.
			for (TailFlap flap : TAIL_FLAPS)
				setupPivotAt(modelNode, flap.name(), flap.hinge());
			setupPivotAt(modelNode, "elevatorl", new Vector3f(4.3f, -10f, 0f)); // under tower center
			setupPivotAt(modelNode, "elevatorr", new Vector3f(-4.4f, -10f, 0f)); // under tower center
			setupPivotAt(modelNode, "Propeller", SUB_PROP_LOCAL);
			for (int i = 0; i < TUBE_DOORS.length; i++)
				setupPivotAt(modelNode, TUBE_DOORS[i], TUBE_DOOR_PIVOTS[i]);
			System.out.println("Loaded submarine-hybrid.obj");
		} catch (Exception e) {
			System.err.println("Failed to load submarine model: " + e.getMessage());
			// Fallback: red box placeholder
			Box box = new Box(5, 2, 10);
			Geometry ph = new Geometry("placeholder", box);
			Material mat = new Material(assetManager, "Common/MatDefs/Misc/Unshaded.j3md");
			mat.setColor("Color", ColorRGBA.Red);
			ph.setMaterial(mat);
			modelNode.attachChild(ph);
		}
		// Rotate so it faces along Z (model is built along Y axis)
		modelNode.setLocalRotation(new Quaternion().fromAngles(-FastMath.HALF_PI, 0, 0));
		// modelNode is a template for cloning - don't attach to rootNode

	}

	private void loadShipModel() {
		// Load surface ship model template. Same OBJ convention as the submarine
		// (Y fore-aft with the bow at -Y, Z up, metres, waterline at Z=0), so it
		// gets the same rotation and needs no scaling.
		shipModelNode = new Node("surfaceShipTemplate");
		try {
			Spatial shipHull = assetManager.loadModel("models/surface-ship.obj");
			generateSmoothNormals(shipHull);
			disableBackFaceCulling(shipHull);
			shipModelNode.attachChild(shipHull);
			// Single screw on the centreline under the counter; spins about the fore-aft axis
			setupPivotAt(shipModelNode, "Propeller", SHIP_PROP_LOCAL);
			setupPivotAt(shipModelNode, "Rudder", SHIP_RUDDER_LOCAL);
			System.out.println("Loaded surface-ship.obj");
		} catch (Exception e) {
			System.err.println("Failed to load surface ship model: " + e.getMessage());
			Geometry ph = new Geometry("shipPlaceholder", new Box(15f, 75f, 8f));
			Material mat = new Material(assetManager, "Common/MatDefs/Misc/Unshaded.j3md");
			mat.setColor("Color", ColorRGBA.Gray);
			ph.setMaterial(mat);
			shipModelNode.attachChild(ph);
		}
		shipModelNode.setLocalRotation(new Quaternion().fromAngles(-FastMath.HALF_PI, 0, 0));

	}

	private void loadTorpedoModel() {
		// Load torpedo model template (scaled to ~5m, sub is ~75m so torpedo is ~1/15th)
		torpedoModelNode = new Node("torpedoTemplate");
		try {
			Spatial torpHull = assetManager.loadModel("models/torpedo.obj");
			torpHull.setLocalScale(0.19f); // scaled to match physics (5m length)
			// Center the model: Y origin is at 1.57 in model units, shift to geometric center
			torpHull.setLocalTranslation(0, -1.57f * 0.19f, 0);
			// Disable backface culling on all geometries (propeller visible from both sides)
			torpHull.depthFirstTraversal(spatial -> {
				if (spatial instanceof Geometry g) {
					g.getMaterial().getAdditionalRenderState()
							.setFaceCullMode(com.jme3.material.RenderState.FaceCullMode.Off);
				}
			});
			torpedoModelNode.attachChild(torpHull);
			System.out.println("Loaded torpedo.obj (scale 0.19)");
		} catch (Exception e) {
			// Fallback: small yellow elongated sphere
			var cyl = new com.jme3.scene.shape.Sphere(8, 8, 1f);
			Geometry ph = new Geometry("torpPlaceholder", cyl);
			Material mat = new Material(assetManager, "Common/MatDefs/Misc/Unshaded.j3md");
			mat.setColor("Color", ColorRGBA.Yellow);
			ph.setMaterial(mat);
			ph.setLocalScale(0.25f, 2.5f, 0.25f);
			torpedoModelNode.attachChild(ph);
			System.out.println("Using torpedo placeholder geometry");
		}
		torpedoModelNode.setLocalRotation(new Quaternion().fromAngles(-FastMath.HALF_PI, 0, 0));

	}

	private void setupHud() {
		// HUD overlay - top left: sub telemetry
		hudText = new BitmapText(guiFont);
		hudText.setSize(guiFont.getCharSet().getRenderedSize());
		hudText.setColor(ColorRGBA.White);
		hudText.setLocalTranslation(10, settings.getHeight() - 10, 0);
		guiNode.attachChild(hudText);

		// HUD overlay - top right: tactical info
		tacticalText = new BitmapText(guiFont);
		tacticalText.setSize(guiFont.getCharSet().getRenderedSize());
		tacticalText.setColor(new ColorRGBA(0.9f, 0.95f, 1.0f, 1f));
		// Position updated dynamically in updateHud() to track window resize
		guiNode.attachChild(tacticalText);

		// HUD overlay - top center: speed indicator
		speedText = new BitmapText(guiFont);
		speedText.setSize(guiFont.getCharSet().getRenderedSize() * 1.5f);
		speedText.setColor(new ColorRGBA(1f, 1f, 1f, 0.9f));
		speedText.setText("");
		guiNode.attachChild(speedText);

		// HUD overlay - bottom left: clickable replay-filename indicator (shown only during replay)
		replayLabel = new BitmapText(guiFont);
		replayLabel.setSize(guiFont.getCharSet().getRenderedSize());
		replayLabel.setColor(REPLAY_COLOR.clone());
		replayLabel.setText("");
		replayLabel.setCullHint(Spatial.CullHint.Always);
		guiNode.attachChild(replayLabel);

		// HUD overlay - bottom right: keybindings
		keysText = new BitmapText(guiFont);
		keysText.setSize(guiFont.getCharSet().getRenderedSize());
		keysText.setColor(new ColorRGBA(0.7f, 0.7f, 0.7f, 1f));
		keysText.setText("CONTROLS  [H] Close\n" + "[P] Pause / resume   [N] Single step\n"
				+ "[1-6] Speed   [0] Maximum   [.] Next event\n" + "[Tab] Follow next entity   [V] Camera\n"
				+ "[M] Map   [S] Sonar pulses   [F11] Fullscreen\n" + "[T] Trails   [R] Route   [E] Contact estimates\n"
				+ "[W] Waypoints   [G] Strategic waypoints\n" + "[B] Collision volumes   [I] Info / scores\n"
				+ "Pause on: [D] Death   [F] Solution   [L] Launch\n" + "[Space] New map   [Ctrl+R] Re-run seed\n"
				+ "[F2] Simulation   [F3] Rendering\n" + "[Ctrl+C] Copy seed   [Esc] Menu");
		float keysWidth = keysText.getLineWidth();
		float keysHeight = keysText.getHeight();
		keysText.setLocalTranslation(settings.getWidth() - keysWidth - 10, keysHeight + 10, 0);
		guiNode.attachChild(keysText);

		// Toggle status indicators (above keybindings, updated each frame)
		toggleStatusText = new BitmapText(guiFont);
		toggleStatusText.setSize(guiFont.getCharSet().getRenderedSize());
		toggleStatusText.setText("");
		guiNode.attachChild(toggleStatusText);

		// Competition score (compact, centered below speed indicator)
		competitionScoreText = new BitmapText(guiFont);
		competitionScoreText.setSize(guiFont.getCharSet().getRenderedSize() * 1.3f);
		competitionScoreText.setColor(new ColorRGBA(1f, 0.9f, 0.3f, 0.95f));
		competitionScoreText.setText("");
		guiNode.attachChild(competitionScoreText);

		// Competition phase label (centered below score)
		competitionPhaseText = new BitmapText(guiFont);
		competitionPhaseText.setSize(guiFont.getCharSet().getRenderedSize());
		competitionPhaseText.setColor(ColorRGBA.White);
		competitionPhaseText.setText("");
		guiNode.attachChild(competitionPhaseText);

		// Competition details (toggleable, center-left)
		competitionDetailText = new BitmapText(guiFont);
		competitionDetailText.setSize(guiFont.getCharSet().getRenderedSize());
		competitionDetailText.setColor(new ColorRGBA(0.85f, 0.9f, 1f, 0.85f));
		competitionDetailText.setText("");
		guiNode.attachChild(competitionDetailText);

		controlsText = new BitmapText(guiFont);
		controlsText.setSize(14);
		controlsText.setColor(new ColorRGBA(.77f, .84f, .89f, 1));
		controlsText.setText(
				"[H] Controls   [I] Info   [P] Pause   [Tab] Follow   [V] Camera   [M] Map   [S] Sonar   [Esc] Menu");
		keysText.setSize(14);
		keysText.setColor(new ColorRGBA(.82f, .89f, .93f, 1));
		speedText.setSize(15);
		toggleStatusText.setSize(13);
		hudPanel = addHudPanel(hudText);
		tacticalPanel = addHudPanel(tacticalText);
		playbackPanel = addHudPanel(speedText);
		controlsPanel = addHudPanel(controlsText);
		helpPanel = addHudPanel(keysText);
		helpPanel.setBackgroundOpacity(1);
		togglePanel = addHudPanel(toggleStatusText);
		scorePanel = addHudPanel(competitionScoreText);
		phasePanel = addHudPanel(competitionPhaseText);
		detailPanel = addHudPanel(competitionDetailText);

		// Firing solution crosshair (solid circle + cross, built from triangle strips)
		crosshairNode = new Node("crosshair");
		crosshairNode.setCullHint(Spatial.CullHint.Always);
		float r = 37.5f; // circle radius
		float cr = r * 1.5f; // cross extends past circle
		float w = 1.5f; // cross arm half-width (thickness)

		Material chMat = new Material(assetManager, "Common/MatDefs/Misc/Unshaded.j3md");
		chMat.setColor("Color", ColorRGBA.Red);
		chMat.getAdditionalRenderState().setFaceCullMode(RenderState.FaceCullMode.Off);

		// Circle: thick solid ring (inner radius r-w, outer radius r+w)
		int segs = 48;
		float[] circPos = new float[segs * 2 * 3];
		for (int i = 0; i < segs; i++) {
			float a = (float) (2 * Math.PI * i / (segs - 1));
			float cos = FastMath.cos(a), sin = FastMath.sin(a);
			circPos[i * 6] = (r - w) * cos;
			circPos[i * 6 + 1] = (r - w) * sin;
			circPos[i * 6 + 2] = 0;
			circPos[i * 6 + 3] = (r + w) * cos;
			circPos[i * 6 + 4] = (r + w) * sin;
			circPos[i * 6 + 5] = 0;
		}
		Mesh circMesh = new Mesh();
		circMesh.setMode(Mesh.Mode.TriangleStrip);
		circMesh.setBuffer(VertexBuffer.Type.Position, 3, circPos);
		circMesh.updateBound();
		Geometry circGeom = new Geometry("chCircle", circMesh);
		circGeom.setMaterial(chMat);
		crosshairNode.attachChild(circGeom);

		// Cross arms: 4 filled quads (each as 2 triangles)
		float[][] arms = {{-w, r * 0.7f, w, r * 0.7f, w, cr, -w, cr}, // top
				{-w, -cr, w, -cr, w, -r * 0.7f, -w, -r * 0.7f}, // bottom
				{r * 0.7f, -w, r * 0.7f, w, cr, w, cr, -w}, // right
				{-cr, -w, -cr, w, -r * 0.7f, w, -r * 0.7f, -w}, // left
		};
		for (float[] arm : arms) {
			Mesh armMesh = new Mesh();
			armMesh.setBuffer(VertexBuffer.Type.Position, 3,
					new float[] {arm[0], arm[1], 0, arm[2], arm[3], 0, arm[4], arm[5], 0, arm[6], arm[7], 0});
			armMesh.setBuffer(VertexBuffer.Type.Index, 1, new short[] {0, 1, 2, 0, 2, 3});
			armMesh.updateBound();
			Geometry armGeom = new Geometry("chArm", armMesh);
			armGeom.setMaterial(chMat);
			crosshairNode.attachChild(armGeom);
		}

		crosshairGeom = circGeom; // reference for color changes
		crosshairNode.addControl(new BillboardControl());
		rootNode.attachChild(crosshairNode);

		// Torpedo intercept marker (small diamond wireframe)
		{
			var diamond = new com.jme3.scene.shape.Sphere(4, 4, 3f);
			interceptMarker = new Geometry("interceptMarker", diamond);
			Material iMat = new Material(assetManager, "Common/MatDefs/Misc/Unshaded.j3md");
			iMat.setColor("Color", new ColorRGBA(1f, 0.4f, 0.1f, 0.8f));
			iMat.getAdditionalRenderState().setWireframe(true);
			iMat.getAdditionalRenderState().setBlendMode(RenderState.BlendMode.Alpha);
			interceptMarker.setMaterial(iMat);
			interceptMarker.setQueueBucket(RenderQueue.Bucket.Transparent);
			interceptMarker.setCullHint(Spatial.CullHint.Always);
			rootNode.attachChild(interceptMarker);
		}
		explosions = new ExplosionEffects(assetManager, rootNode, guiNode, cam);
		explosions.preload(renderManager);
		wrecks = new WreckEmissions(assetManager, rootNode, cam);
		wakeMaterial = WakeMaterial.create(assetManager);
		sonarPings = new SonarPingEffects(assetManager, rootNode);
		capture = ExplosionCapture.fromSystemProperties(stateManager, guiNode, this::getActiveSim,
				() -> latestTorpedoSnapshots, () -> latestSnapshots, this::stop);
		if (capture != null) {
			capture.waitFor(() -> terrainGeometry != null);
			setDisplayFps(false);
			setDisplayStatView(false);
		}

		cam.setLocation(new Vector3f(0, 15, 60));
		cam.lookAt(Vector3f.ZERO, Vector3f.UNIT_Y);

		// Auto-screenshot: attach only when enabled via -Dscreenshots=true
		if (AUTO_SCREENSHOTS) {
			screenshotState = new ScreenshotAppState("", "SeaRobots");
			stateManager.attach(screenshotState);
			System.out.println("Auto-screenshot mode enabled");
		}

	}

	private void setupStandalone() {
		// Standalone mode: auto-start simulation and register Lemur AppStates
		if (standalone && standaloneWorld != null) {
			setWorld(standaloneWorld);
			if (standaloneSimManager == null)
				standaloneSimManager = new SimulationManager();
			standaloneSimManager.addListener(this);
			if (replayPath != null) {
				// The replay was prepared by the setup worker and remains paused until terrain is ready.
				resumeAfterLoading = true;
			} else if (!openArchivePickerOnStartup) {
				var controllers = SimConfigState.currentControllers();
				var vehicleConfigs = SimConfigState.currentVehicleConfigs();
				var colors = SimConfigState.currentColors();
				if (!controllers.isEmpty()) {
					standaloneSimManager.start(standaloneWorld, controllers, vehicleConfigs, null, colors);
					var loop = standaloneSimManager.currentLoop();
					if (loop != null && initialSpeedMultiplier != null && initialSpeedMultiplier > 0) {
						loop.setSpeedMultiplier(initialSpeedMultiplier);
					}
					resumeAfterLoading = true;
				}
			}

			// Register 2D map view with speed/pause suppliers
			var mapRenderer = standaloneMapRenderer;
			mapRenderer.setSimSpeedSupplier(() -> {
				var sim = standaloneSimManager.currentLoop();
				return sim != null ? sim.getSpeedMultiplier() : 1.0;
			});
			mapRenderer.setSimPausedSupplier(() -> {
				var sim = standaloneSimManager.currentLoop();
				return sim != null && sim.isPaused();
			});
			mapRenderer.setSimStateSupplier(() -> {
				var sim = standaloneSimManager.currentLoop();
				return sim != null ? sim.getState() : se.hirt.searobots.engine.SimulationLoop.State.STOPPED;
			});
			standaloneSimManager.addListener(mapRenderer);
			var nativeMapState = new NativeMapState(mapRenderer);
			stateManager.attach(nativeMapState);

			// Register Lemur GUI AppStates (disabled by default, toggled by keys)
			var simConfigState = new SimConfigState(this::restartSim);
			simConfigState.seedSupplier = () -> standaloneSeed;
			simConfigState.onSeedChanged = seed -> standaloneSeed = seed;
			simConfigState.simManager = standaloneSimManager;
			simConfigState.scene = this;
			stateManager.attach(simConfigState);
			simConfigState.setEnabled(false);

			var waterState = new WaterSettingsState();
			stateManager.attach(waterState);
			waterState.setEnabled(false);

			var replayPickerState = new ReplayPickerState(this::loadReplayFromArchive);
			replayPickerState.scene = this;
			if (activeReplayArchive != null) {
				replayPickerState.setArchive(activeReplayArchive, activeArchiveEntryName);
			}
			stateManager.attach(replayPickerState);
			replayPickerState.setEnabled(false);

			var palette = new CommandPaletteState();
			palette.simManager = standaloneSimManager;
			palette.overlays = overlayConfig;
			palette.treesEnabled = this::isTreesEnabled;
			palette.onToggleTrees = this::setTreesEnabled;
			palette.onHelp = this::toggleHudHelp;
			palette.onNewMap = () -> {
				standaloneSeed = java.util.concurrent.ThreadLocalRandom.current().nextLong();
				restartSim();
			};
			palette.onRerun = this::restartSim;
			palette.onConfigure = () -> simConfigState.setEnabled(true);
			palette.onFlatOcean = () -> loadPatrol(() -> se.hirt.searobots.engine.GeneratedWorld
					.deepFlat(Math.max(2, SimConfigState.currentRosterSize())));
			palette.onLIsland = () -> loadPatrol(se.hirt.searobots.engine.GeneratedWorld::lIslandRecovery);
			palette.onSeedInput = () -> {
				String hex = Long.toHexString(standaloneSeed);
				long window = org.lwjgl.glfw.GLFW.glfwGetCurrentContext();
				org.lwjgl.glfw.GLFW.glfwSetClipboardString(window, hex);
				System.out.println("Seed copied to clipboard: " + hex);
			};
			palette.onLoadReplay = this::loadLatestReplay;
			palette.archiveActionLabel = () -> {
				if (activeReplayArchive == null || activeReplayArchive.entries().size() <= 1)
					return null;
				var zipName = activeReplayArchive.zipPath().getFileName();
				String name = zipName != null ? zipName.toString() : activeReplayArchive.zipPath().toString();
				return "Select match from " + name + " (" + activeReplayArchive.entries().size() + ")...";
			};
			palette.onPickArchiveMatch = this::showActiveReplayPicker;
			stateManager.attach(palette);
			palette.setEnabled(false);

			setupStandaloneInput();

			if (openArchivePickerOnStartup && activeReplayArchive != null) {
				openArchivePickerOnStartup = false;
				showActiveReplayPicker();
			}

		}
	}

	/**
	 * Extra keybindings for standalone mode (sim control, fullscreen).
	 */
	private void setupStandaloneInput() {
		// Ctrl+C: copy seed to clipboard
		inputManager.addMapping("CopySeed", new KeyTrigger(KeyInput.KEY_C));
		inputManager.addListener((ActionListener) (name, isPressed, tpf) -> {
			if (!isPressed)
				return;
			long win = org.lwjgl.glfw.GLFW.glfwGetCurrentContext();
			if (org.lwjgl.glfw.GLFW.glfwGetKey(win,
					org.lwjgl.glfw.GLFW.GLFW_KEY_LEFT_CONTROL) != org.lwjgl.glfw.GLFW.GLFW_PRESS
					&& org.lwjgl.glfw.GLFW.glfwGetKey(win,
							org.lwjgl.glfw.GLFW.GLFW_KEY_RIGHT_CONTROL) != org.lwjgl.glfw.GLFW.GLFW_PRESS)
				return;
			String hex = Long.toHexString(standaloneSeed);
			org.lwjgl.glfw.GLFW.glfwSetClipboardString(win, hex);
			System.out.println("Seed copied: " + hex);
		}, "CopySeed");

		// Space: new random map (or skip to next match during competition)
		inputManager.addMapping("NewMap", new KeyTrigger(KeyInput.KEY_SPACE));
		inputManager.addListener((ActionListener) (name, isPressed, tpf) -> {
			if (!isPressed || dialogOpen)
				return;
			if (activeCompetition != null && activeCompetition.isRunning()) {
				activeCompetition.skipToNext();
			} else {
				standaloneSeed = java.util.concurrent.ThreadLocalRandom.current().nextLong();
				restartSim();
			}
		}, "NewMap");

		// P: pause/unpause
		inputManager.addMapping("Pause", new KeyTrigger(KeyInput.KEY_P));
		inputManager.addListener((ActionListener) (name, isPressed, tpf) -> {
			if (!isPressed || dialogOpen)
				return;
			var sim = getActiveSim();
			if (sim != null)
				sim.setPaused(!sim.isPaused());
		}, "Pause");

		// N: step once
		inputManager.addMapping("StepOnce", new KeyTrigger(KeyInput.KEY_N));
		inputManager.addListener((ActionListener) (name, isPressed, tpf) -> {
			if (!isPressed || dialogOpen)
				return;
			var sim = getActiveSim();
			if (sim != null)
				sim.stepOnce();
		}, "StepOnce");

		// D: pause on death, F: pause on firing solution, L: pause on torpedo launch
		inputManager.addMapping("TogglePauseOnDeath", new KeyTrigger(KeyInput.KEY_D));
		inputManager.addMapping("TogglePauseOnSolution", new KeyTrigger(KeyInput.KEY_F));
		inputManager.addMapping("TogglePauseOnLaunch", new KeyTrigger(KeyInput.KEY_L));
		inputManager.addListener((ActionListener) (name, isPressed, tpf) -> {
			if (!isPressed || dialogOpen)
				return;
			switch (name) {
			case "TogglePauseOnDeath" -> {
				standaloneSimManager.pauseOnDeath = !standaloneSimManager.pauseOnDeath;
				System.out.println("Pause on death: " + (standaloneSimManager.pauseOnDeath ? "ON" : "OFF"));
			}
			case "TogglePauseOnSolution" -> {
				standaloneSimManager.pauseOnTorpedoSolution = !standaloneSimManager.pauseOnTorpedoSolution;
				System.out.println(
						"Pause on torpedo solution: " + (standaloneSimManager.pauseOnTorpedoSolution ? "ON" : "OFF"));
			}
			case "TogglePauseOnLaunch" -> {
				standaloneSimManager.pauseOnTorpedoLaunch = !standaloneSimManager.pauseOnTorpedoLaunch;
				System.out.println(
						"Pause on torpedo launch: " + (standaloneSimManager.pauseOnTorpedoLaunch ? "ON" : "OFF"));
			}
			}
		}, "TogglePauseOnDeath", "TogglePauseOnSolution", "TogglePauseOnLaunch");

		// 1-6, 0: speed multipliers
		inputManager.addMapping("Speed1", new KeyTrigger(KeyInput.KEY_1));
		inputManager.addMapping("Speed2", new KeyTrigger(KeyInput.KEY_2));
		inputManager.addMapping("Speed4", new KeyTrigger(KeyInput.KEY_3));
		inputManager.addMapping("Speed8", new KeyTrigger(KeyInput.KEY_4));
		inputManager.addMapping("Speed16", new KeyTrigger(KeyInput.KEY_5));
		inputManager.addMapping("Speed24", new KeyTrigger(KeyInput.KEY_6));
		inputManager.addMapping("SpeedMax", new KeyTrigger(KeyInput.KEY_0));
		inputManager.addListener((ActionListener) (name, isPressed, tpf) -> {
			if (!isPressed || dialogOpen)
				return;
			// Use competition sim if running, otherwise standalone sim
			var sim = (activeCompetition != null && activeCompetition.isRunning()) ? activeCompetition.currentSim()
					: standaloneSimManager.currentLoop();
			if (sim == null)
				return;
			int mult = switch (name) {
			case "Speed1" -> 1;
			case "Speed2" -> 2;
			case "Speed4" -> 4;
			case "Speed8" -> 8;
			case "Speed16" -> 16;
			case "Speed24" -> 24;
			case "SpeedMax" -> 1_000_000;
			default -> -1;
			};
			if (mult > 0) {
				sim.setSpeedMultiplier(mult);
				// An explicit speed choice ends fast-forward; without this, the next pause
				// event would silently restore the speed from before the fast-forward.
				ffwActive = false;
				// Persist speed across competition phases
				if (activeCompetition != null)
					activeCompetition.setSpeed(mult);
			}
		}, "Speed1", "Speed2", "Speed4", "Speed8", "Speed16", "Speed24", "SpeedMax");

		// . : fast-forward to the next pause event. Boost to max speed and unpause; whichever
		// pause-on-event triggers are enabled (D/F/L) halt playback at the next such event, and
		// the prior speed is restored automatically. Works identically for live and replay.
		inputManager.addMapping("FastForwardEvent", new KeyTrigger(KeyInput.KEY_PERIOD));
		inputManager.addListener((ActionListener) (name, isPressed, tpf) -> {
			if (!isPressed || dialogOpen)
				return;
			var sim = getActiveSim();
			if (sim == null)
				return;
			if (!ffwActive)
				ffwRestoreSpeed = sim.getSpeedMultiplier();
			ffwActive = true;
			sim.setSpeedMultiplier(FFW_MAX_SPEED);
			sim.setPaused(false);
			System.out.println("Fast-forward to next pause event (enable pause-on death/solution/launch with D/F/L)");
		}, "FastForwardEvent");

		// F11: toggle fullscreen
		inputManager.addMapping("Fullscreen", new KeyTrigger(KeyInput.KEY_F11));
		inputManager.addListener((ActionListener) (name, isPressed, tpf) -> {
			if (!isPressed)
				return;
			enqueue(() -> {
				var s = getContext().getSettings();
				boolean goFull = !s.isFullscreen();
				s.setFullscreen(goFull);
				if (goFull) {
					// Use GLFW to get monitor resolution (works on Mac, no AWT)
					long monitor = org.lwjgl.glfw.GLFW.glfwGetPrimaryMonitor();
					var vidMode = monitor != 0L ? org.lwjgl.glfw.GLFW.glfwGetVideoMode(monitor) : null;
					if (vidMode != null) {
						s.setWidth(vidMode.width());
						s.setHeight(vidMode.height());
					}
				} else {
					s.setWidth(isLowGraphics() ? 1280 : 1920);
					s.setHeight(isLowGraphics() ? 720 : 1080);
				}
				releaseDropCallback(org.lwjgl.glfw.GLFW.glfwGetCurrentContext());
				getContext().restart();
				return null;
			});
		}, "Fullscreen");

		// M: toggle 2D map view with cross-fade (registered here alongside other overlay keys)

		// +/- or =/- : zoom map (when map is visible)
		inputManager.addMapping("MapZoomIn", new KeyTrigger(KeyInput.KEY_EQUALS));
		inputManager.addMapping("MapZoomOut", new KeyTrigger(KeyInput.KEY_MINUS));
		inputManager.addListener((ActionListener) (name, isPressed, tpf) -> {
			if (!isPressed)
				return;
			var mapState = stateManager.getState(NativeMapState.class);
			if (mapState != null && mapState.isMapVisible()) {
				var c = inputManager.getCursorPosition();
				mapState.zoomAt(name.equals("MapZoomIn") ? 1.3 : 1 / 1.3, c.x, c.y);
			}
		}, "MapZoomIn", "MapZoomOut");

		// Escape: close active modal picker first, or toggle command palette
		inputManager.deleteMapping("SIMPLEAPP_Exit");
		inputManager.addMapping("CommandPalette", new KeyTrigger(KeyInput.KEY_ESCAPE));
		inputManager.addListener((ActionListener) (name, isPressed, tpf) -> {
			if (!isPressed)
				return;
			var picker = stateManager.getState(ReplayPickerState.class);
			if (picker != null && picker.isEnabled()) {
				picker.setEnabled(false);
				return;
			}
			var palette = stateManager.getState(CommandPaletteState.class);
			if (palette != null)
				palette.setEnabled(!palette.isEnabled());
		}, "CommandPalette");

		// F2: open sim config
		inputManager.addMapping("SimConfig", new KeyTrigger(KeyInput.KEY_F2));
		inputManager.addListener((ActionListener) (name, isPressed, tpf) -> {
			if (!isPressed)
				return;
			var cfg = stateManager.getState(SimConfigState.class);
			if (cfg != null)
				cfg.setEnabled(!cfg.isEnabled());
		}, "SimConfig");

		// F3: toggle water settings
		inputManager.addMapping("WaterSettings", new KeyTrigger(KeyInput.KEY_F3));
		inputManager.addListener((ActionListener) (name, isPressed, tpf) -> {
			if (!isPressed)
				return;
			var ws = stateManager.getState(WaterSettingsState.class);
			if (ws != null) {
				if (!ws.isEnabled()) {
					ws.setWaterFilter(waterFilter);
					ws.setScene(SubmarineScene3D.this);
				}
				ws.setEnabled(!ws.isEnabled());
			}
		}, "WaterSettings");

		ensureDropCallback();
	}

	/**
	 * Installs (or re-installs after fullscreen window restart) a GLFW file-drop handler so users
	 * can drag {@code .srl} combat logs or {@code .zip} replay archives directly onto the viewer
	 * window.
	 */
	private void ensureDropCallback() {
		if (!standalone)
			return;
		long win = org.lwjgl.glfw.GLFW.glfwGetCurrentContext();
		if (win == 0 || win == dropCallbackWindow)
			return;
		releaseDropCallback(0L);
		var callback = org.lwjgl.glfw.GLFWDropCallback.create((window, count, names) -> {
			for (int i = 0; i < count; i++) {
				String dropped = org.lwjgl.glfw.GLFWDropCallback.getName(names, i);
				if (isZipArchivePath(dropped)) {
					enqueue(() -> {
						openReplayArchive(java.nio.file.Path.of(dropped));
						return null;
					});
					return;
				}
				if (isReplayFilePath(dropped)) {
					enqueue(() -> {
						loadReplay(java.nio.file.Path.of(dropped));
						return null;
					});
					return;
				}
			}
		});
		var previous = org.lwjgl.glfw.GLFW.glfwSetDropCallback(win, callback);
		if (previous != null && previous != callback)
			previous.free();
		dropCallback = callback;
		dropCallbackWindow = win;
	}

	private void releaseDropCallback(long activeWindow) {
		if (activeWindow != 0L && activeWindow == dropCallbackWindow)
			org.lwjgl.glfw.GLFW.glfwSetDropCallback(activeWindow, null);
		if (dropCallback != null) {
			dropCallback.free();
			dropCallback = null;
		}
		dropCallbackWindow = 0L;
	}

	private static void configureNativeAwt() {
		// GLFW owns the window and event loop. Java2D is only used for offscreen images
		// (icons, hull decals); headless mode avoids starting a competing AWT toolkit thread.
		if (System.getProperty("java.awt.headless") == null)
			System.setProperty("java.awt.headless", "true");

		// In a GraalVM Native Image executable, java.home is unset; SunFontManager requires a
		// non-null java.home and (on Windows) ${java.home}/lib/fontconfig.bfc to resolve logical
		// fonts for decals. Do not set sun.awt.fontconfig, which forces properties-file parsing.
		if (System.getProperty("java.home") != null)
			return;
		var runtimeDir = java.nio.file.Path.of(System.getProperty("java.io.tmpdir", "."), "searobots-native");
		System.setProperty("java.home", runtimeDir.toString());
		try (var in = SubmarineScene3D.class
				.getResourceAsStream("/META-INF/native-image/searobots-fonts/fontconfig.bfc")) {
			// ${java.home}/lib must exist even without fontconfig.bfc: on Linux, X11FontManager only
			// falls back to system libfontconfig when it can search that directory and finds no
			// OS-specific file there. A missing directory leaves no logical font configuration.
			var libDir = runtimeDir.resolve("lib");
			java.nio.file.Files.createDirectories(libDir);
			if (in != null) {
				var fc = libDir.resolve("fontconfig.bfc");
				if (!java.nio.file.Files.exists(fc) || java.nio.file.Files.size(fc) == 0) {
					var tmp = java.nio.file.Files.createTempFile(libDir, "fontconfig-", ".tmp");
					java.nio.file.Files.copy(in, tmp, java.nio.file.StandardCopyOption.REPLACE_EXISTING);
					try {
						java.nio.file.Files.move(tmp, fc, java.nio.file.StandardCopyOption.REPLACE_EXISTING);
					} catch (java.io.IOException moveEx) {
						java.nio.file.Files.deleteIfExists(tmp);
					}
				}
			}
		} catch (java.io.IOException ignored) {
			// Linux uses system libfontconfig directly and does not bundle fontconfig.bfc.
		}
	}

	private static void loadIcons(AppSettings settings) {
		// macOS: GLFW doesn't support window icons (Cocoa windows use the app bundle icon),
		// and loading via AWT ImageIO deadlocks with GLFW's main-thread requirement.
		if (System.getProperty("os.name", "").toLowerCase().contains("mac"))
			return;

		String[] sizes = {"16", "24", "32", "48", "64", "128", "256", "512", "1024"};
		var icons = new java.util.ArrayList<java.awt.image.BufferedImage>();
		for (String size : sizes) {
			var url = SubmarineScene3D.class.getResource("/icons/searobots-" + size + ".png");
			if (url != null) {
				try {
					icons.add(javax.imageio.ImageIO.read(url));
				} catch (java.io.IOException e) {
					// skip missing sizes
				}
			}
		}
		if (!icons.isEmpty()) {
			settings.setIcons(icons.toArray(new java.awt.image.BufferedImage[0]));
		}
	}

	private void restartSim() {
		if (isLoading())
			return;
		// Stop any active competition
		if (activeCompetition != null) {
			activeCompetition.stopAll();
			activeCompetition = null;
		}

		if (SimConfigState.isCompetitionMode()) {
			runCompetition();
		} else {
			runFreePatrol();
		}
	}

	private void runFreePatrol() {
		long seed = standaloneSeed;
		int vesselCount = Math.max(2, SimConfigState.currentRosterSize());
		loadPatrol(() -> standaloneGenerator
				.generate(se.hirt.searobots.api.MatchConfig.withDefaults(seed).withSubmarineCount(vesselCount)));
	}

	private void loadPatrol(java.util.function.Supplier<GeneratedWorld> source) {
		if (isLoading())
			return;
		sourceLoading = true;
		worldInstalled = false;
		loadingFinishedFrame = -1;
		loadingStatus = new LoadingStatus(.04f, "Generating ocean and islands...");
		var controllers = SimConfigState.currentControllers();
		var vehicleConfigs = SimConfigState.currentVehicleConfigs();
		var colors = SimConfigState.currentColors();
		loadingWorker.submit(() -> {
			try {
				standaloneSimManager.stop();
				var world = source.get();
				if (!controllers.isEmpty())
					standaloneSimManager.start(world, controllers, vehicleConfigs, null, colors);
				enqueue(() -> {
					replayPath = null;
					replayDisplayLabel = null;
					standaloneWorld = world;
					setWorld(world);
					competitionScoreText.setText("");
					competitionPhaseText.setText("");
					competitionDetailText.setText("");
					long win = org.lwjgl.glfw.GLFW.glfwGetCurrentContext();
					org.lwjgl.glfw.GLFW.glfwSetWindowTitle(win,
							"SeaRobots [seed: " + Long.toHexString(standaloneSeed) + "]");
					resumeAfterLoading = !controllers.isEmpty();
					sourceLoading = false;
				});
			} catch (Exception e) {
				enqueue(() -> failLoading(e));
			}
		});
	}

	/**
	 * Finds the newest {@code .srl} under {@code replays/} and plays it back. Wired to the command
	 * palette's "Load latest replay" action.
	 */
	private void loadLatestReplay() {
		java.nio.file.Path dir = SimulationManager.replayDirectory();
		// The current live match is being recorded to an open, still-growing file; never
		// offer it as "latest" or the reader would parse it mid-write.
		var recording = standaloneSimManager.currentRecordingFile();
		try (var files = java.nio.file.Files.list(dir)) {
			var latest = files.filter(p -> p.toString().toLowerCase().endsWith(".srl"))
					.filter(p -> recording == null
							|| !p.toAbsolutePath().normalize().equals(recording.toAbsolutePath().normalize()))
					.max(java.util.Comparator.comparingLong(p -> p.toFile().lastModified()));
			if (latest.isEmpty()) {
				System.out.println("No completed replays found in " + dir.toAbsolutePath());
				return;
			}
			loadReplay(latest.get());
		} catch (java.io.IOException e) {
			System.out.println("No replays directory yet (" + dir.toAbsolutePath() + ")");
		}
	}

	/**
	 * Switches the running viewer over to replaying a recorded {@code .srl} match. Parsing happens
	 * on a background thread so the render loop never stalls; the world (rebuilt by
	 * {@code startReplay} from the recorded config) is applied to the viewers on the render thread,
	 * and playback begins only once they have it.
	 */
	private void loadReplay(java.nio.file.Path srl) {
		if (isZipArchivePath(srl.toString())) {
			openReplayArchive(srl);
			return;
		}
		if (isLoading())
			return;
		closeModalDialogs();
		sourceLoading = true;
		worldInstalled = false;
		loadingFinishedFrame = -1;
		loadingStatus = new LoadingStatus(.04f, "Loading recorded match...");
		if (activeCompetition != null) {
			activeCompetition.stopAll();
			activeCompetition = null;
		}
		loadingWorker.submit(() -> {
			try {
				var start = standaloneSimManager.startReplay(srl);
				if (start == null)
					throw new IllegalStateException("Cannot load replay " + srl);
				enqueue(() -> {
					activeArchiveEntryName = null;
					replayPath = srl.toString();
					replayDisplayLabel = null;
					standaloneSeed = start.header().seed();
					standaloneWorld = start.world();
					setWorld(standaloneWorld);
					competitionScoreText.setText("");
					competitionPhaseText.setText("");
					competitionDetailText.setText("");
					long win = org.lwjgl.glfw.GLFW.glfwGetCurrentContext();
					org.lwjgl.glfw.GLFW.glfwSetWindowTitle(win, "SeaRobots [replay: " + srl.getFileName() + "]");
					resumeAfterLoading = true;
					sourceLoading = false;
				});
			} catch (Exception e) {
				enqueue(() -> failLoading(e));
			}
		});
	}

	/**
	 * Inspects a dropped {@code .zip} archive containing {@code .srl} combat logs. Single-replay
	 * archives begin playing immediately; multi-replay series archives open the match picker.
	 */
	private void openReplayArchive(java.nio.file.Path zipPath) {
		if (isLoading())
			return;
		ReplayArchive archive;
		try {
			archive = ReplayArchive.inspect(zipPath);
		} catch (java.io.IOException | RuntimeException e) {
			System.err.println("Cannot open replay archive " + zipPath + ": " + e.getMessage());
			return;
		}
		boolean sameArchive = activeReplayArchive != null && activeReplayArchive.zipPath().equals(archive.zipPath());
		activeReplayArchive = archive;
		if (!sameArchive) {
			activeArchiveEntryName = null;
		}
		if (archive.entries().size() == 1) {
			loadReplayFromArchive(archive, archive.entries().get(0));
			return;
		}
		showActiveReplayPicker();
	}

	private void showActiveReplayPicker() {
		if (activeReplayArchive == null || activeReplayArchive.entries().isEmpty())
			return;
		closeModalDialogs();
		var sim = getActiveSim();
		if (sim != null) {
			sim.setPaused(true);
		}
		var picker = stateManager.getState(ReplayPickerState.class);
		if (picker != null) {
			picker.setArchive(activeReplayArchive, activeArchiveEntryName);
			picker.setEnabled(true);
		}
	}

	private void closeModalDialogs() {
		var palette = stateManager.getState(CommandPaletteState.class);
		if (palette != null && palette.isEnabled())
			palette.setEnabled(false);
		var cfg = stateManager.getState(SimConfigState.class);
		if (cfg != null && cfg.isEnabled())
			cfg.setEnabled(false);
		var ws = stateManager.getState(WaterSettingsState.class);
		if (ws != null && ws.isEnabled())
			ws.setEnabled(false);
		var picker = stateManager.getState(ReplayPickerState.class);
		if (picker != null && picker.isEnabled())
			picker.setEnabled(false);
	}

	private void loadReplayFromArchive(ReplayArchive archive, ReplayArchive.MatchEntry entry) {
		if (isLoading())
			return;
		closeModalDialogs();
		sourceLoading = true;
		worldInstalled = false;
		loadingFinishedFrame = -1;
		loadingStatus = new LoadingStatus(.04f, "Loading " + entry.fileName() + "...");
		if (activeCompetition != null) {
			activeCompetition.stopAll();
			activeCompetition = null;
		}
		loadingWorker.submit(() -> {
			try {
				var start = standaloneSimManager.startReplayFromZip(archive.zipPath(), entry.entryName());
				if (start == null)
					throw new IllegalStateException(
							"Cannot load replay " + archive.zipPath() + "!" + entry.entryName());
				enqueue(() -> {
					activeReplayArchive = archive;
					activeArchiveEntryName = entry.entryName();
					replayPath = archive.zipPath().toString();
					String label = formatArchiveReplayLabel(archive, entry);
					replayDisplayLabel = label;
					var picker = stateManager.getState(ReplayPickerState.class);
					if (picker != null) {
						picker.setArchive(archive, activeArchiveEntryName);
					}
					standaloneSeed = start.header().seed();
					standaloneWorld = start.world();
					setWorld(standaloneWorld);
					competitionScoreText.setText("");
					competitionPhaseText.setText("");
					competitionDetailText.setText("");
					long win = org.lwjgl.glfw.GLFW.glfwGetCurrentContext();
					org.lwjgl.glfw.GLFW.glfwSetWindowTitle(win, "SeaRobots [replay: " + label + "]");
					resumeAfterLoading = true;
					sourceLoading = false;
				});
			} catch (Exception e) {
				enqueue(() -> failLoading(e));
			}
		});
	}

	private void runCompetition() {
		var names = SimConfigState.currentNames();
		var factories = SimConfigState.currentFactories();
		var colors = SimConfigState.currentColors();
		if (factories.size() < 2) {
			System.out.println("Need 2 ships for competition.");
			return;
		}

		standaloneSimManager.stop();

		var competitors = new java.util.ArrayList<se.hirt.searobots.engine.SubmarineCompetition.Competitor>();
		for (int i = 0; i < factories.size(); i++) {
			competitors
					.add(new se.hirt.searobots.engine.SubmarineCompetition.Competitor(names.get(i), factories.get(i)));
		}

		var callbacks = new CompetitionRunner.ViewerCallbacks() {
			@Override
			public void setTitle(String title) {
				enqueue(() -> {
					try {
						long win = org.lwjgl.glfw.GLFW.glfwGetCurrentContext();
						org.lwjgl.glfw.GLFW.glfwSetWindowTitle(win, title);
					} catch (Exception e) {
						/* ignore */ }
					return null;
				});
			}

			@Override
			public void setCompetitionScore(String score) {
				enqueue(() -> {
					competitionScoreText.setText(score);
					float sw = competitionScoreText.getLineWidth();
					competitionScoreText.setLocalTranslation((cam.getWidth() - sw) / 2f, cam.getHeight() - 35, 0);
					return null;
				});
			}

			@Override
			public void setCompetitionPhase(String phase) {
				if (standaloneMapRenderer != null)
					standaloneMapRenderer.setCompetitionPhase(phase);
				enqueue(() -> {
					competitionPhaseText.setText(phase);
					float pw = competitionPhaseText.getLineWidth();
					competitionPhaseText.setLocalTranslation((cam.getWidth() - pw) / 2f, cam.getHeight() - 58, 0);
					return null;
				});
			}

			@Override
			public void addDetailLine(String line) {
				competitionDetailLines.add(line);
				if (standaloneMapRenderer != null)
					standaloneMapRenderer.addCompetitionResult(line);
				updateDetailHud();
			}

			@Override
			public void clearCompetition() {
				competitionDetailLines.clear();
				if (standaloneMapRenderer != null)
					standaloneMapRenderer.clearCompetitionResults();
				enqueue(() -> {
					competitionScoreText.setText("");
					competitionPhaseText.setText("");
					competitionDetailText.setText("");
					return null;
				});
			}

			@Override
			public void setObjectives(java.util.List<se.hirt.searobots.api.StrategicWaypoint> objectives) {
				if (standaloneMapRenderer != null)
					standaloneMapRenderer.setCompetitionObjectives(objectives);
			}

			@Override
			public void showResultsDialog(String text) {
				System.out.println(text);
			}

			@Override
			public void scheduleDelayed(long delayMs, Runnable action) {
				// Use a daemon thread with sleep for scheduling
				Thread.ofPlatform().daemon().name("comp-delay").start(() -> {
					try {
						Thread.sleep(delayMs);
					} catch (InterruptedException ignored) {
					}
					action.run();
				});
			}
		};

		activeCompetition = new CompetitionRunner(callbacks, standaloneSimManager);
		// Use the current seed as the competition master seed
		var format = se.hirt.searobots.engine.SubmarineCompetition.CompetitionFormat.standard(standaloneSeed);
		System.out.printf("Competition master seed: %s%n", Long.toHexString(standaloneSeed));
		activeCompetition.start(competitors, colors, format);
	}

	/**
	 * Fast-forward-to-event: while active, we've boosted the clock to max speed. Once a
	 * pause-on-event trigger has paused it (or the match ended), restore the speed the user had
	 * before.
	 */
	private void updateFastForward() {
		if (!ffwActive)
			return;
		var sim = getActiveSim();
		if (sim == null || sim.isPaused() || sim.getState() == se.hirt.searobots.engine.SimulationLoop.State.STOPPED) {
			if (sim != null)
				sim.setSpeedMultiplier(ffwRestoreSpeed);
			ffwActive = false;
		}
	}

	/**
	 * Keeps the lower-left replay indicator in sync: shows "REPLAY: &lt;file&gt;" while a replay is
	 * active (hidden otherwise), and animates the brief highlight flash triggered by a click.
	 */
	private void updateReplayLabel(float tpf) {
		if (replayLabel == null)
			return;
		String rp = replayPath;
		String display = replayDisplayLabel;
		if (rp == null || !isReplayActive()) {
			replayLabel.setCullHint(Spatial.CullHint.Always);
			return;
		}
		String labelKey = display != null ? rp + "#" + display : rp;
		if (!labelKey.equals(replayLabelPath)) {
			replayLabelPath = labelKey;
			replayFullPath = new java.io.File(rp).getAbsolutePath();
			String shown = (display != null && !display.isBlank()) ? display : new java.io.File(rp).getName();
			replayLabel.setText("REPLAY: " + shown);
		}
		replayLabel.setCullHint(Spatial.CullHint.Never);
		replayLabel.setLocalTranslation(12, replayLabel.getHeight() + 10, 0);
		if (replayFlash > 0) {
			replayFlash = Math.max(0, replayFlash - tpf);
			float t = replayFlash / REPLAY_FLASH_DURATION; // 1 at click, fading to 0
			replayLabel.setColor(REPLAY_COLOR.clone().interpolateLocal(REPLAY_FLASH_COLOR, t));
		} else {
			replayLabel.setColor(REPLAY_COLOR.clone());
		}
	}

	/** True if the cursor is currently over the visible replay indicator. */
	private boolean replayLabelHit() {
		if (replayLabel == null || replayPath == null || replayLabel.getCullHint() == Spatial.CullHint.Always)
			return false;
		var cursor = inputManager.getCursorPosition();
		float tx = replayLabel.getLocalTranslation().x;
		float ty = replayLabel.getLocalTranslation().y; // top of the text block (jME gui y is up)
		float w = replayLabel.getLineWidth();
		float h = replayLabel.getHeight();
		return cursor.x >= tx && cursor.x <= tx + w && cursor.y >= ty - h && cursor.y <= ty;
	}

	/** Copies the full replay path to the clipboard and starts the highlight flash. */
	private void onReplayLabelClicked() {
		String path = replayFullPath;
		if (path == null)
			return;
		try {
			long win = org.lwjgl.glfw.GLFW.glfwGetCurrentContext();
			org.lwjgl.glfw.GLFW.glfwSetClipboardString(win, path);
		} catch (Exception e) {
			/* clipboard is best-effort */ }
		replayFlash = REPLAY_FLASH_DURATION;
		System.out.println("Copied replay path to clipboard: " + path);
	}

	/**
	 * Whether a replay is what's currently playing. Derived from the active clock rather than
	 * tracked in a flag, so starting any live match or competition hides the replay UI without
	 * bookkeeping.
	 */
	private boolean isReplayActive() {
		return standaloneSimManager != null
				&& standaloneSimManager.currentLoop() instanceof se.hirt.searobots.engine.replay.ReplayPlayer;
	}

	/**
	 * Whether bubbles, wreck emissions and explosions should hold still: while the simulation is
	 * paused (but not when a showreel steps the paused replay itself), or during a scripted
	 * explosion capture.
	 */
	private boolean effectsPaused(se.hirt.searobots.engine.SimClock sim) {
		return (sim != null && sim.isPaused() && showreel == null) || (capture != null && capture.freezing());
	}

	/**
	 * Lets the wake of a torpedo that is gone die away: no new bubbles, and those in the water live
	 * out their time, or hold still while {@code paused}. A live torpedo's wake emitter is disabled
	 * during a pause, and a disabled emitter never ages its particles, so one whose torpedo went
	 * during the pause has to be enabled again here. Returns true once no bubble is left.
	 */
	static boolean wakeSpent(ParticleEmitter wake, boolean paused) {
		wake.setEnabled(!paused);
		wake.setParticlesPerSec(0);
		return wake.getNumVisibleParticles() == 0;
	}

	// ── Showreel access (see Showreel) ──

	/**
	 * Loaded, the first frame shown, the environment lighting baked, and the loading screen gone.
	 */
	boolean showreelSceneReady() {
		return sceneReady && !isLoading() && loadingFinishedFrame >= 0 && frameCount - loadingFinishedFrame >= 20
				&& islandProbe != null && islandProbe.isReady();
	}

	/** Whether trees or island scenery near the camera are still being prepared. */
	boolean sceneryBusy() {
		boolean busy = trees != null && trees.getControl(IslandForestControl.class).statistics().pendingJobs() > 0;
		return busy || islandScenery != null
				&& islandScenery.getControl(IslandSceneryControl.class).statistics().pendingJobs() > 0;
	}

	com.jme3.renderer.Camera showreelCamera() {
		return cam;
	}

	se.hirt.searobots.engine.SimClock showreelClock() {
		return getActiveSim();
	}

	/**
	 * The last tick taken in completely. The showreel waits on this rather than on
	 * {@code latestTick}, which is published before the snapshots of its tick.
	 */
	long showreelTick() {
		return completedTick;
	}

	boolean showreelHasTicked() {
		return completedTick >= 0;
	}

	/**
	 * The exact simulation time of this frame, in ticks. The replay is stepped to the nearest tick;
	 * effects that would visibly step in slow motion, such as sonar wavefronts, use this.
	 */
	void showreelTickTime(double tick) {
		showreelTickTime = tick;
	}

	int showreelFirstSubmarine() {
		var subs = latestSnapshots;
		return subs.isEmpty() ? 0 : subs.getFirst().id();
	}

	OverlayConfig overlayConfig() {
		return overlayConfig;
	}

	/** Sonar pulses drawn boldly enough to read in the overview. */
	void showreelEmphasizePings() {
		if (sonarPings != null)
			sonarPings.setEmphasis(true);
	}

	/** Only the pulses {@code sourceId} sends from {@code fromTick} on; all if it is negative. */
	void showreelFeaturePing(int sourceId, long fromTick) {
		if (sonarPings != null)
			sonarPings.feature(sourceId, fromTick);
	}

	/** The Director, created if the camera has not needed it yet. */
	CinematicDirector showreelDirector() {
		cameraMode = CameraMode.DIRECTOR;
		if (cinematicDirector == null)
			cinematicDirector = new CinematicDirector(() -> latestSnapshots, () -> latestTorpedoSnapshots, subNodes,
					torpedoNodes, standaloneWorld != null ? standaloneWorld.terrain() : null, cam);
		if (sun != null)
			cinematicDirector.setSunDirection(sun.getDirection());
		return cinematicDirector;
	}

	/**
	 * Vehicle smoothing from now on: 1 follows the simulation exactly, a negative value restores
	 * the default.
	 */
	void showreelVehicleLerp(float lerp) {
		vehicleLerpOverride = lerp;
	}

	void clearTrails() {
		trailBuffers.values().forEach(java.util.Deque::clear);
		lastTrailTick = -1;
	}

	/**
	 * Hides the HUD and debugging markers, leaving only {@code keep} (the showreel's overlay) on
	 * screen.
	 */
	void hideForShowreel(Spatial keep) {
		for (Spatial child : guiNode.getChildren())
			if (child != keep)
				child.setCullHint(Spatial.CullHint.Always);
		if (crosshairNode != null)
			crosshairNode.setCullHint(Spatial.CullHint.Always);
		if (interceptMarker != null)
			interceptMarker.setCullHint(Spatial.CullHint.Always);
	}

	/**
	 * Returns the active clock (competition loop, free-patrol loop, or replay player).
	 */
	private se.hirt.searobots.engine.SimClock getActiveSim() {
		if (activeCompetition != null && activeCompetition.isRunning()) {
			return activeCompetition.currentSim();
		}
		return standaloneSimManager == null ? null : standaloneSimManager.currentLoop();
	}

	private void updateDetailHud() {
		enqueue(() -> {
			var lines = List.copyOf(competitionDetailLines);
			var sb = new StringBuilder();
			if (!lines.isEmpty())
				sb.append("SCORE DETAILS  [I] Hide info\n");
			int first = Math.max(0, lines.size() - 20);
			for (int i = first; i < lines.size(); i++)
				sb.append(lines.get(i)).append('\n');
			competitionDetailText.setText(sb.toString().stripTrailing());
			return null;
		});
	}

	private long frameCount = 0;

	// Fast-forward-to-next-event: boost the active clock to max speed, then restore the
	// prior speed once a pause-on-event trigger (or end of match) halts it.
	private static final double FFW_MAX_SPEED = 1_000_000;
	private static final double FAST_FORWARD_TO_SPEED = 40;

	/**
	 * Runs the match fast, once the terrain is in, until the tick asked for with
	 * -Dsearobots.fastForwardTo; {@link #endFastForwardTo} brings it back to normal speed there.
	 */
	private void updateFastForwardTo() {
		var sim = getActiveSim();
		if (fastForwardTo > 0 && sim != null && terrainGeometry != null
				&& sim.getSpeedMultiplier() != FAST_FORWARD_TO_SPEED)
			sim.setSpeedMultiplier(FAST_FORWARD_TO_SPEED);
	}

	/**
	 * Back to normal speed once the fast-forward reaches its tick. Called on the simulation thread,
	 * for every tick, as frames can be seconds apart while the scene loads.
	 */
	private void endFastForwardTo(long tick) {
		if (fastForwardTo <= 0 || tick < fastForwardTo)
			return;
		fastForwardTo = 0;
		var sim = getActiveSim();
		if (sim != null)
			sim.setSpeedMultiplier(1);
		System.out.println("Fast-forwarded to tick " + tick + ", now at normal speed");
	}

	private volatile boolean ffwActive;
	private volatile double ffwRestoreSpeed = 1.0;

	// Clickable replay-filename indicator (lower-left). Clicking copies the full path
	// to the clipboard and plays a brief highlight flash.
	private volatile String replayFullPath; // absolute path shown, copied on click
	private String replayLabelPath; // last replayPath the label text was built for
	private float replayFlash; // seconds remaining in the click-highlight flash
	private static final float REPLAY_FLASH_DURATION = 0.5f;
	private static final ColorRGBA REPLAY_COLOR = new ColorRGBA(0.55f, 0.85f, 1f, 0.9f);
	private static final ColorRGBA REPLAY_FLASH_COLOR = new ColorRGBA(1f, 0.95f, 0.35f, 1f);

	@Override
	public void handleError(String errMsg, Throwable t) {
		System.err.println("JME ERROR: " + errMsg);
		if (t != null)
			t.printStackTrace(System.err);
	}

	@Override
	public void simpleUpdate(float tpf) {
		frameCount++;
		if (!sceneReady) {
			updateSetup();
			updateLoading(tpf);
			return;
		}
		ensureDropCallback();
		updateTerrainLoading();
		updateLoading(tpf);
		if (terrainGeometry == null)
			return;
		if (!probeRequested && environmentCamera.isInitialized()) {
			probeRequested = true;
			// Bake the sky once. Existing ambient lighting modulates IBL with time and depth.
			islandProbe = LightProbeFactory.makeProbe(environmentCamera, skyEnvironment,
					new JobProgressAdapter<LightProbe>() {
						@Override
						public void done(LightProbe result) {
							System.out.println("Island environment lighting ready");
						}
					});
			islandProbe.getArea().setRadius(100000f);
			if (displayedTerrain != null && terrainQuad != null) {
				islandProbe.setPosition(terrainQuad.getLocalTranslation());
				islandProbe.getArea().setRadius(
						(float) Math.max(displayedTerrain.worldWidth(), displayedTerrain.worldHeight()) * 1.5f);
			}
			rootNode.addLight(islandProbe);
		}
		if (TRACK_FPS) {
			fpsWindowSeconds += tpf;
			fpsWindowFrames++;
			fpsWorstFrameSeconds = Math.max(fpsWorstFrameSeconds, tpf);
			if (fpsWindowSeconds >= 5.0) {
				System.out.printf("[FPS] avg %.1f  worst frame %.0f ms  (%s, cam %s)%n",
						fpsWindowFrames / fpsWindowSeconds, fpsWorstFrameSeconds * 1000,
						cam.getLocation().y > 0 ? "above water" : "underwater", cameraMode);
				fpsWindowSeconds = 0;
				fpsWindowFrames = 0;
				fpsWorstFrameSeconds = 0;
			}
		}
		if (frameCount <= 3 || frameCount % 500 == 0) {
			System.out.println("simpleUpdate frame #" + frameCount);
		}
		try {
			// Auto-screenshot camera tour (only when -Dscreenshots=true)
			if (AUTO_SCREENSHOTS && screenshotCountdown > 0 && screenshotsTaken < screenshotCount) {
				// Restore effects on the frame after the tactical shot was rendered.
				if (screenshotTacticalMode && screenshotsTaken >= 8)
					screenshotTacticalMode = false;
				screenshotCountdown--;
				if (screenshotCountdown == 0) {

					screenshotState.takeScreenshot();
					screenshotsTaken++;
					System.out.println("Auto-screenshot " + screenshotsTaken + "/" + screenshotCount + " saved");
					if (screenshotsTaken < screenshotCount) {
						int delay = 20;
						// Island orbit shots after the standard camera tour
						var islandPeaks = islandOrbitState != null ? islandOrbitState.getIslandPeaks()
								: java.util.List.<Vector3f> of();
						if (screenshotsTaken >= 9 && !islandPeaks.isEmpty()) {
							int islandShot = screenshotsTaken - 9;
							int islandIdx = islandShot / 2;
							boolean closeUp = (islandShot % 2) == 1;
							if (islandIdx < islandPeaks.size()) {
								var peak = islandPeaks.get(islandIdx);
								orbitCenter.set(peak.x, peak.y * 0.4f, peak.z);
								if (closeUp) {
									orbitElevation = 0.2f;
									orbitDistance = 150f;
									orbitAzimuth += 1.5f;
								} else {
									orbitElevation = 0.5f;
									orbitDistance = 400f;
									orbitAzimuth += 0.8f;
								}
								delay = 25;
								System.out.printf("Island %d/%d %s (elev=%.0f)%n", islandIdx + 1, islandPeaks.size(),
										closeUp ? "close-up" : "overview", peak.y);
							}
						} else
							switch (screenshotsTaken) {
							case 1 -> { // Coastline from sea level
								orbitElevation = 0.05f;
								orbitDistance = 300f;
								orbitAzimuth = 0.8f;
							}
							case 2 -> { // Island from above, close
								orbitElevation = 0.7f;
								orbitDistance = 800f;
								orbitAzimuth = 1.5f;
							}
							case 3 -> { // Beach/sand detail
								orbitElevation = 0.2f;
								orbitDistance = 200f;
								orbitAzimuth = 2.2f;
							}
							case 4 -> { // Wide view showing multiple islands
								orbitElevation = 0.5f;
								orbitDistance = 4000f;
								orbitAzimuth = 3.0f;
							}
							case 5 -> { // Underwater looking at seabed
								orbitElevation = -0.2f;
								orbitDistance = 250f;
								orbitAzimuth = 4.0f;
							}
							case 6 -> { // Cliff face close-up
								orbitElevation = 0.1f;
								orbitDistance = 150f;
								orbitAzimuth = 5.0f;
							}
							case 7 -> { // Tactical top-down: water/fog off to see terrain
								orbitElevation = 1.5f;
								orbitDistance = 8000f;
								orbitAzimuth = 0f;
								screenshotTacticalMode = true;
								System.out.println("Tactical mode ON for next screenshot");
							}
							case 8 -> { // 2D tactical map overlay
								var ms = stateManager.getState(NativeMapState.class);
								if (ms != null)
									ms.toggle();
								delay = 40; // extra frames for cross-fade
							}
							}
						screenshotCountdown = delay;
					}
				}
			}

			if (showreel != null)
				showreel.beforeVehicles();
			updateVehicles();
			if (showreel != null)
				showreel.beforeCamera();
			updateCamera(tpf);
			updateHud();
			updateCrosshair();
			updateOverlays();
			if (showreel != null)
				updateShowreelMarkers();
			if (sonarPings != null && standaloneMapRenderer != null)
				sonarPings.update(standaloneMapRenderer, displayedTerrain,
						standaloneMapRenderer.getWorld().config().tickRateHz(), overlayConfig.pings,
						Double.isNaN(showreelTickTime) ? standaloneMapRenderer.simTick : showreelTickTime);
			updateFastForward();
			updateReplayLabel(tpf);
			updateFastForwardTo();
			// Keep sun billboard centered on camera (infinitely far away)
			if (sunBillboard != null) {
				Vector3f sunPos = cam.getLocation().add(sun.getDirection().mult(-900f));
				sunBillboard.setLocalTranslation(sunPos.subtract(200, 200, 0));
			}

			// Update toggle status indicators (all active toggles shown in green)
			{
				var sb = new StringBuilder();
				if (overlayConfig.pings)
					sb.append("[S] Sonar  ");
				if (overlayConfig.trails)
					sb.append("[T] Trails  ");
				if (overlayConfig.route)
					sb.append("[R] Route  ");
				if (overlayConfig.contactEstimates)
					sb.append("[E] Contacts  ");
				if (overlayConfig.waypoints)
					sb.append("[W] Waypoints  ");
				if (overlayConfig.strategicWaypoints)
					sb.append("[G] Strategic  ");
				if (showCollisionEllipsoids)
					sb.append("[B] Collision  ");
				if (hudInfoVisible)
					sb.append("[I] Info  ");
				if (standaloneSimManager != null && standaloneSimManager.pauseOnDeath)
					sb.append("[D] Death  ");
				if (standaloneSimManager != null && standaloneSimManager.pauseOnTorpedoSolution)
					sb.append("[F] Solution  ");
				if (standaloneSimManager != null && standaloneSimManager.pauseOnTorpedoLaunch)
					sb.append("[L] Launch  ");
				toggleStatusText.setText(sb.toString());
				toggleStatusText.setColor(new ColorRGBA(.51f, .72f, .76f, 1f));

			}
			layoutHud();
			if (capture != null)
				capture.update(tpf);
			if (showreel != null)
				showreel.afterUpdate();

			sunHour = (startTime.toSecondOfDay() / 3600f + latestTick / 50f / 3600f) % 24f;
			updateAtmosphere();
			WakeMaterial.update(wakeMaterial, waterFilter, fogFilter, godRaysFilter, atmosphereEnabled);
			if (underwaterParticles != null) {
				boolean particlesActive = godRaysEnabled && !debugMode && atmosphereEnabled;
				underwaterParticles.update(effectsPaused(getActiveSim()) ? 0f : tpf, cam.getLocation(), waterFilter,
						fogFilter, godRaysFilter, particlesActive);
			}
		} catch (Throwable t) {
			System.err.println("EXCEPTION in simpleUpdate (frame " + frameCount + "):");
			t.printStackTrace(System.err);
		}
	}

	/**
	 * Set the world to display. Safe to call from any thread. Detached terrain and vegetation are
	 * prepared on the loading worker, then installed on the render thread.
	 */
	public void setWorld(GeneratedWorld world) {
		System.out.println("SubmarineScene3D.setWorld() called, world=" + (world != null));
		pendingWorld.set(world);
		// Reset the cinematic director so it replays the opening flyaround
		cinematicDirector = null;
	}

	public void setStartTime(java.time.LocalTime time) {
		this.startTime = time;
	}

	public java.time.LocalTime getStartTime() {
		return startTime;
	}

	public void setAtmosphereEnabled(boolean enabled) {
		atmosphereEnabled = enabled;
	}

	public void setDebugMode(boolean enabled) {
		debugMode = enabled;
		if (enabled) {
			atmosphereEnabled = false;
		}
	}

	public WaterFilter getWaterFilter() {
		return waterFilter;
	}

	public boolean isAtmosphereEnabled() {
		return atmosphereEnabled;
	}

	public boolean isDebugMode() {
		return debugMode;
	}

	boolean isLowGraphics() {
		return graphicsQuality == GraphicsQuality.LOW;
	}

	/**
	 * Without an explicit --graphics, a software renderer gets the LOW preset: HIGH renders 15-24 s
	 * frames on llvmpipe, long enough for desktops to flag the window as not responding. Runs
	 * before the setup steps, which read the quality when they build the scene.
	 */
	private void autoSelectGraphicsForRenderer(String glRenderer) {
		if (isLowGraphics() || !isSoftwareRenderer(glRenderer))
			return;
		System.out.println("Software OpenGL renderer detected (" + glRenderer
				+ "); auto-selecting --graphics low (pass --graphics high to override)");
		graphicsQuality = GraphicsQuality.LOW;
		godRaysEnabled = false;
		treesEnabled = treesOverride != null ? treesOverride : false;
		settings.setSamples(0);
		if (!settings.isFullscreen()) {
			settings.setWidth(1280);
			settings.setHeight(720);
			long window = org.lwjgl.glfw.GLFW.glfwGetCurrentContext();
			if (window != 0L)
				org.lwjgl.glfw.GLFW.glfwSetWindowSize(window, 1280, 720);
		}
	}

	boolean hasGodRaysFilter() {
		return godRaysFilter != null;
	}

	public boolean isTreesEnabled() {
		return treesEnabled;
	}

	public void setTreesEnabled(boolean enabled) {
		treesEnabled = enabled;
		if (trees != null) {
			trees.setCullHint(enabled ? Spatial.CullHint.Inherit : Spatial.CullHint.Always);
			var ctrl = trees.getControl(IslandForestControl.class);
			if (ctrl != null)
				ctrl.setEnabled(enabled);
		}
		if (islandScenery != null) {
			islandScenery.setCullHint(enabled ? Spatial.CullHint.Inherit : Spatial.CullHint.Always);
			var ctrl = islandScenery.getControl(IslandSceneryControl.class);
			if (ctrl != null)
				ctrl.setEnabled(enabled);
		}
		if (enabled && trees == null && !treesLoading && displayedTerrain != null && terrainQuad != null
				&& standaloneWorld != null) {
			treesLoading = true;
			var terrain = displayedTerrain;
			var quad = terrainQuad;
			long seed = standaloneWorld.config().worldSeed();
			loadingWorker.submit(() -> {
				Node forest;
				try {
					forest = TreeScatter.prepare(terrain, quad, assetManager, seed);
				} catch (RuntimeException | Error e) {
					// Clear the flag so the next toggle can retry.
					enqueue(() -> {
						treesLoading = false;
						return null;
					});
					System.err.println("Planting island forests failed: " + e);
					throw e;
				}
				enqueue(() -> {
					treesLoading = false;
					if (displayedTerrain != terrain || terrainQuad != quad) {
						forest.getControl(IslandForestControl.class).close();
						return null;
					}
					trees = forest;
					var forestCtrl = trees.getControl(IslandForestControl.class);
					forestCtrl.setCamera(cam);
					forestCtrl.setEnabled(treesEnabled);
					trees.setCullHint(treesEnabled ? Spatial.CullHint.Inherit : Spatial.CullHint.Always);
					rootNode.attachChild(trees);
					rootNode.updateGeometricState();
					if (islandScenery == null) {
						islandScenery = IslandSceneryControl.create(terrain, quad, assetManager, cam, seed);
						islandScenery.getControl(IslandSceneryControl.class).setEnabled(treesEnabled);
						islandScenery.setCullHint(treesEnabled ? Spatial.CullHint.Inherit : Spatial.CullHint.Always);
						rootNode.attachChild(islandScenery);
					}
					return null;
				});
			});
		}
	}

	public boolean isGodRaysEnabled() {
		return godRaysEnabled;
	}

	public void setGodRaysEnabled(boolean enabled) {
		godRaysEnabled = enabled;
	}

	public float getGodRaysIntensity() {
		return godRaysFilter != null ? godRaysFilter.getIntensity() : 1f;
	}

	public void setGodRaysIntensity(float intensity) {
		if (godRaysFilter != null)
			godRaysFilter.setIntensity(intensity);
	}

	public void setSimStateSupplier(
		java.util.function.Supplier<se.hirt.searobots.engine.SimulationLoop.State> supplier) {
		this.simStateSupplier = supplier;
	}

	@Override
	public void onTick(
		long tick, List<SubmarineSnapshot> submarines, List<se.hirt.searobots.engine.TorpedoSnapshot> torpedoes) {
		endFastForwardTo(tick);
		updateSubmarines(tick, submarines);
		latestTorpedoSnapshots = torpedoes != null ? torpedoes : List.of();
		if (torpedoes != null)
			for (var t : torpedoes)
				if (t.detonated())
					pendingDetonations.add(new Detonation(tick, t, submarines));
		completedTick = tick; // last: everything of this tick is in place
	}

	@Override
	public void onMatchEnd() {
		// Nothing to do; the scene keeps displaying the last state
	}

	/**
	 * Feed simulation snapshots. Safe to call from any thread.
	 */
	public void updateSubmarines(long tick, List<SubmarineSnapshot> snapshots) {
		latestTick = tick;
		latestSnapshots = List.copyOf(snapshots);
	}

	private void attachTerrain(PreparedTerrain prepared) {
		GeneratedWorld world = prepared.world();

		// Remove previous terrain
		if (terrainGeometry != null) {
			terrainGeometry.removeFromParent();
			terrainGeometry = null;
			terrainQuad = null;
		}
		if (trees != null) {
			trees.getControl(IslandForestControl.class).close();
			trees.removeFromParent();
			trees = null;
		}
		if (islandScenery != null) {
			islandScenery.getControl(IslandSceneryControl.class).close();
			islandScenery.removeFromParent();
			islandScenery = null;
		}

		TerrainMap terrain = world.terrain();
		displayedTerrain = terrain;
		if (godRaysFilter != null) {
			godRaysFilter.setTerrain(terrain);
			if (waterFilter != null)
				waterFilter.syncOcclusion(godRaysFilter);
		}
		if (sonarPings != null)
			sonarPings.clear();
		terrainQuad = prepared.quad();
		terrainQuad.setShadowMode(RenderQueue.ShadowMode.CastAndReceive);
		terrainGeometry = terrainQuad;
		rootNode.attachChild(terrainGeometry);

		// Read start time from config
		startTime = showreel != null ? showreel.timeOfDay() : world.config().startTime();

		// Clear previous vehicle models, transient battle effects, and overlays
		clearTransientBattleEffects();
		for (Node n : subNodes.values())
			n.removeFromParent();
		subNodes.clear();
		teamLightsOut.clear();
		deathPropSpin.clear();
		seenTorpedoes.clear();
		tubeDoorOpenUntil.clear();
		tubeDoorAngle.clear();
		for (Geometry g : ellipsoidGeoms.values())
			g.removeFromParent();
		ellipsoidGeoms.clear();
		for (Geometry[] arr : terrainPointGeoms.values()) {
			for (Geometry g : arr)
				g.removeFromParent();
		}
		terrainPointGeoms.clear();
		for (Node n : trailNodes.values())
			n.removeFromParent();
		trailNodes.clear();
		trailBuffers.clear();
		for (Node n : waypointNodes.values())
			n.removeFromParent();
		waypointNodes.clear();
		renderedWaypoints.clear();
		renderedWaypointColors.clear();
		for (Node n : strategicNodes.values())
			n.removeFromParent();
		strategicNodes.clear();
		renderedStrategicWaypoints.clear();
		for (Node n : routeNodes.values())
			n.removeFromParent();
		routeNodes.clear();
		routeBuffers.clear();
		lastTrailTick = -1;
		latestSnapshots = List.of();
		latestTorpedoSnapshots = List.of();
		pendingDetonations.clear();
		completedTick = -1;

		// Position orbit camera at first spawn
		float worldW = (float) terrain.worldWidth();
		if (islandProbe != null) {
			islandProbe.setPosition(terrainQuad.getLocalTranslation());
			islandProbe.getArea().setRadius((float) Math.max(terrain.worldWidth(), terrain.worldHeight()) * 1.5f);
		}
		// Keep distant island bases visible at every camera height.
		cam.setFrustumFar((float) Math.max(terrain.worldWidth(), terrain.worldHeight()) * 3f);
		var spawns = world.spawnPoints();
		var spawn = spawns.isEmpty() ? new se.hirt.searobots.api.Vec3(0, 0, -50) : spawns.getFirst();
		orbitCenter.set((float) spawn.x(), (float) spawn.z(), (float) -spawn.y());
		orbitDistance = DEFAULT_ORBIT_DISTANCE;
		orbitAzimuth = FastMath.QUARTER_PI;
		orbitElevation = 0.4f;

		// Scatter trees on vegetated terrain when enabled
		trees = prepared.forest();
		if (trees != null) {
			var forestCtrl = trees.getControl(IslandForestControl.class);
			forestCtrl.setCamera(cam);
			forestCtrl.setEnabled(treesEnabled);
			trees.setCullHint(treesEnabled ? Spatial.CullHint.Inherit : Spatial.CullHint.Always);
			rootNode.attachChild(trees);
		}
		// Update ancestors before snapshotting: a subtree update can inherit stale empty light lists.
		rootNode.updateGeometricState();
		if (treesEnabled) {
			islandScenery = IslandSceneryControl.create(terrain, terrainQuad, assetManager, cam,
					world.config().worldSeed());
			rootNode.attachChild(islandScenery);
			if (trees == null)
				setTreesEnabled(true);
		}

		System.out.println("attachTerrain: done, worldWidth=" + worldW);

		// Find island peaks for island orbit cam and screenshot tour
		islandOrbitState = prepared.islands();
		if (AUTO_SCREENSHOTS) {
			// Start with overview of first island
			var peaks = islandOrbitState.getIslandPeaks();
			if (!peaks.isEmpty()) {
				var peak = peaks.getFirst();
				orbitCenter.set(peak.x, peak.y * 0.3f, peak.z);
				System.out.printf("Found %d islands. First peak at (%.0f, %.0f, %.0f)%n", peaks.size(), peak.x, peak.y,
						peak.z);
			}
			// Add island orbit shots: 2 per island (overview + close-up)
			screenshotCount = 9 + islandOrbitState.getIslandCount() * 2;
			orbitElevation = 1.0f;
			orbitDistance = 3000f;
			orbitAzimuth = 0.3f;
			screenshotCountdown = 30;
			screenshotsTaken = 0;
		}
	}

	@Override
	public void destroy() {
		loadingWorker.shutdownNow();
		if (standaloneSimManager != null)
			standaloneSimManager.stop();
		releaseDropCallback(0L);
		if (terrainWork != null && terrainWork.isDone()) {
			try {
				terrainWork.get().close();
			} catch (Exception ignored) {
				// A failed/cancelled preparation has no forest to release.
			}
		}
		if (trees != null)
			trees.getControl(IslandForestControl.class).close();
		if (islandScenery != null)
			islandScenery.getControl(IslandSceneryControl.class).close();
		super.destroy();
	}

	// Island peak finding is now in IslandOrbitState

	// ---- atmosphere ----

	/**
	 * Depth below the surface (in metres) at which dispersed underwater light casts no crisp sun
	 * shadows.
	 */
	static final float SHADOW_DISPERSAL_DEPTH = 30f;

	/**
	 * Directional sun shadow intensity for the current atmosphere and camera altitude. Above water,
	 * shadows follow sun elevation; underwater, scattering disperses direct sunlight so crisp
	 * shadows fade smoothly to zero by {@link #SHADOW_DISPERSAL_DEPTH}.
	 */
	static float sunShadowIntensity(boolean debugMode, boolean atmosphereEnabled, float sunElev, float cameraY) {
		if (debugMode || !atmosphereEnabled || sunElev <= 0f)
			return 0f;
		float depthFade = 1f;
		if (cameraY < 0f) {
			float remaining = Math.max(0f, 1f + cameraY / SHADOW_DISPERSAL_DEPTH);
			depthFade = remaining * remaining;
		}
		return 0.65f * Math.min(1f, sunElev * 4f) * depthFade;
	}

	static boolean godRaysActive(
		boolean godRaysEnabled, boolean debugMode, boolean atmosphereEnabled, boolean waterVisible, float sunElev,
		float cameraY, float waterHeight, float maxAmplitude) {
		return godRaysEnabled && !debugMode && atmosphereEnabled && waterVisible && sunElev > 0.002f
				&& cameraY <= waterHeight + maxAmplitude;
	}

	private void updateAtmosphere() {
		waterFilter.setFogEnabled(atmosphereEnabled);
		// Sun path: equator at equinox. Sun up from 6:00 to 18:00.
		// Arc angle: 0 at east horizon (6am), PI/2 at zenith (noon), PI at west horizon (6pm)
		float sunProgress = (sunHour - 6f) / 12f; // 0..1 during daylight
		boolean sunUp = sunProgress > 0f && sunProgress < 1f;
		float arcAngle = sunProgress * FastMath.PI; // 0..PI

		// Sun elevation (0 = horizon, 1 = zenith)
		float sunElev = sunUp ? FastMath.sin(arcAngle) : 0f;
		CoastalSky.updateDaylight(sky, sunUp ? Math.min(1f, sunElev * 3f) : 0f);
		if (sunBillboard != null)
			sunBillboard.setCullHint(sunUp ? Spatial.CullHint.Never : Spatial.CullHint.Always);
		float camY = cam.getLocation().y; // jME Y = sim depth (negative = underwater)
		if (islandOcclusion != null)
			islandOcclusion.setEnabled(!debugMode && atmosphereEnabled && camY >= 0 && camY < 180f);
		if (islandShadows != null) {
			float shadowIntensity = sunShadowIntensity(debugMode, atmosphereEnabled, sunElev, camY);
			islandShadows.setEnabled(shadowIntensity > 0f);
			islandShadows.setShadowIntensity(shadowIntensity);
		}

		// Sun direction: east-to-west arc through zenith
		// jME: X=east, Y=up. Light direction = where light travels (opposite of sun position)
		if (sunUp) {
			float sunX = FastMath.cos(arcAngle); // +1 east, 0 overhead, -1 west
			float sunY = sunElev;
			var sunDir = new Vector3f(-sunX, -sunY, 0.15f).normalizeLocal();
			sun.setDirection(sunDir);
			waterFilter.setLightDirection(sunDir);
			if (cinematicDirector != null)
				cinematicDirector.setSunDirection(sunDir);
			// Place sun billboard in sun's direction
			var sunPos = cam.getLocation().add(sunDir.mult(-4000f));
			if (sunBillboard != null)
				sunBillboard.setLocalTranslation(sunPos.subtract(200, 200, 0));
		}

		// Sun colour: white at high noon, golden below 30 deg, orange/red below 15 deg
		ColorRGBA sunColor;
		if (!sunUp) {
			sunColor = ColorRGBA.Black;
		} else if (sunElev > 0.5f) {
			// Above 30 deg: full white sunlight
			sunColor = ColorRGBA.White.mult(1.2f);
		} else if (sunElev > 0.26f) {
			// 15-30 deg: blend white to golden
			float t = (sunElev - 0.26f) / 0.24f;
			sunColor = new ColorRGBA(1.2f, 0.9f + 0.3f * t, 0.5f + 0.7f * t, 1f);
		} else {
			// 0-15 deg: blend golden to orange-red
			float t = sunElev / 0.26f;
			sunColor = new ColorRGBA(0.9f + 0.3f * t, 0.3f + 0.6f * t, 0.1f + 0.4f * t, 1f);
		}
		waterFilter.setLightColor(sunColor.mult(1.3f));

		boolean directorHidesWater = cameraMode == CameraMode.DIRECTOR && cinematicDirector != null
				&& cinematicDirector.waterOpacity() < 0.5f;
		boolean waterVisible = !directorHidesWater && !screenshotTacticalMode;
		if (godRaysFilter != null) {
			boolean active = godRaysActive(godRaysEnabled, debugMode, atmosphereEnabled, waterVisible, sunElev, camY,
					waterFilter.getWaterHeight(), waterFilter.getMaxAmplitude());
			godRaysFilter.setEnabled(active);
			if (waterVisible && !debugMode && sunUp) {
				godRaysFilter.syncWithWater(waterFilter);
				godRaysFilter.updateHullOccluders(latestSnapshots, subNodes, cam.getLocation());
				waterFilter.syncOcclusion(godRaysFilter);
			}
		}

		if (debugMode) {
			// Debug mode: no fog, no water effect, full bright flat lighting
			sun.setColor(ColorRGBA.White.mult(1.5f));
			fill.setColor(new ColorRGBA(0.7f, 0.7f, 0.7f, 1f));
			ambient.setColor(new ColorRGBA(0.6f, 0.6f, 0.6f, 1f));
			fogFilter.setEnabled(false);
			waterFilter.setEnabled(false);
			viewPort.setBackgroundColor(new ColorRGBA(0.15f, 0.15f, 0.25f, 1f));
			return;
		}
		// Director mode: simply enable/disable water filter for overhead shots.
		// No transparency manipulation (it causes visual glitches).
		waterFilter.setEnabled(waterVisible);
		if (screenshotTacticalMode)
			fogFilter.setEnabled(false);

		if (!atmosphereEnabled) {
			// Full flat lighting, no fog, but still track sun direction
			sun.setColor(sunUp ? ColorRGBA.White.mult(1.2f) : ColorRGBA.Black);
			fill.setColor(new ColorRGBA(0.5f, 0.6f, 0.7f, 1f));
			ambient.setColor(new ColorRGBA(0.45f, 0.5f, 0.55f, 1f));
			fogFilter.setEnabled(false);
			viewPort.setBackgroundColor(new ColorRGBA(0.02f, 0.04f, 0.12f, 1f));
			return;
		}

		fogFilter.setEnabled(!directorHidesWater && !screenshotTacticalMode);

		// Scale sun intensity by elevation (dimmer near horizon)
		float sunIntensity = sunUp ? Math.min(1f, sunElev * 2f) : 0f;

		if (camY < 0) {
			// Underwater: sun dims with depth, fog thickens
			float depthFactor = Math.max(0f, 1f + camY / 300f);
			sun.setColor(sunColor.mult(depthFactor));
			fill.setColor(new ColorRGBA(0.5f * depthFactor * sunIntensity, 0.6f * depthFactor * sunIntensity,
					0.7f * depthFactor * sunIntensity, 1f));
			ambient.setColor(new ColorRGBA(0.12f + 0.23f * depthFactor * sunIntensity,
					0.14f + 0.26f * depthFactor * sunIntensity, 0.20f + 0.25f * depthFactor * sunIntensity, 1f));

			float fogDist = 500f + 1500f * depthFactor;
			fogFilter.setFogDistance(fogDist);
			fogFilter.setFogDensity(1.5f + 2f * (1f - depthFactor));
			fogFilter.setFogColor(new ColorRGBA(0.008f + 0.027f * depthFactor, 0.025f + 0.05f * depthFactor,
					0.08f + 0.10f * depthFactor, 1f));
			viewPort.setBackgroundColor(fogFilter.getFogColor());
		} else {
			// Above water
			sun.setColor(sunColor);
			fill.setColor(new ColorRGBA(0.4f * sunIntensity + 0.1f, 0.5f * sunIntensity + 0.1f,
					0.6f * sunIntensity + 0.1f, 1f));
			ambient.setColor(new ColorRGBA(0.15f + 0.20f * sunIntensity, 0.18f + 0.22f * sunIntensity,
					0.25f + 0.20f * sunIntensity, 1f));
			// Light distance haze preserves the islands' color and their reflection's palette.
			fogFilter.setFogDistance(7500f);
			fogFilter.setFogDensity(0.4f);
			// Sky colour shifts with sun
			float skyBlend = sunIntensity;
			fogFilter.setFogColor(new ColorRGBA(0.5f * skyBlend, 0.6f * skyBlend, 0.75f * skyBlend, 1f));
			viewPort.setBackgroundColor(new ColorRGBA(0.4f * skyBlend, 0.55f * skyBlend, 0.7f * skyBlend, 1f));
			if (showreel != null && isTacticalOverlayActive()) {
				// The showreel's overview lights the seabed as if seen through clear water, so it reads
				// as ocean floor rather than a grey moonscape, and the team colours stand out against it
				sun.setColor(new ColorRGBA(0.50f, 0.78f, 1.0f, 1f).multLocal(0.4f + 0.7f * sunIntensity));
				fill.setColor(new ColorRGBA(0.04f, 0.16f, 0.26f, 1f));
				ambient.setColor(new ColorRGBA(0.05f, 0.18f, 0.30f, 1f));
			}
		}
	}

	// ---- HUD ----

	private void updateHud() {
		updatePlaybackHud();
		var snapshots = latestSnapshots;
		var torpSnapshots = latestTorpedoSnapshots;

		// Check if selected entity is a torpedo
		var torpSnap = torpSnapshots.stream().filter(t -> t.id() == selectedSubId && t.alive()).findFirst()
				.orElse(null);
		if (torpSnap != null) {
			updateTorpedoHud(torpSnap);
			return;
		}

		var snap = snapshots.stream().filter(s -> s.id() == selectedSubId).findFirst().orElse(null);
		if (snap == null) {
			hudText.setText("");
			tacticalText.setText("");
			return;
		}
		var pos = snap.pose().position();
		double hdgDeg = Math.toDegrees(snap.pose().heading());
		if (hdgDeg < 0)
			hdgDeg += 360;
		double pitchDeg = Math.toDegrees(snap.pose().pitch());
		double rollDeg = Math.toDegrees(snap.pose().roll());

		hudText.setText(String.format(
				"%s%s\n" + "Speed %.1f m/s   Depth %.0f m\n" + "HP %d   Torpedoes %d   Heading %03.0f\u00b0\n"
						+ "Throttle %.0f%%   Rudder %+.0f%%   Planes %+.0f%%\n"
						+ "Pitch %+.1f\u00b0   Roll %+.1f\u00b0",
				snap.name(), snap.forfeited() ? "  /  FORFEIT" : snap.hp() <= 0 ? "  /  SUNK" : "", snap.speed(),
				-pos.z(), snap.hp(), snap.torpedoesRemaining(), hdgDeg, snap.throttle() * 100, snap.rudder() * 100,
				snap.sternPlanes() * 100, pitchDeg, rollDeg));

		// Tactical info panel (top right)
		updateTacticalHud(snap, pos);
	}

	private void updateTorpedoHud(TorpedoSnapshot ts) {
		var pos = ts.pose().position();
		double hdgDeg = Math.toDegrees(ts.pose().heading());
		if (hdgDeg < 0)
			hdgDeg += 360;
		double pitchDeg = Math.toDegrees(ts.pose().pitch());

		// Find owner name
		String ownerName = "?";
		for (var s : latestSnapshots) {
			if (s.id() == ts.ownerId()) {
				ownerName = s.name();
				break;
			}
		}

		// Target/intercept info line (omitted once knocked out)
		String targetLine = "";
		double tx = ts.targetX(), ty = ts.targetY(), tz = ts.targetZ();
		if (ts.hp() > 0 && !Double.isNaN(tx) && !Double.isNaN(ty)) {
			double dx = tx - pos.x();
			double dy = ty - pos.y();
			double dist = Math.sqrt(dx * dx + dy * dy);
			double bearing = Math.toDegrees(Math.atan2(dx, dy));
			if (bearing < 0)
				bearing += 360;
			double tgtDepth = Double.isNaN(tz) ? 0 : -tz;
			targetLine = String.format("Target: %03.0f\u00b0  %.0fm  Depth: %.0fm", bearing, dist, tgtDepth);
		}

		String healthTag;
		if (ts.hp() <= 0) {
			healthTag = "   [DISABLED - SINKING]";
		} else if (ts.controlAuthority() < 0.995) {
			healthTag = String.format("   [FINS %.0f%%]", ts.controlAuthority() * 100.0);
		} else if (ts.hp() < TorpedoSnapshot.DEFAULT_MAX_HP) {
			healthTag = "   [SHOCKED]";
		} else {
			healthTag = "";
		}

		hudText.setText(String.format(
				"TORPEDO #%d  /  %s\n" + "HP %d/%d%s\n" + "Speed %.1f m/s   Depth %.0f m\n"
						+ "Heading %03.0f\u00b0   Pitch %+.1f\u00b0\n" + "Fuel %.0f s   Noise %.0f dB\n%s",
				ts.id(), ownerName, ts.hp(), TorpedoSnapshot.DEFAULT_MAX_HP, healthTag, ts.speed(), -pos.z(), hdgDeg,
				pitchDeg, ts.fuelRemaining(), ts.sourceLevelDb(), targetLine));
		tacticalText.setText("");
	}

	private void updateTacticalHud(SubmarineSnapshot snap, Vec3 pos) {
		var sb = new StringBuilder();

		// Status
		String status = snap.status() != null ? snap.status() : "---";
		sb.append(String.format("TACTICAL  /  %s%n", status));
		sb.append(String.format("Noise: %.0f dB%n", 80 + 20 * Math.log10(Math.max(0.01, snap.noiseLevel()))));

		// Active nav waypoint
		var navWps = snap.waypoints();
		if (navWps != null && !navWps.isEmpty()) {
			var active = navWps.stream().filter(Waypoint::active).findFirst().orElse(null);
			if (active != null) {
				double dx = active.x() - pos.x();
				double dy = active.y() - pos.y();
				double dist = Math.sqrt(dx * dx + dy * dy);
				double bearing = Math.toDegrees(Math.atan2(dx, dy));
				if (bearing < 0)
					bearing += 360;
				String type = active.reverse() ? "REVERSE" : "NAV";
				sb.append(String.format("%n[%s] WP  %03.0f\u00b0  %.0fm  (%.0fm depth)%n", type, bearing, dist,
						-active.z()));
			}
		}

		// Strategic waypoints
		var strats = snap.strategicWaypoints();
		if (strats != null && !strats.isEmpty()) {
			sb.append(String.format("%nTACTICAL PLAN:%n"));
			int first = 0;
			for (int i = 0; i < strats.size(); i++) {
				if (strats.get(i).waypoint().active()) {
					first = i;
					break;
				}
			}
			int end = Math.min(first + 4, strats.size());
			for (int i = first; i < end; i++) {
				var sw = strats.get(i);
				var wp = sw.waypoint();
				double dx = wp.x() - pos.x();
				double dy = wp.y() - pos.y();
				double dist = Math.sqrt(dx * dx + dy * dy);
				double bearing = Math.toDegrees(Math.atan2(dx, dy));
				if (bearing < 0)
					bearing += 360;
				String marker = wp.active() ? "> " : "  ";
				sb.append(String.format("%s%d. %-10s %03.0f\u00b0 %5.0fm%n", marker, i + 1, sw.purpose().name(),
						bearing, dist));
			}
			if (end < strats.size())
				sb.append("  + ").append(strats.size() - end).append(" later waypoints\n");
		}

		// Contact count
		var contacts = snap.contactEstimates();
		if (contacts != null && !contacts.isEmpty()) {
			sb.append(String.format("%nCONTACTS: %d%n", contacts.size()));
			for (var c : contacts.stream()
					.sorted(java.util.Comparator.comparingDouble(c -> Math.hypot(c.x() - pos.x(), c.y() - pos.y())))
					.limit(4).toList()) {
				double dx = c.x() - pos.x();
				double dy = c.y() - pos.y();
				double dist = Math.sqrt(dx * dx + dy * dy);
				double bearing = Math.toDegrees(Math.atan2(dx, dy));
				if (bearing < 0)
					bearing += 360;
				sb.append(String.format("  %03.0f\u00b0  %.0fm%n", bearing, dist));
			}
			if (contacts.size() > 4)
				sb.append("  + ").append(contacts.size() - 4).append(" farther contacts\n");
		}

		tacticalText.setText(sb.toString());

	}

	private HudPanel addHudPanel(BitmapText text) {
		HudPanel panel = new HudPanel(assetManager, text);
		guiNode.attachChild(panel);
		return panel;
	}

	boolean isHudHelpVisible() {
		return hudHelpVisible;
	}

	private void toggleHudHelp() {
		hudHelpVisible = !hudHelpVisible;
	}

	private void updatePlaybackHud() {
		var sim = getActiveSim();
		boolean paused = sim != null && sim.isPaused();
		double speed = sim == null ? 1 : sim.getSpeedMultiplier();
		String playback = paused ? "PAUSED" : speed >= 1_000_000 ? "MAX SPEED" : String.format("%.0fx", speed);
		var world = standaloneMapRenderer == null ? standaloneWorld : standaloneMapRenderer.getWorld();
		long tickRate = world == null ? 50 : world.config().tickRateHz();
		long seconds = latestTick / tickRate;
		speedText.setText(String.format("%s   |   %02d:%02d:%02d   |   %s\nTick %d   /   Time of day %s", playback,
				seconds / 3600, seconds / 60 % 60, seconds % 60, camLabel(), latestTick,
				startTime.plusSeconds(seconds)));
		speedText.setColor(paused ? new ColorRGBA(1, .68f, .38f, 1) : new ColorRGBA(.83f, .91f, .95f, 1));
	}

	/** All positions use the current viewport, including during pause and replay. */
	private void layoutHud() {
		float margin = 12, gap = 10;
		float width = Math.max(1, cam.getWidth() - 2 * margin);
		float height = cam.getHeight();
		float playbackWidth = Math.min(680, width);
		float playbackHeight = playbackPanel.layout((cam.getWidth() - playbackWidth) / 2, height - margin,
				playbackWidth, 3 * speedText.getLineHeight() + 2 * HudPanel.PADDING, 1);
		float top = height - margin - playbackHeight - gap;
		float scoreHeight = scorePanel.layout((cam.getWidth() - playbackWidth) / 2, top, playbackWidth, 48, 1);
		if (scoreHeight > 0)
			top -= scoreHeight + 4;
		float phaseHeight = phasePanel.layout((cam.getWidth() - playbackWidth) / 2, top, playbackWidth, 40, 1);
		if (phaseHeight > 0)
			top -= phaseHeight + gap;
		NativeMapState map = stateManager.getState(NativeMapState.class);
		float footerLeft = map == null ? margin : Math.max(margin, map.minimapRight() + gap);
		float footerWidth = Math.max(1, cam.getWidth() - footerLeft - margin);
		float footerPanelWidth = Math.min(840, footerWidth);
		float controlsHeight = controlsPanel.layout(footerLeft, 100, footerPanelWidth, 64, 1);
		float toggleHeight = togglePanel.layout(footerLeft, 100, footerPanelWidth, 58, 1);
		float footerPanelHeight = Math.max(controlsHeight, toggleHeight);
		controlsPanel.setBackgroundSize(footerPanelWidth, footerPanelHeight);
		togglePanel.setBackgroundSize(footerPanelWidth, footerPanelHeight);
		controlsHeight = controlsHeight > 0 ? footerPanelHeight : 0;
		toggleHeight = toggleHeight > 0 ? footerPanelHeight : 0;
		controlsPanel.setLocalTranslation(footerLeft, margin + controlsHeight, 0);
		float footerTop = margin + controlsHeight + gap;
		togglePanel.setLocalTranslation(footerLeft, footerTop + toggleHeight, 0);
		footerTop += toggleHeight + gap;
		float column = Math.min(440, (width - gap) / 2);
		boolean stacked = width < 650;
		if (stacked)
			column = width;
		float contentBottom = map == null ? footerTop : Math.max(footerTop, map.minimapTop() + gap);
		float available = Math.max(0, top - contentBottom);
		float telemetryHeight = hudPanel.layout(margin, top, column, Math.min(available, 170), 1);
		float tacticalTop = stacked ? top - telemetryHeight - gap : top;
		tacticalPanel.layout(stacked ? margin : cam.getWidth() - margin - column, tacticalTop, column,
				Math.min(320, Math.max(0, tacticalTop - footerTop)), 1);
		float detailTop = top - telemetryHeight - gap;
		if (hudInfoVisible && !competitionDetailText.getText().isBlank()) {
			if (stacked)
				tacticalPanel.setCullHint(Spatial.CullHint.Always);
			detailPanel.layout(margin, detailTop, column, Math.max(0, detailTop - contentBottom), 1);
		} else
			detailPanel.setCullHint(Spatial.CullHint.Always);
		if (!hudInfoVisible || hudHelpVisible) {
			for (HudPanel panel : List.of(hudPanel, tacticalPanel, scorePanel, phasePanel, detailPanel))
				panel.setCullHint(Spatial.CullHint.Always);
		}
		if (hudHelpVisible) {
			playbackPanel.setCullHint(Spatial.CullHint.Always);
			helpPanel.setLocalTranslation(0, 0, 8);
			float helpWidth = Math.min(540, width);
			helpPanel.layout((cam.getWidth() - helpWidth) / 2, height - margin, helpWidth, height - 2 * margin, 1);
		} else {
			helpPanel.setCullHint(Spatial.CullHint.Always);
		}
		if (replayLabel != null)
			replayLabel.setLocalTranslation(footerLeft, footerTop + replayLabel.getHeight(), 0);
	}

	// ---- crosshair ----

	private void updateCrosshair() {
		var snapshots = latestSnapshots;
		// Prefer the selected vessel's firing solution if it has one; otherwise any sub's solution.
		SubmarineSnapshot attacker = null;
		for (var snap : snapshots) {
			if (snap.firingSolution() != null) {
				if (attacker == null || snap.id() == selectedSubId) {
					attacker = snap;
				}
				if (snap.id() == selectedSubId)
					break;
			}
		}
		if (attacker == null) {
			crosshairNode.setCullHint(Spatial.CullHint.Always);
			return;
		}

		var sol = attacker.firingSolution();
		// Find the target sub closest to the firing solution position
		Node targetNode = null;
		double bestDist = Double.MAX_VALUE;
		for (var snap : snapshots) {
			if (snap.id() == attacker.id())
				continue;
			var pos = snap.pose().position();
			double dx = pos.x() - sol.targetX();
			double dy = pos.y() - sol.targetY();
			double dist = Math.sqrt(dx * dx + dy * dy);
			if (dist < bestDist) {
				bestDist = dist;
				targetNode = subNodes.get(snap.id());
			}
		}
		if (targetNode == null) {
			crosshairNode.setCullHint(Spatial.CullHint.Always);
			return;
		}

		// Set crosshair color to attacker's game color
		java.awt.Color awtColor = attacker.color();
		ColorRGBA chColor = new ColorRGBA(awtColor.getRed() / 255f, awtColor.getGreen() / 255f,
				awtColor.getBlue() / 255f, 1f);
		crosshairGeom.getMaterial().setColor("Color", chColor);

		// Position crosshair at target
		crosshairNode.setLocalTranslation(targetNode.getLocalTranslation());
		crosshairNode.setCullHint(Spatial.CullHint.Never);
	}

	// ---- 3D overlays: trails, waypoints, routes ----

	private void updateOverlays() {
		var snapshots = latestSnapshots;
		long tick = latestTick;

		// If simulation time rewound (replay scrub, rerun, or new match before terrain swap), clear stale effects
		if (lastTrailTick >= 0 && tick < lastTrailTick) {
			if (wrecks != null)
				wrecks.clear();
			if (explosions != null)
				explosions.clear();
			pendingDetonations.clear();
			trailBuffers.values().forEach(java.util.Deque::clear);
			trailNodes.values().forEach(Node::detachAllChildren);
			routeBuffers.values().forEach(java.util.List::clear);
			routeNodes.values().forEach(Node::detachAllChildren);
			lastTrailTick = -1;
		}

		for (var snap : snapshots) {
			int id = snap.id();
			var pos = snap.pose().position();
			Vector3f jmePos = new Vector3f((float) pos.x(), (float) pos.z(), (float) -pos.y());
			java.awt.Color awtColor = snap.color();
			ColorRGBA color = new ColorRGBA(awtColor.getRed() / 255f, awtColor.getGreen() / 255f,
					awtColor.getBlue() / 255f, 1f);

			// Recent history fades toward its oldest sample. Tactical shots use wider
			// screen-space ribbons; other shots retain ordinary world geometry.
			var trail = trailBuffers.computeIfAbsent(id, k -> new java.util.ArrayDeque<>());
			if (tick > lastTrailTick
					&& (lastTrailTick < 0 || tick / TRAIL_SAMPLE_INTERVAL > lastTrailTick / TRAIL_SAMPLE_INTERVAL)) {
				trail.addLast(jmePos.clone());
				if (trail.size() > MAX_TRAIL_POINTS)
					trail.removeFirst();
			}
			Node trailNode = overlayNode(trailNodes, id, "trail-");
			trailNode.setCullHint(overlayConfig.trails ? Spatial.CullHint.Never : Spatial.CullHint.Always);
			if (overlayConfig.trails && trail.size() >= 2 && historyNeedsUpdate(trailNode, tick)) {
				TacticalPath path = (TacticalPath) trailNode.getChild("trailLine");
				if (path == null) {
					path = new TacticalPath(assetManager, "trailLine", List.copyOf(trail), color,
							showreel != null ? 7f : 3f, 0.05f, 0.85f, TacticalPath.WorldStyle.LINE);
					trailNode.attachChild(path);
				} else {
					path.setPoints(List.copyOf(trail));
				}
				trailNode.setUserData("historyTick", tick);
			}
			if (overlayConfig.trails)
				updateOverlayGeometry(trailNode);

			Node wpNode = overlayNode(waypointNodes, id, "waypoints-");
			wpNode.setCullHint(overlayConfig.waypoints ? Spatial.CullHint.Never : Spatial.CullHint.Always);
			var waypoints = snap.waypoints();
			if (overlayConfig.waypoints && (!waypoints.equals(renderedWaypoints.get(id))
					|| !awtColor.equals(renderedWaypointColors.get(id)))) {
				wpNode.detachAllChildren();
				renderedWaypoints.put(id, List.copyOf(waypoints));
				renderedWaypointColors.put(id, awtColor);
				int activeIndex = -1;
				for (int i = 0; i < waypoints.size(); i++) {
					if (waypoints.get(i).active()) {
						activeIndex = i;
						break;
					}
				}
				// Controllers can publish their whole path. Passed waypoints are history;
				// the plan begins at the currently active target, when one is supplied.
				var plannedPoints = new java.util.ArrayList<Vector3f>();
				for (int i = Math.max(0, activeIndex); i < waypoints.size(); i++) {
					var wp = waypoints.get(i);
					Vector3f target = new Vector3f((float) wp.x(), (float) wp.z(), (float) -wp.y());
					plannedPoints.add(target);
					wpNode.attachChild(waypointMarker("wp", target, wp.active(), color, false));
				}
				if (plannedPoints.size() >= 2)
					wpNode.attachChild(new TacticalPath(assetManager, "wpPlan", plannedPoints, color, 3f, 0.9f, 0.9f));
				if (activeIndex >= 0) {
					Vector3f target = plannedPoints.getFirst();
					ColorRGBA nextColor = color.clone().interpolateLocal(ColorRGBA.White, 0.65f);
					WaypointDirectionIndicator direction = new WaypointDirectionIndicator(assetManager, "wpDirection",
							HullGeometry.envelope(snap), nextColor);
					direction.setUserData("target", target);
					wpNode.attachChild(direction);
				}
			}
			if (overlayConfig.waypoints) {
				WaypointDirectionIndicator direction = (WaypointDirectionIndicator) wpNode.getChild("wpDirection");
				if (direction != null) {
					// Follow the displayed hull rather than jumping ahead to the latest simulation pose.
					Node vehicle = subNodes.get(id);
					direction.update(vehicle != null ? vehicle.getLocalTranslation() : jmePos,
							vehicle != null ? vehicle.getLocalRotation() : vehicleRotation(snap),
							direction.getUserData("target"), cam, isTacticalOverlayActive());
				}
				updateOverlayGeometry(wpNode);
			}

			Node stNode = overlayNode(strategicNodes, id, "strategic-");
			stNode.setCullHint(overlayConfig.strategicWaypoints ? Spatial.CullHint.Never : Spatial.CullHint.Always);
			var stratWps = snap.strategicWaypoints() != null ? snap.strategicWaypoints()
					: List.<SubmarineSnapshot.StrategicWaypointViz> of();
			if (overlayConfig.strategicWaypoints && !stratWps.equals(renderedStrategicWaypoints.get(id))) {
				stNode.detachAllChildren();
				renderedStrategicWaypoints.put(id, List.copyOf(stratWps));
				for (var sw : stratWps) {
					var wp = sw.waypoint();
					ColorRGBA purposeColor = switch (sw.purpose()) {
					case PATROL -> new ColorRGBA(0.2f, 0.8f, 0.2f, 1f);
					case INVESTIGATE -> new ColorRGBA(1f, 1f, 0.2f, 1f);
					case PING_POSITION -> new ColorRGBA(1f, 0.5f, 0f, 1f);
					case STEALTH_TRANSIT -> new ColorRGBA(0.3f, 0.3f, 0.8f, 1f);
					case INTERCEPT -> new ColorRGBA(1f, 0.2f, 0.2f, 1f);
					case EVADE -> new ColorRGBA(0.8f, 0.2f, 0.8f, 1f);
					case RALLY -> ColorRGBA.Cyan;
					};
					Vector3f target = new Vector3f((float) wp.x(), (float) wp.z(), (float) -wp.y());
					stNode.attachChild(waypointMarker("strategic-wp", target, wp.active(), purposeColor, true));
				}
			}
			if (overlayConfig.strategicWaypoints)
				updateOverlayGeometry(stNode);

			// Full-match history uses a quieter line than the recent trail and the plan.
			var route = routeBuffers.computeIfAbsent(id, k -> new java.util.ArrayList<>());
			if (tick > lastTrailTick
					&& (lastTrailTick < 0 || tick / ROUTE_SAMPLE_INTERVAL > lastTrailTick / ROUTE_SAMPLE_INTERVAL)) {
				route.add(jmePos.clone());
			}
			Node rtNode = overlayNode(routeNodes, id, "route-");
			rtNode.setCullHint(overlayConfig.route ? Spatial.CullHint.Never : Spatial.CullHint.Always);
			if (overlayConfig.route && route.size() >= 2 && historyNeedsUpdate(rtNode, tick)) {
				TacticalPath path = (TacticalPath) rtNode.getChild("routeLine");
				if (path == null) {
					path = new TacticalPath(assetManager, "routeLine", route, color, 2f, 0.45f, 0.45f,
							TacticalPath.WorldStyle.TUBE);
					rtNode.attachChild(path);
				} else {
					path.setPoints(route);
				}
				rtNode.setUserData("historyTick", tick);
			}
			if (overlayConfig.route)
				updateOverlayGeometry(rtNode);
		}
		lastTrailTick = tick;
	}

	private void clearTransientBattleEffects() {
		if (wrecks != null)
			wrecks.clear();
		if (explosions != null)
			explosions.clear();
		if (sonarPings != null)
			sonarPings.clear();
		pendingDetonations.clear();
		for (Node n : torpedoNodes.values())
			n.removeFromParent();
		torpedoNodes.clear();
		for (ParticleEmitter e : torpedoBubbles.values())
			e.removeFromParent();
		torpedoBubbles.clear();
		for (Geometry g : torpedoCollisionGeoms.values())
			g.removeFromParent();
		torpedoCollisionGeoms.clear();
		for (ParticleEmitter e : bubbleEmitters.values())
			e.removeFromParent();
		bubbleEmitters.clear();
		if (crosshairNode != null)
			crosshairNode.setCullHint(Spatial.CullHint.Always);
		if (interceptMarker != null)
			interceptMarker.setCullHint(Spatial.CullHint.Always);
	}

	private static boolean historyNeedsUpdate(Node node, long tick) {
		Long renderedTick = node.getUserData("historyTick");
		return renderedTick == null || renderedTick / 10 != tick / 10;
	}

	private Node overlayNode(Map<Integer, Node> nodes, int id, String prefix) {
		return nodes.computeIfAbsent(id, key -> {
			Node node = new Node(prefix + key);
			rootNode.attachChild(node);
			return node;
		});
	}

	private Geometry waypointMarker(String name, Vector3f target, boolean active, ColorRGBA color, boolean strategic) {
		float radius = strategic ? (active ? 25f : 16f) : (active ? 18f : 10f);
		float halfWidth = strategic ? (active ? 3.5f : 2.5f) : (active ? 2.5f : 1.5f);
		int segments = 32;
		float[] positions = new float[(segments + 1) * 6];
		for (int i = 0; i <= segments; i++) {
			float angle = FastMath.TWO_PI * i / segments;
			float cos = FastMath.cos(angle), sin = FastMath.sin(angle);
			positions[i * 6] = (radius - halfWidth) * cos;
			positions[i * 6 + 1] = (radius - halfWidth) * sin;
			positions[i * 6 + 3] = (radius + halfWidth) * cos;
			positions[i * 6 + 4] = (radius + halfWidth) * sin;
		}
		Mesh mesh = new Mesh();
		mesh.setMode(Mesh.Mode.TriangleStrip);
		mesh.setBuffer(VertexBuffer.Type.Position, 3, positions);
		mesh.updateBound();
		Geometry marker = new Geometry(name, mesh);
		Material material = new Material(assetManager, "Common/MatDefs/Misc/Unshaded.j3md");
		material.setColor("Color", active ? ColorRGBA.White : color);
		material.getAdditionalRenderState().setFaceCullMode(RenderState.FaceCullMode.Off);
		material.getAdditionalRenderState().setDepthTest(false);
		material.getAdditionalRenderState().setDepthWrite(false);
		marker.setMaterial(material);
		marker.setLocalTranslation(target);
		marker.addControl(new BillboardControl());
		marker.setCullHint(Spatial.CullHint.Never);
		marker.setUserData("radius", radius);
		marker.setUserData("pixelRadius", strategic ? (active ? 12f : 9f) : (active ? 9f : 6f));
		return marker;
	}

	private void updateOverlayGeometry(Node node) {
		boolean tactical = isTacticalOverlayActive();
		for (Spatial child : node.getChildren()) {
			if (child instanceof TacticalPath path) {
				path.update(cam, tactical);
			} else {
				Float radius = child.getUserData("radius");
				Float pixels = child.getUserData("pixelRadius");
				if (radius != null && pixels != null && child instanceof Geometry marker) {
					marker.setLocalScale(
							tactical ? overlayMarkerScale(cam, child.getLocalTranslation(), radius, pixels) : 1f);
					var state = marker.getMaterial().getAdditionalRenderState();
					state.setDepthTest(!tactical);
					state.setDepthWrite(!tactical);
					marker.setQueueBucket(tactical ? RenderQueue.Bucket.Transparent : RenderQueue.Bucket.Opaque);
				}
			}
		}
	}

	// Showreel: team-coloured markers that keep vehicles visible in the tactical overview
	private final Map<Integer, Geometry> showreelMarkers = new HashMap<>();

	private void updateShowreelMarkers() {
		boolean tactical = isTacticalOverlayActive();
		var present = new java.util.HashSet<Integer>();
		for (var snap : latestSnapshots) {
			Node node = subNodes.get(snap.id());
			if (node != null)
				placeShowreelMarker(snap.id(), node.getLocalTranslation(), snap.color(), true,
						tactical && snap.hp() > 0, present);
		}
		for (var torpedo : latestTorpedoSnapshots) {
			Node node = torpedoNodes.get(torpedo.id());
			if (node != null && torpedo.alive())
				placeShowreelMarker(torpedo.id(), node.getLocalTranslation(), torpedo.color(), false, tactical,
						present);
		}
		showreelMarkers.entrySet().removeIf(entry -> {
			if (present.contains(entry.getKey()))
				return false;
			entry.getValue().removeFromParent();
			return true;
		});
	}

	private void placeShowreelMarker(
		int id, Vector3f position, java.awt.Color awtColor, boolean submarine, boolean visible,
		java.util.Set<Integer> present) {
		present.add(id);
		Geometry marker = showreelMarkers.computeIfAbsent(id, k -> {
			var color = new ColorRGBA(awtColor.getRed() / 255f, awtColor.getGreen() / 255f, awtColor.getBlue() / 255f,
					0.95f).interpolateLocal(ColorRGBA.White, submarine ? 0.15f : 0.35f);
			color.a = 0.95f;
			Geometry g = ringMarker("showreel-marker-" + k, submarine ? 60f : 18f, submarine ? 16f : 18f, color);
			g.setUserData("pixelRadius", submarine ? 13f : 5f);
			rootNode.attachChild(g);
			return g;
		});
		marker.setLocalTranslation(position);
		marker.setCullHint(visible ? Spatial.CullHint.Never : Spatial.CullHint.Always);
		if (visible) {
			float radius = marker.getUserData("radius");
			float pixels = marker.getUserData("pixelRadius");
			marker.setLocalScale(overlayMarkerScale(cam, position, radius, pixels));
		}
	}

	/** A billboard ring (a disc when {@code halfWidth} reaches the radius) drawn over the scene. */
	private Geometry ringMarker(String name, float radius, float halfWidth, ColorRGBA color) {
		int segments = 40;
		float inner = Math.max(0, radius - halfWidth), outer = radius + (inner > 0 ? halfWidth : 0);
		float[] positions = new float[(segments + 1) * 6];
		for (int i = 0; i <= segments; i++) {
			float angle = FastMath.TWO_PI * i / segments;
			float cos = FastMath.cos(angle), sin = FastMath.sin(angle);
			positions[i * 6] = inner * cos;
			positions[i * 6 + 1] = inner * sin;
			positions[i * 6 + 3] = outer * cos;
			positions[i * 6 + 4] = outer * sin;
		}
		Mesh mesh = new Mesh();
		mesh.setMode(Mesh.Mode.TriangleStrip);
		mesh.setBuffer(VertexBuffer.Type.Position, 3, positions);
		mesh.updateBound();
		Geometry marker = new Geometry(name, mesh);
		Material material = new Material(assetManager, "Common/MatDefs/Misc/Unshaded.j3md");
		material.setColor("Color", color);
		var state = material.getAdditionalRenderState();
		state.setFaceCullMode(RenderState.FaceCullMode.Off);
		state.setBlendMode(RenderState.BlendMode.Alpha);
		state.setDepthTest(false);
		state.setDepthWrite(false);
		marker.setMaterial(material);
		marker.setQueueBucket(RenderQueue.Bucket.Transparent);
		marker.setShadowMode(RenderQueue.ShadowMode.Off);
		marker.addControl(new BillboardControl());
		marker.setUserData("radius", outer);
		return marker;
	}

	private boolean isTacticalOverlayActive() {
		// Water reflections use a different camera, so screen-space geometry is only
		// suitable once the tactical shot has hidden the water.
		return screenshotTacticalMode || cameraMode == CameraMode.DIRECTOR && cinematicDirector != null
				&& cinematicDirector.isTacticalView() && cinematicDirector.waterOpacity() < 0.5f;
	}

	/** Retain the world size close up, with a minimum readable radius in screen pixels. */
	static float overlayMarkerScale(
		com.jme3.renderer.Camera camera, Vector3f position, float radius, float pixelRadius) {
		float depth = position.subtract(camera.getLocation()).dot(camera.getDirection());
		float viewHeight = camera.getHeight() * (camera.getViewPortTop() - camera.getViewPortBottom());
		float unitsPerPixel = (camera.getFrustumTop() - camera.getFrustumBottom()) / Math.max(1f, viewHeight);
		if (!camera.isParallelProjection())
			unitsPerPixel *= Math.max(camera.getFrustumNear(), depth) / camera.getFrustumNear();
		return Math.max(1f, pixelRadius * unitsPerPixel / radius);
	}

	// ---- vehicle tracking ----

	private static Quaternion vehicleRotation(SubmarineSnapshot snapshot) {
		return new Quaternion().fromAngles(-FastMath.HALF_PI - (float) snapshot.pose().pitch(),
				FastMath.PI - (float) snapshot.pose().heading(), (float) snapshot.pose().roll());
	}

	private void updateVehicles() {
		var snapshots = latestSnapshots;
		if (snapshots.isEmpty())
			return;

		float tpf = timer.getTimePerFrame();
		float lerpFactor = vehicleLerpOverride >= 0 ? vehicleLerpOverride : Math.min(1f, tpf * LERP_SPEED);

		for (var snap : snapshots) {
			Node subNode = subNodes.get(snap.id());

			// Target position: sim (X,Y,Z) -> jME (X, Z, -Y)
			var pos = snap.pose().position();
			float jmeX = (float) pos.x();
			float jmeY = (float) pos.z();
			float jmeZ = (float) -pos.y();
			var targetPos = new Vector3f(jmeX, jmeY, jmeZ);

			// Target orientation
			// jME fromAngles(pitch, yaw, roll): positive X pitch = nose down
			// sim pitch: positive = nose up, so negate for jME
			var targetRot = vehicleRotation(snap);

			if (subNode == null) {
				// Create a new vehicle model by cloning the matching template
				Node template = snap.surfaceLocked() ? shipModelNode : modelNode;
				subNode = (Node) template.deepClone();
				subNode.setName("sub-" + snap.id());
				SelectiveBloomFilter.markOccluder(subNode);
				setTeamLights(subNode, snap.color(), true);
				SubmarineDecals.paint(assetManager, subNode, SubmarineDecals.code(snap.shortName(), snap.id()),
						snap.name());
				subNodes.put(snap.id(), subNode);
				rootNode.attachChild(subNode);
				// Snap to position on first appearance
				subNode.setLocalTranslation(targetPos);
				subNode.setLocalRotation(targetRot);
				if (subNodes.size() == 1)
					selectedSubId = snap.id();
			} else {
				// Smoothly interpolate position and rotation
				Vector3f currentPos = subNode.getLocalTranslation();
				subNode.setLocalTranslation(currentPos.interpolateLocal(targetPos, lerpFactor));

				turnToward(subNode, targetRot, lerpFactor);
			}

			// Spin propeller: based on throttle when alive, free-spinning when dead
			Spatial prop = findChild(subNode, "Propeller");
			if (prop != null) {
				if (snap.hp() <= 0 && teamLightsOut.add(snap.id()))
					setTeamLights(subNode, snap.color(), false);
				if (snap.hp() > 0) {
					float spinRate = (float) snap.throttle() * tpf * 8f;
					prop.rotate(0, spinRate, 0);
				} else {
					// Dead: prop freewheels, decaying from water drag
					float spin = deathPropSpin.getOrDefault(snap.id(), 3f);
					spin *= (1f - tpf * 0.3f); // exponential decay, ~3 second half-life
					if (spin < 0.01f)
						spin = 0;
					deathPropSpin.put(snap.id(), spin);
					prop.rotate(0, tpf * spin, 0);
				}
			}

			// Wreck: oil, bubbles and belches of air from a dead submarine
			if (snap.hp() <= 0) {
				var simW = getActiveSim();
				wrecks.update(snap.id(), subNode, tpf, effectsPaused(simW));
			}

			// Animate control surfaces with inertia (slerp toward target)
			// ~3 deg/s actuator rate: full throw in ~8 seconds
			float surfaceLerp = Math.min(1f, tpf * SURFACE_SPEED);

			float rudderAngle = (float) snap.rudder() * RUDDER_THROW; // +/- 0.4 rad (~23 deg)
			float elevAngle = (float) -snap.sternPlanes() * 0.3f; // +/- 0.3 rad (~17 deg)
			var targetElev = new Quaternion().fromAngles(elevAngle, 0, 0);

			for (TailFlap flap : TAIL_FLAPS) {
				Spatial s = findChild(subNode, flap.name());
				if (s != null)
					turnToward(s,
							new Quaternion().fromAngleAxis(
									flapAngle(flap.axis(), (float) snap.rudder(), (float) snap.sternPlanes()),
									flap.axis()),
							surfaceLerp);
			}
			Spatial shipRudder = findChild(subNode, "Rudder"); // a surface ship's, on a vertical stock
			if (shipRudder != null)
				turnToward(shipRudder, new Quaternion().fromAngleAxis(rudderAngle, Vector3f.UNIT_Z), surfaceLerp);

			Spatial el = findChild(subNode, "elevatorl");
			Spatial er = findChild(subNode, "elevatorr");
			if (el != null)
				turnToward(el, targetElev, surfaceLerp);
			if (er != null)
				turnToward(er, targetElev, surfaceLerp);

			// Bubble emitter: cavitation noise visualization
			// The cache is by submarine id, which a new match (the same seed, say) reuses for new models: an emitter
			// on a model since replaced is stale
			ParticleEmitter bubbles = bubbleEmitters.get(snap.id());
			if (bubbles != null && bubbles.getParent() != subNode) {
				bubbles.removeFromParent();
				bubbles = null;
			}
			if (bubbles == null) {
				bubbles = new ParticleEmitter("bubbles-" + snap.id(), ParticleMesh.Type.Triangle, 200);

				bubbles.setMaterial(wakeMaterial);
				bubbles.setQueueBucket(RenderQueue.Bucket.Translucent);
				bubbles.setImagesX(1);
				bubbles.setImagesY(3);
				bubbles.setStartColor(new ColorRGBA(1f, 1f, 1f, 0.6f));
				bubbles.setEndColor(new ColorRGBA(0.8f, 0.9f, 1f, 0f));
				bubbles.setStartSize(0.15f);
				bubbles.setEndSize(0.5f);
				bubbles.setGravity(0, -5f, 0); // bubbles rise (negative = upward in local space)
				bubbles.setLowLife(0.5f);
				bubbles.setHighLife(2f);
				bubbles.getParticleInfluencer().setInitialVelocity(new Vector3f(0, 2f, 0));
				bubbles.getParticleInfluencer().setVelocityVariation(0.5f);
				// Emit from the propeller hub; subNode's local frame is the model frame.
				bubbles.setLocalTranslation(snap.surfaceLocked() ? SHIP_PROP_LOCAL : SUB_PROP_LOCAL);
				subNode.attachChild(bubbles);
				bubbleEmitters.put(snap.id(), bubbles);
			}

			// Scale emission rate by noise level (noiseLevel is linear, ~1.0 = quiet, ~10+ = loud)
			float noise = (float) snap.noiseLevel();
			float emitRate = Math.max(0, (noise - 1.5f) * 30f); // no bubbles below noise 1.5
			var simL = getActiveSim();
			boolean bubblesFrozen = effectsPaused(simL);
			bubbles.setEnabled(!bubblesFrozen);
			bubbles.setParticlesPerSec(bubblesFrozen ? 0 : emitRate);

			// Debug collision ellipsoid
			Geometry ellGeom = ellipsoidGeoms.get(snap.id());
			if (ellGeom == null) {
				var sphere = new com.jme3.scene.shape.Sphere(24, 24, 1f);
				ellGeom = new Geometry("ellipsoid-" + snap.id(), sphere);
				Material ellMat = new Material(assetManager, "Common/MatDefs/Misc/Unshaded.j3md");
				var ec = snap.color();
				ellMat.setColor("Color",
						new ColorRGBA(ec.getRed() / 255f, ec.getGreen() / 255f, ec.getBlue() / 255f, 0.15f));
				ellMat.getAdditionalRenderState().setBlendMode(RenderState.BlendMode.Alpha);
				ellMat.getAdditionalRenderState().setWireframe(true);
				ellGeom.setMaterial(ellMat);
				ellGeom.setQueueBucket(RenderQueue.Bucket.Transparent);
				rootNode.attachChild(ellGeom);
				ellipsoidGeoms.put(snap.id(), ellGeom);
			}
			ellGeom.setCullHint(showCollisionEllipsoids ? Spatial.CullHint.Never : Spatial.CullHint.Always);
			if (showCollisionEllipsoids) {
				// Use model's interpolated position so ellipsoid tracks visual model
				// (not raw snapshot position, which leads at high sim speeds)
				Vector3f subModelPos = subNode.getLocalTranslation();
				Quaternion subModelRot = subNode.getLocalRotation();

				// Hull-body envelope shared with collision and fuse geometry.
				var envelope = HullGeometry.envelope(snap);
				ellGeom.setLocalRotation(subModelRot);
				// OBJ +Y points aft, while the engine's longitudinal offset is along forward.
				Vector3f offset = subModelRot
						.mult(new Vector3f(0, (float) -envelope.forwardOffset(), (float) envelope.upOffset()));
				ellGeom.setLocalTranslation(subModelPos.add(offset));
				// OBJ axes: X = beam, Y = length, Z = height.
				ellGeom.setLocalScale((float) envelope.semiBeam(), (float) envelope.semiLength(),
						(float) envelope.semiHeight());
			}

			// Purple markers show the same adaptive terrain contact hull used by physics.
			var contactConfig = snap.surfaceLocked() ? VehicleConfig.surfaceShip() : VehicleConfig.submarine();
			var terrainPoints = showCollisionEllipsoids && displayedTerrain != null
					? HullGeometry.terrainContactPoints(snap.pose().position(), snap.pose().heading(),
							snap.pose().pitch(), contactConfig, displayedTerrain)
					: HullGeometry.terrainSamplePoints(contactConfig);
			if (terrainPoints.length == 0) {
				terrainPoints = HullGeometry.terrainSamplePoints(contactConfig);
			}
			Geometry[] tpGeoms = terrainPointGeoms.get(snap.id());
			if (tpGeoms == null || tpGeoms.length != terrainPoints.length) {
				if (tpGeoms != null) {
					for (var marker : tpGeoms) {
						marker.removeFromParent();
					}
				}
				tpGeoms = new Geometry[terrainPoints.length];
				var tpSphere = new com.jme3.scene.shape.Sphere(8, 8, 0.25f);
				Material tpMat = new Material(assetManager, "Common/MatDefs/Misc/Unshaded.j3md");
				tpMat.setColor("Color", new ColorRGBA(0.7f, 0.2f, 0.9f, 0.8f));
				tpMat.getAdditionalRenderState().setBlendMode(RenderState.BlendMode.Alpha);
				for (int tp = 0; tp < tpGeoms.length; tp++) {
					tpGeoms[tp] = new Geometry("tp-" + snap.id() + "-" + tp, tpSphere);
					tpGeoms[tp].setMaterial(tpMat);
					tpGeoms[tp].setQueueBucket(RenderQueue.Bucket.Transparent);
					rootNode.attachChild(tpGeoms[tp]);
				}
				terrainPointGeoms.put(snap.id(), tpGeoms);
			}
			for (var tpg : tpGeoms) {
				tpg.setCullHint(showCollisionEllipsoids ? Spatial.CullHint.Never : Spatial.CullHint.Always);
			}
			if (showCollisionEllipsoids) {
				double simX = snap.pose().position().x();
				double simY = snap.pose().position().y();
				double simZ = snap.pose().position().z();
				double hdg = snap.pose().heading();
				double pit = snap.pose().pitch();
				double cosH = Math.cos(hdg), sinH = Math.sin(hdg);
				double cosP = Math.cos(pit), sinP = Math.sin(pit);

				// Local frame vectors (sim coords: X=east, Y=north, Z=up)
				// Forward: heading=0 -> +Y (north), so fwd = (sinH, cosH, 0) * cosP + (0,0,sinP)
				double fwdX = sinH * cosP, fwdY = cosH * cosP, fwdZ = sinP;
				// Right: perpendicular in horizontal plane
				double rightX = cosH, rightY = -sinH, rightZ = 0;
				// Up: cross(fwd, right)
				double upX = -sinH * sinP, upY = -cosH * sinP, upZ = cosP;

				for (int tp = 0; tp < tpGeoms.length; tp++) {
					var point = terrainPoints[tp];
					double x = simX + rightX * point.x() + fwdX * point.y() + upX * point.z();
					double y = simY + rightY * point.x() + fwdY * point.y() + upY * point.z();
					double z = simZ + rightZ * point.x() + fwdZ * point.y() + upZ * point.z();
					// sim (X,Y,Z) -> JME (X, Z, -Y)
					tpGeoms[tp].setLocalTranslation((float) x, (float) z, (float) -y);
				}
			}
		}

		// ── Torpedo 3D rendering ──
		var torpSnapshots = latestTorpedoSnapshots;
		updateTubeDoors(snapshots, torpSnapshots, tpf);
		// Remove 3D models immediately for torpedoes that have detonated or expired so an intact
		// weapon never lingers inside its own explosion while the camera shakes.
		var activeTorpIds = torpSnapshots.stream().filter(ts -> ts.alive() && !ts.detonated())
				.mapToInt(TorpedoSnapshot::id).boxed().collect(java.util.stream.Collectors.toSet());
		torpedoNodes.entrySet().removeIf(entry -> {
			if (!activeTorpIds.contains(entry.getKey())) {
				entry.getValue().removeFromParent();
				return true;
			}
			return false;
		});

		for (var ts : torpSnapshots) {
			if (!ts.alive() || ts.detonated())
				continue;
			var tPos = ts.pose().position();
			float tx = (float) tPos.x();
			float ty = (float) tPos.z(); // sim Z -> JME Y
			float tz = (float) -tPos.y(); // sim Y -> JME -Z

			var targetPos = new Vector3f(tx, ty, tz);
			float tHeading = (float) -ts.pose().heading() + FastMath.PI;
			float tPitch = (float) ts.pose().pitch();
			var targetRot = new Quaternion().fromAngles(-FastMath.HALF_PI - tPitch, tHeading, 0);

			Node torpNode = torpedoNodes.get(ts.id());
			if (torpNode == null) {
				torpNode = (Node) torpedoModelNode.deepClone();
				torpNode.setName("torpedo-" + ts.id());
				SelectiveBloomFilter.markOccluder(torpNode);
				if (!torpNode.getChildren().isEmpty() && torpNode.getChild(0) instanceof Node torpHull)
					TorpedoRing.attach(assetManager, torpHull, ts.color(), TORPEDO_RING[0], TORPEDO_RING[1],
							TEAM_LIGHT_LEVEL, TEAM_LIGHT_GLOW);
				torpedoNodes.put(ts.id(), torpNode);
				rootNode.attachChild(torpNode);
				torpNode.setLocalTranslation(targetPos);
				torpNode.setLocalRotation(targetRot);
			} else {
				// Smooth interpolation (same lerpFactor as subs)
				Vector3f currentPos = torpNode.getLocalTranslation();
				torpNode.setLocalTranslation(currentPos.interpolateLocal(targetPos, lerpFactor));
				turnToward(torpNode, targetRot, lerpFactor);
			}
			TorpedoRing.setPowered(torpNode, ts.color(), ts.hp() > 0, TEAM_LIGHT_LEVEL, TEAM_LIGHT_GLOW);
			// Spin the torpedo's contra-rotating propellers in proportion to speed (freewheeling slowly if knocked out)
			if (ts.speed() > 1) {
				float spinRate = ts.hp() > 0 ? 0.4f : 0.07f;
				float spin = tpf * (float) ts.speed() * spinRate;
				Spatial torpProp = findChild(torpNode, "Propeller"), torpPropAft = findChild(torpNode, "PropellerAft");
				if (torpProp != null)
					torpProp.rotate(0, spin, 0);
				if (torpPropAft != null)
					torpPropAft.rotate(0, -spin, 0);
			}

			// Torpedo wake bubbles (much more than sub: torpedo is loud and fast)
			ParticleEmitter torpBub = torpedoBubbles.get(ts.id());
			if (torpBub == null) {
				torpBub = new ParticleEmitter("torpWake-" + ts.id(), ParticleMesh.Type.Triangle, 150);

				torpBub.setMaterial(wakeMaterial);
				torpBub.setQueueBucket(RenderQueue.Bucket.Translucent);
				torpBub.setImagesX(1);
				torpBub.setImagesY(3);
				torpBub.setStartColor(new ColorRGBA(1f, 1f, 1f, 0.5f));
				torpBub.setEndColor(new ColorRGBA(0.7f, 0.85f, 1f, 0f));
				torpBub.setStartSize(0.3f);
				torpBub.setEndSize(2f);
				torpBub.setGravity(0, -3f, 0); // jME subtracts gravity: negative Y makes bubbles rise
				torpBub.setLowLife(0.3f);
				torpBub.setHighLife(1.5f);
				torpBub.getParticleInfluencer().setInitialVelocity(new Vector3f(0, 2f, 0));
				torpBub.getParticleInfluencer().setVelocityVariation(0.6f);
				rootNode.attachChild(torpBub);
				torpedoBubbles.put(ts.id(), torpBub);
			}
			// Use the model's interpolated position (not raw targetPos) so that
			// bubbles and collision cylinder stay aligned with the visual model,
			// especially at high sim speeds where lerp causes lag.
			Vector3f modelPos = torpNode.getLocalTranslation();
			Quaternion modelRot = torpNode.getLocalRotation();

			// Position bubbles at the visual stern, accounting for pitch.
			// Stern = -forward direction in sim coords
			float simH = (float) ts.pose().heading();
			float simP = (float) ts.pose().pitch();
			float halfLen = TORP_HALF_LENGTH;
			float cosP = (float) Math.cos(simP);
			float sinP = (float) Math.sin(simP);
			float sternSimX = -(float) Math.sin(simH) * cosP * halfLen;
			float sternSimY = -(float) Math.cos(simH) * cosP * halfLen;
			float sternSimZ = -sinP * halfLen;
			torpBub.setLocalTranslation(modelPos.x + sternSimX, modelPos.y + sternSimZ, // JME Y = sim Z
					modelPos.z - sternSimY); // JME Z = -sim Y
			// Freeze both emission and existing particles during pause or a scripted capture
			var simLoop = getActiveSim();
			boolean paused = effectsPaused(simLoop);
			torpBub.setEnabled(!paused);
			int wakeRate = ts.hp() > 0 ? Math.max(0, (int) (ts.speed() * 4)) : 0;
			torpBub.setParticlesPerSec(paused ? 0 : wakeRate);
			// Torpedo collision cylinder (B key)
			Geometry torpCollGeom = torpedoCollisionGeoms.get(ts.id());
			if (torpCollGeom == null) {
				var cyl = new com.jme3.scene.shape.Cylinder(8, 12, TORP_RADIUS, TORP_HALF_LENGTH * 2, true);
				torpCollGeom = new Geometry("torpColl-" + ts.id(), cyl);
				Material collMat = new Material(assetManager, "Common/MatDefs/Misc/Unshaded.j3md");
				collMat.setColor("Color", new ColorRGBA(1f, 1f, 0f, 0.3f));
				collMat.getAdditionalRenderState().setBlendMode(RenderState.BlendMode.Alpha);
				collMat.getAdditionalRenderState().setWireframe(true);
				torpCollGeom.setMaterial(collMat);
				torpCollGeom.setQueueBucket(RenderQueue.Bucket.Transparent);
				rootNode.attachChild(torpCollGeom);
				torpedoCollisionGeoms.put(ts.id(), torpCollGeom);
			}
			torpCollGeom.setCullHint(showCollisionEllipsoids ? Spatial.CullHint.Never : Spatial.CullHint.Always);
			if (showCollisionEllipsoids) {
				torpCollGeom.setLocalTranslation(modelPos);
				var cylRot = modelRot.mult(new Quaternion().fromAngles(FastMath.HALF_PI, 0, 0));
				torpCollGeom.setLocalRotation(cylRot);
			}
		}

		// Clean up collision geoms and wake bubbles for removed torpedoes
		torpedoCollisionGeoms.entrySet().removeIf(entry -> {
			if (!activeTorpIds.contains(entry.getKey())) {
				if (entry.getValue() != null)
					entry.getValue().removeFromParent();
				return true;
			}
			return false;
		});
		boolean wakesPaused = effectsPaused(getActiveSim());
		torpedoBubbles.entrySet().removeIf(entry -> {
			if (!activeTorpIds.contains(entry.getKey()) && wakeSpent(entry.getValue(), wakesPaused)) {
				entry.getValue().removeFromParent();
				return true;
			}
			return false;
		});

		// Update intercept marker for selected torpedo
		{
			TorpedoSnapshot selTorp = null;
			for (var ts : torpSnapshots) {
				if (ts.id() == selectedSubId && ts.alive()) {
					selTorp = ts;
					break;
				}
			}
			if (selTorp != null && selTorp.hp() > 0 && !Double.isNaN(selTorp.targetX())
					&& !Double.isNaN(selTorp.targetY())) {
				float ix = (float) selTorp.targetX();
				float iy = (float) (Double.isNaN(selTorp.targetZ()) ? selTorp.pose().position().z()
						: selTorp.targetZ());
				float iz = (float) -selTorp.targetY();
				interceptMarker.setLocalTranslation(ix, iy, iz);
				interceptMarker.setCullHint(Spatial.CullHint.Never);
				// Color matches torpedo owner
				var tc = selTorp.color();
				interceptMarker.getMaterial().setColor("Color",
						new ColorRGBA(tc.getRed() / 255f, tc.getGreen() / 255f, tc.getBlue() / 255f, 0.8f));
			} else {
				interceptMarker.setCullHint(Spatial.CullHint.Always);
			}
		}

		// Detonations queued by onTick: the sim reports a detonated torpedo for one tick only, which a frame can
		// easily miss at speed. During fast-forward, ones the clock has already left behind are skipped.
		var simNow = getActiveSim();
		boolean skipStale = simNow != null && simNow.getSpeedMultiplier() > DETONATION_SKIP_SPEED;
		for (Detonation d; (d = pendingDetonations.poll()) != null;) {
			Node lingeringTorp = torpedoNodes.remove(d.torpedo().id());
			if (lingeringTorp != null)
				lingeringTorp.removeFromParent();
			ParticleEmitter lingeringWake = torpedoBubbles.get(d.torpedo().id());
			if (lingeringWake != null)
				lingeringWake.setParticlesPerSec(0);
			if (skipStale && d.tick() < latestTick - DETONATION_MAX_AGE_TICKS)
				continue;
			var tPose = d.torpedo().pose();
			var tPos = tPose.position();
			float hdg = (float) tPose.heading();
			float pit = (float) tPose.pitch();
			Vector3f torpFwd = new Vector3f(FastMath.sin(hdg) * FastMath.cos(pit), FastMath.sin(pit),
					-FastMath.cos(hdg) * FastMath.cos(pit));
			var ec = d.torpedo().color();
			boolean subHit = false;
			for (var s : d.submarines())
				subHit |= s.pose().position().distanceTo(tPos) < EXPLOSION_HIT_RANGE;
			var blast = explosions.spawn(new Vector3f((float) tPos.x(), (float) tPos.z(), (float) -tPos.y()), torpFwd,
					new ColorRGBA(ec.getRed() / 255f, ec.getGreen() / 255f, ec.getBlue() / 255f, 1f), subHit,
					(float) d.torpedo().detonationYield());
			if (capture != null)
				capture.onDetonation(blast, subHit);
		}

		// Retain wreck bubbles and surface oil slicks only for submarines that are currently dead (hp <= 0),
		// so starting a new seed or rewinding a replay immediately disposes previous wrecks even when sub IDs repeat.
		wrecks.retain(snapshots.stream().filter(s -> s.hp() <= 0).map(SubmarineSnapshot::id)
				.collect(java.util.stream.Collectors.toSet()));

		// Animate the explosions; they hold still while the simulation is paused
		var simForExplosions = getActiveSim();
		explosions.update(tpf, effectsPaused(simForExplosions));

		// Update orbit center tracking (skip for island orbit - stays on island peak)
		if (cameraMode == CameraMode.ISLAND_ORBIT && islandOrbitState != null) {
			float newAzimuth = islandOrbitState.update(tpf, orbitAzimuth);
			if (!Float.isNaN(newAzimuth)) {
				orbitAzimuth = newAzimuth;
			}
			orbitCenter.set(islandOrbitState.getOrbitCenter());
			if (islandOrbitState.transitionJustEnded()) {
				orbitDistance = islandOrbitState.getOrbitDistance();
				orbitElevation = islandOrbitState.getOrbitElevation();
			}
		} else {
			// Check both sub nodes and torpedo nodes
			Node selected = subNodes.get(selectedSubId);
			if (selected == null)
				selected = torpedoNodes.get(selectedSubId);
			if (selected != null) {
				Vector3f targetPos = selected.getLocalTranslation();
				if (transitionTimer > 0) {
					transitionTimer -= tpf;
					Vector3f toTarget = targetPos.subtract(orbitCenter);
					float targetAzimuth = FastMath.atan2(toTarget.x, toTarget.z);
					float angleDiff = targetAzimuth - orbitAzimuth;
					while (angleDiff > FastMath.PI)
						angleDiff -= FastMath.TWO_PI;
					while (angleDiff < -FastMath.PI)
						angleDiff += FastMath.TWO_PI;
					orbitAzimuth += angleDiff * Math.min(1f, tpf * 5f);
				} else {
					boolean isTorpedo = torpedoNodes.containsKey(selectedSubId);
					if (isTorpedo) {
						// Torpedoes are small and fast: snap orbit center directly
						orbitCenter.set(targetPos);
					} else {
						float dist = orbitCenter.distance(targetPos);
						float speed = dist > 100f ? 3f : 5f;
						float factor = Math.min(1f, tpf * speed);
						if (dist > 10f)
							factor = Math.max(factor, 0.05f);
						orbitCenter.interpolateLocal(targetPos, factor);
					}
				}
			}
		} // end if not ISLAND_ORBIT
	}

	// ---- camera system ----

	private SubmarineSnapshot findSnapshot(int id) {
		for (var snap : latestSnapshots) {
			if (snap.id() == id)
				return snap;
		}
		return null;
	}

	private void setupInput() {
		// Tab to cycle between submarines
		inputManager.addMapping("CycleSub", new KeyTrigger(KeyInput.KEY_TAB));
		inputManager.addListener((ActionListener) (name, isPressed, tpf) -> {
			if (isPressed && !dialogOpen) {
				// In Director mode, Tab exits to Orbit on the current entity
				if (cameraMode == CameraMode.DIRECTOR) {
					cameraMode = CameraMode.ORBIT;
					if (waterFilter != null)
						waterFilter.setEnabled(true);
					if (fogFilter != null)
						fogFilter.setEnabled(true);
					System.out.println("Camera: Orbit (exited Director)");
					return;
				}
				// In Island Orbit mode, Tab starts a smooth fly-over to the next island
				if (cameraMode == CameraMode.ISLAND_ORBIT && islandOrbitState != null
						&& islandOrbitState.getIslandCount() > 0) {
					islandOrbitState.cycleToNextIsland(orbitCenter);
					return;
				}
				if (latestSnapshots.isEmpty())
					return;
				// Merge sub + torpedo IDs for cycling
				var subIds = latestSnapshots.stream().mapToInt(SubmarineSnapshot::id).boxed().toList();
				var torpIds = latestTorpedoSnapshots.stream().filter(TorpedoSnapshot::alive)
						.mapToInt(TorpedoSnapshot::id).boxed().toList();
				var allIds = new java.util.ArrayList<>(subIds);
				allIds.addAll(torpIds);
				var ids = allIds.stream().mapToInt(Integer::intValue).toArray();
				int currentIdx = 0;
				for (int i = 0; i < ids.length; i++) {
					if (ids[i] == selectedSubId) {
						currentIdx = i;
						break;
					}
				}
				selectedSubId = ids[(currentIdx + 1) % ids.length];
				chaseInitialized = false;
				// Adjust orbit distance: closer for torpedoes (they're tiny)
				if (selectedSubId >= 1000) {
					orbitDistance = Math.min(orbitDistance, 60f);
				}
				if (cameraMode == CameraMode.ORBIT) {
					transitionTimer = LOOK_PHASE_DURATION;
				} else {
					modeTransFromPos.set(cam.getLocation());
					modeTransFromLookAt.set(orbitCenter);
					modeTransTimer = MODE_TRANS_DURATION;
				}
				System.out.println("Tracking: " + latestSnapshots.stream().filter(s -> s.id() == selectedSubId)
						.map(SubmarineSnapshot::name).findFirst().orElse("?"));
			}
		}, "CycleSub");

		// V to cycle camera modes
		inputManager.addMapping("CycleCamera", new KeyTrigger(KeyInput.KEY_V));
		inputManager.addListener((ActionListener) (name, isPressed, tpf) -> {
			if (isPressed && !dialogOpen) {
				// Ignore V when Ctrl is held (Ctrl+V = paste in dialogs)
				long win = org.lwjgl.glfw.GLFW.glfwGetCurrentContext();
				if (org.lwjgl.glfw.GLFW.glfwGetKey(win,
						org.lwjgl.glfw.GLFW.GLFW_KEY_LEFT_CONTROL) == org.lwjgl.glfw.GLFW.GLFW_PRESS
						|| org.lwjgl.glfw.GLFW.glfwGetKey(win,
								org.lwjgl.glfw.GLFW.GLFW_KEY_RIGHT_CONTROL) == org.lwjgl.glfw.GLFW.GLFW_PRESS)
					return;
				modeTransFromPos.set(cam.getLocation());
				modeTransFromLookAt.set(orbitCenter);
				cameraMode = cameraMode.next();
				modeTransTimer = MODE_TRANS_DURATION;
				chaseInitialized = false;
				if (cameraMode == CameraMode.FREE_LOOK) {
					freeLookAzimuth = orbitAzimuth;
					freeLookElevation = orbitElevation;
					freeLookDistance = orbitDistance;
					freeLookCenter.set(orbitCenter);
				}
				if (cameraMode == CameraMode.FLY_BY) {
					pickFlyByStation();
				}
				if (cameraMode == CameraMode.ISLAND_ORBIT) {
					float[] params = islandOrbitState != null ? islandOrbitState.activate(orbitCenter) : null;
					if (params != null) {
						orbitDistance = params[0];
						orbitElevation = clampOrbitElevation(params[1], true);
					} else {
						orbitElevation = clampOrbitElevation(orbitElevation, true);
					}
				}
				// Restore water/fog when leaving director mode
				if (cameraMode != CameraMode.DIRECTOR) {
					if (waterFilter != null)
						waterFilter.setEnabled(true);
					if (fogFilter != null)
						fogFilter.setEnabled(true);
				}
				System.out.println("Camera: " + cameraMode.label());
			}
		}, "CycleCamera");

		// Overlay and help toggles (unified across 2D and 3D)
		inputManager.addMapping("ToggleSonar", new KeyTrigger(KeyInput.KEY_S));
		inputManager.addMapping("ToggleHelp", new KeyTrigger(KeyInput.KEY_H));
		inputManager.addMapping("ToggleTrails", new KeyTrigger(KeyInput.KEY_T));
		inputManager.addMapping("ToggleRoute", new KeyTrigger(KeyInput.KEY_R));
		inputManager.addMapping("ToggleContacts", new KeyTrigger(KeyInput.KEY_E));
		inputManager.addMapping("ToggleWaypoints", new KeyTrigger(KeyInput.KEY_W));
		inputManager.addMapping("ToggleStrategic", new KeyTrigger(KeyInput.KEY_G));
		inputManager.addMapping("ToggleEllipsoids", new KeyTrigger(KeyInput.KEY_B));
		inputManager.addMapping("ToggleInfo", new KeyTrigger(KeyInput.KEY_I));
		inputManager.addMapping("ToggleMap", new KeyTrigger(KeyInput.KEY_M));
		inputManager.addListener((ActionListener) (name, isPressed, tpf) -> {
			if (!isPressed || dialogOpen)
				return;
			switch (name) {
			case "ToggleSonar" -> overlayConfig.pings = !overlayConfig.pings;
			case "ToggleHelp" -> toggleHudHelp();
			case "ToggleTrails" -> overlayConfig.trails = !overlayConfig.trails;
			case "ToggleRoute" -> overlayConfig.route = !overlayConfig.route;
			case "ToggleContacts" -> overlayConfig.contactEstimates = !overlayConfig.contactEstimates;
			case "ToggleWaypoints" -> overlayConfig.waypoints = !overlayConfig.waypoints;
			case "ToggleStrategic" -> overlayConfig.strategicWaypoints = !overlayConfig.strategicWaypoints;
			case "ToggleEllipsoids" -> showCollisionEllipsoids = !showCollisionEllipsoids;
			case "ToggleInfo" -> hudInfoVisible = !hudInfoVisible;
			case "ToggleMap" -> {
				var mapState = standalone ? stateManager.getState(NativeMapState.class) : null;
				if (mapState != null)
					mapState.toggle();
			}
			}
		}, "ToggleSonar", "ToggleHelp", "ToggleTrails", "ToggleRoute", "ToggleContacts", "ToggleWaypoints",
				"ToggleStrategic", "ToggleEllipsoids", "ToggleInfo", "ToggleMap");

		// Mouse orbit/zoom (Orbit and Free Look modes)
		inputManager.addMapping("OrbitLeft", new MouseAxisTrigger(MouseInput.AXIS_X, true));
		inputManager.addMapping("OrbitRight", new MouseAxisTrigger(MouseInput.AXIS_X, false));
		inputManager.addMapping("OrbitUp", new MouseAxisTrigger(MouseInput.AXIS_Y, false));
		inputManager.addMapping("OrbitDown", new MouseAxisTrigger(MouseInput.AXIS_Y, true));
		inputManager.addMapping("ZoomIn", new MouseAxisTrigger(MouseInput.AXIS_WHEEL, false));
		inputManager.addMapping("ZoomOut", new MouseAxisTrigger(MouseInput.AXIS_WHEEL, true));
		inputManager.addMapping("DragStart", new MouseButtonTrigger(MouseInput.BUTTON_LEFT));

		inputManager.addListener((ActionListener) (name, isPressed, tpf) -> {
			// A press on the lower-left replay indicator copies its path and flashes, and does
			// not start a camera drag.
			if (isPressed && replayLabelHit()) {
				onReplayLabelClicked();
				dragging = false;
				return;
			}
			dragging = isPressed;
		}, "DragStart");

		inputManager.addListener((AnalogListener) (name, value, tpf) -> {
			// When 2D map is visible, redirect mouse events to map
			var mapState = standalone ? stateManager.getState(NativeMapState.class) : null;
			var cursor = inputManager.getCursorPosition();
			if (mapState != null && mapState.wantsMouseInput(cursor.x, cursor.y)) {
				switch (name) {
				case "ZoomIn" -> mapState.zoomAt(1.20, cursor.x, cursor.y);
				case "ZoomOut" -> mapState.zoomAt(1.0 / 1.20, cursor.x, cursor.y);
				case "OrbitLeft" -> {
					if (dragging)
						mapState.pan(value * cam.getWidth(), 0);
				}
				case "OrbitRight" -> {
					if (dragging)
						mapState.pan(-value * cam.getWidth(), 0);
				}
				case "OrbitUp" -> {
					if (dragging)
						mapState.pan(0, value * cam.getHeight());
				}
				case "OrbitDown" -> {
					if (dragging)
						mapState.pan(0, -value * cam.getHeight());
				}
				}
				return;
			}

			if (cameraMode != CameraMode.ORBIT && cameraMode != CameraMode.FREE_LOOK
					&& cameraMode != CameraMode.ISLAND_ORBIT)
				return;
			boolean fl = cameraMode == CameraMode.FREE_LOOK;
			if (dragging) {
				float spd = 2.5f;
				switch (name) {
				case "OrbitLeft" -> {
					if (fl)
						freeLookAzimuth -= value * spd;
					else
						orbitAzimuth -= value * spd;
				}
				case "OrbitRight" -> {
					if (fl)
						freeLookAzimuth += value * spd;
					else
						orbitAzimuth += value * spd;
				}
				case "OrbitUp" -> {
					float v = clampOrbitElevation((fl ? freeLookElevation : orbitElevation) + value * spd,
							cameraMode == CameraMode.ISLAND_ORBIT);
					if (fl)
						freeLookElevation = v;
					else
						orbitElevation = v;
				}
				case "OrbitDown" -> {
					float v = clampOrbitElevation((fl ? freeLookElevation : orbitElevation) - value * spd,
							cameraMode == CameraMode.ISLAND_ORBIT);
					if (fl)
						freeLookElevation = v;
					else
						orbitElevation = v;
				}
				}
			}
			switch (name) {
			case "ZoomIn" -> {
				if (fl)
					freeLookDistance = Math.max(MIN_ORBIT_DISTANCE, freeLookDistance * 0.9f);
				else
					orbitDistance = Math.max(MIN_ORBIT_DISTANCE, orbitDistance * 0.9f);
			}
			case "ZoomOut" -> {
				if (fl)
					freeLookDistance *= 1.1f;
				else
					orbitDistance *= 1.1f;
			}
			}
		}, "OrbitLeft", "OrbitRight", "OrbitUp", "OrbitDown", "ZoomIn", "ZoomOut");
	}

	private void updateCamera(float tpf) {
		Vector3f desiredPos = new Vector3f();
		Vector3f desiredLookAt = new Vector3f();
		computeCameraForMode(desiredPos, desiredLookAt, tpf);

		// Choose the up vector based on camera orientation. When looking nearly
		// straight down (overhead shots), UNIT_Y is degenerate and causes the camera
		// to flicker. Use -Z (north in JME) as up instead, which gives stable north-up framing.
		Vector3f camPos, lookAt;
		if (modeTransTimer > 0) {
			modeTransTimer -= tpf;
			float t = 1f - Math.max(0f, modeTransTimer / MODE_TRANS_DURATION);
			t = t * t * (3f - 2f * t); // smoothstep
			camPos = new Vector3f(modeTransFromPos).interpolateLocal(desiredPos, t);
			lookAt = new Vector3f(modeTransFromLookAt).interpolateLocal(desiredLookAt, t);
		} else {
			camPos = desiredPos;
			lookAt = desiredLookAt;
		}
		if (capture != null)
			capture.overrideCamera(camPos, lookAt);
		explosions.applyShake(camPos, lookAt);
		cam.setLocation(camPos);
		Vector3f up;
		boolean sphericalMode = (cameraMode == CameraMode.ORBIT || cameraMode == CameraMode.FREE_LOOK
				|| cameraMode == CameraMode.ISLAND_ORBIT) && !screenshotTacticalMode && modeTransTimer <= 0
				&& capture == null;
		if (sphericalMode) {
			float azim = cameraMode == CameraMode.FREE_LOOK ? freeLookAzimuth : orbitAzimuth;
			up = sphericalOrbitUp(azim, camPos, lookAt);
		} else {
			// Director overhead tactical shots looking downward use north (-Z) as up to avoid vertical gimbal flicker,
			// while steep upward underwater shots keep world-up so tilting into Snell's window never snaps roll.
			Vector3f toLook = lookAt.subtract(camPos);
			float vertical = toLook.normalize().dot(Vector3f.UNIT_Y);
			float downThreshold = (cameraMode == CameraMode.DIRECTOR || screenshotTacticalMode) ? -0.7f : -0.995f;
			up = (vertical < downThreshold || vertical > 0.995f) ? new Vector3f(0, 0, -1) : Vector3f.UNIT_Y;
		}
		cam.lookAt(lookAt, up);
	}

	private void computeCameraForMode(Vector3f outPos, Vector3f outLookAt, float tpf) {
		switch (cameraMode) {
		case ORBIT -> computeOrbitCamera(outPos, outLookAt);
		case CHASE -> computeChaseCamera(outPos, outLookAt, tpf);
		case TARGET -> computeTargetCamera(outPos, outLookAt, tpf);
		case PERISCOPE -> computePeriscopeCamera(outPos, outLookAt);
		case FREE_LOOK -> computeFreeLookCamera(outPos, outLookAt, tpf);
		case FLY_BY -> computeFlyByCamera(outPos, outLookAt, tpf);
		case ISLAND_ORBIT -> computeOrbitCamera(outPos, outLookAt); // same orbit math
		case DIRECTOR -> {
			if (cinematicDirector == null) {
				cinematicDirector = new CinematicDirector(() -> latestSnapshots, () -> latestTorpedoSnapshots, subNodes,
						torpedoNodes, standaloneWorld != null ? standaloneWorld.terrain() : null, cam);
			}
			if (sun != null)
				cinematicDirector.setSunDirection(sun.getDirection());
			int newId = cinematicDirector.update(tpf, outPos, outLookAt);
			if (newId >= 0 && newId != selectedSubId) {
				selectedSubId = newId;
				chaseInitialized = false;
			}
			// Water/fog opacity is handled by the atmosphere update method
			// via cinematicDirector.waterOpacity()
		}
		}
	}

	static float clampOrbitElevation(float elevation, boolean islandOrbit) {
		float minElevation = islandOrbit ? MIN_ISLAND_ORBIT_ELEVATION : -MAX_ORBIT_ELEVATION;
		return Math.clamp(elevation, minElevation, MAX_ORBIT_ELEVATION);
	}

	/**
	 * Continuous unit meridian up-vector tangent to the orbit sphere at
	 * {@code (azimuth, elevation)}. Keeps the camera horizon level with zero gimbal flip or roll
	 * snap across the full {@code (-90 deg, +90 deg)} elevation range, including steep upward views
	 * from beneath a hull into Snell's window and the sun.
	 */
	static Vector3f sphericalOrbitUp(float azimuth, float elevation) {
		float sinE = FastMath.sin(elevation);
		float cosE = FastMath.cos(elevation);
		return new Vector3f(-sinE * FastMath.sin(azimuth), cosE, -sinE * FastMath.cos(azimuth)).normalizeLocal();
	}

	static Vector3f sphericalOrbitUp(float azimuth, Vector3f camPos, Vector3f lookAt) {
		float sinA = FastMath.sin(azimuth);
		float cosA = FastMath.cos(azimuth);
		float radialHoriz = (camPos.x - lookAt.x) * sinA + (camPos.z - lookAt.z) * cosA;
		float effectiveElev = FastMath.atan2(camPos.y - lookAt.y, radialHoriz);
		return sphericalOrbitUp(azimuth, effectiveElev);
	}

	/**
	 * Places the orbit camera on the ray {@code (azimuth, elevation)} from {@code center}. When
	 * {@code clampToTerrain} is enabled and the full {@code desiredDistance} would dip beneath the
	 * seabed, pulls the camera inward along the same sightline so the user preserves their exact
	 * upward look angle toward the submarine and sun without clipping underground.
	 */
	static void computeSphericalOrbitPosition(
		Vector3f center, float azimuth, float elevation, float desiredDistance, TerrainMap terrain,
		boolean clampToTerrain, Vector3f outPos) {
		float cosE = FastMath.cos(elevation);
		float dx = cosE * FastMath.sin(azimuth);
		float dy = FastMath.sin(elevation);
		float dz = cosE * FastMath.cos(azimuth);

		float dist = Math.max(MIN_ORBIT_DISTANCE, desiredDistance);
		outPos.set(center.x + dist * dx, center.y + dist * dy, center.z + dist * dz);

		if (!clampToTerrain || terrain == null)
			return;

		float minAllowedY = (float) terrain.elevationAt(outPos.x, -outPos.z) + SEABED_CAMERA_CLEARANCE;
		if (outPos.y >= minAllowedY)
			return;

		float centerMinY = (float) terrain.elevationAt(center.x, -center.z) + SEABED_CAMERA_CLEARANCE;
		if (center.y > centerMinY && dist > MIN_ORBIT_DISTANCE) {
			float lo = MIN_ORBIT_DISTANCE;
			float hi = dist;
			for (int i = 0; i < 8; i++) {
				float mid = 0.5f * (lo + hi);
				float mx = center.x + mid * dx;
				float my = center.y + mid * dy;
				float mz = center.z + mid * dz;
				float floorY = (float) terrain.elevationAt(mx, -mz) + SEABED_CAMERA_CLEARANCE;
				if (my >= floorY) {
					lo = mid;
				} else {
					hi = mid;
				}
			}
			outPos.set(center.x + lo * dx, center.y + lo * dy, center.z + lo * dz);
			minAllowedY = (float) terrain.elevationAt(outPos.x, -outPos.z) + SEABED_CAMERA_CLEARANCE;
		}
		if (outPos.y < minAllowedY) {
			outPos.y = minAllowedY;
		}
	}

	private void computeOrbitCamera(Vector3f outPos, Vector3f outLookAt) {
		boolean clampTerrain = cameraMode == CameraMode.ORBIT && !debugMode && !screenshotTacticalMode;
		computeSphericalOrbitPosition(orbitCenter, orbitAzimuth, orbitElevation, orbitDistance, displayedTerrain,
				clampTerrain, outPos);
		outLookAt.set(orbitCenter);
	}

	private void computeChaseCamera(Vector3f outPos, Vector3f outLookAt, float tpf) {
		Node sel = subNodes.get(selectedSubId);
		SubmarineSnapshot snap = findSnapshot(selectedSubId);
		if (sel == null || snap == null) {
			computeOrbitCamera(outPos, outLookAt);
			return;
		}
		Vector3f subPos = sel.getLocalTranslation();

		// Chase camera: behind and above the sub along its heading.
		// Slow lerp creates cinematic trailing when the sub turns.
		float heading = (float) snap.pose().heading();
		float fwdX = (float) Math.sin(heading);
		float fwdZ = (float) -Math.cos(heading);
		float asternDist = 250f;
		float aboveHeight = 50f;

		Vector3f target = new Vector3f(subPos.x - fwdX * asternDist, subPos.y + aboveHeight,
				subPos.z - fwdZ * asternDist);

		if (!chaseInitialized) {
			chasePos.set(target);
			chaseInitialized = true;
		}

		// Slow lerp: camera trails behind, swinging wide on turns
		chasePos.interpolateLocal(target, Math.min(1f, tpf * 1.5f));

		outPos.set(chasePos);
		outLookAt.set(subPos);
	}

	private void computeTargetCamera(Vector3f outPos, Vector3f outLookAt, float tpf) {
		computeChaseCamera(outPos, outLookAt, tpf);
		SubmarineSnapshot snap = findSnapshot(selectedSubId);
		if (snap == null)
			return;

		// Look toward best contact instead of the sub
		var best = snap.contactEstimates().stream().filter(c -> c.confidence() > 0.1)
				.max(java.util.Comparator.comparingDouble(se.hirt.searobots.api.ContactEstimate::confidence))
				.orElse(null);
		if (best != null) {
			outLookAt.set((float) best.x(), (float) snap.pose().position().z(), (float) -best.y());
		}
	}

	private void computePeriscopeCamera(Vector3f outPos, Vector3f outLookAt) {
		Node sel = subNodes.get(selectedSubId);
		SubmarineSnapshot snap = findSnapshot(selectedSubId);
		if (sel == null || snap == null) {
			computeOrbitCamera(outPos, outLookAt);
			return;
		}

		Vector3f subPos = sel.getLocalTranslation();
		float heading = (float) snap.pose().heading();
		float fwdX = (float) Math.sin(heading);
		float fwdZ = (float) -Math.cos(heading);
		float towerHeight = 12f;

		outPos.set(subPos.x, subPos.y + towerHeight, subPos.z);
		float lookDist = 200f;
		float downPitch = FastMath.tan(FastMath.DEG_TO_RAD * 5f);
		outLookAt.set(subPos.x + fwdX * lookDist, subPos.y + towerHeight - lookDist * downPitch,
				subPos.z + fwdZ * lookDist);
	}

	private void computeFreeLookCamera(Vector3f outPos, Vector3f outLookAt, float tpf) {
		Node sel = subNodes.get(selectedSubId);
		if (sel != null) {
			freeLookCenter.interpolateLocal(sel.getLocalTranslation(), Math.min(1f, tpf * 0.5f));
		}
		computeSphericalOrbitPosition(freeLookCenter, freeLookAzimuth, freeLookElevation, freeLookDistance,
				displayedTerrain, !debugMode, outPos);
		outLookAt.set(freeLookCenter);
	}

	private void pickFlyByStation() {
		Node sel = subNodes.get(selectedSubId);
		SubmarineSnapshot snap = findSnapshot(selectedSubId);
		if (sel == null || snap == null)
			return;
		Vector3f subPos = sel.getLocalTranslation();
		float heading = (float) snap.pose().heading();
		float fwdX = (float) Math.sin(heading);
		float fwdZ = (float) -Math.cos(heading);
		float perpX = fwdZ, perpZ = -fwdX;
		flyByStation.set(subPos.x + fwdX * 300f + perpX * 150f, subPos.y + 30f, subPos.z + fwdZ * 300f + perpZ * 150f);
	}

	private void computeFlyByCamera(Vector3f outPos, Vector3f outLookAt, float tpf) {
		Node sel = subNodes.get(selectedSubId);
		if (sel == null) {
			computeOrbitCamera(outPos, outLookAt);
			return;
		}
		Vector3f subPos = sel.getLocalTranslation();
		if (subPos.distance(flyByStation) > FLY_BY_REPOSITION_DIST) {
			pickFlyByStation();
		}
		outPos.set(flyByStation);
		outLookAt.set(subPos);
	}

	private void dumpSpatial(Spatial s, String indent) {
		System.out.println(indent + s.getName() + " (" + s.getClass().getSimpleName() + ")");
		if (s instanceof Node n) {
			for (var c : n.getChildren())
				dumpSpatial(c, indent + "  ");
		}
	}

	private String camLabel() {
		if (cameraMode == CameraMode.DIRECTOR && cinematicDirector != null) {
			return "Director: " + cinematicDirector.currentShotLabel();
		}
		return cameraMode.label();
	}

	// ---- helpers ----

	private Spatial loadModel(String path, float x, float y, float z) {
		try {
			Spatial model = assetManager.loadModel(path);
			generateSmoothNormals(model);
			disableBackFaceCulling(model);
			model.setLocalTranslation(x, y, z);
			modelNode.attachChild(model);
			return model;
		} catch (Exception e) {
			System.err.println("Failed to load " + path + ": " + e.getMessage());
			Box box = new Box(5, 2, 10);
			Geometry ph = new Geometry(path, box);
			Material mat = new Material(assetManager, "Common/MatDefs/Misc/Unshaded.j3md");
			mat.setColor("Color", ColorRGBA.Red);
			ph.setMaterial(mat);
			ph.setLocalTranslation(x, y, z);
			modelNode.attachChild(ph);
			return ph;
		}
	}

	private Spatial setupPivot(Node parent, Spatial part, Vector3f offset) {
		part.getParent().detachChild(part);
		Node pivot = new Node(part.getName() + "Pivot");
		Vector3f center = ((com.jme3.bounding.BoundingBox) part.getWorldBound()).getCenter().add(offset);
		pivot.setLocalTranslation(center);
		part.setLocalTranslation(part.getLocalTranslation().subtract(center));
		pivot.attachChild(part);
		parent.attachChild(pivot);
		return pivot;
	}

	/**
	 * Reparent a named child under a pivot node at a fixed hinge position. The pivot keeps the
	 * original child name so findChild() still finds it.
	 */
	/**
	 * Opens the torpedo tube door a newly launched torpedo is in, and slides every door towards
	 * open or closed. The engine starts each torpedo in one of its submarine's tubes
	 * (TorpedoTubes); which one follows from the torpedo's offset in the submarine's frame when it
	 * first appears.
	 */
	private void updateTubeDoors(List<SubmarineSnapshot> snapshots, List<TorpedoSnapshot> torpSnapshots, float tpf) {
		tubeDoorClock += tpf;
		for (var ts : torpSnapshots) {
			if (!ts.alive() || !seenTorpedoes.add(ts.id()))
				continue;
			for (var sub : snapshots) {
				if (sub.id() != ts.ownerId())
					continue;
				var d = ts.pose().position().subtract(sub.pose().position());
				double h = sub.pose().heading(), p = sub.pose().pitch();
				double right = d.x() * Math.cos(h) - d.y() * Math.sin(h);
				double up = -d.x() * Math.sin(h) * Math.sin(p) - d.y() * Math.cos(h) * Math.sin(p)
						+ d.z() * Math.cos(p);
				int nearest = 0;
				for (int i = 1; i < TUBE_OFFSETS.length; i++)
					if (Math.hypot(right - TUBE_OFFSETS[i][0], up - TUBE_OFFSETS[i][1]) < Math
							.hypot(right - TUBE_OFFSETS[nearest][0], up - TUBE_OFFSETS[nearest][1]))
						nearest = i;
				tubeDoorOpenUntil.computeIfAbsent(sub.id(), k -> new float[TUBE_DOORS.length])[nearest] = tubeDoorClock
						+ TUBE_DOOR_HOLD_SECONDS;
			}
		}
		for (var e : subNodes.entrySet()) {
			float[] until = tubeDoorOpenUntil.get(e.getKey());
			float[] angle = tubeDoorAngle.computeIfAbsent(e.getKey(), k -> new float[TUBE_DOORS.length]);
			for (int i = 0; i < TUBE_DOORS.length; i++) {
				float target = until != null && tubeDoorClock < until[i] ? TUBE_DOOR_OPEN_ANGLES[i] : 0f;
				float step = Math.abs(TUBE_DOOR_OPEN_ANGLES[i]) / TUBE_DOOR_SLIDE_SECONDS * tpf;
				angle[i] += Math.max(-step, Math.min(step, target - angle[i]));
				Spatial door = findChild(e.getValue(), TUBE_DOORS[i]);
				if (door != null)
					door.setLocalRotation(new Quaternion().fromAngleAxis(angle[i], Vector3f.UNIT_Y));
			}
		}
	}

	/**
	 * How far a tail flap swings about its hinge axis (root to tip) for the given rudder and stern
	 * plane commands. Turning about that axis moves the flap's trailing edge round the hull, so
	 * each command contributes in proportion to how much of that motion is sideways (rudder: the
	 * trailing edge goes to starboard for positive rudder) or vertical (stern planes: up for
	 * positive, nose-up, planes). Scaled so that full rudder alone swings every flap by
	 * {@link #RUDDER_THROW}, and full stern planes alone by {@link #PLANES_THROW}.
	 */
	private static float flapAngle(Vector3f axis, float rudder, float planes) {
		float across = FastMath.sqrt(axis.x * axis.x + axis.z * axis.z);
		float up = axis.z / across, side = axis.x / across, norm = Math.max(Math.abs(up), Math.abs(side));
		float angle = (RUDDER_THROW * rudder * up + PLANES_THROW * planes * side) / norm;
		return FastMath.clamp(angle, -FLAP_LIMIT, FLAP_LIMIT);
	}

	/**
	 * Turns {@code s} a fraction {@code t} of the way towards {@code target}. jME's in-place slerp
	 * falls back to an unnormalised linear blend for nearby rotations, and the shortened quaternion
	 * scales the offsets of everything below the spatial (rudders and planes pop out of their
	 * sockets), so the result is normalised. The target is left untouched.
	 */
	private static void turnToward(Spatial s, Quaternion target, float t) {
		Quaternion q = s.getLocalRotation().clone();
		q.slerp(target.clone(), t);
		s.setLocalRotation(q.normalizeLocal());
	}

	private void setupPivotAt(Node root, String childName, Vector3f hingePos) {
		Spatial part = findChild(root, childName);
		if (part == null) {
			System.err.println("setupPivotAt: child not found: " + childName);
			return;
		}
		Node oldParent = part.getParent();
		oldParent.detachChild(part);
		Node pivot = new Node(childName); // same name so findChild picks up the pivot
		part.setName(childName + "_mesh");
		pivot.setLocalTranslation(hingePos);
		part.setLocalTranslation(part.getLocalTranslation().subtract(hingePos));
		pivot.attachChild(part);
		oldParent.attachChild(pivot);
	}

	private Spatial findChild(Node node, String name) {
		for (Spatial child : node.getChildren()) {
			if (name.equals(child.getName()))
				return child;
			if (child instanceof Node n) {
				Spatial found = findChild(n, name);
				if (found != null)
					return found;
			}
		}
		return null;
	}

	private void generateSmoothNormals(Spatial spatial) {
		if (spatial instanceof Geometry geom) {
			Mesh mesh = geom.getMesh();
			if (mesh.getBuffer(VertexBuffer.Type.Normal) == null) {
				var posBuf = mesh.getFloatBuffer(VertexBuffer.Type.Position);
				int vertCount = posBuf.limit() / 3;
				float[] normals = new float[vertCount * 3];
				var idxBuf = mesh.getIndexBuffer();
				int triCount = idxBuf.size() / 3;
				Vector3f v0 = new Vector3f(), v1 = new Vector3f(), v2 = new Vector3f();
				Vector3f e1 = new Vector3f(), e2 = new Vector3f(), fn = new Vector3f();
				for (int t = 0; t < triCount; t++) {
					int i0 = idxBuf.get(t * 3), i1 = idxBuf.get(t * 3 + 1), i2 = idxBuf.get(t * 3 + 2);
					v0.set(posBuf.get(i0 * 3), posBuf.get(i0 * 3 + 1), posBuf.get(i0 * 3 + 2));
					v1.set(posBuf.get(i1 * 3), posBuf.get(i1 * 3 + 1), posBuf.get(i1 * 3 + 2));
					v2.set(posBuf.get(i2 * 3), posBuf.get(i2 * 3 + 1), posBuf.get(i2 * 3 + 2));
					v1.subtract(v0, e1);
					v2.subtract(v0, e2);
					e1.cross(e2, fn);
					for (int idx : new int[] {i0, i1, i2}) {
						normals[idx * 3] += fn.x;
						normals[idx * 3 + 1] += fn.y;
						normals[idx * 3 + 2] += fn.z;
					}
				}
				for (int i = 0; i < vertCount; i++) {
					float nx = normals[i * 3], ny = normals[i * 3 + 1], nz = normals[i * 3 + 2];
					float len = (float) Math.sqrt(nx * nx + ny * ny + nz * nz);
					if (len > 0) {
						normals[i * 3] /= len;
						normals[i * 3 + 1] /= len;
						normals[i * 3 + 2] /= len;
					}
				}
				mesh.setBuffer(VertexBuffer.Type.Normal, 3, BufferUtils.createFloatBuffer(normals));
				mesh.updateBound();
			}
		} else if (spatial instanceof Node node) {
			for (Spatial child : node.getChildren())
				generateSmoothNormals(child);
		}
	}

	/**
	 * Lights the submarine's team lights in its colour (or puts them out): an unshaded material, so
	 * they show whatever the light, with a glow for the bloom filter.
	 */
	private void setTeamLights(Node sub, java.awt.Color color, boolean on) {
		Spatial lights = findChild(sub, "TeamLights");
		if (lights == null)
			return;
		ColorRGBA c = new ColorRGBA(color.getRed() / 255f, color.getGreen() / 255f, color.getBlue() / 255f, 1f);
		Material m = new Material(assetManager, "Common/MatDefs/Misc/Unshaded.j3md");
		m.setColor("Color", on ? c.mult(TEAM_LIGHT_LEVEL) : c.mult(0.08f));
		m.setColor("GlowColor", on ? c.mult(TEAM_LIGHT_GLOW) : ColorRGBA.Black);
		lights.setMaterial(m);
	}

	private void disableBackFaceCulling(Spatial spatial) {
		if (spatial instanceof Geometry geom) {
			Material mat = geom.getMaterial();
			if (mat != null) {
				mat.getAdditionalRenderState().setFaceCullMode(RenderState.FaceCullMode.Off);
			}
		} else if (spatial instanceof Node node) {
			for (Spatial child : node.getChildren())
				disableBackFaceCulling(child);
		}
	}

	private Texture2D createSunGlowTexture() {
		int size = 128;
		ByteBuffer buf = BufferUtils.createByteBuffer(size * size * 4);
		float center = size / 2f;
		for (int y = 0; y < size; y++) {
			for (int x = 0; x < size; x++) {
				float dx = (x - center) / center;
				float dy = (y - center) / center;
				float dist = (float) Math.sqrt(dx * dx + dy * dy);
				// Bright core with soft falloff
				float intensity = Math.max(0f, 1f - dist);
				intensity = intensity * intensity * intensity; // cubic falloff for soft glow
				int r = (int) (255 * intensity);
				int g = (int) (245 * intensity);
				int b = (int) (200 * intensity);
				int a = (int) (255 * intensity);
				buf.put((byte) r).put((byte) g).put((byte) b).put((byte) a);
			}
		}
		buf.flip();
		return new Texture2D(new Image(Image.Format.RGBA8, size, size, buf, ColorSpace.sRGB));
	}

}
