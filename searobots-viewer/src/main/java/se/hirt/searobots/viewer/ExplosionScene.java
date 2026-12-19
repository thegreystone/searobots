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

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import com.jme3.app.SimpleApplication;
import com.jme3.app.state.ScreenshotAppState;
import com.jme3.effect.ParticleEmitter;
import com.jme3.effect.ParticleMesh;
import com.jme3.font.BitmapText;
import com.jme3.input.KeyInput;
import com.jme3.input.controls.ActionListener;
import com.jme3.input.controls.KeyTrigger;
import com.jme3.light.AmbientLight;
import com.jme3.light.DirectionalLight;
import com.jme3.material.Material;
import com.jme3.material.RenderState;
import com.jme3.material.TechniqueDef;
import com.jme3.math.ColorRGBA;
import com.jme3.math.FastMath;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector3f;
import com.jme3.post.FilterPostProcessor;
import com.jme3.post.filters.FXAAFilter;
import com.jme3.post.filters.FogFilter;
import com.jme3.post.filters.ToneMapFilter;
import com.jme3.post.filters.TranslucentBucketFilter;
import com.jme3.renderer.Caps;
import com.jme3.renderer.queue.RenderQueue;
import com.jme3.scene.Geometry;
import com.jme3.scene.Mesh;
import com.jme3.scene.Node;
import com.jme3.scene.Spatial;
import com.jme3.scene.VertexBuffer;
import com.jme3.system.AppSettings;
import com.jme3.system.JmeContext;

import se.hirt.searobots.api.Pose;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.Vec3;
import se.hirt.searobots.api.Velocity;
import se.hirt.searobots.engine.SubmarineSnapshot;
import se.hirt.searobots.viewer.shoreline.CoastalSky;
import se.hirt.searobots.viewer.showreel.FrameRecorder;

/**
 * Standalone interactive and deterministic batch testbed for tuning underwater and surface-breaking
 * torpedo explosions ("explosion after explosion") through the full HDR water, god-rays, selective
 * bloom, and filmic tone-mapping pipeline.
 * <p>
 * Interactive launch: {@code scripts\explosions.cmd}<br>
 * Batch keyframe capture: {@code ExplosionScene --capture DIR}<br>
 * Batch 60fps video reel: {@code ExplosionScene --video FILE.mp4 [--ffmpeg PATH]}
 */
public final class ExplosionScene extends SimpleApplication {

	private record Stage(String id, String label, float subDepth, float subYaw, Vector3f hitOffset, Vector3f torpDir,
			float startDist, float endDist, float startElevDeg, float endElevDeg, float startAzDeg,
			float orbitDegPerSec, Vector3f lookBias, boolean aboveWater, boolean salvo) {
	}

	private record CaptureTarget(int stageIndex, String suffix, float targetAge) {
	}

	private static final Vector3f SUN_DIR = new Vector3f(-0.46f, -0.78f, 0.42f).normalizeLocal();
	private static final ColorRGBA SUN_COLOR = new ColorRGBA(1.24f, 1.18f, 1.06f, 1f);
	private static final ColorRGBA ATTACKER_COLOR = new ColorRGBA(0.95f, 0.32f, 0.18f, 1f);
	private static final float TORPEDO_LEAD_TIME = 0.34f;
	private static final float TORPEDO_SPEED = 52f;
	private static final float[] SPEED_PRESETS = {0.10f, 0.20f, 0.35f, 0.50f, 0.75f, 1.00f, 1.50f};

	private static final Stage[] STAGES = {
			new Stage("deep-hero", "1 Deep Broadside Hero (-75m)", 75f, 0.32f, new Vector3f(2.6f, 0.5f, -11f),
					new Vector3f(-0.82f, 0.04f, 0.57f).normalizeLocal(), 66f, 96f, 10f, 17f, 64f, 14f,
					new Vector3f(0f, 0.5f, -3.5f), false, false),
			new Stage("close-macro", "2 Close Breach Macro (-72m)", 72f, 0.22f, new Vector3f(2.8f, 0.8f, -9f),
					new Vector3f(-0.75f, 0.06f, 0.66f).normalizeLocal(), 46f, 64f, 6f, 11f, 72f, 10f,
					new Vector3f(0.8f, 0.6f, -5.5f), false, false),
			new Stage("sunlit-keel", "3 Sunlit Under-Keel (-28m)", 28f, 0.40f, new Vector3f(2.4f, -0.8f, -8f),
					new Vector3f(-0.86f, 0.12f, 0.50f).normalizeLocal(), 58f, 82f, -16f, -9f, 58f, 12f,
					new Vector3f(0f, 4.5f, -3f), false, false),
			new Stage("surface-breach", "4 Shallow Surface Breach (-16m)", 16f, 0.30f, new Vector3f(0f, 1.2f, -6f),
					new Vector3f(-0.80f, 0.05f, 0.60f).normalizeLocal(), 134f, 168f, 11f, 14f, 32f, 9f,
					new Vector3f(0f, 10f, -4f), true, false),
			new Stage("abyssal", "5 Abyssal Canyon (-210m)", 210f, 0.28f, new Vector3f(2.6f, 0.4f, -10f),
					new Vector3f(-0.78f, 0.05f, 0.62f).normalizeLocal(), 62f, 88f, 7f, 13f, 66f, 12f,
					new Vector3f(0f, 0.5f, -4f), false, false),
			new Stage("salvo-barrage", "6 Salvo Ripple Barrage (-68m)", 68f, 0.18f, new Vector3f(2.8f, 0.6f, -18f),
					new Vector3f(-0.84f, 0.04f, 0.54f).normalizeLocal(), 76f, 108f, 11f, 18f, 76f, 13f,
					new Vector3f(0f, 0.5f, 0f), false, true)};

	private static final CaptureTarget[] CAPTURE_MATRIX = {new CaptureTarget(0, "01-flash-003", 0.03f),
			new CaptureTarget(0, "02-roll-sub1-009", 0.09f), new CaptureTarget(0, "03-roll-015", 0.15f),
			new CaptureTarget(0, "04-roll-sub2-021", 0.21f), new CaptureTarget(0, "05-roll-028", 0.28f),
			new CaptureTarget(0, "06-sub3-expansion-036", 0.36f), new CaptureTarget(0, "07-cooling-soot-048", 0.48f),
			new CaptureTarget(0, "08-collapse-078", 0.78f), new CaptureTarget(0, "09-rebound-112", 1.12f),
			new CaptureTarget(0, "10-dissipation-155", 1.55f), new CaptureTarget(1, "11-macro-008", 0.08f),
			new CaptureTarget(1, "12-macro-sub2-021", 0.21f), new CaptureTarget(1, "13-macro-roll-031", 0.31f),
			new CaptureTarget(2, "14-sunlit-012", 0.12f), new CaptureTarget(2, "15-sunlit-032", 0.32f),
			new CaptureTarget(3, "16-surface-boil-006", 0.06f), new CaptureTarget(3, "17-surface-dome-024", 0.24f),
			new CaptureTarget(3, "18-surface-column-058", 0.58f), new CaptureTarget(3, "19-surface-plume-105", 1.05f),
			new CaptureTarget(4, "20-abyssal-016", 0.16f)};

	private final Path captureDir;
	private final Path videoOut; // the video, or without ffmpeg the directory for its frames
	private final String ffmpegPath; // null: no ffmpeg, write PNG frames
	private final long baseSeed;
	private final int initialStage;

	private DirectionalLight sun;
	private AmbientLight ambient;
	private Spatial sky;
	private TerrainMap terrain;
	private FogFilter fog;
	private AtmosphereWaterFilter water;
	private UnderwaterGodRaysFilter godRays;
	private UnderwaterParticles particles;
	private ExplosionEffects explosions;
	private Node subNode;
	private Node torpedoNode;
	private Spatial torpedoProp;
	private Spatial torpedoPropAft;
	private ParticleEmitter torpedoWake;
	private Material wakeMaterial;
	private BitmapText hudText;
	private ScreenshotAppState screenshots;
	private FrameRecorder recorder;

	private int stageIndex;
	private boolean autoFire = true;
	private boolean autoCycleStages = false;
	private boolean bulletTimeRamp = true;
	private boolean orbitCamera = true;
	private boolean submarineHit = true;
	private boolean paused = false;
	private int speedIndex = 5; // 1.00x
	private float waveTime = 4.0f;

	// Current cycle state
	private float leadTimer; // > 0 while incoming torpedo is approaching hull before impact
	private ExplosionEffects.Handle primaryBlast;
	private float cycleElapsed; // real seconds since detonation
	private float blastSimAge; // simulated blast seconds since detonation
	private int salvoFired;
	private long strikeCounter;

	// Batch capture / video state
	private int warmupFrames = 14;
	private int captureCursor = 0;
	private int captureSettleFrames = 0;
	private boolean capturePrepared = false;
	private int videoStageCursor = 0;
	private int videoFramesInStage = 0;
	private int videoTotalFrames = 0;
	private static final int VIDEO_FPS = 60;
	private static final int VIDEO_CRF = 18;
	private static final int VIDEO_FRAMES_PER_STAGE = 210; // 3.5 s at 60 fps per stage

	private ExplosionScene(Path captureDir, Path videoOut, String ffmpegPath, long baseSeed, int initialStage) {
		this.captureDir = captureDir;
		this.videoOut = videoOut;
		this.ffmpegPath = ffmpegPath;
		this.baseSeed = baseSeed;
		this.initialStage = Math.clamp(initialStage, 0, STAGES.length - 1);
	}

	public static void main(String[] args) throws Exception {
		System.setProperty("java.awt.headless", "true");
		Path capture = null;
		Path video = null;
		String ffmpeg = null;
		long seed = 0x5EA_F1AE5L;
		int stage = 0;
		int width = 1920;
		int height = 960;

		for (int i = 0; i < args.length; i++) {
			switch (args[i]) {
			case "--capture" -> capture = Path.of(args[++i]).toAbsolutePath();
			case "--video" -> video = Path.of(args[++i]).toAbsolutePath();
			case "--ffmpeg" -> ffmpeg = args[++i];
			case "--seed" -> seed = Long.parseUnsignedLong(args[++i], 16);
			case "--stage" -> stage = Integer.parseInt(args[++i]) - 1;
			case "--size" -> {
				String[] wh = args[++i].toLowerCase(Locale.ROOT).split("x");
				width = Integer.parseInt(wh[0]);
				height = Integer.parseInt(wh[1]);
			}
			case "--help", "-h" -> {
				printHelp();
				return;
			}
			default -> throw new IllegalArgumentException("Unknown argument: " + args[i]);
			}
		}

		boolean batch = capture != null || video != null;
		if (capture != null)
			Files.createDirectories(capture);
		if (video != null) {
			if (video.getParent() != null)
				Files.createDirectories(video.getParent());
			ffmpeg = FrameRecorder.findFfmpeg(ffmpeg);
			if (ffmpeg == null) {
				// As the showreel does: without ffmpeg the recorder writes PNG frames into its output, which
				// must then be a directory of its own and not the name the video was to have
				Path frames = video
						.resolveSibling(video.getFileName().toString().replaceFirst("\\.[^.]+$", "") + "-frames");
				System.out.println(
						"No ffmpeg found (install it, set FFMPEG or pass --ffmpeg); writing PNG frames to " + frames);
				System.out.printf(Locale.ROOT,
						"  encode later with: ffmpeg -framerate %d -i %s -c:v libx264 -crf %d -pix_fmt yuv420p %s%n",
						VIDEO_FPS, frames.resolve("frame-%05d.png"), VIDEO_CRF, video);
				video = frames;
			}
		}

		var app = new ExplosionScene(capture, video, ffmpeg, seed, stage);
		var settings = new AppSettings(true);
		settings.setTitle("SeaRobots · Hollywood Explosion Lab");
		settings.setWidth(width);
		settings.setHeight(height);
		settings.setSamples(4);
		settings.setGammaCorrection(true);
		settings.setAudioRenderer(null);
		settings.setVSync(!batch);
		settings.setFrameRate(batch ? -1 : 60);
		settings.setResizable(!batch);
		if (batch) {
			settings.setCustomRenderer(GodRaysRenderCheck.SleepSafeOffscreenBuffer.class);
		}
		app.setSettings(settings);
		app.setShowSettings(false);
		app.setPauseOnLostFocus(false);
		if (batch) {
			app.start(JmeContext.Type.OffscreenSurface);
		} else {
			app.start();
		}
	}

	private static void printHelp() {
		System.out.println("""
				Usage: ExplosionScene [options]
				  (no options)          Open interactive 60fps Hollywood Explosion Lab window
				  --stage 1..6          Initial stage preset (default 1)
				  --seed HEX            Deterministic RNG seed (default 5eaf1ae5)
				  --size WxH            Resolution (default 1920x960)
				  --capture DIR         Render deterministic 20-frame multi-stage PNG matrix and exit
				  --video FILE.mp4      Render 60fps multi-stage showcase MP4 and exit
				  --ffmpeg PATH         Path to ffmpeg executable for --video (else FFMPEG, else the PATH);
				                        without ffmpeg, --video writes PNG frames to FILE-frames instead
				""");
	}

	@Override
	public void simpleInitApp() {
		boolean batch = captureDir != null || videoOut != null;
		setDisplayFps(false);
		setDisplayStatView(false);
		flyCam.setMoveSpeed(48f);
		flyCam.setDragToRotate(true);
		flyCam.setEnabled(!batch);

		if (renderer.getCaps().contains(Caps.Srgb)) {
			renderer.setMainFrameBufferSrgb(true);
			renderer.setLinearizeSrgbImages(true);
		}
		renderManager.setPreferredLightMode(TechniqueDef.LightMode.SinglePass);
		renderManager.setSinglePassLightBatchSize(4);

		sun = new DirectionalLight(SUN_DIR, SUN_COLOR);
		rootNode.addLight(sun);
		DirectionalLight fill = new DirectionalLight(new Vector3f(0.8f, 0.45f, 0.85f).normalizeLocal(),
				new ColorRGBA(0.20f, 0.30f, 0.42f, 1f));
		rootNode.addLight(fill);
		ambient = new AmbientLight(new ColorRGBA(0.20f, 0.25f, 0.33f, 1f));
		rootNode.addLight(ambient);

		sky = CoastalSky.create(assetManager);
		sky.setShadowMode(RenderQueue.ShadowMode.Off);
		rootNode.attachChild(sky);

		terrain = buildArenaTerrain();
		rootNode.attachChild(buildTerrainGeometry(terrain));

		buildSubmarine();
		buildTorpedo();

		fog = new FogFilter();
		fog.setFogDistance(1600f);
		fog.setFogDensity(1.65f);
		fog.setFogColor(new ColorRGBA(0.020f, 0.055f, 0.135f, 1f));

		water = new AtmosphereWaterFilter(rootNode, SUN_DIR.negate());
		water.setWaterHeight(0f);
		water.setSpeed(batch ? 0f : 0.45f);
		water.setWaveScale(0.006f);
		water.setMaxAmplitude(0.42f);
		water.setWaterColor(new ColorRGBA(0.025f, 0.17f, 0.28f, 1f));
		water.setDeepWaterColor(new ColorRGBA(0.006f, 0.045f, 0.12f, 1f));
		water.setWaterTransparency(0.16f);
		water.setUnderWaterFogDistance(376f);
		water.setColorExtinction(new Vector3f(6f, 18f, 26f));
		water.setSunScale(3f);
		water.setLightDirection(SUN_DIR);
		water.setLightColor(SUN_COLOR.mult(1.3f));
		water.setCausticsIntensity(0.83f);
		water.setFogEnabled(true);
		WaterQualitySettings.configure(water);
		water.setFoamIntensity(0.25f);
		water.setFoamExistence(new Vector3f(0.05f, 1.1f, 0.3f));
		water.setFoamHardness(1.2f);
		water.setUseRipples(true);
		water.setUseSpecular(true);
		water.setUseRefraction(true);

		godRays = new UnderwaterGodRaysFilter();
		godRays.setTerrain(terrain);
		particles = new UnderwaterParticles(assetManager);
		rootNode.attachChild(particles.geometry());

		FilterPostProcessor fpp = SubmarineScene3D.createFilterPostProcessor(assetManager, renderer,
				settings.getSamples());
		fpp.addFilter(fog);
		fpp.addFilter(water);
		fpp.addFilter(godRays);
		fpp.addFilter(new TranslucentBucketFilter());
		var bloom = new SelectiveBloomFilter();
		bloom.setBloomIntensity(2.5f);
		bloom.setBlurScale(1.6f);
		fpp.addFilter(bloom);
		fpp.addFilter(new ToneMapFilter(new Vector3f(4f, 4f, 4f)));
		var fxaa = new FXAAFilter();
		fxaa.setSubPixelShift(0f);
		fpp.addFilter(fxaa);
		viewPort.addProcessor(fpp);

		cam.setFrustumPerspective(45f, (float) settings.getWidth() / settings.getHeight(), 1f, 14000f);

		explosions = new ExplosionEffects(assetManager, rootNode, guiNode, cam);
		explosions.preload(renderManager);
		reseed(baseSeed);

		Path shotDir = captureDir != null ? captureDir : Path.of("target/explosion-lab").toAbsolutePath();
		try {
			Files.createDirectories(shotDir);
		} catch (IOException ignored) {
		}
		screenshots = new ScreenshotAppState(shotDir.toString() + java.io.File.separator);
		screenshots.setIsNumbered(captureDir == null);
		stateManager.attach(screenshots);

		if (videoOut != null) {
			// Every frame is one frame of film, however long the machine takes to render it
			setTimer(new Showreel.FixedTimer(VIDEO_FPS));
			recorder = new FrameRecorder(videoOut, ffmpegPath, VIDEO_FPS, VIDEO_CRF);
			var postViews = renderManager.getPostViews();
			postViews.get(postViews.size() - 1).addProcessor(recorder);
		}

		setupHudAndInput(batch);
		selectStage(initialStage, !batch);
	}

	private void buildSubmarine() {
		subNode = new Node("labSubmarine");
		Spatial hull = assetManager.loadModel("models/submarine-hybrid.obj");
		SubmarineModelSupport.prepare(assetManager, hull);
		if (hull instanceof Node hullNode) {
			SubmarineDecals.paint(assetManager, hullNode, "SR 01", "SEAROBOTS");
			Spatial lights = hullNode.getChild("TeamLights");
			if (lights != null) {
				ColorRGBA green = new ColorRGBA(0.18f, 0.95f, 0.52f, 1f);
				Material lm = new Material(assetManager, "Common/MatDefs/Misc/Unshaded.j3md");
				lm.setColor("Color", green.mult(0.85f));
				lm.setColor("GlowColor", green.mult(2.2f));
				lights.setMaterial(lm);
			}
		}
		hull.depthFirstTraversal(s -> {
			if (s instanceof Geometry g && g.getMaterial() != null)
				g.getMaterial().getAdditionalRenderState().setFaceCullMode(RenderState.FaceCullMode.Off);
		});
		subNode.attachChild(hull);
		SelectiveBloomFilter.markOccluder(subNode);
		rootNode.attachChild(subNode);
	}

	private void buildTorpedo() {
		torpedoNode = new Node("labTorpedo");
		Node torpPivot = new Node("labTorpedoPivot");
		Spatial torpMesh = assetManager.loadModel("models/torpedo.obj");
		torpMesh.setLocalScale(0.19f);
		// Center torpedo.obj (nose at y = -11.6, stern at y = +14.75 -> midpoint +1.57);
		// pitch -90 deg around X maps -Y (nose) to +Z so Quaternion.lookAt(dir, UP) aims nose-first.
		torpMesh.setLocalTranslation(0f, -1.57f * 0.19f, 0f);
		torpMesh.depthFirstTraversal(s -> {
			if (s instanceof Geometry g && g.getMaterial() != null)
				g.getMaterial().getAdditionalRenderState().setFaceCullMode(RenderState.FaceCullMode.Off);
		});
		if (torpMesh instanceof Node torpHull) {
			TorpedoRing.attach(assetManager, torpHull, new java.awt.Color(242, 82, 46), -3.6f, -2.4f, 0.85f, 2.2f);
			torpedoProp = torpHull.getChild("Propeller");
			torpedoPropAft = torpHull.getChild("PropellerAft");
		}
		torpPivot.attachChild(torpMesh);
		torpPivot.setLocalRotation(new Quaternion().fromAngles(-FastMath.HALF_PI, 0f, 0f));
		torpedoNode.attachChild(torpPivot);
		SelectiveBloomFilter.markOccluder(torpedoNode);

		wakeMaterial = WakeMaterial.create(assetManager);
		torpedoWake = new ParticleEmitter("labTorpWake", ParticleMesh.Type.Triangle, 140);
		torpedoWake.setMaterial(wakeMaterial);
		torpedoWake.setQueueBucket(RenderQueue.Bucket.Translucent);
		torpedoWake.setImagesX(1);
		torpedoWake.setImagesY(3);
		torpedoWake.setStartColor(new ColorRGBA(0.94f, 0.98f, 1f, 0.85f));
		torpedoWake.setEndColor(new ColorRGBA(0.82f, 0.94f, 1f, 0f));
		torpedoWake.setStartSize(0.28f);
		torpedoWake.setEndSize(1.15f);
		torpedoWake.setGravity(0f, -0.35f, 0f);
		torpedoWake.setLowLife(0.35f);
		torpedoWake.setHighLife(0.85f);
		torpedoWake.setParticlesPerSec(0f);
		rootNode.attachChild(torpedoNode);
		rootNode.attachChild(torpedoWake);
	}

	private void setupHudAndInput(boolean batch) {
		hudText = new BitmapText(guiFont);
		hudText.setSize(15f);
		hudText.setColor(new ColorRGBA(0.92f, 0.96f, 1f, 0.92f));
		guiNode.attachChild(hudText);
		if (batch) {
			hudText.setCullHint(Spatial.CullHint.Always);
			return;
		}

		registerKey("exp_fire", KeyInput.KEY_SPACE);
		registerKey("exp_fresh", KeyInput.KEY_N);
		registerKey("exp_salvo", KeyInput.KEY_B);
		registerKey("exp_clear", KeyInput.KEY_C);
		registerKey("exp_auto", KeyInput.KEY_A);
		registerKey("exp_cycle", KeyInput.KEY_M);
		registerKey("exp_pause", KeyInput.KEY_P);
		registerKey("exp_step_small", KeyInput.KEY_COMMA);
		registerKey("exp_step_big", KeyInput.KEY_PERIOD);
		registerKey("exp_slower", KeyInput.KEY_LBRACKET);
		registerKey("exp_faster", KeyInput.KEY_RBRACKET);
		registerKey("exp_ramp", KeyInput.KEY_R);
		registerKey("exp_orbit", KeyInput.KEY_O);
		registerKey("exp_target", KeyInput.KEY_T);
		registerKey("exp_shot", KeyInput.KEY_F1);
		registerKey("exp_hud", KeyInput.KEY_H);
		for (int i = 0; i < STAGES.length; i++) {
			registerKey("exp_stage_" + i, KeyInput.KEY_1 + i);
		}

		ActionListener listener = (name, pressed, tpf) -> {
			if (!pressed)
				return;
			if (name.startsWith("exp_stage_")) {
				int idx = Integer.parseInt(name.substring("exp_stage_".length()));
				orbitCamera = true;
				selectStage(idx, true);
				return;
			}
			switch (name) {
			case "exp_fire" -> triggerDetonationNow();
			case "exp_fresh" -> startStrikeCycle(true);
			case "exp_salvo" -> triggerSalvoBurst();
			case "exp_clear" -> {
				explosions.clear();
				primaryBlast = null;
				leadTimer = 0f;
				torpedoNode.setCullHint(Spatial.CullHint.Always);
				torpedoWake.setParticlesPerSec(0f);
			}
			case "exp_auto" -> autoFire = !autoFire;
			case "exp_cycle" -> autoCycleStages = !autoCycleStages;
			case "exp_pause" -> paused = !paused;
			case "exp_step_small" -> {
				paused = true;
				stepExplosionSim(0.015f);
			}
			case "exp_step_big" -> {
				paused = true;
				stepExplosionSim(0.050f);
			}
			case "exp_slower" -> {
				bulletTimeRamp = false;
				speedIndex = Math.max(0, speedIndex - 1);
			}
			case "exp_faster" -> {
				bulletTimeRamp = false;
				speedIndex = Math.min(SPEED_PRESETS.length - 1, speedIndex + 1);
			}
			case "exp_ramp" -> bulletTimeRamp = !bulletTimeRamp;
			case "exp_orbit" -> orbitCamera = !orbitCamera;
			case "exp_target" -> {
				submarineHit = !submarineHit;
				subNode.setCullHint(submarineHit ? Spatial.CullHint.Inherit : Spatial.CullHint.Always);
				startStrikeCycle(true);
			}
			case "exp_shot" -> {
				screenshots.setFileName("explosion-" + STAGES[stageIndex].id());
				screenshots.takeScreenshot();
			}
			case "exp_hud" -> hudText.setCullHint(hudText.getCullHint() == Spatial.CullHint.Always
					? Spatial.CullHint.Inherit : Spatial.CullHint.Always);
			default -> {
			}
			}
		};
		inputManager.addListener(listener, "exp_fire", "exp_fresh", "exp_salvo", "exp_clear", "exp_auto", "exp_cycle",
				"exp_pause", "exp_step_small", "exp_step_big", "exp_slower", "exp_faster", "exp_ramp", "exp_orbit",
				"exp_target", "exp_shot", "exp_hud", "exp_stage_0", "exp_stage_1", "exp_stage_2", "exp_stage_3",
				"exp_stage_4", "exp_stage_5");
	}

	private void registerKey(String mapping, int key) {
		inputManager.addMapping(mapping, new KeyTrigger(key));
	}

	private void selectStage(int idx, boolean withLeadIn) {
		stageIndex = Math.clamp(idx, 0, STAGES.length - 1);
		Stage st = STAGES[stageIndex];
		subNode.setLocalTranslation(0f, -st.subDepth(), 0f);
		subNode.setLocalRotation(new Quaternion().fromAngles(-FastMath.HALF_PI, st.subYaw(), 0f));
		subNode.setCullHint(submarineHit ? Spatial.CullHint.Inherit : Spatial.CullHint.Always);
		startStrikeCycle(withLeadIn);
	}

	private Vector3f impactPosition(Stage st) {
		Quaternion yawRot = new Quaternion().fromAngleAxis(st.subYaw(), Vector3f.UNIT_Y);
		return yawRot.mult(st.hitOffset()).addLocal(0f, -st.subDepth(), 0f);
	}

	private void startStrikeCycle(boolean withLeadIn) {
		explosions.clear();
		torpedoWake.killAllParticles();
		primaryBlast = null;
		cycleElapsed = 0f;
		blastSimAge = 0f;
		salvoFired = 0;
		strikeCounter++;
		if (withLeadIn && submarineHit) {
			leadTimer = TORPEDO_LEAD_TIME;
			torpedoNode.setCullHint(Spatial.CullHint.Inherit);
			updateTorpedoApproach(0f);
		} else {
			leadTimer = 0f;
			torpedoNode.setCullHint(Spatial.CullHint.Always);
			torpedoWake.setParticlesPerSec(0f);
			triggerDetonationNow();
		}
		updateCameraAndAtmosphere(0f);
	}

	private void triggerDetonationNow() {
		Stage st = STAGES[stageIndex];
		leadTimer = 0f;
		torpedoNode.setCullHint(Spatial.CullHint.Always);
		torpedoWake.setParticlesPerSec(0f);
		Vector3f hit = impactPosition(st);
		primaryBlast = explosions.spawn(hit, st.torpDir(), ATTACKER_COLOR, submarineHit);
		cycleElapsed = 0f;
		blastSimAge = 0f;
		salvoFired = 1;
	}

	private void triggerSalvoBurst() {
		Stage st = STAGES[stageIndex];
		Quaternion yawRot = new Quaternion().fromAngleAxis(st.subYaw(), Vector3f.UNIT_Y);
		for (float zOff : new float[] {-18f, -2f, 15f}) {
			Vector3f hit = yawRot.mult(new Vector3f(2.6f, 0.5f, zOff)).addLocal(0f, -st.subDepth(), 0f);
			primaryBlast = explosions.spawn(hit, st.torpDir(), ATTACKER_COLOR, submarineHit);
		}
	}

	private void updateTorpedoApproach(float dt) {
		Stage st = STAGES[stageIndex];
		Vector3f hit = impactPosition(st);
		Vector3f dir = st.torpDir();
		// Offset center by half torpedo length (2.2 m) so the warhead nose contacts the hull at t = 0
		Vector3f pos = hit.subtract(dir.mult(leadTimer * TORPEDO_SPEED + 2.2f));
		Quaternion look = new Quaternion();
		look.lookAt(dir, Vector3f.UNIT_Y);
		torpedoNode.setLocalTranslation(pos);
		torpedoNode.setLocalRotation(look);
		if (dt > 0f) {
			float spin = dt * TORPEDO_SPEED * 0.4f;
			if (torpedoProp != null)
				torpedoProp.rotate(0f, spin, 0f);
			if (torpedoPropAft != null)
				torpedoPropAft.rotate(0f, -spin, 0f);
		}
		torpedoWake.setLocalTranslation(pos.subtract(dir.mult(2.6f)));
		torpedoWake.getParticleInfluencer().setInitialVelocity(dir.negate().mult(4.5f));
		torpedoWake.getParticleInfluencer().setVelocityVariation(0.22f);
		torpedoWake.setParticlesPerSec(115f);
		if (dt > 0f) {
			torpedoWake.updateLogicalState(dt);
		}
	}

	private float currentSimSpeed() {
		return simSpeedAt(cycleElapsed);
	}

	/** Blast seconds per second of film, {@code elapsed} seconds of film after the detonation. */
	private float simSpeedAt(float elapsed) {
		if (!bulletTimeRamp)
			return SPEED_PRESETS[speedIndex];
		// Showreel DETONATION bullet-time curve: 0.20x at breach flash, ramping smoothly to 0.95x
		float u = FastMath.clamp(elapsed / 2.9f, 0f, 1f);
		float s = u * u * (3f - 2f * u);
		return 0.20f + 0.78f * s;
	}

	/**
	 * Sets the speed of the frame to come. The application multiplies the frame time by it before
	 * it steps the scene graph, and with it every particle emitter; the blasts are stepped by the
	 * same amount. So sparks, debris and spray slow down with the fireball in bullet time, as they
	 * do in a showreel, instead of flying on at full speed.
	 */
	private void paceNextFrame(float realDt) {
		if (leadTimer > realDt)
			speed = 1f; // the torpedo runs in at full speed
		else // the blast, from the frame the torpedo hits on
			speed = simSpeedAt(leadTimer > 0f ? 0f : cycleElapsed + realDt);
	}

	/**
	 * Reseeds the blasts, and jME's own generator, which scatters the particles of every emitter.
	 */
	private void reseed(long seed) {
		explosions.reseed(seed);
		FastMath.rand.setSeed(seed);
	}

	private void stepExplosionSim(float simDt) {
		if (leadTimer > 0f) {
			leadTimer -= simDt;
			if (leadTimer <= 0f) {
				triggerDetonationNow();
			} else {
				updateTorpedoApproach(simDt);
			}
		}
		explosions.update(simDt, false);
		blastSimAge = primaryBlast != null ? primaryBlast.age() : blastSimAge + simDt;
	}

	@Override
	public void simpleUpdate(float tpf) {
		if (warmupFrames > 0) {
			warmupFrames--;
			updateCameraAndAtmosphere(0f);
			return;
		}
		if (captureDir != null) {
			runBatchCaptureStep();
			return;
		}
		if (videoOut != null) {
			runBatchVideoStep();
			return;
		}

		float realDt = Math.min(timer.getTimePerFrame(), 0.05f);
		float simDt = realDt * speed; // what the scene graph is stepped by this frame: see paceNextFrame
		waveTime += paused ? 0f : realDt;
		if (paused) {
			explosions.update(0f, true);
		} else {
			if (leadTimer > 0f) {
				leadTimer -= realDt;
				if (leadTimer <= 0f) {
					triggerDetonationNow();
					explosions.update(0.004f, false);
				} else {
					updateTorpedoApproach(realDt);
					explosions.update(simDt, false);
				}
			} else {
				cycleElapsed += realDt;
				Stage st = STAGES[stageIndex];
				if (st.salvo() && salvoFired < 3 && cycleElapsed >= salvoFired * 0.55f) {
					Quaternion yawRot = new Quaternion().fromAngleAxis(st.subYaw(), Vector3f.UNIT_Y);
					float zOff = salvoFired == 1 ? -1f : 16f;
					Vector3f hit = yawRot.mult(new Vector3f(2.6f, 0.5f, zOff)).addLocal(0f, -st.subDepth(), 0f);
					explosions.spawn(hit, st.torpDir(), ATTACKER_COLOR, submarineHit);
					salvoFired++;
				}
				explosions.update(simDt, false);
				blastSimAge = primaryBlast != null ? primaryBlast.age() : blastSimAge + simDt;

				float repeatAfter = st.aboveWater() ? 4.4f : (st.salvo() ? 4.6f : 3.7f);
				if (autoFire && cycleElapsed >= repeatAfter) {
					if (autoCycleStages) {
						selectStage((stageIndex + 1) % STAGES.length, true);
					} else {
						startStrikeCycle(true);
					}
				}
			}
		}

		paceNextFrame(realDt);
		updateCameraAndAtmosphere(paused ? 0f : realDt);
		updateHud();
	}

	private void runBatchCaptureStep() {
		if (captureCursor >= CAPTURE_MATRIX.length) {
			stop();
			return;
		}
		CaptureTarget target = CAPTURE_MATRIX[captureCursor];
		if (!capturePrepared) {
			capturePrepared = true;
			captureSettleFrames = 0;
			reseed(baseSeed + target.stageIndex() * 131L);
			selectStage(target.stageIndex(), false);
			// Step deterministically in fixed 1/60s increments from age 0 to targetAge
			explosions.update(0f, false);
			float dt = 1f / 120f;
			while (primaryBlast.age() + 1e-4f < target.targetAge()) {
				float step = Math.min(dt, target.targetAge() - primaryBlast.age());
				explosions.update(step, false);
				rootNode.updateLogicalState(step);
			}
			blastSimAge = primaryBlast.age();
			cycleElapsed = blastSimAge * 1.4f;
			waveTime = 4.0f + blastSimAge;
			updateCameraAndAtmosphere(0f);
		}
		explosions.update(0f, true);
		captureSettleFrames++;
		if (captureSettleFrames == 3) {
			String fileName = String.format(Locale.ROOT, "%s-%s", STAGES[target.stageIndex()].id(), target.suffix());
			screenshots.setFileName(fileName);
			screenshots.takeScreenshot();
		} else if (captureSettleFrames >= 5) {
			capturePrepared = false;
			captureCursor++;
		}
	}

	private void runBatchVideoStep() {
		if (videoStageCursor >= STAGES.length) {
			try {
				if (recorder != null)
					recorder.finish();
			} catch (Exception e) {
				throw new IllegalStateException("Failed to finalize explosion showcase video", e);
			}
			System.out.printf(Locale.ROOT, "Recorded %d frames -> %s%n", videoTotalFrames, videoOut);
			stop();
			return;
		}
		if (videoFramesInStage == 0) {
			reseed(baseSeed + videoStageCursor * 977L);
			selectStage(videoStageCursor, true);
		}
		float realDt = timer.getTimePerFrame(); // one frame of film: see the fixed timer
		float simDt = realDt * speed; // what the scene graph is stepped by this frame: see paceNextFrame
		waveTime += realDt;
		if (leadTimer > 0f) {
			leadTimer -= realDt;
			if (leadTimer <= 0f) {
				triggerDetonationNow();
				explosions.update(0.004f, false);
			} else {
				updateTorpedoApproach(realDt);
				explosions.update(simDt, false);
			}
		} else {
			cycleElapsed += realDt;
			Stage st = STAGES[stageIndex];
			if (st.salvo() && salvoFired < 3 && cycleElapsed >= salvoFired * 0.50f) {
				Quaternion yawRot = new Quaternion().fromAngleAxis(st.subYaw(), Vector3f.UNIT_Y);
				float zOff = salvoFired == 1 ? -1f : 16f;
				Vector3f hit = yawRot.mult(new Vector3f(2.6f, 0.5f, zOff)).addLocal(0f, -st.subDepth(), 0f);
				explosions.spawn(hit, st.torpDir(), ATTACKER_COLOR, submarineHit);
				salvoFired++;
			}
			explosions.update(simDt, false);
			blastSimAge = primaryBlast != null ? primaryBlast.age() : blastSimAge + simDt;
		}
		paceNextFrame(realDt);
		updateCameraAndAtmosphere(realDt);
		if (recorder != null)
			recorder.captureNextFrame();
		videoFramesInStage++;
		videoTotalFrames++;
		if (videoFramesInStage >= VIDEO_FRAMES_PER_STAGE) {
			videoFramesInStage = 0;
			videoStageCursor++;
		}
	}

	private void updateCameraAndAtmosphere(float realDt) {
		Stage st = STAGES[stageIndex];
		Vector3f hit = impactPosition(st);
		Vector3f camPos = cam.getLocation().clone();
		Vector3f lookAt = hit.add(st.lookBias());

		if (orbitCamera || captureDir != null || videoOut != null) {
			float progress = FastMath.clamp(cycleElapsed / 3.4f, 0f, 1f);
			float u = progress * progress * (3f - 2f * progress);
			float dist = FastMath.interpolateLinear(u, st.startDist(), st.endDist());
			float elev = FastMath.DEG_TO_RAD * FastMath.interpolateLinear(u, st.startElevDeg(), st.endElevDeg());
			float az = FastMath.DEG_TO_RAD * (st.startAzDeg() + st.orbitDegPerSec() * cycleElapsed);

			if (st.aboveWater()) {
				float camY = Math.max(18f, 24f + dist * FastMath.sin(elev) * 0.25f);
				camPos.set(hit.x + dist * FastMath.sin(az), camY, hit.z + dist * FastMath.cos(az));
				lookAt.set(hit.x, st.lookBias().y * (0.35f + 0.65f * u), hit.z);
			} else {
				camPos.set(hit.x + dist * FastMath.cos(elev) * FastMath.sin(az),
						Math.min(-3.5f, hit.y + dist * FastMath.sin(elev)),
						hit.z + dist * FastMath.cos(elev) * FastMath.cos(az));
			}
			if (realDt > 0f && !paused) {
				explosions.applyShake(camPos, lookAt);
			}
			cam.setLocation(camPos);
			cam.lookAt(lookAt, Vector3f.UNIT_Y);
		}

		boolean underwater = cam.getLocation().y <= 0f;
		float depthFactor = underwater ? Math.max(0.05f, 1f + cam.getLocation().y / 265f) : 1f;
		sun.setDirection(SUN_DIR);
		sun.setColor(SUN_COLOR.mult(depthFactor));
		ambient.setColor(new ColorRGBA(0.08f + 0.22f * depthFactor, 0.11f + 0.25f * depthFactor,
				0.16f + 0.26f * depthFactor, 1f));
		CoastalSky.updateDaylight(sky, Math.min(1f, Math.max(0f, -SUN_DIR.y) * 3f));

		if (underwater) {
			fog.setFogDistance(460f + 1350f * depthFactor);
			fog.setFogDensity(1.45f + 1.85f * (1f - depthFactor));
			fog.setFogColor(new ColorRGBA(0.006f + 0.025f * depthFactor, 0.020f + 0.052f * depthFactor,
					0.068f + 0.105f * depthFactor, 1f));
		} else {
			fog.setFogDistance(7500f);
			fog.setFogDensity(0.38f);
			fog.setFogColor(new ColorRGBA(0.50f, 0.60f, 0.75f, 1f));
		}
		viewPort.setBackgroundColor(fog.getFogColor());

		water.setLightDirection(SUN_DIR);
		water.setLightColor(SUN_COLOR.mult(1.3f));
		if (water.getMaterial() != null)
			water.getMaterial().setFloat("Time", waveTime);

		godRays.syncWithWater(water);
		if (submarineHit) {
			Vector3f sp = subNode.getLocalTranslation();
			SubmarineSnapshot snap = new SubmarineSnapshot(0, "SeaRobots", "SR",
					new Pose(new Vec3(sp.x, -sp.z, sp.y), st.subYaw(), 0, 0), Velocity.ZERO, 0, java.awt.Color.GREEN,
					false, 100, 0, 0, 0, 0, 0, "", false, 4, List.of(), List.of(), List.of(), null, false);
			godRays.updateHullOccluders(List.of(snap), Map.of(0, subNode), cam.getLocation());
		} else {
			godRays.updateHullOccluders(List.of(), Map.of(), cam.getLocation());
		}
		water.syncOcclusion(godRays);
		godRays.setEnabled(underwater);
		WakeMaterial.update(wakeMaterial, water, fog, godRays, true);
		particles.update(realDt, cam.getLocation(), water, fog, godRays, underwater);
	}

	private void updateHud() {
		if (hudText.getCullHint() == Spatial.CullHint.Always)
			return;
		String phase = leadTimer > 0f ? String.format(Locale.ROOT, "INCOMING TORPEDO (-%.2fs)", leadTimer)
				: phaseLabel(blastSimAge);
		String speedLabel = bulletTimeRamp ? String.format(Locale.ROOT, "Bullet-Time %.2fx (R)", currentSimSpeed())
				: String.format(Locale.ROOT, "Fixed %.2fx ([ / ])", SPEED_PRESETS[speedIndex]);
		hudText.setText(String.format(Locale.ROOT, "HOLLYWOOD EXPLOSION LAB  ·  %s  ·  Strike #%d%n"
				+ "Phase: %-28s  Age: %5.2fs  ·  Speed: %s  ·  %s%n"
				+ "[SPACE] Detonate  [N] Incoming Strike  [B] Salvo  [1-6] Stage  [A] Auto:%s  [M] Cycle:%s  [T] Target:%s%n"
				+ "[P] %s  [,/.] Step  [O] Cam:%s (WASD+Drag)  [C] Clear  [F1] Screenshot  [H] Hide HUD",
				STAGES[stageIndex].label(), strikeCounter, phase, blastSimAge, speedLabel,
				explosions.activeBlastCount() + " active", autoFire ? "ON" : "OFF", autoCycleStages ? "ALL" : "HOLD",
				submarineHit ? "SUB HULL" : "OPEN WATER", paused ? "RESUME" : "PAUSE",
				orbitCamera ? "ORBIT" : "FREE-FLY"));
		hudText.setLocalTranslation(22f, settings.getHeight() - 18f, 0f);
	}

	private static String phaseLabel(float age) {
		if (age < 0.16f)
			return "1 INITIAL FIERY INFERNO";
		if (age < 0.48f)
			return "2 TURBULENT GAS EXPANSION";
		if (age < 0.90f)
			return "3 ASYMMETRIC COLLAPSE & JET";
		if (age < 1.26f)
			return "4 QUENCHED FROTHY REBOUND";
		return "5 RISING BUBBLE DISSIPATION";
	}

	private static TerrainMap buildArenaTerrain() {
		int n = 161;
		float cell = 25f;
		float origin = -2000f;
		double[] elev = new double[n * n];
		for (int r = 0; r < n; r++) {
			for (int c = 0; c < n; c++) {
				float x = origin + c * cell;
				float y = origin + r * cell;
				// Deep canyon basin under (0,0) with an abyssal ridge to the northwest and a tropical
				// island chain rising above sea level on the horizon behind surface-breach shots.
				float island1 = 315f * FastMath.exp(-(sqr((x + 360f) / 185f) + sqr((y - 640f) / 135f)));
				float island2 = 285f * FastMath.exp(-(sqr((x + 120f) / 150f) + sqr((y - 720f) / 115f)));
				float abyssalRidge = 92f * FastMath.exp(-(sqr((x + 150f) / 190f) + sqr((y - 210f) / 170f)));
				float base = -255f + abyssalRidge + island1 + island2;
				elev[r * n + c] = base;
			}
		}
		return new TerrainMap(elev, n, n, origin, origin, cell);
	}

	private Geometry buildTerrainGeometry(TerrainMap map) {
		int w = map.getCols(), h = map.getRows();
		float[] pos = new float[w * h * 3];
		float[] norm = new float[w * h * 3];
		float[] col = new float[w * h * 4];
		for (int r = 0; r < h; r++) {
			for (int c = 0; c < w; c++) {
				int idx = r * w + c;
				float wx = (float) (map.getOriginX() + c * map.getCellSize());
				float wy = (float) map.elevationAtGrid(c, r);
				float wz = (float) -(map.getOriginY() + r * map.getCellSize());
				pos[idx * 3] = wx;
				pos[idx * 3 + 1] = wy;
				pos[idx * 3 + 2] = wz;

				float hL = (float) map.elevationAtGrid(Math.max(0, c - 1), r);
				float hR = (float) map.elevationAtGrid(Math.min(w - 1, c + 1), r);
				float hD = (float) map.elevationAtGrid(c, Math.max(0, r - 1));
				float hU = (float) map.elevationAtGrid(c, Math.min(h - 1, r + 1));
				Vector3f nrm = new Vector3f(hL - hR, (float) (2.0 * map.getCellSize()), hD - hU).normalizeLocal();
				norm[idx * 3] = nrm.x;
				norm[idx * 3 + 1] = nrm.y;
				norm[idx * 3 + 2] = nrm.z;

				if (wy > 1.5f) {
					float lush = FastMath.clamp((wy - 2f) / 65f, 0f, 1f);
					col[idx * 4] = 0.16f - 0.08f * lush;
					col[idx * 4 + 1] = 0.22f + 0.06f * lush;
					col[idx * 4 + 2] = 0.11f - 0.03f * lush;
				} else {
					float deep = FastMath.clamp((-wy) / 260f, 0f, 1f);
					col[idx * 4] = 0.22f - 0.13f * deep;
					col[idx * 4 + 1] = 0.21f - 0.11f * deep;
					col[idx * 4 + 2] = 0.17f - 0.07f * deep;
				}
				col[idx * 4 + 3] = 1f;
			}
		}
		int[] indices = new int[(w - 1) * (h - 1) * 6];
		int k = 0;
		for (int r = 0; r < h - 1; r++) {
			for (int c = 0; c < w - 1; c++) {
				int a = r * w + c, b = a + 1, d = a + w, e = d + 1;
				indices[k++] = a;
				indices[k++] = d;
				indices[k++] = b;
				indices[k++] = b;
				indices[k++] = d;
				indices[k++] = e;
			}
		}
		Mesh mesh = new Mesh();
		mesh.setBuffer(VertexBuffer.Type.Position, 3, pos);
		mesh.setBuffer(VertexBuffer.Type.Normal, 3, norm);
		mesh.setBuffer(VertexBuffer.Type.Color, 4, col);
		mesh.setBuffer(VertexBuffer.Type.Index, 3, indices);
		mesh.updateBound();

		Geometry geom = new Geometry("labTerrain", mesh);
		Material mat = new Material(assetManager, "Common/MatDefs/Light/Lighting.j3md");
		mat.setBoolean("UseVertexColor", true);
		geom.setMaterial(mat);
		return geom;
	}

	private static float sqr(float x) {
		return x * x;
	}
}
