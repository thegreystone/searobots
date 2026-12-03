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

import java.awt.image.BufferedImage;
import java.nio.ByteBuffer;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Map;
import javax.imageio.ImageIO;

import com.jme3.app.SimpleApplication;
import com.jme3.app.state.ScreenshotAppState;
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

/**
 * Deterministic offscreen visual check of volumetric underwater godrays across viewing angles,
 * depths, solar elevations, hull occlusion, and island shadow cutoff.
 * <p>
 * Usage: {@code GodRaysRenderCheck [output-directory]}. Writes paired off/on PNGs and exits.
 */
public final class GodRaysRenderCheck extends SimpleApplication {

	private record Shot(String name, Vector3f camPos, Vector3f lookAt, Vector3f sunDir, ColorRGBA sunColor,
			float subDepth, boolean showShip, boolean nearIsland, float waveTime, boolean godRays) {
	}

	private static final Vector3f HIGH_SUN = new Vector3f(-0.42f, -0.86f, 0.28f).normalizeLocal();
	private static final Vector3f LOW_SUN = new Vector3f(-0.92f, -0.34f, 0.19f).normalizeLocal();
	private static final ColorRGBA DAY_SUN = ColorRGBA.White.mult(1.2f);
	private static final ColorRGBA GOLDEN_SUN = new ColorRGBA(1.2f, 0.86f, 0.48f, 1f);

	private static final Shot[] SHOTS = {
			new Shot("upward-hull-off", new Vector3f(48f, -30f, 52f), new Vector3f(-4f, -8f, -10f), HIGH_SUN, DAY_SUN,
					16f, false, false, 4.0f, false),
			new Shot("upward-hull-on", new Vector3f(48f, -30f, 52f), new Vector3f(-4f, -8f, -10f), HIGH_SUN, DAY_SUN,
					16f, false, false, 4.0f, true),
			new Shot("snell-window-on", new Vector3f(34f, -32f, 38f), new Vector3f(-14f, 6f, -16f), HIGH_SUN, DAY_SUN,
					15f, false, false, 4.0f, true),
			new Shot("surface-rim-up", new Vector3f(26f, -18f, 28f), new Vector3f(-22f, 26f, -18f), HIGH_SUN, DAY_SUN,
					14f, false, false, 4.0f, true),
			new Shot("hull-caustics-close", new Vector3f(36f, -7f, 28f), new Vector3f(-2f, -15f, -4f), HIGH_SUN,
					DAY_SUN, 14f, false, false, 4.0f, true),
			new Shot("shallow-orbit-off", new Vector3f(68f, -15f, 58f), new Vector3f(0f, -20f, 0f), HIGH_SUN, DAY_SUN,
					20f, false, false, 4.0f, false),
			new Shot("shallow-orbit-on", new Vector3f(68f, -15f, 58f), new Vector3f(0f, -20f, 0f), HIGH_SUN, DAY_SUN,
					20f, false, false, 4.0f, true),
			new Shot("shallow-orbit-t2", new Vector3f(68f, -15f, 58f), new Vector3f(0f, -20f, 0f), HIGH_SUN, DAY_SUN,
					20f, false, false, 6.2f, true),
			new Shot("ship-shadow-on", new Vector3f(72f, -24f, 68f), new Vector3f(0f, -6f, 0f), HIGH_SUN, DAY_SUN, 120f,
					true, false, 4.0f, true),
			new Shot("ship-over-sub-caustics", new Vector3f(54f, -9f, 44f), new Vector3f(6f, -15f, -4f), HIGH_SUN,
					DAY_SUN, 15f, true, false, 4.0f, true),
			new Shot("golden-hour-on", new Vector3f(58f, -22f, 55f), new Vector3f(-12f, -6f, -6f), LOW_SUN, GOLDEN_SUN,
					16f, false, false, 4.0f, true),
			new Shot("island-lee-on", new Vector3f(185f, -22f, 95f), new Vector3f(240f, -18f, -10f),
					new Vector3f(-0.78f, -0.58f, 0.22f).normalizeLocal(), DAY_SUN, 20f, false, true, 4.0f, true),
			new Shot("above-water-cove", new Vector3f(155f, 18f, 88f), new Vector3f(225f, -6f, 8f), HIGH_SUN, DAY_SUN,
					9f, false, true, 4.0f, false),
			new Shot("mid-depth-65m-on", new Vector3f(68f, -60f, 58f), new Vector3f(0f, -65f, 0f), HIGH_SUN, DAY_SUN,
					65f, false, false, 4.0f, true),
			new Shot("deep-180m-on", new Vector3f(68f, -175f, 58f), new Vector3f(0f, -180f, 0f), HIGH_SUN, DAY_SUN,
					180f, false, false, 4.0f, true)};

	private final Path outputDir;
	private DirectionalLight sun;
	private AmbientLight ambient;
	private Spatial sky;
	private Node subNode;
	private Node shipNode;
	private FogFilter fog;
	private AtmosphereWaterFilter water;
	private UnderwaterGodRaysFilter godRays;
	private TerrainMap openTerrain;
	private TerrainMap islandTerrain;
	private ScreenshotAppState screenshots;
	private int frame;

	private GodRaysRenderCheck(Path outputDir) {
		this.outputDir = outputDir;
	}

	public static void main(String[] args) throws Exception {
		Path directory = Path.of(args.length == 0 ? "target/godrays-check" : args[0]).toAbsolutePath();
		Files.createDirectories(directory);
		exportWaveLensPreview(directory.resolve("wave-lens-texture.png"));

		GodRaysRenderCheck app = new GodRaysRenderCheck(directory);
		AppSettings settings = new AppSettings(true);
		settings.setResolution(1280, 720);
		settings.setSamples(4);
		settings.setGammaCorrection(true);
		settings.setAudioRenderer(null);
		settings.setFrameRate(30);
		app.setSettings(settings);
		app.setShowSettings(false);
		app.setPauseOnLostFocus(false);
		app.start(JmeContext.Type.OffscreenSurface);
	}

	private static void exportWaveLensPreview(Path file) throws Exception {
		var tex = UnderwaterGodRaysFilter.waveLensTexture();
		var img = tex.getImage();
		int w = img.getWidth(), h = img.getHeight();
		ByteBuffer buf = img.getData(0);
		BufferedImage out = new BufferedImage(w, h, BufferedImage.TYPE_INT_RGB);
		for (int y = 0; y < h; y++) {
			for (int x = 0; x < w; x++) {
				int idx = (y * w + x) * 3;
				int r = buf.get(idx) & 0xff;
				int g = buf.get(idx + 1) & 0xff;
				int b = buf.get(idx + 2) & 0xff;
				out.setRGB(x, y, (r << 16) | (g << 8) | b);
			}
		}
		ImageIO.write(out, "png", file.toFile());
	}

	@Override
	public void simpleInitApp() {
		flyCam.setEnabled(false);
		setDisplayFps(false);
		setDisplayStatView(false);
		if (renderer.getCaps().contains(Caps.Srgb)) {
			renderer.setMainFrameBufferSrgb(true);
			renderer.setLinearizeSrgbImages(true);
		}
		renderManager.setPreferredLightMode(TechniqueDef.LightMode.SinglePass);
		renderManager.setSinglePassLightBatchSize(2);

		sun = new DirectionalLight(HIGH_SUN, DAY_SUN);
		rootNode.addLight(sun);
		DirectionalLight fill = new DirectionalLight(new Vector3f(1f, 0.5f, 1f).normalizeLocal(),
				new ColorRGBA(0.25f, 0.35f, 0.45f, 1f));
		rootNode.addLight(fill);
		ambient = new AmbientLight(new ColorRGBA(0.22f, 0.27f, 0.34f, 1f));
		rootNode.addLight(ambient);

		sky = CoastalSky.create(assetManager);
		sky.setShadowMode(RenderQueue.ShadowMode.Off);
		rootNode.attachChild(sky);

		openTerrain = buildTerrain(false);
		islandTerrain = buildTerrain(true);
		rootNode.attachChild(buildTerrainGeometry(islandTerrain));

		subNode = new Node("sub");
		Spatial hull = assetManager.loadModel("models/submarine-hybrid.obj");
		SubmarineModelSupport.prepare(assetManager, hull);
		disableCulling(hull);
		subNode.attachChild(hull);
		subNode.setLocalRotation(new Quaternion().fromAngles(-FastMath.HALF_PI, 0.35f, 0f));
		rootNode.attachChild(subNode);

		shipNode = new Node("ship");
		Spatial shipHull = assetManager.loadModel("models/surface-ship.obj");
		disableCulling(shipHull);
		shipNode.attachChild(shipHull);
		shipNode.setLocalRotation(new Quaternion().fromAngles(-FastMath.HALF_PI, 0.25f, 0f));
		shipNode.setLocalTranslation(0f, 0f, 0f);
		rootNode.attachChild(shipNode);

		fog = new FogFilter();
		fog.setFogDistance(1600f);
		fog.setFogDensity(1.7f);
		fog.setFogColor(new ColorRGBA(0.025f, 0.06f, 0.14f, 1f));

		water = new AtmosphereWaterFilter(rootNode, HIGH_SUN.negate());
		water.setWaterHeight(0f);
		water.setSpeed(0f);
		water.setWaveScale(0.006f);
		water.setMaxAmplitude(0.45f);
		water.setWaterColor(new ColorRGBA(0.025f, 0.17f, 0.28f, 1f));
		water.setDeepWaterColor(new ColorRGBA(0.006f, 0.045f, 0.12f, 1f));
		water.setWaterTransparency(0.16f);
		water.setUnderWaterFogDistance(376f);
		water.setColorExtinction(new Vector3f(6f, 18f, 26f));
		water.setSunScale(3f);
		water.setLightDirection(HIGH_SUN);
		water.setLightColor(DAY_SUN.mult(1.3f));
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

		FilterPostProcessor processor = SubmarineScene3D.createFilterPostProcessor(assetManager, renderer,
				settings.getSamples());
		processor.addFilter(fog);
		processor.addFilter(water);
		processor.addFilter(godRays);
		processor.addFilter(new TranslucentBucketFilter());
		processor.addFilter(new ToneMapFilter(new Vector3f(4f, 4f, 4f)));
		FXAAFilter fxaa = new FXAAFilter();
		fxaa.setSubPixelShift(0f);
		processor.addFilter(fxaa);
		viewPort.addProcessor(processor);

		cam.setFrustumPerspective(54f, 1280f / 720f, 1f, 6000f);
		screenshots = new ScreenshotAppState(outputDir.toString() + java.io.File.separator);
		screenshots.setIsNumbered(false);
		stateManager.attach(screenshots);
	}

	private static void disableCulling(Spatial root) {
		root.depthFirstTraversal(s -> {
			if (s instanceof Geometry g && g.getMaterial() != null)
				g.getMaterial().getAdditionalRenderState().setFaceCullMode(RenderState.FaceCullMode.Off);
		});
	}

	private static TerrainMap buildTerrain(boolean withIsland) {
		int grid = 241;
		double cell = 24.0;
		double origin = -2880.0;
		double[] elev = new double[grid * grid];
		for (int r = 0; r < grid; r++) {
			double simY = origin + r * cell;
			for (int c = 0; c < grid; c++) {
				double simX = origin + c * cell;
				double z = -195.0;
				if (withIsland) {
					// Steep island headland centered around (simX = 310, simY = 10 -> jME Z = -10)
					double dist = Math.hypot(simX - 310.0, simY - 10.0);
					double island = 235.0 * Math.exp(-(dist * dist) / (115.0 * 115.0));
					z += island;
				}
				elev[r * grid + c] = z;
			}
		}
		return new TerrainMap(elev, grid, grid, origin, origin, cell);
	}

	private Geometry buildTerrainGeometry(TerrainMap map) {
		int cols = map.getCols(), rows = map.getRows();
		float[] pos = new float[cols * rows * 3];
		float[] nrm = new float[cols * rows * 3];
		for (int r = 0; r < rows; r++) {
			double simY = map.getOriginY() + r * map.getCellSize();
			for (int c = 0; c < cols; c++) {
				int idx = (r * cols + c) * 3;
				double simX = map.getOriginX() + c * map.getCellSize();
				float y = (float) map.elevationAtGrid(c, r);
				pos[idx] = (float) simX;
				pos[idx + 1] = y;
				pos[idx + 2] = (float) -simY;

				float ex = (float) (map.elevationAtGrid(Math.min(cols - 1, c + 1), r)
						- map.elevationAtGrid(Math.max(0, c - 1), r));
				float ey = (float) (map.elevationAtGrid(c, Math.min(rows - 1, r + 1))
						- map.elevationAtGrid(c, Math.max(0, r - 1)));
				Vector3f normal = new Vector3f(-ex, (float) (2.0 * map.getCellSize()), ey).normalizeLocal();
				nrm[idx] = normal.x;
				nrm[idx + 1] = normal.y;
				nrm[idx + 2] = normal.z;
			}
		}
		int[] indices = new int[(cols - 1) * (rows - 1) * 6];
		int p = 0;
		for (int r = 0; r < rows - 1; r++) {
			for (int c = 0; c < cols - 1; c++) {
				int a = r * cols + c, b = a + 1, d = a + cols, e = d + 1;
				indices[p++] = a;
				indices[p++] = d;
				indices[p++] = b;
				indices[p++] = b;
				indices[p++] = d;
				indices[p++] = e;
			}
		}
		Mesh mesh = new Mesh();
		mesh.setBuffer(VertexBuffer.Type.Position, 3, pos);
		mesh.setBuffer(VertexBuffer.Type.Normal, 3, nrm);
		mesh.setBuffer(VertexBuffer.Type.Index, 3, indices);
		mesh.updateBound();
		Geometry geom = new Geometry("seabed", mesh);
		Material mat = new Material(assetManager, "Common/MatDefs/Light/Lighting.j3md");
		mat.setBoolean("UseMaterialColors", true);
		mat.setColor("Diffuse", new ColorRGBA(0.28f, 0.27f, 0.22f, 1f));
		mat.setColor("Ambient", new ColorRGBA(0.22f, 0.23f, 0.20f, 1f));
		geom.setMaterial(mat);
		return geom;
	}

	@Override
	public void simpleUpdate(float tpf) {
		int shotIdx = frame / 6;
		if (shotIdx >= SHOTS.length) {
			stop();
			return;
		}
		Shot shot = SHOTS[shotIdx];
		if (frame % 6 == 0) {
			applyShot(shot);
		}
		if (frame % 6 == 3) {
			screenshots.setFileName("godrays-" + shot.name());
			screenshots.takeScreenshot();
		}
		frame++;
	}

	private void applyShot(Shot shot) {
		cam.setLocation(shot.camPos());
		cam.lookAt(shot.lookAt(), Vector3f.UNIT_Y);

		boolean underwater = shot.camPos().y <= 0f;
		float depthFactor = underwater ? Math.max(0f, 1f + shot.camPos().y / 300f) : 1f;
		sun.setDirection(shot.sunDir());
		sun.setColor(shot.sunColor().mult(depthFactor));
		ambient.setColor(new ColorRGBA(0.12f + 0.20f * depthFactor, 0.14f + 0.24f * depthFactor,
				0.20f + 0.24f * depthFactor, 1f));
		CoastalSky.updateDaylight(sky, Math.min(1f, Math.max(0f, -shot.sunDir().y) * 3f));

		if (underwater) {
			fog.setFogDistance(500f + 1500f * depthFactor);
			fog.setFogDensity(1.5f + 2f * (1f - depthFactor));
			fog.setFogColor(new ColorRGBA(0.008f + 0.027f * depthFactor, 0.025f + 0.05f * depthFactor,
					0.08f + 0.10f * depthFactor, 1f));
		} else {
			fog.setFogDistance(7500f);
			fog.setFogDensity(0.4f);
			fog.setFogColor(new ColorRGBA(0.5f, 0.6f, 0.75f, 1f));
		}
		viewPort.setBackgroundColor(fog.getFogColor());

		Vector3f subPos = shot.nearIsland() ? new Vector3f(225f, -shot.subDepth(), 10f)
				: new Vector3f(shot.showShip() ? 8f : 0f, -shot.subDepth(), 0f);
		subNode.setLocalTranslation(subPos);
		boolean hideSub = shot.showShip() && shot.subDepth() > 80f;
		subNode.setCullHint(hideSub ? Spatial.CullHint.Always : Spatial.CullHint.Inherit);
		shipNode.setCullHint(shot.showShip() ? Spatial.CullHint.Inherit : Spatial.CullHint.Always);

		water.setLightDirection(shot.sunDir());
		water.setLightColor(shot.sunColor().mult(1.3f));
		if (water.getMaterial() != null)
			water.getMaterial().setFloat("Time", shot.waveTime());

		godRays.setTerrain(shot.nearIsland() ? islandTerrain : openTerrain);
		godRays.syncWithWater(water);
		if (shot.showShip()) {
			SubmarineSnapshot shipSnap = dummySnapshot(1, 0, 0, 0, 0.25, true);
			if (hideSub) {
				godRays.updateHullOccluders(List.of(shipSnap), Map.of(1, shipNode), shot.camPos());
			} else {
				SubmarineSnapshot subSnap = dummySnapshot(0, subPos.x, -subPos.z, subPos.y, 0.35, false);
				godRays.updateHullOccluders(List.of(shipSnap, subSnap), Map.of(1, shipNode, 0, subNode), shot.camPos());
			}
		} else {
			SubmarineSnapshot subSnap = dummySnapshot(0, subPos.x, -subPos.z, subPos.y, 0.35, false);
			godRays.updateHullOccluders(List.of(subSnap), Map.of(0, subNode), shot.camPos());
		}
		water.syncOcclusion(godRays);
		godRays.setEnabled(shot.godRays() && underwater);
	}

	private static SubmarineSnapshot dummySnapshot(
		int id, double x, double y, double z, double heading, boolean surfaceShip) {
		return new SubmarineSnapshot(id, "Test", "TST", new Pose(new Vec3(x, y, z), heading, 0, 0), Velocity.ZERO, 0,
				java.awt.Color.CYAN, false, 100, 0, 0, 0, 0, 0, "", false, 4, List.of(), List.of(), List.of(), null,
				surfaceShip);
	}
}
