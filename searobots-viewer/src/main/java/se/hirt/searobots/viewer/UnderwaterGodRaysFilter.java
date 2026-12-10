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

import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.Collection;
import java.util.Map;

import com.jme3.asset.AssetManager;
import com.jme3.material.Material;
import com.jme3.math.ColorRGBA;
import com.jme3.math.FastMath;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector2f;
import com.jme3.math.Vector3f;
import com.jme3.math.Vector4f;
import com.jme3.post.Filter;
import com.jme3.renderer.Camera;
import com.jme3.renderer.Caps;
import com.jme3.renderer.RenderManager;
import com.jme3.renderer.Renderer;
import com.jme3.renderer.ViewPort;
import com.jme3.scene.Node;
import com.jme3.shader.VarType;
import com.jme3.texture.Image;
import com.jme3.texture.Texture;
import com.jme3.texture.Texture2D;
import com.jme3.texture.image.ColorSpace;
import com.jme3.util.BufferUtils;
import com.jme3.util.MipMapGenerator;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.engine.HullGeometry;
import se.hirt.searobots.engine.SubmarineSnapshot;

/**
 * Volumetric underwater godrays ("light playing through the waves above").
 * <p>
 * Renders a half-resolution linear HDR volumetric raymarching pass through the sunlit upper water
 * column along the Snell-refracted solar direction, driven by a seamlessly periodic 3-band optical
 * wave-refraction caustic map ({@link #waveLensTexture()}) phase-locked to the surface waves.
 * Islands, underwater ridges, and nearby submarine or surface-ship hulls occlude the shafts, and a
 * depth-aware bilateral upsample composites the scattered light without haloing hull silhouettes.
 */
final class UnderwaterGodRaysFilter extends Filter {

	static final String RAY_MATERIAL_DEF = "Shaders/Water/UnderwaterGodRays.j3md";
	static final String COMPOSITE_MATERIAL_DEF = "Shaders/Water/UnderwaterGodRaysComposite.j3md";
	static final int MAX_HULL_OCCLUDERS = 8;
	static final int WAVE_LENS_SIZE = 512;
	static final int TERRAIN_MAP_SIZE = 512;
	private static final float TERRAIN_MIN_ELEV = -200f;
	private static final float TERRAIN_ELEV_SPAN = 280f;
	private static final float MAX_HULL_SHADOW_RANGE = 360f;
	private static final float MAX_SUNLIT_DEPTH = 265f;

	private static Texture2D sharedWaveLens;

	private Pass rayPass;
	private Material rayMaterial;
	private ViewPort viewPort;
	private Texture2D defaultHeightMap;
	private Texture2D terrainTexture;
	private final Vector4f terrainBounds = new Vector4f(0f, 0f, 1f, 1f);

	// Cached parameters so settings survive before initFilter() and across resize rebuilds.
	private float intensity = 1.0f;
	private float waterHeight = 0f;
	private float maxAmplitude = 0.45f;
	private float waveScale = 0.006f;
	private float waveTime = 0f;
	private float fallbackSpeed = 0.45f;
	private boolean externalTimeSynced;
	private final Vector2f windDirection = new Vector2f(0f, -1f);
	private final Vector3f lightDirection = new Vector3f(-0.4f, -0.8f, -0.35f).normalizeLocal();
	private final ColorRGBA lightColor = new ColorRGBA(1.2f, 1.2f, 1.2f, 1f);
	private final ColorRGBA waterColor = new ColorRGBA(0.025f, 0.17f, 0.28f, 1f);
	private final ColorRGBA deepWaterColor = new ColorRGBA(0.006f, 0.045f, 0.12f, 1f);
	private final Vector3f colorExtinction = new Vector3f(6f, 18f, 26f);
	private float waterTransparency = 0.16f;
	private float underWaterFogDistance = 376f;
	private Texture2D customHeightMap;
	private Texture2D waveCascade0;
	private Texture2D waveCascade1;
	private Texture2D waveCascade2;
	private final Vector3f cascadePatchSizes = new Vector3f(OceanSpectrumSynthesizer.PATCH_L0,
			OceanSpectrumSynthesizer.PATCH_L1, OceanSpectrumSynthesizer.PATCH_L2);

	private int hullCount = 0;
	private final Vector4f[] hullCenters = new Vector4f[MAX_HULL_OCCLUDERS];
	private final Vector4f[] hullAxes = new Vector4f[MAX_HULL_OCCLUDERS];
	private final Vector3f scratchCenter = new Vector3f();
	private final Vector3f scratchAxis = new Vector3f();

	UnderwaterGodRaysFilter() {
		super("UnderwaterGodRaysFilter");
		for (int i = 0; i < MAX_HULL_OCCLUDERS; i++) {
			hullCenters[i] = new Vector4f();
			hullAxes[i] = new Vector4f();
		}
	}

	@Override
	protected boolean isRequiresDepthTexture() {
		return true;
	}

	float getIntensity() {
		return intensity;
	}

	void setIntensity(float intensity) {
		this.intensity = Math.max(0f, intensity);
		if (rayMaterial != null)
			rayMaterial.setFloat("Intensity", this.intensity);
	}

	void setLightDirection(Vector3f dir) {
		if (dir != null && dir.lengthSquared() > 1e-6f) {
			lightDirection.set(dir).normalizeLocal();
			if (rayMaterial != null)
				rayMaterial.setVector3("LightDir", lightDirection);
		}
	}

	Vector3f getLightDirection() {
		return lightDirection;
	}

	void setLightColor(ColorRGBA color) {
		if (color != null) {
			lightColor.set(color);
			if (rayMaterial != null)
				rayMaterial.setColor("LightColor", lightColor);
		}
	}

	void setWaterHeight(float height) {
		this.waterHeight = height;
		if (rayMaterial != null)
			rayMaterial.setFloat("WaterHeight", height);
	}

	void setSpeed(float speed) {
		this.fallbackSpeed = speed;
	}

	/**
	 * Synchronizes wave phase, surface geometry, solar direction, and water optical properties from
	 * the active {@link AtmosphereWaterFilter}.
	 */
	void syncWithWater(AtmosphereWaterFilter water) {
		if (water == null)
			return;
		waterHeight = water.getWaterHeight();
		maxAmplitude = water.getMaxAmplitude();
		waveScale = water.getWaveScale();
		waveTime = water.waveTime();
		externalTimeSynced = true;
		if (water.getWindDirection() != null)
			windDirection.set(water.getWindDirection());
		if (water.getLightDirection() != null && water.getLightDirection().lengthSquared() > 1e-6f)
			lightDirection.set(water.getLightDirection()).normalizeLocal();
		if (water.getLightColor() != null)
			lightColor.set(water.getLightColor());
		if (water.getWaterColor() != null)
			waterColor.set(water.getWaterColor());
		if (water.getDeepWaterColor() != null)
			deepWaterColor.set(water.getDeepWaterColor());
		if (water.getColorExtinction() != null)
			colorExtinction.set(water.getColorExtinction());
		waterTransparency = water.getWaterTransparency();
		underWaterFogDistance = water.getUnderWaterFogDistance();
		if (water.getHeightTexture() != null)
			customHeightMap = water.getHeightTexture();
		OceanSpectrumSynthesizer synth = water.oceanSpectrum();
		waveCascade0 = synth.cascadeTexture(0);
		waveCascade1 = synth.cascadeTexture(1);
		waveCascade2 = synth.cascadeTexture(2);
		cascadePatchSizes.set(synth.patchSizes());
		applyParameters();
	}

	/**
	 * Encodes the world's {@link TerrainMap} into a compact bilinear height texture so islands and
	 * steep underwater ridges occlude refracted sunbeams along their lee slopes.
	 */
	void setTerrain(TerrainMap terrain) {
		if (terrainTexture != null) {
			if (terrainTexture.getImage() != null)
				terrainTexture.getImage().dispose();
			terrainTexture = null;
		}
		if (terrain == null) {
			if (rayMaterial != null)
				rayMaterial.clearParam("TerrainHeightMap");
			return;
		}
		double worldW = Math.max(1.0, terrain.worldWidth());
		double worldH = Math.max(1.0, terrain.worldHeight());
		double originX = terrain.getOriginX();
		double originY = terrain.getOriginY();
		// Sim Y runs south-to-north; jME Z = -simY runs north-to-south: [-originY - worldH, -originY].
		double minZ = -(originY + worldH);
		terrainBounds.set((float) originX, (float) minZ, (float) (1.0 / worldW), (float) (1.0 / worldH));

		ByteBuffer pixels = BufferUtils.createByteBuffer(TERRAIN_MAP_SIZE * TERRAIN_MAP_SIZE * 3);
		for (int ty = 0; ty < TERRAIN_MAP_SIZE; ty++) {
			double v = (ty + 0.5) / TERRAIN_MAP_SIZE;
			double worldZ = minZ + v * worldH;
			double simY = -worldZ;
			for (int tx = 0; tx < TERRAIN_MAP_SIZE; tx++) {
				double u = (tx + 0.5) / TERRAIN_MAP_SIZE;
				double simX = originX + u * worldW;
				float elev = (float) terrain.elevationAt(simX, simY);
				float normalized = FastMath.clamp((elev - TERRAIN_MIN_ELEV) / TERRAIN_ELEV_SPAN, 0f, 1f);
				byte encoded = (byte) Math.round(normalized * 255f);
				pixels.put(encoded).put(encoded).put(encoded);
			}
		}
		pixels.flip();
		Image image = new Image(Image.Format.RGB8, TERRAIN_MAP_SIZE, TERRAIN_MAP_SIZE, pixels, ColorSpace.Linear);
		terrainTexture = new Texture2D(image);
		terrainTexture.setName("GodRaysTerrainHeight");
		terrainTexture.setWrap(Texture.WrapMode.EdgeClamp);
		terrainTexture.setMagFilter(Texture.MagFilter.Bilinear);
		terrainTexture.setMinFilter(Texture.MinFilter.BilinearNoMipMaps);
		if (rayMaterial != null) {
			rayMaterial.setTexture("TerrainHeightMap", terrainTexture);
			rayMaterial.setVector4("TerrainBounds", terrainBounds);
		}
	}

	/**
	 * Updates nearby submarine and surface-ship hull capsules so vessels overhead cast soft
	 * volumetric shadow lanes into the sunlit water beneath their keels.
	 */
	void updateHullOccluders(
		Collection<SubmarineSnapshot> snapshots, Map<Integer, Node> subNodes, Vector3f cameraPosition) {
		hullCount = 0;
		if (snapshots == null || snapshots.isEmpty() || cameraPosition == null) {
			pushHullUniforms();
			return;
		}
		float minSunY = waterHeight - MAX_SUNLIT_DEPTH;
		float maxDistSq = MAX_HULL_SHADOW_RANGE * MAX_HULL_SHADOW_RANGE;

		for (SubmarineSnapshot snap : snapshots) {
			if (hullCount >= MAX_HULL_OCCLUDERS)
				break;
			Node node = subNodes != null ? subNodes.get(snap.id()) : null;
			HullGeometry.Envelope env = HullGeometry.envelope(snap);
			if (node != null) {
				Quaternion rot = node.getLocalRotation();
				// OBJ local coordinates: X across, Y aft, Z up.
				scratchCenter.set(0f, (float) -env.forwardOffset(), (float) env.upOffset());
				rot.multLocal(scratchCenter).addLocal(node.getLocalTranslation());
				scratchAxis.set(0f, 1f, 0f);
				rot.multLocal(scratchAxis).normalizeLocal();
			} else {
				var p = snap.pose();
				var pos = p.position();
				double sinH = Math.sin(p.heading()), cosH = Math.cos(p.heading());
				double sinP = Math.sin(p.pitch()), cosP = Math.cos(p.pitch());
				scratchAxis.set((float) (-sinH * cosP), (float) -sinP, (float) (cosH * cosP)).normalizeLocal();
				scratchCenter.set((float) pos.x(), (float) (pos.z() + env.upOffset()), (float) -pos.y());
			}
			if (scratchCenter.y < minSunY)
				continue;
			if (scratchCenter.distanceSquared(cameraPosition) > maxDistSq)
				continue;

			float radius = (float) (0.5 * (env.semiBeam() + env.semiHeight()));
			float segHalfLen = Math.max(1f, (float) env.semiLength() - radius * 0.7f);
			hullCenters[hullCount].set(scratchCenter.x, scratchCenter.y, scratchCenter.z, segHalfLen);
			hullAxes[hullCount].set(scratchAxis.x, scratchAxis.y, scratchAxis.z, radius);
			hullCount++;
		}
		pushHullUniforms();
	}

	/**
	 * Directly sets a single capsule occluder (useful for deterministic offscreen render checks).
	 */
	void setSingleHullOccluder(Vector3f worldCenter, Vector3f unitAxis, float segmentHalfLength, float radius) {
		if (worldCenter == null || unitAxis == null) {
			hullCount = 0;
		} else {
			hullCount = 1;
			hullCenters[0].set(worldCenter.x, worldCenter.y, worldCenter.z, segmentHalfLength);
			scratchAxis.set(unitAxis).normalizeLocal();
			hullAxes[0].set(scratchAxis.x, scratchAxis.y, scratchAxis.z, radius);
		}
		pushHullUniforms();
	}

	private void pushHullUniforms() {
		if (rayMaterial == null)
			return;
		rayMaterial.setInt("HullCount", hullCount);
		if (hullCount > 0) {
			rayMaterial.setParam("HullCenters", VarType.Vector4Array, hullCenters);
			rayMaterial.setParam("HullAxes", VarType.Vector4Array, hullAxes);
		} else {
			rayMaterial.clearParam("HullCenters");
			rayMaterial.clearParam("HullAxes");
		}
	}

	Texture2D terrainTexture() {
		return terrainTexture;
	}

	Vector4f terrainBounds() {
		return terrainBounds;
	}

	int hullCount() {
		return hullCount;
	}

	Vector4f[] hullCenters() {
		return hullCenters;
	}

	Vector4f[] hullAxes() {
		return hullAxes;
	}

	@Override
	protected void initFilter(AssetManager assets, RenderManager renderManager, ViewPort vp, int w, int h) {
		this.viewPort = vp;
		int halfW = Math.max(1, w / 2);
		int halfH = Math.max(1, h / 2);

		if (defaultHeightMap == null) {
			defaultHeightMap = (Texture2D) assets.loadTexture("Common/MatDefs/Water/Textures/heightmap.jpg");
			defaultHeightMap.setWrap(Texture.WrapMode.Repeat);
		}

		rayMaterial = new Material(assets, RAY_MATERIAL_DEF);
		rayMaterial.setTexture("WaveLensMap", waveLensTexture());
		applyParameters();
		if (terrainTexture != null) {
			rayMaterial.setTexture("TerrainHeightMap", terrainTexture);
			rayMaterial.setVector4("TerrainBounds", terrainBounds);
		}
		pushHullUniforms();

		Renderer renderer = renderManager.getRenderer();
		var caps = renderer.getCaps();
		boolean floatTarget = caps.contains(Caps.FloatColorBuffer) || caps.contains(Caps.OpenGL30)
				|| caps.contains(Caps.OpenGL32);
		Image.Format passFormat = floatTarget ? Image.Format.RGBA16F : Image.Format.RGBA8;

		rayPass = new Pass("UnderwaterGodRaysRaymarch") {
			@Override
			public boolean requiresDepthAsTexture() {
				return true;
			}
		};
		rayPass.init(renderer, halfW, halfH, passFormat, Image.Format.Depth, 1, rayMaterial);
		Texture2D rayTex = rayPass.getRenderedTexture();
		rayTex.setMagFilter(Texture.MagFilter.Bilinear);
		rayTex.setMinFilter(Texture.MinFilter.BilinearNoMipMaps);
		rayTex.setWrap(Texture.WrapMode.EdgeClamp);

		postRenderPasses = new ArrayList<>(1);
		postRenderPasses.add(rayPass);

		material = new Material(assets, COMPOSITE_MATERIAL_DEF);
		material.setTexture("GodRaysMap", rayTex);
		material.setVector2("HalfTexelSize", new Vector2f(1f / halfW, 1f / halfH));
		updateCameraUniforms();
	}

	private void applyParameters() {
		if (rayMaterial == null)
			return;
		Texture2D heightMap = customHeightMap != null ? customHeightMap : defaultHeightMap;
		if (heightMap != null)
			rayMaterial.setTexture("HeightMap", heightMap);
		if (waveCascade0 != null && waveCascade1 != null && waveCascade2 != null) {
			rayMaterial.setTexture("WaveCascade0", waveCascade0);
			rayMaterial.setTexture("WaveCascade1", waveCascade1);
			rayMaterial.setTexture("WaveCascade2", waveCascade2);
			rayMaterial.setVector3("CascadePatchSizes", cascadePatchSizes);
		}
		rayMaterial.setFloat("Time", waveTime);
		rayMaterial.setFloat("WaterHeight", waterHeight);
		rayMaterial.setFloat("MaxAmplitude", maxAmplitude);
		rayMaterial.setFloat("WaveScale", waveScale);
		rayMaterial.setVector2("WindDirection", windDirection);
		rayMaterial.setVector3("LightDir", lightDirection);
		rayMaterial.setColor("LightColor", lightColor);
		rayMaterial.setColor("WaterColor", waterColor);
		rayMaterial.setColor("DeepWaterColor", deepWaterColor);
		rayMaterial.setVector3("ColorExtinction", colorExtinction);
		rayMaterial.setFloat("WaterTransparency", waterTransparency);
		rayMaterial.setFloat("UnderWaterFogDistance", underWaterFogDistance);
		rayMaterial.setFloat("Intensity", intensity);
	}

	private void updateCameraUniforms() {
		if (viewPort == null)
			return;
		Camera cam = viewPort.getCamera();
		if (cam == null)
			return;
		Vector3f camPos = cam.getLocation();
		if (rayMaterial != null)
			rayMaterial.setVector3("CameraPosition", camPos);
		if (material != null)
			material.setVector3("CameraPosition", camPos);
	}

	@Override
	protected void preFrame(float tpf) {
		if (!externalTimeSynced) {
			waveTime += tpf * fallbackSpeed;
			if (rayMaterial != null)
				rayMaterial.setFloat("Time", waveTime);
		}
		externalTimeSynced = false;
		updateCameraUniforms();
	}

	@Override
	protected Material getMaterial() {
		return material;
	}

	Material rayMaterial() {
		return rayMaterial;
	}

	Pass rayPass() {
		return rayPass;
	}

	@Override
	protected void cleanUpFilter(Renderer r) {
		if (rayPass != null) {
			rayPass.cleanup(r);
			rayPass = null;
		}
	}

	/**
	 * Generates a seamlessly periodic 512x512 3-band optical caustic texture by refracting dense
	 * solar rays through three multi-directional periodic ocean wave heightfields (R = fine chop, G
	 * = wind-wave curtains, B = long ocean swells) and bilinearly splatting them at their focal
	 * depths. Cached once in linear light with trilinear mipmaps.
	 */
	static synchronized Texture2D waveLensTexture() {
		if (sharedWaveLens != null)
			return sharedWaveLens;

		int n = WAVE_LENS_SIZE;
		// Periodic wave spectra: {kx, ky, amplitudeMilli, phaseMilli}
		int[][] fineModes = {{3, 1, 95, 410}, {2, -4, 88, 1720}, {5, 2, 72, 2910}, {-4, 4, 68, 830}, {6, -1, 58, 4210},
				{1, 6, 55, 5130}, {7, 3, 44, 1180}, {-5, -6, 41, 3690}, {8, -3, 35, 2440}, {3, -8, 33, 5810},
				{9, 2, 27, 940}, {-7, 6, 26, 4670}};
		int[][] midModes = {{2, 0, 145, 620}, {2, 1, 132, 2140}, {3, -1, 118, 3880}, {1, -3, 104, 1290},
				{4, 1, 86, 4950}, {-3, -2, 82, 2710}, {4, -2, 68, 5510}, {2, 4, 64, 330}, {5, 1, 52, 4120},
				{-4, 3, 48, 1890}, {6, -1, 38, 3260}, {1, -5, 36, 5990}};
		int[][] swellModes = {{1, 0, 210, 910}, {1, 1, 185, 2640}, {2, -1, 150, 4420}, {0, 2, 125, 1510},
				{2, 1, 105, 5230}, {-1, 2, 95, 3380}, {3, 0, 74, 770}, {2, -2, 66, 4790}, {3, 1, 52, 2050},
				{-2, -3, 44, 5710}};

		float[] rBand = bakeRefractedCausticBand(n, fineModes, 1.38f);
		float[] gBand = bakeRefractedCausticBand(n, midModes, 1.26f);
		float[] bBand = bakeRefractedCausticBand(n, swellModes, 1.12f);

		ByteBuffer pixels = BufferUtils.createByteBuffer(n * n * 3);
		for (int i = 0; i < n * n; i++) {
			pixels.put(encodeCausticByte(rBand[i]));
			pixels.put(encodeCausticByte(gBand[i]));
			pixels.put(encodeCausticByte(bBand[i]));
		}
		pixels.flip();

		Image image = new Image(Image.Format.RGB8, n, n, pixels, ColorSpace.Linear);
		MipMapGenerator.generateMipMaps(image);
		sharedWaveLens = new Texture2D(image);
		sharedWaveLens.setName("UnderwaterWaveLens");
		sharedWaveLens.setWrap(Texture.WrapMode.Repeat);
		sharedWaveLens.setMagFilter(Texture.MagFilter.Bilinear);
		sharedWaveLens.setMinFilter(Texture.MinFilter.Trilinear);
		sharedWaveLens.setAnisotropicFilter(4);
		return sharedWaveLens;
	}

	private static byte encodeCausticByte(float irradiance) {
		// Mean splatted irradiance is 1.0. Compress extreme cusp spikes smoothly while preserving
		// deep contrast between calm troughs (< 0.55 -> near 0) and focused crests (> 1.4 -> bright).
		float lifted = Math.max(0f, irradiance - 0.52f);
		float mapped = (lifted * 0.92f) / (1f + lifted * 0.72f);
		return (byte) Math.round(FastMath.clamp(mapped, 0f, 1f) * 255f);
	}

	private static float[] bakeRefractedCausticBand(int n, int[][] modes, float cuspAlpha) {
		float[] height = new float[n * n];
		double twoPiOverN = (2.0 * Math.PI) / n;
		float[] cosX = new float[n];
		float[] sinX = new float[n];
		float[] cosY = new float[n];
		float[] sinY = new float[n];

		for (int[] mode : modes) {
			int kx = mode[0];
			int ky = mode[1];
			float amp = mode[2] * 0.001f;
			double phase = mode[3] * 0.001;
			for (int i = 0; i < n; i++) {
				double ax = twoPiOverN * kx * i + phase;
				cosX[i] = (float) Math.cos(ax);
				sinX[i] = (float) Math.sin(ax);
				double ay = twoPiOverN * ky * i;
				cosY[i] = (float) Math.cos(ay);
				sinY[i] = (float) Math.sin(ay);
			}
			for (int y = 0; y < n; y++) {
				float cy = cosY[y];
				float sy = sinY[y];
				int row = y * n;
				for (int x = 0; x < n; x++) {
					height[row + x] += amp * (cosX[x] * cy - sinX[x] * sy);
				}
			}
		}

		// Find peak wave-crest focusing curvature (largest positive principal curvature of -h) so
		// cuspAlpha = 1.0 corresponds to exact optical caustic birth regardless of grid size.
		float maxPrincipalCurvature = 1e-5f;
		for (int y = 0; y < n; y++) {
			int ym = ((y - 1) & (n - 1)) * n;
			int yc = y * n;
			int yp = ((y + 1) & (n - 1)) * n;
			for (int x = 0; x < n; x++) {
				int xm = (x - 1) & (n - 1);
				int xp = (x + 1) & (n - 1);
				float center = height[yc + x];
				float hxx = height[yc + xp] - 2f * center + height[yc + xm];
				float hyy = height[yp + x] - 2f * center + height[ym + x];
				float hxy = 0.25f * (height[yp + xp] - height[yp + xm] - height[ym + xp] + height[ym + xm]);
				float trace = -(hxx + hyy);
				float diff = hxx - hyy;
				float disc = (float) Math.sqrt(0.25f * diff * diff + hxy * hxy);
				float kMax = 0.5f * trace + disc;
				if (kMax > maxPrincipalCurvature)
					maxPrincipalCurvature = kMax;
			}
		}

		// Central-difference slopes on the periodic torus, then 2x2 sub-texel Snell ray splatting.
		float[] accum = new float[n * n];
		float rayWeight = 0.25f;
		float scale = cuspAlpha / maxPrincipalCurvature;
		for (int y = 0; y < n; y++) {
			int ym = ((y - 1) & (n - 1)) * n;
			int yc = y * n;
			int yp = ((y + 1) & (n - 1)) * n;
			for (int x = 0; x < n; x++) {
				int xm = (x - 1) & (n - 1);
				int xp = (x + 1) & (n - 1);
				float dhdx = 0.5f * (height[yc + xp] - height[yc + xm]);
				float dhdy = 0.5f * (height[yp + x] - height[ym + x]);

				// Neighbor slopes for sub-texel bilinear interpolation across the 2x2 sub-rays.
				int xp2 = (x + 2) & (n - 1);
				int yp2 = ((y + 2) & (n - 1)) * n;
				float dhdxNextX = 0.5f * (height[yc + xp2] - height[yc + x]);
				float dhdyNextY = 0.5f * (height[yp2 + x] - height[yc + x]);

				for (int sy = 0; sy < 2; sy++) {
					float fySub = sy * 0.5f;
					float gradY = dhdy + (dhdyNextY - dhdy) * fySub;
					for (int sx = 0; sx < 2; sx++) {
						float fxSub = sx * 0.5f;
						float gradX = dhdx + (dhdxNextX - dhdx) * fxSub;
						float rx = x + fxSub - scale * gradX;
						float ry = y + fySub - scale * gradY;
						int ix = (int) Math.floor(rx);
						int iy = (int) Math.floor(ry);
						float wx = rx - ix;
						float wy = ry - iy;
						int ix0 = ix & (n - 1);
						int ix1 = (ix + 1) & (n - 1);
						int iy0 = (iy & (n - 1)) * n;
						int iy1 = ((iy + 1) & (n - 1)) * n;

						accum[iy0 + ix0] += rayWeight * (1f - wx) * (1f - wy);
						accum[iy0 + ix1] += rayWeight * wx * (1f - wy);
						accum[iy1 + ix0] += rayWeight * (1f - wx) * wy;
						accum[iy1 + ix1] += rayWeight * wx * wy;
					}
				}
			}
		}

		// Separable 3-tap [1, 2, 1]/4 periodic filter removes sub-texel splat grid grain.
		float[] temp = new float[n * n];
		for (int y = 0; y < n; y++) {
			int row = y * n;
			for (int x = 0; x < n; x++) {
				temp[row + x] = 0.25f * accum[row + ((x - 1) & (n - 1))] + 0.5f * accum[row + x]
						+ 0.25f * accum[row + ((x + 1) & (n - 1))];
			}
		}
		for (int y = 0; y < n; y++) {
			int ym = ((y - 1) & (n - 1)) * n;
			int yc = y * n;
			int yp = ((y + 1) & (n - 1)) * n;
			for (int x = 0; x < n; x++) {
				accum[yc + x] = 0.25f * temp[ym + x] + 0.5f * temp[yc + x] + 0.25f * temp[yp + x];
			}
		}
		return accum;
	}
}
