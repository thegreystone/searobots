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

import java.awt.Color;
import java.io.IOException;
import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.charset.StandardCharsets;
import java.util.EnumSet;
import java.util.List;
import java.util.Map;

import com.jme3.asset.DesktopAssetManager;
import com.jme3.material.Material;
import com.jme3.math.ColorRGBA;
import com.jme3.math.Vector2f;
import com.jme3.math.Vector3f;
import com.jme3.post.FilterPostProcessor;
import com.jme3.renderer.Camera;
import com.jme3.renderer.Caps;
import com.jme3.renderer.RenderManager;
import com.jme3.renderer.ViewPort;
import com.jme3.scene.Node;
import com.jme3.system.JmeSystem;
import com.jme3.system.NullRenderer;
import com.jme3.texture.Image;
import com.jme3.texture.Texture;
import com.jme3.texture.Texture2D;
import com.jme3.texture.image.ColorSpace;
import org.junit.jupiter.api.Test;
import se.hirt.searobots.api.Pose;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.Vec3;
import se.hirt.searobots.api.Velocity;
import se.hirt.searobots.engine.SubmarineSnapshot;

import static org.junit.jupiter.api.Assertions.*;

class UnderwaterGodRaysFilterTest {

	@Test
	void generatesPeriodicThreeBandOpticalWaveLensTextureInLinearSpace() {
		Texture2D tex = UnderwaterGodRaysFilter.waveLensTexture();
		assertSame(tex, UnderwaterGodRaysFilter.waveLensTexture(), "Wave lens texture must be cached");
		assertEquals(Texture.WrapMode.Repeat, tex.getWrap(Texture.WrapAxis.S));
		assertEquals(Texture.WrapMode.Repeat, tex.getWrap(Texture.WrapAxis.T));

		Image img = tex.getImage();
		assertEquals(UnderwaterGodRaysFilter.WAVE_LENS_SIZE, img.getWidth());
		assertEquals(UnderwaterGodRaysFilter.WAVE_LENS_SIZE, img.getHeight());
		assertEquals(ColorSpace.Linear, img.getColorSpace());
		assertNotNull(img.getMipMapSizes(), "Wave lens texture must have mipmaps for distant sampling");
		assertTrue(img.getMipMapSizes().length > 1, "Wave lens texture must have multiple mip levels");

		ByteBuffer data = img.getData(0);
		int n = img.getWidth();
		int[] minChan = {255, 255, 255};
		int[] maxChan = {0, 0, 0};
		for (int i = 0; i < n * n; i++) {
			for (int c = 0; c < 3; c++) {
				int v = data.get(i * 3 + c) & 0xff;
				minChan[c] = Math.min(minChan[c], v);
				maxChan[c] = Math.max(maxChan[c], v);
			}
		}
		for (int c = 0; c < 3; c++) {
			assertTrue(minChan[c] <= 20, "Band " + c + " must retain calm dark troughs, got min=" + minChan[c]);
			assertTrue(maxChan[c] >= 190, "Band " + c + " must form bright focused cusps, got max=" + maxChan[c]);
		}

		// Verify periodic wrap continuity between opposite borders (x = 0 vs x = n - 1, y = 0 vs y = n - 1).
		double maxSeamStepX = 0;
		double maxSeamStepY = 0;
		for (int i = 0; i < n; i++) {
			int left = data.get((i * n) * 3 + 1) & 0xff;
			int right = data.get((i * n + (n - 1)) * 3 + 1) & 0xff;
			maxSeamStepX = Math.max(maxSeamStepX, Math.abs(left - right));

			int bottom = data.get(i * 3 + 1) & 0xff;
			int top = data.get(((n - 1) * n + i) * 3 + 1) & 0xff;
			maxSeamStepY = Math.max(maxSeamStepY, Math.abs(bottom - top));
		}
		assertTrue(maxSeamStepX < 45, "X wrap seam must stay smooth, max delta=" + maxSeamStepX);
		assertTrue(maxSeamStepY < 45, "Y wrap seam must stay smooth, max delta=" + maxSeamStepY);
	}

	@Test
	void initializesHalfResPassResizesAndSupportsFallbackWithoutFloatFramebuffers() {
		assertFilterLifecycle(EnumSet.of(Caps.OpenGL32, Caps.FloatColorBuffer), Image.Format.RGBA16F);
		assertFilterLifecycle(EnumSet.noneOf(Caps.class), Image.Format.RGBA8);
	}

	private static void assertFilterLifecycle(EnumSet<Caps> caps, Image.Format expectedPassFormat) {
		NullRenderer renderer = new NullRenderer();
		renderer.getCaps().clear();
		renderer.getCaps().addAll(caps);
		renderer.initialize();

		DesktopAssetManager assets = new DesktopAssetManager(JmeSystem.getPlatformAssetConfigURL());
		FilterPostProcessor fpp = SubmarineScene3D.createFilterPostProcessor(assets, renderer, 4);
		UnderwaterGodRaysFilter filter = new UnderwaterGodRaysFilter();
		filter.setIntensity(1.35f);
		fpp.addFilter(filter);

		ViewPort vp = new ViewPort("godrays-test", new Camera(1280, 720));
		RenderManager rm = new RenderManager(renderer);
		fpp.initialize(rm, vp);
		try {
			assertNotNull(filter.rayPass());
			assertTrue(filter.rayPass().requiresDepthAsTexture());
			Texture2D halfTex = filter.rayPass().getRenderedTexture();
			assertEquals(640, halfTex.getImage().getWidth());
			assertEquals(360, halfTex.getImage().getHeight());
			assertEquals(expectedPassFormat, halfTex.getImage().getFormat());
			assertEquals(1.35f, (Float) filter.rayMaterial().getParam("Intensity").getValue(), 1e-6f);

			fpp.reshape(vp, 1920, 1080);
			Texture2D resizedTex = filter.rayPass().getRenderedTexture();
			assertEquals(960, resizedTex.getImage().getWidth());
			assertEquals(540, resizedTex.getImage().getHeight());
			assertEquals(new Vector2f(1f / 960f, 1f / 540f), filter.getMaterial().getParam("HalfTexelSize").getValue());
		} finally {
			fpp.cleanup();
		}
	}

	@Test
	void syncsOpticalParametersAndWaveTimeWithAtmosphereWaterFilter() {
		NullRenderer renderer = new NullRenderer();
		renderer.getCaps().add(Caps.OpenGL32);
		renderer.initialize();
		DesktopAssetManager assets = new DesktopAssetManager(JmeSystem.getPlatformAssetConfigURL());

		Node scene = new Node("scene");
		AtmosphereWaterFilter water = new AtmosphereWaterFilter(scene, new Vector3f(0f, -1f, 0f));
		water.setWaterHeight(1.5f);
		water.setWaveScale(0.008f);
		water.setMaxAmplitude(0.6f);
		water.setWaterTransparency(0.22f);
		water.setUnderWaterFogDistance(410f);
		water.setColorExtinction(new Vector3f(7f, 19f, 29f));
		water.setLightDirection(new Vector3f(-0.3f, -0.9f, 0.2f).normalizeLocal());
		water.setLightColor(new ColorRGBA(1.4f, 1.2f, 0.9f, 1f));

		UnderwaterGodRaysFilter godRays = new UnderwaterGodRaysFilter();
		FilterPostProcessor fpp = SubmarineScene3D.createFilterPostProcessor(assets, renderer, 1);
		fpp.addFilter(water);
		fpp.addFilter(godRays);
		ViewPort vp = new ViewPort("sync-test", new Camera(800, 600));
		vp.attachScene(scene);
		fpp.initialize(new RenderManager(renderer), vp);
		try {
			water.getMaterial().setFloat("Time", 12.75f);
			godRays.syncWithWater(water);

			Material mat = godRays.rayMaterial();
			assertEquals(12.75f, (Float) mat.getParam("Time").getValue(), 1e-5f);
			assertEquals(1.5f, (Float) mat.getParam("WaterHeight").getValue(), 1e-5f);
			assertEquals(0.008f, (Float) mat.getParam("WaveScale").getValue(), 1e-6f);
			assertEquals(0.6f, (Float) mat.getParam("MaxAmplitude").getValue(), 1e-5f);
			assertEquals(0.22f, (Float) mat.getParam("WaterTransparency").getValue(), 1e-5f);
			assertEquals(410f, (Float) mat.getParam("UnderWaterFogDistance").getValue(), 1e-5f);
			assertEquals(new Vector3f(7f, 19f, 29f), mat.getParam("ColorExtinction").getValue());
			assertSame(water.oceanSpectrum().cascadeTexture(0), mat.getTextureParam("WaveCascade0").getTextureValue());
			assertSame(water.oceanSpectrum().cascadeTexture(1), mat.getTextureParam("WaveCascade1").getTextureValue());
			assertSame(water.oceanSpectrum().cascadeTexture(2), mat.getTextureParam("WaveCascade2").getTextureValue());
			assertEquals(water.oceanSpectrum().patchSizes(), mat.getParam("CascadePatchSizes").getValue());
		} finally {
			fpp.cleanup();
		}
	}

	@Test
	void encodesTerrainElevationAndFiltersNearbySubmergedHullOccluders() throws IOException {
		NullRenderer renderer = new NullRenderer();
		renderer.getCaps().add(Caps.OpenGL32);
		renderer.initialize();
		DesktopAssetManager assets = new DesktopAssetManager(JmeSystem.getPlatformAssetConfigURL());

		UnderwaterGodRaysFilter godRays = new UnderwaterGodRaysFilter();
		FilterPostProcessor fpp = SubmarineScene3D.createFilterPostProcessor(assets, renderer, 1);
		fpp.addFilter(godRays);
		ViewPort vp = new ViewPort("occluder-test", new Camera(640, 480));
		fpp.initialize(new RenderManager(renderer), vp);
		try {
			// Island in the north (simY > 0 -> jME Z < 0), deep abyss in the south (simY < 0 -> jME Z > 0).
			double[] elev = {-190, -190, -190, -50, -50, -50, 45, 45, 45};
			TerrainMap terrain = new TerrainMap(elev, 3, 3, -100, -100, 100);
			godRays.setTerrain(terrain);
			Texture2D terrainTex = (Texture2D) godRays.rayMaterial().getTextureParam("TerrainHeightMap")
					.getTextureValue();
			assertNotNull(terrainTex);
			ByteBuffer buf = terrainTex.getImage().getData(0);
			int size = UnderwaterGodRaysFilter.TERRAIN_MAP_SIZE;
			// ty = 10 -> low worldZ (minZ = -100, simY = +100 -> northern island row, elev = +45m)
			int northByte = buf.get((10 * size + size / 2) * 3) & 0xff;
			// ty = size - 10 -> high worldZ (maxZ = +100, simY = -100 -> southern deep row, elev = -190m)
			int southByte = buf.get(((size - 10) * size + size / 2) * 3) & 0xff;
			assertTrue(northByte > 200, "Island elevation (+45m) must encode high, got " + northByte);
			assertTrue(southByte < 20, "Deep seabed (-190m) must encode low, got " + southByte);

			godRays.setTerrain(null);
			assertNull(godRays.rayMaterial().getParam("TerrainHeightMap"));

			// Nearby shallow sub + nearby surface ship kept; distant (> 360m) and abyssal (< -265m) culled.
			var nearSub = snapshot(1, 20, -15, -25, false);
			var nearShip = snapshot(2, -30, 10, 0, true);
			var farSub = snapshot(3, 600, 0, -25, false);
			var deepSub = snapshot(4, 10, 0, -310, false);
			godRays.updateHullOccluders(List.of(nearSub, nearShip, farSub, deepSub), Map.of(),
					new Vector3f(0f, -20f, 0f));
			assertEquals(2, (Integer) godRays.rayMaterial().getParam("HullCount").getValue());
			assertNotNull(godRays.rayMaterial().getParam("HullCenters"));
			assertNotNull(godRays.rayMaterial().getParam("HullAxes"));

			godRays.updateHullOccluders(List.of(), Map.of(), new Vector3f(0f, -20f, 0f));
			assertEquals(0, (Integer) godRays.rayMaterial().getParam("HullCount").getValue());
			assertNull(godRays.rayMaterial().getParam("HullCenters"));

			String frag = resource("/Shaders/Water/UnderwaterGodRays.frag");
			assertTrue(frag.contains("refract(airLight, vec3(0.0, 1.0, 0.0), 1.0 / 1.333)"));
			String comp = resource("/Shaders/Water/UnderwaterGodRaysComposite.frag");
			assertTrue(comp.contains("fetchTextureSample(m_DepthTexture, texCoord, 0)"),
					"Composite pass must use single-sample depth to avoid MSAA edge averaging");
		} finally {
			fpp.cleanup();
		}
	}

	private static SubmarineSnapshot snapshot(int id, double x, double y, double z, boolean ship) {
		return new SubmarineSnapshot(id, "Sub" + id, "S" + id, new Pose(new Vec3(x, y, z), 0.2, 0, 0), Velocity.ZERO, 0,
				Color.CYAN, false, 100, 0, 0, 0, 0, 0, "", false, 4, List.of(), List.of(), List.of(), null, ship);
	}

	private static String resource(String path) throws IOException {
		try (InputStream in = UnderwaterGodRaysFilterTest.class.getResourceAsStream(path)) {
			assertNotNull(in, path + " must be on the classpath");
			return new String(in.readAllBytes(), StandardCharsets.UTF_8);
		}
	}
}
