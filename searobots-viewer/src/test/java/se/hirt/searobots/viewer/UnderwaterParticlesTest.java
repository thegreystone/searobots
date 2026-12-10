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

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import com.jme3.asset.DesktopAssetManager;
import com.jme3.material.RenderState;
import com.jme3.math.Vector3f;
import com.jme3.post.filters.FogFilter;
import com.jme3.renderer.queue.RenderQueue;
import com.jme3.scene.Node;
import com.jme3.scene.Spatial;
import com.jme3.system.JmeSystem;

import se.hirt.searobots.api.TerrainMap;

class UnderwaterParticlesTest {

	@Test
	void buildsStaticTranslucentLatticeWithoutGlowPassDuplication() {
		DesktopAssetManager assets = new DesktopAssetManager(JmeSystem.getPlatformAssetConfigURL());
		UnderwaterParticles particles = new UnderwaterParticles(assets);

		int expectedQuads = UnderwaterParticles.MOTE_COUNT + UnderwaterParticles.PLUNGE_BUBBLE_COUNT;
		assertEquals(expectedQuads * 4, particles.geometry().getMesh().getVertexCount());
		assertEquals(expectedQuads * 2, particles.geometry().getMesh().getTriangleCount());
		assertEquals(RenderQueue.Bucket.Translucent, particles.geometry().getQueueBucket());
		assertEquals(RenderQueue.ShadowMode.Off, particles.geometry().getShadowMode());
		assertEquals(RenderState.BlendMode.AlphaAdditive,
				particles.material().getAdditionalRenderState().getBlendMode());
		assertTrue(particles.material().getAdditionalRenderState().isDepthTest());
		assertFalse(particles.material().getAdditionalRenderState().isDepthWrite());
		assertFalse(SelectiveBloomFilter.contributesToGlow(particles.geometry()),
				"Motes must not duplicate draw calls in SelectiveBloomFilter's object glow pass");
	}

	@Test
	void cullsAboveWaterAndTriggersPlungeRushOnlyOnContinuousSurfaceDives() {
		DesktopAssetManager assets = new DesktopAssetManager(JmeSystem.getPlatformAssetConfigURL());
		UnderwaterParticles particles = new UnderwaterParticles(assets);
		AtmosphereWaterFilter water = new AtmosphereWaterFilter(new Node("refl"), new Vector3f(0f, -1f, 0f));
		water.setWaterHeight(0f);
		water.setMaxAmplitude(0.45f);
		FogFilter fog = new FogFilter();
		UnderwaterGodRaysFilter godRays = new UnderwaterGodRaysFilter();
		TerrainMap terrain = new TerrainMap(new double[] {-60, -20, 15, 30}, 2, 2, -100, -100, 100);
		godRays.setTerrain(terrain);
		godRays.setSingleHullOccluder(new Vector3f(5f, -12f, 0f), Vector3f.UNIT_Z, 24f, 4f);

		// Above wave crests: culled completely.
		particles.update(0.016f, new Vector3f(10f, 3.0f, -8f), water, fog, godRays, true);
		assertEquals(Spatial.CullHint.Always, particles.geometry().getCullHint());
		assertEquals(0f, particles.plungeProgress(), 1e-6f);

		// Continuous dive across z = 0 triggers the surface-plunge bubble rush and enables motes.
		particles.update(0.016f, new Vector3f(10f, -0.4f, -8f), water, fog, godRays, true);
		assertEquals(Spatial.CullHint.Never, particles.geometry().getCullHint());
		assertTrue(particles.plungeProgress() > 0.9f, "Continuous surface dive should start plunge bubble rush");
		assertSame(water.oceanSpectrum().cascadeTexture(0),
				particles.material().getTextureParam("WaveCascade0").getTextureValue());
		assertSame(godRays.terrainTexture(),
				particles.material().getTextureParam("TerrainHeightMap").getTextureValue());
		assertEquals(1, (Integer) particles.material().getParam("HullCount").getValue());

		// Plunge rush decays smoothly to 0 within ~0.8 s.
		particles.update(0.9f, new Vector3f(10f, -12f, -8f), water, fog, godRays, true);
		assertEquals(0f, particles.plungeProgress(), 1e-6f);

		// Hard camera cut from +120 m aerial straight to -90 m deep water must NOT trigger surface splash.
		particles.update(0.016f, new Vector3f(0f, 120f, 0f), water, fog, godRays, true);
		particles.update(0.016f, new Vector3f(0f, -90f, 0f), water, fog, godRays, true);
		assertEquals(0f, particles.plungeProgress(), 1e-6f);

		// Disabling hides geometry and clearing occluders unbinds them.
		godRays.setTerrain(null);
		godRays.setSingleHullOccluder(null, null, 0f, 0f);
		particles.update(0.016f, new Vector3f(0f, -20f, 0f), water, fog, godRays, true);
		assertNull(particles.material().getParam("TerrainHeightMap"));
		assertEquals(0, (Integer) particles.material().getParam("HullCount").getValue());

		particles.update(0.016f, new Vector3f(0f, -20f, 0f), water, fog, godRays, false);
		assertEquals(Spatial.CullHint.Always, particles.geometry().getCullHint());
	}
}
