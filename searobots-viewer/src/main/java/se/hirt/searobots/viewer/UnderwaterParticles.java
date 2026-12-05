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

import java.util.SplittableRandom;

import com.jme3.asset.AssetManager;
import com.jme3.bounding.BoundingBox;
import com.jme3.material.Material;
import com.jme3.material.RenderState;
import com.jme3.math.ColorRGBA;
import com.jme3.math.Vector2f;
import com.jme3.math.Vector3f;
import com.jme3.post.filters.FogFilter;
import com.jme3.renderer.queue.RenderQueue;
import com.jme3.scene.Geometry;
import com.jme3.scene.Mesh;
import com.jme3.scene.Spatial;
import com.jme3.scene.VertexBuffer;
import com.jme3.shader.VarType;

/**
 * Single-draw-call underwater Tyndall glitter ("marine snow"), near-camera depth-of-field bokeh,
 * and surface-plunge micro-bubble rush.
 * <p>
 * Drawn in the {@link RenderQueue.Bucket#Translucent} bucket at full MSAA resolution after the
 * water and volumetric godray filters. Each 3D mote evaluates the live TMA wave-slope caustic focus
 * and hull/terrain shadows so specks stay invisible in dark shadow lanes and ignite into twinkling
 * glints only inside tight sunbeams.
 */
final class UnderwaterParticles {
	static final String MATERIAL_DEF = "Shaders/Effects/UnderwaterMotes.j3md";
	static final int MOTE_COUNT = 6400;
	static final int PLUNGE_BUBBLE_COUNT = 160;
	private static final float REFERENCE_TRANSPARENCY = 0.16f;
	private static final float PLUNGE_DURATION_SECONDS = 0.78f;

	private final Geometry geometry;
	private final Material material;
	private final Vector3f plungeOrigin = new Vector3f();
	private float plungeProgress;
	private float previousCamY = Float.NaN;

	UnderwaterParticles(AssetManager assets) {
		this.material = new Material(assets, MATERIAL_DEF);
		this.material.setTexture("WaveLensMap", UnderwaterGodRaysFilter.waveLensTexture());
		this.material.setVector2("WindDirection", new Vector2f(0f, -1f));
		this.material.setVector3("LightDir", new Vector3f(-0.4f, -0.8f, 0.3f).normalizeLocal());
		this.material.setColor("LightColor", ColorRGBA.White);
		this.material.setColor("WaterColor", new ColorRGBA(0.025f, 0.17f, 0.28f, 1f));
		this.material.setVector3("PlungeOrigin", plungeOrigin);
		this.material.getAdditionalRenderState().setBlendMode(RenderState.BlendMode.AlphaAdditive);
		this.material.getAdditionalRenderState().setDepthTest(true);
		this.material.getAdditionalRenderState().setDepthWrite(false);
		this.material.getAdditionalRenderState().setFaceCullMode(RenderState.FaceCullMode.Off);

		this.geometry = new Geometry("UnderwaterTyndallMotes", buildQuadLatticeMesh());
		this.geometry.setMaterial(material);
		this.geometry.setQueueBucket(RenderQueue.Bucket.Translucent);
		this.geometry.setShadowMode(RenderQueue.ShadowMode.Off);
		this.geometry.setCullHint(Spatial.CullHint.Always);
	}

	Geometry geometry() {
		return geometry;
	}

	Material material() {
		return material;
	}

	float plungeProgress() {
		return plungeProgress;
	}

	void triggerPlunge(Vector3f entryPoint, float progress) {
		if (entryPoint != null)
			plungeOrigin.set(entryPoint);
		this.plungeProgress = Math.clamp(progress, 0f, 1f);
		material.setVector3("PlungeOrigin", plungeOrigin);
		material.setFloat("PlungeProgress", this.plungeProgress);
	}

	void update(
		float tpf, Vector3f cameraPosition, AtmosphereWaterFilter water, FogFilter fog, UnderwaterGodRaysFilter godRays,
		boolean enabled) {
		if (cameraPosition == null || water == null || !enabled || !water.isEnabled()) {
			geometry.setCullHint(Spatial.CullHint.Always);
			if (cameraPosition != null)
				previousCamY = cameraPosition.y;
			return;
		}

		float waterHeight = water.getWaterHeight();
		float maxAmp = water.getMaxAmplitude();
		float camY = cameraPosition.y;

		// Trigger surface-plunge bubble rush on continuous downward submergence across the surface
		// (ignoring hard camera cuts that jump straight into deep water).
		if (!Float.isNaN(previousCamY) && previousCamY > waterHeight + 0.02f && camY <= waterHeight + 0.02f
				&& camY >= waterHeight - 4.5f && (previousCamY - camY) < 16f) {
			plungeOrigin.set(cameraPosition.x, waterHeight, cameraPosition.z);
			plungeProgress = 1.0f;
		}
		previousCamY = camY;

		if (plungeProgress > 0f && tpf > 0f) {
			plungeProgress = Math.max(0f, plungeProgress - tpf / PLUNGE_DURATION_SECONDS);
		}

		if (camY > waterHeight + maxAmp + 0.35f) {
			geometry.setCullHint(Spatial.CullHint.Always);
			return;
		}

		geometry.setCullHint(Spatial.CullHint.Never);
		material.setFloat("Time", water.waveTime());
		material.setFloat("WaterHeight", waterHeight);
		material.setFloat("MaxAmplitude", maxAmp);
		if (water.getWindDirection() != null)
			material.setVector2("WindDirection", water.getWindDirection());
		if (water.getLightDirection() != null && water.getLightDirection().lengthSquared() > 1e-6f)
			material.setVector3("LightDir", water.getLightDirection());
		if (water.getLightColor() != null)
			material.setColor("LightColor", water.getLightColor());
		if (water.getWaterColor() != null)
			material.setColor("WaterColor", water.getWaterColor());

		float waterDensity = Math.max(0f, water.getWaterTransparency())
				/ (REFERENCE_TRANSPARENCY * Math.max(1f, water.getUnderWaterFogDistance()));
		float fogDensity = fog != null && fog.isEnabled()
				? Math.max(0f, fog.getFogDensity()) / Math.max(1f, fog.getFogDistance()) : 0f;
		material.setFloat("WaterDensity", waterDensity);
		material.setFloat("FogDensity", fogDensity);
		material.setFloat("Intensity", godRays != null ? godRays.getIntensity() : 1f);
		material.setFloat("PlungeProgress", plungeProgress);
		material.setVector3("PlungeOrigin", plungeOrigin);

		OceanSpectrumSynthesizer synth = water.oceanSpectrum();
		material.setTexture("WaveCascade0", synth.cascadeTexture(0));
		material.setTexture("WaveCascade1", synth.cascadeTexture(1));
		material.setVector3("CascadePatchSizes", synth.patchSizes());

		if (godRays != null && godRays.terrainTexture() != null) {
			material.setTexture("TerrainHeightMap", godRays.terrainTexture());
			material.setVector4("TerrainBounds", godRays.terrainBounds());
		} else {
			material.clearParam("TerrainHeightMap");
		}
		if (godRays != null && godRays.hullCount() > 0) {
			material.setInt("HullCount", godRays.hullCount());
			material.setParam("HullCenters", VarType.Vector4Array, godRays.hullCenters());
			material.setParam("HullAxes", VarType.Vector4Array, godRays.hullAxes());
		} else {
			material.setInt("HullCount", 0);
			material.clearParam("HullCenters");
			material.clearParam("HullAxes");
		}
	}

	private static Mesh buildQuadLatticeMesh() {
		int total = MOTE_COUNT + PLUNGE_BUBBLE_COUNT;
		float[] positions = new float[total * 4 * 3];
		float[] texCoords = new float[total * 4 * 2];
		float[] meta = new float[total * 4 * 3];
		int[] indices = new int[total * 6];

		SplittableRandom rng = new SplittableRandom(0x5EA20B07_61177E2L);
		// R3 plastic constant quasi-random lattice for clump-free 3D dispersion.
		final double g = 1.2207440846057596;
		final double a1 = 1.0 / g;
		final double a2 = 1.0 / (g * g);
		final double a3 = 1.0 / (g * g * g);

		float[] cornersU = {-1f, 1f, 1f, -1f};
		float[] cornersV = {-1f, -1f, 1f, 1f};

		for (int i = 0; i < total; i++) {
			boolean plunge = i >= MOTE_COUNT;
			float sx;
			float sy;
			float sz;
			if (plunge) {
				sx = (float) rng.nextDouble();
				sy = (float) rng.nextDouble();
				sz = (float) rng.nextDouble();
			} else {
				sx = (float) ((0.5 + a1 * (i + 1)) % 1.0);
				sy = (float) ((0.5 + a2 * (i + 1)) % 1.0);
				sz = (float) ((0.5 + a3 * (i + 1)) % 1.0);
			}
			float phase = (float) rng.nextDouble();
			float sizeScale = 0.55f + 1.05f * (float) (rng.nextDouble() * rng.nextDouble());
			float kind = plunge ? 2.0f : (float) rng.nextDouble();

			int vBase = i * 4;
			for (int c = 0; c < 4; c++) {
				int pIdx = (vBase + c) * 3;
				positions[pIdx] = sx;
				positions[pIdx + 1] = sy;
				positions[pIdx + 2] = sz;

				int tIdx = (vBase + c) * 2;
				texCoords[tIdx] = cornersU[c];
				texCoords[tIdx + 1] = cornersV[c];

				meta[pIdx] = phase;
				meta[pIdx + 1] = sizeScale;
				meta[pIdx + 2] = kind;
			}

			int iIdx = i * 6;
			indices[iIdx] = vBase;
			indices[iIdx + 1] = vBase + 1;
			indices[iIdx + 2] = vBase + 2;
			indices[iIdx + 3] = vBase;
			indices[iIdx + 4] = vBase + 2;
			indices[iIdx + 5] = vBase + 3;
		}

		Mesh mesh = new Mesh();
		mesh.setBuffer(VertexBuffer.Type.Position, 3, positions);
		mesh.setBuffer(VertexBuffer.Type.TexCoord, 2, texCoords);
		mesh.setBuffer(VertexBuffer.Type.Normal, 3, meta);
		mesh.setBuffer(VertexBuffer.Type.Index, 3, indices);
		mesh.setBound(new BoundingBox(Vector3f.ZERO, 1_000_000f, 1_000_000f, 1_000_000f));
		mesh.setStatic();
		return mesh;
	}
}
