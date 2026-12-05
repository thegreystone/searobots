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

import com.jme3.asset.AssetManager;
import com.jme3.material.MatParam;
import com.jme3.material.Material;
import com.jme3.math.Vector3f;
import com.jme3.math.Vector4f;
import com.jme3.renderer.RenderManager;
import com.jme3.renderer.Renderer;
import com.jme3.renderer.ViewPort;
import com.jme3.scene.Node;
import com.jme3.shader.VarType;
import com.jme3.texture.Texture2D;
import com.jme3.texture.image.ColorSpace;
import com.jme3.water.WaterFilter;

/**
 * Extended ocean filter combining Horvath (2015) 3-cascade TMA FFT wave synthesis, Bruneton
 * variance-conserving surface shading, and unified wave-refraction caustics shared with
 * {@link UnderwaterGodRaysFilter}.
 */
class AtmosphereWaterFilter extends WaterFilter {
	static final String MATERIAL_DEF = "Shaders/Water/CausticWater.j3md";
	private static final float CLEAR_FOG_DISTANCE = 100_000f;
	private boolean fogEnabled;
	private OceanSpectrumSynthesizer oceanSpectrum;
	private Texture2D terrainTexture;
	private final Vector4f terrainBounds = new Vector4f(0f, 0f, 1f, 1f);
	private int hullCount;
	private Vector4f[] hullCenters;
	private Vector4f[] hullAxes;

	AtmosphereWaterFilter(Node reflectionScene, Vector3f lightDirection) {
		super(reflectionScene, lightDirection);
	}

	void setFogEnabled(boolean enabled) {
		fogEnabled = enabled;
	}

	float waveTime() {
		MatParam param = material == null ? null : material.getParam("Time");
		return param != null && param.getValue() instanceof Float value ? value : 0f;
	}

	OceanSpectrumSynthesizer oceanSpectrum() {
		if (oceanSpectrum == null) {
			oceanSpectrum = new OceanSpectrumSynthesizer();
		}
		return oceanSpectrum;
	}

	/**
	 * Shares the encoded terrain heightmap and nearby vessel capsule occluders with the surface
	 * caustics shader so island lees, ridges, and hulls cast coherent shadows on caustics and
	 * volumetric godrays alike.
	 */
	void syncOcclusion(UnderwaterGodRaysFilter occluders) {
		if (occluders == null) {
			terrainTexture = null;
			hullCount = 0;
			hullCenters = null;
			hullAxes = null;
		} else {
			terrainTexture = occluders.terrainTexture();
			terrainBounds.set(occluders.terrainBounds());
			hullCount = occluders.hullCount();
			hullCenters = occluders.hullCenters();
			hullAxes = occluders.hullAxes();
		}
		applyOcclusion();
	}

	private void applyOcclusion() {
		if (material == null)
			return;
		if (terrainTexture != null) {
			material.setTexture("TerrainHeightMap", terrainTexture);
			material.setVector4("TerrainBounds", terrainBounds);
		} else {
			material.clearParam("TerrainHeightMap");
		}
		material.setInt("HullCount", hullCount);
		if (hullCount > 0 && hullCenters != null && hullAxes != null) {
			material.setParam("HullCenters", VarType.Vector4Array, hullCenters);
			material.setParam("HullAxes", VarType.Vector4Array, hullAxes);
		} else {
			material.clearParam("HullCenters");
			material.clearParam("HullAxes");
		}
	}

	private void bindOceanCascades(Material target) {
		OceanSpectrumSynthesizer synth = oceanSpectrum();
		target.setTexture("WaveCascade0", synth.cascadeTexture(0));
		target.setTexture("WaveCascade1", synth.cascadeTexture(1));
		target.setTexture("WaveCascade2", synth.cascadeTexture(2));
		target.setVector3("CascadePatchSizes", synth.patchSizes());
		target.setVector3("CascadeSlopeVariance", synth.cascadeSlopeVariance());
	}

	@Override
	protected void initFilter(AssetManager manager, RenderManager renderManager, ViewPort vp, int w, int h) {
		Texture2D configuredCaustics = getCausticsTexture();
		if (configuredCaustics == null)
			configuredCaustics = UnderwaterGodRaysFilter.waveLensTexture();
		// Stock Water.j3md declares CausticsMap without -LINEAR; install our linear wave-lens map
		// after swapping onto CausticWater.j3md so jME logs no color-space mismatch warning.
		if (configuredCaustics.getImage() != null && configuredCaustics.getImage().getColorSpace() == ColorSpace.Linear)
			super.setCausticsTexture(null);
		super.initFilter(manager, renderManager, vp, w, h);
		material = withSurfaceAwareCaustics(manager, material);
		super.setCausticsTexture(configuredCaustics);
		bindOceanCascades(material);
		oceanSpectrum().update(waveTime());
		applyOcclusion();
	}

	@Override
	protected void preFrame(float tpf) {
		Float pinnedTime = getSpeed() == 0f && material != null && material.getParam("Time") != null
				&& material.getParam("Time").getValue() instanceof Float v ? v : null;
		super.preFrame(tpf);
		if (pinnedTime != null && material != null) {
			material.setFloat("Time", pinnedTime);
		}
		if (oceanSpectrum != null) {
			oceanSpectrum.update(waveTime());
		}
	}

	@Override
	protected void cleanUpFilter(Renderer r) {
		if (oceanSpectrum != null) {
			oceanSpectrum.dispose();
			oceanSpectrum = null;
		}
		super.cleanUpFilter(r);
	}

	/**
	 * Rebuilds a stock water material on {@value #MATERIAL_DEF}, carrying over every parameter the
	 * stock filter set, textures included, so the filter's setters keep working unchanged.
	 */
	static Material withSurfaceAwareCaustics(AssetManager assets, Material stockWater) {
		Material water = new Material(assets, MATERIAL_DEF);
		for (MatParam param : stockWater.getParams())
			water.setParam(param.getName(), param.getVarType(), param.getValue());
		return water;
	}

	@Override
	protected Material getMaterial() {
		Material water = super.getMaterial();
		if (water != null) {
			water.setFloat("UnderWaterFogDistance", fogEnabled ? getUnderWaterFogDistance() : CLEAR_FOG_DISTANCE);
			if (isEnabled() && oceanSpectrum != null)
				oceanSpectrum.update(waveTime());
		}
		return water;
	}
}
