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
import com.jme3.material.Material;
import com.jme3.material.RenderState;
import com.jme3.math.ColorRGBA;
import com.jme3.math.Vector2f;
import com.jme3.math.Vector3f;
import com.jme3.post.filters.FogFilter;
import com.jme3.shader.VarType;
import com.jme3.water.WaterFilter;

/**
 * Cavitation particles drawn after the water filter. Their shader attenuates each fragment using
 * its own position, since the scene depth texture contains the seabed or sky behind a wake. A
 * material may be shared by every wake and updated once per frame, including while paused.
 */
public final class WakeMaterial {
	static final String MATERIAL_DEF = "Shaders/Effects/Wake.j3md";
	private static final float REFERENCE_TRANSPARENCY = 0.16f;
	private static final float SURFACE_FADE_DISTANCE = 60f;

	private WakeMaterial() {
	}

	public static Material create(AssetManager assets) {
		Material material = new Material(assets, MATERIAL_DEF);
		material.setTexture("Texture", assets.loadTexture("Effects/Explosion/smoketrail.png"));
		material.setVector2("WindDirection", new Vector2f(0f, -1f));
		material.setVector3("LightDir", new Vector3f(-0.4f, -0.8f, 0.3f).normalizeLocal());
		material.setColor("LightColor", ColorRGBA.White);
		// Plain Additive ignores particle alpha, including the texture edge and lifetime fade.
		material.getAdditionalRenderState().setBlendMode(RenderState.BlendMode.AlphaAdditive);
		material.getAdditionalRenderState().setDepthWrite(false);
		material.getAdditionalRenderState().setDepthTest(true);
		material.getAdditionalRenderState().setFaceCullMode(RenderState.FaceCullMode.Off);
		return material;
	}

	/**
	 * Copies the current scene settings without modifying either filter. Disabled atmosphere clears
	 * the haze; a disabled water filter also removes surface attenuation for tactical views.
	 */
	public static void update(Material material, WaterFilter water, FogFilter fog, boolean atmosphereEnabled) {
		update(material, water, fog, null, atmosphereEnabled);
	}

	static void update(
		Material material, WaterFilter water, FogFilter fog, UnderwaterGodRaysFilter godRays,
		boolean atmosphereEnabled) {
		boolean waterVisible = water != null && water.isEnabled();
		material.setFloat("WaterHeight", water == null ? 0f : water.getWaterHeight());
		material.setFloat("SurfaceEnabled", waterVisible ? 1f : 0f);
		float opacity = waterVisible ? Math.max(0f, water.getWaterTransparency()) / REFERENCE_TRANSPARENCY : 0f;
		material.setFloat("SurfaceDensity", opacity / SURFACE_FADE_DISTANCE);
		float waterDensity = 0f;
		if (atmosphereEnabled && waterVisible) {
			waterDensity = Math.max(0f, water.getWaterTransparency())
					/ (REFERENCE_TRANSPARENCY * Math.max(1f, water.getUnderWaterFogDistance()));
		}
		material.setFloat("WaterDensity", waterDensity);
		float fogDensity = atmosphereEnabled && fog != null && fog.isEnabled()
				? Math.max(0f, fog.getFogDensity()) / Math.max(1f, fog.getFogDistance()) : 0f;
		material.setFloat("FogDensity", fogDensity);

		if (atmosphereEnabled && waterVisible && water instanceof AtmosphereWaterFilter awf) {
			material.setTexture("WaveLensMap", UnderwaterGodRaysFilter.waveLensTexture());
			OceanSpectrumSynthesizer synth = awf.oceanSpectrum();
			material.setTexture("WaveCascade0", synth.cascadeTexture(0));
			material.setTexture("WaveCascade1", synth.cascadeTexture(1));
			material.setVector3("CascadePatchSizes", synth.patchSizes());
			material.setFloat("Time", awf.waveTime());
			material.setFloat("MaxAmplitude", awf.getMaxAmplitude());
			if (awf.getWindDirection() != null)
				material.setVector2("WindDirection", awf.getWindDirection());
			if (awf.getLightDirection() != null && awf.getLightDirection().lengthSquared() > 1e-6f)
				material.setVector3("LightDir", awf.getLightDirection());
			if (awf.getLightColor() != null)
				material.setColor("LightColor", awf.getLightColor());
			float shaftBoost = godRays != null ? Math.clamp(godRays.getIntensity(), 0f, 1.5f) : 1f;
			material.setFloat("SunShaftBoost", shaftBoost);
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
		} else {
			material.setFloat("SunShaftBoost", 0f);
		}
	}
}
