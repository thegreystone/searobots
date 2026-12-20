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
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import com.jme3.asset.DesktopAssetManager;
import com.jme3.math.ColorRGBA;
import com.jme3.math.Vector3f;
import com.jme3.math.Vector4f;
import com.jme3.renderer.Camera;
import com.jme3.scene.Geometry;
import com.jme3.scene.Node;
import com.jme3.scene.Spatial;
import com.jme3.system.JmeSystem;

class ExplosionEffectsTest {

	@Test
	void shallowBlastCullsAboveWaterDomeWhenCameraSubmergedAndRevealsAboveWater() {
		DesktopAssetManager assets = new DesktopAssetManager(JmeSystem.getPlatformAssetConfigURL());
		Node root = new Node("root");
		Node gui = new Node("gui");
		Camera cam = new Camera(1920, 960);
		cam.setFrustumPerspective(45f, 2f, 1f, 30000f);

		ExplosionEffects effects = new ExplosionEffects(assets, root, gui, cam);
		effects.spawn(new Vector3f(0f, -2f, 0f), new Vector3f(0f, 0f, -1f), new ColorRGBA(0.9f, 0.25f, 0.2f, 1f), true);

		// Advance past shockAt and heaveAt while camera is underwater (-6 m):
		// above-water dome and spray must be strictly culled so they never paint X-ray over waves.
		cam.setLocation(new Vector3f(0f, -6f, 110f));
		cam.lookAt(new Vector3f(0f, -2f, 0f), Vector3f.UNIT_Y);
		for (int i = 0; i < 8; i++) {
			effects.update(0.04f, false);
		}

		Spatial dome = root.getChild("blastDome");
		Spatial spray = root.getChild("blastSpray");
		Spatial subsurfaceBoil = root.getChild("blastSubsurfaceBoilNode");
		Spatial gas = root.getChild("blastGas");
		Spatial shrapnelStreaks = root.getChild("blastShrapnelStreaks");
		assertNotNull(dome, "Shallow blast should create surface heave dome");
		assertNotNull(spray, "Shallow blast should create surface spray plume");
		assertNotNull(subsurfaceBoil, "Shallow blast should create backlit subsurface water-boil disc");
		assertNotNull(gas, "Blast should create volumetric underwater gas bubble");
		assertNotNull(shrapnelStreaks, "Primary torpedo detonation should emit directional warhead shrapnel streaks");
		assertEquals(Spatial.CullHint.Never, shrapnelStreaks.getLocalCullHint(),
				"Torpedo shrapnel streaks should be visible underwater");
		assertEquals(Spatial.CullHint.Always, dome.getLocalCullHint(),
				"Above-water blastDome must be culled when camera is underwater");
		assertEquals(Spatial.CullHint.Always, spray.getLocalCullHint(),
				"Above-water blastSpray must be culled when camera is underwater");
		assertEquals(Spatial.CullHint.Always, subsurfaceBoil.getLocalCullHint(),
				"Subsurface boil surface glow must be culled when camera is underwater");
		assertEquals(Spatial.CullHint.Never, gas.getLocalCullHint(),
				"Underwater gas volume remains visible underwater");

		// Screen flash must remain bounded so impact frames are never whited out.
		Geometry flashQuad = (Geometry) gui.getChild("explosionScreenFlash");
		if (flashQuad.getLocalCullHint() == Spatial.CullHint.Never) {
			ColorRGBA flashCol = (ColorRGBA) flashQuad.getMaterial().getParam("Color").getValue();
			assertTrue(flashCol.a <= 0.10f, "Screen flash alpha too high: " + flashCol.a);
		}

		// Move camera above the ocean waves (+24 m): the frothy water dome, subsurface boil, and spray plume appear,
		// while sharp underwater-only emitters (sparks, debris) are culled so they never draw X-ray over waves.
		cam.setLocation(new Vector3f(0f, 24f, 115f));
		cam.lookAt(new Vector3f(0f, 8f, 0f), Vector3f.UNIT_Y);
		effects.update(0.02f, false);
		assertEquals(Spatial.CullHint.Never, dome.getLocalCullHint(),
				"Above-water blastDome should render when camera is above the waves");
		assertEquals(Spatial.CullHint.Never, spray.getLocalCullHint(),
				"Above-water blastSpray should render when camera is above the waves");
		assertEquals(Spatial.CullHint.Never, subsurfaceBoil.getLocalCullHint(),
				"Subsurface boil glow should render when viewing shallow blast from above the waves");
		assertEquals(Spatial.CullHint.Always, root.getChild("blastSparks").getLocalCullHint(),
				"Underwater sparks must be culled when viewing from above the ocean surface");
		assertEquals(Spatial.CullHint.Always, root.getChild("blastDebris").getLocalCullHint(),
				"Underwater debris shards must be culled when viewing from above the ocean surface");
		assertEquals(Spatial.CullHint.Always, root.getChild("blastSuspendedDebris").getLocalCullHint(),
				"Underwater suspended hull debris must be culled when viewing from above the ocean surface");
		assertEquals(Spatial.CullHint.Always, root.getChild("blastCavitation").getLocalCullHint(),
				"Underwater cavitation froth must be culled when viewing from above the ocean surface");
	}

	@Test
	void underwaterDetonationProgressesThroughFiveBubblePulsePhases() {
		DesktopAssetManager assets = new DesktopAssetManager(JmeSystem.getPlatformAssetConfigURL());
		Node root = new Node("root");
		Node gui = new Node("gui");
		Camera cam = new Camera(1920, 960);
		cam.setFrustumPerspective(45f, 2f, 1f, 30000f);
		cam.setLocation(new Vector3f(0f, -65f, 120f));
		cam.lookAt(new Vector3f(0f, -65f, 0f), Vector3f.UNIT_Y);

		ExplosionEffects effects = new ExplosionEffects(assets, root, gui, cam);
		ExplosionEffects.Handle blast = effects.spawn(new Vector3f(0f, -65f, 0f), new Vector3f(0f, 0f, -1f),
				new ColorRGBA(0.9f, 0.25f, 0.2f, 1f), true);

		// Phase 1: Initial flash (t = 0.0 -> 0.04 s)
		effects.update(0.02f, false);
		root.updateLogicalState(0.02f);
		effects.update(0.02f, false);
		root.updateLogicalState(0.02f);
		Geometry core = (Geometry) root.getChild("blastCore");
		Geometry cavity = (Geometry) root.getChild("blastCavity");
		Geometry gas = (Geometry) root.getChild("blastGas");
		assertNotNull(core);
		assertNotNull(cavity);
		assertNotNull(gas);
		assertEquals(1, effects.activeBlastCount(),
				"Sub-explosions must stay connected inside the primary blast rather than spawning detached blasts");
		long gasGeometries = root.getChildren().stream().filter(s -> "blastGas".equals(s.getName())).count();
		assertEquals(1L, gasGeometries, "Fireball and gas cavity must render as one unified connected volume");
		var noiseTex = EffectTextures.infernoVolume();
		assertEquals(64, noiseTex.getImage().getWidth());
		assertEquals(64, noiseTex.getImage().getDepth());
		assertEquals(1, noiseTex.getImage().getData().size(),
				"jME Texture3D requires a single contiguous 3D ByteBuffer slice");
		assertEquals(64 * 64 * 64 * 4, noiseTex.getImage().getData(0).remaining());
		assertNotNull(core.getMaterial().getTextureParam("NoiseVolume"));
		assertNotNull(gas.getMaterial().getTextureParam("NoiseVolume"));
		assertNotNull(cavity.getMaterial().getTextureParam("NoiseVolume"));
		Vector4f[] frontDirs = (Vector4f[]) gas.getMaterial().getParam("FrontDirs").getValue();
		Vector4f[] subPulses = (Vector4f[]) gas.getMaterial().getParam("SubPulses").getValue();
		Vector4f[] subParams = (Vector4f[]) gas.getMaterial().getParam("SubParams").getValue();
		assertEquals(8, frontDirs.length, "Unified fireball should drive 8 multi-speed asymmetric fronts");
		assertEquals(8, subPulses.length,
				"Unified fireball should drive 7 connected expanding subfires + 1 collapse flash slot");
		assertEquals(8, subParams.length);
		float earlyCoreReach = (Float) gas.getMaterial().getParam("CoreReach").getValue();
		for (int k = 0; k < 7; k++) {
			float subCenterDist = new Vector3f(subPulses[k].x, subPulses[k].y, subPulses[k].z).length();
			float inwardRoot = subCenterDist - 1.68f * subPulses[k].w;
			assertTrue(inwardRoot < earlyCoreReach,
					"Subfire " + k + " inward root must stay anchored inside solid core (" + inwardRoot + " vs "
							+ earlyCoreReach + ")");
		}
		assertEquals(0f, new Vector3f(subPulses[7].x, subPulses[7].y, subPulses[7].z).length(), 1e-5f,
				"Collapse compression flash slot 7 must stay centered at blast heart");
		float earlyRoll = (Float) gas.getMaterial().getParam("RollOffset").getValue();
		assertEquals(0f, (Float) gas.getMaterial().getParam("Dissolve").getValue(), 1e-5f,
				"Fire flash must not erode mid-density connecting bridges");
		assertNotNull(root.getChild("blastSuspendedDebris"));
		assertNotNull(root.getChild("blastCavitation"));
		assertEquals(Spatial.CullHint.Never, core.getLocalCullHint(), "Initial flash core should be active");
		assertEquals(Spatial.CullHint.Never, gas.getLocalCullHint(),
				"Unified multi-front volumetric inferno should be active during initial flash");
		assertEquals(Spatial.CullHint.Never, cavity.getLocalCullHint(), "Gas cavity meniscus should be active");

		// Phase 1b -> 2: Outward radial roll & staggered expanding little subfires (~0.04 s -> ~0.38 s)
		boolean[] ignitedSubfire = new boolean[7];
		while (blast.age() < 0.37f) {
			effects.update(0.03f, false);
			root.updateLogicalState(0.03f);
			Vector4f[] spPos = (Vector4f[]) gas.getMaterial().getParam("SubPulses").getValue();
			Vector4f[] sp = (Vector4f[]) gas.getMaterial().getParam("SubParams").getValue();
			float stepCoreReach = (Float) gas.getMaterial().getParam("CoreReach").getValue();
			float stepHeat = (Float) gas.getMaterial().getParam("Heat").getValue();
			assertTrue(stepHeat > 0.65f,
					"Main fireball must stay hot during expansion so subfires never outlive a blackened core: "
							+ stepHeat);
			for (int k = 0; k < 7; k++) {
				if (sp[k].x > 0.25f && sp[k].y > 0.15f) {
					ignitedSubfire[k] = true;
				}
				if (sp[k].y > 0.05f) {
					float centerDist = new Vector3f(spPos[k].x, spPos[k].y, spPos[k].z).length();
					float inwardRoot = centerDist - 1.68f * spPos[k].w;
					assertTrue(inwardRoot < stepCoreReach, "Active expanding subfire " + k
							+ " must remain fused inside solid core (" + inwardRoot + " vs " + stepCoreReach + ")");
				}
			}
			assertEquals(0f, (Float) gas.getMaterial().getParam("Dissolve").getValue(), 1e-5f,
					"Late fire flash and expansion must quench into soot without alpha-dissolve confetti");
		}
		int ignitedCount = 0;
		for (boolean hit : ignitedSubfire) {
			if (hit) {
				ignitedCount++;
			}
		}
		assertTrue(ignitedCount >= 5,
				"Submarine breach should sprout multiple staggered expanding subfires around the fireball: "
						+ ignitedCount);
		float peakRoll = (Float) gas.getMaterial().getParam("RollOffset").getValue();
		assertTrue(peakRoll > earlyRoll + 0.9f,
				"Volumetric fireball should roll radially outward from center (" + earlyRoll + " -> " + peakRoll + ")");
		float peakRadius = cavity.getLocalScale().x;
		float expGlow = (Float) cavity.getMaterial().getParam("Glow").getValue();
		float expCollapse = (Float) cavity.getMaterial().getParam("Collapse").getValue();
		assertTrue(peakRadius > 32f, "Submarine-hit gas cavity should expand past 32 m radius: " + peakRadius);
		assertTrue(expGlow > 0.50f, "Expanding cavity should stay richly lit by amber fire: " + expGlow);
		assertTrue(expCollapse < 0.05f, "Expanding cavity should not yet pinch inward: " + expCollapse);

		// Phase 3: Asymmetric collapse & secondary implosion flash (~0.78 s)
		while (blast.age() < 0.77f) {
			effects.update(0.02f, false);
			root.updateLogicalState(0.02f);
		}
		float collapsedRadius = cavity.getLocalScale().x;
		float pinchCollapse = (Float) cavity.getMaterial().getParam("Collapse").getValue();
		assertTrue(collapsedRadius < peakRadius * 0.42f, "Collapsed cavity should contract dramatically from peak ("
				+ collapsedRadius + " vs " + peakRadius + ")");
		assertTrue(pinchCollapse > 0.90f,
				"Asymmetric collapse deformation should peak near minimum volume: " + pinchCollapse);
		assertEquals(Spatial.CullHint.Never, core.getLocalCullHint(),
				"Secondary implosion compression flash should re-ignite core at collapse minimum");

		// Phase 4: Quenched irregular rebound surrounded by white turbulence (~1.12 s)
		while (blast.age() < 1.11f) {
			effects.update(0.03f, false);
			root.updateLogicalState(0.03f);
		}
		float reboundRadius = cavity.getLocalScale().x;
		float reboundFroth = (Float) gas.getMaterial().getParam("Froth").getValue();
		float reboundGlow = (Float) gas.getMaterial().getParam("Glow").getValue();
		assertTrue(reboundRadius > collapsedRadius * 1.45f, "Rebound bubble should swell out from collapse pinch ("
				+ reboundRadius + " vs " + collapsedRadius + ")");
		assertTrue(reboundFroth > 0.85f, "Rebound bubble should transition to aerated white froth: " + reboundFroth);
		assertTrue(reboundGlow < 0.12f, "Combustion fire should quench during frothy rebound: " + reboundGlow);

		// Phase 5: Dissipation into rising micro-bubbles, murk, and suspended hull debris (~2.15 s)
		while (blast.age() < 2.15f) {
			effects.update(0.04f, false);
			root.updateLogicalState(0.04f);
		}
		assertEquals(Spatial.CullHint.Always, cavity.getLocalCullHint(),
				"Pressurized cavity meniscus should dissolve completely during dissipation");
		assertEquals(Spatial.CullHint.Always, gas.getLocalCullHint(),
				"Primary gas volume should dissolve into rising bubble swarms during dissipation");
		assertEquals(Spatial.CullHint.Never, root.getChild("blastPlume").getLocalCullHint(),
				"Countless rising micro-bubbles remain active during dissipation");
		assertEquals(Spatial.CullHint.Never, root.getChild("blastMurk").getLocalCullHint(),
				"Murky water cloud remains active during dissipation");

		// Verify hydrodynamic water drag brakes debris locally around the cavity instead of flying far off
		var debrisEmitter = (com.jme3.effect.ParticleEmitter) root.getChild("blastDebris");
		var suspendedEmitter = (com.jme3.effect.ParticleEmitter) root.getChild("blastSuspendedDebris");
		Vector3f origin = new Vector3f(0f, -65f, 0f);
		for (var emitter : new com.jme3.effect.ParticleEmitter[] {debrisEmitter, suspendedEmitter}) {
			for (var p : emitter.getParticles()) {
				if (p.life > 0f) {
					float horizDist = (float) Math.hypot(p.position.x - origin.x, p.position.z - origin.z);
					assertTrue(horizDist < 16f,
							emitter.getName() + " fragment travelled too far horizontally in water: " + horizDist);
					assertTrue(p.velocity.length() < 2.2f, emitter.getName()
							+ " fragment should have lost high initial speed to water drag: " + p.velocity.length());
				}
			}
		}
		// Verify clear() removes all lingering blast geometries, emitters, and lights when starting a new seed
		ExplosionEffects.Handle freshBlast = effects.spawn(new Vector3f(10f, -20f, 0f), new Vector3f(0f, 0f, -1f),
				new ColorRGBA(0.2f, 0.7f, 0.9f, 1f), true);
		assertNotNull(freshBlast);
		effects.update(0.05f, false);
		assertTrue(!root.getChildren().isEmpty(), "Active blast should attach spatials to root");
		effects.clear();
		assertEquals(0, root.getChildren().size(), "clear() should detach all blast spatials from root");
		assertEquals(0, root.getLocalLightList().size(), "clear() should remove all blast point lights from root");

		// Verify low-order partial sympathetic detonation scales visual blast size via Hopkinson-Cranz cube-root law
		effects.reseed(42L);
		effects.spawn(new Vector3f(0f, -65f, 0f), new Vector3f(0f, 0f, -1f), ColorRGBA.Orange, false, 1.0f);
		effects.update(0.04f, false);
		float fullScale = root.getChild("blastGas").getLocalScale().x;
		effects.clear();

		effects.reseed(42L);
		effects.spawn(new Vector3f(0f, -65f, 0f), new Vector3f(0f, 0f, -1f), ColorRGBA.Orange, false, 0.35f);
		effects.update(0.04f, false);
		float partialScale = root.getChild("blastGas").getLocalScale().x;
		assertEquals(Math.cbrt(0.35), partialScale / fullScale, 1e-4,
				"Partial-yield sympathetic detonation should scale blast radius by cbrt(yield)");

		// Deep non-breaching blast (-172 m): surface boil stays a flat foam patch without airborne jets or sky mist
		effects.clear();
		effects.spawn(new Vector3f(0f, -172f, 0f), new Vector3f(0f, 0f, -1f), ColorRGBA.Orange, true);
		cam.setLocation(new Vector3f(0f, 80f, 450f));
		cam.lookAt(new Vector3f(0f, 0f, 0f), Vector3f.UNIT_Y);
		for (int i = 0; i < 160; i++) {
			effects.update(0.05f, false);
		}
		assertNotNull(root.getChild("blastFoam"), "Deep blast boil should still leave a flat sea-surface foam ring");
		org.junit.jupiter.api.Assertions.assertNull(root.getChild("blastJets"),
				"Deep non-breaching blast should not launch ballistic geyser spikes into the air");
		org.junit.jupiter.api.Assertions.assertNull(root.getChild("blastSurge"),
				"Deep non-breaching blast should not spawn tall airborne mist clouds above the waves");
	}
}
