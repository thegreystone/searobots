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
import static org.junit.jupiter.api.Assertions.assertNull;

import java.util.Set;

import org.junit.jupiter.api.Test;

import com.jme3.asset.DesktopAssetManager;
import com.jme3.math.Vector3f;
import com.jme3.renderer.Camera;
import com.jme3.scene.Node;
import com.jme3.system.JmeSystem;

class WreckEmissionsTest {

	@Test
	void newMatchWithSameSubIdAliveDisposesWreckBubblesAndOilSlick() {
		DesktopAssetManager assets = new DesktopAssetManager(JmeSystem.getPlatformAssetConfigURL());
		Node root = new Node("root");
		Camera cam = new Camera(1920, 960);
		cam.setFrustumPerspective(45f, 2f, 1f, 30000f);
		cam.setLocation(new Vector3f(0f, 30f, 120f));
		cam.lookAt(new Vector3f(0f, 0f, 0f), Vector3f.UNIT_Y);

		WreckEmissions wrecks = new WreckEmissions(assets, root, cam);
		Node sub0 = new Node("sub-0");
		sub0.setLocalTranslation(0f, -20f, 0f);
		root.attachChild(sub0);
		root.updateGeometricState();

		// During the initial 0.25 s warhead flash, breaches stay clean before progressive ruptures begin.
		wrecks.update(0, sub0, 0.05f, false);
		var belch = (com.jme3.effect.ParticleEmitter) root.getChild("wreckBelch");
		assertNotNull(belch);
		assertEquals(0, belch.getNumVisibleParticles(),
				"Forward hull breaches should not erupt on frame 1 of the killing torpedo flash");

		// Advance long enough for the surface oil slick (20 m * 0.08 s/m = 1.6 s) and all wreck bubble emitters to spawn
		for (int i = 0; i < 60; i++) {
			wrecks.update(0, sub0, 0.05f, false);
		}
		assertNotNull(root.getChild("wreckSlickNode"), "Dead submarine should form surface oil slick");
		assertNotNull(root.getChild("wreckBubbles"), "Dead submarine should emit rising wreck bubbles");
		assertNotNull(root.getChild("wreckOil"), "Dead submarine should emit rising oil plume");

		// When a new seed starts, submarine ID 0 is alive again (hp > 0), so dead-sub retain receives an empty set
		wrecks.retain(Set.of());
		assertNull(root.getChild("wreckSlickNode"), "Surface oil slick must be removed when sub ID 0 is alive again");
		assertNull(root.getChild("wreckBubbles"), "Wreck bubble emitter must be removed when sub ID 0 is alive again");
		assertNull(root.getChild("wreckOil"), "Wreck oil emitter must be removed when sub ID 0 is alive again");
		assertEquals(1, root.getChildren().size(), "Only the submarine node itself should remain attached to root");

		// Also verify explicit wrecks.clear()
		for (int i = 0; i < 60; i++) {
			wrecks.update(0, sub0, 0.05f, false);
		}
		assertNotNull(root.getChild("wreckSlickNode"));
		wrecks.clear();
		assertNull(root.getChild("wreckSlickNode"), "clear() must dispose surface oil slick");
		assertEquals(1, root.getChildren().size(), "clear() must detach all wreck emitters and oil slicks");
	}
}
