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
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import com.jme3.effect.ParticleEmitter;
import com.jme3.effect.ParticleMesh;

class SubmarineScene3DTorpedoWakeTest {

	@Test
	void wakeOfATorpedoThatWentDuringAPauseDiesAwayOnceTheSimulationRuns() {
		ParticleEmitter wake = new ParticleEmitter("torpWake", ParticleMesh.Type.Triangle, 150);
		wake.setLowLife(0.3f);
		wake.setHighLife(1.5f);
		wake.emitAllParticles();
		int bubbles = wake.getNumVisibleParticles();
		assertTrue(bubbles > 0, "The wake should have bubbles in the water");
		// What a live torpedo's wake is left as when the simulation is paused
		wake.setEnabled(false);
		wake.setParticlesPerSec(0);

		// Still paused: the bubbles hold still, and the emitter stays
		assertFalse(SubmarineScene3D.wakeSpent(wake, true));
		wake.updateLogicalState(5f);
		assertEquals(bubbles, wake.getNumVisibleParticles(), "A paused wake must not age");

		// Running again: the bubbles live out their time, and then the emitter can go
		assertFalse(SubmarineScene3D.wakeSpent(wake, false));
		wake.updateLogicalState(1f);
		wake.updateLogicalState(1f);
		assertTrue(SubmarineScene3D.wakeSpent(wake, false), "A wake left behind must die away once unpaused");
	}
}
