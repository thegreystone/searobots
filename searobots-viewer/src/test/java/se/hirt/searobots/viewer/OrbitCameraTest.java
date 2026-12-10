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
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import com.jme3.math.FastMath;
import com.jme3.math.Vector3f;
import com.jme3.renderer.Camera;

import se.hirt.searobots.api.TerrainMap;

class OrbitCameraTest {

	@Test
	void allowsFullUnderSubmarineOrbitIntoSnellsWindowAndHighSun() {
		// Snell's window (-0.85 rad) and nearly straight up (-1.55 rad) must not be clamped at -0.2f.
		assertEquals(-0.85f, SubmarineScene3D.clampOrbitElevation(-0.85f, false), 1e-6f);
		assertEquals(-1.45f, SubmarineScene3D.clampOrbitElevation(-1.45f, false), 1e-6f);
		assertEquals(-SubmarineScene3D.MAX_ORBIT_ELEVATION, SubmarineScene3D.clampOrbitElevation(-2.0f, false), 1e-6f);
		assertEquals(SubmarineScene3D.MAX_ORBIT_ELEVATION, SubmarineScene3D.clampOrbitElevation(2.0f, false), 1e-6f);

		// Island orbit retains its gentle -0.2 rad floor around above-water island peaks.
		assertEquals(SubmarineScene3D.MIN_ISLAND_ORBIT_ELEVATION, SubmarineScene3D.clampOrbitElevation(-1.0f, true),
				1e-6f);
	}

	@Test
	void sphericalOrbitUpKeepsHorizonLevelWithZeroRollSnapAcrossAllElevations() {
		Camera cam = new Camera(1280, 720);
		Vector3f center = new Vector3f(10f, -25f, -30f);
		float azimuth = 1.15f;
		Vector3f previousLeft = null;

		for (int i = -88; i <= 88; i += 2) {
			float elev = i * FastMath.DEG_TO_RAD;
			Vector3f pos = new Vector3f();
			SubmarineScene3D.computeSphericalOrbitPosition(center, azimuth, elev, 60f, null, false, pos);
			Vector3f up = SubmarineScene3D.sphericalOrbitUp(azimuth, elev);
			cam.setLocation(pos);
			cam.lookAt(center, up);

			Vector3f viewDir = center.subtract(pos).normalizeLocal();
			assertEquals(1f, up.length(), 1e-5f);
			assertEquals(0f, viewDir.dot(up), 1e-5f, "Up vector must stay orthogonal to view ray");
			assertEquals(0f, cam.getLeft().y, 1e-4f, "Camera horizon must stay level with zero roll at elev=" + i);
			if (previousLeft != null) {
				assertTrue(previousLeft.dot(cam.getLeft()) > 0.999f,
						"No roll discontinuity may occur when crossing +/-45 deg (elev=" + i + ")");
			}
			previousLeft = cam.getLeft().clone();
		}
	}

	@Test
	void pullsOrbitRadiusAboveSeabedAlongExactUpwardSightline() {
		// Flat seabed at -55 m; submarine at -25 m; user orbits at 100 m distance and -60 deg elevation.
		TerrainMap shelf = new TerrainMap(new double[] {-55, -55, -55, -55}, 2, 2, -500, -500, 1000);
		Vector3f subPos = new Vector3f(0f, -25f, 0f);
		float azimuth = 0.6f;
		float elevation = -FastMath.PI / 3f;

		Vector3f unclamped = new Vector3f();
		SubmarineScene3D.computeSphericalOrbitPosition(subPos, azimuth, elevation, 100f, shelf, false, unclamped);
		assertTrue(unclamped.y < -100f, "Unclamped 100 m orbit would dip far below the -55 m seabed");

		Vector3f clamped = new Vector3f();
		SubmarineScene3D.computeSphericalOrbitPosition(subPos, azimuth, elevation, 100f, shelf, true, clamped);
		assertTrue(clamped.y >= -55f + SubmarineScene3D.SEABED_CAMERA_CLEARANCE - 0.05f,
				"Clamped orbit must stay above the seabed: y=" + clamped.y);

		// Sightline from camera through submarine toward the sun must match the unclamped angle!
		Vector3f expectedLook = subPos.subtract(unclamped).normalizeLocal();
		Vector3f actualLook = subPos.subtract(clamped).normalizeLocal();
		assertTrue(expectedLook.dot(actualLook) > 0.9999f,
				"Seabed clamp must preserve the user's upward viewing angle through the submarine");
	}

	@Test
	void seabedClampedOrbitOnSunkenWreckKeepsHorizonLevelWithoutRollFlip() {
		TerrainMap seabed = new TerrainMap(new double[] {-100, -100, -100, -100}, 2, 2, -500, -500, 1000);
		Vector3f wreckOnFloor = new Vector3f(12f, -100f, -18f);
		Camera cam = new Camera(1280, 720);
		float azimuth = 0.85f;

		for (float distance : new float[] {SubmarineScene3D.MIN_ORBIT_DISTANCE, 50f}) {
			Vector3f previousLeft = null;
			for (int i = 88; i >= -88; i -= 2) {
				float elev = i * FastMath.DEG_TO_RAD;
				Vector3f pos = new Vector3f();
				SubmarineScene3D.computeSphericalOrbitPosition(wreckOnFloor, azimuth, elev, distance, seabed, true,
						pos);
				Vector3f up = SubmarineScene3D.sphericalOrbitUp(azimuth, pos, wreckOnFloor);
				cam.setLocation(pos);
				cam.lookAt(wreckOnFloor, up);

				Vector3f viewDir = wreckOnFloor.subtract(pos).normalizeLocal();
				assertEquals(0f, viewDir.dot(up), 1e-5f,
						"Effective up vector must stay orthogonal when seabed-clamped at elev=" + i);
				assertEquals(0f, cam.getLeft().y, 1e-4f,
						"Camera horizon must stay level on seabed-clamped wreck at elev=" + i);
				if (previousLeft != null) {
					assertTrue(previousLeft.dot(cam.getLeft()) > 0.999f,
							"Camera must not roll-flip when dragging below a seabed-clamped wreck (elev=" + i + ")");
				}
				previousLeft = cam.getLeft().clone();
			}
		}
	}
}
