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

import com.jme3.math.FastMath;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector3f;
import com.jme3.renderer.Camera;
import com.jme3.scene.Node;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;
import se.hirt.searobots.api.FiringSolution;
import se.hirt.searobots.api.Pose;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.Velocity;
import se.hirt.searobots.engine.SubmarineSnapshot;
import se.hirt.searobots.engine.TorpedoSnapshot;

import java.awt.Color;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/** Regressions for readable tactical coverage during continuous action. */
class CinematicDirectorTest {

	private static final String OVERVIEW = "Tactical View";

	@ParameterizedTest
	@ValueSource(ints = {30, 60, 144})
	void continuousLaunchesPreserveReadableBattleOverviews(int fps) throws Exception {
		Scene scene = new Scene(1920, 1080);
		float dt = 1f / fps;
		double nextLaunch = 0;
		double lastReadable = 0;
		double longestAbsence = 0;
		double readableRun = 0;
		List<Double> completedReadableRuns = new ArrayList<>();
		boolean previousOverview = false;

		for (int frame = 0; frame < 125 * fps; frame++) {
			double now = frame / (double) fps;
			if (now >= nextLaunch) {
				scene.launch(new Vector3f(-2000, -100, 1500), now);
				nextLaunch += .5;
			}
			scene.expireTorpedoes(now - 12);
			scene.step(dt);
			boolean overview = OVERVIEW.equals(scene.director.currentShotLabel());
			if (overview && scene.director.waterOpacity() <= .05f && hullFits(scene.camera, scene.subNodes.get(1))
					&& hullFits(scene.camera, scene.subNodes.get(2))) {
				lastReadable = now;
				readableRun += dt;
			} else {
				longestAbsence = Math.max(longestAbsence, now - lastReadable);
			}
			if (previousOverview && !overview) {
				completedReadableRuns.add(readableRun);
				readableRun = 0;
			}
			previousOverview = overview;
		}

		assertTrue(completedReadableRuns.size() >= 3,
				"Continuous launches must still allow at least three complete battle overviews in 125 seconds: "
						+ completedReadableRuns);
		assertTrue(longestAbsence <= 36,
				"Both submarines disappeared from readable overview coverage for " + longestAbsence + " seconds");
		for (double duration : completedReadableRuns)
			assertTrue(duration >= 4.4,
					"Ordinary launches interrupted the readable overview after " + duration + " seconds");
	}

	@ParameterizedTest
	@CsvSource({"1920,1080", "1440,1080", "1080,1920"})
	void battleOverviewFramesBothSubmarinesAcrossViewportShapes(int width, int height) throws Exception {
		for (Vector3f spread : List.of(new Vector3f(6000, 0, 0), new Vector3f(0, 0, 6000),
				new Vector3f(1800, 0, 1800))) {
			Scene scene = new Scene(width, height);
			scene.subNodes.get(1).setLocalTranslation(spread.mult(-.5f).addLocal(0, -25, 0));
			scene.subNodes.get(2).setLocalTranslation(spread.mult(.5f).addLocal(0, -500, 0));
			// A weapon leaving the battle must not drag the submarines out of the overview.
			scene.launch(new Vector3f(3500, -150, -7000), 0);
			scene.waitForOverview();
			boolean readable = false;
			for (int frame = 0; frame < 8 * 60 && OVERVIEW.equals(scene.director.currentShotLabel()); frame++) {
				scene.step(1f / 60);
				if (frame < 3 * 60 || scene.director.waterOpacity() > .05f)
					continue;
				readable = true;
				assertHullFits(scene.camera, scene.subNodes.get(1));
				assertHullFits(scene.camera, scene.subNodes.get(2));
				Vector3f origin = scene.camera.getScreenCoordinates(scene.look);
				Vector3f north = scene.camera.getScreenCoordinates(scene.look.add(0, 0, -10));
				Vector3f east = scene.camera.getScreenCoordinates(scene.look.add(10, 0, 0));
				assertTrue(north.y > origin.y && east.x > origin.x,
						"The battle overview must keep north up and east right");
				assertEquals(origin.x, north.x, .1f, "The battle overview must preserve its orientation");
			}
			assertTrue(readable, "The overview never became readable");
		}
	}

	@Test
	void ordinaryTerminalApproachPreservesProtectedOverview() throws Exception {
		Scene scene = new Scene(1920, 1080);
		scene.waitForOverview();
		scene.launch(scene.subNodes.get(2).getLocalTranslation().add(300, 0, 0), 0);
		for (int frame = 0; frame < 4 * 60; frame++) {
			scene.step(1f / 60);
			assertEquals(OVERVIEW, scene.director.currentShotLabel(),
					"A distant terminal approach must allow the battle overview to become readable");
		}
	}

	@Test
	void imminentTorpedoApproachInterruptsProtectedOverview() throws Exception {
		Scene scene = new Scene(1920, 1080);
		scene.waitForOverview();
		scene.launch(scene.subNodes.get(2).getLocalTranslation().add(100, 0, 0), 0);
		for (int frame = 0; frame < 10; frame++)
			scene.step(1f / 60);
		assertEquals("Terminal Approach", scene.director.currentShotLabel(),
				"An imminent impact must interrupt the overview's normal minimum hold");
	}

	@ParameterizedTest(name = "ping from {0} m")
	@CsvSource({"120, 1", "450, 1", "525, 0.5", "600, 0", "800, 0"})
	void sonarShotLooksUpAtTheSurfaceOnlyWhereThePulseGetsThere(float depth, float tilt) {
		assertEquals(tilt, CinematicDirector.sonarSurfaceTilt(depth), 1e-6f);
	}

	@Test
	void detonationInterruptsProtectedOverview() throws Exception {
		Scene scene = new Scene(1920, 1080);
		scene.waitForOverview();
		scene.launch(scene.subNodes.get(2).getLocalTranslation(), 0);
		scene.torpedoDetonated = true;
		scene.step(1f / 60);
		assertEquals("Explosion", scene.director.currentShotLabel(), "A hit must receive immediate coverage");
	}

	@Test
	void submarineDeathInterruptsProtectedOverview() throws Exception {
		Scene scene = new Scene(1920, 1080);
		scene.waitForOverview();
		scene.secondSubHp = 0;
		for (int frame = 0; frame < 10; frame++)
			scene.step(1f / 60);
		assertEquals("Sub Sinking", scene.director.currentShotLabel(),
				"A submarine's destruction must interrupt the overview's normal minimum hold");
	}

	@Test
	void imminentWeaponReplacesCurrentDistantTerminalApproach() throws Exception {
		Scene scene = new Scene(1920, 1080);
		int distantId = scene.nextTorpedoId;
		scene.launch(scene.subNodes.get(2).getLocalTranslation().add(500, 0, 0), 0);
		scene.step(1f / 60);
		assertEquals("Terminal Approach", scene.director.currentShotLabel());
		assertEquals(distantId, scene.trackedId);
		int imminentId = scene.nextTorpedoId;
		scene.launch(scene.subNodes.get(2).getLocalTranslation().add(100, 0, 0), 0);
		scene.step(1f / 60);
		assertEquals("Terminal Approach", scene.director.currentShotLabel());
		assertEquals(imminentId, scene.trackedId,
				"A newly imminent weapon must replace a distant approach even during its minimum hold");
	}

	@Test
	void removedTrackedWeaponMovesCoverageToExistingSubmarine() throws Exception {
		Scene scene = new Scene(1920, 1080);
		int weaponId = scene.nextTorpedoId;
		scene.launch(new Vector3f(-2000, -100, 1500), 0);
		for (int frame = 0; frame < 20 * 60 && !"Torpedo Track".equals(scene.director.currentShotLabel()); frame++)
			scene.step(1f / 60);
		assertEquals("Torpedo Track", scene.director.currentShotLabel());
		scene.torpedoNodes.remove(weaponId);
		scene.launches.remove(weaponId);
		scene.step(1f / 60);
		assertTrue(scene.subNodes.containsKey(scene.trackedId),
				"A vanished weapon must release its camera shot to an existing submarine");
		assertTrue(scene.position.length() > 500,
				"Removing a tracked torpedo must not point the camera at the world-origin fallback");
	}

	@Test
	void descentFromOverviewRetainsOverheadAltitudeDuringArrivalHold() throws Exception {
		Scene scene = new Scene(1920, 1080);
		scene.waitForOverview();
		for (int frame = 0; frame < 15 * 60; frame++) {
			float previousAltitude = scene.position.y;
			scene.step(1f / 60);
			if (OVERVIEW.equals(scene.director.currentShotLabel()))
				continue;
			assertTrue(previousAltitude > 100, "The battle overview must start above the water");
			assertTrue(scene.position.y > previousAltitude * .95f,
					"A smooth descent must begin at the completed overview's altitude");
			for (int holdFrame = 0; holdFrame < 25; holdFrame++) {
				scene.step(1f / 60);
				assertTrue(scene.position.y > 100,
						"The camera must remain overhead while water fades in during the arrival hold");
			}
			return;
		}
		throw new AssertionError("The battle overview never returned to a submarine shot");
	}

	@ParameterizedTest
	@CsvSource({"1920,1080", "1440,1080", "1080,1920"})
	void closeSubmarineShotsKeepTheHullVisibleThroughoutThePass(int width, int height) throws Exception {
		Scene scene = new Scene(width, height);
		for (var type : List.of(CinematicDirector.ShotType.IDLE_ORBIT, CinematicDirector.ShotType.IDLE_HERO))
			for (float heading : new float[] {0, 0.7f, 2.1f, 4.8f})
				for (float side : new float[] {-1, 1})
					for (float progress : new float[] {0, .25f, .5f, .75f, 1}) {
						scene.subNodes.get(1).setLocalRotation(node(Vector3f.ZERO, heading).getLocalRotation());
						frameCloseShot(scene, type, progress, side, scene.submarines());
						assertTrue(hullFits(scene.camera, scene.subNodes.get(1)),
								"Hull clipped in " + type + " at progress=" + progress + ", heading=" + heading
										+ ", side=" + side + ", viewport=" + width + "x" + height);
					}
	}

	@Test
	void closestSubmarineOrbitUsesTheViewportForReadableMarkings() throws Exception {
		Scene scene = new Scene(1920, 1080);
		for (float heading : new float[] {0, 0.7f, 2.1f, 4.8f})
			for (float side : new float[] {-1, 1}) {
				Node submarine = scene.subNodes.get(1);
				submarine.setLocalRotation(node(Vector3f.ZERO, heading).getLocalRotation());
				frameCloseShot(scene, CinematicDirector.ShotType.IDLE_ORBIT, .5f, side, scene.submarines());
				float[] bounds = projectedBounds(scene.camera, submarine, new Vector3f(-6, -34.15f, -3.6001f),
						new Vector3f(6, 38.95152f, 7.88f));
				float width = (bounds[2] - bounds[0]) / scene.camera.getWidth();
				assertTrue(width >= .8f && width <= 1f,
						"The closest beam view must show the full hull envelope at a readable size: " + width);
			}
	}

	@ParameterizedTest
	@CsvSource({"1920,1080", "1440,1080", "1080,1920"})
	void closeSurfaceShipShotsRetainRoomForTheLargerHull(int width, int height) throws Exception {
		Scene scene = new Scene(width, height);
		Node ship = scene.subNodes.get(1);
		var snapshot = new SubmarineSnapshot(1, "Surface ship", "SS", pose(ship, 1.1f), Velocity.ZERO, 0, Color.CYAN,
				false, 1000, 0, 0, 0, 0, 0, "", false, 0, List.of(), List.of(), List.of(), null, true);
		for (var type : List.of(CinematicDirector.ShotType.IDLE_ORBIT, CinematicDirector.ShotType.IDLE_HERO))
			for (float side : new float[] {-1, 1})
				for (float progress : new float[] {0, .5f, 1}) {
					frameCloseShot(scene, type, progress, side, List.of(snapshot));
					float[] bounds = projectedBounds(scene.camera, ship, new Vector3f(-17, -85, -38),
							new Vector3f(17, 85, 38));
					assertTrue(bounds[0] >= 0 && bounds[1] >= 0 && bounds[2] <= width && bounds[3] <= height,
							"Surface ship clipped in " + type + " at progress=" + progress + ", viewport=" + width + "x"
									+ height);
				}
	}

	@ParameterizedTest
	@CsvSource({"1920,960", "1920,1080", "1440,1080", "1080,1920"})
	void sunlitHeroPassStartsLowLookingUpIntoGodraysWhileKeepingHullInFrame(int width, int height) throws Exception {
		Scene scene = new Scene(width, height);
		scene.director.setSunDirection(new Vector3f(0.68f, -0.70f, 0.15f).normalizeLocal());
		Node sub = scene.subNodes.get(1);
		for (float depth : new float[] {-55f, -120f}) {
			for (float heading : new float[] {0f, 1.4f, 3.6f}) {
				sub.setLocalTranslation(0f, depth, 0f);
				sub.setLocalRotation(node(new Vector3f(0f, depth, 0f), heading).getLocalRotation());
				frameCloseShot(scene, CinematicDirector.ShotType.IDLE_HERO, 0f, 1f, scene.submarines());
				assertTrue(scene.position.y < scene.look.y,
						"Sunlit hero pass should open from below the bow looking up into the godrays");
				for (float progress : new float[] {0f, 0.25f, 0.5f, 0.75f, 1f}) {
					frameCloseShot(scene, CinematicDirector.ShotType.IDLE_HERO, progress, 1f, scene.submarines());
					assertTrue(hullFits(scene.camera, sub), "Submarine clipped in sunlit IDLE_HERO at depth=" + depth
							+ ", progress=" + progress + ", viewport=" + width + "x" + height);
				}
			}
		}
	}

	@ParameterizedTest
	@CsvSource({"1920,960", "1920,1080", "1440,1080", "1080,1920"})
	void firstDiveAfterOpeningOrbitsBeneathSubmarineLookingUpTowardsSun(int width, int height) throws Exception {
		Scene scene = new Scene(width, height);
		Vector3f sunDir = new Vector3f(0.68f, -0.70f, 0.15f).normalizeLocal();
		scene.director.setSunDirection(sunDir);
		Node sub = scene.subNodes.get(1);
		sub.setLocalTranslation(-600f, -32f, 200f);

		// Step past the 12 s opening fly-around and the 2 s slow-descent dive into the first orbit.
		for (int frame = 0; frame < (int) (14.6f * 60); frame++)
			scene.step(1f / 60f);

		assertEquals("Orbit", scene.director.currentShotLabel());
		assertEquals(CinematicDirector.OrbitIntent.UNDER_KEEL_SUN_ORBIT, scene.director.currentOrbitIntent());
		assertTrue(scene.position.y < sub.getLocalTranslation().y - 12f,
				"First underwater orbit should view from well below the submarine: camY=" + scene.position.y);
		assertTrue(scene.look.y > sub.getLocalTranslation().y + 3f,
				"First underwater orbit should tilt upward toward Snell's window and the sun");

		Vector3f towardSunXZ = new Vector3f(-sunDir.x, 0f, -sunDir.z).normalizeLocal();
		Vector3f viewXZ = scene.look.subtract(scene.position).setY(0f).normalizeLocal();
		assertTrue(viewXZ.dot(towardSunXZ) > 0.15f,
				"Under-keel orbit should look generally toward the sun azimuth: dot=" + viewXZ.dot(towardSunXZ));

		for (int frame = 0; frame < 6 * 60 && "Orbit".equals(scene.director.currentShotLabel()); frame++) {
			assertTrue(hullFits(scene.camera, sub), "Submarine clipped during first under-keel sun orbit at frame "
					+ frame + " in " + width + "x" + height);
			scene.step(1f / 60f);
		}
	}

	@Test
	void scriptedShowreelDescentIntroOpensFromUnderKeelIntoSnellsWindow() throws Exception {
		Scene scene = new Scene(1920, 960);
		Vector3f sunDir = new Vector3f(-0.65f, -0.72f, 0.22f).normalizeLocal();
		scene.director.setSunDirection(sunDir);
		scene.director.setScripted(true);
		scene.director.reseed(0x574e4f1ec676d60aL);
		Node sub = scene.subNodes.get(1);
		sub.setLocalTranslation(120f, -38f, -80f);

		scene.director.cue(CinematicDirector.ShotType.AERIAL, 1, -1, 8.5f, CinematicDirector.TransitionType.HARD_CUT,
				new Vector3f(120f, 0f, -80f), new Vector3f(800f, 180f, -600f));
		for (int f = 0; f < (int) (8.5f * 60); f++)
			scene.step(1f / 60f);

		scene.director.cue(CinematicDirector.ShotType.IDLE_HERO, 1, -1, 5.0f,
				CinematicDirector.TransitionType.SLOW_DESCENT, null, null);
		assertEquals(CinematicDirector.HeroIntent.DESCENT_SNELL_SILHOUETTE, scene.director.currentHeroIntent());

		// Advance past the 2.0 s dive spline to inspect the opening underwater hero composition.
		for (int f = 0; f < (int) (2.25f * 60); f++)
			scene.step(1f / 60f);

		assertTrue(scene.position.y < sub.getLocalTranslation().y - 14f,
				"Showreel intro dive should scoop well beneath the submarine: camY=" + scene.position.y);
		assertTrue(scene.look.y > sub.getLocalTranslation().y + 4f,
				"Showreel intro dive should look upward past the sail toward Snell's window");
		for (int f = 0; f < (int) (2.6f * 60); f++) {
			assertTrue(hullFits(scene.camera, sub), "Submarine clipped during scripted intro hero pass at frame " + f);
			scene.step(1f / 60f);
		}
	}

	@Test
	void idleDirectorPicksVariedCompositionsAndRespectsShallowSeabedClearance() throws Exception {
		Scene scene = new Scene(1920, 1080);
		scene.director.setSunDirection(new Vector3f(0.60f, -0.76f, 0.24f).normalizeLocal());
		scene.director.reseed(42L);
		scene.subNodes.get(1).setLocalTranslation(-800f, -35f, 0f);
		scene.subNodes.get(2).setLocalTranslation(800f, -45f, 0f);

		List<String> signatures = new ArrayList<>();
		String prevLabel = "";
		int prevSubject = -1;
		for (int frame = 0; frame < 95 * 60 && signatures.size() < 5; frame++) {
			scene.step(1f / 60f);
			String label = scene.director.currentShotLabel();
			if ("Opening".equals(label) || OVERVIEW.equals(label))
				continue;
			if (!label.equals(prevLabel) || scene.trackedId != prevSubject) {
				String intent = switch (label) {
				case "Orbit" -> "ORBIT:" + scene.director.currentOrbitIntent();
				case "Bow-quarter Pass" -> "HERO:" + scene.director.currentHeroIntent();
				case "Fly-by" -> "FLYBY:" + scene.director.currentFlyByIntent();
				default -> label;
				};
				if (!signatures.isEmpty()) {
					assertNotEquals(signatures.getLast(), intent,
							"Director should not repeat the exact same shot composition back-to-back: " + signatures);
				}
				signatures.add(intent);
				prevLabel = label;
				prevSubject = scene.trackedId;
			}
		}
		assertTrue(signatures.stream().distinct().count() >= 3,
				"Expected at least 3 distinct intentional compositions across 5 passes, got: " + signatures);

		// Every new OrbitIntent and HeroIntent must keep the hull fully inside the viewport.
		var orbitField = CinematicDirector.class.getDeclaredField("orbitIntent");
		orbitField.setAccessible(true);
		for (var intent : CinematicDirector.OrbitIntent.values()) {
			orbitField.set(scene.director, intent);
			for (float progress : new float[] {0f, 0.25f, 0.5f, 0.75f, 1f}) {
				frameCloseShot(scene, CinematicDirector.ShotType.IDLE_ORBIT, progress, 1f, scene.submarines());
				assertTrue(hullFits(scene.camera, scene.subNodes.get(1)),
						"Hull clipped in OrbitIntent." + intent + " at progress=" + progress);
			}
		}
		var heroField = CinematicDirector.class.getDeclaredField("heroIntent");
		heroField.setAccessible(true);
		for (var intent : CinematicDirector.HeroIntent.values()) {
			heroField.set(scene.director, intent);
			for (float progress : new float[] {0f, 0.25f, 0.5f, 0.75f, 1f}) {
				frameCloseShot(scene, CinematicDirector.ShotType.IDLE_HERO, progress, 1f, scene.submarines());
				assertTrue(hullFits(scene.camera, scene.subNodes.get(1)),
						"Hull clipped in HeroIntent." + intent + " at progress=" + progress);
			}
		}

		// Over a shallow -42 m shoal (sub at -32 m -> only 10 m keel clearance everywhere), under-keel
		// Snell shots must not be picked.
		TerrainMap shallowShoal = new TerrainMap(new double[] {-42, -42, -42, -42}, 2, 2, -2000, -2000, 4000);
		CinematicDirector shoalDirector = new CinematicDirector(scene::submarines, scene::torpedoes, scene.subNodes,
				scene.torpedoNodes, shallowShoal, scene.camera);
		shoalDirector.setSunDirection(new Vector3f(0.60f, -0.76f, 0.24f).normalizeLocal());
		shoalDirector.setScripted(true);
		shoalDirector.cue(CinematicDirector.ShotType.IDLE_ORBIT, 1, -1, 8f,
				CinematicDirector.TransitionType.SLOW_DESCENT, null, null);
		assertNotEquals(CinematicDirector.OrbitIntent.UNDER_KEEL_SUN_ORBIT, shoalDirector.currentOrbitIntent(),
				"Shallow seabed directly beneath keel should avoid under-keel orbit");
	}

	@Test
	void stageAxisPlacesConvergingSubmarinesInOppositeScreenDirections() throws Exception {
		Scene scene = new Scene(1920, 1080);
		scene.subNodes.put(1, node(new Vector3f(-650, -215, 0), FastMath.HALF_PI));
		scene.subNodes.put(2, node(new Vector3f(650, -215, 0), 3f * FastMath.HALF_PI));
		scene.director.setSunDirection(new Vector3f(0.55f, -0.78f, 0.30f).normalizeLocal());
		scene.director.setScripted(true);
		scene.director.reseed(7L);

		// Consume initial first-dive state, then compare standard midpoint orbit framing on each sub.
		scene.director.cue(CinematicDirector.ShotType.IDLE_FLY_BY, 1, -1, 4f, CinematicDirector.TransitionType.HARD_CUT,
				null, null);
		scene.step(1f / 60f);

		scene.director.cue(CinematicDirector.ShotType.IDLE_ORBIT, 1, -1, 8f, CinematicDirector.TransitionType.HARD_CUT,
				null, null);
		for (int i = 0; i < 4 * 60; i++)
			scene.step(1f / 60f);
		float travel1 = horizontalHullScreenDirection(scene.camera, scene.subNodes.get(1));

		scene.director.cue(CinematicDirector.ShotType.IDLE_ORBIT, 2, -1, 8f, CinematicDirector.TransitionType.HARD_CUT,
				null, null);
		for (int i = 0; i < 4 * 60; i++)
			scene.step(1f / 60f);
		float travel2 = horizontalHullScreenDirection(scene.camera, scene.subNodes.get(2));

		assertTrue(Math.abs(travel1) > 80f && Math.abs(travel2) > 80f,
				"Expected clear horizontal hull profiles on screen, got travel1=" + travel1 + ", travel2=" + travel2);
		assertTrue(travel1 * travel2 < 0f,
				"Converging adversaries across the 180-degree stage line must move in opposite screen directions (travel1="
						+ travel1 + ", travel2=" + travel2 + ")");
	}

	@Test
	void firingSolutionTriggersHunterEyelineFollowedByReverseShotOnPrey() throws Exception {
		Scene scene = new Scene(1920, 1080);
		scene.subNodes.put(1, node(new Vector3f(-700, -55, 0), FastMath.HALF_PI));
		scene.subNodes.put(2, node(new Vector3f(700, -65, 0), 3f * FastMath.HALF_PI));
		scene.sub1Heading = FastMath.HALF_PI;
		scene.sub2Heading = 3f * FastMath.HALF_PI;
		scene.director.setSunDirection(new Vector3f(0.58f, -0.77f, 0.25f).normalizeLocal());
		scene.director.reseed(19L);

		// Advance past Act I (12s opening flyaround + 4s into first underwater dive so canPreempt is true).
		for (int i = 0; i < 16 * 60; i++)
			scene.step(1f / 60f);

		// Submarine 1 acquires a firing solution on Submarine 2 at (700, 0) in sim coords.
		scene.sub1Solution = new FiringSolution(700.0, 0.0, 1.5 * Math.PI, 6.0, 0.82);
		scene.step(1f / 60f);
		assertEquals(1, scene.trackedId, "Target lock should cut to the hunting submarine");
		assertEquals("Bow-quarter Pass", scene.director.currentShotLabel());
		assertEquals(CinematicDirector.HeroIntent.HUNTER_EYELINE, scene.director.currentHeroIntent(),
				"Target lock hero shot should use HUNTER_EYELINE");

		// Let the smooth pan settle and verify the camera looks past Sub 1 downrange toward Sub 2.
		for (int i = 0; i < 150; i++)
			scene.step(1f / 60f);
		Vector3f camDirXZ = scene.look.subtract(scene.position).setY(0f).normalizeLocal();
		Vector3f toPreyXZ = scene.subNodes.get(2).getLocalTranslation()
				.subtract(scene.subNodes.get(1).getLocalTranslation()).setY(0f).normalizeLocal();
		assertTrue(camDirXZ.dot(toPreyXZ) > 0.70f,
				"Hunter eyeline should aim downrange toward the prey, dot=" + camDirXZ.dot(toPreyXZ));

		// Once the hunter eyeline shot finishes without a launch, the next cut must reverse onto Sub 2.
		boolean sawReverseOnPrey = false;
		for (int i = 0; i < 5 * 60; i++) {
			scene.step(1f / 60f);
			if (scene.trackedId == 2 && !OVERVIEW.equals(scene.director.currentShotLabel())) {
				sawReverseOnPrey = true;
				break;
			}
		}
		assertTrue(sawReverseOnPrey,
				"Expected shot/reverse-shot continuity to cut directly to hunted Submarine 2 after hunter eyeline");

		// Scripted showreel: a HARD_CUT from TACTICAL ("closing in") into HERO with secondaryId >= 0 ("target lock")
		// must select HUNTER_EYELINE rather than treating the hard cut as a surface dive.
		scene.director.setScripted(true);
		scene.director.reseed(42L);
		scene.director.cue(CinematicDirector.ShotType.CONTEXT_WIDE, 1, -1, 3f,
				CinematicDirector.TransitionType.HARD_CUT, null, null);
		scene.step(1f / 60f);
		scene.director.cue(CinematicDirector.ShotType.IDLE_HERO, 1, 2, 2.4f, CinematicDirector.TransitionType.HARD_CUT,
				null, null);
		assertEquals(CinematicDirector.HeroIntent.HUNTER_EYELINE, scene.director.currentHeroIntent(),
				"Hard cut from tactical overview to target-lock hero shot must use HUNTER_EYELINE");
	}

	@Test
	void activeSonarPingDuringHuntFramesExpandingPulseOrbit() throws Exception {
		Scene scene = new Scene(1920, 1080);
		scene.subNodes.put(1, node(new Vector3f(-900, -55, 0), FastMath.HALF_PI));
		scene.subNodes.put(2, node(new Vector3f(900, -65, 0), 3f * FastMath.HALF_PI));
		scene.sub1Heading = FastMath.HALF_PI;
		scene.sub2Heading = 3f * FastMath.HALF_PI;
		scene.director.reseed(23L);

		for (int i = 0; i < 16 * 60; i++)
			scene.step(1f / 60f);

		scene.sub2Ping = true;
		scene.step(1f / 60f);
		scene.sub2Ping = false;
		assertEquals("Ping", scene.director.currentShotLabel(),
				"Active sonar ping during quiet hunt should cut to Ping");
		assertEquals(2, scene.trackedId);

		// After transition settles, verify the camera actively orbits around Sub 2 rather than sitting static astern.
		for (int i = 0; i < 75; i++)
			scene.step(1f / 60f);
		Vector3f sub2Pos = scene.subNodes.get(2).getLocalTranslation();
		Vector3f startRel = scene.position.subtract(sub2Pos).setY(0f).normalizeLocal();
		for (int i = 0; i < 150; i++)
			scene.step(1f / 60f);
		Vector3f endRel = scene.position.subtract(sub2Pos).setY(0f).normalizeLocal();
		assertTrue(startRel.dot(endRel) < 0.94f,
				"Ping shot should orbit laterally around the pinging submarine to show pulse parallax");
	}

	@Test
	void underKeelOrbitDipsBeneathSubmarineIntoGodraysAndReturnsPeriodically() throws Exception {
		Scene scene = new Scene(1920, 960);
		Vector3f sunDir = new Vector3f(0.68f, -0.71f, 0.16f).normalizeLocal();
		scene.director.setSunDirection(sunDir);
		scene.director.setScripted(true);
		scene.director.reseed(101L);
		Node sub = scene.subNodes.get(1);
		sub.setLocalTranslation(0f, -34f, 0f);

		scene.director.cue(CinematicDirector.ShotType.IDLE_ORBIT, 1, -1, 6.0f,
				CinematicDirector.TransitionType.HARD_CUT, null, null);
		assertEquals(CinematicDirector.OrbitIntent.UNDER_KEEL_SUN_ORBIT, scene.director.currentOrbitIntent());

		frameCloseShot(scene, CinematicDirector.ShotType.IDLE_ORBIT, 0f, 1f, scene.submarines());
		float startY = scene.position.y;
		assertTrue(startY < sub.getLocalTranslation().y - 12f);

		frameCloseShot(scene, CinematicDirector.ShotType.IDLE_ORBIT, 0.42f, 1f, scene.submarines());
		float midY = scene.position.y;
		float upwardSin = scene.look.subtract(scene.position).normalizeLocal().y;
		assertTrue(midY < startY - 3f,
				"Orbit should dip deeper beneath the submarine mid-pass: startY=" + startY + ", midY=" + midY);
		assertTrue(upwardSin > 0.52f,
				"Mid-orbit beneath the keel should tilt steeply up into Snell's window and godrays: sin=" + upwardSin);
		assertEquals(0f, scene.camera.getLeft().y, 1e-4f, "Steep upward under-keel gaze must keep horizon level");
		assertTrue(hullFits(scene.camera, sub));

		frameCloseShot(scene, CinematicDirector.ShotType.IDLE_ORBIT, 1f, 1f, scene.submarines());
		assertTrue(scene.position.y > scene.look.y,
				"End of under-keel orbit should crest above the deck to reveal hull caustics");
		assertTrue(hullFits(scene.camera, sub));

		// Live autonomous director at realistic -90 m patrol depth should revisit UNDER_KEEL_SUN_ORBIT
		// periodically rather than only on the initial surface dive.
		Scene live = new Scene(1920, 1080);
		live.director.setSunDirection(sunDir);
		live.director.reseed(77L);
		live.subNodes.get(1).setLocalTranslation(-900f, -90f, 0f);
		live.subNodes.get(2).setLocalTranslation(900f, -95f, 0f);
		int underKeelVisits = 0;
		String lastShotKey = "";
		for (int frame = 0; frame < 110 * 60; frame++) {
			live.step(1f / 60f);
			String key = live.director.currentShotLabel() + ":" + live.trackedId + ":"
					+ live.director.currentOrbitIntent();
			if (!key.equals(lastShotKey)) {
				if ("Orbit".equals(live.director.currentShotLabel())
						&& live.director.currentOrbitIntent() == CinematicDirector.OrbitIntent.UNDER_KEEL_SUN_ORBIT) {
					underKeelVisits++;
				}
				lastShotKey = key;
			}
		}
		assertTrue(underKeelVisits >= 2,
				"Expected periodic under-keel sunlit orbits during patrol, got " + underKeelVisits);
	}

	@Test
	void splineTransitionsPreserveVelocityContinuityAndFrameSurfaceOnDivePass() throws Exception {
		Scene scene = new Scene(1920, 960);
		Vector3f sunDir = new Vector3f(-0.65f, -0.72f, 0.22f).normalizeLocal();
		scene.director.setSunDirection(sunDir);
		scene.director.setScripted(true);
		scene.director.reseed(0x574e4f1ec676d60aL);
		Node sub = scene.subNodes.get(1);
		sub.setLocalTranslation(120f, -38f, -80f);

		float dt = 1f / 60f;
		scene.director.cue(CinematicDirector.ShotType.AERIAL, 1, -1, 8.5f, CinematicDirector.TransitionType.HARD_CUT,
				new Vector3f(120f, 0f, -80f), new Vector3f(800f, 180f, -600f));
		Vector3f prevPos = null;
		Vector3f prevVel = null;
		for (int f = 0; f < (int) (8.5f * 60); f++) {
			scene.step(dt);
			if (prevPos != null) {
				prevVel = scene.position.subtract(prevPos).divideLocal(dt);
			}
			prevPos = scene.position.clone();
		}

		// Switch from AERIAL into the underwater dive hero spline: no position jump, no velocity reversal,
		// and no dead-stop freeze when the 2.0 s transition merges into the under-keel pass.
		scene.director.cue(CinematicDirector.ShotType.IDLE_HERO, 1, -1, 5.0f,
				CinematicDirector.TransitionType.SLOW_DESCENT, null, null);
		float minSpeedDuringDiveAndPass = Float.MAX_VALUE;
		float maxFrameAccelStep = 0f;
		for (int f = 0; f < (int) (5.0f * 60); f++) {
			scene.step(dt);
			Vector3f stepDelta = scene.position.subtract(prevPos);
			assertTrue(stepDelta.length() < 6.0f,
					"Camera jumped " + stepDelta.length() + " m in a single frame at f=" + f);
			Vector3f vel = stepDelta.divide(dt);
			minSpeedDuringDiveAndPass = Math.min(minSpeedDuringDiveAndPass, vel.length());
			if (prevVel != null) {
				maxFrameAccelStep = Math.max(maxFrameAccelStep, vel.distance(prevVel));
			}
			prevPos.set(scene.position);
			prevVel = vel;
		}
		assertTrue(minSpeedDuringDiveAndPass > 3.5f,
				"Camera should glide continuously through dive and under-keel pass without stopping, minSpeed="
						+ minSpeedDuringDiveAndPass);
		assertTrue(maxFrameAccelStep < 35f,
				"Spline transition produced an abrupt velocity snap: max dv=" + maxFrameAccelStep + " m/s per frame");
		assertTrue(scene.position.y < scene.look.y,
				"End of dive pass should still tilt upward past the submarine toward the surface");
	}

	@Test
	void shallowSurfaceBreakingDetonationFramesFromAboveWaterWhileDeepBlastStaysSubmerged() throws Exception {
		Scene scene = new Scene(1920, 960);
		scene.director.setScripted(true);
		scene.director.reseed(123L);

		// Surface-breaking blast at y = -2 m: camera must rise above the waves with full water surface visible.
		scene.director.cue(CinematicDirector.ShotType.DETONATION, 1001, 2, 3.2f,
				CinematicDirector.TransitionType.HARD_CUT, new Vector3f(250f, -2f, -180f), null);
		scene.step(1f / 60f);
		assertTrue(scene.position.y > 12f,
				"Shallow surface-breaking detonation should frame from above water, got camY=" + scene.position.y);
		assertEquals(1f, scene.director.waterOpacity(), 1e-4f,
				"Above-water detonation framing must keep the ocean surface visible");

		// Deep blast at y = -140 m: camera must remain underwater.
		scene.director.cue(CinematicDirector.ShotType.DETONATION, 1002, 2, 3.2f,
				CinematicDirector.TransitionType.HARD_CUT, new Vector3f(250f, -140f, -180f), null);
		scene.step(1f / 60f);
		assertTrue(scene.position.y <= -3f,
				"Deep underwater detonation must keep the camera submerged, got camY=" + scene.position.y);
	}

	@Test
	void smoothTransitionBetweenShotsOfARunningTorpedoKeepsTheCameraVelocity() throws Exception {
		Scene scene = new Scene(1920, 1080);
		scene.director.setScripted(true);
		scene.director.reseed(7L);
		int weaponId = scene.nextTorpedoId;
		scene.launch(new Vector3f(0, -100, 1500), 0);
		Node weapon = scene.torpedoNodes.get(weaponId);
		float dt = 1f / 60f;
		float speed = 25f; // the test torpedo heads along -Z

		scene.director.cue(CinematicDirector.ShotType.TORPEDO_CHASE, weaponId, 2, 6f,
				CinematicDirector.TransitionType.HARD_CUT, null, null);
		Vector3f prevPos = null;
		Vector3f prevVel = null;
		for (int f = 0; f < 60; f++) {
			weapon.move(0, 0, -speed * dt);
			scene.step(dt);
			if (prevPos != null)
				prevVel = scene.position.subtract(prevPos).divideLocal(dt);
			prevPos = scene.position.clone();
		}
		Vector3f chaseVel = prevVel.clone();
		assertEquals(speed, chaseVel.length(), 2f, "The chase camera should ride along with the torpedo");

		// Both shots ride with the same weapon, so the camera must keep its speed through the blend: the
		// torpedo's own motion is part of where the incoming shot is going, not something to catch up with.
		scene.director.cue(CinematicDirector.ShotType.TORPEDO_POV, weaponId, 2, 6f,
				CinematicDirector.TransitionType.SMOOTH_PAN, null, null);
		float maxVelocityStep = 0f;
		for (int f = 0; f < 90; f++) {
			weapon.move(0, 0, -speed * dt);
			scene.step(dt);
			Vector3f vel = scene.position.subtract(prevPos).divideLocal(dt);
			maxVelocityStep = Math.max(maxVelocityStep, vel.distance(prevVel));
			if (f < 3)
				assertTrue(vel.distance(chaseVel) < 1.5f, "The blend must set off at the outgoing camera's velocity, "
						+ chaseVel + ", but moved at " + vel + " on frame " + f);
			prevPos.set(scene.position);
			prevVel = vel;
		}
		assertTrue(maxVelocityStep < 3f,
				"The camera lurched during the blend: velocity changed by " + maxVelocityStep + " m/s in one frame");
	}

	@Test
	void torpedoLostDuringASmoothTransitionLeavesTheCameraAtRest() throws Exception {
		Scene scene = new Scene(1920, 1080);
		scene.director.setScripted(true);
		scene.director.reseed(7L);
		int weaponId = scene.nextTorpedoId;
		scene.launch(new Vector3f(0, -100, 1500), 0);
		Node weapon = scene.torpedoNodes.get(weaponId);
		float dt = 1f / 60f;
		float speed = 25f;

		scene.director.cue(CinematicDirector.ShotType.TORPEDO_CHASE, weaponId, 2, 6f,
				CinematicDirector.TransitionType.HARD_CUT, null, null);
		for (int f = 0; f < 60; f++) {
			weapon.move(0, 0, -speed * dt);
			scene.step(dt);
		}
		scene.director.cue(CinematicDirector.ShotType.TORPEDO_POV, weaponId, 2, 6f,
				CinematicDirector.TransitionType.SMOOTH_PAN, null, null);
		for (int f = 0; f < 6; f++) {
			weapon.move(0, 0, -speed * dt);
			scene.step(dt);
		}

		// The weapon goes while the blend is still running: the shot holds its last framing, and the blend must
		// settle onto it instead of being fed its own output back as the place to blend to.
		scene.torpedoNodes.remove(weaponId);
		scene.launches.remove(weaponId);
		Vector3f whenLost = scene.position.clone();
		for (int f = 0; f < 180; f++)
			scene.step(dt);
		assertTrue(scene.position.distance(whenLost) < 45f,
				"The camera ran away after its torpedo was lost, by " + scene.position.distance(whenLost) + " m");
		Vector3f settled = scene.position.clone();
		scene.step(dt);
		assertTrue(scene.position.distance(settled) < 0.01f, "The camera should be at rest once the blend is over");
	}

	@Test
	void targetLockToLaunchSmoothPanArcsClearOfHullAndSail() throws Exception {
		Scene scene = new Scene(1920, 960);
		scene.director.setSunDirection(new Vector3f(0.62f, -0.74f, 0.25f).normalizeLocal());
		scene.director.setScripted(true);
		scene.director.reseed(0x49bbecad0a6a3d1L);
		Node hunter = scene.subNodes.get(1);
		Node prey = scene.subNodes.get(2);
		hunter.setLocalTranslation(-2512f, -134f, 1085f);
		hunter.setLocalRotation(node(hunter.getLocalTranslation(), 0.25f).getLocalRotation());
		prey.setLocalTranslation(-2723f, -137f, -814f);
		scene.sub1Heading = 0.25f;

		float dt = 1f / 60f;
		scene.director.cue(CinematicDirector.ShotType.IDLE_HERO, 1, 2, 2.4f, CinematicDirector.TransitionType.HARD_CUT,
				null, null);
		for (int f = 0; f < (int) (2.4f * 60); f++)
			scene.step(dt);

		int weaponId = scene.nextTorpedoId;
		scene.launch(hunter.getLocalTranslation().add(0f, 0f, -34f), 0);
		scene.director.cue(CinematicDirector.ShotType.TORPEDO_LAUNCH, 1, weaponId, 5.2f,
				CinematicDirector.TransitionType.SMOOTH_PAN, null, null);

		float minAbeamClearance = Float.MAX_VALUE;
		for (int f = 0; f < (int) (1.8f * 60); f++) {
			scene.step(dt);
			Vector3f local = hunter.getLocalRotation().inverse()
					.mult(scene.position.subtract(hunter.getLocalTranslation()));
			if (Math.abs(local.y) <= 20f) {
				minAbeamClearance = Math.min(minAbeamClearance, Math.abs(local.x));
			}
		}
		assertTrue(minAbeamClearance >= 24f,
				"Smooth pan from target-lock astern to bow launch must arc laterally clear of the hull and sail, got minAbeamClearance="
						+ minAbeamClearance);
	}

	@Test
	void consecutiveScriptedIntrosDoNotRepeatUnderKeelSnellSilhouette() throws Exception {
		Scene scene = new Scene(1920, 960);
		scene.director.setSunDirection(new Vector3f(-0.65f, -0.72f, 0.22f).normalizeLocal());
		scene.director.setScripted(true);
		scene.director.reseed(0x49bbecad0a6a3d1L);
		scene.subNodes.get(1).setLocalTranslation(-2780f, -78f, 2333f);
		scene.subNodes.get(2).setLocalTranslation(-4597f, -89f, -2387f);

		scene.director.cue(CinematicDirector.ShotType.AERIAL, 1, -1, 8.5f, CinematicDirector.TransitionType.HARD_CUT,
				new Vector3f(-2780f, 0f, 2333f), new Vector3f(-3100f, 443f, -6450f));
		scene.step(1f / 60f);
		scene.director.cue(CinematicDirector.ShotType.IDLE_HERO, 1, -1, 5.0f,
				CinematicDirector.TransitionType.SLOW_DESCENT, null, null);
		assertEquals(CinematicDirector.HeroIntent.DESCENT_SNELL_SILHOUETTE, scene.director.currentHeroIntent());

		// Immediately introducing the second submarine via IDLE_ORBIT should contrast with a dorsal/beam pass
		// rather than repeating a second backlit under-keel Snell's-window silhouette back-to-back.
		scene.director.cue(CinematicDirector.ShotType.IDLE_ORBIT, 2, -1, 5.4f,
				CinematicDirector.TransitionType.HARD_CUT, null, null);
		assertNotEquals(CinematicDirector.OrbitIntent.UNDER_KEEL_SUN_ORBIT, scene.director.currentOrbitIntent());

		// After a tactical overview beat separates the scenes, a dedicated mid-hunt sunlit orbit is eligible again.
		scene.director.cue(CinematicDirector.ShotType.CONTEXT_WIDE, 1, -1, 3.0f,
				CinematicDirector.TransitionType.HARD_CUT, null, null);
		scene.director.cue(CinematicDirector.ShotType.IDLE_ORBIT, 2, -1, 5.8f,
				CinematicDirector.TransitionType.HARD_CUT, null, null);
		assertEquals(CinematicDirector.OrbitIntent.UNDER_KEEL_SUN_ORBIT, scene.director.currentOrbitIntent());
	}

	@Test
	void sternKillDetonationAndSinkingStayCloserToVictimThanBlastBubbleCloud() throws Exception {
		Scene scene = new Scene(1920, 960);
		scene.director.setSunDirection(new Vector3f(0.55f, -0.78f, 0.30f).normalizeLocal());
		scene.director.setScripted(true);
		scene.director.reseed(0x49bbecad0a6a3d1L);
		Node victim = scene.subNodes.get(2);
		Vector3f victimPos = new Vector3f(0f, -172f, 0f);
		victim.setLocalTranslation(victimPos);
		victim.setLocalRotation(node(victimPos, FastMath.HALF_PI).getLocalRotation()); // heading +X (East)
		scene.sub2Heading = FastMath.HALF_PI;
		Vector3f sternBlast = new Vector3f(-35f, -172f, 0f);

		// Establish an outgoing broadside camera on the +Z side before the fatal stern detonation.
		scene.director.cue(CinematicDirector.ShotType.IDLE_ORBIT, 2, -1, 3.0f,
				CinematicDirector.TransitionType.HARD_CUT, null, null);
		for (int f = 0; f < 60; f++)
			scene.step(1f / 60f);

		scene.director.cue(CinematicDirector.ShotType.DETONATION, 2001, 2, 3.2f,
				CinematicDirector.TransitionType.HARD_CUT, sternBlast, null);
		for (int f = 0; f < (int) (3.2f * 60); f++)
			scene.step(1f / 60f);
		assertTrue(scene.position.distance(victimPos) < scene.position.distance(sternBlast),
				"End of stern detonation must orbit onto the hull side rather than behind the stern bubble cloud");

		scene.secondSubHp = 0;
		scene.director.cue(CinematicDirector.ShotType.SUB_DEATH, 2, -1, 5.0f,
				CinematicDirector.TransitionType.SMOOTH_PAN, null, null);
		for (int f = 0; f < (int) (5.0f * 60); f++) {
			scene.step(1f / 60f);
			assertTrue(scene.position.distance(victimPos) + 6f < scene.position.distance(sternBlast),
					"Sinking shot camera crossed behind the stern detonation bubble cloud at frame " + f);
		}
	}

	private static float horizontalHullScreenDirection(Camera camera, Node subNode) {
		Vector3f bow = subNode.getLocalRotation().mult(new Vector3f(0f, -33f, 0f))
				.addLocal(subNode.getLocalTranslation());
		Vector3f stern = subNode.getLocalRotation().mult(new Vector3f(0f, 33f, 0f))
				.addLocal(subNode.getLocalTranslation());
		return camera.getScreenCoordinates(bow).x - camera.getScreenCoordinates(stern).x;
	}

	private static void frameCloseShot(
		Scene scene, CinematicDirector.ShotType type, float progress, float side, List<SubmarineSnapshot> subjects)
			throws Exception {
		var shot = CinematicDirector.class.getDeclaredField("currentShot");
		shot.setAccessible(true);
		shot.set(scene.director,
				new CinematicDirector.Shot(type, 1, -1, 10, 0, CinematicDirector.TransitionType.HARD_CUT));
		for (var entry : Map.of("shotTimer", progress * 10, "closePassDelay", 0f, "closeOrbitSide", side).entrySet()) {
			var field = CinematicDirector.class.getDeclaredField(entry.getKey());
			field.setAccessible(true);
			field.setFloat(scene.director, entry.getValue());
		}
		var compute = CinematicDirector.class.getDeclaredMethod(
				type == CinematicDirector.ShotType.IDLE_ORBIT ? "computeCloseOrbit" : "computeHeroPass", List.class,
				Vector3f.class, Vector3f.class);
		compute.setAccessible(true);
		compute.invoke(scene.director, subjects, scene.position, scene.look);
		scene.aimCamera();
	}

	private static float[] projectedBounds(Camera camera, Node subject, Vector3f minimum, Vector3f maximum) {
		float[] bounds = {Float.POSITIVE_INFINITY, Float.POSITIVE_INFINITY, Float.NEGATIVE_INFINITY,
				Float.NEGATIVE_INFINITY};
		for (float x : new float[] {minimum.x, maximum.x})
			for (float y : new float[] {minimum.y, maximum.y})
				for (float z : new float[] {minimum.z, maximum.z}) {
					Vector3f point = subject.getLocalRotation().mult(new Vector3f(x, y, z))
							.addLocal(subject.getLocalTranslation());
					assertTrue(
							point.subtract(camera.getLocation()).dot(camera.getDirection()) > camera.getFrustumNear(),
							"The hull must stay in front of the camera");
					Vector3f screen = camera.getScreenCoordinates(point);
					bounds[0] = Math.min(bounds[0], screen.x);
					bounds[1] = Math.min(bounds[1], screen.y);
					bounds[2] = Math.max(bounds[2], screen.x);
					bounds[3] = Math.max(bounds[3], screen.y);
				}
		return bounds;
	}

	private static void assertHullFits(Camera camera, Node node) {
		assertTrue(hullFits(camera, node), "Submarine hull clipped in " + camera.getWidth() + "x" + camera.getHeight());
	}

	private static boolean hullFits(Camera camera, Node node) {
		// The current 73m hull and sail fit inside this conservative body-space box.
		for (float x : new float[] {-6, 6})
			for (float y : new float[] {-35, 40})
				for (float z : new float[] {-4, 8}) {
					Vector3f world = node.getLocalRotation().mult(new Vector3f(x, y, z))
							.addLocal(node.getLocalTranslation());
					Vector3f screen = camera.getScreenCoordinates(world);
					float depth = world.subtract(camera.getLocation()).dot(camera.getDirection());
					if (depth <= camera.getFrustumNear() || screen.x < 0 || screen.x > camera.getWidth() || screen.y < 0
							|| screen.y > camera.getHeight())
						return false;
				}
		return true;
	}

	private static final class Scene {
		final Camera camera;
		final CinematicDirector director;
		final Map<Integer, Node> subNodes = new HashMap<>();
		final Map<Integer, Node> torpedoNodes = new HashMap<>();
		final Map<Integer, Double> launches = new HashMap<>();
		final Vector3f position = new Vector3f();
		final Vector3f look = new Vector3f();
		int trackedId;
		int nextTorpedoId = 1000;
		int secondSubHp = 1000;
		boolean torpedoDetonated;
		float sub1Heading = 1.1f;
		float sub2Heading = 3.7f;
		FiringSolution sub1Solution;
		boolean sub2Ping;

		Scene(int width, int height) throws Exception {
			camera = new Camera(width, height);
			camera.setFrustumPerspective(45, width / (float) height, 1, 30000);
			subNodes.put(1, node(new Vector3f(-2000, -80, 0), 1.1f));
			subNodes.put(2, node(new Vector3f(2000, -120, 0), 3.7f));
			director = new CinematicDirector(this::submarines, this::torpedoes, subNodes, torpedoNodes, null, camera);
		}

		void launch(Vector3f position, double time) {
			torpedoNodes.put(nextTorpedoId, node(position, 0));
			launches.put(nextTorpedoId, time);
			nextTorpedoId++;
		}

		void expireTorpedoes(double beforeTime) {
			launches.entrySet().removeIf(entry -> {
				if (entry.getValue() >= beforeTime)
					return false;
				torpedoNodes.remove(entry.getKey());
				return true;
			});
		}

		void step(float dt) {
			trackedId = director.update(dt, position, look);
			aimCamera();
		}

		void aimCamera() {
			camera.setLocation(position);
			float vertical = look.subtract(position).normalizeLocal().dot(Vector3f.UNIT_Y);
			camera.lookAt(look, (vertical < -.7f || vertical > .995f) ? new Vector3f(0, 0, -1) : Vector3f.UNIT_Y);
			camera.update();
		}

		void waitForOverview() {
			for (int frame = 0; frame < 70 * 60; frame++) {
				step(1f / 60);
				if (OVERVIEW.equals(director.currentShotLabel()))
					return;
			}
			throw new AssertionError("The director never showed a battle overview");
		}

		List<SubmarineSnapshot> submarines() {
			return List.of(submarine(1, subNodes.get(1), sub1Heading, 1000, sub1Solution, false),
					submarine(2, subNodes.get(2), sub2Heading, secondSubHp, null, sub2Ping));
		}

		List<TorpedoSnapshot> torpedoes() {
			List<TorpedoSnapshot> result = new ArrayList<>();
			for (var entry : torpedoNodes.entrySet()) {
				result.add(new TorpedoSnapshot(entry.getKey(), 1, pose(entry.getValue(), 0), Velocity.ZERO, 20,
						Color.CYAN, 1000, torpedoDetonated, !torpedoDetonated, 0, false, Double.NaN, Double.NaN,
						Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN,
						Double.NaN, ""));
			}
			return result;
		}
	}

	private static Node node(Vector3f point, float heading) {
		Node node = new Node();
		node.setLocalTranslation(point);
		node.setLocalRotation(new Quaternion().fromAngles(-FastMath.HALF_PI, FastMath.PI - heading, 0));
		return node;
	}

	private static Pose pose(Node node, float heading) {
		Vector3f p = node.getLocalTranslation();
		return Pose.at(p.x, -p.z, p.y, heading);
	}

	private static SubmarineSnapshot submarine(
		int id, Node node, float heading, int hp, FiringSolution solution, boolean pingRequested) {
		return new SubmarineSnapshot(id, "Test" + id, "TS", pose(node, heading), Velocity.ZERO, 0, Color.CYAN, false,
				hp, 0, 0, 0, 0, 0, "", pingRequested, 0, List.of(), List.of(), List.of(), solution, false);
	}

}
