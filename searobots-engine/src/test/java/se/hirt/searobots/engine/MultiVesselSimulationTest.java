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
package se.hirt.searobots.engine;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import se.hirt.searobots.api.*;
import se.hirt.searobots.engine.replay.ReplayReader;
import se.hirt.searobots.engine.replay.ReplayWriter;
import se.hirt.searobots.engine.ships.DefaultAttackSub;
import se.hirt.searobots.engine.ships.SimpleTorpedoController;
import se.hirt.searobots.engine.ships.TargetDrone;
import se.hirt.searobots.engine.ships.claude.ClaudeAttackSub;
import se.hirt.searobots.engine.ships.codex.CodexAttackSub;
import se.hirt.searobots.engine.ships.gemini.GeminiAttackSub;

import java.awt.Color;
import java.io.IOException;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class MultiVesselSimulationTest {

	@Test
	void matchDecidedIgnoresSurvivingSurfaceShipsOnceCombatantsDecided() {
		var sub1 = entity(0, VehicleConfig.submarine(), 1000);
		var sub2 = entity(1, VehicleConfig.submarine(), 1000);
		var sub3 = entity(2, VehicleConfig.submarine(), 1000);
		var ship1 = entity(3, VehicleConfig.surfaceShip(), 1000);
		var ship2 = entity(4, VehicleConfig.surfaceShip(), 1000);
		var fleet = List.of(sub1, sub2, sub3, ship1, ship2);

		assertFalse(SimulationLoop.matchDecided(fleet, List.of()), "3 subs + 2 ships alive: undecided");

		sub3.setHp(0);
		assertFalse(SimulationLoop.matchDecided(fleet, List.of()), "2 subs + 2 ships alive: undecided");

		sub2.setHp(0);
		assertTrue(SimulationLoop.matchDecided(fleet, List.of()),
				"1 sub + 2 surface ships alive and no torpedoes: decided");

		var liveTorp = new TorpedoEntity(1000, 0, VehicleConfig.torpedo(), new SimpleTorpedoController(),
				new Vec3(0, 0, -100), 0, 0, 10, Color.GREEN);
		assertFalse(SimulationLoop.matchDecided(fleet, List.of(liveTorp)),
				"Live torpedo must delay match end even with 1 sub remaining");

		sub1.setHp(0);
		assertTrue(SimulationLoop.matchDecided(fleet, List.of()),
				"0 subs + 2 surface ships alive and no torpedoes: decided");
	}

	@Test
	void matchDecidedTargetPracticeContinuesUntilSurfaceShipsSunk() {
		var sub = entity(0, VehicleConfig.submarine(), 1000);
		var ship1 = entity(1, VehicleConfig.surfaceShip(), 1000);
		var ship2 = entity(2, VehicleConfig.surfaceShip(), 1000);
		var fleet = List.of(sub, ship1, ship2);

		assertFalse(SimulationLoop.matchDecided(fleet, List.of()), "1 sub + 2 ships: target practice continues");

		ship1.setHp(0);
		assertFalse(SimulationLoop.matchDecided(fleet, List.of()), "1 sub + 1 ship: target practice continues");

		ship2.setHp(0);
		assertTrue(SimulationLoop.matchDecided(fleet, List.of()),
				"1 sub + 0 ships alive and no torpedoes: target practice complete");

		var liveTorp = new TorpedoEntity(1000, 0, VehicleConfig.torpedo(), new SimpleTorpedoController(),
				new Vec3(0, 0, -100), 0, 0, 10, Color.GREEN);
		assertFalse(SimulationLoop.matchDecided(fleet, List.of(liveTorp)),
				"Live torpedo keeps target practice open until resolved");
	}

	@Test
	void matchDecidedSoloVesselNeverEndsEarly() {
		var sub = entity(0, VehicleConfig.submarine(), 1000);
		assertFalse(SimulationLoop.matchDecided(List.of(sub), List.of()));
		sub.setHp(0);
		assertFalse(SimulationLoop.matchDecided(List.of(sub), List.of()));
	}

	@Test
	void customColorsAndSurfaceSpawnRulesAndNameDisambiguation() {
		var world = GeneratedWorld.deepFlat(5);
		var shortWorld = new GeneratedWorld(world.config().withMatchDurationTicks(3), world.terrain(),
				world.thermalLayers(), world.currentField(), world.spawnPoints());

		// Surface controller that attempts to launch a torpedo on tick 0 to verify 0 torpedo loadout
		SubmarineController aggressiveSurfaceShip = new SubmarineController() {
			@Override
			public String name() {
				return "Ship Drone";
			}

			@Override
			public void onTick(SubmarineInput input, SubmarineOutput output) {
				output.launchTorpedo(new TorpedoLaunchCommand(0, 0, 10, ""));
			}
		};

		List<SubmarineController> controllers = List.of(new GeminiAttackSub(), new ClaudeAttackSub(),
				new CodexAttackSub(), new TargetDrone(), aggressiveSurfaceShip);
		List<VehicleConfig> vehicles = List.of(VehicleConfig.submarine(), VehicleConfig.submarine(),
				VehicleConfig.submarine(), VehicleConfig.surfaceShip(), VehicleConfig.surfaceShip());
		Color cyan = new Color(80, 220, 220);
		Color orange = new Color(255, 125, 45);
		Color silver = new Color(210, 220, 230);
		Color gold = new Color(255, 180, 40);
		// Include a null entry at slot 2 to verify fallback to default palette
		List<Color> colors = Arrays.asList(cyan, orange, null, silver, gold);

		var frames = new ArrayList<List<SubmarineSnapshot>>();
		var torpFrames = new ArrayList<List<TorpedoSnapshot>>();
		var sim = new SimulationLoop();
		sim.setSpeedMultiplier(1e9);
		sim.run(shortWorld, controllers, vehicles, null, colors, new SimulationListener() {
			@Override
			public void onTick(long tick, List<SubmarineSnapshot> submarines, List<TorpedoSnapshot> torpedoes) {
				frames.add(List.copyOf(submarines));
				torpFrames.add(List.copyOf(torpedoes));
			}

			@Override
			public void onMatchEnd() {
			}
		});

		assertEquals(3, frames.size());
		var first = frames.getFirst();
		assertEquals(5, first.size());

		// Custom colors propagated, null slot fell back to Blue (SUB_COLORS[2])
		assertEquals(cyan, first.get(0).color());
		assertEquals(orange, first.get(1).color());
		assertEquals(new Color(80, 140, 255), first.get(2).color());
		assertEquals(silver, first.get(3).color());
		assertEquals(gold, first.get(4).color());

		// Submarines spawn underwater with full torpedoes
		for (int i = 0; i < 3; i++) {
			assertFalse(first.get(i).surfaceLocked());
			assertTrue(first.get(i).pose().position().z() < -50.0, "Sub " + i + " should spawn underwater");
			assertEquals(shortWorld.config().torpedoCount(), first.get(i).torpedoesRemaining());
		}

		// Surface ships spawn at z=0 with 0 torpedoes and cannot launch any
		var last = frames.getLast();
		for (int i = 3; i < 5; i++) {
			assertTrue(first.get(i).surfaceLocked());
			assertEquals(0.0, first.get(i).pose().position().z(), 1e-6, "Surface ship " + i + " must start at z=0");
			assertEquals(0, first.get(i).torpedoesRemaining(), "Surface ship " + i + " must have 0 torpedoes");
			assertEquals(0, last.get(i).torpedoesRemaining(), "Surface ship " + i + " must stay at 0 torpedoes");
		}
		assertTrue(torpFrames.stream().flatMap(List::stream).noneMatch(t -> t.ownerId() == 3 || t.ownerId() == 4),
				"Surface ships must not launch phantom torpedoes");

		// Duplicate names disambiguated; unique names preserved
		assertEquals(new GeminiAttackSub().name(), first.get(0).name());
		assertEquals(new ClaudeAttackSub().name(), first.get(1).name());
		assertEquals(new CodexAttackSub().name(), first.get(2).name());
		assertEquals("Ship Drone 1", first.get(3).name());
		assertEquals("Ship Drone 2", first.get(4).name());

		// MatchOutcome reports 0 torpedoes fired for surface ships (starting loadout is 0)
		// and matches actual torpedoes expended for combat submarines
		var outcome = sim.matchOutcome();
		assertNotNull(outcome);
		assertEquals(5, outcome.controllers().size());
		for (int i = 0; i < 3; i++) {
			int expectedFired = shortWorld.config().torpedoCount() - last.get(i).torpedoesRemaining();
			assertEquals(expectedFired, outcome.controllers().get(i).torpedoesFired(),
					"Submarine " + i + " MatchOutcome torpedoesFired must match expended count");
		}
		for (int i = 3; i < 5; i++) {
			assertEquals(0, outcome.controllers().get(i).torpedoesFired(),
					"Surface ship " + i + " must not report phantom torpedoes fired");
		}
	}

	@Test
	void duplicateLongAndThrowingControllerNamesAreSafelyDisambiguatedWithinLimit() {
		var world = GeneratedWorld.deepFlat(3);
		var shortWorld = new GeneratedWorld(world.config().withMatchDurationTicks(2), world.terrain(),
				world.thermalLayers(), world.currentField(), world.spawnPoints());

		SubmarineController longA = new SubmarineController() {
			@Override
			public String name() {
				return "VeryLongControllerName\t" + "X".repeat(60);
			}

			@Override
			public void onTick(SubmarineInput input, SubmarineOutput output) {
			}
		};
		SubmarineController longB = new SubmarineController() {
			@Override
			public String name() {
				return "VeryLongControllerName\t" + "X".repeat(60);
			}

			@Override
			public void onTick(SubmarineInput input, SubmarineOutput output) {
			}
		};
		SubmarineController throwingName = new SubmarineController() {
			@Override
			public String name() {
				throw new RuntimeException("name() failure");
			}

			@Override
			public void onTick(SubmarineInput input, SubmarineOutput output) {
			}
		};

		var firstFrame = new ArrayList<SubmarineSnapshot>();
		var sim = new SimulationLoop();
		sim.setSpeedMultiplier(1e9);
		sim.run(shortWorld, List.of(longA, longB, throwingName),
				List.of(VehicleConfig.submarine(), VehicleConfig.submarine(), VehicleConfig.submarine()),
				new SimulationListener() {
					@Override
					public void onTick(long tick, List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps) {
						if (firstFrame.isEmpty()) {
							firstFrame.addAll(subs);
						}
					}

					@Override
					public void onMatchEnd() {
					}
				});

		assertEquals(3, firstFrame.size());
		assertTrue(firstFrame.get(0).name().endsWith(" 1"));
		assertTrue(firstFrame.get(1).name().endsWith(" 2"));
		assertTrue(firstFrame.get(0).name().length() <= SubmarineEntity.MAX_NAME_LENGTH);
		assertTrue(firstFrame.get(1).name().length() <= SubmarineEntity.MAX_NAME_LENGTH);
		assertNotEquals(firstFrame.get(0).name(), firstFrame.get(1).name());
		assertFalse(firstFrame.get(2).name().isBlank());
	}

	@Test
	void multiVesselMatchWithCustomColorsAndSurfaceShipsRoundTripsThroughReplay(@TempDir
	Path dir) throws IOException {
		MatchConfig config = MatchConfig.withDefaults(42L).withMatchDurationTicks(20).withSubmarineCount(5);
		var world = new WorldGenerator().generate(config);

		List<SubmarineController> controllers = List.of(new GeminiAttackSub(), new ClaudeAttackSub(),
				new DefaultAttackSub(), new TargetDrone(), new TargetDrone());
		List<VehicleConfig> vehicles = List.of(VehicleConfig.submarine(), VehicleConfig.submarine(),
				VehicleConfig.submarine(), VehicleConfig.surfaceShip(), VehicleConfig.surfaceShip());
		List<Color> colors = List.of(new Color(80, 220, 220), new Color(255, 125, 45), new Color(200, 80, 220),
				new Color(210, 220, 230), new Color(255, 180, 40));

		Path replayFile = dir.resolve("ffa-5.srl");
		var liveFrames = new ArrayList<List<SubmarineSnapshot>>();
		var sim = new SimulationLoop();
		sim.setSpeedMultiplier(1e9);
		try (var writer = new ReplayWriter(config, world.spawnPoints(), replayFile)) {
			var capture = new SimulationListener() {
				@Override
				public void onTick(long tick, List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps) {
					liveFrames.add(List.copyOf(subs));
				}

				@Override
				public void onMatchEnd() {
				}
			};
			sim.run(world, controllers, vehicles, null, colors, SimulationListeners.composite(capture, writer));
		}

		var reader = new ReplayReader(replayFile);
		var header = reader.header();
		assertEquals(5, header.submarines().size());
		assertEquals(5, header.toMatchConfig().submarineCount());
		assertEquals("Ship Drone 1", header.submarines().get(3).name());
		assertEquals("Ship Drone 2", header.submarines().get(4).name());
		assertTrue(header.submarines().get(3).surfaceLocked());
		assertTrue(header.submarines().get(4).surfaceLocked());
		assertEquals(0.0, header.submarines().get(3).spawnZ(), 1e-6);
		assertEquals(0.0, header.submarines().get(4).spawnZ(), 1e-6);

		var replayedFrames = new ArrayList<List<SubmarineSnapshot>>();
		reader.replay(new SimulationListener() {
			@Override
			public void onTick(long tick, List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps) {
				replayedFrames.add(List.copyOf(subs));
			}

			@Override
			public void onMatchEnd() {
			}
		});

		assertEquals(liveFrames.size(), replayedFrames.size());
		for (int i = 0; i < 5; i++) {
			assertEquals(colors.get(i).getRGB(), replayedFrames.getFirst().get(i).color().getRGB(),
					"Custom color must round-trip for vessel " + i);
			assertEquals(liveFrames.getFirst().get(i).name(), replayedFrames.getFirst().get(i).name());
			assertEquals(liveFrames.getFirst().get(i).surfaceLocked(),
					replayedFrames.getFirst().get(i).surfaceLocked());
		}
	}

	private static SubmarineEntity entity(int id, VehicleConfig cfg, int hp) {
		var e = new SubmarineEntity(cfg, id, null, "Vessel " + id, new Vec3(id * 1000.0, 0, -100), 0, Color.GREEN,
				1000);
		e.setHp(hp);
		return e;
	}
}
