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
package se.hirt.searobots.viewer.showreel;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.time.LocalTime;
import java.util.List;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

import se.hirt.searobots.viewer.showreel.MatchIndex.Kind;
import se.hirt.searobots.viewer.showreel.ShowreelPlan.Beat;
import se.hirt.searobots.viewer.showreel.ShowreelPlan.Card;
import se.hirt.searobots.viewer.showreel.ShowreelPlan.Entry;
import se.hirt.searobots.viewer.showreel.ShowreelPlan.Shot;

class ShowreelPlanTest {
	private static TerrainSurvey survey;
	private static MatchIndex index;

	@BeforeAll
	static void play() {
		survey = new TerrainSurvey(SyntheticMatch.terrain());
		index = new MatchIndex(survey, SyntheticMatch.RATE);
		SyntheticMatch.play(index);
	}

	@Test
	void surveyFindsTheIslandAndRatesTheRidgeAboveOpenWater() {
		assertEquals(1, survey.islands().size());
		assertEquals(150, survey.islands().getFirst().peak(), 1);
		double ridge = survey.sceneryAt(0, 150, -150).score();
		double open = survey.sceneryAt(-5000, -5000, -150).score();
		assertTrue(ridge > open + 0.2, "The ridge (" + ridge + ") should rate well above open water (" + open + ")");
	}

	@Test
	void indexRecordsTheStrikeInOrder() {
		var launch = index.events(Kind.LAUNCH);
		assertEquals(2, launch.size(), "A pair");
		assertEquals(SyntheticMatch.LAUNCH, launch.getFirst().tick());
		assertEquals(0, launch.getFirst().other(), "The launcher");
		var terminal = index.events(Kind.TERMINAL).getFirst();
		var blast = index.events(Kind.DETONATION).getFirst();
		var death = index.events(Kind.DEATH).getFirst();
		assertTrue(terminal.tick() > SyntheticMatch.LAUNCH && terminal.tick() < SyntheticMatch.BLAST);
		assertEquals(SyntheticMatch.BLAST, blast.tick());
		assertEquals(1, blast.other(), "The nearest submarine is the target");
		assertEquals(SyntheticMatch.BLAST, death.tick());
		assertEquals(1, death.subject());
		assertTrue(index.hit(SyntheticMatch.TORPEDO));
		assertFalse(index.hit(SyntheticMatch.STRAGGLER), "Arriving at the wreck after the kill is not a hit");
		assertEquals(SyntheticMatch.END, index.endTick());
		assertFalse(index.events(Kind.PING).isEmpty());
	}

	@Test
	void scenicWindowsFollowTheRidge() {
		var windows = index.scenicWindows(0.5, 4L * SyntheticMatch.RATE);
		assertFalse(windows.isEmpty(), "Cruising along the ridge should be scenic");
		assertEquals(0, windows.getFirst().subId(), "Claude cruises along the ridge; Codex waits in open water");
	}

	@Test
	void speedRampsIntegrateToTheirTicks() {
		var beat = new Beat("ramp", Shot.TACTICAL, -1, -1, 4, 1000, 30, 5, Entry.CUT, Card.NONE, null, true, false,
				null, null);
		assertEquals(30 * 4 - (30 - 5) * 4 / 2.0, beat.simSecondsAt(4), 1e-9);
		assertEquals(1000 + Math.round(70.0 * 50), beat.toTick(50));
		assertEquals(17.5, beat.speedAt(2), 1e-9);
		assertEquals(0, beat.simSecondsAt(-1), 1e-9);
	}

	@Test
	void planTellsTheStoryInOrder() {
		var plan = ShowreelPlan.create(index, 42, 85, LocalTime.of(15, 0));
		List<Beat> beats = plan.beats();
		assertEquals(Shot.AERIAL, beats.getFirst().shot());
		assertEquals(Card.TITLE, beats.getFirst().card());
		assertEquals(Entry.FADE_IN, beats.getFirst().entry());
		assertEquals(Shot.OUTRO, beats.getLast().shot());
		assertEquals(Card.END, beats.getLast().card());
		assertTrue(plan.length() > 40 && plan.length() < 90, "Length " + plan.length());

		// Simulation time never runs backwards
		for (int i = 1; i < beats.size(); i++)
			assertTrue(beats.get(i).fromTick() >= beats.get(i - 1).toTick(plan.tickRateHz()) - 1,
					"Beat " + beats.get(i).label() + " starts before " + beats.get(i - 1).label() + " ends");

		Beat launch = find(beats, Shot.LAUNCH);
		assertTrue(launch.fromTick() <= SyntheticMatch.LAUNCH, "The launch shot opens before the launch");
		assertNotNull(launch.caption());
		assertFalse(launch.caption().contains("fires a pair"),
				"Launch caption should not assume a tight pair: " + launch.caption());
		int launchIdx = beats.indexOf(launch);
		assertTrue(launchIdx > 0, "Launch is preceded by hunt/suspense beats");
		Beat preLaunch = beats.get(launchIdx - 1);
		assertEquals("target lock", preLaunch.label(), "Suspenseful hunter eyeline beat precedes torpedo launch");
		assertEquals(Shot.HERO, preLaunch.shot());
		assertEquals(launch.subject(), preLaunch.subject());
		assertEquals(1, preLaunch.secondary());
		assertEquals(1.0, preLaunch.startSpeed(), 1e-9);
		Beat impact = find(beats, Shot.IMPACT);
		assertTrue(impact.endSpeed() < 1, "The approach slows into the hit");
		Beat blast = find(beats, Shot.DETONATION);
		assertEquals(SyntheticMatch.BLAST, blast.fromTick(), "The blast beat starts on the detonation");
		assertEquals(SyntheticMatch.TORPEDO, blast.subject(), "The torpedo that killed, not the one that came after");
		assertEquals(Entry.FLASH, blast.entry());
		Beat sinking = find(beats, Shot.SINKING);
		assertEquals(1, sinking.subject());
		assertTrue(sinking.caption().startsWith("CODEX SUB DESTROYED"), sinking.caption());
		assertTrue(beats.stream().anyMatch(b -> b.shot() == Shot.TACTICAL && b.startSpeed() > 4),
				"The hunt is shown in time-lapse");
	}

	/**
	 * Both die, the second {@code gap} seconds after the first: the film shows the second death as
	 * fully as the time allows, with its run-in, its blast, or at least its wreck.
	 */
	@ParameterizedTest(name = "second death {0} s after the first")
	@ValueSource(doubles = {0.2, 3, 6, 20})
	void mutualKillShowsBothDeaths(double gap) {
		var mutual = new MatchIndex(survey, SyntheticMatch.RATE);
		SyntheticMatch.play(mutual, gap);
		List<Beat> beats = ShowreelPlan.create(mutual, 42, 85, LocalTime.of(15, 0)).beats();
		var described = beats.stream().map(b -> b.label() + " " + b.shot() + " " + b.subject() + "/" + b.secondary())
				.toList().toString();

		assertTrue(beats.stream().anyMatch(b -> b.caption() != null && b.caption().startsWith("CODEX SUB DESTROYED|")),
				"The first kill is captioned: " + described);
		var last = beats.stream().filter(b -> b.caption() != null && b.caption().endsWith("|no survivors")).toList();
		assertEquals(1, last.size(), described);
		Beat survivor = last.getFirst();
		assertTrue(survivor.shot() == Shot.SINKING ? survivor.subject() == 0 : survivor.secondary() == 0,
				"The second kill is Claude's: " + described);

		boolean run = beats.stream().anyMatch(b -> b.shot() == Shot.IMPACT && b.subject() == SyntheticMatch.COUNTER);
		boolean blast = beats.stream()
				.anyMatch(b -> b.shot() == Shot.DETONATION && b.subject() == SyntheticMatch.COUNTER);
		assertEquals(gap >= 6, run, "The counter torpedo's run-in: " + described);
		assertEquals(gap >= 3, blast, "The counter torpedo's blast: " + described);
	}

	@Test
	void openingFlightHeadsForTheIsland() {
		var aerial = ShowreelPlan.create(index, 42, 85, LocalTime.of(9, 0)).beats().getFirst();
		assertEquals(SyntheticMatch.ISLAND_X, aerial.backdrop()[0], 1);
		assertEquals(SyntheticMatch.ISLAND_Y, aerial.backdrop()[1], 1);
	}

	@Test
	void sunlitCruisingSchedulesUnderSubmarineOrbitDuringDaylight() {
		var sunlitIndex = new MatchIndex(survey, SyntheticMatch.RATE);
		for (long tick = 0; tick <= SyntheticMatch.END; tick++) {
			boolean codexDead = tick >= SyntheticMatch.BLAST;
			// Codex cruises through crystal-clear -34 m sunlit water between 02:30 and 04:00
			double codexZ = (tick >= 150L * SyntheticMatch.RATE && tick <= 240L * SyntheticMatch.RATE) ? -34 : -150;
			if (codexDead)
				codexZ = -150 - 2 * (tick - SyntheticMatch.BLAST) / (double) SyntheticMatch.RATE;
			var subs = List.of(
					new se.hirt.searobots.engine.SubmarineSnapshot(0, "Claude Sub", "Cl",
							se.hirt.searobots.api.Pose
									.at(-3000 + 5.0 * tick / SyntheticMatch.RATE, 200, -150, Math.PI / 2),
							se.hirt.searobots.api.Velocity.ZERO, 5, java.awt.Color.CYAN, false, 1000, 1, 100, 0.5, 0, 0,
							"", tick % 400 == 0, 8, List.of(), List.of(), List.of(), null, false),
					new se.hirt.searobots.engine.SubmarineSnapshot(1, "Codex Sub", "Co",
							se.hirt.searobots.api.Pose.at(3000, -2000, codexZ, Math.PI / 2),
							se.hirt.searobots.api.Velocity.ZERO, 5, java.awt.Color.ORANGE, false, codexDead ? 0 : 1000,
							1, 100, 0.5, 0, 0, "", tick % 300 == 150, 8, List.of(), List.of(), List.of(), null, false));
			List<se.hirt.searobots.engine.TorpedoSnapshot> torps = (tick >= SyntheticMatch.LAUNCH
					&& tick <= SyntheticMatch.BLAST)
							? List.of(new se.hirt.searobots.engine.TorpedoSnapshot(SyntheticMatch.TORPEDO, 0,
									se.hirt.searobots.api.Pose.at(3000, -1970, -150, Math.PI / 2),
									se.hirt.searobots.api.Velocity.ZERO, 20, java.awt.Color.CYAN, 100,
									tick == SyntheticMatch.BLAST, tick < SyntheticMatch.BLAST, 150, false, Double.NaN,
									Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN,
									Double.NaN, Double.NaN, Double.NaN, ""))
							: List.of();
			sunlitIndex.onTick(tick, subs, torps);
		}
		sunlitIndex.onMatchEnd();

		assertFalse(sunlitIndex.sunlitWindows(0.6, 4L * SyntheticMatch.RATE).isEmpty(),
				"Cruising at -34 m over deep water should produce a sunlit window");
		var dayPlan = ShowreelPlan.create(sunlitIndex, 42, 85, LocalTime.of(15, 0));
		Beat sunlitBeat = dayPlan.beats().stream().filter(b -> b.label().startsWith("sunlit ")).findFirst()
				.orElseThrow(() -> new AssertionError("Expected a sunlit orbit beat during daylight"));
		assertEquals(Shot.ORBIT, sunlitBeat.shot());
		assertEquals(1, sunlitBeat.subject());
		assertTrue(sunlitBeat.fromTick() >= 150L * SyntheticMatch.RATE
				&& sunlitBeat.toTick(SyntheticMatch.RATE) <= 240L * SyntheticMatch.RATE);

		var nightPlan = ShowreelPlan.create(sunlitIndex, 42, 85, LocalTime.of(22, 0));
		assertFalse(nightPlan.beats().stream().anyMatch(b -> b.label().startsWith("sunlit ")),
				"Night showreel should not schedule a sunlit godray orbit");
	}

	@Test
	void parseShipsResolvesBuiltInMatchupsAndCreatesFreshControllers() {
		var defaults = ShowreelScout.parseShips(null);
		assertEquals("Claude", defaults.get(0).get().name());
		assertEquals("Codex", defaults.get(1).get().name());

		var geminiVsClaude = ShowreelScout.parseShips("gemini:claude");
		assertEquals("Gemini", geminiVsClaude.get(0).get().name());
		assertEquals("Claude", geminiVsClaude.get(1).get().name());
		assertNotSame(geminiVsClaude.get(0).get(), geminiVsClaude.get(0).get());

		var commaForm = ShowreelScout.parseShips("Codex, Default");
		assertEquals("Codex", commaForm.get(0).get().name());
		assertEquals("Default", commaForm.get(1).get().name());

		assertThrows(IllegalArgumentException.class, () -> ShowreelScout.parseShips("gemini"));
		assertThrows(IllegalArgumentException.class, () -> ShowreelScout.parseShips("gemini:unknown"));
	}

	@Test
	void continuousIntraSceneCameraSwitchesDefaultToSmoothTransitions() {
		var plan = ShowreelPlan.create(index, 42, 85, LocalTime.of(15, 0));
		List<Beat> beats = plan.beats();

		Beat launch = find(beats, Shot.LAUNCH);
		assertEquals(Entry.SMOOTH, launch.entry(),
				"Switching from hunter target-lock onto bow launch on the same submarine should glide smoothly");

		Beat impact = find(beats, Shot.IMPACT);
		int impactIdx = beats.indexOf(impact);
		if (impactIdx > 0 && (beats.get(impactIdx - 1).shot() == Shot.TORPEDO_CHASE
				|| beats.get(impactIdx - 1).shot() == Shot.TERMINAL)) {
			assertEquals(Entry.SMOOTH, impact.entry(),
					"Switching from torpedo chase into over-the-shoulder impact on the same weapon should glide smoothly");
		}

		Beat blast = find(beats, Shot.DETONATION);
		assertEquals(Entry.FLASH, blast.entry(), "Detonation impact retains its editorial flash cut");

		Beat sinking = find(beats, Shot.SINKING);
		assertEquals(Entry.SMOOTH, sinking.entry(),
				"Submerged detonation flowing directly into sinking of the struck hull should glide smoothly");
	}

	@Test
	void twinSalvoKillTracksLeadArrivingTorpedoIntoDetonation() {
		var salvoIndex = new MatchIndex(survey, SyntheticMatch.RATE);
		long leadBlast = SyntheticMatch.BLAST - Math.round(1.2 * SyntheticMatch.RATE);
		long killBlast = SyntheticMatch.BLAST;
		int leadTorp = 1001, killTorp = 1002;
		for (long tick = 0; tick <= SyntheticMatch.END; tick++) {
			int codexHp = tick >= killBlast ? 0 : (tick >= leadBlast ? 440 : 1000);
			var subs = List.of(
					new se.hirt.searobots.engine.SubmarineSnapshot(0, "Claude Sub", "Cl",
							se.hirt.searobots.api.Pose.at(-1500, 0, -140, Math.PI / 2),
							se.hirt.searobots.api.Velocity.ZERO, 5, java.awt.Color.CYAN, false, 1000, 1, 100, 0.5, 0, 0,
							"", false, 8, List.of(), List.of(), List.of(), null, false),
					new se.hirt.searobots.engine.SubmarineSnapshot(1, "Codex Sub", "Co",
							se.hirt.searobots.api.Pose.at(1500, 0, -140, -Math.PI / 2),
							se.hirt.searobots.api.Velocity.ZERO, 5, java.awt.Color.ORANGE, false, codexHp, 1, 100, 0.5,
							0, 0, "", false, 8, List.of(), List.of(), List.of(), null, false));
			var torps = new java.util.ArrayList<se.hirt.searobots.engine.TorpedoSnapshot>();
			if (tick >= SyntheticMatch.LAUNCH && tick <= leadBlast) {
				torps.add(new se.hirt.searobots.engine.TorpedoSnapshot(leadTorp, 0,
						se.hirt.searobots.api.Pose.at(1480, 0, -140, Math.PI / 2), se.hirt.searobots.api.Velocity.ZERO,
						20, java.awt.Color.CYAN, 100, tick == leadBlast, tick < leadBlast, 150, false, Double.NaN,
						Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN,
						Double.NaN, Double.NaN, ""));
			}
			if (tick >= SyntheticMatch.LAUNCH + 20 && tick <= killBlast) {
				torps.add(new se.hirt.searobots.engine.TorpedoSnapshot(killTorp, 0,
						se.hirt.searobots.api.Pose.at(1482, 4, -140, Math.PI / 2), se.hirt.searobots.api.Velocity.ZERO,
						20, java.awt.Color.CYAN, 100, tick == killBlast, tick < killBlast, 150, false, Double.NaN,
						Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN,
						Double.NaN, Double.NaN, ""));
			}
			salvoIndex.onTick(tick, subs, torps);
		}
		salvoIndex.onMatchEnd();

		var plan = ShowreelPlan.create(salvoIndex, 42, 85, LocalTime.of(15, 0));
		Beat impact = find(plan.beats(), Shot.IMPACT);
		Beat blast = find(plan.beats(), Shot.DETONATION);
		assertEquals(leadTorp, impact.subject(),
				"Salvo IMPACT must follow the lead arriving torpedo so an early blast never shakes around an unexploded trailing weapon");
		assertEquals(leadBlast, blast.fromTick(), "DETONATION must start on the first salvo warhead hit");
		assertTrue(blast.toTick(SyntheticMatch.RATE) >= killBlast + Math.round(0.5 * SyntheticMatch.RATE),
				"DETONATION must hold long enough to capture the follow-up killing blow");
	}

	@Test
	void spacedFollowUpLaunchUsesSingleTorpedoOpeningCaption() {
		var spacedIndex = new MatchIndex(survey, SyntheticMatch.RATE);
		long secondLaunch = SyntheticMatch.LAUNCH + 8L * SyntheticMatch.RATE; // 8s spacing to avoid blast fratricide
		for (long tick = 0; tick <= SyntheticMatch.END; tick++) {
			boolean codexDead = tick >= SyntheticMatch.BLAST;
			var subs = List.of(
					new se.hirt.searobots.engine.SubmarineSnapshot(0, "Claude Sub", "Cl",
							se.hirt.searobots.api.Pose.at(-1500, 0, -140, Math.PI / 2),
							se.hirt.searobots.api.Velocity.ZERO, 5, java.awt.Color.CYAN, false, 1000, 1, 100, 0.5, 0, 0,
							"", false, 8, List.of(), List.of(), List.of(), null, false),
					new se.hirt.searobots.engine.SubmarineSnapshot(1, "Codex Sub", "Co",
							se.hirt.searobots.api.Pose.at(1500, 0, -140, -Math.PI / 2),
							se.hirt.searobots.api.Velocity.ZERO, 5, java.awt.Color.ORANGE, false, codexDead ? 0 : 1000,
							1, 100, 0.5, 0, 0, "", false, 8, List.of(), List.of(), List.of(), null, false));
			var torps = new java.util.ArrayList<se.hirt.searobots.engine.TorpedoSnapshot>();
			if (tick >= SyntheticMatch.LAUNCH && tick <= SyntheticMatch.BLAST) {
				torps.add(new se.hirt.searobots.engine.TorpedoSnapshot(1001, 0,
						se.hirt.searobots.api.Pose.at(1480, 0, -140, Math.PI / 2), se.hirt.searobots.api.Velocity.ZERO,
						20, java.awt.Color.CYAN, 100, tick == SyntheticMatch.BLAST, tick < SyntheticMatch.BLAST, 150,
						false, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN,
						Double.NaN, Double.NaN, Double.NaN, Double.NaN, ""));
			}
			if (tick >= secondLaunch && tick <= SyntheticMatch.END) {
				torps.add(new se.hirt.searobots.engine.TorpedoSnapshot(1002, 0,
						se.hirt.searobots.api.Pose.at(1200, 20, -140, Math.PI / 2), se.hirt.searobots.api.Velocity.ZERO,
						20, java.awt.Color.CYAN, 100, false, true, 150, false, Double.NaN, Double.NaN, Double.NaN,
						Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN,
						""));
			}
			spacedIndex.onTick(tick, subs, torps);
		}
		spacedIndex.onMatchEnd();

		var plan = ShowreelPlan.create(spacedIndex, 42, 85, LocalTime.of(15, 0));
		Beat launch = find(plan.beats(), Shot.LAUNCH);
		assertEquals("TORPEDO AWAY|Claude Sub opens fire", launch.caption());
	}

	private static Beat find(List<Beat> beats, Shot shot) {
		return beats.stream().filter(b -> b.shot() == shot).findFirst()
				.orElseThrow(() -> new AssertionError("No " + shot + " beat"));
	}
}
