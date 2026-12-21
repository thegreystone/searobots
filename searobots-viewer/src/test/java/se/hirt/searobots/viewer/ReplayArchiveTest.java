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

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import se.hirt.searobots.api.MatchConfig;
import se.hirt.searobots.api.Pose;
import se.hirt.searobots.api.Vec3;
import se.hirt.searobots.api.Velocity;
import se.hirt.searobots.engine.SubmarineSnapshot;
import se.hirt.searobots.engine.replay.ReplayWriter;

import java.awt.Color;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;

import static org.junit.jupiter.api.Assertions.*;

class ReplayArchiveTest {

	@Test
	void inspectsLeagueSeriesManifestAndAlignsHpWithAlternatingSpawns(@TempDir
	Path dir) throws IOException {
		Path srl1 = writeSampleReplay(dir.resolve("game-01-9566bdf98b43def3.srl"), 0x9566bdf98b43def3L, "Fable 5.2",
				"Greystone");
		Path srl2 = writeSampleReplay(dir.resolve("game-04-06d70c4713577725.srl"), 0x06d70c4713577725L, "Greystone",
				"Fable 5.2");
		Path srl3 = writeSampleReplay(dir.resolve("game-12-57758782c7fb15f2.srl"), 0x57758782c7fb15f2L, "Greystone",
				"Fable 5.2");

		String manifest = """
				Matchup: final (Final)
				fable-5-2 vs greystone -> Winner: greystone (0-5, 8 draws)

				Game\tSD\tSeed\tSlot0\tSlot1\tWinner\tReason\tTicks\tHPA\tHPB\tSpectacle\tFile
				1\tfalse\t9566bdf98b43def3\tfable-5-2\tgreystone\tDRAW\tTIMEOUT\t360000\t1000\t474\t12.6\tgame-01-9566bdf98b43def3.srl
				4\tfalse\t06d70c4713577725\tgreystone\tfable-5-2\tgreystone\tKILL\t318663\t0\t1000\t36.9\tgame-04-06d70c4713577725.srl
				12\ttrue\t57758782c7fb15f2\tgreystone\tfable-5-2\tgreystone\tKILL\t245383\t0\t476\t55.5\tgame-12-57758782c7fb15f2.srl
				""";

		Path zip = dir.resolve("final-replays.zip");
		try (var zos = new ZipOutputStream(Files.newOutputStream(zip), StandardCharsets.UTF_8)) {
			addFile(zos, "game-01-9566bdf98b43def3.srl", srl1);
			addFile(zos, "game-04-06d70c4713577725.srl", srl2);
			addFile(zos, "game-12-57758782c7fb15f2.srl", srl3);
			zos.putNextEntry(new ZipEntry("manifest.txt"));
			zos.write(manifest.getBytes(StandardCharsets.UTF_8));
			zos.closeEntry();
		}

		ReplayArchive archive = ReplayArchive.inspect(zip);
		assertEquals("final (Final)", archive.matchup());
		assertEquals("fable-5-2 vs greystone -> Winner: greystone (0-5, 8 draws)", archive.summary());
		assertEquals("fable-5-2", archive.competitorA());
		assertEquals("greystone", archive.competitorB());
		assertTrue(archive.hasManifestMetadata());
		assertTrue(archive.hasSpectacleScores());
		assertEquals(3, archive.entries().size());

		var g1 = archive.entries().get(0);
		assertEquals(1, g1.gameNumber());
		assertFalse(g1.isDecisive());
		assertEquals("fable-5-2 vs greystone", g1.vesselsLabel());
		assertEquals(1000, g1.slot0Hp());
		assertEquals(474, g1.slot1Hp());
		assertEquals("120:00", g1.formatDuration());
		assertEquals("DRAW (TIMEOUT)", g1.formatOutcome());

		// Game 12 swapped spawn slots (Slot0=greystone, Slot1=fable-5-2), so HPA=0 / HPB=476
		// maps to slot0Hp=476 (greystone) and slot1Hp=0 (fable-5-2).
		var g12 = archive.entries().get(2);
		assertEquals(12, g12.gameNumber());
		assertTrue(g12.suddenDeath());
		assertTrue(g12.isDecisive());
		assertEquals("greystone vs fable-5-2", g12.vesselsLabel());
		assertEquals(476, g12.slot0Hp());
		assertEquals(0, g12.slot1Hp());
		assertEquals("81:47", g12.formatDuration());
		assertEquals("Spec 55.5", g12.formatSpectacle());
		assertTrue(g12.formatMatchButton(true).startsWith("> #12 [SD]"));

		var best = archive.bestSpectacleEntry().orElseThrow();
		assertEquals(12, best.gameNumber());

		var bySpec = ReplayPickerState.orderedEntries(archive, true);
		assertEquals(List.of(12, 4, 1), bySpec.stream().map(ReplayArchive.MatchEntry::gameNumber).toList());
	}

	@Test
	void inspectsPlainZipWithoutManifestAndIgnoresMacOsResourceForks(@TempDir
	Path dir) throws IOException {
		Path srlA = writeSampleReplay(dir.resolve("b-match.srl"), 0x2cL, "Gemini", "Claude");
		Path srlB = writeSampleReplay(dir.resolve("a-match.srl"), 0xdeadbeefL, "Codex", "Default");

		Path zip = dir.resolve("plain-replays.zip");
		try (var zos = new ZipOutputStream(Files.newOutputStream(zip), StandardCharsets.UTF_8)) {
			addFile(zos, "nested/b-match.srl", srlA);
			addFile(zos, "nested/a-match.srl", srlB);
			zos.putNextEntry(new ZipEntry("__MACOSX/nested/._a-match.srl"));
			zos.write(new byte[] {0, 1, 2, 3});
			zos.closeEntry();
		}

		ReplayArchive archive = ReplayArchive.inspect(zip);
		assertNull(archive.matchup());
		assertFalse(archive.hasManifestMetadata());
		assertFalse(archive.hasSpectacleScores());
		assertEquals(2, archive.entries().size());

		assertEquals("a-match.srl", archive.entries().get(0).fileName());
		assertEquals("nested/a-match.srl", archive.entries().get(0).entryName());
		assertEquals("Codex vs Default", archive.entries().get(0).vesselsLabel());
		assertEquals("deadbeef", archive.entries().get(0).seedHex());

		assertEquals("b-match.srl", archive.entries().get(1).fileName());
		assertEquals("Gemini vs Claude", archive.entries().get(1).vesselsLabel());
	}

	@Test
	void rejectsArchiveWithNoReplayFiles(@TempDir
	Path dir) throws IOException {
		Path zip = dir.resolve("empty.zip");
		try (var zos = new ZipOutputStream(Files.newOutputStream(zip), StandardCharsets.UTF_8)) {
			zos.putNextEntry(new ZipEntry("readme.txt"));
			zos.write("hello".getBytes(StandardCharsets.UTF_8));
			zos.closeEntry();
		}
		assertThrows(IOException.class, () -> ReplayArchive.inspect(zip));
	}

	private static void addFile(ZipOutputStream zos, String entryName, Path source) throws IOException {
		zos.putNextEntry(new ZipEntry(entryName));
		Files.copy(source, zos);
		zos.closeEntry();
	}

	private static Path writeSampleReplay(Path path, long seed, String sub0Name, String sub1Name) throws IOException {
		MatchConfig cfg = MatchConfig.withDefaults(seed).withMatchDurationTicks(10);
		var s0 = new SubmarineSnapshot(0, sub0Name, "S0", Pose.at(Vec3.ZERO), Velocity.ZERO, 0, new Color(60, 220, 120),
				false, 1000, 0, 95, 0, 0, 0, "PATROL", false, 8, List.of(), List.of(), List.of(), null, false);
		var s1 = new SubmarineSnapshot(1, sub1Name, "S1", Pose.at(new Vec3(1000, 0, -100)), Velocity.ZERO, 0,
				new Color(220, 80, 80), false, 1000, 0, 95, 0, 0, 0, "PATROL", false, 8, List.of(), List.of(),
				List.of(), null, false);
		try (var writer = new ReplayWriter(cfg, List.of(Vec3.ZERO, new Vec3(1000, 0, -100)), path)) {
			writer.onTick(0, List.of(s0, s1), List.of());
			writer.onMatchEnd();
		}
		return path;
	}
}
