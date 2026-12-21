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

import se.hirt.searobots.engine.replay.ReplayHeader;
import se.hirt.searobots.engine.replay.ReplayReader;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.Enumeration;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Optional;
import java.util.zip.ZipEntry;
import java.util.zip.ZipFile;

/**
 * Inspects a {@code .zip} archive containing {@code .srl} combat logs (such as a tournament series
 * bundle downloaded from {@code searobots.hirt.se}) without extracting the replay files to disk.
 * When a {@code manifest.txt} summary is present in the archive, its series title, game outcomes,
 * durations, final HP, and spectacle scores are paired with the corresponding {@code .srl} entries.
 */
record ReplayArchive(Path zipPath, String matchup, String summary, String competitorA, String competitorB,
		List<MatchEntry> entries) {

	record MatchEntry(String entryName, String fileName, int gameNumber, boolean suddenDeath, long seed, String seedHex,
			String vesselsLabel, String winner, String reason, long ticks, int tickRateHz, Integer slot0Hp,
			Integer slot1Hp, Double spectacle, long uncompressedBytes, boolean fromManifest) {

		boolean isDecisive() {
			return winner != null && !winner.isBlank() && !"DRAW".equalsIgnoreCase(winner);
		}

		String formatMatchButton(boolean active) {
			String prefix = active ? "> " : "";
			String sdTag = suddenDeath ? " [SD]" : "";
			if (fromManifest && vesselsLabel != null && !vesselsLabel.isBlank()) {
				return String.format(Locale.ROOT, "%s#%-2d%s  %s", prefix, gameNumber, sdTag, vesselsLabel);
			}
			return String.format(Locale.ROOT, "%s#%-2d  %s", prefix, gameNumber, fileName);
		}

		String formatOutcome() {
			if (winner == null || winner.isBlank()) {
				return vesselsLabel != null && !vesselsLabel.isBlank() ? vesselsLabel : "";
			}
			if (reason != null && !reason.isBlank()) {
				return winner + " (" + reason + ")";
			}
			return winner;
		}

		String formatHp() {
			if (slot0Hp == null || slot1Hp == null) {
				return "";
			}
			return String.format(Locale.ROOT, "HP %4d - %-4d", slot0Hp, slot1Hp);
		}

		String formatDuration() {
			if (ticks <= 0) {
				return "";
			}
			int hz = tickRateHz > 0 ? tickRateHz : 50;
			long totalSeconds = ticks / hz;
			long minutes = totalSeconds / 60;
			long seconds = totalSeconds % 60;
			return String.format(Locale.ROOT, "%d:%02d", minutes, seconds);
		}

		String formatSpectacle() {
			if (spectacle == null || Double.isNaN(spectacle)) {
				return "";
			}
			return String.format(Locale.ROOT, "Spec %4.1f", spectacle);
		}

		String formatSizeOrSeed() {
			if (uncompressedBytes > 0) {
				return String.format(Locale.ROOT, "%.1f MB", uncompressedBytes / (1024.0 * 1024.0));
			}
			return seedHex != null && !seedHex.isBlank() ? "seed " + seedHex : "";
		}
	}

	boolean hasManifestMetadata() {
		for (var e : entries) {
			if (e.fromManifest()) {
				return true;
			}
		}
		return false;
	}

	boolean hasSpectacleScores() {
		for (var e : entries) {
			if (e.spectacle() != null && !Double.isNaN(e.spectacle())) {
				return true;
			}
		}
		return false;
	}

	Optional<MatchEntry> bestSpectacleEntry() {
		return entries.stream().filter(e -> e.spectacle() != null && !Double.isNaN(e.spectacle()))
				.max(Comparator.comparingDouble(MatchEntry::spectacle));
	}

	static ReplayArchive inspect(Path zipPath) throws IOException {
		try (ZipFile zf = new ZipFile(zipPath.toFile(), StandardCharsets.UTF_8)) {
			Map<String, ZipEntry> srlByFullName = new LinkedHashMap<>();
			Map<String, ZipEntry> srlByBaseLower = new LinkedHashMap<>();
			ZipEntry manifestEntry = null;

			Enumeration<? extends ZipEntry> enumeration = zf.entries();
			while (enumeration.hasMoreElements()) {
				ZipEntry ze = enumeration.nextElement();
				if (ze.isDirectory()) {
					continue;
				}
				String name = ze.getName();
				if (isIgnoredArchiveEntry(name)) {
					continue;
				}
				String base = baseName(name);
				String baseLower = base.toLowerCase(Locale.ROOT);
				if (baseLower.equals("manifest.txt")) {
					if (manifestEntry == null || name.indexOf('/') < 0) {
						manifestEntry = ze;
					}
				} else if (baseLower.endsWith(".srl")) {
					srlByFullName.put(name, ze);
					srlByBaseLower.putIfAbsent(baseLower, ze);
				}
			}

			if (srlByFullName.isEmpty()) {
				throw new IOException("No .srl replay files found in archive " + zipPath);
			}

			ParsedManifest manifest = null;
			if (manifestEntry != null) {
				try (var br = new BufferedReader(
						new InputStreamReader(zf.getInputStream(manifestEntry), StandardCharsets.UTF_8))) {
					manifest = parseManifest(br);
				}
			}

			String matchup = manifest != null ? manifest.matchup : null;
			String summary = manifest != null ? manifest.summary : null;
			String compA = manifest != null ? manifest.competitorA : null;
			String compB = manifest != null ? manifest.competitorB : null;

			List<MatchEntry> resolved = new ArrayList<>();
			Map<String, Boolean> consumed = new HashMap<>();

			if (manifest != null) {
				for (ManifestRow row : manifest.rows) {
					ZipEntry ze = findMatchingEntry(row.file, srlByFullName, srlByBaseLower);
					if (ze == null) {
						continue;
					}
					ReplayHeader header = readHeaderQuietly(zf, ze, zipPath);
					consumed.put(ze.getName(), Boolean.TRUE);
					resolved.add(buildFromManifestRow(ze, row, header, compA, compB, resolved.size() + 1));
				}
			}

			List<ZipEntry> remaining = new ArrayList<>();
			for (ZipEntry ze : srlByFullName.values()) {
				if (!consumed.containsKey(ze.getName())) {
					remaining.add(ze);
				}
			}
			remaining.sort(Comparator.comparing(e -> baseName(e.getName()).toLowerCase(Locale.ROOT)));

			for (ZipEntry ze : remaining) {
				ReplayHeader header = readHeaderQuietly(zf, ze, zipPath);
				if (header == null) {
					continue;
				}
				resolved.add(buildFromHeaderOnly(ze, header, resolved.size() + 1));
			}

			if (resolved.isEmpty()) {
				throw new IOException("No readable .srl replay files found in archive " + zipPath);
			}

			return new ReplayArchive(zipPath, matchup, summary, compA, compB, List.copyOf(resolved));
		}
	}

	private static MatchEntry buildFromManifestRow(
		ZipEntry ze, ManifestRow row, ReplayHeader header, String compA, String compB, int fallbackIndex) {
		String entryName = ze.getName();
		String fileName = baseName(entryName);
		int gameNum = row.gameNumber > 0 ? row.gameNumber : fallbackIndex;
		long seed = header != null ? header.seed() : parseUnsignedHexOrZero(row.seedHex);
		String seedHex = (row.seedHex != null && !row.seedHex.isBlank()) ? row.seedHex
				: (header != null ? Long.toHexString(header.seed()) : "");
		int tickRate = (header != null && header.tickRateHz() > 0) ? header.tickRateHz() : 50;
		long ticks = row.ticks > 0 ? row.ticks : (header != null ? header.durationTicks() : 0);

		String vesselsLabel;
		if (row.slot0 != null && !row.slot0.isBlank() && row.slot1 != null && !row.slot1.isBlank()) {
			vesselsLabel = row.slot0 + " vs " + row.slot1;
		} else if (header != null) {
			vesselsLabel = formatHeaderVessels(header);
		} else {
			vesselsLabel = fileName;
		}

		Integer slot0Hp = row.hpA;
		Integer slot1Hp = row.hpB;
		if (row.hpA != null && row.hpB != null && compA != null && compB != null && row.slot0 != null
				&& row.slot1 != null) {
			if (row.slot0.equalsIgnoreCase(compB) && row.slot1.equalsIgnoreCase(compA)) {
				slot0Hp = row.hpB;
				slot1Hp = row.hpA;
			}
		}

		return new MatchEntry(entryName, fileName, gameNum, row.suddenDeath, seed, seedHex, vesselsLabel, row.winner,
				row.reason, ticks, tickRate, slot0Hp, slot1Hp, row.spectacle, ze.getSize(), true);
	}

	private static MatchEntry buildFromHeaderOnly(ZipEntry ze, ReplayHeader header, int index) {
		String entryName = ze.getName();
		String fileName = baseName(entryName);
		long seed = header.seed();
		String seedHex = Long.toHexString(seed);
		int tickRate = header.tickRateHz() > 0 ? header.tickRateHz() : 50;
		String vessels = formatHeaderVessels(header);
		return new MatchEntry(entryName, fileName, index, false, seed, seedHex, vessels, null, null, 0, tickRate, null,
				null, null, ze.getSize(), false);
	}

	private static String formatHeaderVessels(ReplayHeader header) {
		var subs = header.submarines();
		if (subs == null || subs.isEmpty()) {
			return "";
		}
		if (subs.size() == 1) {
			return subs.get(0).name();
		}
		if (subs.size() == 2) {
			return subs.get(0).name() + " vs " + subs.get(1).name();
		}
		if (subs.size() == 3) {
			return subs.get(0).name() + " vs " + subs.get(1).name() + " vs " + subs.get(2).name();
		}
		return subs.get(0).name() + " vs " + subs.get(1).name() + " (+" + (subs.size() - 2) + ")";
	}

	private static ReplayHeader readHeaderQuietly(ZipFile zf, ZipEntry ze, Path zipPath) {
		try (var br = new BufferedReader(new InputStreamReader(zf.getInputStream(ze), StandardCharsets.UTF_8))) {
			return ReplayReader.readHeader(br, zipPath + "!" + ze.getName());
		} catch (IOException | RuntimeException e) {
			return null;
		}
	}

	private static ZipEntry findMatchingEntry(
		String manifestFile, Map<String, ZipEntry> byFull, Map<String, ZipEntry> byBaseLower) {
		if (manifestFile == null || manifestFile.isBlank()) {
			return null;
		}
		String normalized = manifestFile.trim().replace('\\', '/');
		ZipEntry exact = byFull.get(normalized);
		if (exact != null) {
			return exact;
		}
		return byBaseLower.get(baseName(normalized).toLowerCase(Locale.ROOT));
	}

	private static boolean isIgnoredArchiveEntry(String entryName) {
		String normalized = entryName.replace('\\', '/');
		if (normalized.startsWith("__MACOSX/") || normalized.contains("/__MACOSX/")) {
			return true;
		}
		String base = baseName(normalized);
		return base.startsWith("._");
	}

	static String baseName(String entryName) {
		String normalized = entryName.replace('\\', '/');
		int slash = normalized.lastIndexOf('/');
		return slash >= 0 ? normalized.substring(slash + 1) : normalized;
	}

	private static long parseUnsignedHexOrZero(String hex) {
		if (hex == null || hex.isBlank()) {
			return 0L;
		}
		try {
			return SimConfigState.parseSeed(hex);
		} catch (NumberFormatException e) {
			return 0L;
		}
	}

	private record ManifestRow(int gameNumber, boolean suddenDeath, String seedHex, String slot0, String slot1,
			String winner, String reason, long ticks, Integer hpA, Integer hpB, Double spectacle, String file) {
	}

	private record ParsedManifest(String matchup, String summary, String competitorA, String competitorB,
			List<ManifestRow> rows) {
	}

	static ParsedManifest parseManifestLines(List<String> lines) {
		String matchup = null;
		String summary = null;
		String compA = null;
		String compB = null;
		Map<String, Integer> colIndex = null;
		List<ManifestRow> rows = new ArrayList<>();

		for (String rawLine : lines) {
			if (rawLine == null) {
				continue;
			}
			String line = rawLine.trim();
			if (line.isEmpty()) {
				continue;
			}
			if (colIndex == null) {
				if (line.indexOf('\t') >= 0) {
					String[] cols = rawLine.split("\t", -1);
					Map<String, Integer> candidate = new HashMap<>();
					for (int i = 0; i < cols.length; i++) {
						candidate.put(cols[i].trim().toLowerCase(Locale.ROOT), i);
					}
					if (candidate.containsKey("file")) {
						colIndex = candidate;
						continue;
					}
				}
				if (line.regionMatches(true, 0, "Matchup:", 0, "Matchup:".length())) {
					matchup = line.substring("Matchup:".length()).trim();
				} else if (summary == null) {
					summary = line;
					int arrow = line.indexOf("->");
					String matchupPart = arrow >= 0 ? line.substring(0, arrow).trim() : line;
					int vs = matchupPart.indexOf(" vs ");
					if (vs > 0) {
						compA = matchupPart.substring(0, vs).trim();
						compB = matchupPart.substring(vs + 4).trim();
					}
				}
				continue;
			}

			String[] f = rawLine.split("\t", -1);
			String file = cell(f, colIndex, "file");
			if (file == null || file.isBlank()) {
				continue;
			}
			int game = parseIntOr(cell(f, colIndex, "game"), rows.size() + 1);
			boolean sd = Boolean.parseBoolean(cell(f, colIndex, "sd"));
			String seed = cell(f, colIndex, "seed");
			String slot0 = cell(f, colIndex, "slot0");
			String slot1 = cell(f, colIndex, "slot1");
			String winner = cell(f, colIndex, "winner");
			String reason = cell(f, colIndex, "reason");
			long ticks = parseLongOr(cell(f, colIndex, "ticks"), 0L);
			Integer hpA = parseNullableInt(cell(f, colIndex, "hpa"));
			Integer hpB = parseNullableInt(cell(f, colIndex, "hpb"));
			Double spectacle = parseNullableDouble(cell(f, colIndex, "spectacle"));
			rows.add(new ManifestRow(game, sd, seed, slot0, slot1, winner, reason, ticks, hpA, hpB, spectacle, file));
		}
		return new ParsedManifest(matchup, summary, compA, compB, List.copyOf(rows));
	}

	private static ParsedManifest parseManifest(BufferedReader br) throws IOException {
		List<String> lines = new ArrayList<>();
		String line;
		while ((line = br.readLine()) != null) {
			lines.add(line);
		}
		return parseManifestLines(lines);
	}

	private static String cell(String[] f, Map<String, Integer> colIndex, String key) {
		Integer idx = colIndex.get(key);
		if (idx == null || idx < 0 || idx >= f.length) {
			return null;
		}
		return f[idx].trim();
	}

	private static int parseIntOr(String s, int fallback) {
		if (s == null || s.isEmpty()) {
			return fallback;
		}
		try {
			return Integer.parseInt(s);
		} catch (NumberFormatException e) {
			return fallback;
		}
	}

	private static long parseLongOr(String s, long fallback) {
		if (s == null || s.isEmpty()) {
			return fallback;
		}
		try {
			return Long.parseLong(s);
		} catch (NumberFormatException e) {
			return fallback;
		}
	}

	private static Integer parseNullableInt(String s) {
		if (s == null || s.isEmpty()) {
			return null;
		}
		try {
			return Integer.valueOf(s);
		} catch (NumberFormatException e) {
			return null;
		}
	}

	private static Double parseNullableDouble(String s) {
		if (s == null || s.isEmpty()) {
			return null;
		}
		try {
			return Double.valueOf(s);
		} catch (NumberFormatException e) {
			return null;
		}
	}
}
