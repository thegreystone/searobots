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
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import se.hirt.searobots.api.MatchConfig;
import se.hirt.searobots.api.Vec3;

import static org.junit.jupiter.api.Assertions.*;

class WorldGeneratorTest {

	@Test
	void withSubmarineCountChangesOnlySubmarineCount() {
		MatchConfig base = MatchConfig.withDefaults(42L);
		MatchConfig larger = base.withSubmarineCount(8);

		assertEquals(8, larger.submarineCount());
		assertEquals(base, larger.withSubmarineCount(base.submarineCount()));
	}

	@ParameterizedTest
	@ValueSource(ints = {6, 12})
	void generatesDistinctValidSpawnPointsForLargeFleets(int count) {
		var generator = new WorldGenerator();
		for (long seed : new long[] {42L, 13L, 0xCAFEBABEL}) {
			MatchConfig config = MatchConfig.withDefaults(seed).withSubmarineCount(count);
			GeneratedWorld world = generator.generate(config);
			var spawns = world.spawnPoints();

			assertEquals(count, spawns.size(), "Expected " + count + " spawn points for seed " + seed);

			for (int i = 0; i < spawns.size(); i++) {
				Vec3 p = spawns.get(i);
				assertTrue(config.battleArea().contains(p.x(), p.y()),
						"Spawn " + i + " outside battle area for seed " + seed);
				double floor = world.terrain().elevationAt(p.x(), p.y());
				assertTrue(floor <= -200.0, "Spawn " + i + " floor too shallow: " + floor);
				assertTrue(p.z() >= floor + 150.0, "Spawn " + i + " lacks seabed clearance");
				assertTrue(p.z() <= -80.0 && p.z() >= -200.0, "Spawn " + i + " depth out of range: " + p.z());
				assertFalse(Double.isNaN(WorldGenerator.findSafeHeading(world.terrain(), p.x(), p.y())),
						"Spawn " + i + " must have a safe heading");

				for (int j = i + 1; j < spawns.size(); j++) {
					double sep = p.horizontalDistanceTo(spawns.get(j));
					assertTrue(sep >= 300.0,
							"Spawns " + i + " and " + j + " overlap or too close (" + sep + "m) for seed " + seed);
				}
			}
		}
	}

	@Test
	void defaultTwoSubSpawnsRemainDeterministicAndSeparated() {
		var generator = new WorldGenerator();
		var w1 = generator.generate(MatchConfig.withDefaults(42L));
		var w2 = generator.generate(MatchConfig.withDefaults(42L));

		assertEquals(2, w1.spawnPoints().size());
		assertEquals(w1.spawnPoints(), w2.spawnPoints());
		assertTrue(w1.spawnPoints().get(0).horizontalDistanceTo(w1.spawnPoints().get(1)) >= 2000.0);
	}
}
