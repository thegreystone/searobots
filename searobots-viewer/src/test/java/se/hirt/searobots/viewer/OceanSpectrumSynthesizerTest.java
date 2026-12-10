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

import com.jme3.math.Vector3f;
import com.jme3.texture.Image;
import com.jme3.texture.Texture;
import com.jme3.texture.Texture2D;
import com.jme3.texture.image.ColorSpace;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class OceanSpectrumSynthesizerTest {

	@Test
	void cascadeBandsFormNonOverlappingPartitionOfUnityBelowCapillaryCutoff() {
		for (double k = 0.04; k <= 32.0; k *= 1.15) {
			double sum = OceanSpectrumSynthesizer.cascadeBandWeight(0, k)
					+ OceanSpectrumSynthesizer.cascadeBandWeight(1, k)
					+ OceanSpectrumSynthesizer.cascadeBandWeight(2, k);
			assertEquals(1.0, sum, 1e-9, "Band weights must sum to 1.0 at k=" + k);
		}
		assertEquals(1.0, OceanSpectrumSynthesizer.cascadeBandWeight(0, 0.15), 1e-9);
		assertEquals(1.0, OceanSpectrumSynthesizer.cascadeBandWeight(1, 1.50), 1e-9);
		assertEquals(1.0, OceanSpectrumSynthesizer.cascadeBandWeight(2, 12.0), 1e-9);
	}

	@Test
	void synthesizesFiniteZeroMeanPeriodicFieldsMatchingParsevalSlopeVariance() {
		OceanSpectrumSynthesizer synth = new OceanSpectrumSynthesizer(42L);
		Vector3f patchSizes = synth.patchSizes();
		assertTrue(patchSizes.x > patchSizes.y && patchSizes.y > patchSizes.z);

		Vector3f expectedVar = synth.cascadeSlopeVariance();
		assertTrue(expectedVar.x > 0.001f && expectedVar.y > 0.001f && expectedVar.z > 0.001f,
				"Every cascade must carry non-trivial slope variance: " + expectedVar);

		int n = OceanSpectrumSynthesizer.GRID_SIZE;
		double[] avgEmpiricalSlopeVar = new double[OceanSpectrumSynthesizer.CASCADE_COUNT];
		float[] sampleTimes = {0f, 1.7f, 3.9f, 7.3f, 12.1f, 19.4f};

		for (float t : sampleTimes) {
			synth.update(t);
			assertEquals(t, synth.lastEvaluatedTime(), 1e-5f);

			for (int c = 0; c < OceanSpectrumSynthesizer.CASCADE_COUNT; c++) {
				Texture2D tex = synth.cascadeTexture(c);
				assertEquals(Texture.WrapMode.Repeat, tex.getWrap(Texture.WrapAxis.S));
				assertEquals(Texture.WrapMode.Repeat, tex.getWrap(Texture.WrapAxis.T));
				assertEquals(Image.Format.RGBA16F, tex.getImage().getFormat());
				assertEquals(ColorSpace.Linear, tex.getImage().getColorSpace());

				double meanHeight = 0.0;
				double slopeSqSum = 0.0;
				for (int z = 0; z < n; z++) {
					for (int x = 0; x < n; x++) {
						float sx = synth.sampleField(c, x, z, 0);
						float sz = synth.sampleField(c, x, z, 1);
						float h = synth.sampleField(c, x, z, 2);
						float conv = synth.sampleField(c, x, z, 3);
						assertTrue(
								Float.isFinite(sx) && Float.isFinite(sz) && Float.isFinite(h) && Float.isFinite(conv),
								"Non-finite value in cascade " + c);
						assertTrue(Math.abs(h) < 2.5f, "Unrealistic wave height " + h + " in cascade " + c);
						assertTrue(Math.abs(sx) < 2.0f && Math.abs(sz) < 2.0f,
								"Unrealistic wave slope in cascade " + c);
						meanHeight += h;
						slopeSqSum += (double) sx * sx + (double) sz * sz;
					}
				}
				meanHeight /= (n * n);
				assertEquals(0.0, meanHeight, 2e-3, "DC wave elevation must be zero-mean in cascade " + c);
				avgEmpiricalSlopeVar[c] += (slopeSqSum / (n * n)) / sampleTimes.length;
			}
		}

		// Time-averaged spatial slope variance must agree closely with theoretical Parseval sum.
		assertEquals(expectedVar.x, avgEmpiricalSlopeVar[0], expectedVar.x * 0.18,
				"Cascade 0 spatial slope variance must match Parseval sum");
		assertEquals(expectedVar.y, avgEmpiricalSlopeVar[1], expectedVar.y * 0.18,
				"Cascade 1 spatial slope variance must match Parseval sum");
		assertEquals(expectedVar.z, avgEmpiricalSlopeVar[2], expectedVar.z * 0.18,
				"Cascade 2 spatial slope variance must match Parseval sum");
	}

	@Test
	void evolvesDeterministicallyWithTimeAndCachesIdenticalTimestamps() {
		OceanSpectrumSynthesizer synth = new OceanSpectrumSynthesizer(0xBEEFL);
		synth.update(2.5f);
		float hAt25 = synth.sampleField(0, 33, 71, 2);
		synth.update(5.0f);
		float hAt50 = synth.sampleField(0, 33, 71, 2);
		assertNotEquals(hAt25, hAt50, 1e-4f, "Dispersive modes must propagate over time");

		synth.update(2.5f);
		assertEquals(hAt25, synth.sampleField(0, 33, 71, 2), 1e-6f,
				"Wave field must be a pure deterministic function of waveTime");
		synth.dispose();
	}
}
