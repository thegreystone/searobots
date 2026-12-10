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

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.ShortBuffer;
import java.util.Arrays;
import java.util.SplittableRandom;
import java.util.stream.IntStream;

import com.jme3.math.Vector3f;
import com.jme3.texture.Image;
import com.jme3.texture.Texture;
import com.jme3.texture.Texture2D;
import com.jme3.texture.image.ColorSpace;
import com.jme3.util.BufferUtils;

/**
 * Real-time Tessendorf / Horvath (DigiPro 2015) ocean surface synthesizer built on the empirical
 * TMA (JONSWAP with Kitaigorodskii finite-depth attenuation) directional wave spectrum across three
 * non-overlapping, incommensurate wavenumber cascades.
 * <p>
 * Each {@value #GRID_SIZE}x{@value #GRID_SIZE} cascade evolves dispersive gravity-capillary modes
 * in frequency space and transforms exact frequency-domain slopes, elevation, and Choppy-wave
 * Jacobian crest convergence into linear {@link Image.Format#RGBA16F} textures ({@code R = dH/dx},
 * {@code G = dH/dz}, {@code B = height}, {@code A = -div(D)} crest convergence), eliminating 8-bit
 * heightmap stepping, DXT normal-map block artifacts, finite-difference errors, and repeating plane
 * wave bands at every zoom level.
 */
final class OceanSpectrumSynthesizer {

	static final int CASCADE_COUNT = 3;
	static final int GRID_SIZE = 128;
	private static final int LOG2_N = 7;

	/**
	 * Incommensurate patch lengths (meters) spanning long coastal swells (256 m), choppy wind waves
	 * (43 m), and crisp gravity-capillary glitter facets (7.3 m) with non-repeating ratios.
	 */
	static final float PATCH_L0 = 256.0f;
	static final float PATCH_L1 = 43.0f;
	static final float PATCH_L2 = 7.3f;
	private static final float[] PATCH_SIZES = {PATCH_L0, PATCH_L1, PATCH_L2};

	// Partition-of-unity wavenumber crossovers (rad/m) so every scale is represented once.
	private static final double K_CUT_01_LO = 0.42;
	private static final double K_CUT_01_HI = 0.72;
	private static final double K_CUT_12_LO = 2.60;
	private static final double K_CUT_12_HI = 4.40;
	private static final double K_CAPILLARY_PEAK = 370.0;
	private static final double GRAVITY = 9.81;

	// Coastal sea-state parameters calibrated to SeaRobots' default 0.45 m amplitude scale.
	private static final double WIND_SPEED_10M = 8.6;
	private static final double FETCH_METERS = 75_000.0;
	private static final double DEPTH_METERS = 48.0;
	private static final double JONSWAP_GAMMA = 3.3;
	private static final double HORVATH_SWELL = 0.36;
	private static final double AMPLITUDE_CALIBRATION = 0.68;
	private static final double TWO_PI = 2.0 * Math.PI;
	private static final double INV_TWO_PI = 1.0 / TWO_PI;
	private static final double HALF_PI = 0.5 * Math.PI;

	private final Cascade[] cascades = new Cascade[CASCADE_COUNT];
	private final Vector3f patchSizesVec = new Vector3f(PATCH_L0, PATCH_L1, PATCH_L2);
	private final Vector3f slopeVarianceVec;
	private final float[] bitReversedTwiddleRe;
	private final float[] bitReversedTwiddleIm;
	private final int[] bitReverseTable;
	private float lastEvaluatedTime = Float.NaN;

	OceanSpectrumSynthesizer() {
		this(0x5EA20B075FF7L);
	}

	OceanSpectrumSynthesizer(long seed) {
		this.bitReverseTable = buildBitReverseTable(GRID_SIZE, LOG2_N);
		this.bitReversedTwiddleRe = new float[GRID_SIZE];
		this.bitReversedTwiddleIm = new float[GRID_SIZE];
		precomputeTwiddles(bitReversedTwiddleRe, bitReversedTwiddleIm);

		SplittableRandom rng = new SplittableRandom(seed);
		float[] variances = new float[CASCADE_COUNT];
		for (int c = 0; c < CASCADE_COUNT; c++) {
			cascades[c] = buildCascade(c, PATCH_SIZES[c], rng.split());
			variances[c] = cascades[c].slopeVariance;
		}
		this.slopeVarianceVec = new Vector3f(variances[0], variances[1], variances[2]);
		update(0f);
	}

	Texture2D cascadeTexture(int index) {
		return cascades[index].texture;
	}

	Vector3f patchSizes() {
		return patchSizesVec;
	}

	/**
	 * Exact Parseval slope variance {@code E[(dH/dx)^2 + (dH/dz)^2]} per cascade, used by the water
	 * shader to transfer unresolved sub-pixel wave slopes into GGX microfacet roughness (Bruneton,
	 * Neyret &amp; Holzschuch 2010).
	 */
	Vector3f cascadeSlopeVariance() {
		return slopeVarianceVec;
	}

	float lastEvaluatedTime() {
		return lastEvaluatedTime;
	}

	/**
	 * Evaluates all three cascades at {@code waveTime} (seconds) and marks their {@code RGBA16F}
	 * GPU images dirty. Skips work if {@code waveTime} matches the already-uploaded state.
	 */
	void update(float waveTime) {
		if (Math.abs(waveTime - lastEvaluatedTime) < 1e-5f)
			return;
		lastEvaluatedTime = waveTime;
		IntStream.range(0, CASCADE_COUNT).parallel().forEach(c -> evaluateCascade(cascades[c], waveTime));
	}

	/**
	 * Package-private readback of the latest spatial fields for deterministic unit verification.
	 */
	float sampleField(int cascadeIndex, int x, int z, int channel) {
		Cascade c = cascades[cascadeIndex];
		int idx = ((z & (GRID_SIZE - 1)) * GRID_SIZE + (x & (GRID_SIZE - 1))) * 4 + channel;
		return Float.float16ToFloat(c.halfPixels.get(idx));
	}

	void dispose() {
		for (Cascade c : cascades) {
			if (c != null && c.texture.getImage() != null) {
				c.texture.getImage().dispose();
			}
		}
	}

	private void evaluateCascade(Cascade c, float time) {
		int len = GRID_SIZE * GRID_SIZE;
		float[] fftRe = c.fftRe;
		float[] fftIm = c.fftIm;
		float[] slopeXBuf = c.slopeXBuf;
		float[] slopeZBuf = c.slopeZBuf;
		Arrays.fill(fftRe, 0f);
		Arrays.fill(fftIm, 0f);
		Arrays.fill(slopeXBuf, 0f);
		Arrays.fill(slopeZBuf, 0f);

		float[] h0Re = c.h0Re;
		float[] h0Im = c.h0Im;
		float[] h0NegRe = c.h0ConjNegRe;
		float[] h0NegIm = c.h0ConjNegIm;
		float[] omega = c.omega;
		float[] kxArr = c.kx;
		float[] kzArr = c.kz;
		int[] active = c.activeBins;
		double t = time;

		// Pass A: Hermitian-packed exact frequency-domain slopes over non-zero spectral modes only.
		for (int a = 0; a < active.length; a++) {
			int i = active[a];
			double phase = omega[i] * t;
			float sinP = fastSin(phase);
			float cosP = fastSin(phase + HALF_PI);

			float hr = (h0Re[i] * cosP - h0Im[i] * sinP) + (h0NegRe[i] * cosP + h0NegIm[i] * sinP);
			float hi = (h0Re[i] * sinP + h0Im[i] * cosP) + (h0NegIm[i] * cosP - h0NegRe[i] * sinP);

			float kx = kxArr[i];
			float kz = kzArr[i];
			fftRe[i] = -kx * hi - kz * hr;
			fftIm[i] = kx * hr - kz * hi;
			slopeXBuf[i] = hr;
			slopeZBuf[i] = hi;
		}

		ifft2D(fftRe, fftIm);

		// Swap spatial slopes into slopeXBuf/slopeZBuf while building Pass B in fftRe/fftIm.
		float[] kMagArr = c.kMag;
		for (int i = 0; i < len; i++) {
			float sx = fftRe[i];
			float sz = fftIm[i];
			float hr = slopeXBuf[i];
			float hi = slopeZBuf[i];
			float km = kMagArr[i];

			slopeXBuf[i] = sx;
			slopeZBuf[i] = sz;
			fftRe[i] = hr - km * hi;
			fftIm[i] = hi + km * hr;
		}

		ifft2D(fftRe, fftIm);

		short[] halfScratch = c.halfScratch;
		for (int i = 0; i < len; i++) {
			int base = i << 2;
			halfScratch[base] = Float.floatToFloat16(slopeXBuf[i]);
			halfScratch[base + 1] = Float.floatToFloat16(slopeZBuf[i]);
			halfScratch[base + 2] = Float.floatToFloat16(fftRe[i]);
			halfScratch[base + 3] = Float.floatToFloat16(fftIm[i]);
		}
		c.halfPixels.put(0, halfScratch);
		c.image.setUpdateNeeded();
	}

	private static float fastSin(double rad) {
		double a = rad - TWO_PI * Math.rint(rad * INV_TWO_PI);
		double x = a > HALF_PI ? Math.PI - a : (a < -HALF_PI ? -Math.PI - a : a);
		double x2 = x * x;
		return (float) (x * (1.0 + x2 * (-1.6666666664079704e-1
				+ x2 * (8.333330318352594e-3 + x2 * (-1.9840832823135e-4 + x2 * 2.752397106775e-6)))));
	}

	private void ifft2D(float[] re, float[] im) {
		int n = GRID_SIZE;
		for (int row = 0; row < n; row++) {
			ifft1DRow(re, im, row << LOG2_N);
		}
		transpose128(re, im);
		for (int col = 0; col < n; col++) {
			ifft1DRow(re, im, col << LOG2_N);
		}
		transpose128(re, im);
	}

	private static void transpose128(float[] re, float[] im) {
		int n = GRID_SIZE;
		for (int r = 0; r < n; r++) {
			int rowBase = r << LOG2_N;
			for (int c = r + 1; c < n; c++) {
				int a = rowBase + c;
				int b = (c << LOG2_N) + r;
				float tr = re[a];
				re[a] = re[b];
				re[b] = tr;
				float ti = im[a];
				im[a] = im[b];
				im[b] = ti;
			}
		}
	}

	private void ifft1DRow(float[] re, float[] im, int offset) {
		int n = GRID_SIZE;
		int[] rev = bitReverseTable;
		for (int i = 0; i < n; i++) {
			int j = rev[i];
			if (j > i) {
				int ai = offset + i;
				int aj = offset + j;
				float tr = re[ai];
				float ti = im[ai];
				re[ai] = re[aj];
				im[ai] = im[aj];
				re[aj] = tr;
				im[aj] = ti;
			}
		}

		float[] twRe = bitReversedTwiddleRe;
		float[] twIm = bitReversedTwiddleIm;
		int twiddleBase = 0;
		for (int halfSize = 1; halfSize < n; halfSize <<= 1) {
			int step = halfSize << 1;
			for (int group = offset, end = offset + n; group < end; group += step) {
				for (int pair = 0; pair < halfSize; pair++) {
					float wr = twRe[twiddleBase + pair];
					float wi = twIm[twiddleBase + pair];
					int even = group + pair;
					int odd = even + halfSize;
					float or = re[odd];
					float oi = im[odd];
					// Unnormalized inverse DFT: exp(+i 2 pi m x / N) -> wr = cos, wi = +sin.
					float tr = wr * or - wi * oi;
					float ti = wr * oi + wi * or;
					float er = re[even];
					float ei = im[even];
					re[even] = er + tr;
					im[even] = ei + ti;
					re[odd] = er - tr;
					im[odd] = ei - ti;
				}
			}
			twiddleBase += halfSize;
		}
	}

	private static void precomputeTwiddles(float[] twRe, float[] twIm) {
		int pos = 0;
		for (int halfSize = 1; halfSize < GRID_SIZE; halfSize <<= 1) {
			double angleStep = Math.PI / halfSize;
			for (int k = 0; k < halfSize; k++) {
				double angle = angleStep * k;
				twRe[pos] = (float) Math.cos(angle);
				twIm[pos] = (float) Math.sin(angle);
				pos++;
			}
		}
	}

	private static int[] buildBitReverseTable(int n, int bits) {
		int[] table = new int[n];
		for (int i = 0; i < n; i++) {
			table[i] = Integer.reverse(i) >>> (32 - bits);
		}
		return table;
	}

	private static Cascade buildCascade(int cascadeIdx, float patchLength, SplittableRandom rng) {
		int n = GRID_SIZE;
		int len = n * n;
		float[] h0Re = new float[len];
		float[] h0Im = new float[len];
		float[] h0ConjNegRe = new float[len];
		float[] h0ConjNegIm = new float[len];
		float[] omega = new float[len];
		float[] kxArr = new float[len];
		float[] kzArr = new float[len];
		float[] kMagArr = new float[len];

		double dk = (2.0 * Math.PI) / patchLength;
		double fetchTilde = GRAVITY * FETCH_METERS / (WIND_SPEED_10M * WIND_SPEED_10M);
		double alphaPhillips = 0.076 * Math.pow(fetchTilde, -0.22);
		double omegaPeak = 22.0 * Math.cbrt((GRAVITY * GRAVITY) / (WIND_SPEED_10M * FETCH_METERS));

		for (int iz = 0; iz < n; iz++) {
			int nz = iz <= n / 2 ? iz : iz - n;
			for (int ix = 0; ix < n; ix++) {
				int nx = ix <= n / 2 ? ix : ix - n;
				int idx = iz * n + ix;
				// Omit DC and unpaired Nyquist borders so Hermitian symmetry is exact.
				if ((nx == 0 && nz == 0) || ix == n / 2 || iz == n / 2) {
					continue;
				}
				double kx = nx * dk;
				double kz = nz * dk;
				double k = Math.hypot(kx, kz);
				double bandWeight = cascadeBandWeight(cascadeIdx, k);
				if (bandWeight <= 1e-8) {
					continue;
				}

				double w = dispersionOmega(k);
				double dwdk = dispersionGroupVelocity(k);
				double sTma = tmaOmnidirectionalSpectrum(w, omegaPeak, alphaPhillips);
				double dirSpread = horvathDirectionalSpread(kx / k, w, omegaPeak);
				double psi2D = (sTma * dwdk / k) * dirSpread * AMPLITUDE_CALIBRATION * AMPLITUDE_CALIBRATION;

				// E[|h0(k)|^2] = 0.5 * Psi(k) * bandWeight * dk^2 -> amp per N(0,1) component is 0.5 * sqrt(...) * dk.
				double amp = 0.5 * Math.sqrt(Math.max(0.0, psi2D * bandWeight)) * dk;
				double gRe = nextGaussian(rng);
				double gIm = nextGaussian(rng);

				h0Re[idx] = (float) (gRe * amp);
				h0Im[idx] = (float) (gIm * amp);
				omega[idx] = (float) w;
				kxArr[idx] = (float) kx;
				kzArr[idx] = (float) kz;
				kMagArr[idx] = (float) k;
			}
		}

		double slopeVarAccum = 0.0;
		int activeCount = 0;
		for (int iz = 0; iz < n; iz++) {
			int negIz = (n - iz) & (n - 1);
			for (int ix = 0; ix < n; ix++) {
				int negIx = (n - ix) & (n - 1);
				int idx = iz * n + ix;
				int negIdx = negIz * n + negIx;
				h0ConjNegRe[idx] = h0Re[negIdx];
				h0ConjNegIm[idx] = -h0Im[negIdx];

				if (omega[idx] == 0f && omega[negIdx] != 0f) {
					omega[idx] = omega[negIdx];
					kxArr[idx] = -kxArr[negIdx];
					kzArr[idx] = -kzArr[negIdx];
					kMagArr[idx] = kMagArr[negIdx];
				}
				if (omega[idx] != 0f) {
					activeCount++;
				}

				// Exact Parseval slope variance for this realization's spectral amplitudes.
				double eMode = (double) h0Re[idx] * h0Re[idx] + (double) h0Im[idx] * h0Im[idx]
						+ (double) h0Re[negIdx] * h0Re[negIdx] + (double) h0Im[negIdx] * h0Im[negIdx];
				double kSq = (double) kxArr[idx] * kxArr[idx] + (double) kzArr[idx] * kzArr[idx];
				slopeVarAccum += kSq * eMode;
			}
		}

		int[] activeBins = new int[activeCount];
		int p = 0;
		for (int i = 0; i < len; i++) {
			if (omega[i] != 0f) {
				activeBins[p++] = i;
			}
		}

		ByteBuffer byteBuffer = BufferUtils.createByteBuffer(len * 4 * 2).order(ByteOrder.nativeOrder());
		Image image = new Image(Image.Format.RGBA16F, n, n, byteBuffer, ColorSpace.Linear);
		Texture2D tex = new Texture2D(image);
		tex.setName("OceanSpectrumCascade" + cascadeIdx);
		tex.setWrap(Texture.WrapMode.Repeat);
		tex.setMagFilter(Texture.MagFilter.Bilinear);
		tex.setMinFilter(Texture.MinFilter.BilinearNoMipMaps);
		return new Cascade(tex, image, byteBuffer.asShortBuffer(), new short[len * 4], h0Re, h0Im, h0ConjNegRe,
				h0ConjNegIm, omega, kxArr, kzArr, kMagArr, activeBins, new float[len], new float[len], new float[len],
				new float[len], (float) slopeVarAccum);
	}

	static double cascadeBandWeight(int cascadeIdx, double k) {
		double s01 = smoothstep(K_CUT_01_LO, K_CUT_01_HI, k);
		double s12 = smoothstep(K_CUT_12_LO, K_CUT_12_HI, k);
		return switch (cascadeIdx) {
		case 0 -> 1.0 - s01;
		case 1 -> s01 * (1.0 - s12);
		case 2 -> s12 * (1.0 - smoothstep(36.0, 52.0, k));
		default -> 0.0;
		};
	}

	static double dispersionOmega(double k) {
		double capillary = 1.0 + (k * k) / (K_CAPILLARY_PEAK * K_CAPILLARY_PEAK);
		double depthTerm = Math.tanh(Math.min(k * DEPTH_METERS, 20.0));
		return Math.sqrt(GRAVITY * k * capillary * depthTerm);
	}

	private static double dispersionGroupVelocity(double k) {
		double eps = Math.max(1e-6, k * 1e-4);
		return (dispersionOmega(k + eps) - dispersionOmega(Math.max(1e-8, k - eps))) / (2.0 * eps);
	}

	/**
	 * TMA omnidirectional wave energy spectrum {@code S_TMA(w) = S_JONSWAP(w) * Phi(w, depth)}
	 * (Bouws et al. 1985; Horvath DigiPro 2015).
	 */
	static double tmaOmnidirectionalSpectrum(double w, double omegaPeak, double alphaPhillips) {
		if (w <= 1e-5)
			return 0.0;
		double ratio = omegaPeak / w;
		double r4 = ratio * ratio * ratio * ratio;
		double w5 = w * w * w * w * w;
		double piersonMoskowitz = (alphaPhillips * GRAVITY * GRAVITY / w5) * Math.exp(-1.25 * r4);

		double sigma = w <= omegaPeak ? 0.07 : 0.09;
		double diff = (w - omegaPeak) / (sigma * omegaPeak);
		double jonswapPeak = Math.pow(JONSWAP_GAMMA, Math.exp(-0.5 * diff * diff));

		// Kitaigorodskii finite-depth factor Phi(omega_h).
		double omegaH = w * Math.sqrt(DEPTH_METERS / GRAVITY);
		double phiDepth;
		if (omegaH <= 1.0) {
			phiDepth = 0.5 * omegaH * omegaH;
		} else if (omegaH < 2.0) {
			double d = 2.0 - omegaH;
			phiDepth = 1.0 - 0.5 * d * d;
		} else {
			phiDepth = 1.0;
		}
		// High-frequency capillary damping prevents noisy excess sub-centimeter energy.
		double capillaryRollOff = Math.exp(-w * w / (95.0 * 95.0));
		return piersonMoskowitz * jonswapPeak * phiDepth * capillaryRollOff;
	}

	/**
	 * Hasselmann (1980) empirical directional spreading shaped with Horvath's (2015) swell control,
	 * normalized over {@code [-pi, pi]} so total omnidirectional energy is preserved.
	 */
	private static double horvathDirectionalSpread(double cosThetaToWind, double w, double omegaPeak) {
		double ratio = w / omegaPeak;
		double mu = (WIND_SPEED_10M * omegaPeak) / GRAVITY;
		double sHasselmann = w <= omegaPeak ? 6.97 * Math.pow(ratio, 4.06)
				: 9.77 * Math.pow(ratio, -2.33 - 1.45 * (mu - 1.17));
		sHasselmann = Math.clamp(sHasselmann, 1.1, 24.0);
		double sSwell = 14.0 * Math.tanh(omegaPeak / w) * HORVATH_SWELL * HORVATH_SWELL;
		double s = sHasselmann + sSwell;

		// Normalized density proportional to cos^(2s)(theta / 2) + subtle cross-chop floor at high w.
		double halfCosSq = Math.max(0.0, 0.5 * (1.0 + cosThetaToWind));
		double raw = Math.pow(halfCosSq, s);
		double norm = cosPower2sIntegral(s);
		double highFreqIsotropy = 0.04 * smoothstep(omegaPeak * 1.6, omegaPeak * 4.5, w);
		return (1.0 - highFreqIsotropy) * (raw / norm) + highFreqIsotropy * (1.0 / (2.0 * Math.PI));
	}

	/**
	 * Numerical quadrature of {@code integral_{-pi}^{pi} cos^{2s}(theta/2) dtheta} (64-step
	 * midpoint).
	 */
	private static double cosPower2sIntegral(double s) {
		int steps = 64;
		double dTheta = (2.0 * Math.PI) / steps;
		double sum = 0.0;
		for (int i = 0; i < steps; i++) {
			double theta = -Math.PI + (i + 0.5) * dTheta;
			double halfCosSq = Math.max(0.0, 0.5 * (1.0 + Math.cos(theta)));
			sum += Math.pow(halfCosSq, s);
		}
		return Math.max(sum * dTheta, 1e-8);
	}

	private static double smoothstep(double edge0, double edge1, double x) {
		double t = Math.clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
		return t * t * (3.0 - 2.0 * t);
	}

	private static double nextGaussian(SplittableRandom rng) {
		double u1 = Math.max(1e-12, rng.nextDouble());
		double u2 = rng.nextDouble() * (2.0 * Math.PI);
		return Math.sqrt(-2.0 * Math.log(u1)) * Math.cos(u2);
	}

	private record Cascade(Texture2D texture, Image image, ShortBuffer halfPixels, short[] halfScratch, float[] h0Re,
			float[] h0Im, float[] h0ConjNegRe, float[] h0ConjNegIm, float[] omega, float[] kx, float[] kz, float[] kMag,
			int[] activeBins, float[] fftRe, float[] fftIm, float[] slopeXBuf, float[] slopeZBuf, float slopeVariance) {
	}
}
