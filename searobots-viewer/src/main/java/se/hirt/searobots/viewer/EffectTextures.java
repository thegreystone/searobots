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
import java.util.ArrayList;

import com.jme3.math.FastMath;
import com.jme3.texture.Image;
import com.jme3.texture.Texture;
import com.jme3.texture.Texture2D;
import com.jme3.texture.Texture3D;
import com.jme3.texture.image.ColorSpace;
import com.jme3.util.BufferUtils;

/**
 * Procedural textures for the underwater effects (explosions and wrecks): bubbles, big, in swarms
 * and smoky, the mottled skin of a gas bubble, froth and jets of spray, an oil slick and debris.
 * Each is generated once and shared.
 */
final class EffectTextures {
	private static Texture2D bigBubbles, bubbleSwarm, smokySkin, puffs, froth, oilSlick, debris, streak, pressureWave,
			machCrescent, foamRing, softGlare, subsurfaceBoil, spraySpike;
	private static Texture3D infernoVolume;

	private EffectTextures() {
	}

	/**
	 * Big air bubbles, four in a row, as they really rise: not round but wobbly, flattened
	 * ellipsoids and spherical caps (domed on top, flat or dished underneath), clear inside, with a
	 * thin silvery edge, brightest on top where it mirrors the light from the surface, and a darker
	 * band just inside it where the light bends. White, to be tinted by the particle colour; keep
	 * them upright (no random angle).
	 */
	static synchronized Texture2D bigBubbles() {
		if (bigBubbles == null) {
			// Per bubble: half width, height above the centre, depth below it (small: a cap), wobble
			float[][] shapes = {{0.92f, 0.62f, 0.18f, 0.06f}, {0.8f, 0.75f, 0.45f, 0.09f}, {0.95f, 0.5f, 0.1f, 0.05f},
					{0.85f, 0.7f, 0.3f, 0.12f}};
			bigBubbles = atlas(128, shapes.length, (cell, dx, dy) -> {
				float[] s = shapes[cell];
				// Shift down so the dome sits in the middle of the cell
				float y = dy + 0.5f * (s[1] - s[2]);
				float a = FastMath.atan2(y, dx);
				float c = FastMath.cos(a), sn = FastMath.sin(a);
				float h = sn > 0f ? s[1] : s[2];
				float edge = 1f / FastMath.sqrt((c / s[0]) * (c / s[0]) + (sn / h) * (sn / h));
				// Wobble: the outline ripples round the bubble
				float u = (a + FastMath.PI) / FastMath.TWO_PI * 8f;
				edge *= 1f + s[3] * (2f * fbm(u, cell * 5f, 8, 3) - 1f);
				float e = FastMath.sqrt(dx * dx + y * y) / edge;
				if (e >= 1f)
					return new float[] {1f, 1f, 1f, 0f};
				float aa = smooth((1f - e) / 0.035f);
				float top = 0.3f + 0.7f * smooth(0.5f + 0.6f * sn); // the edge mirrors the bright surface above
				float rim = FastMath.pow(e, 14f) * top;
				float band = smooth((e - 0.72f) / 0.16f) * (1f - smooth((e - 0.93f) / 0.05f)); // light bent away
				float ripple = fbm(dx * 3f + 2f + cell * 3f, y * 3f + 2f, 16, 3);
				float grey = Math.min(1f, 0.55f + 0.45f * rim / Math.max(0.01f, rim + 0.15f * band));
				float alpha = 0.04f + 0.05f * ripple + 0.12f * band + 0.9f * rim;
				return new float[] {grey, grey, Math.min(1f, grey * 1.03f), Math.min(1f, alpha) * aa};
			});
		}
		return bigBubbles;
	}

	/**
	 * Swarms of small bubbles, four in a row: dozens of tiny ones of mixed sizes, thickest in the
	 * middle, each a clear disc with a bright top edge. White, to be tinted by the particle colour.
	 */
	static synchronized Texture2D bubbleSwarm() {
		if (bubbleSwarm == null) {
			int cells = 4, per = 92;
			float[][][] swarm = new float[cells][per][];
			var r = new java.util.Random(0x5EA_B0B);
			for (int c = 0; c < cells; c++)
				for (int i = 0; i < per; i++) {
					// Dense Gaussian cluster of countless micro-bubbles plus a few glossy spherical caps
					float x = (float) r.nextGaussian() * 0.34f, y = (float) r.nextGaussian() * 0.38f;
					float size = 0.013f + 0.070f * (float) Math.pow(r.nextFloat(), 3.2);
					swarm[c][i] = new float[] {x, y, size, 0.80f + 0.55f * r.nextFloat()};
				}
			bubbleSwarm = atlas(192, cells, (cell, dx, dy) -> {
				float alpha = 0f, grey = 0.75f;
				for (float[] b : swarm[cell]) {
					float bx = dx - b[0], by = dy - b[1];
					float e = FastMath.sqrt(bx * bx + by * by) / b[2];
					if (e >= 1f)
						continue;
					float top = 0.32f + 0.68f * smooth(0.5f + 0.65f * by / (e * b[2] + 1e-4f));
					float rim = FastMath.pow(e, 6.5f) * top * b[3];
					float spec = FastMath.exp(-FastMath.sqr((bx + 0.22f * b[2]) / (0.26f * b[2]))
							- FastMath.sqr((by - 0.46f * b[2]) / (0.20f * b[2])));
					float a = Math.min(1f, (0.10f + 0.88f * rim + 0.55f * spec) * smooth((1f - e) / 0.16f));
					if (a > alpha) {
						alpha = a;
						grey = Math.min(1f, 0.64f + 0.36f * Math.min(1f, rim * 1.6f + spec));
					}
				}
				// Fade out towards the cell's edge, so no swarm shows the square it came in
				float d = FastMath.sqrt(dx * dx + dy * dy);
				return new float[] {grey * 0.96f, grey * 0.99f, Math.min(1f, grey * 1.04f),
						alpha * smooth((1f - d) / 0.26f)};
			});
		}
		return bubbleSwarm;
	}

	/**
	 * The skin of a gas bubble, to wrap round a sphere: mottled grey with uneven transparency, so
	 * the bubble looks lumpy and full of smoke. Repeats left to right.
	 */
	static synchronized Texture2D smokySkin() {
		if (smokySkin == null) {
			int w = 256, h = 128;
			ByteBuffer buf = BufferUtils.createByteBuffer(w * h * 4);
			for (int y = 0; y < h; y++) {
				for (int x = 0; x < w; x++) {
					float n = fbm(x / 32f, y / 32f, 8, 4);
					float detail = fbm(x / 8f, y / 8f, 32, 2);
					float grey = 0.45f + 0.5f * n + 0.15f * (detail - 0.5f);
					float a = FastMath.clamp(0.25f + 0.9f * (n - 0.35f) + 0.2f * (detail - 0.5f), 0.1f, 1f);
					put(buf, grey, grey, grey, a);
				}
			}
			buf.flip();
			smokySkin = texture(w, h, buf, Texture.WrapMode.Repeat);
		}
		return smokySkin;
	}

	/**
	 * Puffs of spray, mist or murk, eight in a row: soft, cloudy and ragged at the edge, white
	 * throughout (even where clear), to be tinted by the particle colour. Stands in for jME's
	 * Smoke.png, whose clear edges are green and tint whatever is built up out of many puffs.
	 */
	static synchronized Texture2D puffs() {
		if (puffs == null) {
			int cell = 64, cells = 8;
			ByteBuffer buf = BufferUtils.createByteBuffer(cell * cells * cell * 4);
			for (int y = 0; y < cell; y++) {
				for (int x = 0; x < cell * cells; x++) {
					float dx = ((x % cell) + 0.5f - cell / 2f) / (cell / 2f), dy = (y + 0.5f - cell / 2f) / (cell / 2f);
					float d = FastMath.sqrt(dx * dx + dy * dy);
					float n = fbm(x / 16f, y / 16f + 7f * (x / cell), 32, 4);
					float a = smooth((1f - d) / 0.5f + 0.9f * (n - 0.5f)) * (0.45f + 0.55f * n);
					put(buf, 1f, 1f, 1f, a);
				}
			}
			buf.flip();
			puffs = texture(cell * cells, cell, buf, Texture.WrapMode.EdgeClamp);
		}
		return puffs;
	}

	/**
	 * Churned white water, to wrap round a dome of spray: dense froth, mottled with greyer, thinner
	 * patches. Repeats left to right.
	 */
	static synchronized Texture2D froth() {
		if (froth == null) {
			int w = 256, h = 128;
			ByteBuffer buf = BufferUtils.createByteBuffer(w * h * 4);
			for (int y = 0; y < h; y++) {
				for (int x = 0; x < w; x++) {
					float n = fbm(x / 32f, y / 32f, 8, 4);
					float detail = fbm(x / 8f, y / 8f, 32, 2);
					float grey = 0.78f + 0.22f * n + 0.1f * (detail - 0.5f);
					put(buf, grey, grey, grey, FastMath.clamp(0.6f + 0.5f * n + 0.15f * (detail - 0.5f), 0f, 1f));
				}
			}
			buf.flip();
			froth = texture(w, h, buf, Texture.WrapMode.Repeat);
		}
		return froth;
	}

	/**
	 * A patch of oil on the water: dark, with a ragged edge and a faint rainbow sheen, for a quad
	 * lying on the surface.
	 */
	static synchronized Texture2D oilSlick() {
		if (oilSlick == null)
			oilSlick = disc(256, (dx, dy, d, n) -> {
				float edge = smooth((1f - d + 0.45f * (n - 0.5f)) * 3f);
				float sheen = fbm((dx + 1f) * 2f, (dy + 1f) * 2f, 4, 3);
				float hue = sheen * 4f;
				float k = 0.09f * smooth((sheen - 0.4f) * 2.5f);
				float r = 0.24f + k * (0.5f + 0.5f * FastMath.sin(hue * FastMath.TWO_PI));
				float g = 0.18f + k * (0.5f + 0.5f * FastMath.sin(hue * FastMath.TWO_PI + 2.1f));
				float b = 0.1f + k * (0.5f + 0.5f * FastMath.sin(hue * FastMath.TWO_PI + 4.2f));
				return new float[] {r, g, b, 0.85f * edge * (0.75f + 0.25f * n)};
			});
		return oilSlick;
	}

	/**
	 * A jet of spray: a narrow streak of white water running up the middle, soft and broken at the
	 * edges and ends, for particles that face their velocity.
	 */
	static synchronized Texture2D streak() {
		if (streak == null)
			streak = disc(64, (dx, dy, d, n) -> {
				float width = 0.22f + 0.12f * n;
				float across = Math.max(0f, 1f - Math.abs(dx) / width);
				float along = smooth((1f - Math.abs(dy)) / 0.6f);
				float a = across * across * along * (0.55f + 0.45f * n);
				return new float[] {1f, 1f, 1f, Math.min(1f, 1.4f * a)};
			});
		return streak;
	}

	/**
	 * Volumetric underwater optical flash glare with cinema anamorphic horizontal streak: tight
	 * white-gold breach core, steep inverse-power Mie scatter (no flat yellow disc plateau), subtle
	 * radial Tyndall shafts, and a horizontal anamorphic lens streak.
	 */
	static synchronized Texture2D softGlare() {
		if (softGlare == null)
			softGlare = disc(256, (dx, dy, d, n) -> {
				float angle = FastMath.atan2(dy, dx);
				float u = (angle + FastMath.PI) / FastMath.TWO_PI;
				float s1 = valueNoise(u * 7f, 1.3f, 7);
				float s2 = valueNoise(u * 13f + 2.1f, 3.7f, 13);
				float s3 = valueNoise(u * 23f + 4.4f, 6.2f, 23);
				float shafts = FastMath.pow(FastMath.clamp(0.45f * s1 + 0.35f * s2 + 0.20f * s3, 0f, 1f), 2.3f);

				float hotCore = FastMath.exp(-d * d * 38f);
				float innerScatter = 0.34f * FastMath.exp(-d * 5.8f);
				float scatterRays = 0.36f * shafts * FastMath.exp(-d * 4.2f) * smooth(d / 0.09f);
				float anamorphic = 0.62f * FastMath.exp(-dy * dy * 460f) * FastMath.exp(-Math.abs(dx) * 2.8f)
						* smooth((1f - Math.abs(dx)) / 0.20f);
				float edgeFade = smooth((1f - d) / 0.46f);
				float radialAlpha = (hotCore + innerScatter + scatterRays) * edgeFade;
				float alpha = FastMath.clamp(radialAlpha + anamorphic, 0f, 1f);

				float coreWarmth = FastMath.exp(-d * d * 18f);
				float streakMix = anamorphic / Math.max(1e-4f, alpha);
				float r = FastMath.interpolateLinear(streakMix * (1f - coreWarmth), 1.0f, 0.78f);
				float g = FastMath.interpolateLinear(streakMix * (1f - coreWarmth), 0.68f + 0.30f * coreWarmth, 0.90f);
				float b = FastMath.interpolateLinear(streakMix * (1f - coreWarmth), 0.32f + 0.62f * coreWarmth, 1.0f);
				return new float[] {r, g, b, alpha};
			});
		return softGlare;
	}

	/**
	 * Subsurface water-boil glow on the ocean surface right above a shallow detonation:
	 * incandescent amber firelight in the middle diffusing outward into bright turquoise backlit
	 * seawater.
	 */
	static synchronized Texture2D subsurfaceBoil() {
		if (subsurfaceBoil == null)
			subsurfaceBoil = disc(256, (dx, dy, d, n) -> {
				float detail = fbm((dx + 2.4f) * 6f, (dy + 2.4f) * 6f, 12, 3);
				float boil = 0.62f + 0.38f * detail;
				float radial = FastMath.exp(-d * d * 3.4f) * smooth((1f - d) / 0.28f) * boil;
				float fireCenter = FastMath.exp(-d * d * 10.5f);
				float r = FastMath.interpolateLinear(fireCenter, 0.18f, 1.0f);
				float g = FastMath.interpolateLinear(fireCenter, 0.86f, 0.78f);
				float b = FastMath.interpolateLinear(fireCenter, 0.96f, 0.38f);
				return new float[] {r, g, b, FastMath.clamp(radial, 0f, 1f)};
			});
		return subsurfaceBoil;
	}

	/**
	 * Seamless 3D-tileable 64x64x64 RGBA volume packing Nubis-style Perlin-Worley billowing cloud
	 * density (R), multi-octave inverted 3D Worley cauliflower cells (G), 3D Voronoi F2-F1 fissure
	 * veins (B), and a 3D periodic domain-warp field (A). Sampled via hardware trilinear filtering.
	 */
	static synchronized Texture3D infernoVolume() {
		if (infernoVolume == null) {
			int dim = 64;
			var rng = new java.util.Random(0x5EA_F12EL);
			float[] pts4 = worleyPoints(4, rng);
			float[] pts8 = worleyPoints(8, rng);
			float[] pts16 = worleyPoints(16, rng);
			ByteBuffer buf = BufferUtils.createByteBuffer(dim * dim * dim * 4);
			float[] f4 = new float[2], f8 = new float[2], f16 = new float[2];
			for (int iz = 0; iz < dim; iz++) {
				float w = (iz + 0.5f) / dim;
				for (int iy = 0; iy < dim; iy++) {
					float v = (iy + 0.5f) / dim;
					for (int ix = 0; ix < dim; ix++) {
						float u = (ix + 0.5f) / dim;
						worley3(u, v, w, 4, pts4, f4);
						worley3(u, v, w, 8, pts8, f8);
						worley3(u, v, w, 16, pts16, f16);

						float c4 = 1f - FastMath.clamp(f4[0] / 0.86f, 0f, 1f);
						float c8 = 1f - FastMath.clamp(f8[0] / 0.86f, 0f, 1f);
						float c16 = 1f - FastMath.clamp(f16[0] / 0.86f, 0f, 1f);
						float worleyFbm = 0.56f * c4 + 0.30f * c8 + 0.14f * c16;

						float perlin = fbm3Periodic(u * 4f, v * 4f, w * 4f, 4, 3, 17);
						float erode = (1f - worleyFbm) * 0.56f;
						float perlinWorley = FastMath.clamp((perlin - erode) / (1f - erode + 1e-4f), 0f, 1f);

						float cauliflower = FastMath.clamp(0.55f * c8 * c8 + 0.45f * c16, 0f, 1f);

						float seam8 = 1f - smooth((f8[1] - f8[0]) / 0.27f);
						float seam16 = 1f - smooth((f16[1] - f16[0]) / 0.24f);
						float voronoiVeins = FastMath.clamp(0.68f * seam8 * seam8 + 0.42f * seam16 * seam16, 0f, 1f);

						float warp = fbm3Periodic(u * 4f + 3.1f, v * 4f + 7.7f, w * 4f + 1.9f, 4, 3, 91);
						put(buf, perlinWorley, cauliflower, voronoiVeins, warp);
					}
				}
			}
			buf.flip();
			ArrayList<ByteBuffer> slices = new ArrayList<>(1);
			slices.add(buf);
			Image image = new Image(Image.Format.RGBA8, dim, dim, dim, slices, ColorSpace.Linear);
			Texture3D tex = new Texture3D(image);
			tex.setWrap(Texture.WrapMode.Repeat);
			tex.setMinFilter(Texture.MinFilter.BilinearNoMipMaps);
			tex.setMagFilter(Texture.MagFilter.Bilinear);
			infernoVolume = tex;
		}
		return infernoVolume;
	}

	private static float[] worleyPoints(int period, java.util.Random rng) {
		float[] pts = new float[period * period * period * 3];
		for (int i = 0; i < pts.length; i++)
			pts[i] = 0.12f + 0.76f * rng.nextFloat();
		return pts;
	}

	private static void worley3(float u, float v, float w, int period, float[] pts, float[] outF1F2) {
		float x = u * period, y = v * period, z = w * period;
		int cx = (int) Math.floor(x), cy = (int) Math.floor(y), cz = (int) Math.floor(z);
		int mask = period - 1;
		float d1 = 1e9f, d2 = 1e9f;
		for (int dz = -1; dz <= 1; dz++) {
			int nz = cz + dz;
			int iz = nz & mask;
			for (int dy = -1; dy <= 1; dy++) {
				int ny = cy + dy;
				int iy = ny & mask;
				int rowBase = (iz * period + iy) * period;
				for (int dx = -1; dx <= 1; dx++) {
					int nx = cx + dx;
					int idx = (rowBase + (nx & mask)) * 3;
					float px = nx + pts[idx] - x;
					float py = ny + pts[idx + 1] - y;
					float pz = nz + pts[idx + 2] - z;
					float distSq = px * px + py * py + pz * pz;
					if (distSq < d1) {
						d2 = d1;
						d1 = distSq;
					} else if (distSq < d2) {
						d2 = distSq;
					}
				}
			}
		}
		outF1F2[0] = FastMath.sqrt(d1);
		outF1F2[1] = FastMath.sqrt(d2);
	}

	private static float fbm3Periodic(float x, float y, float z, int period, int octaves, int seed) {
		float sum = 0f, amp = 0.5f, total = 0f;
		for (int o = 0; o < octaves; o++) {
			sum += amp * valueNoise3(x, y, z, period, seed + o * 37);
			total += amp;
			x *= 2f;
			y *= 2f;
			z *= 2f;
			period *= 2;
			amp *= 0.5f;
		}
		return sum / total;
	}

	private static float valueNoise3(float x, float y, float z, int period, int seed) {
		int x0 = (int) Math.floor(x), y0 = (int) Math.floor(y), z0 = (int) Math.floor(z);
		float fx = smooth(x - x0), fy = smooth(y - y0), fz = smooth(z - z0);
		float c000 = lattice3(x0, y0, z0, period, seed);
		float c100 = lattice3(x0 + 1, y0, z0, period, seed);
		float c010 = lattice3(x0, y0 + 1, z0, period, seed);
		float c110 = lattice3(x0 + 1, y0 + 1, z0, period, seed);
		float c001 = lattice3(x0, y0, z0 + 1, period, seed);
		float c101 = lattice3(x0 + 1, y0, z0 + 1, period, seed);
		float c011 = lattice3(x0, y0 + 1, z0 + 1, period, seed);
		float c111 = lattice3(x0 + 1, y0 + 1, z0 + 1, period, seed);
		float xy0 = FastMath.interpolateLinear(fy, FastMath.interpolateLinear(fx, c000, c100),
				FastMath.interpolateLinear(fx, c010, c110));
		float xy1 = FastMath.interpolateLinear(fy, FastMath.interpolateLinear(fx, c001, c101),
				FastMath.interpolateLinear(fx, c011, c111));
		return FastMath.interpolateLinear(fz, xy0, xy1);
	}

	private static float lattice3(int x, int y, int z, int period, int seed) {
		x = Math.floorMod(x, period);
		y = Math.floorMod(y, period);
		z = Math.floorMod(z, period);
		int h = x * 374761393 + y * 668265263 + z * 2147483647 + seed * 1597334677;
		h = (h ^ (h >>> 13)) * 1274126177;
		return ((h ^ (h >>> 16)) & 0xFFFF) / 65535f;
	}

	/**
	 * Acoustic pressure / condensation wave: a single crisp leading Mach front with a soft trailing
	 * rarefaction vapour halo and subtle azimuthal turbulence (replaces double-ring cartoon
	 * sprites).
	 */
	static synchronized Texture2D pressureWave() {
		if (pressureWave == null)
			pressureWave = disc(256, (dx, dy, d, n) -> {
				float front = 0.89f + 0.025f * (n - 0.5f);
				if (d > front + 0.045f || d < 0.58f)
					return new float[] {1f, 1f, 1f, 0f};
				float outer = 1f - smooth((d - front) / 0.04f);
				float inner = FastMath.pow(smooth((d - 0.60f) / Math.max(0.05f, front - 0.60f)), 3.4f);
				float crest = FastMath.exp(-FastMath.sqr((d - front + 0.010f) / 0.016f));
				// Break the condensation wave into delicate partial Mach vapour arcs rather than a solid O-ring
				float arcNoise = fbm((dx + 2.2f) * 3.4f, (dy + 2.2f) * 3.4f, 8, 3);
				float arcMask = smooth((arcNoise - 0.38f) / 0.30f);
				float wisp = (0.18f + 0.82f * arcMask)
						* (0.70f + 0.30f * fbm((dx + 1.5f) * 7f, (dy + 1.5f) * 7f, 16, 3));
				float alpha = FastMath.clamp((0.20f * outer * inner + 0.80f * crest * outer) * wisp, 0f, 1f);
				return new float[] {0.88f, 0.96f, 1f, alpha};
			});
		return pressureWave;
	}

	/**
	 * Submerged 3D Mach condensation crescent: catches downwelling sunlight brightly across its
	 * upper hemisphere and fractures into delicate partial vapour arcs on the flanks so it reads as
	 * a 3D acoustic pressure dome in water rather than a 360-degree HUD circle.
	 */
	static synchronized Texture2D machCrescent() {
		if (machCrescent == null)
			machCrescent = disc(256, (dx, dy, d, n) -> {
				float front = 0.90f + 0.022f * (n - 0.5f);
				if (d > front + 0.035f || d < 0.64f)
					return new float[] {1f, 1f, 1f, 0f};
				float outer = 1f - smooth((d - front) / 0.030f);
				float inner = FastMath.pow(smooth((d - 0.66f) / Math.max(0.05f, front - 0.66f)), 4.2f);
				float crest = FastMath.exp(-FastMath.sqr((d - front + 0.008f) / 0.011f));
				float sunCrescent = FastMath.pow(FastMath.clamp(0.42f + 0.65f * (dy / Math.max(d, 0.1f)), 0.03f, 1f),
						1.9f);
				float arcNoise = fbm((dx + 2.5f) * 3.8f, (dy + 1.9f) * 3.8f, 8, 3);
				float arcMask = smooth((arcNoise - 0.42f) / 0.26f);
				float alpha = FastMath.clamp(
						(0.14f * outer * inner + 0.86f * crest * outer) * sunCrescent * (0.14f + 0.86f * arcMask), 0f,
						1f);
				return new float[] {0.84f, 0.95f, 1f, alpha};
			});
		return machCrescent;
	}

	/**
	 * Ballistic white-water geyser spikes and droplet plumes, four in a row: dense frothy water jet
	 * spines shattering into fine spray droplets for velocity-aligned surface blast eruptions.
	 */
	static synchronized Texture2D spraySpike() {
		if (spraySpike == null)
			spraySpike = atlas(128, 4, (cell, dx, dy) -> {
				// +dy is forward along velocity in jME FacingVelocity quads: dense frothy head/spine tapering aft
				float u = 0.5f * (dy + 1f); // 0 at tail, 1 at jet tip
				float taper = 0.16f + 0.52f * FastMath.pow(1f - u, 0.65f);
				float n1 = fbm((dx + 2f + cell * 3f) * 5.5f, (dy + 2f) * 3.2f, 16, 3);
				float n2 = fbm((dx + 4f + cell * 5f) * 13f, (dy + 3f) * 8f, 32, 3);
				float across = Math.abs(dx) / Math.max(0.08f, taper * (0.75f + 0.45f * n1));
				if (across >= 1.15f)
					return new float[] {1f, 1f, 1f, 0f};
				float tipFade = smooth((1f - dy) / 0.24f) * smooth((dy + 1f) / 0.42f);
				float coreSpine = FastMath.exp(-across * across * 3.6f);
				float droplets = smooth((n2 - 0.42f) / 0.32f) * (1f - smooth((across - 0.55f) / 0.55f));
				float alpha = FastMath.clamp((0.78f * coreSpine + 0.55f * droplets) * tipFade, 0f, 1f);
				float shade = 0.86f + 0.14f * coreSpine;
				return new float[] {shade * 0.97f, shade * 0.99f, Math.min(1f, shade * 1.02f), alpha};
			});
		return spraySpike;
	}

	static synchronized Texture2D foamRing() {
		if (foamRing == null)
			foamRing = disc(256, (dx, dy, d, n) -> {
				float detail = fbm((dx + 2f) * 7f, (dy + 2f) * 7f, 16, 4);
				float fine = fbm((dx + 3.5f) * 14f, (dy + 3.5f) * 14f, 32, 3);
				float outer = 1f - smooth((d - 0.70f - 0.18f * (n - 0.5f)) / 0.22f);
				float cauldronCore = (1f - smooth(d / 0.48f)) * (0.65f + 0.35f * detail);
				float surfRing = smooth((d - 0.24f) / 0.22f) * smooth((0.48f * n + 0.52f * fine - 0.26f) / 0.42f);
				float alpha = FastMath.clamp(outer * Math.max(cauldronCore, surfRing), 0f, 1f);
				return new float[] {0.95f, 0.99f, 1f, alpha};
			});
		return foamRing;
	}

	/**
	 * Torn submarine hull plating, anechoic tiles, and jagged steel shards, two by two: dark coated
	 * steel plates and angular fragments with bright sheared metallic edges.
	 */
	static synchronized Texture2D debris() {
		if (debris == null) {
			int cell = 128, size = cell * 2, corners = 6;
			ByteBuffer buf = BufferUtils.createByteBuffer(size * size * 4);
			float[][] radii = new float[4][corners];
			for (int c = 0; c < 4; c++)
				for (int k = 0; k < corners; k++)
					radii[c][k] = 0.24f + 0.72f * lattice(c * 31 + k, 7, 1 << 16);
			for (int y = 0; y < size; y++) {
				for (int x = 0; x < size; x++) {
					int c = (x / cell) + 2 * (y / cell);
					float dx = ((x % cell) + 0.5f - cell / 2f) / (cell / 2f),
							dy = ((y % cell) + 0.5f - cell / 2f) / (cell / 2f);
					boolean plateCell = (c == 0 || c == 3);
					float alpha;
					float edgeDist;
					if (plateCell) {
						// Bent rectangular hull / anechoic-tile plate with torn ends
						float bend = 0.14f * (c == 0 ? 1f : -1f) * (dx * dx - 0.35f);
						float hw = 0.78f + 0.08f * (fbm(x / 10f, y / 10f, 64, 2) - 0.5f);
						float hh = 0.33f + 0.07f * (fbm(x / 8f + 5f, y / 8f, 64, 2) - 0.5f);
						float qx = Math.abs(dx) - hw;
						float qy = Math.abs(dy - bend) - hh;
						float sdf = Math.max(qx, qy);
						edgeDist = -sdf;
						alpha = FastMath.clamp(edgeDist * 26f, 0f, 1f);
					} else {
						float d = FastMath.sqrt(dx * dx + dy * dy);
						float a = (FastMath.atan2(dy, dx) + FastMath.PI) / FastMath.TWO_PI * corners;
						int k0 = (int) a % corners;
						float r = FastMath.interpolateLinear(a - (int) a, radii[c][k0], radii[c][(k0 + 1) % corners])
								+ 0.08f * (fbm(x / 8f, y / 8f, 64, 2) - 0.5f);
						edgeDist = r - d;
						alpha = FastMath.clamp(edgeDist * 22f, 0f, 1f);
					}
					float n = fbm(x / 14f, y / 14f, 32, 3);
					// Subtle anechoic tile seam grid + bright sheared metal rim
					float tileGrid = plateCell && (Math.abs(((dx + 1f) * 3.5f) % 1f - 0.5f) > 0.44f
							|| Math.abs(((dy + 1f) * 2.0f) % 1f - 0.5f) > 0.44f) ? -0.04f : 0f;
					float shearedRim = 0.34f * FastMath.clamp(1f - edgeDist * 11f, 0f, 1f);
					float baseSteel = FastMath.clamp(0.11f + 0.16f * n + tileGrid + shearedRim, 0.05f, 0.85f);
					put(buf, baseSteel * 0.96f, baseSteel * 0.99f, Math.min(1f, baseSteel * 1.04f), alpha);
				}
			}
			buf.flip();
			debris = texture(size, size, buf, Texture.WrapMode.EdgeClamp);
		}
		return debris;
	}

	private interface CellPixel {
		/** RGBA in image {@code cell} at offset ({@code dx}, {@code dy}) from its centre, -1..1. */
		float[] at(int cell, float dx, float dy);
	}

	/** {@code cells} square images of {@code size} pixels in a row. */
	private static Texture2D atlas(int size, int cells, CellPixel pixel) {
		ByteBuffer buf = BufferUtils.createByteBuffer(size * cells * size * 4);
		float c = size / 2f;
		for (int y = 0; y < size; y++) {
			for (int x = 0; x < size * cells; x++) {
				float[] p = pixel.at(x / size, ((x % size) + 0.5f - c) / c, (y + 0.5f - c) / c);
				put(buf, p[0], p[1], p[2], p[3]);
			}
		}
		buf.flip();
		return texture(size * cells, size, buf, Texture.WrapMode.EdgeClamp);
	}

	private interface Pixel {
		/**
		 * RGBA at offset ({@code dx}, {@code dy}) from the centre, {@code d} from it, with noise
		 * {@code n}.
		 */
		float[] at(float dx, float dy, float d, float n);
	}

	/** A round texture, transparent outside the unit circle. */
	private static Texture2D disc(int size, Pixel pixel) {
		ByteBuffer buf = BufferUtils.createByteBuffer(size * size * 4);
		float c = size / 2f;
		for (int y = 0; y < size; y++) {
			for (int x = 0; x < size; x++) {
				float dx = (x + 0.5f - c) / c, dy = (y + 0.5f - c) / c;
				float d = FastMath.sqrt(dx * dx + dy * dy);
				if (d > 1f) {
					put(buf, 1f, 1f, 1f, 0f);
					continue;
				}
				float n = fbm((dx + 1f) * 3f, (dy + 1f) * 3f, 6, 4);
				float[] p = pixel.at(dx, dy, d, n);
				put(buf, p[0], p[1], p[2], p[3]);
			}
		}
		buf.flip();
		return texture(size, size, buf, Texture.WrapMode.EdgeClamp);
	}

	private static void put(ByteBuffer buf, float r, float g, float b, float a) {
		buf.put(toByte(r)).put(toByte(g)).put(toByte(b)).put(toByte(a));
	}

	private static byte toByte(float v) {
		return (byte) Math.round(255 * FastMath.clamp(v, 0f, 1f));
	}

	private static Texture2D texture(int w, int h, ByteBuffer buf, Texture.WrapMode wrap) {
		var t = new Texture2D(new Image(Image.Format.RGBA8, w, h, buf, ColorSpace.sRGB));
		t.setWrap(wrap);
		return t;
	}

	static float smooth(float x) {
		x = FastMath.clamp(x, 0f, 1f);
		return x * x * (3f - 2f * x);
	}

	/** Fractal value noise in 0..1, repeating every {@code period} units, over {@code octaves}. */
	private static float fbm(float x, float y, int period, int octaves) {
		float sum = 0, amp = 0.5f, total = 0;
		for (int o = 0; o < octaves; o++) {
			sum += amp * valueNoise(x, y, period);
			total += amp;
			x *= 2;
			y *= 2;
			period *= 2;
			amp *= 0.5f;
		}
		return sum / total;
	}

	private static float valueNoise(float x, float y, int period) {
		int x0 = (int) Math.floor(x), y0 = (int) Math.floor(y);
		float fx = smooth(x - x0), fy = smooth(y - y0);
		float a = lattice(x0, y0, period), b = lattice(x0 + 1, y0, period);
		float c = lattice(x0, y0 + 1, period), d = lattice(x0 + 1, y0 + 1, period);
		return FastMath.interpolateLinear(fy, FastMath.interpolateLinear(fx, a, b),
				FastMath.interpolateLinear(fx, c, d));
	}

	private static float lattice(int x, int y, int period) {
		x = Math.floorMod(x, period);
		y = Math.floorMod(y, period);
		int h = x * 374761393 + y * 668265263;
		h = (h ^ (h >>> 13)) * 1274126177;
		return ((h ^ (h >>> 16)) & 0xFFFF) / 65535f;
	}
}
