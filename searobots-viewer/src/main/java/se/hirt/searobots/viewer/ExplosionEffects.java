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

import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;
import java.util.Random;

import com.jme3.asset.AssetManager;
import com.jme3.effect.ParticleEmitter;
import com.jme3.effect.ParticleMesh;
import com.jme3.effect.shapes.EmitterBoxShape;
import com.jme3.effect.shapes.EmitterSphereShape;
import com.jme3.light.PointLight;
import com.jme3.material.Material;
import com.jme3.material.RenderState;
import com.jme3.math.ColorRGBA;
import com.jme3.math.FastMath;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector2f;
import com.jme3.math.Vector3f;
import com.jme3.math.Vector4f;
import com.jme3.renderer.Camera;
import com.jme3.renderer.RenderManager;
import com.jme3.renderer.queue.RenderQueue;
import com.jme3.scene.Geometry;
import com.jme3.scene.Node;
import com.jme3.scene.Spatial;
import com.jme3.scene.control.BillboardControl;
import com.jme3.scene.shape.Dome;
import com.jme3.scene.shape.Quad;
import com.jme3.scene.shape.Sphere;
import com.jme3.shader.VarType;
import com.jme3.texture.Texture;

/**
 * Torpedo detonations in the 3D view, staged as an underwater blast: a white-hot flash with glare
 * and a point light that lights up the hulls and the sea floor nearby, a shockwave ring, a cluster
 * of smoky gas bubbles that swell, collapse with a second flash and rebound before breaking up into
 * a column of rising bubbles, clean and smoky, plus sparks, fire, murk and sinking debris. Shallow
 * blasts also break the surface: the shock flashes across it in a white ring and heaves it up in a
 * dome of spray, then the gas bursts through in a column of spray and jets, which falls back and
 * rolls out as a ring of mist, leaving a ring of foam. Nearby blasts shake the camera and flash the
 * screen.
 * <p>
 * The effects draw in the translucent bucket, which needs a TranslucentBucketFilter after the water
 * and fog filters to come out on top of them (see {@link #EFFECTS}).
 * <p>
 * Time is in seconds from the detonation; sizes are in metres and scale with a blast's strength (1
 * for a torpedo hitting the bottom or running out, more when it hits a submarine). Coordinates are
 * jME's (Y up, water surface at Y = 0).
 */
public final class ExplosionEffects {
	private static final String PARTICLE = "Common/MatDefs/Misc/Particle.j3md";
	private static final String UNSHADED = "Common/MatDefs/Misc/Unshaded.j3md";
	private static final String EXPLOSION_VOLUME = "Shaders/Effects/ExplosionVolume.j3md";
	// The effects draw in the translucent bucket, which a TranslucentBucketFilter puts after the water and fog filters.
	// Underwater, they are lights and murk in the water, not things for the haze to bleach. Above it, they are see-through
	// and write no depth, so the water filter would take them for the sea floor behind them and paint the surface over
	// them. Their own fading (see visibility) stands in for the fog and the surface. Only the glare stays in the
	// transparent bucket, for the bloom filter's glow pass, which skips the translucent one.
	static final RenderQueue.Bucket EFFECTS = RenderQueue.Bucket.Translucent;
	// Visibility: effects fade by e every VISIBLE_RANGE metres beyond the first VISIBLE_NEAR, and, seen through the
	// surface (from above it, or from below), by e every SURFACE_FADE metres of the water between
	private static final float VISIBLE_NEAR = 150f, VISIBLE_RANGE = 700f, SURFACE_FADE = 60f;
	// The longest step (seconds) the effects take in one frame, however long the frame took
	static final float MAX_STEP = 0.05f;
	// How long a blast's effects live in all, enough for the last rising bubbles to fade
	private static final float LIFETIME = 12f;
	// Gas cavity & Cole bubble-pulse lifecycle (sim seconds from detonation, fraction of BUBBLE_RADIUS):
	// 1. Initial flash (0..0.08s) -> 2. Turbulent gas-cavity expansion (peaks at PEAK_TIME) ->
	// 3. Asymmetric inward contraction & re-entrant jet pinch (COLLAPSE_TIME) ->
	// 4. Quenched irregular rebound wrapped in white cavitation turbulence (REBOUND_TIME) ->
	// 5. Dissipation into countless rising micro-bubbles, suspended hull debris, and murky water (BREAKUP_TIME..).
	private static final float BUBBLE_RADIUS = 26f;
	private static final float PEAK_TIME = 0.38f, COLLAPSE_TIME = 0.78f, REBOUND_TIME = 1.12f, BREAKUP_TIME = 1.26f,
			FADE_TIME = 1.88f;
	private static final float[] BUBBLE_T = {0f, 0.04f, 0.12f, PEAK_TIME, COLLAPSE_TIME, REBOUND_TIME, 1.52f,
			FADE_TIME};
	private static final float[] BUBBLE_R = {0.32f, 0.58f, 0.80f, 1.00f, 0.25f, 0.56f, 0.44f, 0.34f};
	private static final int MULTI_FRONTS = 8;
	private static final int SUB_PULSES = 8;
	// Shockwave ring: delicate supersonic condensation front at detonation and tight implosion pulse at collapse
	private static final float SHOCK_SIZE = 210f, SHOCK_TIME = 0.18f, COLLAPSE_SHOCK_TIME = 0.14f;
	// Blasts this shallow (per unit strength) break the surface
	private static final float SURFACE_DEPTH = 90f;
	// Speed of sound in sea water (m/s): when the shock reaches the surface
	private static final float SOUND_SPEED = 1500f;
	// Where the shock reaches the surface, it flashes white in a ring (final diameter per unit strength, and how long it
	// takes to get there) and heaves the water up in a dome of spray (how long it takes to rise). Seconds after the gas
	// breaks through in a column, the column falls back and rolls out as a ring of mist across the water.
	private static final float SPALL_SIZE = 300f, SPALL_TIME = 0.45f, DOME_TIME = 0.6f, SURGE_DELAY = 1.6f;
	// The flash ring fades by e every SPALL_FADE metres of depth (per unit strength). Blasts too deep to break the
	// surface send their gas up to boil at it: after BOIL_DELAY seconds plus a second per BOIL_RISE metres of depth
	// (quicker than real bubbles, so it comes while the shot still lasts), unless that is later than BOIL_LATEST.
	private static final float SPALL_FADE = 400f, BOIL_DELAY = 2f, BOIL_RISE = 40f, BOIL_LATEST = 14f;
	// Camera shake in metres at point-blank range, and the range at which it is halved
	private static final float SHAKE = 2.5f, SHAKE_RANGE = 250f;
	// Shake frequencies (radians per second): two incommensurate sines per axis keep it from looking periodic
	private static final float[] SHAKE_F1 = {47f, 53f, 41f, 37f, 43f, 59f};
	private static final float[] SHAKE_F2 = {83f, 71f, 97f, 89f, 67f, 79f};

	// Colours above 1 saturate to white in the middle of additive blends
	private static final ColorRGBA HOT = new ColorRGBA(2.4f, 2.1f, 1.65f, 1f);
	private static final ColorRGBA FIRE = new ColorRGBA(1.95f, 0.68f, 0.14f, 1f);
	private static final ColorRGBA GAS_BASE = new ColorRGBA(0.38f, 0.54f, 0.66f, 1f); // cool aerated cavitation & steam
	private static final ColorRGBA GAS_CORE = new ColorRGBA(2.4f, 1.15f, 0.28f, 1f); // incandescent amber fissures
	private static final ColorRGBA LIGHT = new ColorRGBA(1f, 0.62f, 0.24f, 1f);

	private final AssetManager assets;
	private final Node root;
	private final Camera cam;
	private final Random random = new Random();
	private final List<Blast> blasts = new ArrayList<>();
	private final Geometry screenFlash;
	private final float[] shakePhase = new float[SHAKE_F1.length * 2];
	private float clock;

	public ExplosionEffects(AssetManager assets, Node root, Node gui, Camera cam) {
		this.assets = assets;
		this.root = root;
		this.cam = cam;
		for (int i = 0; i < shakePhase.length; i++)
			shakePhase[i] = random.nextFloat() * FastMath.TWO_PI;

		screenFlash = new Geometry("explosionScreenFlash", new Quad(1, 1));
		Material m = new Material(assets, UNSHADED);
		m.getAdditionalRenderState().setBlendMode(RenderState.BlendMode.AlphaAdditive);
		m.getAdditionalRenderState().setDepthTest(false);
		m.getAdditionalRenderState().setDepthWrite(false);
		screenFlash.setMaterial(m);
		screenFlash.setCullHint(Spatial.CullHint.Always);
		gui.attachChild(screenFlash);
	}

	/**
	 * Starts a blast at {@code position} in the colour of the submarine whose torpedo it was. A
	 * torpedo that hits a submarine makes a bigger blast, followed by secondary explosions about
	 * the hull. Returns the main blast, to follow it.
	 */
	public Handle spawn(Vector3f position, ColorRGBA teamColor, boolean submarineHit) {
		return spawn(position, null, teamColor, submarineHit);
	}

	/**
	 * Starts a blast at {@code position}, throwing directional casing shrapnel along
	 * {@code weaponForward} (if non-null) where the torpedo shattered on detonation. Submarine hits
	 * drive staggered asymmetric internal sub-explosions directly from inside the connected
	 * volumetric fireball rather than spawning detached standalone mini-blasts in open water.
	 */
	public Handle spawn(Vector3f position, Vector3f weaponForward, ColorRGBA teamColor, boolean submarineHit) {
		return spawn(position, weaponForward, teamColor, submarineHit, 1f);
	}

	/**
	 * Starts a blast at {@code position} scaled by fractional explosive {@code yieldFraction}
	 * ({@code 1.0} for full-order warhead detonation, {@code < 1.0} for low-order sympathetic
	 * detonation using Hopkinson-Cranz cube-root radius scaling).
	 */
	public Handle spawn(
		Vector3f position, Vector3f weaponForward, ColorRGBA teamColor, boolean submarineHit, float yieldFraction) {
		Vector3f fwd = weaponForward != null && weaponForward.lengthSquared() > 1e-4f ? weaponForward.normalize()
				: null;
		float yieldScale = (float) Math.cbrt(Math.clamp(yieldFraction, 0.05f, 1f));
		var main = new Blast(position.clone(), fwd, teamColor.clone(), (submarineHit ? 1.5f : 1f) * yieldScale, true,
				submarineHit);
		blasts.add(main);
		return main;
	}

	/**
	 * Builds a blast and its surface effects out of sight and has {@code renderManager} prepare
	 * them (generate the textures, compile the shaders, upload the meshes), so the first real
	 * explosion does not stall the frame it goes off in.
	 */
	public void preload(RenderManager renderManager) {
		// Far off to the side, but shallow, so that it has every surface effect, too
		var b = new Blast(new Vector3f(1e5f, -1f, 1e5f), Vector3f.UNIT_Z, ColorRGBA.White.clone(), 1f, true, true);
		b.start();
		b.startSurface();
		b.startPlume();
		for (var p : b.parts)
			renderManager.preloadScene(p);
		b.dispose();
	}

	/** Disposes all active blasts and hides any active screen flash. */
	public void clear() {
		for (var b : blasts)
			b.dispose();
		blasts.clear();
		updateScreenFlash(0f);
	}

	/** Reseeds the internal RNG for deterministic visual tuning and benchmark captures. */
	public void reseed(long seed) {
		random.setSeed(seed);
		for (int i = 0; i < shakePhase.length; i++)
			shakePhase[i] = random.nextFloat() * FastMath.TWO_PI;
	}

	/** Number of currently active blasts. */
	public int activeBlastCount() {
		return blasts.size();
	}

	/**
	 * Advances all blasts by {@code tpf}; while {@code paused} they hold still. A step is at most
	 * {@link #MAX_STEP}, so a hitch in the frame rate slows a blast down rather than skipping part
	 * of it.
	 */
	public void update(float tpf, boolean paused) {
		for (var b : blasts)
			b.setFrozen(paused);
		if (paused) {
			// Time stands still (the screen flash, too, holds as it is), but the camera may move: keep the fading
			// with distance and the like up to date
			for (var b : blasts)
				if (b.started) {
					b.animate();
					for (var f : b.faded)
						refreshFrozen(f.emitter());
					for (var f : b.surfaceFaded)
						refreshFrozen(f.emitter());
				}
			return;
		}
		tpf = Math.min(tpf, MAX_STEP);
		clock += tpf;
		float flash = 0;
		for (Iterator<Blast> it = blasts.iterator(); it.hasNext();) {
			var b = it.next();
			float step = 0f;
			if (!b.started)
				b.start();
			else {
				b.age += tpf;
				step = tpf;
			}
			if (b.age > b.lifetime()) {
				b.dispose();
				it.remove();
				continue;
			}
			if (step > 0f)
				b.applyWaterDrag(step);
			b.animate();
			flash += b.screenFlash();
		}
		updateScreenFlash(Math.min(0.08f, flash));
	}

	/**
	 * Recolours the particles of a frozen (disabled) emitter after its colours changed, without
	 * moving or ageing them: a frozen emitter does not update its particles at all otherwise.
	 */
	static void refreshFrozen(ParticleEmitter e) {
		if (e.isEnabled())
			return;
		e.setEnabled(true);
		e.updateFromControl(0f);
		e.setEnabled(false);
	}

	/**
	 * Shakes the camera: moves {@code camPos} and, by a different amount, {@code lookAt}, so the
	 * view both jolts and twists, scaled by how strong and how close the blasts are.
	 */
	public void applyShake(Vector3f camPos, Vector3f lookAt) {
		float amp = 0;
		for (var b : blasts) {
			float d = camPos.distance(b.pos) / SHAKE_RANGE;
			float decay = FastMath.exp(-3.2f * b.age) + 0.35f * pulse(b.age) + 0.28f * b.subPulseIntensity();
			amp += SHAKE * b.strength * decay / (1f + d * d);
		}
		if (amp < 0.005f)
			return;
		camPos.addLocal(amp * wobble(0), amp * wobble(1), amp * wobble(2));
		lookAt.addLocal(amp * 0.7f * wobble(3), amp * 0.7f * wobble(4), amp * 0.7f * wobble(5));
	}

	/**
	 * How much of an underwater effect at {@code pos} the camera sees, 0..1: it fades with distance
	 * through the water, and quickly with depth when the camera is above the surface.
	 */
	static float visibility(Camera cam, Vector3f pos) {
		Vector3f camLoc = cam.getLocation();
		float dist = camLoc.distance(pos);
		float d = Math.max(0f, dist - VISIBLE_NEAR);
		float v = FastMath.exp(-d / VISIBLE_RANGE);
		float camY = camLoc.y;
		if (camY > 0f && pos.y < 0f) {
			// Looking down through the reflective ocean surface: attenuate by dielectric Fresnel
			// transmission and slant-path seawater depth so submerged particles never paint X-ray over waves.
			float incidence = FastMath.clamp(Math.abs(camY - pos.y) / Math.max(dist, 0.1f), 0.05f, 1f);
			float fresnel = 0.02f + 0.98f * FastMath.pow(1f - incidence, 5f);
			float slantDepth = (-pos.y) / incidence;
			v *= (1f - fresnel) * FastMath.exp(-slantDepth / 14f);
		} else if (camY < 0f && pos.y > 0f) {
			v *= FastMath.exp(camY / SURFACE_FADE);
		}
		return v;
	}

	private float wobble(int axis) {
		return 0.6f * FastMath.sin(clock * SHAKE_F1[axis] + shakePhase[axis])
				+ 0.4f * FastMath.sin(clock * SHAKE_F2[axis] + shakePhase[axis + SHAKE_F1.length]);
	}

	private void updateScreenFlash(float alpha) {
		if (alpha < 0.005f) {
			screenFlash.setCullHint(Spatial.CullHint.Always);
			return;
		}
		screenFlash.setCullHint(Spatial.CullHint.Never);
		screenFlash.setLocalScale(cam.getWidth(), cam.getHeight(), 1f);
		// Underwater the flash comes through blue-green water
		ColorRGBA c = cam.getLocation().y < 0f ? new ColorRGBA(0.85f, 0.95f, 1f, alpha)
				: new ColorRGBA(1f, 0.92f, 0.8f, alpha);
		screenFlash.getMaterial().setColor("Color", c);
	}

	/**
	 * Flash brightness over time: a near-instant rise, a fast decay, and a lesser flash at bubble
	 * collapse.
	 */
	private static float flashCurve(float age) {
		float main = age < 0.02f ? 0.60f + 0.40f * (age / 0.02f) : FastMath.exp(-(age - 0.02f) * 9f);
		return Math.max(main, 0.4f * pulse(age));
	}

	/** A short bell around the moment the gas bubble collapses. */
	private static float pulse(float age) {
		float x = (age - COLLAPSE_TIME) / 0.055f;
		return FastMath.exp(-x * x);
	}

	private static float smooth(float x) {
		return EffectTextures.smooth(x);
	}

	/** 0 at the start, 1 at the end, fast at first and slowing down. */
	private static float easeOut(float u) {
		u = FastMath.clamp(u, 0f, 1f);
		return 1f - (1f - u) * (1f - u);
	}

	/**
	 * Eased interpolation through keyframes {@code values} at {@code times}, held beyond the ends.
	 */
	private static float keyframes(float t, float[] times, float[] values) {
		if (t <= times[0])
			return values[0];
		for (int i = 1; i < times.length; i++) {
			if (t < times[i]) {
				float u = smooth((t - times[i - 1]) / (times[i] - times[i - 1]));
				return values[i - 1] + (values[i] - values[i - 1]) * u;
			}
		}
		return values[values.length - 1];
	}

	private static void show(Spatial s, boolean visible) {
		s.setCullHint(visible ? Spatial.CullHint.Never : Spatial.CullHint.Always);
	}

	private static float smax(float a, float b, float k) {
		float h = Math.max(k - Math.abs(a - b), 0f) / Math.max(k, 1e-4f);
		return Math.max(a, b) + h * h * k * 0.25f;
	}

	/** A blast that has been set off, seen from outside. */
	public interface Handle {
		/** Seconds since the detonation, counting only while not paused. */
		float age();

		/** Where it went off. */
		Vector3f position();
	}

	/** A particle emitter with the colours it was given, so they can be faded with visibility. */
	private record Faded(ParticleEmitter emitter, ColorRGBA start, ColorRGBA end) {
		void apply(float v) {
			emitter.setStartColor(new ColorRGBA(start.r, start.g, start.b, start.a * v));
			emitter.setEndColor(new ColorRGBA(end.r, end.g, end.b, end.a * v));
		}
	}

	/**
	 * One directional front lobe of the unified star-shaped volumetric fireball: surges outward
	 * along {@code dir} at its own speed and brakes against seawater inertia over
	 * {@code arrestTime} while remaining part of one continuous fluid volume.
	 */
	private record FrontSpec(Vector3f dir, float maxBulge, float arrestTime) {
	}

	/**
	 * One compact expanding secondary subfire budding outward from the connected main fireball
	 * along {@code dir}: linked to {@code (0, 0, 0)} by a continuous fiery stem so it sprouts as a
	 * distinct miniature cauliflower sub-fireball around the irregular perimeter without ever
	 * detaching.
	 */
	private static final class SubPulseSpec {
		final Vector3f dir;
		final float triggerTime;
		final float duration;
		final float peakHeat;
		final float peakRadius;
		final float startReachFrac;
		final float endReachFrac;
		boolean burstEmitted;

		SubPulseSpec(Vector3f dir, float triggerTime, float duration, float peakHeat, float peakRadius,
				float startReachFrac, float endReachFrac) {
			this.dir = dir;
			this.triggerTime = triggerTime;
			this.duration = duration;
			this.peakHeat = peakHeat;
			this.peakRadius = peakRadius;
			this.startReachFrac = startReachFrac;
			this.endReachFrac = endReachFrac;
		}
	}

	/** One blast and everything it puts in the scene. */
	private final class Blast implements Handle {
		final Vector3f pos;
		final Vector3f weaponForward; // nullable: direction the shattering torpedo was travelling
		final ColorRGBA team;
		final float strength;
		final boolean primary;
		final boolean submarineHit;
		final List<Spatial> parts = new ArrayList<>();
		final List<Faded> faded = new ArrayList<>();
		final FrontSpec[] frontSpecs = new FrontSpec[MULTI_FRONTS];
		final SubPulseSpec[] subSpecs = new SubPulseSpec[SUB_PULSES];
		final Vector4f[] frontDirsUniform = new Vector4f[MULTI_FRONTS];
		final Vector4f[] subPulsesUniform = new Vector4f[SUB_PULSES];
		final Vector4f[] subParamsUniform = new Vector4f[SUB_PULSES];
		// The surface effects fade by where they are, at the surface, not by where the blast was
		final List<Faded> surfaceFaded = new ArrayList<>();
		final float flickerPhase = random.nextFloat() * FastMath.TWO_PI;
		final Vector3f asymDir = new Vector3f((random.nextFloat() - 0.5f) * 0.46f, 0.92f,
				(random.nextFloat() - 0.5f) * 0.46f).normalizeLocal();
		// How deep it went off; whether it breaks the surface, and how violently (0..1); when the shock reaches the
		// surface, and when the gas does, bursting through or, from deep down, boiling up; and whether anything shows
		// at the surface at all
		final float depth, power, shockAt, heaveAt;
		final boolean breaks, surfaces;
		float age;
		boolean started, frozen, reboundBurst, plumeBurst, surged;

		Geometry core, gas, cavity, dome;
		Node flare, shock, foam, spall, subsurfaceBoil;
		PointLight light;
		ParticleEmitter sparks, fire, cavitation, murk, debris, suspendedDebris, shrapnelStreaks, plume, smoke, spray,
				surfaceFire, jets, surge;

		Blast(Vector3f pos, Vector3f weaponForward, ColorRGBA team, float strength, boolean primary,
				boolean submarineHit) {
			this.pos = pos;
			this.weaponForward = weaponForward;
			this.team = team;
			this.strength = strength;
			this.primary = primary;
			this.submarineHit = submarineHit;
			depth = Math.max(0f, -pos.y);
			breaks = depth < SURFACE_DEPTH * strength;
			power = breaks ? 1f - depth / (SURFACE_DEPTH * strength) : 0f;
			shockAt = depth / SOUND_SPEED;
			heaveAt = breaks ? 0.15f + 0.6f * (1f - power) : BOIL_DELAY + depth / BOIL_RISE;
			surfaces = primary && heaveAt < BOIL_LATEST;
			for (int i = 0; i < MULTI_FRONTS; i++)
				frontDirsUniform[i] = new Vector4f();
			for (int i = 0; i < SUB_PULSES; i++) {
				subPulsesUniform[i] = new Vector4f();
				subParamsUniform[i] = new Vector4f();
			}
		}

		/**
		 * How long its effects live, long enough for the boil of a deep blast to rise and settle.
		 */
		float lifetime() {
			return surfaces ? Math.max(LIFETIME, heaveAt + SURGE_DELAY + 9f) : LIFETIME;
		}

		/**
		 * Strength of a non-breaching deep blast's sea-surface boil, fading smoothly with depth.
		 */
		float deepBoil() {
			return breaks ? 1f : FastMath.exp(-(depth - SURFACE_DEPTH * strength) / (55f * strength));
		}

		@Override
		public float age() {
			return age;
		}

		@Override
		public Vector3f position() {
			return pos.clone();
		}

		Vector3f deflectAroundHull(Vector3f dir) {
			if (weaponForward != null && submarineHit) {
				float intoHull = dir.dot(weaponForward);
				if (intoHull > 0.20f) {
					// Project excess inward component tangentially so billows and subfires wrap fore, aft,
					// up, and down around the breached hull instead of walking away into open water.
					dir.subtractLocal(weaponForward.mult(0.95f * (intoHull - 0.20f))).normalizeLocal();
				}
			}
			return dir;
		}

		float evalMainReach(Vector3f dir, float coreReach) {
			float frontEnv = 0f;
			float sumFront = 0f;
			for (int k = 0; k < MULTI_FRONTS; k++) {
				Vector4f fd = frontDirsUniform[k];
				float a = Math.max(0f, dir.x * fd.x + dir.y * fd.y + dir.z * fd.z);
				float a2 = a * a;
				float a4 = a2 * a2;
				float lobe;
				if (k == 0) {
					lobe = a2 * a;
				} else if (k == 1) {
					lobe = a4;
				} else if (k < 4) {
					lobe = a4 * a;
				} else if (k < 6) {
					lobe = a4 * a2 * a;
				} else {
					lobe = a4 * a4;
				}
				float c = fd.w * lobe;
				frontEnv = smax(frontEnv, c, 0.10f);
				sumFront += c;
			}
			return FastMath.clamp(coreReach + frontEnv + 0.04f * sumFront, 0.25f, 1.38f);
		}

		float subPulseIntensity() {
			float total = 0f;
			for (int k = 0; k < SUB_PULSES - 1; k++) {
				SubPulseSpec sp = subSpecs[k];
				if (sp == null || age < sp.triggerTime || sp.peakHeat <= 0f)
					continue;
				float dt = age - sp.triggerTime;
				if (dt < sp.duration) {
					float u = dt / sp.duration;
					total += 0.55f * FastMath.sin(Math.min(1f, u * 3.2f) * FastMath.HALF_PI)
							* (1f - smooth((u - 0.18f) / 0.82f));
				}
			}
			return Math.min(1.2f, total);
		}

		void start() {
			started = true;
			float s = strength;
			Texture noiseVol = EffectTextures.infernoVolume();

			// Configure 8 hierarchical asymmetric fronts on one unified star-shaped manifold so the expanding
			// fireball has distinctly irregular major breach billows, off-axis shoulders, and recessed waists.
			Vector3f outwardAxis = weaponForward != null ? weaponForward.negate().normalizeLocal()
					: new Vector3f(0f, 1f, 0f);
			Vector3f refUp = Math.abs(outwardAxis.y) < 0.88f ? Vector3f.UNIT_Y : Vector3f.UNIT_X;
			Vector3f tangentA = refUp.cross(outwardAxis).normalizeLocal();
			Vector3f tangentB = outwardAxis.cross(tangentA).normalizeLocal();

			float baseAngle = random.nextFloat() * FastMath.TWO_PI;
			for (int i = 0; i < MULTI_FRONTS; i++) {
				float golden = baseAngle + FastMath.TWO_PI * 0.6180339887f * (i + 1);
				float y = FastMath.clamp(1f - 2f * (i + 0.5f) / MULTI_FRONTS + 0.08f, -0.86f, 0.92f);
				float ring = FastMath.sqrt(Math.max(0f, 1f - y * y));
				Vector3f dir = new Vector3f(ring * FastMath.cos(golden), y, ring * FastMath.sin(golden))
						.addLocal(randomDirection().multLocal(0.65f));
				if (i == 0) {
					dir.addLocal(outwardAxis.mult(0.55f));
				} else if (i == 1) {
					dir.addLocal(tangentA.mult(random.nextBoolean() ? 0.50f : -0.50f));
				}
				deflectAroundHull(dir.normalizeLocal());

				float maxBulge, arrestTime;
				if (i == 0) {
					maxBulge = 0.36f + 0.14f * random.nextFloat();
					arrestTime = 0.125f + 0.065f * random.nextFloat();
				} else if (i == 1) {
					maxBulge = 0.28f + 0.13f * random.nextFloat();
					arrestTime = 0.095f + 0.055f * random.nextFloat();
				} else if (i < 4) {
					maxBulge = 0.20f + 0.12f * random.nextFloat();
					arrestTime = 0.065f + 0.045f * random.nextFloat();
				} else if (i < 6) {
					maxBulge = 0.15f + 0.11f * random.nextFloat();
					arrestTime = 0.042f + 0.035f * random.nextFloat();
				} else {
					maxBulge = 0.14f + 0.11f * random.nextFloat();
					arrestTime = 0.024f + 0.024f * random.nextFloat();
				}
				frontSpecs[i] = new FrontSpec(dir, maxBulge, arrestTime);
				frontDirsUniform[i].set(dir.x, dir.y, dir.z, maxBulge * 0.34f);
			}

			// Configure 7 staggered compact irregular expanding subfires (slots 0..6) distributed around
			// the breach perimeter: each has a deep inward root inside the solid core, a broad lateral
			// shoulder, and a compact multi-floret cauliflower crown (zero detachment, zero elongated fingers),
			// plus slot 7 collapse flash.
			int activeSubBoils = submarineHit ? 7 : 4;
			float[] baseTriggers = submarineHit ? new float[] {0.018f, 0.048f, 0.082f, 0.120f, 0.162f, 0.206f, 0.252f}
					: new float[] {0.024f, 0.068f, 0.120f, 0.178f, 99f, 99f, 99f};
			float subPhase0 = random.nextFloat() * FastMath.TWO_PI;
			for (int k = 0; k < SUB_PULSES - 1; k++) {
				if (k >= activeSubBoils) {
					subSpecs[k] = new SubPulseSpec(Vector3f.UNIT_Y.clone(), 99f, 0.18f, 0f, 0.10f, 0.40f, 0.58f);
					continue;
				}
				float az = subPhase0 + FastMath.TWO_PI * 0.6180339887f * k + (random.nextFloat() - 0.5f) * 0.44f;
				float outBias = 0.05f + 0.52f * ((k % 3) / 2f) + (random.nextFloat() - 0.5f) * 0.22f;
				float ringR = FastMath.sqrt(Math.max(0.18f, 1f - outBias * outBias));
				Vector3f sDir = tangentA.mult(ringR * FastMath.cos(az))
						.addLocal(tangentB.mult(ringR * FastMath.sin(az))).addLocal(outwardAxis.mult(outBias))
						.normalizeLocal();
				deflectAroundHull(sDir);

				float trig = Math.max(0.010f, baseTriggers[k] + (random.nextFloat() - 0.4f) * 0.014f);
				float dur = (submarineHit ? 0.19f : 0.18f) + 0.040f * random.nextFloat();
				float lateTaper = 1f - 0.16f * (k / 6f);
				float heat = (submarineHit ? 0.94f : 0.80f) * lateTaper * (0.90f + 0.20f * random.nextFloat());
				float peakRad = (submarineHit ? 0.178f : 0.152f) + 0.055f * random.nextFloat();
				float startFrac = 0.40f + 0.05f * random.nextFloat();
				float endFrac = 0.58f + 0.08f * random.nextFloat();
				subSpecs[k] = new SubPulseSpec(sDir, trig, dur, heat, peakRad, startFrac, endFrac);
			}
			// Slot 7: subtle adiabatic compression flash inside the pinched collapse core
			subSpecs[SUB_PULSES - 1] = new SubPulseSpec(Vector3f.ZERO.clone(), COLLAPSE_TIME - 0.045f, 0.13f, 0.85f,
					0.58f, 0f, 0f);

			// 1. Nested breach plasma heart ("blastCore") inside the epicenter during initial flash, internal
			// sub-explosions, and collapse implosion minimum.
			core = new Geometry("blastCore", new Sphere(36, 48, 1f));
			Material coreMat = new Material(assets, EXPLOSION_VOLUME);
			coreMat.setTexture("NoiseVolume", noiseVol);
			coreMat.setFloat("IsCore", 1f);
			coreMat.setFloat("AboveWater", 0f);
			coreMat.setFloat("WaterHeight", 0f);
			coreMat.setFloat("Phase", flickerPhase);
			coreMat.setFloat("Turbulence", 0.18f);
			coreMat.setColor("BaseColor", HOT);
			coreMat.setColor("CoreColor", FIRE);
			coreMat.getAdditionalRenderState().setBlendMode(RenderState.BlendMode.AlphaAdditive);
			coreMat.getAdditionalRenderState().setDepthWrite(false);
			core.setMaterial(coreMat);
			attach(core, EFFECTS);

			// 2. Unified connected 3D raymarched volumetric fire, rolling soot, and rebound froth ("blastGas"):
			// one continuous star-shaped Perlin-Worley/Voronoi volume from t = 0 through dissipation.
			gas = new Geometry("blastGas", new Sphere(76, 96, 1f));
			Material gasMat = new Material(assets, EXPLOSION_VOLUME);
			gasMat.setTexture("NoiseVolume", noiseVol);
			gasMat.setFloat("IsInferno", 1f);
			gasMat.setFloat("AboveWater", 0f);
			gasMat.setFloat("WaterHeight", 0f);
			gasMat.setFloat("Phase", flickerPhase);
			gasMat.setFloat("Turbulence", 0.22f);
			gasMat.setVector3("LightDir", new Vector3f(-0.45f, -0.78f, -0.42f));
			gasMat.setVector3("AsymDir", asymDir);
			gasMat.setColor("BaseColor", GAS_BASE);
			gasMat.setColor("CoreColor", FIRE);
			gasMat.setParam("FrontDirs", VarType.Vector4Array, frontDirsUniform);
			gasMat.setParam("SubPulses", VarType.Vector4Array, subPulsesUniform);
			gasMat.setParam("SubParams", VarType.Vector4Array, subParamsUniform);
			gasMat.getAdditionalRenderState().setDepthWrite(false);
			gas.setMaterial(gasMat);
			attach(gas, EFFECTS);

			// Glare: tight breach flash + anamorphic horizontal cinema streak; and 3D sunlit Mach shock crescent
			flare = billboard("blastFlare", EffectTextures.softGlare(), 1, true, RenderQueue.Bucket.Transparent);
			shock = billboard("blastShock", EffectTextures.machCrescent(), 1, false, EFFECTS);
			if (surfaces && breaks) {
				subsurfaceBoil = flatRing("blastSubsurfaceBoil", 0.26f, EffectTextures.subsurfaceBoil(), true);
			}

			// 3. Outer glassy pressurized gas-water boundary meniscus ("blastCavity"), sharing the exact same
			// star-shaped multi-front and sub-explosion deformation arrays so it hugs every asymmetric lobe.
			cavity = new Geometry("blastCavity", new Sphere(76, 96, 1f));
			Material cavMat = new Material(assets, EXPLOSION_VOLUME);
			cavMat.setTexture("NoiseVolume", noiseVol);
			cavMat.setFloat("IsCavity", 1f);
			cavMat.setFloat("AboveWater", 0f);
			cavMat.setFloat("WaterHeight", 0f);
			cavMat.setFloat("Phase", flickerPhase);
			cavMat.setVector3("LightDir", new Vector3f(-0.45f, -0.78f, -0.42f));
			cavMat.setVector3("AsymDir", asymDir);
			cavMat.setColor("BaseColor", GAS_BASE);
			cavMat.setColor("CoreColor", GAS_CORE);
			cavMat.setParam("FrontDirs", VarType.Vector4Array, frontDirsUniform);
			cavMat.setParam("SubPulses", VarType.Vector4Array, subPulsesUniform);
			cavMat.setParam("SubParams", VarType.Vector4Array, subParamsUniform);
			cavMat.getAdditionalRenderState().setBlendMode(RenderState.BlendMode.AlphaAdditive);
			cavMat.getAdditionalRenderState().setDepthWrite(false);
			cavity.setMaterial(cavMat);
			attach(cavity, EFFECTS);

			light = new PointLight(pos.clone(), ColorRGBA.Black, 480f * s);
			root.addLight(light);

			// Molten breach sparks: note jME ParticleTriMesh packs vertex colors as 8-bit bytes without clamping,
			// so all emitter StartColor/EndColor channels must stay strictly within [0..1].
			sparks = emitter("blastSparks", "Effects/Explosion/spark.png", (int) (76 * s), 1, 1, true, EFFECTS);
			sparks.setFacingVelocity(true);
			sparks.setShape(new EmitterSphereShape(Vector3f.ZERO, 3.6f * s));
			colours(sparks, new ColorRGBA(1.0f, 0.94f, 0.74f, 1f), new ColorRGBA(1.0f, 0.36f, 0.05f, 0f));
			sparks.setStartSize(1.65f * s);
			sparks.setEndSize(0.42f * s);
			sparks.setLowLife(0.14f);
			sparks.setHighLife(0.36f);
			sparks.setGravity(0, 0, 0);
			sparks.getParticleInfluencer().setVelocityVariation(0f);
			// Reserve ~45% of spark capacity for staggered budding subfire bursts
			int initialSparks = (int) (sparks.getMaxNumParticles() * 0.55f);
			for (int i = 0; i < initialSparks; i++) {
				Vector3f dir = randomDirection();
				if (weaponForward != null && (i & 1) == 0) {
					dir.addLocal(weaponForward.mult(-0.35f)).normalizeLocal();
				}
				float speed = (30f + 34f * random.nextFloat()) * s;
				sparks.getParticleInfluencer().setInitialVelocity(dir.mult(speed));
				sparks.emitParticles(1);
			}

			// Tight initial breach flash core lick (short-lived so no 2D flame sprites ever drift off as detached puffs)
			fire = emitter("blastFire", "Effects/Explosion/flame.png", (int) (14 * s), 2, 2, true, EFFECTS);
			fire.setRandomAngle(true);
			fire.setRotateSpeed(1.2f);
			fire.setShape(new EmitterSphereShape(Vector3f.ZERO, 1.4f * s));
			colours(fire, new ColorRGBA(1f, 0.80f, 0.34f, 0.55f),
					new ColorRGBA(0.75f + 0.25f * team.r, 0.22f + 0.18f * team.g, 0.12f * team.b, 0f));
			fire.setStartSize(2.2f * s);
			fire.setEndSize(4.4f * s);
			fire.setLowLife(0.06f);
			fire.setHighLife(0.12f);
			fire.setGravity(0, 0, 0);
			fire.getParticleInfluencer().setInitialVelocity(new Vector3f(0, 4.5f * s, 0));
			fire.getParticleInfluencer().setVelocityVariation(0.8f);

			// Lacy white cavitation water turbulence: flashes at hull contact, then wraps rebound without whiteout
			cavitation = emitter("blastCavitation", null, (int) ((primary ? 26 : 12) * s), 8, 1, false, EFFECTS);
			cavitation.getMaterial().setTexture("Texture", EffectTextures.puffs());
			cavitation.setSelectRandomImage(true);
			cavitation.setRandomAngle(true);
			cavitation.setRotateSpeed(0.9f);
			cavitation.setShape(new EmitterSphereShape(Vector3f.ZERO, 2.2f * s));
			colours(cavitation, new ColorRGBA(0.90f, 0.96f, 1f, 0.18f), new ColorRGBA(0.74f, 0.88f, 0.96f, 0f));
			cavitation.setStartSize(2.2f * s);
			cavitation.setEndSize(8.5f * s);
			cavitation.setLowLife(0.25f);
			cavitation.setHighLife(0.55f);
			cavitation.setGravity(0, -1.8f, 0);
			cavitation.getParticleInfluencer().setInitialVelocity(new Vector3f(0, 12f * s, 0));
			cavitation.getParticleInfluencer().setVelocityVariation(1f);
			cavitation.emitParticles(Math.max(3, (int) ((primary ? 8 : 5) * s)));

			// Murk: semi-translucent dark soot and churned sediment water so bubbles & suspended debris show through
			murk = emitter("blastMurk", null, (int) ((primary ? 22 : 10) * s), 8, 1, false, EFFECTS);
			murk.getMaterial().setTexture("Texture", EffectTextures.puffs());
			murk.setSelectRandomImage(true);
			murk.setRandomAngle(true);
			murk.setRotateSpeed(0.24f);
			murk.setShape(new EmitterSphereShape(Vector3f.ZERO, 6.5f * s));
			colours(murk, new ColorRGBA(0.06f, 0.11f, 0.16f, 0.13f), new ColorRGBA(0.07f, 0.14f, 0.20f, 0f));
			murk.setStartSize(8f * s);
			murk.setEndSize(26f * s);
			murk.setLowLife(3.2f);
			murk.setHighLife(6.5f);
			murk.setGravity(0, -0.35f, 0);
			murk.getParticleInfluencer().setInitialVelocity(new Vector3f(0, 2.2f * s, 0));
			murk.getParticleInfluencer().setVelocityVariation(1f);
			murk.emitParticles(Math.max(3, murk.getMaxNumParticles() / 2));

			// Fast initial breach hull plates & shattered torpedo fragments: burst violently off the hull, then
			// lose velocity rapidly to quadratic seawater drag within a few metres of the gas cavity
			int shardCount = Math.max(12, (int) ((primary ? 38 : 16) * s));
			debris = emitter("blastDebris", null, shardCount, 2, 2, false, EFFECTS);
			debris.getMaterial().setTexture("Texture", EffectTextures.debris());
			debris.setSelectRandomImage(true);
			debris.setRandomAngle(true);
			debris.setRotateSpeed(9f);
			debris.setShape(new EmitterSphereShape(Vector3f.ZERO, primary ? 1.5f * s : 0.9f * s));
			colours(debris, new ColorRGBA(0.78f, 0.82f, 0.86f, 1f), new ColorRGBA(0.42f, 0.46f, 0.52f, 0f));
			debris.setStartSize(0.60f * s);
			debris.setEndSize(1.02f * s);
			debris.setLowLife(1.6f);
			debris.setHighLife(3.6f);
			debris.setGravity(0, 0, 0); // quadratic water drag + terminal sinking speed applied per step
			debris.getParticleInfluencer().setVelocityVariation(0f);
			for (int i = 0; i < debris.getMaxNumParticles(); i++) {
				Vector3f dir = randomDirection();
				if (weaponForward != null) {
					dir.addLocal(weaponForward.mult(0.45f)).normalizeLocal();
				}
				float speed = (16f + 22f * random.nextFloat()) * s;
				debris.getParticleInfluencer().setInitialVelocity(dir.mult(speed));
				debris.emitParticles(1);
			}

			fire.emitAllParticles();

			if (primary) {
				// High-drag torn hull plates & anechoic tiles that brake near the breach and flutter in suspension
				suspendedDebris = emitter("blastSuspendedDebris", null, Math.max(12, (int) (38 * s)), 2, 2, false,
						EFFECTS);
				suspendedDebris.getMaterial().setTexture("Texture", EffectTextures.debris());
				suspendedDebris.setSelectRandomImage(true);
				suspendedDebris.setRandomAngle(true);
				suspendedDebris.setRotateSpeed(3.2f);
				suspendedDebris.setShape(new EmitterSphereShape(Vector3f.ZERO, 2.8f * s));
				colours(suspendedDebris, new ColorRGBA(0.82f, 0.86f, 0.90f, 0.98f),
						new ColorRGBA(0.42f, 0.48f, 0.54f, 0f));
				suspendedDebris.setStartSize(0.84f * s);
				suspendedDebris.setEndSize(1.14f * s);
				suspendedDebris.setLowLife(4.5f);
				suspendedDebris.setHighLife(8.5f);
				suspendedDebris.setGravity(0, 0, 0);
				suspendedDebris.getParticleInfluencer().setVelocityVariation(0f);
				for (int i = 0; i < suspendedDebris.getMaxNumParticles(); i++) {
					Vector3f dir = randomDirection();
					float speed = (8f + 15f * random.nextFloat()) * s;
					suspendedDebris.getParticleInfluencer().setInitialVelocity(dir.mult(speed));
					suspendedDebris.emitParticles(1);
				}

				// Fast incandescent shrapnel & cavitation vapour needles accenting the surging breach lobes
				shrapnelStreaks = emitter("blastShrapnelStreaks", null, (int) (22 * s), 1, 1, true, EFFECTS);
				shrapnelStreaks.getMaterial().setTexture("Texture", EffectTextures.streak());
				shrapnelStreaks.setFacingVelocity(true);
				shrapnelStreaks.setShape(new EmitterSphereShape(Vector3f.ZERO, 3.4f * s));
				colours(shrapnelStreaks, new ColorRGBA(1.0f, 0.92f, 0.72f, 0.92f),
						new ColorRGBA(0.82f, 0.94f, 1.0f, 0f));
				shrapnelStreaks.setStartSize(0.75f * s);
				shrapnelStreaks.setEndSize(1.55f * s);
				shrapnelStreaks.setLowLife(0.14f);
				shrapnelStreaks.setHighLife(0.32f);
				shrapnelStreaks.setGravity(0, 0, 0);
				shrapnelStreaks.getParticleInfluencer().setVelocityVariation(0f);
				for (int i = 0; i < shrapnelStreaks.getMaxNumParticles(); i++) {
					Vector3f dir = deflectAroundHull(randomDirection());
					float speed = (28f + 32f * random.nextFloat()) * s;
					shrapnelStreaks.getParticleInfluencer().setInitialVelocity(dir.mult(speed));
					shrapnelStreaks.emitParticles(1);
				}
			}

			if (primary) {
				// Countless multi-scale rising bubbles: silvery micro-bubble swarms plus crisp sub-metre glossy
				// spherical-cap bubbles that lift briskly above the hull so sinking submarines stay clearly visible
				plume = emitter("blastPlume", null, (int) (360 * s), 4, 1, false, EFFECTS);
				plume.getMaterial().setTexture("Texture", EffectTextures.bubbleSwarm());
				plume.setSelectRandomImage(true);
				plume.setShape(new EmitterSphereShape(Vector3f.ZERO, BUBBLE_RADIUS * 0.52f * s));
				colours(plume, new ColorRGBA(0.90f, 0.96f, 1.0f, 0.42f), new ColorRGBA(0.82f, 0.93f, 0.99f, 0f));
				plume.setStartSize(1.8f * s);
				plume.setEndSize(4.8f * s);
				plume.setGravity(0, -3.8f, 0); // buoyancy: bubbles lift quickly clear of the stricken hull
				plume.getParticleInfluencer().setInitialVelocity(new Vector3f(0, 8.2f, 0));
				plume.getParticleInfluencer().setVelocityVariation(0.58f);

				smoke = emitter("blastSmokyBubbles", null, (int) (200 * s), 4, 1, false, EFFECTS);
				smoke.getMaterial().setTexture("Texture", EffectTextures.bigBubbles());
				smoke.setSelectRandomImage(true);
				smoke.setShape(new EmitterSphereShape(Vector3f.ZERO, BUBBLE_RADIUS * 0.48f * s));
				colours(smoke, new ColorRGBA(0.88f, 0.95f, 1.0f, 0.68f), new ColorRGBA(0.80f, 0.90f, 0.97f, 0f));
				smoke.setStartSize(0.38f * s);
				smoke.setEndSize(1.02f * s);
				smoke.setGravity(0, -3.2f, 0);
				smoke.getParticleInfluencer().setInitialVelocity(new Vector3f(0, 7.6f, 0));
				smoke.getParticleInfluencer().setVelocityVariation(0.52f);
				bubbleLife(pos);
			}
		}

		/**
		 * Has bubbles from now on live as long as it takes them to reach the surface from the top
		 * of the sphere round {@code centre} that the columns start from: rising d metres at 8 m/s,
		 * accelerating at ~3.5 m/s^2, takes t where d = 8t + 1.75t^2.
		 */
		private void bubbleLife(Vector3f centre) {
			float depth = Math.max(1f, -centre.y - BUBBLE_RADIUS * 0.5f * strength);
			float toSurface = FastMath.clamp((-8f + FastMath.sqrt(64f + 7f * depth)) / 3.5f, 0.3f, 6.2f);
			plume.setHighLife(toSurface);
			plume.setLowLife(toSurface * 0.45f);
			smoke.setHighLife(toSurface);
			smoke.setLowLife(toSurface * 0.55f);
		}

		/**
		 * Applies quadratic and linear seawater drag plus bounded terminal settling speed to solid
		 * fragments and sparks so they burst rapidly off the breach and brake hard in the
		 * surrounding water instead of flying tens of metres as if in air or vacuum.
		 */
		void applyWaterDrag(float step) {
			dampParticles(debris, step, 0.36f, 2.6f, 1.25f, 2.4f, 2.0f);
			dampParticles(suspendedDebris, step, 0.32f, 2.2f, 0.65f, 2.0f, 1.4f);
			dampParticles(shrapnelStreaks, step, 0.24f, 2.6f, 0.8f, 1.5f, 0f);
			dampParticles(sparks, step, 0.22f, 2.4f, 0.5f, 1.5f, 0f);
			dampParticles(fire, step, 0.34f, 2.8f, -1.5f, 1.8f, 1.2f);
		}

		private void dampParticles(
			ParticleEmitter e, float step, float quadDrag, float linDrag, float terminalSink, float sinkRelax,
			float spinDamp) {
			if (e == null)
				return;
			var particles = e.getParticles();
			if (particles == null)
				return;
			float linFactor = 1f / (1f + linDrag * step);
			float sinkBlend = Math.min(1f, sinkRelax * step);
			float spinFactor = spinDamp > 0f ? 1f / (1f + spinDamp * step) : 1f;
			for (var p : particles) {
				if (p.life <= 0f)
					continue;
				float speed = p.velocity.length();
				float drag = linFactor / (1f + quadDrag * speed * step);
				p.velocity.multLocal(drag);
				p.velocity.y += (-terminalSink - p.velocity.y) * sinkBlend;
				if (spinDamp > 0f)
					p.rotateSpeed = Math.signum(p.rotateSpeed) * Math.max(0.45f, Math.abs(p.rotateSpeed) * spinFactor);
			}
		}

		/** Sets everything for the current {@link #age}. */
		void animate() {
			float s = strength, t = age;
			// Gas cavity lifts gently by buoyancy during oscillation, then rises briskly as it breaks up into bubbles
			float earlyLift = 1.6f * smooth(t / BREAKUP_TIME) * Math.min(t, BREAKUP_TIME);
			float dtBreak = Math.max(0f, t - BREAKUP_TIME);
			float breakupRise = t > BREAKUP_TIME ? 4.5f * dtBreak + 5.2f * dtBreak * dtBreak : 0f;
			float rise = earlyLift + breakupRise;
			Vector3f centre = pos.add(0, Math.min(rise, Math.min(pos.y, -BUBBLE_RADIUS * 0.5f * s) - pos.y), 0);
			Vector3f subAnchor = new Vector3f(centre.x, Math.min(pos.y - 3.5f, centre.y * 0.65f), centre.z);
			boolean camSubmerged = cam.getLocation().y < 0f;
			float vis = visibility(cam, subAnchor);
			for (var f : faded)
				f.apply(vis);
			// Cull underwater-only particle sprites when viewing from above the ocean surface
			for (var uw : new ParticleEmitter[] {sparks, fire, cavitation, murk, debris, suspendedDebris,
					shrapnelStreaks, plume, smoke})
				if (uw != null)
					show(uw, camSubmerged);

			float mainR = BUBBLE_RADIUS * s;
			float rFrac = keyframes(t, BUBBLE_T, BUBBLE_R);
			float collapseIn = smooth((t - PEAK_TIME) / (COLLAPSE_TIME - PEAK_TIME));
			float collapseRelax = 0.44f * smooth((t - COLLAPSE_TIME) / (BREAKUP_TIME - COLLAPSE_TIME));
			float collapseDeform = FastMath.clamp(collapseIn - collapseRelax, 0f, 1f);
			float frothPhase = smooth((t - 0.48f) / 0.42f);
			float rollOffset = 1.72f * (1f - FastMath.exp(-t / 0.25f)) + 0.36f * Math.min(t, 1.35f);
			float coreReach = 0.50f + 0.06f * smooth(t / 0.36f);

			// Update 8 irregular multi-speed asymmetric front bulges on the unified volume
			for (int i = 0; i < MULTI_FRONTS; i++) {
				FrontSpec fs = frontSpecs[i];
				float surge = t <= 0f ? 0.28f : 1f - FastMath.exp(-FastMath.pow(t / fs.arrestTime(), 0.62f));
				float hydroRound = 1f - 0.36f * smooth((t - (fs.arrestTime() * 2.1f + 0.16f)) / 0.48f);
				float bulge = fs.maxBulge() * surge * hydroRound;
				frontDirsUniform[i].set(fs.dir().x, fs.dir().y, fs.dir().z, bulge);
			}

			// Update 7 staggered connected little expanding subfires (k = 0..6) + 1 collapse flash (k = 7)
			float subGlowAcc = 0f;
			float globalFireGate = 1f - smooth((t - 0.38f) / 0.15f);
			for (int k = 0; k < SUB_PULSES; k++) {
				SubPulseSpec sp = subSpecs[k];
				boolean collapseSlot = (k == SUB_PULSES - 1);
				if (collapseSlot) {
					if (t < sp.triggerTime) {
						subPulsesUniform[k].set(0f, 0f, 0f, 0.04f);
						subParamsUniform[k].set(0f, 0f, 0f, 0f);
					} else {
						float dtSub = t - sp.triggerTime;
						float uSub = FastMath.clamp(dtSub / sp.duration, 0f, 1.2f);
						float waveR = 0.08f + sp.peakRadius * easeOut(Math.min(1f, uSub));
						float riseEnv = smooth(Math.min(1f, dtSub / 0.020f));
						float heatDecay = 1f - smooth((uSub - 0.15f) / 0.85f);
						float heatAmp = uSub < 1.05f ? sp.peakHeat * riseEnv * heatDecay : 0f;
						subPulsesUniform[k].set(0f, 0f, 0f, waveR);
						subParamsUniform[k].set(heatAmp, 0f, 0f, 0.25f * heatDecay);
					}
					continue;
				}

				float hostReach = evalMainReach(sp.dir, coreReach);
				if (t < sp.triggerTime || sp.peakHeat <= 0f) {
					float d0 = hostReach * sp.startReachFrac;
					subPulsesUniform[k].set(sp.dir.x * d0, sp.dir.y * d0, sp.dir.z * d0, 0.03f);
					subParamsUniform[k].set(0f, 0f, 0f, 0f);
					continue;
				}
				float dtSub = t - sp.triggerTime;
				float uSub = FastMath.clamp(dtSub / sp.duration, 0f, 1.45f);
				float bud = easeOut(Math.min(1f, dtSub / (sp.duration * 0.76f)));
				float headDist = hostReach * FastMath.interpolateLinear(bud, sp.startReachFrac, sp.endReachFrac);
				float subExpand = 0.22f + 0.78f * easeOut(Math.min(1f, dtSub / (sp.duration * 0.68f)));
				float collapseShrink = 1f - 0.55f * smooth((t - 0.58f) / (COLLAPSE_TIME - 0.58f));
				float subR = sp.peakRadius * subExpand * collapseShrink;

				if (!sp.burstEmitted && !frozen) {
					sp.burstEmitted = true;
					if (sparks != null) {
						sparks.setLocalTranslation(centre.add(sp.dir.mult(mainR * rFrac * headDist * 0.75f)));
						int burstCount = Math.max(3, (int) (5 * s));
						for (int n = 0; n < burstCount; n++) {
							Vector3f d = sp.dir.add(randomDirection().multLocal(0.45f)).normalizeLocal();
							float spd = (24f + 26f * random.nextFloat()) * s;
							sparks.getParticleInfluencer().setInitialVelocity(d.mult(spd));
							sparks.emitParticles(1);
						}
					}
				}

				float riseEnv = smooth(Math.min(1f, dtSub / 0.020f));
				float heatDecay = 1f - smooth((uSub - 0.20f) / 0.85f);
				float heatAmp = sp.peakHeat * riseEnv * heatDecay * globalFireGate;
				float subCool = smooth((uSub - 0.18f) / 0.72f);
				float bulgeSwell = smooth(Math.min(1f, dtSub / 0.042f));
				float fadeBulge = 1f - smooth((t - BREAKUP_TIME) / (FADE_TIME - BREAKUP_TIME));
				float bulgeWeight = bulgeSwell * (1f - 0.32f * smooth((uSub - 0.88f) / 0.55f)) * fadeBulge;
				float subRoll = 0.56f * easeOut(Math.min(1f, uSub)) * (1f - 0.45f * smooth((uSub - 0.75f) / 0.6f));

				subPulsesUniform[k].set(sp.dir.x * headDist, sp.dir.y * headDist, sp.dir.z * headDist, subR);
				subParamsUniform[k].set(heatAmp, bulgeWeight, subCool, subRoll);
				subGlowAcc += heatAmp * 0.14f;
			}

			float expansionFire = 1f - 0.30f * smooth(t / (PEAK_TIME + 0.14f));
			float fireQuench = 1f - 0.96f * smooth((t - 0.44f) / 0.24f);
			float cavityGlow = Math.max((expansionFire + subGlowAcc) * fireQuench, 0.52f * pulse(t));
			float quench = smooth((t - 0.11f) / 0.42f);
			float baseHeat = 1.50f - 1.16f * smooth((t - 0.10f) / 0.44f);
			float volumeHeat = Math.max(baseHeat * fireQuench, 0.18f + 0.46f * pulse(t));

			float wob = 0.035f + 0.09f * smooth((t - PEAK_TIME) / 0.48f);
			float w1 = wob * FastMath.sin(8.2f * t + flickerPhase);
			float w2 = wob * FastMath.sin(10.4f * t + 1.7f * flickerPhase);

			// Unified 3D raymarched volumetric fire, rolling soot, and frothy rebound cloud ("blastGas"):
			// zero cross-fade between separate sphere systems, zero mid-flash dissolve erosion.
			if (gas != null) {
				float dissolve = smooth((t - BREAKUP_TIME) / (FADE_TIME - BREAKUP_TIME));
				float visBoost = Math.max(vis, 0.34f * (1f - quench));
				float gasOpacity = (0.97f - 0.13f * frothPhase) * visBoost * (1f - 0.96f * dissolve);
				boolean showGas = gasOpacity > 0.01f && dissolve < 0.99f;
				show(gas, showGas);
				if (showGas) {
					float gasR = mainR * 0.98f * rFrac;
					gas.setLocalTranslation(centre);
					gas.setLocalScale(gasR * (1f + w1), gasR * (1f - 0.5f * (w1 + w2)), gasR * (1f + w2));
					Material gm = gas.getMaterial();
					gm.setFloat("Age", t);
					gm.setFloat("CoreReach", coreReach);
					gm.setFloat("RollOffset", rollOffset);
					gm.setFloat("Quench", quench);
					gm.setFloat("Heat", volumeHeat);
					gm.setFloat("Turbulence", 0.20f + 0.08f * smooth(t / 0.85f));
					gm.setFloat("Collapse", collapseDeform);
					gm.setFloat("Froth", frothPhase);
					gm.setFloat("Glow", cavityGlow);
					gm.setFloat("Opacity", Math.min(1f, gasOpacity));
					gm.setFloat("Dissolve", dissolve);
					gm.setParam("FrontDirs", VarType.Vector4Array, frontDirsUniform);
					gm.setParam("SubPulses", VarType.Vector4Array, subPulsesUniform);
					gm.setParam("SubParams", VarType.Vector4Array, subParamsUniform);
				}
			}

			// Leading 3D hydrodynamic pressure front ("blastCavity"): pushes compressed water 3-5 m ahead
			// of the surging irregular fireball lobes during active expansion (t = 0.02..0.38s), then settles
			// smoothly onto the cloud skin as outward expansion arrests into collapse and frothy rebound.
			if (cavity != null) {
				float cavRise = 0.28f + 0.72f * smooth(t / 0.030f);
				float pushPhase = 1f - smooth((t - 0.27f) / 0.18f);
				float cavDissolve = smooth((t - (REBOUND_TIME + 0.04f)) / (FADE_TIME - (REBOUND_TIME + 0.04f)));
				float cavStrength = 0.10f + 0.40f * pushPhase;
				float cavOpacity = cavStrength * cavRise * Math.max(vis, 0.28f * pushPhase)
						* (1f - 0.96f * cavDissolve);
				boolean showCavity = cavOpacity > 0.006f && cavDissolve < 0.99f;
				show(cavity, showCavity);
				if (showCavity) {
					float cavR = mainR * rFrac * (0.86f + 0.12f * pushPhase);
					float cavCoreReach = (coreReach - 0.06f) + 0.03f * pushPhase;
					cavity.setLocalTranslation(centre);
					cavity.setLocalScale(cavR * (1f + w1), cavR * (1f - 0.5f * (w1 + w2)), cavR * (1f + w2));
					Material cavMat = cavity.getMaterial();
					cavMat.setFloat("Age", t);
					cavMat.setFloat("CoreReach", cavCoreReach);
					cavMat.setFloat("RollOffset", rollOffset);
					cavMat.setFloat("Turbulence", 0.11f + 0.08f * smooth((t - 0.25f) / 0.70f));
					cavMat.setFloat("Collapse", collapseDeform);
					cavMat.setFloat("Froth", frothPhase);
					cavMat.setFloat("Glow", cavityGlow);
					cavMat.setFloat("Opacity", cavOpacity);
					cavMat.setFloat("Dissolve", cavDissolve);
					cavMat.setParam("FrontDirs", VarType.Vector4Array, frontDirsUniform);
					cavMat.setParam("SubPulses", VarType.Vector4Array, subPulsesUniform);
					cavMat.setParam("SubParams", VarType.Vector4Array, subParamsUniform);
				}
			}

			// Nested incandescent breach heart ("blastCore"): blazes inside the center at detonation, surges
			// gently with early subfires, and pulses subtly at the adiabatic collapse implosion pinch.
			if (core != null) {
				float earlyCore = t < 0.015f ? 0.75f + 0.25f * (t / 0.015f) : 1f - smooth((t - 0.06f) / 0.22f);
				float subCore = Math.min(0.45f, subGlowAcc * 0.45f) * fireQuench;
				float collapseFlash = 0.42f * pulse(t);
				float coreOpacity = Math.max(Math.max(earlyCore, subCore), collapseFlash) * Math.max(vis, 0.35f);
				boolean showCore = coreOpacity > 0.01f;
				show(core, showCore);
				if (showCore) {
					float coreR = Math.max(earlyCore, subCore) >= collapseFlash ? mainR * rFrac * 0.34f
							: s * (3.0f + 4.2f * collapseFlash);
					core.setLocalTranslation(centre);
					core.setLocalScale(coreR, coreR * 0.88f, coreR);
					Material cm = core.getMaterial();
					cm.setFloat("Age", t);
					cm.setFloat("RollOffset", rollOffset);
					cm.setFloat("Opacity", Math.min(1f, coreOpacity));
				}
			}

			// Glare: tight breach flash + subtle cinema anamorphic horizontal streak
			float early = t < 0.16f ? FastMath.pow(1f - t / 0.16f, 2.1f) : 0f;
			float flareA = 0.68f * Math.max(early, 0.32f * pulse(t)) * Math.max(vis, 0.35f);
			show(flare, flareA > 0.01f);
			if (flareA > 0.01f) {
				flare.setLocalTranslation(centre);
				float flareSize = s * (t < 0.16f ? 58f - 28f * (t / 0.16f) : 26f);
				flare.setLocalScale(flareSize * 1.65f, flareSize * 0.80f, flareSize);
				setBillboardColor(flare, new ColorRGBA(1.75f, 1.24f, 0.80f, flareA));
			}

			// Acoustic pressure wave: 3D sunlit Mach condensation crescent at detonation, and a pulse at collapse
			boolean subShock = cam.getLocation().y <= 0f;
			float u1 = t / SHOCK_TIME;
			float u2 = (t - COLLAPSE_TIME) / COLLAPSE_SHOCK_TIME;
			boolean primaryWave = subShock && u1 < 1f;
			boolean collapseWave = subShock && u2 >= 0f && u2 < 1f;
			show(shock, primaryWave || collapseWave);
			if (primaryWave) {
				shock.setLocalTranslation(pos);
				shock.setLocalScale(s * SHOCK_SIZE * (0.06f + 0.94f * easeOut(u1)));
				setBillboardColor(shock, new ColorRGBA(0.86f, 0.96f, 1f, 0.18f * vis * (1f - u1) * (1f - u1)));
			} else if (collapseWave) {
				shock.setLocalTranslation(centre);
				shock.setLocalScale(s * SHOCK_SIZE * 0.38f * (0.10f + 0.90f * easeOut(u2)));
				setBillboardColor(shock, new ColorRGBA(0.86f, 0.96f, 1f, 0.09f * vis * (1f - u2) * (1f - u2)));
			}

			// Light: warm amber fireball illumination raking across the submarine hull during inferno + collapse flash
			if (light != null) {
				if (t > FADE_TIME) {
					root.removeLight(light);
					light = null;
				} else {
					float flicker = 1f + 0.28f * FastMath.exp(-t * 1.6f) * FastMath.sin(t * 59f + flickerPhase)
							* FastMath.sin(t * 37f);
					float k = s * (5.6f * flashCurve(t) + 2.4f * cavityGlow * flicker + 2.1f * subPulseIntensity());
					light.setColor(LIGHT.clone().interpolateLocal(team, 0.08f).multLocal(k));
					// Stand the point light slightly off the hull surface so it casts broad raking bronze
					// illumination across the submarine rather than a tight point-blank tile hotspot.
					Vector3f lightPos = weaponForward != null
							? centre.subtract(weaponForward.mult(8.5f)).addLocal(0f, 4.5f, 0f)
							: centre.add(0f, 6.5f, 0f);
					light.setPosition(lightPos);
				}
			}

			// Collapse-to-rebound transition: wrap the rebounding irregular bubble in lacy white turbulence,
			// dense micro-bubble swarms, and semi-translucent murk (never an opaque white or black blot)
			if (!reboundBurst && t >= COLLAPSE_TIME - 0.03f) {
				reboundBurst = true;
				if (cavitation != null) {
					cavitation.setLocalTranslation(centre);
					cavitation.setShape(new EmitterSphereShape(Vector3f.ZERO, BUBBLE_RADIUS * 0.42f * s));
					cavitation.setStartSize(3.0f * s);
					cavitation.setEndSize(11.5f * s);
					cavitation.setLowLife(0.45f);
					cavitation.setHighLife(1.05f);
					cavitation.getParticleInfluencer().setInitialVelocity(new Vector3f(0, 10f * s, 0));
					cavitation.getParticleInfluencer().setVelocityVariation(1f);
					cavitation.emitParticles(Math.max(4, (int) ((primary ? 16 : 6) * s)));
				}
				if (murk != null) {
					murk.setLocalTranslation(centre);
					murk.emitParticles(Math.max(3, murk.getMaxNumParticles() / 2));
				}
				if (plume != null) {
					plume.setLocalTranslation(centre);
					smoke.setLocalTranslation(centre);
					bubbleLife(centre);
					plume.emitParticles((int) (85 * s));
					smoke.emitParticles((int) (55 * s));
				}
			}

			if (plume != null) {
				if (t < COLLAPSE_TIME - 0.03f) {
					// During expansion, shed glossy bubbles off the upper hemisphere of the gas cavity
					Vector3f crown = centre.add(0, 0.36f * mainR * rFrac, 0);
					plume.setLocalTranslation(crown);
					smoke.setLocalTranslation(crown);
					bubbleLife(crown);
					float shed = t < 0.08f ? 0f : smooth((t - 0.08f) / 0.16f);
					plume.setParticlesPerSec(32f * s * shed);
					smoke.setParticlesPerSec(28f * s * shed);
				} else {
					plume.setLocalTranslation(centre);
					smoke.setLocalTranslation(centre);
					bubbleLife(centre);
					if (t >= BREAKUP_TIME && !plumeBurst) {
						plumeBurst = true;
						plume.emitParticles((int) (75 * s));
						smoke.emitParticles((int) (45 * s));
					}
					// Taper emission over ~1.45s so the rising bubble cloud lifts clear above the sinking hull
					float k = 1f - smooth((t - COLLAPSE_TIME) / 1.45f);
					plume.setParticlesPerSec(115f * s * k);
					smoke.setParticlesPerSec(54f * s * k);
				}
			}

			if (surfaces) {
				// The shock reaches the surface first: it flashes white in a ring racing outwards and, unless the blast
				// is deep, heaves up in a dome of spray. A moment later, the shallower the sooner and the higher, the gas
				// breaks through in a column of spray and jets (or, from deep down, boils up seconds later), and as that
				// falls back, a ring of mist rolls out across the water.
				if (spall == null && t >= shockAt)
					startSurface();
				if (spray == null && t >= heaveAt)
					startPlume();
				if (surge != null && !surged && t >= heaveAt + SURGE_DELAY) {
					surged = true;
					emitSurge();
				}
				// Above-water plumes/domes draw in TranslucentBucketFilter after WaterFilter, so they must
				// be culled whenever the camera is submerged (otherwise they paint X-ray over the wave ceiling).
				Vector3f surfaceAnchor = new Vector3f(pos.x, 0f, pos.z);
				boolean camAbove = cam.getLocation().y >= 0f;
				float baseSurfaceVis = visibility(cam, surfaceAnchor);
				float airPlumeVis = camAbove ? baseSurfaceVis : 0f;
				// Flat rings on y = 0 are only dimly visible from below when looking steeply up inside Snell's window
				float snellRingVis = 0f;
				if (!camAbove) {
					float camDepth = -cam.getLocation().y;
					float horizDist = FastMath.sqrt(
							FastMath.sqr(cam.getLocation().x - pos.x) + FastMath.sqr(cam.getLocation().z - pos.z));
					snellRingVis = baseSurfaceVis * 0.08f
							* (1f - smooth((horizDist - camDepth * 0.75f) / Math.max(8f, camDepth * 0.45f)));
				}
				float ringVis = camAbove ? baseSurfaceVis : snellRingVis;
				for (var f : surfaceFaded)
					f.apply(airPlumeVis);
				if (spray != null) {
					show(spray, camAbove);
					// Sustained base water curtain over 1.2s so the rising geyser stays rooted in the sea cauldron
					float sustain = breaks ? (1f - smooth((t - heaveAt) / 1.20f)) : 0f;
					spray.setParticlesPerSec(115f * s * sustain);
				}
				if (surfaceFire != null)
					show(surfaceFire, camAbove);
				if (jets != null)
					show(jets, camAbove);
				if (surge != null)
					show(surge, camAbove);
				if (dome != null) {
					// Swells up and out in frothy ribs, then opens at the crown as the spray column erupts
					float domeAge = Math.max(0f, t - shockAt);
					float swell = easeOut(domeAge / DOME_TIME);
					float dissolveDome = smooth((t - heaveAt) / 1.35f);
					float left = 1f - dissolveDome;
					boolean showDome = camAbove && left > 0.01f && airPlumeVis > 0.005f;
					show(dome, showDome);
					if (showDome) {
						float r = s * (9f + 30f * power) * (0.3f + 0.7f * swell) * (1.15f - 0.15f * left);
						dome.setLocalScale(r, r * (0.18f + 0.65f * swell) * (0.45f + 0.55f * left), r);
						Material dm = dome.getMaterial();
						dm.setFloat("Age", domeAge);
						dm.setFloat("Turbulence", 0.09f + 0.08f * swell);
						dm.setFloat("Opacity", 0.86f * left * airPlumeVis);
						dm.setFloat("Dissolve", dissolveDome);
					}
				}
				if (spall != null) {
					float f = (t - shockAt) / SPALL_TIME;
					boolean showSpall = f < 1f && ringVis > 0.004f;
					show(spall, showSpall);
					if (showSpall) {
						spall.setLocalTranslation(pos.x, camAbove ? 0.35f : -0.25f, pos.z);
						spall.setLocalScale(s * SPALL_SIZE * (0.5f + 0.5f * power) * (0.03f + 0.97f * easeOut(f)));
						float a = (0.72f + 0.2f * power) * FastMath.exp(-depth / (SPALL_FADE * s)) * (1f - f);
						((Geometry) spall.getChild(0)).getMaterial().setColor("Color",
								new ColorRGBA(1.25f, 1.3f, 1.35f, a * ringVis));
					}
				}
				if (subsurfaceBoil != null) {
					float boilSpan = heaveAt + 0.72f;
					boolean showBoil = camAbove && t < boilSpan && airPlumeVis > 0.004f;
					show(subsurfaceBoil, showBoil);
					if (showBoil) {
						float grow = easeOut(t / Math.max(0.22f, heaveAt + 0.32f));
						float boilFade = (t < 0.025f ? 0.68f + 0.32f * (t / 0.025f) : 1f)
								* (1f - smooth((t - heaveAt * 0.65f) / Math.max(0.28f, boilSpan - heaveAt * 0.65f)));
						subsurfaceBoil.setLocalTranslation(pos.x, 0.26f, pos.z);
						subsurfaceBoil.setLocalScale(s * (32f + (48f + 46f * power) * grow));
						float a = (0.58f + 0.38f * power) * boilFade * airPlumeVis;
						((Geometry) subsurfaceBoil.getChild(0)).getMaterial().setColor("Color",
								new ColorRGBA(2.25f, 1.78f, 1.25f, a));
					}
				}
				if (foam != null) {
					float f = (t - heaveAt) / 6f;
					boolean showFoam = f >= 0f && f < 1f && ringVis > 0.004f;
					show(foam, showFoam);
					if (showFoam) {
						float boil = deepBoil();
						foam.setLocalTranslation(pos.x, camAbove ? 0.22f : -0.25f, pos.z);
						float foamSize = breaks ? s * (44f + 124f * easeOut(f))
								: s * (28f + 78f * easeOut(f)) * (0.45f + 0.55f * boil);
						foam.setLocalScale(foamSize);
						float foamAlpha = (breaks ? 0.85f : 0.52f * boil) * (1f - f) * ringVis;
						((Geometry) foam.getChild(0)).getMaterial().setColor("Color",
								new ColorRGBA(0.96f, 0.99f, 1f, foamAlpha));
					}
				}
			}
		}

		/**
		 * The flash ring where the shock reaches the surface and, if the blast breaks it, the dome
		 * of spray.
		 */
		private void startSurface() {
			spall = flatRing("blastSpall", 1.4f, EffectTextures.pressureWave(), true);
			if (!breaks)
				return;
			// High-resolution frothy water-heave dome with soft sea-level skirt and grazing Fresnel fade
			dome = new Geometry("blastDome", new Dome(Vector3f.ZERO, 32, 64, 1f, true));
			Material m = new Material(assets, EXPLOSION_VOLUME);
			m.setFloat("AboveWater", 1f);
			m.setFloat("WaterHeight", 0f);
			m.setFloat("Phase", flickerPhase);
			m.setVector3("LightDir", new Vector3f(-0.45f, -0.78f, -0.42f));
			m.setColor("BaseColor", ColorRGBA.White);
			m.setColor("CoreColor", ColorRGBA.White);
			dome.setMaterial(m);
			dome.setLocalTranslation(pos.x, -0.35f, pos.z);
			attach(dome, EFFECTS);
		}

		/**
		 * Spray column, jets, mist and foam ring where the gas breaks the surface: tall and violent
		 * for a shallow blast, a low boil for a deep one.
		 */
		private void startPlume() {
			float s = strength;
			if (!breaks) {
				// Deep blasts arrive at the surface as a flat, simmering white-water foam patch rather
				// than launching airborne geyser spikes or tall mist clouds above the waves.
				float boil = deepBoil();
				if (boil > 0.12f) {
					spray = emitter("blastSpray", null, Math.max(6, (int) (28 * s * boil)), 8, 1, false, EFFECTS);
					spray.getMaterial().setTexture("Texture", EffectTextures.puffs());
					spray.setSelectRandomImage(true);
					spray.setRandomAngle(true);
					spray.setRotateSpeed(0.25f);
					spray.setShape(new EmitterBoxShape(new Vector3f(-12f * s, 0f, -12f * s),
							new Vector3f(12f * s, 0.6f, 12f * s)));
					spray.setLocalTranslation(pos.x, 0.2f, pos.z);
					surfaceColours(spray, new ColorRGBA(0.94f, 0.98f, 1.0f, 0.26f * boil),
							new ColorRGBA(0.80f, 0.86f, 0.92f, 0f));
					spray.setStartSize(1.8f * s);
					spray.setEndSize(4.6f * s);
					spray.setLowLife(2.0f);
					spray.setHighLife(3.6f);
					spray.setGravity(0, 4.5f, 0);
					spray.getParticleInfluencer().setVelocityVariation(0.25f);
					spray.getParticleInfluencer().setInitialVelocity(new Vector3f(0, 1.35f * s * boil, 0));
					spray.emitAllParticles();
				}
				foam = flatRing("blastFoam", 0.22f, EffectTextures.foamRing(), false);
				return;
			}
			spray = emitter("blastSpray", null, (int) (270 * s), 8, 1, false, EFFECTS);
			spray.getMaterial().setTexture("Texture", EffectTextures.puffs());
			spray.setSelectRandomImage(true);
			spray.setRandomAngle(true);
			spray.setRotateSpeed(0.45f);
			// Rooted close to sea level across a broad base cauldron so the column never detaches into a floating cloud
			if (breaks) {
				spray.setShape(new EmitterBoxShape(new Vector3f(-6.5f * s, 0f, -6.5f * s),
						new Vector3f(6.5f * s, 2.5f * s, 6.5f * s)));
				spray.setLocalTranslation(pos.x, 0.6f + 1.6f * s, pos.z);
			} else {
				spray.setShape(
						new EmitterBoxShape(new Vector3f(-14f * s, 0f, -14f * s), new Vector3f(14f * s, 2f, 14f * s)));
				spray.setLocalTranslation(pos.x, 1f, pos.z);
			}
			surfaceColours(spray, new ColorRGBA(0.96f, 0.98f, 1.0f, 0.92f), new ColorRGBA(0.78f, 0.84f, 0.91f, 0f));
			spray.setStartSize((breaks ? 4.4f : 4f) * s);
			spray.setEndSize((breaks ? 17.5f : 11f) * s);
			spray.setLowLife(3.6f);
			spray.setHighLife(6.2f);
			spray.setGravity(0, 9.8f, 0);
			spray.getParticleInfluencer().setVelocityVariation(0.22f);
			// Launch across 10 wide velocity tiers (from low sea-level churn 0.14*top up to towering central geyser
			// 1.12*top), keeping 40% of capacity in reserve for sustained base emission over the next 1.2 seconds.
			float top = (breaks ? 14f + 35f * power : 5f) * s;
			int burstBudget = breaks ? (int) (spray.getMaxNumParticles() * 0.60f) : spray.getMaxNumParticles();
			int waves = 10, perWave = Math.max(1, burstBudget / waves);
			for (int i = 0; i < waves; i++) {
				float frac = 1.12f - 0.98f * (i / (float) (waves - 1));
				spray.getParticleInfluencer().setInitialVelocity(new Vector3f(0, top * frac, 0));
				spray.emitParticles(perWave);
			}

			// Fiery orange breach flash punching into the base of shallow surface-breaching water columns
			if (breaks && power > 0.22f) {
				surfaceFire = emitter("blastSurfaceFire", null, (int) (24 * s), 8, 1, true, EFFECTS);
				surfaceFire.getMaterial().setTexture("Texture", EffectTextures.puffs());
				surfaceFire.setSelectRandomImage(true);
				surfaceFire.setRandomAngle(true);
				surfaceFire.setRotateSpeed(0.95f);
				surfaceFire.setShape(new EmitterSphereShape(Vector3f.ZERO, 4.0f * s));
				surfaceFire.setLocalTranslation(pos.x, 1.0f + 2.0f * s, pos.z);
				surfaceColours(surfaceFire, new ColorRGBA(1.0f, 0.62f, 0.18f, 0.82f * power),
						new ColorRGBA(0.85f, 0.24f, 0.04f, 0f));
				surfaceFire.setStartSize(4.5f * s);
				surfaceFire.setEndSize(13.0f * s);
				surfaceFire.setLowLife(0.28f);
				surfaceFire.setHighLife(0.68f);
				surfaceFire.setGravity(0, 8.5f, 0);
				surfaceFire.getParticleInfluencer().setInitialVelocity(new Vector3f(0, top * 0.34f, 0));
				surfaceFire.getParticleInfluencer().setVelocityVariation(0.45f);
				surfaceFire.emitAllParticles();
			}

			// Jagged velocity-aligned ballistic white-water geyser spikes arcing up and raining back into the sea
			jets = emitter("blastJets", null, (int) ((breaks ? 76 : 22) * s), 4, 1, false, EFFECTS);
			jets.getMaterial().setTexture("Texture", EffectTextures.spraySpike());
			jets.setSelectRandomImage(true);
			jets.setFacingVelocity(true);
			jets.setShape(new EmitterSphereShape(Vector3f.ZERO, 4.2f * s));
			surfaceColours(jets, new ColorRGBA(0.97f, 0.99f, 1.0f, 0.86f), new ColorRGBA(0.84f, 0.90f, 0.96f, 0f));
			jets.setStartSize((breaks ? 3.8f : 2.2f) * s);
			jets.setEndSize((breaks ? 9.6f : 5.5f) * s);
			jets.setLowLife(2.0f);
			jets.setHighLife(3.9f);
			jets.setGravity(0, 12.8f, 0);
			jets.getParticleInfluencer().setVelocityVariation(0f);
			jets.setLocalTranslation(pos.x, 0.8f + 2.0f * s, pos.z);
			for (int i = 0; i < jets.getMaxNumParticles(); i++) {
				float tilt = 0.05f + 0.44f * random.nextFloat(), heading = random.nextFloat() * FastMath.TWO_PI;
				float speed = top * (0.48f + 0.62f * random.nextFloat());
				jets.getParticleInfluencer()
						.setInitialVelocity(new Vector3f(FastMath.sin(tilt) * FastMath.cos(heading) * speed,
								FastMath.cos(tilt) * speed, FastMath.sin(tilt) * FastMath.sin(heading) * speed));
				jets.emitParticles(1);
			}

			// Mist rolling out low over the water once the column falls back (see emitSurge)
			surge = emitter("blastSurge", null, (int) (48 * s), 8, 1, false, EFFECTS);
			surge.getMaterial().setTexture("Texture", EffectTextures.puffs());
			surge.setSelectRandomImage(true);
			surge.setRandomAngle(true);
			surge.setRotateSpeed(0.15f);
			surge.setShape(new EmitterBoxShape(new Vector3f(-6f * s, 0f, -6f * s), new Vector3f(6f * s, 2f, 6f * s)));
			surfaceColours(surge, new ColorRGBA(0.93f, 0.95f, 0.98f, 0.45f), new ColorRGBA(0.85f, 0.89f, 0.93f, 0f));
			surge.setStartSize((breaks ? 12f : 6f) * s);
			surge.setEndSize((breaks ? 40f : 20f) * s);
			surge.setLowLife(6f);
			surge.setHighLife(9f);
			surge.getParticleInfluencer().setVelocityVariation(0.1f);
			// Low over the water, which its puffs, as they grow, lie on rather than rise from
			surge.setLocalTranslation(pos.x, 1f + 0.4f * surge.getStartSize(), pos.z);

			// Foam ring lying flat on the water, centred over the blast
			foam = flatRing("blastFoam", 1.1f, EffectTextures.foamRing(), false);
		}

		/** Sends the mist out from the foot of the column in all directions across the water. */
		private void emitSurge() {
			float speed = strength * (6f + 8f * power);
			int n = surge.getMaxNumParticles();
			for (int i = 0; i < n; i++) {
				float heading = FastMath.TWO_PI * (i + random.nextFloat()) / n;
				float v = speed * (0.7f + 0.6f * random.nextFloat());
				surge.getParticleInfluencer()
						.setInitialVelocity(new Vector3f(FastMath.cos(heading) * v, 0.4f, FastMath.sin(heading) * v));
				surge.emitParticles(1);
			}
		}

		/** A ring lying flat on the water {@code height} above it, centred over the blast. */
		private Node flatRing(String name, float height, Texture texture, boolean additive) {
			Geometry ring = new Geometry(name, new Quad(1, 1));
			Material m = new Material(assets, UNSHADED);
			m.setTexture("ColorMap", texture);
			m.getAdditionalRenderState()
					.setBlendMode(additive ? RenderState.BlendMode.AlphaAdditive : RenderState.BlendMode.Alpha);
			m.getAdditionalRenderState().setDepthWrite(false);
			m.getAdditionalRenderState().setFaceCullMode(RenderState.FaceCullMode.Off);
			ring.setMaterial(m);
			ring.setQueueBucket(EFFECTS);
			ring.setLocalTranslation(-0.5f, -0.5f, 0f);
			var n = new Node(name + "Node");
			n.attachChild(ring);
			n.setLocalRotation(new Quaternion().fromAngles(-FastMath.HALF_PI, 0, 0));
			n.setLocalTranslation(pos.x, height, pos.z);
			attach(n, EFFECTS);
			return n;
		}

		float screenFlash() {
			float d = cam.getLocation().distance(pos) / 300f;
			Vector3f screen = cam.getScreenCoordinates(pos);
			boolean inView = screen.z > 0f && screen.z < 1f && screen.x >= 0 && screen.y >= 0
					&& screen.x <= cam.getWidth() && screen.y <= cam.getHeight();
			return 0.06f * strength * flashCurve(age) * (inView ? 1f : 0.25f) / (1f + d * d);
		}

		void setFrozen(boolean frozen) {
			if (this.frozen == frozen)
				return;
			this.frozen = frozen;
			for (var e : new ParticleEmitter[] {sparks, fire, cavitation, murk, debris, suspendedDebris,
					shrapnelStreaks, plume, smoke, spray, surfaceFire, jets, surge})
				if (e != null)
					e.setEnabled(!frozen);
		}

		void dispose() {
			for (var p : parts)
				p.removeFromParent();
			if (light != null)
				root.removeLight(light);
		}

		private Vector3f randomDirection() {
			return new Vector3f(random.nextFloat() - 0.5f, random.nextFloat() - 0.5f, random.nextFloat() - 0.5f)
					.normalizeLocal();
		}

		private void attach(Spatial s, RenderQueue.Bucket bucket) {
			if (s instanceof Geometry)
				s.setQueueBucket(bucket);
			s.setCullHint(Spatial.CullHint.Always);
			root.attachChild(s);
			parts.add(s);
		}

		/**
		 * A unit quad centred on a node that always faces the camera, showing the first of
		 * {@code cells} by {@code cells} images in {@code texture}.
		 */
		private Node billboard(String name, Texture tex, int cells, boolean glow, RenderQueue.Bucket bucket) {
			var mesh = new Quad(1, 1);
			mesh.scaleTextureCoordinates(new Vector2f(1f / cells, 1f / cells));
			Geometry quad = new Geometry(name, mesh);
			Material m = new Material(assets, UNSHADED);
			m.setTexture("ColorMap", tex);
			if (glow)
				m.setTexture("GlowMap", tex);
			m.getAdditionalRenderState().setBlendMode(RenderState.BlendMode.AlphaAdditive);
			m.getAdditionalRenderState().setDepthWrite(false);
			m.getAdditionalRenderState().setFaceCullMode(RenderState.FaceCullMode.Off);
			quad.setMaterial(m);
			quad.setQueueBucket(bucket);
			quad.setLocalTranslation(-0.5f, -0.5f, 0f);
			Node n = new Node(name + "Node");
			n.attachChild(quad);
			n.addControl(new BillboardControl());
			attach(n, bucket);
			return n;
		}

		private void setBillboardColor(Node n, ColorRGBA c) {
			Material m = ((Geometry) n.getChild(0)).getMaterial();
			m.setColor("Color", c);
			if (m.getParam("GlowMap") != null)
				m.setColor("GlowColor", new ColorRGBA(c.r * c.a, c.g * c.a, c.b * c.a, 1f));
		}

		/** Gives an underwater emitter its colours, to be faded with visibility from then on. */
		private void colours(ParticleEmitter e, ColorRGBA start, ColorRGBA end) {
			e.setStartColor(start);
			e.setEndColor(end);
			faded.add(new Faded(e, start, end));
		}

		/** Gives a surface emitter its colours, to be faded with the visibility of the surface. */
		private void surfaceColours(ParticleEmitter e, ColorRGBA start, ColorRGBA end) {
			e.setStartColor(start);
			e.setEndColor(end);
			surfaceFaded.add(new Faded(e, start, end));
		}

		private ParticleEmitter emitter(
			String name, String texture, int count, int imagesX, int imagesY, boolean additive,
			RenderQueue.Bucket bucket) {
			var e = new ParticleEmitter(name, ParticleMesh.Type.Triangle, Math.max(1, count));
			Material m = new Material(assets, PARTICLE);
			if (texture != null)
				m.setTexture("Texture", assets.loadTexture(texture));
			m.getAdditionalRenderState()
					.setBlendMode(additive ? RenderState.BlendMode.AlphaAdditive : RenderState.BlendMode.Alpha);
			e.setMaterial(m);
			e.setImagesX(imagesX);
			e.setImagesY(imagesY);
			e.setParticlesPerSec(0);
			e.setLocalTranslation(pos);
			e.setQueueBucket(bucket);
			root.attachChild(e);
			parts.add(e);
			return e;
		}
	}
}
