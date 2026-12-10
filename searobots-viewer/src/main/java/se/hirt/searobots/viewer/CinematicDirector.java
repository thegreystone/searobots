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
import com.jme3.math.Vector3f;
import com.jme3.renderer.Camera;
import com.jme3.scene.Node;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.engine.SubmarineSnapshot;
import se.hirt.searobots.engine.TorpedoSnapshot;

import java.util.*;
import java.util.function.Supplier;

/**
 * Automatic cinematic camera director. Creates dramatic, TV-broadcast-style coverage of submarine
 * battles with no player input.
 * <p>
 * The director detects events from snapshot data (torpedo launches, detonations, HP changes,
 * proximity), selects the most dramatic camera shot, and computes camera positions. Between action
 * events, it cycles through beauty shots (orbits, fly-bys, establishing shots).
 */
final class CinematicDirector {

	// ── Shot types, ordered by priority (lowest ordinal = highest priority) ──

	enum ShotType {
		DETONATION("Explosion"),
		SUB_DEATH("Sub Sinking"),
		TORPEDO_TERMINAL("Terminal Approach"),
		NEAR_MISS("Near Miss"),
		TORPEDO_LAUNCH("Torpedo Launch"),
		TORPEDO_TRACK("Torpedo Track"),
		PING_DETECTION("Ping"),
		OPENING_FLYAROUND("Opening"),
		CONTEXT_WIDE("Tactical View"),
		IDLE_HERO("Bow-quarter Pass"),
		IDLE_ORBIT("Orbit"),
		IDLE_FLY_BY("Fly-by"),
		IDLE_ESTABLISHING("Overview"),
		// Scripted shots, only ever cued (see cue): never chosen by the director itself
		AERIAL("Aerial"),
		SCENIC("Scenic Pass"),
		TORPEDO_CHASE("Torpedo Chase"),
		TORPEDO_POV("Torpedo POV"),
		SONAR_WIDE("Sonar"),
		OUTRO("Outro");

		final String label;

		ShotType(String label) {
			this.label = label;
		}
	}

	enum TransitionType {
		HARD_CUT(0f), DRAMATIC_ZOOM(0.5f), SMOOTH_PAN(1.0f), SLOW_DESCENT(2.0f), SLOW_PULLBACK(2.5f);

		final float duration;

		TransitionType(float duration) {
			this.duration = duration;
		}
	}

	record Shot(ShotType type, int subjectId, int secondaryId, float duration, float minDuration,
			TransitionType transition) {
	}

	// ── Scene access ──

	private final Supplier<List<SubmarineSnapshot>> snapshotsSupplier;
	private final Supplier<List<TorpedoSnapshot>> torpedoSnapshotsSupplier;
	private final Map<Integer, Node> subNodes;
	private final Map<Integer, Node> torpedoNodes;
	private final TerrainMap terrain; // nullable
	private final Camera camera; // nullable in headless callers

	// ── State tracking for event detection ──

	private final Set<Integer> prevTorpedoIds = new HashSet<>();
	private final Map<Integer, Integer> prevSubHp = new HashMap<>();
	private final Map<Integer, Boolean> prevSubPinging = new HashMap<>();
	private final Map<Integer, Boolean> prevSubSolution = new HashMap<>();
	private final Map<Integer, Float> lastSolutionCutTime = new HashMap<>();
	private float lastPingCutTime = -100f;
	private int pendingReverseSubjectId = -1;
	private final Set<Integer> seenDetonations = new HashSet<>();
	private final Set<Integer> seenTerminal = new HashSet<>();
	private final Map<Integer, Vector3f> detonationPositions = new HashMap<>();

	// ── Current shot ──

	private Shot currentShot;
	private float shotTimer;
	private float transitionTimer;
	private float transitionDuration;
	private boolean transitionFromAbove;
	private float overviewAge;
	private float overviewReadableTime;
	private float sunlitOrbitAge;
	private float directorTime;
	private static final float OVERVIEW_INTERVAL = 28f;
	private static final float OVERVIEW_READABLE_HOLD = 4.5f;
	private static final float SUNLIT_ORBIT_INTERVAL = 36f;
	private static final float IMMINENT_APPROACH_RANGE = 160f;

	// Spline transition state: cubic Hermite for position, lookAt tracks the subject
	private final Vector3f fromPos = new Vector3f();
	private final Vector3f fromLookAt = new Vector3f();
	private final Vector3f fromTangent = new Vector3f();

	// Last frame's final camera position (after all blending), used as the
	// starting point for the next transition.
	private final Vector3f lastCamPos = new Vector3f(0, 50, 0);
	private final Vector3f lastCamLookAt = new Vector3f(0, 0, 0);

	// ── Idle sequence state ──
	// Alternate two close passes with a readable, north-up view of the battle.
	private int lastIdleEntityIndex = -1;
	private final List<Integer> idleEntityIds = new ArrayList<>();

	private enum IdlePhase {
		CLOSE_UNDERWATER, CLOSE_ALTERNATE, WIDE_OVERVIEW
	}

	private IdlePhase nextIdlePhase = IdlePhase.CLOSE_UNDERWATER;

	// ── Context shot: queued follow-up after wide view ──

	private Shot afterContextShot;

	// ── Shot-specific state & intentional composition grammar ──

	enum OrbitIntent {
		BEAM_READABLE, UNDER_KEEL_SUN_ORBIT, DORSAL_CAUSTICS_ARC, STERN_WAKE_SPIRAL
	}

	enum HeroIntent {
		SUNLIT_BOW_QUARTER, DESCENT_SNELL_SILHOUETTE, KEEL_TO_SAIL_ASCENT, WAKE_OVERTAKE, HUNTER_EYELINE
	}

	enum FlyByIntent {
		CLOSE_BEAM_GRAZE, UNDER_KEEL_OVERHEAD_PASS, SEABED_RIDGE_SKIM
	}

	private OrbitIntent orbitIntent = OrbitIntent.BEAM_READABLE;
	private HeroIntent heroIntent = HeroIntent.SUNLIT_BOW_QUARTER;
	private FlyByIntent flyByIntent = FlyByIntent.CLOSE_BEAM_GRAZE;
	private float orbitSweepSign = 1f;
	private boolean firstUnderwaterDivePending = true;
	private final Deque<String> recentShotSignatures = new ArrayDeque<>(4);

	private float idleOrbitAngle;
	private float closePassDelay;
	private float closeOrbitSide = 1f;
	private final Vector3f flyByStation = new Vector3f();
	private final Vector3f flyByDirection = new Vector3f();
	private final Vector3f terminalSide = new Vector3f();
	private final Vector3f detonationPos = new Vector3f();
	private float detonationPullback;

	// ── Pending shots (priority queue) ──

	private final PriorityQueue<Shot> pendingShots = new PriorityQueue<>(
			Comparator.comparingInt(s -> s.type.ordinal()));
	private final Map<Shot, Float> pendingSince = new HashMap<>();

	// ── Water opacity (establishing shots fade water out to see subs) ──
	// 1.0 = fully visible (normal), 0.0 = fully transparent/disabled
	private float waterOpacity = 1f;
	private float waterOpacityTarget = 1f;
	private float descentHoldTimer = 0f; // holds camera above surface while water fades in
	private static final float WATER_FADE_OUT_SPEED = 0.6f; // ~1.7s to go transparent
	private static final float WATER_FADE_IN_SPEED = 0.3f; // ~3.3s to go opaque (underwater-to-underwater)
	private static final float WATER_FADE_IN_DESCENT_SPEED = 1.5f; // ~0.67s when descending from overhead
	private static final float DESCENT_HOLD_DURATION = 0.8f; // hold above surface while water fades in

	// ── Opening fly-around state ──

	private float openingAngle;

	// ── Overview entry direction (true = entered from above, false = from below) ──
	private boolean overviewEnteredFromAbove = false;

	// ── Smoothed overview centroid (prevents jumps when entities appear/disappear) ──
	private final Vector3f smoothedCentroid = new Vector3f();
	private boolean centroidInitialized = false;

	// ── Terminal approach tracking (detect miss vs hit) ──
	private float terminalClosestDist = Float.MAX_VALUE;
	private float terminalPrevDist = Float.MAX_VALUE;
	private float terminalRecedingTime;

	// ── Scripted control (showreel): shots are cued from outside, never chosen here ──
	private boolean scripted;
	private float filmProgress = -1; // see setFilmProgress
	private final Vector3f cueFocus = new Vector3f();
	private final Vector3f cueBackdrop = new Vector3f();
	private final Vector3f aerialPath = new Vector3f(); // horizontal unit vector from focus towards backdrop
	private boolean launchPassed; // the torpedo has glided past the launch camera, which now follows it
	private float launchFollowTime;
	private final Vector3f sunDirection = new Vector3f();
	private boolean hasSunDirection;

	// ── Random for idle variety ──

	private final Random rng = new Random();

	CinematicDirector(Supplier<List<SubmarineSnapshot>> snapshots, Supplier<List<TorpedoSnapshot>> torpedoSnapshots,
			Map<Integer, Node> subNodes, Map<Integer, Node> torpedoNodes, TerrainMap terrain) {
		this(snapshots, torpedoSnapshots, subNodes, torpedoNodes, terrain, null);
	}

	CinematicDirector(Supplier<List<SubmarineSnapshot>> snapshots, Supplier<List<TorpedoSnapshot>> torpedoSnapshots,
			Map<Integer, Node> subNodes, Map<Integer, Node> torpedoNodes, TerrainMap terrain, Camera camera) {
		this.snapshotsSupplier = snapshots;
		this.torpedoSnapshotsSupplier = torpedoSnapshots;
		this.subNodes = subNodes;
		this.torpedoNodes = torpedoNodes;
		this.terrain = terrain;
		this.camera = camera;
	}

	/**
	 * Called each frame. Detects events, evaluates shot changes, computes camera position. Returns
	 * the entity ID the camera is tracking (for HUD).
	 */
	int update(float tpf, Vector3f outPos, Vector3f outLookAt) {
		var snapshots = snapshotsSupplier.get();
		var torpSnapshots = torpedoSnapshotsSupplier.get();

		refreshEntityList(snapshots, torpSnapshots);
		directorTime += tpf;
		overviewAge += tpf;
		sunlitOrbitAge += tpf;
		detectEvents(snapshots, torpSnapshots);
		if (scripted) {
			// Event detection keeps its bookkeeping, but only cues change the shot
			pendingShots.clear();
			pendingSince.clear();
			if (currentShot == null) {
				outPos.set(lastCamPos);
				outLookAt.set(lastCamLookAt);
				return -1;
			}
		} else {
			prunePendingShots(snapshots, torpSnapshots);
			evaluateShot(tpf);
		}

		if (currentShot == null) {
			// Start with a cinematic fly-around of the battle area:
			// camera circles the arena and spirals down to the surface above the first submarine,
			// then dives beneath its keel to look up toward Snell's window and the sun.
			int firstId = idleEntityIds.isEmpty() ? 0 : idleEntityIds.getFirst();
			lastIdleEntityIndex = 0;
			nextIdlePhase = IdlePhase.CLOSE_ALTERNATE;
			openingAngle = initialOpeningAngle(firstId);
			afterContextShot = makeFirstDiveShot(firstId);
			currentShot = new Shot(ShotType.OPENING_FLYAROUND, firstId, -1, 12f, 5f, TransitionType.HARD_CUT);
			fromPos.set(0, 50, 0);
			fromLookAt.set(0, 0, 0);
		}

		shotTimer += tpf;
		computeShot(tpf, snapshots, torpSnapshots, outPos, outLookAt);

		// Water opacity: fade out for overhead shots (camera above water),
		// fade back in for all other shots. The fade-in is delayed until the
		// camera transition is mostly complete, so the water reappears while
		// the camera is already descending (smooth re-entry, not a hard pop).
		boolean overheadShot = currentShot.type == ShotType.IDLE_ESTABLISHING
				|| currentShot.type == ShotType.CONTEXT_WIDE;
		// When entering from above, disable water immediately (already above it).
		// When entering from below, wait 1 second for the camera to rise first.
		float fadeDelay = overviewEnteredFromAbove ? 0f : 1.0f;
		waterOpacityTarget = (overheadShot && shotTimer > fadeDelay) ? 0f : 1f;
		if (waterOpacity > waterOpacityTarget) {
			// Fading out (going transparent): normal speed
			waterOpacity = Math.max(waterOpacity - WATER_FADE_OUT_SPEED * tpf, waterOpacityTarget);
		} else if (waterOpacity < waterOpacityTarget) {
			// Fading in (becoming opaque). Two cases:
			// 1. Descending from overhead: fade in immediately and fast so water is fully
			//    opaque before the camera crosses the surface — the reverse of the fade-out
			//    delay used when rising from below.
			// 2. Transitioning between underwater shots: wait until nearly done to avoid
			//    popping water in while the spline briefly arcs through the surface.
			boolean descendingFromOverhead = transitionFromAbove;
			if (descendingFromOverhead) {
				waterOpacity = Math.min(waterOpacity + WATER_FADE_IN_DESCENT_SPEED * tpf, waterOpacityTarget);
			} else if (transitionTimer <= 0.3f) {
				waterOpacity = Math.min(waterOpacity + WATER_FADE_IN_SPEED * tpf, waterOpacityTarget);
			}
		}

		// Transition blending between shots.
		if (transitionTimer > 0) {
			float totalDur = transitionDuration > 0f ? transitionDuration : currentShot.transition.duration;
			float raw = totalDur > 0 ? 1f - transitionTimer / totalDur : 1f;
			// Quintic smoothstep for smooth ease in/out
			float t = raw * raw * raw * (raw * (raw * 6f - 15f) + 10f);

			// Save the shot's computed destination before overwriting
			float destX = outPos.x, destY = outPos.y, destZ = outPos.z;
			float destLX = outLookAt.x, destLY = outLookAt.y, destLZ = outLookAt.z;

			boolean bothOverhead = !isUnderwaterShot(currentShot.type) && fromPos.y > 10f;

			if (bothOverhead) {
				// Overhead-to-overhead: simple linear lerp with easing.
				outPos.set(fromPos.x + (destX - fromPos.x) * t, fromPos.y + (destY - fromPos.y) * t,
						fromPos.z + (destZ - fromPos.z) * t);
				// Blend lookAt too (don't force a fixed Y, let it transition smoothly)
				outLookAt.set(fromLookAt.x + (destLX - fromLookAt.x) * t, fromLookAt.y + (destLY - fromLookAt.y) * t,
						fromLookAt.z + (destLZ - fromLookAt.z) * t);

			} else {
				// Spline transition: cubic Hermite for underwater/mixed transitions
				float t2 = t * t, t3 = t2 * t;
				float h00 = 2 * t3 - 3 * t2 + 1;
				float h10 = t3 - 2 * t2 + t;
				float h01 = -2 * t3 + 3 * t2;
				float h11 = t3 - t2;

				float transDist = fromPos.distance(new Vector3f(destX, destY, destZ));
				float tangentScale = Math.max(transDist * 0.4f, 30f);
				Vector3f t0 = new Vector3f(fromTangent).multLocal(tangentScale);

				Vector3f arriveDir = new Vector3f(destLX - destX, destLY - destY, destLZ - destZ);
				if (arriveDir.lengthSquared() > 0.01f)
					arriveDir.normalizeLocal();
				else
					arriveDir.set(0, 0, -1);
				Vector3f t1 = arriveDir.mult(tangentScale);

				outPos.set(h00 * fromPos.x + h10 * t0.x + h01 * destX + h11 * t1.x,
						h00 * fromPos.y + h10 * t0.y + h01 * destY + h11 * t1.y,
						h00 * fromPos.z + h10 * t0.z + h01 * destZ + h11 * t1.z);

				float lookT = (scripted && transitionFromAbove) ? Math.min(1f, t * 1.45f) : t;
				outLookAt.set(fromLookAt.x + (destLX - fromLookAt.x) * lookT,
						fromLookAt.y + (destLY - fromLookAt.y) * lookT, fromLookAt.z + (destLZ - fromLookAt.z) * lookT);
			}

			// Progressively update the start point toward the blended position.
			// This absorbs entity movement so the transition doesn't jitter
			// when the destination keeps shifting under a moving subject.
			float absorb = Math.min(tpf * 2f, 0.1f);
			fromPos.interpolateLocal(outPos, absorb);
			fromLookAt.interpolateLocal(outLookAt, absorb);

			descentHoldTimer = Math.max(0, descentHoldTimer - tpf);
			if (descentHoldTimer <= 0) {
				transitionTimer = Math.max(0, transitionTimer - tpf);
			}
		}

		// Underwater-to-underwater splines may skim the surface. A descent from an
		// overview must retain its altitude until the water has faded back in.
		if (isUnderwaterShot(currentShot.type) && (transitionTimer <= 0 || !transitionFromAbove)) {
			outPos.y = Math.min(outPos.y, transitionTimer <= 0 ? -3f : 5f);
		}

		// Terrain clearance takes precedence where there is no room below the surface.
		if (terrain != null) {
			float simX = outPos.x;
			float simY = -outPos.z;
			double floor = terrain.elevationAt(simX, simY);
			boolean closeUnderwater = currentShot.type == ShotType.IDLE_ORBIT || currentShot.type == ShotType.IDLE_HERO
					|| currentShot.type == ShotType.IDLE_FLY_BY || currentShot.type == ShotType.SCENIC;
			float minY = (float) floor + (closeUnderwater ? 6f : 10f); // JME Y = sim Z (up)
			if (outPos.y < minY)
				outPos.y = minY;
		}

		if (currentShot.type == ShotType.CONTEXT_WIDE && transitionTimer <= 0 && waterOpacity <= 0.05f) {
			overviewReadableTime += tpf;
			if (overviewReadableTime >= OVERVIEW_READABLE_HOLD)
				overviewAge = 0;
		}
		// Save the final camera position for next frame's transition start
		lastCamPos.set(outPos);
		lastCamLookAt.set(outLookAt);

		return currentShot.subjectId;
	}

	String currentShotLabel() {
		return currentShot != null ? currentShot.type.label : "---";
	}

	boolean isTacticalView() {
		return currentShot != null && currentShot.type == ShotType.CONTEXT_WIDE;
	}

	/**
	 * Water opacity: 1.0 = normal rendering, 0.0 = fully transparent. Establishing shots smoothly
	 * fade to 0 so the subs become visible from above. Other shots fade back to 1.0.
	 */
	float waterOpacity() {
		return waterOpacity;
	}

	/**
	 * Hands shot selection to the caller: from now on the director only frames the shots given to
	 * {@link #cue}, and never cuts on its own.
	 */
	void setScripted(boolean scripted) {
		this.scripted = scripted;
	}

	/**
	 * How far the caller's current shot has got in film time, 0..1, or negative if unknown. Shot
	 * timing otherwise runs on the frame time step, which slow motion slows too; a camera move that
	 * should keep going while the action is slowed, like the orbit round a ping, uses this.
	 */
	void setFilmProgress(float progress) {
		filmProgress = progress;
	}

	/** Lengthens the current shot, so a following beat can continue it without a cut. */
	void extendShot(float seconds) {
		if (currentShot != null)
			currentShot = new Shot(currentShot.type, currentShot.subjectId, currentShot.secondaryId,
					currentShot.duration + seconds, currentShot.minDuration + seconds, currentShot.transition);
	}

	/** Makes the director's choices (which side of a hull to film, say) repeatable. */
	void reseed(long seed) {
		rng.setSeed(seed);
		firstUnderwaterDivePending = true;
		sunlitOrbitAge = 0f;
		pendingReverseSubjectId = -1;
		lastPingCutTime = -100f;
		prevSubPinging.clear();
		prevSubSolution.clear();
		lastSolutionCutTime.clear();
		recentShotSignatures.clear();
	}

	/**
	 * Updates the live directional sunlight vector so close underwater passes can favor
	 * three-quarter cross-backlit framing through volumetric godrays.
	 */
	void setSunDirection(Vector3f dir) {
		hasSunDirection = dir != null && dir.y < -0.02f;
		if (hasSunDirection)
			sunDirection.set(dir).normalizeLocal();
	}

	/**
	 * Switches to a shot chosen by the caller. {@code focus} is the point a detonation, aerial or
	 * outro shot is built around; {@code backdrop} is what to frame behind it: an island for an
	 * aerial or outro shot, the terrain feature for a scenic pass. Both are in jME coordinates and
	 * may be null for other shots. A hard cut also switches the water at once, so an overhead shot
	 * shows the seabed from its first frame.
	 */
	void cue(
		ShotType type, int subjectId, int secondaryId, float duration, TransitionType transition, Vector3f focus,
		Vector3f backdrop) {
		if (focus != null) {
			cueFocus.set(focus);
			if (type == ShotType.DETONATION)
				detonationPositions.put(subjectId, focus.clone());
		}
		if (backdrop != null)
			cueBackdrop.set(backdrop);
		if (type == ShotType.AERIAL || type == ShotType.OUTRO) {
			aerialPath.set(cueBackdrop).subtractLocal(cueFocus).setY(0);
			if (aerialPath.lengthSquared() < 1f)
				aerialPath.set(0, 0, -1);
			aerialPath.normalizeLocal();
		}
		boolean overhead = type == ShotType.CONTEXT_WIDE || type == ShotType.IDLE_ESTABLISHING;
		if (transition == TransitionType.HARD_CUT) {
			overviewEnteredFromAbove = true;
			waterOpacity = overhead ? 0f : 1f;
			waterOpacityTarget = waterOpacity;
			centroidInitialized = false;
		}
		switchToShot(new Shot(type, subjectId, secondaryId, duration, duration, transition));
		if (type == ShotType.DETONATION && focus != null)
			detonationPos.set(focus);
		if (transition == TransitionType.HARD_CUT) {
			// Nothing to blend from: the first frame of a cut is the shot itself
			transitionTimer = 0;
			descentHoldTimer = 0;
		}
	}

	// ── Entity list for idle cycling ──

	private void refreshEntityList(List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps) {
		idleEntityIds.clear();
		for (var s : subs)
			idleEntityIds.add(s.id());
		for (var t : torps) {
			if (t.alive())
				idleEntityIds.add(t.id());
		}
		// Keep the index valid if entities disappeared
		if (lastIdleEntityIndex >= idleEntityIds.size()) {
			lastIdleEntityIndex = Math.max(0, idleEntityIds.size() - 1);
		}
	}

	private boolean isTorpedoEntity(int id) {
		return id >= 1000; // torpedo IDs start at 1000
	}

	// ── Event Detection ──

	private void detectEvents(List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps) {
		// Torpedo launches
		Set<Integer> currentTorpIds = new HashSet<>();
		for (var ts : torps) {
			currentTorpIds.add(ts.id());
			if (ts.alive() && !prevTorpedoIds.contains(ts.id())) {
				// New torpedo: watch tube doors & bow launch up close, then track torpedo
				pendingReverseSubjectId = -1;
				pendingShots.removeIf(s -> (s.type == ShotType.TORPEDO_LAUNCH && s.subjectId == ts.ownerId())
						|| s.type == ShotType.TORPEDO_TRACK);
				enqueueShot(
						new Shot(ShotType.TORPEDO_LAUNCH, ts.ownerId(), ts.id(), 4.4f, 2f, TransitionType.HARD_CUT));
				enqueueShot(new Shot(ShotType.TORPEDO_TRACK, ts.id(), -1, 8f, 2f, TransitionType.SMOOTH_PAN));
			}
		}
		prevTorpedoIds.clear();
		prevTorpedoIds.addAll(currentTorpIds);

		// Torpedo terminal phase + detonations
		for (var ts : torps) {
			if (ts.detonated() && seenDetonations.add(ts.id())) {
				var torpNode = torpedoNodes.get(ts.id());
				Vector3f position = torpNode != null ? torpNode.getLocalTranslation().clone()
						: new Vector3f((float) ts.pose().position().x(), (float) ts.pose().position().z(),
								(float) -ts.pose().position().y());
				detonationPositions.put(ts.id(), position);
				removeWeaponFollowups(ts.id());

				// Check if this detonation is near a sub (a hit vs terrain impact)
				int nearestSub = findNearestSub(subs, ts.pose().position().x(), ts.pose().position().y());
				double nearestDist = Double.MAX_VALUE;
				for (var s : subs) {
					double d = ts.pose().position().distanceTo(s.pose().position());
					if (d < nearestDist)
						nearestDist = d;
				}
				boolean isSubHit = nearestDist < 80; // within blast effect range

				// Sub hit: preempt any ongoing detonation camera (force min duration 0)
				// Terrain hit: normal priority, can be preempted by sub hits
				float minDur = isSubHit ? 0f : 3.0f;
				if (isSubHit && currentShot != null && currentShot.type == ShotType.DETONATION) {
					// Force the current terrain detonation to expire immediately
					shotTimer = currentShot.duration;
				}

				enqueueShot(new Shot(ShotType.DETONATION, ts.id(), nearestSub, 4.0f, minDur, TransitionType.HARD_CUT));
			}

			if (ts.alive() && seenTerminal.contains(ts.id()) && subs.stream().filter(s -> s.id() != ts.ownerId())
					.allMatch(s -> ts.pose().position().distanceTo(s.pose().position()) > 700)) {
				seenTerminal.remove(ts.id());
			}
			if (ts.alive() && !seenTerminal.contains(ts.id())) {
				// Check distance to nearest enemy vessel (not the torpedo's intercept estimate)
				var torpPos = ts.pose().position();
				SubmarineSnapshot closestTarget = null;
				double closestDist = 600.0;
				for (var s : subs) {
					if (s.id() == ts.ownerId() || s.hp() <= 0 || s.forfeited())
						continue; // skip the launcher and dead targets
					var sp = s.pose().position();
					double dx = torpPos.x() - sp.x(), dy = torpPos.y() - sp.y(), dz = torpPos.z() - sp.z();
					double dist = Math.sqrt(dx * dx + dy * dy + dz * dz);
					if (dist < closestDist) {
						closestDist = dist;
						closestTarget = s;
					}
				}
				if (closestTarget != null) {
					seenTerminal.add(ts.id());
					removeWeaponFollowups(ts.id());
					enqueueShot(new Shot(ShotType.TORPEDO_TERMINAL, ts.id(), closestTarget.id(), 30f, 2f,
							TransitionType.DRAMATIC_ZOOM));
				}
			}
		}

		// HP changes, active sonar pings ("One ping only"), and firing-solution target locks
		boolean anyWeaponInWater = torps.stream().anyMatch(TorpedoSnapshot::alive);
		boolean openingActActive = firstUnderwaterDivePending
				|| (currentShot != null && currentShot.type == ShotType.OPENING_FLYAROUND);
		for (var s : subs) {
			int prev = prevSubHp.getOrDefault(s.id(), 1000);
			if (s.hp() < prev && s.hp() > 0) {
				pendingShots.removeIf(shot -> shot.type == ShotType.NEAR_MISS && shot.subjectId == s.id());
				enqueueShot(new Shot(ShotType.NEAR_MISS, s.id(), -1, 3.5f, 1.2f, TransitionType.HARD_CUT));
			}
			if (s.hp() <= 0 && prev > 0) {
				pendingShots.removeIf(shot -> shot.type == ShotType.NEAR_MISS && shot.subjectId == s.id());
				enqueueShot(new Shot(ShotType.SUB_DEATH, s.id(), -1, 5.5f, 2f, TransitionType.SLOW_PULLBACK));
			}
			prevSubHp.put(s.id(), s.hp());

			boolean wasPinging = prevSubPinging.getOrDefault(s.id(), false);
			if (!openingActActive && s.pingRequested() && !wasPinging && s.hp() > 0 && !anyWeaponInWater
					&& directorTime - lastPingCutTime >= 22f && subNodes.containsKey(s.id())) {
				lastPingCutTime = directorTime;
				pendingShots.removeIf(shot -> shot.type == ShotType.PING_DETECTION);
				enqueueShot(new Shot(ShotType.PING_DETECTION, s.id(), -1, 5.5f, 2.5f, TransitionType.SMOOTH_PAN));
			}
			prevSubPinging.put(s.id(), s.pingRequested());

			boolean hasLock = s.firingSolution() != null && s.firingSolution().quality() >= 0.25 && s.hp() > 0;
			boolean hadLock = prevSubSolution.getOrDefault(s.id(), false);
			float lastLockCut = lastSolutionCutTime.getOrDefault(s.id(), -100f);
			if (!openingActActive) {
				if (hasLock && !hadLock && !anyWeaponInWater && directorTime - lastLockCut >= 20f
						&& subNodes.containsKey(s.id()) && subs.size() >= 2) {
					lastSolutionCutTime.put(s.id(), directorTime);
					var sol = s.firingSolution();
					int preyId = findNearestSubExcept(subs, sol.targetX(), sol.targetY(), s.id());
					pendingReverseSubjectId = preyId;
					pendingShots.removeIf(shot -> shot.type == ShotType.IDLE_HERO && shot.subjectId == s.id());
					enqueueShot(new Shot(ShotType.IDLE_HERO, s.id(), preyId, 5.5f, 2.5f, TransitionType.SMOOTH_PAN));
				}
				prevSubSolution.put(s.id(), hasLock);
			}
		}
	}

	private void enqueueShot(Shot shot) {
		pendingShots.add(shot);
		pendingSince.put(shot, directorTime);
	}

	private void removeWeaponFollowups(int torpedoId) {
		pendingShots.removeIf(s -> ((s.type == ShotType.TORPEDO_TRACK || s.type == ShotType.TORPEDO_TERMINAL)
				&& s.subjectId == torpedoId) || (s.type == ShotType.TORPEDO_LAUNCH && s.secondaryId == torpedoId));
	}

	private void prunePendingShots(List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps) {
		Set<Integer> aliveWeapons = new HashSet<>();
		for (var t : torps) {
			if (t.alive())
				aliveWeapons.add(t.id());
		}
		pendingShots.removeIf(s -> directorTime - pendingSince.getOrDefault(s, directorTime) > switch (s.type) {
		case TORPEDO_LAUNCH -> 5f;
		case TORPEDO_TRACK -> 12f;
		case NEAR_MISS -> 4f;
		case DETONATION -> 6f;
		case SUB_DEATH -> 8f;
		default -> 40f;
		});
		pendingShots.removeIf(s -> switch (s.type) {
		case TORPEDO_LAUNCH -> !aliveWeapons.contains(s.secondaryId) || !subNodes.containsKey(s.subjectId);
		case TORPEDO_TRACK -> !aliveWeapons.contains(s.subjectId) || !torpedoNodes.containsKey(s.subjectId);
		case TORPEDO_TERMINAL -> !aliveWeapons.contains(s.subjectId) || !torpedoNodes.containsKey(s.subjectId)
				|| subs.stream().noneMatch(sub -> sub.id() == s.secondaryId && sub.hp() > 0)
				|| terminalSeparation(s) > 700f;
		case NEAR_MISS -> !subNodes.containsKey(s.subjectId)
				|| subs.stream().noneMatch(sub -> sub.id() == s.subjectId && sub.hp() > 0);
		case SUB_DEATH, PING_DETECTION -> !subNodes.containsKey(s.subjectId);
		default -> false;
		});
		pendingSince.keySet().retainAll(pendingShots);
		detonationPositions.keySet().removeIf(id -> (currentShot == null || currentShot.subjectId != id)
				&& pendingShots.stream().noneMatch(s -> s.type == ShotType.DETONATION && s.subjectId == id));
	}

	// ── Shot Evaluation ──

	private void evaluateShot(float tpf) {
		// Force switch if current shot expired
		boolean expired = currentShot != null && shotTimer > currentShot.duration;
		// Can we be preempted?
		boolean canPreempt = currentShot == null || shotTimer > currentShot.minDuration || expired;
		if (currentShot != null && currentShot.type == ShotType.CONTEXT_WIDE
				&& overviewReadableTime < OVERVIEW_READABLE_HOLD) {
			canPreempt = false;
			expired = false;
		}

		Shot urgent = pendingShots.stream().filter(this::isUrgentShot)
				.min(Comparator.comparingInt(s -> s.type.ordinal())).orElse(null);
		if (urgent != null && (currentShot == null || urgent.type.ordinal() < currentShot.type.ordinal() || expired
				|| (urgent.type == ShotType.TORPEDO_TERMINAL && currentShot.type == ShotType.TORPEDO_TERMINAL
						&& !isUrgentShot(currentShot)))) {
			pendingShots.remove(urgent);
			afterContextShot = null;
			switchToShot(urgent);
			return;
		}

		if (currentShot != null && isUnderwaterShot(currentShot.type) && currentShot.type != ShotType.DETONATION
				&& findEntityNode(currentShot.subjectId) == null) {
			expired = true;
		}

		// Terminal approach: check if the torpedo resolved (missed or gone)
		if (currentShot != null && currentShot.type == ShotType.TORPEDO_TERMINAL && !expired) {
			var torps = torpedoSnapshotsSupplier.get();
			var subs = snapshotsSupplier.get();
			boolean torpGone = torps.stream().noneMatch(t -> t.id() == currentShot.subjectId && t.alive());
			boolean targetGone = subs.stream().noneMatch(s -> s.id() == currentShot.secondaryId && s.hp() > 0);

			if (torpGone || targetGone) {
				// Torpedo detonated, died, or target destroyed: hold 1.5s then move on
				if (shotTimer > currentShot.minDuration + 1.5f)
					expired = true;
			} else {
				// Track closing distance to detect a miss (torpedo receding)
				Node torpNode = torpedoNodes.get(currentShot.subjectId);
				Node targetNode = subNodes.get(currentShot.secondaryId);
				if (torpNode != null && targetNode != null) {
					float dist = torpNode.getLocalTranslation().distance(targetNode.getLocalTranslation());
					terminalClosestDist = Math.min(terminalClosestDist, dist);
					if (dist > terminalPrevDist && dist > terminalClosestDist + 5f) {
						terminalRecedingTime += tpf;
					} else {
						terminalRecedingTime = 0;
					}
					terminalPrevDist = dist;
					// Clear miss: receding for 3+ seconds after closest approach
					if (terminalRecedingTime > 3f && dist > terminalClosestDist + 100) {
						expired = true;
					}
				}
			}
		}

		// Tactical coverage has its own clock, independent of how busy the event queue is.
		// Only the few seconds around a real impact may delay an overdue overview.
		if (overviewAge >= OVERVIEW_INTERVAL && currentShot != null && currentShot.type != ShotType.CONTEXT_WIDE
				&& (expired || !isUrgentShot(currentShot)) && subNodes.size() >= 2) {
			afterContextShot = null;
			startOverview();
			return;
		}

		if (!pendingShots.isEmpty() && (canPreempt || expired)) {
			Shot next = pendingShots.peek();
			boolean targetLockPreemptsIdle = next.type == ShotType.IDLE_HERO && next.secondaryId >= 0
					&& currentShot != null
					&& (currentShot.type == ShotType.IDLE_ORBIT || currentShot.type == ShotType.IDLE_FLY_BY
							|| (currentShot.type == ShotType.IDLE_HERO && currentShot.secondaryId < 0));
			if (currentShot == null || next.type.ordinal() < currentShot.type.ordinal() || targetLockPreemptsIdle
					|| expired) {
				afterContextShot = null;
				switchToShot(pendingShots.poll());
				return;
			}
		}

		if (expired) {
			// If an overhead shot just finished with a queued follow-up,
			// transition with a slow descent back into the water
			if (afterContextShot != null
					&& (currentShot.type == ShotType.CONTEXT_WIDE || currentShot.type == ShotType.IDLE_ESTABLISHING
							|| currentShot.type == ShotType.OPENING_FLYAROUND)) {
				var next = afterContextShot;
				afterContextShot = null;
				switchToShot(new Shot(next.type, next.subjectId, next.secondaryId, next.duration, next.minDuration,
						TransitionType.SLOW_DESCENT));
			} else {
				switchToIdleShot();
			}
		}
	}

	private boolean isUrgentShot(Shot shot) {
		return shot.type == ShotType.DETONATION || shot.type == ShotType.SUB_DEATH
				|| (shot.type == ShotType.TORPEDO_TERMINAL && terminalSeparation(shot) < IMMINENT_APPROACH_RANGE);
	}

	private float terminalSeparation(Shot shot) {
		Node weapon = torpedoNodes.get(shot.subjectId);
		Node target = subNodes.get(shot.secondaryId);
		return weapon != null && target != null ? weapon.getLocalTranslation().distance(target.getLocalTranslation())
				: Float.MAX_VALUE;
	}

	private void startOverview() {
		nextIdlePhase = IdlePhase.CLOSE_UNDERWATER;
		float arrival = TransitionType.SLOW_PULLBACK.duration;
		int primarySub = currentShot != null && subNodes.containsKey(currentShot.subjectId) ? currentShot.subjectId
				: snapshotsSupplier.get().stream().filter(s -> subNodes.containsKey(s.id()))
						.mapToInt(SubmarineSnapshot::id).findFirst().orElse(-1);
		switchToShot(new Shot(ShotType.CONTEXT_WIDE, primarySub, -1, arrival + OVERVIEW_READABLE_HOLD + 1f,
				arrival + OVERVIEW_READABLE_HOLD, TransitionType.SLOW_PULLBACK));
	}

	private void switchToShot(Shot shot) {
		// If leaving an overhead shot, force a slow descent transition
		// so the camera glides back into the water smoothly.
		boolean leavingOverhead = currentShot != null && (currentShot.type == ShotType.IDLE_ESTABLISHING
				|| currentShot.type == ShotType.CONTEXT_WIDE || currentShot.type == ShotType.OPENING_FLYAROUND
				|| currentShot.type == ShotType.AERIAL || currentShot.type == ShotType.OUTRO);
		if (leavingOverhead && shot.transition != TransitionType.HARD_CUT
				&& shot.transition != TransitionType.SLOW_DESCENT) {
			shot = new Shot(shot.type, shot.subjectId, shot.secondaryId, shot.duration, shot.minDuration,
					TransitionType.SLOW_DESCENT);
		}
		// Hold above the surface only while the water still has to fade back in
		descentHoldTimer = (leavingOverhead && isUnderwaterShot(shot.type) && waterOpacity < 0.99f)
				? DESCENT_HOLD_DURATION : 0f;

		// Capture the actual camera position from last frame as the transition start
		fromPos.set(lastCamPos);
		fromLookAt.set(lastCamLookAt);
		transitionFromAbove = fromPos.y > 10f;

		// Track whether overhead shots are entered from above or below
		if (shot.type == ShotType.CONTEXT_WIDE || shot.type == ShotType.IDLE_ESTABLISHING) {
			overviewEnteredFromAbove = fromPos.y > 100f;
		}

		currentShot = shot;
		shotTimer = 0;
		transitionTimer = shot.transition.duration;
		if (scripted && shot.transition == TransitionType.SLOW_DESCENT && fromPos.y > 0f && fromPos.y < 60f)
			transitionTimer = Math.min(transitionTimer, 2.1f);
		transitionDuration = transitionTimer;
		overviewReadableTime = 0;
		// Save the lead-in before its timers count down, so the beauty pass starts after arrival.
		closePassDelay = transitionTimer + descentHoldTimer;
		boolean divingFromSurface = (leavingOverhead && shot.transition != TransitionType.HARD_CUT)
				|| shot.transition == TransitionType.SLOW_DESCENT;
		selectShotIntent(shot, divingFromSurface);
		if (shot.type == ShotType.IDLE_ORBIT || shot.type == ShotType.IDLE_HERO || shot.type == ShotType.IDLE_FLY_BY
				|| shot.type == ShotType.TORPEDO_TRACK || shot.type == ShotType.TORPEDO_LAUNCH
				|| shot.type == ShotType.TORPEDO_CHASE || shot.type == ShotType.TORPEDO_POV
				|| shot.type == ShotType.SONAR_WIDE || shot.type == ShotType.PING_DETECTION
				|| shot.type == ShotType.NEAR_MISS)
			closeOrbitSide = pickOrbitSide(shot.type, shot.subjectId);

		// Compute tangent at transition start. For overhead shots (looking
		// straight down), use a horizontal tangent so the spline glides
		// laterally instead of arcing down and back up.
		boolean fromOverhead = fromPos.y > 10f; // above water = overhead
		if (fromOverhead) {
			Vector3f horiz = new Vector3f(fromLookAt.x - fromPos.x, 0, fromLookAt.z - fromPos.z);
			if (horiz.lengthSquared() > 0.01f)
				horiz.normalizeLocal();
			else
				horiz.set(0, 0, -1);
			fromTangent.set(horiz);
		} else {
			Vector3f lookDir = new Vector3f(fromLookAt).subtractLocal(fromPos);
			float lookDist = lookDir.length();
			if (lookDist > 0.1f)
				lookDir.divideLocal(lookDist);
			else
				lookDir.set(0, 0, -1);
			fromTangent.set(lookDir);
		}

		// Reset shot-specific state
		if (shot.type == ShotType.IDLE_FLY_BY) {
			pickFlyByStation(shot.subjectId);
		}
		if (shot.type == ShotType.DETONATION) {
			Vector3f position = detonationPositions.get(shot.subjectId);
			if (position != null)
				detonationPos.set(position);
			detonationPullback = 0;
		}
		if (shot.type == ShotType.TORPEDO_LAUNCH) {
			launchPassed = false;
			launchFollowTime = 0;
		}
		if (shot.type == ShotType.TORPEDO_TERMINAL) {
			terminalClosestDist = Float.MAX_VALUE;
			terminalPrevDist = Float.MAX_VALUE;
			terminalRecedingTime = 0;
			Node torpedo = torpedoNodes.get(shot.subjectId);
			Node target = subNodes.get(shot.secondaryId);
			if (torpedo != null && target != null) {
				Vector3f center = torpedo.getLocalTranslation().add(target.getLocalTranslation()).multLocal(0.5f);
				terminalSide.set(lastCamPos).subtractLocal(center).setY(0);
				if (terminalSide.lengthSquared() < 0.01f)
					terminalSide.set(1, 0, 0);
				terminalSide.normalizeLocal();
			}
		}
	}

	private void switchToIdleShot() {
		if (idleEntityIds.isEmpty())
			return;
		// Shot / reverse-shot continuity: after showing a hunter locking onto its target, cut
		// across the 180-degree battle line to the hunted submarine before returning to overview.
		if (pendingReverseSubjectId >= 0 && subNodes.containsKey(pendingReverseSubjectId)) {
			int preyId = pendingReverseSubjectId;
			pendingReverseSubjectId = -1;
			int idx = idleEntityIds.indexOf(preyId);
			if (idx >= 0)
				lastIdleEntityIndex = idx;
			nextIdlePhase = IdlePhase.WIDE_OVERVIEW;
			switchToShot(makeCloseShot(preyId));
			return;
		}
		pendingReverseSubjectId = -1;
		if (nextIdlePhase == IdlePhase.WIDE_OVERVIEW && subNodes.size() >= 2) {
			startOverview();
			return;
		}
		lastIdleEntityIndex = (lastIdleEntityIndex + 1) % idleEntityIds.size();
		nextIdlePhase = nextIdlePhase == IdlePhase.CLOSE_UNDERWATER ? IdlePhase.CLOSE_ALTERNATE
				: IdlePhase.WIDE_OVERVIEW;
		switchToShot(makeCloseShot(idleEntityIds.get(lastIdleEntityIndex)));
	}

	private Shot makeFirstDiveShot(int entityId) {
		if (isTorpedoEntity(entityId))
			return makeCloseShot(entityId);
		// Diving underwater onto the first submarine: give a generous 9.5 s pass so the camera can
		// swoop beneath its keel and orbit upward toward Snell's window and the sun.
		return new Shot(ShotType.IDLE_ORBIT, entityId, -1, 9.5f, 3f, TransitionType.SLOW_DESCENT);
	}

	private Shot makeCloseShot(int entityId) {
		boolean isTorp = isTorpedoEntity(entityId);
		if (isTorp) {
			float duration = 5f + rng.nextFloat() * 3f;
			return new Shot(ShotType.IDLE_ORBIT, entityId, -1, duration, 2f, TransitionType.SMOOTH_PAN);
		}
		// Narrative pacing: unhurried lyrical passes during silent exploration, tightening into
		// taut, urgent cuts as the submarines close range, lock contacts, or trade blows.
		float tension = narrativeTension(entityId);
		float baseDuration = FastMath.interpolateLinear(tension, 9.8f, 6.0f);
		float duration = baseDuration + rng.nextFloat() * FastMath.interpolateLinear(tension, 2.8f, 1.8f);
		ShotType type = chooseIntentionalCloseShotType(entityId);
		int secondary = (type == ShotType.IDLE_HERO && hasTargetLockOrCloseContact(entityId))
				? findOpponentSubId(entityId) : -1;
		return new Shot(type, entityId, secondary, duration, 2f, TransitionType.SMOOTH_PAN);
	}

	OrbitIntent currentOrbitIntent() {
		return orbitIntent;
	}

	HeroIntent currentHeroIntent() {
		return heroIntent;
	}

	FlyByIntent currentFlyByIntent() {
		return flyByIntent;
	}

	// ── Camera Computation ──

	private void computeShot(
		float tpf, List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps, Vector3f outPos, Vector3f outLookAt) {

		switch (currentShot.type) {
		case DETONATION -> computeDetonation(tpf, outPos, outLookAt);
		case SUB_DEATH -> computeSubDeath(tpf, subs, outPos, outLookAt);
		case TORPEDO_TERMINAL -> computeTorpedoTerminal(tpf, subs, torps, outPos, outLookAt);
		case NEAR_MISS -> computeDamagedReaction(subs, outPos, outLookAt);
		case TORPEDO_LAUNCH -> computeLaunch(tpf, subs, torps, outPos, outLookAt);
		case TORPEDO_TRACK -> computeCloseOrbit(subs, outPos, outLookAt);
		case PING_DETECTION -> computeSonarWide(subs, outPos, outLookAt);
		case OPENING_FLYAROUND -> computeOpeningFlyaround(tpf, outPos, outLookAt);
		case CONTEXT_WIDE -> computeContextWide(tpf, subs, torps, outPos, outLookAt);
		case IDLE_ORBIT -> computeCloseOrbit(subs, outPos, outLookAt);
		case IDLE_HERO -> computeHeroPass(subs, outPos, outLookAt);
		case IDLE_FLY_BY -> computeIdleFlyBy(tpf, subs, outPos, outLookAt);
		case IDLE_ESTABLISHING -> computeIdleEstablishing(subs, outPos, outLookAt);
		case AERIAL -> computeAerial(outPos, outLookAt);
		case SCENIC -> computeScenicPass(subs, outPos, outLookAt);
		case TORPEDO_CHASE -> computeTorpedoChase(subs, torps, outPos, outLookAt, false);
		case TORPEDO_POV -> computeTorpedoChase(subs, torps, outPos, outLookAt, true);
		case SONAR_WIDE -> computeSonarWide(subs, outPos, outLookAt);
		case OUTRO -> computeOutro(outPos, outLookAt);
		}
		if (isUnderwaterShot(currentShot.type))
			keepOutOfHulls(outPos);
	}

	/**
	 * Moves a camera position that ended up inside a hull (a weapon leaving its tube passes right
	 * through the launcher's bow) out to just beyond the hull's envelope.
	 */
	private void keepOutOfHulls(Vector3f position) {
		for (Node node : subNodes.values()) {
			Vector3f local = node.getLocalRotation().inverse().mult(position.subtract(node.getLocalTranslation()));
			// Model axes: x beam, y length, z height; a little roomier than the hull itself
			float nx = local.x / 9f, ny = local.y / 44f, nz = local.z / 11f;
			float d = nx * nx + ny * ny + nz * nz;
			if (d >= 1f)
				continue;
			if (d < 1e-4f)
				local.set(9f, 0, 0);
			else
				local.multLocal(1f / FastMath.sqrt(d));
			position.set(node.getLocalRotation().mult(local)).addLocal(node.getLocalTranslation());
		}
	}

	/**
	 * A low flight over the water towards an island: from high behind the focus point, the camera
	 * glides down and forward until it skims the surface right above the focus, with the island
	 * growing ahead. Ends looking down at the water ahead, ready to dive.
	 */
	private void computeAerial(Vector3f outPos, Vector3f outLookAt) {
		float progress = FastMath.clamp(shotTimer / currentShot.duration, 0f, 1f);
		float eased = progress * progress * (3f - 2f * progress);
		float islandRange = Math.max(600f, cueFocus.distance(new Vector3f(cueBackdrop.x, 0, cueBackdrop.z)));
		// A slow lateral sweep gives the island some parallax against the horizon
		float sweep = FastMath.DEG_TO_RAD * (14f - 22f * eased);
		Vector3f path = new Vector3f(aerialPath.x * FastMath.cos(sweep) - aerialPath.z * FastMath.sin(sweep), 0,
				aerialPath.x * FastMath.sin(sweep) + aerialPath.z * FastMath.cos(sweep));
		float behind = 950f - 985f * eased; // ends 35 m past the focus
		outPos.set(cueFocus.x - path.x * behind, 320f - 304f * eased, cueFocus.z - path.z * behind);
		// Aim at the island's flank, then tip down towards the water ahead
		float islandAim = Math.max(20f, cueBackdrop.y * 0.35f);
		Vector3f island = new Vector3f(cueBackdrop.x, islandAim, cueBackdrop.z);
		Vector3f water = new Vector3f(cueFocus.x + aerialPath.x * Math.min(islandRange * 0.22f, 150f), -35f,
				cueFocus.z + aerialPath.z * Math.min(islandRange * 0.22f, 150f));
		float tip = FastMath.clamp((progress - 0.62f) / 0.38f, 0f, 1f);
		tip = tip * tip * (3f - 2f * tip);
		outLookAt.set(island).interpolateLocal(water, tip);
	}

	/**
	 * The reverse of the aerial: from just above the water over the focus (where the fight ended),
	 * the camera rises and pulls back, turning to take in the island and the horizon.
	 */
	private void computeOutro(Vector3f outPos, Vector3f outLookAt) {
		float progress = FastMath.clamp(shotTimer / currentShot.duration, 0f, 1f);
		float eased = progress * progress * (3f - 2f * progress);
		float back = 450f + 550f * eased;
		outPos.set(cueFocus.x - aerialPath.x * back, 55f + 210f * eased, cueFocus.z - aerialPath.z * back);
		Vector3f water = new Vector3f(cueFocus.x + aerialPath.x * 300f, 0f, cueFocus.z + aerialPath.z * 300f);
		Vector3f island = new Vector3f(cueBackdrop.x, Math.max(20f, cueBackdrop.y * 0.35f), cueBackdrop.z);
		outLookAt.set(water).interpolateLocal(island, Math.min(1f, 0.35f + eased * 1.2f));
	}

	/**
	 * The submarine passing in front of a cliff or ridge: the camera stands off on the open side,
	 * low, so the terrain feature fills the background, and drifts along as the hull slides by.
	 */
	private void computeScenicPass(List<SubmarineSnapshot> subs, Vector3f outPos, Vector3f outLookAt) {
		Node node = findEntityNode(currentShot.subjectId);
		if (node == null) {
			computeCloseOrbit(subs, outPos, outLookAt);
			return;
		}
		float progress = passProgress();
		Vector3f pos = node.getLocalTranslation();
		// From the hull towards the feature (backdrop is its position)
		Vector3f feature = cueBackdrop.subtract(pos).setY(0);
		if (feature.lengthSquared() < 1f)
			feature.set(node.getLocalRotation().mult(Vector3f.UNIT_X)).setY(0);
		feature.normalizeLocal();
		Vector3f forward = node.getLocalRotation().mult(new Vector3f(0, -1, 0)).setY(0);
		if (forward.lengthSquared() < 0.01f)
			forward.set(0, 0, -1);
		forward.normalizeLocal();
		float sunlit = sunlitSubmergence(pos, false);
		outPos.set(pos).addLocal(feature.mult(-95f)).addLocal(forward.mult(55f - 110f * progress));
		outPos.y += FastMath.interpolateLinear(sunlit, 6f, -6f) + 12f * progress;
		outLookAt.set(pos).addLocal(feature.mult(25f));
		outLookAt.y += FastMath.interpolateLinear(sunlit, 3f, 5.5f);
		frameCloseEntity(subs, outPos, outLookAt, currentShot.subjectId);
	}

	/**
	 * Standing well off a submarine as it pings, so the pulse can be seen swelling out from the
	 * hull (best in slow motion). The camera orbits, in film time when that is known, so it keeps
	 * moving while the pulse is slowed, and the parallax shows the sphere's depth. From shallow
	 * water it also descends as it goes round: it starts a little above the submarine, looking down
	 * across it, and ends a little below, looking up across it as the top of the sphere spreads
	 * over the surface as a circle. From deep water, where the pulse would not reach the surface in
	 * time, it stays above, looking down across the submarine.
	 */
	private void computeSonarWide(List<SubmarineSnapshot> subs, Vector3f outPos, Vector3f outLookAt) {
		Node node = findEntityNode(currentShot.subjectId);
		if (node == null) {
			computeCloseOrbit(subs, outPos, outLookAt);
			return;
		}
		Vector3f side = node.getLocalRotation().mult(Vector3f.UNIT_X).multLocal(closeOrbitSide);
		float progress = filmProgress >= 0 ? filmProgress : passProgress();
		float angle = FastMath.atan2(side.x, side.z) + (progress - 0.5f) * SONAR_ORBIT * closeOrbitSide;
		Vector3f pos = node.getLocalTranslation();
		float tilt = sonarSurfaceTilt(-pos.y);
		// From shallow water: from 20 degrees above, looking down across the hull, to 8 below, looking up
		float shallowElevation = FastMath.interpolateLinear(progress, 20f, -8f);
		float shallowLook = FastMath.interpolateLinear(progress, -14f, 28f);
		float elevation = FastMath.DEG_TO_RAD * FastMath.interpolateLinear(tilt, 26f, shallowElevation);
		float distance = FastMath.interpolateLinear(tilt, 150f, 190f);
		outLookAt.set(pos.x, pos.y + FastMath.interpolateLinear(tilt, -25f, shallowLook), pos.z);
		outPos.set(pos.x + distance * FastMath.cos(elevation) * FastMath.sin(angle),
				pos.y + distance * FastMath.sin(elevation),
				pos.z + distance * FastMath.cos(elevation) * FastMath.cos(angle));
	}

	/**
	 * How far the sonar shot turns up towards the surface for a pulse sent from {@code depth}
	 * metres, 0..1: fully where the wavefront breaks the surface early in a slow-motion shot, not
	 * at all where it would not get there before the shot ends.
	 */
	static float sonarSurfaceTilt(float depth) {
		return FastMath.clamp((600f - depth) / 150f, 0f, 1f);
	}

	/**
	 * Riding behind a torpedo: just above and beside its tail, looking past the weapon towards its
	 * target, so the run and what it is closing on share the frame.
	 */
	private void computeTorpedoChase(
		List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps, Vector3f outPos, Vector3f outLookAt, boolean pov) {
		Node weapon = torpedoNodes.get(currentShot.subjectId);
		TorpedoSnapshot snap = null;
		for (var t : torps)
			if (t.id() == currentShot.subjectId)
				snap = t;
		if (weapon == null || snap == null) {
			Node target = subNodes.get(currentShot.secondaryId);
			if (target != null && currentShot.secondaryId >= 0) {
				// The torpedo is gone; hold on its target
				outLookAt.set(target.getLocalTranslation());
				outPos.set(lastCamPos);
			} else {
				outPos.set(lastCamPos);
				outLookAt.set(lastCamLookAt);
			}
			return;
		}
		float heading = (float) snap.pose().heading(), pitch = (float) snap.pose().pitch();
		Vector3f forward = new Vector3f(FastMath.sin(heading) * FastMath.cos(pitch), FastMath.sin(pitch),
				-FastMath.cos(heading) * FastMath.cos(pitch));
		Vector3f side = new Vector3f(-forward.z, 0, forward.x);
		if (side.lengthSquared() < 1e-4f)
			side.set(1, 0, 0);
		side.normalizeLocal().multLocal(closeOrbitSide);
		Vector3f pos = weapon.getLocalTranslation();
		float progress = passProgress();
		Node target = subNodes.get(currentShot.secondaryId);
		if (pov && target != null) {
			// Over the weapon's shoulder, looking at what it is about to hit: the weapon large in the
			// foreground, the target growing behind it
			Vector3f toTarget = target.getLocalTranslation().subtract(pos);
			Vector3f back = toTarget.lengthSquared() > 1f ? toTarget.normalize() : forward;
			outPos.set(pos).addLocal(back.mult(-11f)).addLocal(side.mult(3.2f));
			outPos.y += 2.2f;
			outLookAt.set(pos).interpolateLocal(target.getLocalTranslation(), 0.7f);
			return;
		}
		outPos.set(pos).addLocal(forward.mult(-16f + 4f * progress)).addLocal(side.mult(4.5f));
		outPos.y += 2.5f;
		Vector3f ahead = pos.add(forward.mult(45f));
		if (target != null && target.getLocalTranslation().distance(pos) < 900f)
			ahead.interpolateLocal(target.getLocalTranslation(), 0.25f);
		outLookAt.set(ahead);
	}

	private float initialOpeningAngle(int firstId) {
		if (hasSunDirection) {
			// Start half a turn before the down-sun bearing so a full 2*PI lap ends on the down-sun
			// side of the first submarine, ready to dive through the glowing sun-in-waves path.
			return FastMath.atan2(sunDirection.x, sunDirection.z);
		}
		Node first = findEntityNode(firstId);
		if (first != null) {
			Vector3f p = first.getLocalTranslation();
			if (p.x * p.x + p.z * p.z > 1f)
				return FastMath.atan2(p.x, p.z);
		}
		return 0f;
	}

	private void computeOpeningFlyaround(float tpf, Vector3f outPos, Vector3f outLookAt) {
		// Camera circles the battle area looking toward center, then spirals inward toward the
		// water surface right above the first submarine so the dive plunges seamlessly beneath it.
		float arenaRadius = 5000f;
		float duration = currentShot.duration;

		openingAngle += (FastMath.TWO_PI / duration) * tpf;

		float progress = Math.min(shotTimer / duration, 1f);
		float eased = progress * progress * (3f - 2f * progress);

		Node first = findEntityNode(currentShot.subjectId);
		float targetX = first != null ? first.getLocalTranslation().x : 0f;
		float targetZ = first != null ? first.getLocalTranslation().z : 0f;
		float focusPull = FastMath.clamp((progress - 0.25f) / 0.75f, 0f, 1f);
		focusPull = focusPull * focusPull * (3f - 2f * focusPull);

		float anchorX = targetX * focusPull;
		float anchorZ = targetZ * focusPull;

		float startHeight = 1500f;
		float endHeight = 9f;
		float height = startHeight + (endHeight - startHeight) * eased;

		float endRadius = first != null ? 210f : 4200f;
		float radius = FastMath.interpolateLinear(focusPull, arenaRadius - 800f * eased, endRadius);

		outPos.set(anchorX + radius * FastMath.sin(openingAngle), height,
				anchorZ + radius * FastMath.cos(openingAngle));

		float lookY = -50f * (1f - eased);
		outLookAt.set(anchorX, lookY, anchorZ);
	}

	private void computeDetonation(float tpf, Vector3f outPos, Vector3f outLookAt) {
		// Slow orbit around the detonation point, pulling back gradually.
		// Picks a camera position with terrain LOS to the blast.
		detonationPullback += tpf * 25f;
		idleOrbitAngle += 0.5f * tpf; // slow dramatic orbit
		float dist = 80f + detonationPullback;
		float elev = 20f + detonationPullback * 0.4f; // rise slightly

		// Try the orbit position; if terrain blocks LOS, try higher
		for (int attempt = 0; attempt < 4; attempt++) {
			float camX = detonationPos.x + dist * FastMath.sin(idleOrbitAngle);
			float camY = detonationPos.y + elev;
			float camZ = detonationPos.z + dist * FastMath.cos(idleOrbitAngle);

			if (terrain != null) {
				// Check terrain height at camera position
				float floor = (float) terrain.elevationAt(camX, -camZ);
				if (camY < floor + 15f) {
					// Camera is inside terrain, go higher
					elev += 30f;
					continue;
				}
				// Simple LOS check: sample midpoint between camera and blast
				float midX = (camX + detonationPos.x) * 0.5f;
				float midZ = (camZ + detonationPos.z) * 0.5f;
				float midFloor = (float) terrain.elevationAt(midX, -midZ);
				float midCamY = (camY + detonationPos.y) * 0.5f;
				if (midCamY < midFloor + 10f) {
					// Terrain in the way, go higher
					elev += 30f;
					continue;
				}
			}
			outPos.set(camX, camY, camZ);
			outLookAt.set(detonationPos);
			return;
		}
		// Fallback: just go high above
		outPos.set(detonationPos.x + dist * FastMath.sin(idleOrbitAngle), detonationPos.y + elev + 50f,
				detonationPos.z + dist * FastMath.cos(idleOrbitAngle));
		outLookAt.set(detonationPos);
	}

	private void computeSubDeath(float tpf, List<SubmarineSnapshot> subs, Vector3f outPos, Vector3f outLookAt) {
		// Slow orbit around the dying sub
		Node node = subNodes.get(currentShot.subjectId);
		if (node == null) {
			computeIdleEstablishing(subs, outPos, outLookAt);
			return;
		}

		Vector3f subPos = node.getLocalTranslation();
		float orbitRate = 0.12f * orbitSweepSign; // rad/s
		idleOrbitAngle += orbitRate * tpf;
		float progress = passProgress();
		float dist = 85f + 40f * progress;
		// In sunlit water with clearance below the wreck, watch from slightly below looking up
		// as oil, air belches, and sunbeams rise toward the surface while the hull sinks away.
		boolean lowUpward = canLookUpIntoSun(subPos) && subPos.y > -155f;
		float elevDeg = lowUpward ? (-18f + 12f * progress) : 20f;
		float elev = FastMath.DEG_TO_RAD * elevDeg;

		outPos.set(subPos.x + dist * FastMath.cos(elev) * FastMath.sin(idleOrbitAngle),
				subPos.y + dist * FastMath.sin(elev),
				subPos.z + dist * FastMath.cos(elev) * FastMath.cos(idleOrbitAngle));
		outLookAt.set(subPos.x, subPos.y + (lowUpward ? 6f * (1f - progress) : 0f), subPos.z);
		frameEntities(subs, outPos, outLookAt, currentShot.subjectId);
	}

	private void computeTorpedoTerminal(
		float tpf, List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps, Vector3f outPos, Vector3f outLookAt) {
		Node weapon = torpedoNodes.get(currentShot.subjectId);
		Node target = subNodes.get(currentShot.secondaryId);
		if (weapon == null || target == null) {
			computeCloseOrbit(subs, outPos, outLookAt);
			return;
		}
		Vector3f weaponPos = weapon.getLocalTranslation();
		Vector3f targetPos = target.getLocalTranslation();
		if (scripted) {
			// Incoming: over the target's shoulder towards the weapon closing on it, the hull large in
			// the foreground and the torpedo's wake running at it
			Vector3f threat = weaponPos.subtract(targetPos).setY(0);
			if (threat.lengthSquared() < 1f)
				threat.set(0, 0, -1);
			threat.normalizeLocal();
			Vector3f across = new Vector3f(-threat.z, 0, threat.x).multLocal(closeOrbitSide);
			float progress = passProgress();
			outPos.set(targetPos).addLocal(threat.mult(-48f + 10f * progress)).addLocal(across.mult(30f));
			outPos.y += 14f;
			outLookAt.set(targetPos).interpolateLocal(weaponPos, 0.55f);
			return;
		}
		outLookAt.set(weaponPos).addLocal(targetPos).multLocal(0.5f);

		// Stay on the same side of the action axis, including after a missed pass.
		// A restrained arc keeps the weapon's direction and its target readable.
		Vector3f axis = targetPos.subtract(weaponPos).setY(0);
		if (axis.lengthSquared() > 1f) {
			Vector3f desiredSide = new Vector3f(-axis.z, 0, axis.x).normalizeLocal();
			if (desiredSide.dot(terminalSide) < 0)
				desiredSide.negateLocal();
			terminalSide.interpolateLocal(desiredSide, 1f - FastMath.exp(-tpf * 2f)).normalizeLocal();
		}
		float progress = passProgress();
		float arc = (progress - 0.5f) * FastMath.DEG_TO_RAD * 28f;
		Vector3f along = new Vector3f(terminalSide.z, 0, -terminalSide.x);
		Vector3f offset = terminalSide.mult(FastMath.cos(arc)).addLocal(along.mult(FastMath.sin(arc)));
		float range = Math.max(80f, weaponPos.distance(targetPos) * 0.6f + 45f);
		outPos.set(outLookAt).addLocal(offset.mult(range));
		outPos.y += 12f + 12f * progress;
		frameEntities(subs, outPos, outLookAt, currentShot.subjectId, currentShot.secondaryId);
	}

	private void computeLaunch(
		float tpf, List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps, Vector3f outPos, Vector3f outLookAt) {
		Node launcher = subNodes.get(currentShot.subjectId);
		if (launcher == null) {
			computeCloseOrbit(subs, outPos, outLookAt);
			return;
		}
		Vector3f forward = launcher.getLocalRotation().mult(new Vector3f(0, -1, 0));
		Vector3f side = launcher.getLocalRotation().mult(Vector3f.UNIT_X).multLocal(closeOrbitSide);
		// Both scripted showreels and live autonomous direction use the intimate bow-tube reveal:
		// waiting ahead of the tube doors as the torpedo slides out, roars past the lens, and swings
		// into a close follow pass.
		computeLaunchAndFollow(tpf, launcher, forward, side, torps, outPos, outLookAt);
	}

	private void computeDamagedReaction(List<SubmarineSnapshot> subs, Vector3f outPos, Vector3f outLookAt) {
		Node node = subNodes.get(currentShot.subjectId);
		if (node == null) {
			computeChaseShot(subs, outPos, outLookAt, 150f, 30f);
			return;
		}
		float progress = passProgress();
		boolean surfaceShip = isSurfaceShip(currentShot.subjectId);
		float scale = surfaceShip ? 2f : 1f;
		Vector3f pos = node.getLocalTranslation();
		Vector3f forward = node.getLocalRotation().mult(new Vector3f(0, -1, 0));
		Vector3f side = node.getLocalRotation().mult(Vector3f.UNIT_X).multLocal(closeOrbitSide);
		// Tight low-to-high stern-quarter reaction pass framing rudder/plane throw and wake turbulence.
		outLookAt.set(pos).addLocal(forward.mult(4f * scale));
		outLookAt.y += 2.5f * scale;
		outPos.set(pos).addLocal(forward.mult((-44f + 22f * progress) * scale)).addLocal(side.mult(52f * scale));
		outPos.y += FastMath.interpolateLinear(progress, -10f, 8f) * scale;
		frameCloseEntity(subs, outPos, outLookAt, currentShot.subjectId);
	}

	/** Bow tip, along the hull from the model's origin. */
	private static final float BOW = 33f;
	/**
	 * Where the launch camera waits: this far ahead of the bow, and this far off the torpedoes'
	 * path.
	 */
	private static final float LAUNCH_AHEAD = 20f, LAUNCH_OFF = 11f;
	/**
	 * Seconds over which the camera takes up the torpedo's speed, and over which it swings round
	 * it.
	 */
	private static final float FOLLOW_EASE = 1.2f, FOLLOW_ORBIT = 3.4f;
	/** How far round a pinging submarine the sonar shot orbits, in radians (about 110 degrees). */
	private static final float SONAR_ORBIT = 1.9f;

	/**
	 * One continuous launch shot: the camera waits just off the torpedo's path ahead of the bow,
	 * looking back at the tube doors; the weapon slides out and comes at the camera, and as it
	 * glides past, the camera takes up its speed and swings slowly round it, from its beam past its
	 * nose, close enough to read its markings.
	 */
	private void computeLaunchAndFollow(
		float tpf, Node launcher, Vector3f forward, Vector3f side, List<TorpedoSnapshot> torps, Vector3f outPos,
		Vector3f outLookAt) {
		Vector3f origin = launcher.getLocalTranslation();
		Vector3f bowTip = origin.add(forward.mult(BOW));
		Vector3f anchor = bowTip.add(forward.mult(LAUNCH_AHEAD)).addLocal(side.mult(LAUNCH_OFF));
		anchor.y -= 1.5f;
		Vector3f look = bowTip.add(forward.mult(-3f));
		look.y -= 0.5f;

		Node weapon = torpedoNodes.get(currentShot.secondaryId);
		TorpedoSnapshot snap = null;
		for (var t : torps)
			if (t.id() == currentShot.secondaryId && t.alive())
				snap = t;
		if (weapon == null || snap == null) {
			if (launchPassed) { // the torpedo is gone; hold the last framing
				outPos.set(lastCamPos);
				outLookAt.set(lastCamLookAt);
			} else {
				outPos.set(anchor);
				outLookAt.set(look);
			}
			return;
		}
		Vector3f weaponPos = weapon.getLocalTranslation();
		float along = forward.dot(weaponPos.subtract(origin));
		// Turn from the tube doors to the weapon as it leaves them
		float emerged = FastMath.clamp((along - BOW) / 14f, 0f, 1f);
		look.interpolateLocal(weaponPos, emerged * emerged * (3f - 2f * emerged));
		if (!launchPassed && along > BOW + LAUNCH_AHEAD - 2f)
			launchPassed = true;
		if (!launchPassed) {
			outPos.set(anchor);
			outLookAt.set(look);
			return;
		}

		launchFollowTime += tpf;
		float heading = (float) snap.pose().heading();
		Vector3f ahead = new Vector3f(FastMath.sin(heading), 0, -FastMath.cos(heading));
		Vector3f beam = new Vector3f(-ahead.z, 0, ahead.x);
		if (beam.dot(side) < 0)
			beam.negateLocal(); // start on the side the camera waited on
		float progress = FastMath.clamp(launchFollowTime / FOLLOW_ORBIT, 0f, 1f);
		float eased = progress * progress * (3f - 2f * progress);
		// 90 degrees is the beam, 180 dead ahead: from where it passed, round past the nose
		float around = FastMath.DEG_TO_RAD * (90f + 105f * eased);
		float sunlitTorp = FastMath.clamp((weaponPos.y + 245f) / 110f, 0f, 1f);
		float baseElev = FastMath.interpolateLinear(sunlitTorp, 5f + 13f * FastMath.sin(FastMath.PI * progress),
				-6f + 13f * eased);
		float elevation = FastMath.DEG_TO_RAD * baseElev;
		float distance = 9f - 1.5f * FastMath.sin(FastMath.PI * progress);
		Vector3f orbit = ahead.mult(-FastMath.cos(around)).addLocal(beam.mult(FastMath.sin(around)))
				.multLocal(distance * FastMath.cos(elevation));
		orbit.y = distance * FastMath.sin(elevation);
		orbit.addLocal(weaponPos);
		float take = FastMath.clamp(launchFollowTime / FOLLOW_EASE, 0f, 1f);
		take = take * take * (3f - 2f * take);
		outPos.set(anchor).interpolateLocal(orbit, take);
		outLookAt.set(look).interpolateLocal(weaponPos.add(ahead.mult(0.6f)), take);
	}

	private void computeChaseShot(
		List<SubmarineSnapshot> subs, Vector3f outPos, Vector3f outLookAt, float asternDist, float aboveHeight) {
		Node node = subNodes.get(currentShot.subjectId);
		if (node == null) {
			// Might be a torpedo ID that got used for launch shot
			node = torpedoNodes.get(currentShot.subjectId);
		}
		if (node == null) {
			outPos.set(0, 100, 0);
			outLookAt.set(0, 0, 0);
			return;
		}

		Vector3f pos = node.getLocalTranslation();

		// Find heading from snapshot
		float heading = 0;
		for (var s : subs) {
			if (s.id() == currentShot.subjectId) {
				heading = (float) s.pose().heading();
				break;
			}
		}

		float fwdX = FastMath.sin(heading);
		float fwdZ = -FastMath.cos(heading);

		outPos.set(pos.x - fwdX * asternDist, pos.y + aboveHeight, pos.z - fwdZ * asternDist);
		outLookAt.set(pos);
	}

	private void computeContextWide(
		float tpf, List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps, Vector3f outPos, Vector3f outLookAt) {
		Vector3f center = new Vector3f();
		float minX = Float.MAX_VALUE, maxX = -Float.MAX_VALUE;
		float minZ = Float.MAX_VALUE, maxZ = -Float.MAX_VALUE;
		List<Integer> framedIds = new ArrayList<>();
		for (var sub : subs) {
			Node node = subNodes.get(sub.id());
			if (node == null)
				continue;
			Vector3f position = node.getLocalTranslation();
			center.addLocal(position);
			minX = Math.min(minX, position.x);
			maxX = Math.max(maxX, position.x);
			minZ = Math.min(minZ, position.z);
			maxZ = Math.max(maxZ, position.z);
			framedIds.add(sub.id());
		}
		if (framedIds.isEmpty()) {
			outPos.set(0, 300, 0);
			outLookAt.set(0, 0, 0);
			return;
		}
		center.divideLocal(framedIds.size());
		if (!centroidInitialized) {
			smoothedCentroid.set(center);
			centroidInitialized = true;
		} else {
			smoothedCentroid.interpolateLocal(center, 1f - FastMath.exp(-tpf * 1.5f));
		}

		// Include weapons crossing the battle, but don't let distant misses pull
		// the framing away from the two submarines that establish its geography.
		for (var torpedo : torps) {
			Node node = torpedoNodes.get(torpedo.id());
			if (!torpedo.alive() || node == null)
				continue;
			Vector3f position = node.getLocalTranslation();
			if (position.x >= minX - 100 && position.x <= maxX + 100 && position.z >= minZ - 100
					&& position.z <= maxZ + 100)
				framedIds.add(torpedo.id());
		}
		outLookAt.set(smoothedCentroid);
		Vector3f direction = new Vector3f(0, 1, 0.18f).normalizeLocal();
		float minimumRange = Math.max(400f, (280f - outLookAt.y) / direction.y);
		outPos.set(outLookAt).addLocal(direction.mult(minimumRange));
		frameEntities(subs, outPos, outLookAt, framedIds.stream().mapToInt(Integer::intValue).toArray());
		float pullback = 1f + 0.08f * passProgress();
		outPos.subtractLocal(outLookAt).multLocal(pullback).addLocal(outLookAt);
	}

	private void computeCloseOrbit(List<SubmarineSnapshot> subs, Vector3f outPos, Vector3f outLookAt) {
		Node node = findEntityNode(currentShot.subjectId);
		if (node == null) {
			outPos.set(0, 200, 0);
			outLookAt.set(0, 0, 0);
			return;
		}

		boolean isTorp = isTorpedoEntity(currentShot.subjectId);
		// A full push-in / pull-back after the transition, even on a short torpedo shot.
		float passDuration = Math.max(currentShot.duration - closePassDelay, 0.1f);
		float progress = passProgress();
		float pushIn = 0.5f - 0.5f * FastMath.cos(FastMath.TWO_PI * progress);
		boolean surfaceShip = subs.stream().anyMatch(s -> s.id() == currentShot.subjectId && s.surfaceLocked());
		float scale = surfaceShip ? 2f : 1f;
		Vector3f pos = node.getLocalTranslation();

		Vector3f side = node.getLocalRotation().mult(Vector3f.UNIT_X).multLocal(closeOrbitSide);
		float beamAngle = FastMath.atan2(side.x, side.z);
		OrbitIntent intent = isTorp ? OrbitIntent.BEAM_READABLE : orbitIntent;

		float nearRange;
		float farRange;
		float angle;
		float elevDeg;
		float lookOffsetY;

		switch (intent) {
		case UNDER_KEEL_SUN_ORBIT -> {
			// Swoop beneath the hull on the down-sun side looking steeply up into Snell's window,
			// the refracted sun, rolling ocean waves, and volumetric godrays, then rise onto the
			// sunlit flank where wave caustics dance along the hull.
			nearRange = 52f;
			farRange = 76f;
			float centerAngle = downSunOrbitCenterAngle(beamAngle);
			angle = centerAngle + (progress - 0.5f) * 1.28f * orbitSweepSign;
			float clearanceFactor = FastMath.clamp((keelClearance(pos) - 18f) / 16f, 0f, 1f);
			float peakUnderElev = FastMath.interpolateLinear(clearanceFactor, -27f, -39f);
			if (progress < 0.42f) {
				float t1 = progress / 0.42f;
				t1 = t1 * t1 * (3f - 2f * t1);
				elevDeg = FastMath.interpolateLinear(t1, -19f, peakUnderElev);
				lookOffsetY = FastMath.interpolateLinear(t1, 7.5f, 14.0f) * scale;
			} else {
				float t2 = (progress - 0.42f) / 0.58f;
				t2 = t2 * t2 * (3f - 2f * t2);
				elevDeg = FastMath.interpolateLinear(t2, peakUnderElev, 11f);
				lookOffsetY = FastMath.interpolateLinear(t2, 14.0f, 2.0f) * scale;
			}
		}
		case DORSAL_CAUSTICS_ARC -> {
			// High dorsal sweep showcasing prismatic wave caustics dancing along the curved deck
			// (and nearby sandy seafloor when cruising over a shoal or shelf).
			nearRange = 50f;
			farRange = 82f;
			angle = beamAngle + (progress - 0.5f) * 1.28f * orbitSweepSign;
			elevDeg = FastMath.interpolateLinear(progress, 26f, 10f);
			lookOffsetY = 1.0f * scale;
		}
		case STERN_WAKE_SPIRAL -> {
			// Start off the stern quarter framing the spinning propeller and sunlit cavitation
			// bubble wake, then spiral forward and upward toward the beam.
			nearRange = 54f;
			farRange = 80f;
			Vector3f aft = node.getLocalRotation().mult(Vector3f.UNIT_Y);
			float sternQuarterAngle = FastMath.atan2(aft.x * 0.65f + side.x * 0.76f, aft.z * 0.65f + side.z * 0.76f);
			angle = FastMath.interpolateLinear(progress, sternQuarterAngle, beamAngle + 0.22f * orbitSweepSign);
			elevDeg = FastMath.interpolateLinear(progress, -11f, 15f);
			lookOffsetY = FastMath.interpolateLinear(progress, 3.5f, 2.0f) * scale;
		}
		case BEAM_READABLE -> {
			nearRange = isTorp ? 9f : 55f;
			farRange = isTorp ? 16f : 82f;
			float orbitRate = isTorp ? 0.25f : 0.15f;
			angle = beamAngle + (progress - 0.5f) * passDuration * orbitRate * orbitSweepSign;
			elevDeg = 6f + 16f * progress;
			lookOffsetY = isTorp ? 0f : 2f;
		}
		default -> throw new IllegalStateException("Unexpected orbit intent: " + intent);
		}

		float dist = (farRange + (nearRange - farRange) * pushIn) * scale;
		float elev = FastMath.DEG_TO_RAD * elevDeg;
		outLookAt.set(pos.x, pos.y + lookOffsetY, pos.z);
		outPos.set(outLookAt.x + dist * FastMath.cos(elev) * FastMath.sin(angle),
				outLookAt.y + dist * FastMath.sin(elev), outLookAt.z + dist * FastMath.cos(elev) * FastMath.cos(angle));
		frameCloseEntity(subs, outPos, outLookAt, currentShot.subjectId);
	}

	private void computeHeroPass(List<SubmarineSnapshot> subs, Vector3f outPos, Vector3f outLookAt) {
		Node node = findEntityNode(currentShot.subjectId);
		if (node == null) {
			computeCloseOrbit(subs, outPos, outLookAt);
			return;
		}
		float progress = passProgress();
		float eased = progress * progress * (3f - 2f * progress);
		boolean surfaceShip = subs.stream().anyMatch(s -> s.id() == currentShot.subjectId && s.surfaceLocked());
		float scale = surfaceShip ? 2f : 1f;
		Vector3f pos = node.getLocalTranslation();
		float sunlit = sunlitSubmergence(pos, surfaceShip);
		Vector3f forward = node.getLocalRotation().mult(new Vector3f(0, -1, 0));
		Vector3f side = node.getLocalRotation().mult(Vector3f.UNIT_X).multLocal(closeOrbitSide);

		switch (heroIntent) {
		case DESCENT_SNELL_SILHOUETTE -> {
			// Post-dive reveal: scoop deep beneath the bow quarter on the down-sun side looking
			// steeply up through the submarine silhouette into Snell's window and radial godrays,
			// then arc upward onto the sunlit flank so hull markings and deck caustics read clearly.
			outLookAt.set(pos).addLocal(forward.mult((5f - 3f * eased) * scale));
			outLookAt.y += FastMath.interpolateLinear(eased, 13.0f, 3.0f) * scale;
			float along = FastMath.interpolateLinear(eased, 44f, -26f) * scale;
			float across = (52f + 6f * eased - 10f * FastMath.sin(FastMath.PI * progress)) * scale;
			float vert = FastMath.interpolateLinear(eased, -33f, 6f) * scale;
			outPos.set(pos).addLocal(forward.mult(along)).addLocal(side.mult(across));
			outPos.y += vert;
		}
		case KEEL_TO_SAIL_ASCENT -> {
			// Dramatic vertical crane abeam the conning tower: starts well below the keel looking up
			// into scissoring sunbeams and rises past eye level over the deck.
			outLookAt.set(pos).addLocal(forward.mult((10f - 14f * eased) * scale));
			outLookAt.y += FastMath.interpolateLinear(eased, 8.0f, 2.0f) * scale;
			float along = FastMath.interpolateLinear(eased, 34f, -22f) * scale;
			float across = (58f - 8f * FastMath.sin(FastMath.PI * progress)) * scale;
			float vert = FastMath.interpolateLinear(eased, -24f, 14f) * scale;
			outPos.set(pos).addLocal(forward.mult(along)).addLocal(side.mult(across));
			outPos.y += vert;
		}
		case WAKE_OVERTAKE -> {
			// Stern-to-bow pursuit pass starting low beside the sunlit propeller cavitation wake
			// and overtaking forward along the flank.
			outLookAt.set(pos).addLocal(forward.mult((-8f + 16f * eased) * scale));
			outLookAt.y += FastMath.interpolateLinear(eased, 3.5f, 2.5f) * scale;
			float along = FastMath.interpolateLinear(eased, -58f, 34f) * scale;
			float across = (56f - 10f * FastMath.sin(FastMath.PI * progress)) * scale;
			float vert = FastMath.interpolateLinear(eased, -9f, 9f) * scale;
			outPos.set(pos).addLocal(forward.mult(along)).addLocal(side.mult(across));
			outPos.y += vert;
		}
		case HUNTER_EYELINE -> {
			// Tight over-the-shoulder stalking shot: tucks close astern and just off the hunter's
			// conning tower, foreshortening the 73m hull like a spear aimed downrange toward the prey.
			Vector3f targetDir = resolveHunterTargetBearing(currentShot.subjectId, currentShot.secondaryId, pos,
					forward);
			Vector3f sightAxis = forward.mult(0.76f).addLocal(targetDir.mult(0.24f));
			if (sightAxis.lengthSquared() < 1e-4f)
				sightAxis.set(forward);
			else
				sightAxis.normalizeLocal();
			// Choose the shoulder that opens toward the target's bearing when turning onto lock.
			Vector3f rightVec = node.getLocalRotation().mult(Vector3f.UNIT_X);
			float targetSide = rightVec.dot(targetDir);
			float shoulderSign = Math.abs(targetSide) > 0.18f ? Math.signum(targetSide) : closeOrbitSide;
			Vector3f shoulderVec = rightVec.mult(shoulderSign);
			outLookAt.set(pos).addLocal(sightAxis.mult((22f + 8f * eased) * scale));
			outLookAt.y += 4.5f * scale;
			float astern = FastMath.interpolateLinear(eased, -54f, -43f) * scale;
			float shoulder = FastMath.interpolateLinear(eased, 16f, 12.5f) * scale;
			float height = FastMath.interpolateLinear(eased, 9.0f, 11.5f) * scale;
			outPos.set(pos).addLocal(forward.mult(astern)).addLocal(shoulderVec.mult(shoulder));
			outPos.y += height;
		}
		case SUNLIT_BOW_QUARTER -> {
			outLookAt.set(pos).addLocal(forward.mult(6f));
			outLookAt.y += FastMath.interpolateLinear(sunlit, 2f, 6.5f - 4.0f * eased);
			float startY = FastMath.interpolateLinear(sunlit, 6f, -13f);
			float endY = FastMath.interpolateLinear(sunlit, 24f, 8f);
			outPos.set(pos).addLocal(forward.mult((70f - 95f * eased) * scale))
					.addLocal(side.mult((64f - 12f * FastMath.sin(FastMath.PI * progress)) * scale));
			outPos.y += FastMath.interpolateLinear(eased, startY, endY) * scale;
		}
		}
		frameCloseEntity(subs, outPos, outLookAt, currentShot.subjectId);
	}

	private void computeIdleFlyBy(float tpf, List<SubmarineSnapshot> subs, Vector3f outPos, Vector3f outLookAt) {
		Node node = findEntityNode(currentShot.subjectId);
		if (node == null) {
			computeCloseOrbit(subs, outPos, outLookAt);
			return;
		}
		float progress = passProgress();
		Vector3f subPos = node.getLocalTranslation();
		switch (flyByIntent) {
		case UNDER_KEEL_OVERHEAD_PASS -> {
			// Stationed deep below the submarine's track looking up into Snell's window as the
			// 73m hull glides overhead through the sunbeams, trailing sunlit cavitation bubbles.
			outPos.set(flyByStation).addLocal(flyByDirection.mult(10f * progress));
			outPos.y += 4f * progress;
			outLookAt.set(subPos.x, subPos.y + 7.5f, subPos.z);
		}
		case SEABED_RIDGE_SKIM -> {
			// Low seafloor-skimming dolly watching the hull glide past above caustics-lit sand/rock.
			outPos.set(flyByStation).addLocal(flyByDirection.mult(22f * progress));
			outPos.y += 5f * progress;
			outLookAt.set(subPos.x, subPos.y + 3.0f, subPos.z);
		}
		case CLOSE_BEAM_GRAZE -> {
			outPos.set(flyByStation).addLocal(flyByDirection.mult(16f * progress));
			outPos.y += 10f * progress;
			outLookAt.set(subPos.x, subPos.y + 2f, subPos.z);
		}
		}
		frameEntities(subs, outPos, outLookAt, currentShot.subjectId);
	}

	private void computeIdleEstablishing(List<SubmarineSnapshot> subs, Vector3f outPos, Vector3f outLookAt) {
		Node node = findEntityNode(currentShot.subjectId);
		if (node == null) {
			outPos.set(0, 200, 500);
			outLookAt.set(0, 0, 0);
			return;
		}

		Vector3f subPos = node.getLocalTranslation();
		// Close top-down with dynamic altitude.
		// From below: rise from 100m to 180m (pulling up from underwater).
		// From above: descend from 180m to 100m (zooming in from overview).
		float progress = Math.min(shotTimer / currentShot.duration, 1f);
		float height;
		if (overviewEnteredFromAbove) {
			height = 180f - 80f * progress;
		} else {
			height = 100f + 80f * progress;
		}
		float southOffset = 50f;
		outPos.set(subPos.x, height, subPos.z + southOffset);
		outLookAt.set(subPos);
	}

	// ── Helpers & Intentional Shot Selection ──

	private boolean canLookUpIntoSun(Vector3f pos) {
		if (pos.y < -165f)
			return false;
		if (hasSunDirection && sunDirection.y > -0.06f)
			return false;
		if (terrain == null)
			return true;
		float centerClearance = keelClearance(pos);
		if (centerClearance >= 22f)
			return true;
		if (centerClearance < 14f)
			return false;
		// On a canyon wall or coastal shelf, one flank often opens into deep water even when the
		// seabed directly beneath the keel is only 14-21 m down.
		float bestFlankClearance = centerClearance;
		for (int dir = 0; dir < 4; dir++) {
			float ox = (dir == 0 ? 58f : dir == 1 ? -58f : 0f);
			float oz = (dir == 2 ? 58f : dir == 3 ? -58f : 0f);
			float flankFloor = (float) terrain.elevationAt(pos.x + ox, -(pos.z + oz));
			bestFlankClearance = Math.max(bestFlankClearance, pos.y - flankFloor);
		}
		return bestFlankClearance >= 24f;
	}

	private float keelClearance(Vector3f pos) {
		if (terrain == null)
			return 500f;
		return pos.y - (float) terrain.elevationAt(pos.x, -pos.z);
	}

	private float subjectThrottle(int entityId) {
		for (var s : snapshotsSupplier.get()) {
			if (s.id() == entityId)
				return (float) Math.abs(s.throttle());
		}
		return 0.5f;
	}

	private boolean isSurfaceShip(int entityId) {
		for (var s : snapshotsSupplier.get()) {
			if (s.id() == entityId)
				return s.surfaceLocked();
		}
		return false;
	}

	private int findOpponentSubId(int subjectId) {
		Node self = subNodes.get(subjectId);
		if (self == null)
			return -1;
		Vector3f p = self.getLocalTranslation();
		return findNearestSubExcept(snapshotsSupplier.get(), p.x, -p.z, subjectId);
	}

	private boolean hasTargetLockOrCloseContact(int entityId) {
		for (var s : snapshotsSupplier.get()) {
			if (s.id() != entityId)
				continue;
			if (s.firingSolution() != null && s.firingSolution().quality() >= 0.25)
				return true;
			if (s.contactEstimates() != null
					&& s.contactEstimates().stream().anyMatch(c -> c.confidence() >= 0.48 && c.contactAlive() >= 0.4))
				return true;
		}
		Node self = subNodes.get(entityId);
		if (self != null) {
			for (var entry : subNodes.entrySet()) {
				if (entry.getKey() != entityId
						&& entry.getValue().getLocalTranslation().distance(self.getLocalTranslation()) < 1150f)
					return true;
			}
		}
		return false;
	}

	private float narrativeTension(int entityId) {
		float tension = 0f;
		if (!torpedoNodes.isEmpty())
			tension = Math.max(tension, 0.85f);
		Node self = subNodes.get(entityId);
		if (self != null) {
			float closestEnemy = Float.MAX_VALUE;
			for (var entry : subNodes.entrySet()) {
				if (entry.getKey() != entityId)
					closestEnemy = Math.min(closestEnemy,
							entry.getValue().getLocalTranslation().distance(self.getLocalTranslation()));
			}
			if (closestEnemy < Float.MAX_VALUE)
				tension = Math.max(tension, FastMath.clamp((2200f - closestEnemy) / 1600f, 0f, 0.85f));
		}
		for (var s : snapshotsSupplier.get()) {
			if (s.id() != entityId)
				continue;
			if (s.hp() < 1000 && s.hp() > 0)
				tension = Math.max(tension, 0.75f);
			if (s.firingSolution() != null && s.firingSolution().quality() >= 0.25)
				tension = Math.max(tension, 0.80f);
			else if (s.contactEstimates() != null) {
				double bestConf = s.contactEstimates().stream().mapToDouble(c -> c.confidence()).max().orElse(0.0);
				tension = Math.max(tension, (float) bestConf * 0.65f);
			}
		}
		return FastMath.clamp(tension, 0f, 1f);
	}

	private Vector3f resolveHunterTargetBearing(int subjectId, int secondaryId, Vector3f pos, Vector3f fallbackFwd) {
		if (secondaryId >= 0) {
			Node targetNode = findEntityNode(secondaryId);
			if (targetNode != null) {
				Vector3f toPrey = targetNode.getLocalTranslation().subtract(pos).setY(0f);
				if (toPrey.lengthSquared() > 1f)
					return toPrey.normalizeLocal();
			}
		}
		for (var s : snapshotsSupplier.get()) {
			if (s.id() != subjectId)
				continue;
			if (s.firingSolution() != null) {
				Vector3f toSol = new Vector3f((float) s.firingSolution().targetX() - pos.x, 0f,
						(float) -s.firingSolution().targetY() - pos.z);
				if (toSol.lengthSquared() > 1f)
					return toSol.normalizeLocal();
			}
			if (s.contactEstimates() != null) {
				var best = s.contactEstimates().stream()
						.max(Comparator.comparingDouble(se.hirt.searobots.api.ContactEstimate::confidence))
						.orElse(null);
				if (best != null && best.confidence() >= 0.25) {
					Vector3f toContact = new Vector3f((float) best.x() - pos.x, 0f, (float) -best.y() - pos.z);
					if (toContact.lengthSquared() > 1f)
						return toContact.normalizeLocal();
				}
			}
		}
		int opponentId = findOpponentSubId(subjectId);
		if (opponentId >= 0 && subNodes.containsKey(opponentId)) {
			Vector3f toOpp = subNodes.get(opponentId).getLocalTranslation().subtract(pos).setY(0f);
			if (toOpp.lengthSquared() > 1f)
				return toOpp.normalizeLocal();
		}
		Vector3f horizFwd = new Vector3f(fallbackFwd.x, 0f, fallbackFwd.z);
		return horizFwd.lengthSquared() > 1e-4f ? horizFwd.normalizeLocal() : new Vector3f(0f, 0f, -1f);
	}

	/**
	 * Canonical perpendicular normal to the battle axis between the two primary submarines. Keeping
	 * the camera on the positive side of this 180-degree stage line makes opposing submarines cross
	 * the screen in opposite directions so the viewer intuitively reads their convergence.
	 */
	Vector3f battleStageNormalXZ() {
		if (subNodes.size() < 2)
			return null;
		int idA = Integer.MAX_VALUE;
		int idB = Integer.MAX_VALUE;
		for (int id : subNodes.keySet()) {
			if (id < idA) {
				idB = idA;
				idA = id;
			} else if (id < idB) {
				idB = id;
			}
		}
		if (idB == Integer.MAX_VALUE)
			return null;
		Vector3f posA = subNodes.get(idA).getLocalTranslation();
		Vector3f posB = subNodes.get(idB).getLocalTranslation();
		Vector3f axis = new Vector3f(posB.x - posA.x, 0f, posB.z - posA.z);
		if (axis.lengthSquared() < 1f)
			return null;
		axis.normalizeLocal();
		Vector3f normal = new Vector3f(-axis.z, 0f, axis.x);
		// Orient the stage camera side so sunlight cross-backlights the stage when sun is present.
		if (hasSunDirection && normal.x * sunDirection.x + normal.z * sunDirection.z < 0f) {
			normal.negateLocal();
		}
		return normal;
	}

	private ShotType chooseIntentionalCloseShotType(int entityId) {
		Node node = findEntityNode(entityId);
		Vector3f pos = node != null ? node.getLocalTranslation() : new Vector3f(0f, -40f, 0f);
		float depth = Math.max(0f, -pos.y);
		float clearance = keelClearance(pos);
		float throttle = subjectThrottle(entityId);

		float orbitScore = 1.05f + rng.nextFloat() * 0.28f;
		float heroScore = 1.05f + rng.nextFloat() * 0.28f;
		float flyByScore = 0.92f + rng.nextFloat() * 0.28f;

		if (canLookUpIntoSun(pos) && depth < 145f) {
			orbitScore += 0.28f;
			flyByScore += 0.16f;
			if (sunlitOrbitAge >= SUNLIT_ORBIT_INTERVAL)
				orbitScore += 0.85f;
		}
		if (clearance < 42f) {
			// Shallow shelf or ridge: favor fly-by skim or dorsal caustic arc.
			flyByScore += 0.25f;
			orbitScore += 0.15f;
		}
		if (hasTargetLockOrCloseContact(entityId)) {
			heroScore += 0.34f;
		}
		if (throttle > 0.65f) {
			heroScore += 0.24f;
			flyByScore += 0.16f;
		}

		// Penalize repeating the exact shot type that just ran.
		if (currentShot != null) {
			if (currentShot.type == ShotType.IDLE_ORBIT)
				orbitScore -= 0.65f;
			else if (currentShot.type == ShotType.IDLE_HERO)
				heroScore -= 0.65f;
			else if (currentShot.type == ShotType.IDLE_FLY_BY)
				flyByScore -= 0.65f;
		}

		if (orbitScore >= heroScore && orbitScore >= flyByScore)
			return ShotType.IDLE_ORBIT;
		return heroScore >= flyByScore ? ShotType.IDLE_HERO : ShotType.IDLE_FLY_BY;
	}

	private void selectShotIntent(Shot shot, boolean divingFromSurface) {
		// Alternate orbital sweep direction on successive passes so camera motion stays fresh,
		// with slight controlled variation.
		orbitSweepSign = (recentShotSignatures.size() % 2 == 0) ? 1f : -1f;
		if (rng.nextFloat() < 0.25f)
			orbitSweepSign = -orbitSweepSign;

		if (shot.type != ShotType.IDLE_ORBIT && shot.type != ShotType.IDLE_HERO && shot.type != ShotType.IDLE_FLY_BY) {
			return;
		}
		if (isTorpedoEntity(shot.subjectId)) {
			orbitIntent = OrbitIntent.BEAM_READABLE;
			return;
		}

		Node node = findEntityNode(shot.subjectId);
		Vector3f pos = node != null ? node.getLocalTranslation() : new Vector3f(0f, -40f, 0f);
		boolean surfaceShip = isSurfaceShip(shot.subjectId);
		float depth = Math.max(0f, -pos.y);
		float clearance = keelClearance(pos);
		float throttle = subjectThrottle(shot.subjectId);
		boolean canLookUp = !surfaceShip && canLookUpIntoSun(pos);
		boolean firstDive = firstUnderwaterDivePending;
		if (isUnderwaterShot(shot.type))
			firstUnderwaterDivePending = false;

		if (shot.type == ShotType.IDLE_ORBIT) {
			boolean dueForSunlitOrbit = sunlitOrbitAge >= SUNLIT_ORBIT_INTERVAL;
			if ((scripted || firstDive || divingFromSurface || dueForSunlitOrbit) && canLookUp
					&& !wasRecentlyUsed("ORBIT:UNDER_KEEL_SUN_ORBIT")) {
				orbitIntent = OrbitIntent.UNDER_KEEL_SUN_ORBIT;
			} else if (scripted && depth < 65f && !wasRecentlyUsed("ORBIT:DORSAL_CAUSTICS_ARC")) {
				orbitIntent = OrbitIntent.DORSAL_CAUSTICS_ARC;
			} else {
				orbitIntent = pickBestIntent(OrbitIntent.values(), intent -> switch (intent) {
				case UNDER_KEEL_SUN_ORBIT -> !canLookUp ? -10f
						: 1.38f * FastMath.clamp((155f - depth) / 95f, 0.45f, 1f) + (divingFromSurface ? 0.45f : 0f);
				case DORSAL_CAUSTICS_ARC ->
					surfaceShip ? 1.15f : (depth < 65f ? 1.32f : 0.45f) + (clearance < 36f ? 0.55f : 0f);
				case STERN_WAKE_SPIRAL -> (throttle > 0.55f ? 1.12f : 0.62f) + (depth > 110f ? 0.28f : 0f);
				case BEAM_READABLE -> 1.05f;
				}, "ORBIT:");
			}
			if (orbitIntent == OrbitIntent.UNDER_KEEL_SUN_ORBIT)
				sunlitOrbitAge = 0f;
			recordSignature("ORBIT:" + orbitIntent.name());
		} else if (shot.type == ShotType.IDLE_HERO) {
			boolean explicitTargetLock = shot.secondaryId >= 0 && !divingFromSurface;
			if (explicitTargetLock && !wasRecentlyUsed("HERO:HUNTER_EYELINE")) {
				heroIntent = HeroIntent.HUNTER_EYELINE;
			} else if ((firstDive || divingFromSurface) && canLookUp
					&& !wasRecentlyUsed("HERO:DESCENT_SNELL_SILHOUETTE")) {
				heroIntent = HeroIntent.DESCENT_SNELL_SILHOUETTE;
			} else {
				boolean stalking = explicitTargetLock || hasTargetLockOrCloseContact(shot.subjectId);
				heroIntent = pickBestIntent(HeroIntent.values(), intent -> switch (intent) {
				case DESCENT_SNELL_SILHOUETTE -> !canLookUp ? -10f
						: (divingFromSurface ? 1.55f : 0.95f) * FastMath.clamp((140f - depth) / 100f, 0.25f, 1f);
				case HUNTER_EYELINE -> stalking ? 1.42f : 0.35f;
				case KEEL_TO_SAIL_ASCENT -> (!surfaceShip && clearance >= 32f && depth < 165f) ? 1.18f : -5f;
				case WAKE_OVERTAKE -> (throttle > 0.50f ? 1.20f : 0.65f) + (depth > 90f ? 0.35f : 0f);
				case SUNLIT_BOW_QUARTER -> 1.05f;
				}, "HERO:");
			}
			if (heroIntent == HeroIntent.DESCENT_SNELL_SILHOUETTE)
				sunlitOrbitAge = 0f;
			recordSignature("HERO:" + heroIntent.name());
		} else if (shot.type == ShotType.IDLE_FLY_BY) {
			flyByIntent = pickBestIntent(FlyByIntent.values(), intent -> switch (intent) {
			case UNDER_KEEL_OVERHEAD_PASS -> (!canLookUp || depth > 125f) ? -10f : 1.32f;
			case SEABED_RIDGE_SKIM -> (!surfaceShip && clearance >= 14f && clearance < 52f) ? 1.38f : -5f;
			case CLOSE_BEAM_GRAZE -> 1.05f;
			}, "FLYBY:");
			if (flyByIntent == FlyByIntent.UNDER_KEEL_OVERHEAD_PASS)
				sunlitOrbitAge = 0f;
			recordSignature("FLYBY:" + flyByIntent.name());
		}
	}

	private <E extends Enum<E>> E pickBestIntent(
		E[] candidates, java.util.function.ToDoubleFunction<E> scorer, String prefix) {
		E best = candidates[0];
		double bestScore = Double.NEGATIVE_INFINITY;
		for (E candidate : candidates) {
			String key = prefix + candidate.name();
			double score = scorer.applyAsDouble(candidate) + rng.nextDouble() * 0.26;
			int age = signatureRecencyPenalty(key);
			if (age == 0)
				score -= 1.65;
			else if (age == 1)
				score -= 0.95;
			else if (age == 2)
				score -= 0.45;
			if (score > bestScore) {
				bestScore = score;
				best = candidate;
			}
		}
		return best;
	}

	private boolean wasRecentlyUsed(String signature) {
		return recentShotSignatures.contains(signature);
	}

	private int signatureRecencyPenalty(String signature) {
		int idx = 0;
		for (String recent : recentShotSignatures) {
			if (recent.equals(signature))
				return idx;
			idx++;
		}
		return -1;
	}

	private void recordSignature(String signature) {
		recentShotSignatures.addFirst(signature);
		while (recentShotSignatures.size() > 3)
			recentShotSignatures.removeLast();
	}

	private float downSunOrbitCenterAngle(float fallbackBeamAngle) {
		if (!hasSunDirection)
			return fallbackBeamAngle;
		float downSunX = sunDirection.x;
		float downSunZ = sunDirection.z;
		if (downSunX * downSunX + downSunZ * downSunZ < 1e-4f)
			return fallbackBeamAngle;
		float rawDownSun = FastMath.atan2(downSunX, downSunZ);
		// Blend 65% toward the exact down-sun azimuth and 35% toward the hull beam so we see both
		// the submarine's profile/sail silhouette AND Snell's window + sun overhead!
		float diff = rawDownSun - fallbackBeamAngle;
		while (diff > FastMath.PI)
			diff -= FastMath.TWO_PI;
		while (diff < -FastMath.PI)
			diff += FastMath.TWO_PI;
		return fallbackBeamAngle + diff * 0.65f;
	}

	private float sunlitSubmergence(Vector3f pos, boolean surfaceShip) {
		if (surfaceShip)
			return 0f;
		float sunlit = FastMath.clamp((pos.y + 245f) / 115f, 0f, 1f) * FastMath.clamp((-pos.y - 14f) / 16f, 0f, 1f);
		if (sunlit > 0f && terrain != null) {
			float floor = (float) terrain.elevationAt(pos.x, -pos.z);
			sunlit *= FastMath.clamp((pos.y - floor - 18f) / 16f, 0f, 1f);
		}
		return sunlit;
	}

	private boolean prefersDownSunBacklight(ShotType type) {
		return (type == ShotType.IDLE_ORBIT && orbitIntent == OrbitIntent.UNDER_KEEL_SUN_ORBIT)
				|| (type == ShotType.IDLE_HERO && (heroIntent == HeroIntent.DESCENT_SNELL_SILHOUETTE
						|| heroIntent == HeroIntent.KEEL_TO_SAIL_ASCENT))
				|| (type == ShotType.IDLE_FLY_BY && flyByIntent == FlyByIntent.UNDER_KEEL_OVERHEAD_PASS);
	}

	private float pickOrbitSide(ShotType type, int subjectId) {
		boolean randomChoice = rng.nextBoolean();
		Node node = findEntityNode(subjectId);
		if (node == null)
			return randomChoice ? 1f : -1f;
		Vector3f stageNormal = battleStageNormalXZ();
		boolean useSun = hasSunDirection && node.getLocalTranslation().y >= -255f;
		Vector3f towardSunXZ = useSun ? new Vector3f(-sunDirection.x, 0f, -sunDirection.z) : null;
		if (towardSunXZ != null && towardSunXZ.lengthSquared() < 1e-4f)
			towardSunXZ = null;
		if (towardSunXZ != null)
			towardSunXZ.normalizeLocal();
		if (towardSunXZ == null && stageNormal == null)
			return randomChoice ? 1f : -1f;

		Vector3f pos = node.getLocalTranslation();
		Vector3f right = node.getLocalRotation().mult(Vector3f.UNIT_X).setY(0f);
		Vector3f forward = node.getLocalRotation().mult(new Vector3f(0f, -1f, 0f)).setY(0f);
		if (right.lengthSquared() < 1e-4f)
			right.set(1f, 0f, 0f);
		else
			right.normalizeLocal();
		if (forward.lengthSquared() < 1e-4f)
			forward.set(0f, 0f, -1f);
		else
			forward.normalizeLocal();

		float scorePos = scoreCameraSide(type, pos, forward, right, 1f, towardSunXZ, stageNormal);
		float scoreNeg = scoreCameraSide(type, pos, forward, right, -1f, towardSunXZ, stageNormal);
		if (Math.abs(scorePos - scoreNeg) < 0.08f)
			return randomChoice ? 1f : -1f;
		return scorePos >= scoreNeg ? 1f : -1f;
	}

	private float scoreCameraSide(
		ShotType type, Vector3f pos, Vector3f forward, Vector3f right, float sideSign, Vector3f towardSunXZ,
		Vector3f stageNormal) {
		Vector3f camOffset = new Vector3f(right).multLocal(sideSign);
		if (type == ShotType.IDLE_HERO || type == ShotType.TORPEDO_LAUNCH)
			camOffset.multLocal(0.68f).addLocal(forward.mult(0.73f));
		if (camOffset.lengthSquared() > 1e-4f)
			camOffset.normalizeLocal();
		float score = 0f;
		if (towardSunXZ != null) {
			// Under-keel Snell's-window shots sit on the down-sun side (viewXZ aligned ~0.82 with
			// towardSunXZ) so the sun & refracted sky blaze directly above the hull; standard hull
			// passes favor ~55 deg three-quarter cross-backlighting.
			Vector3f viewXZ = camOffset.negate();
			float targetAlignment = prefersDownSunBacklight(type) ? 0.82f : 0.55f;
			score -= Math.abs(viewXZ.dot(towardSunXZ) - targetAlignment);
		}
		// 180-degree stage rule: favor keeping the camera on the shared side of the battle axis so
		// opposing submarines travel in opposite screen directions as converging adversaries.
		if (stageNormal != null && !prefersDownSunBacklight(type)) {
			score += 0.52f * right.mult(sideSign).dot(stageNormal);
		}
		if (terrain != null) {
			float camX = pos.x + camOffset.x * 68f;
			float camZ = pos.z + camOffset.z * 68f;
			float floor = (float) terrain.elevationAt(camX, -camZ);
			float neededDepthBelowSub = prefersDownSunBacklight(type) ? 32f : 14f;
			if (pos.y < floor + neededDepthBelowSub)
				score -= 3.0f;
		}
		return score;
	}

	private void pickFlyByStation(int entityId) {
		Node node = findEntityNode(entityId);
		if (node == null)
			return;
		Vector3f pos = node.getLocalTranslation();
		Vector3f forward = node.getLocalRotation().mult(new Vector3f(0, -1, 0));
		flyByDirection.set(node.getLocalRotation().mult(Vector3f.UNIT_X)).multLocal(closeOrbitSide);
		boolean surfaceShip = isSurfaceShip(entityId);
		float scale = surfaceShip ? 2f : 1f;

		switch (flyByIntent) {
		case UNDER_KEEL_OVERHEAD_PASS -> {
			// Stationed ahead and well below the submarine's keel so the hull glides majestically
			// overhead against Snell's window and the sunbeams.
			flyByStation.set(pos).addLocal(forward.mult(54f * scale)).addLocal(flyByDirection.mult(44f * scale));
			flyByStation.y = pos.y - 26f * scale;
		}
		case SEABED_RIDGE_SKIM -> {
			flyByStation.set(pos).addLocal(forward.mult(58f * scale)).addLocal(flyByDirection.mult(64f * scale));
			float floor = terrain != null ? (float) terrain.elevationAt(flyByStation.x, -flyByStation.z) : pos.y - 30f;
			flyByStation.y = Math.max(floor + 11f, pos.y - 14f * scale);
		}
		case CLOSE_BEAM_GRAZE -> {
			flyByStation.set(pos).addLocal(forward.mult(60f * scale)).addLocal(flyByDirection.mult(72f * scale));
			flyByStation.y = pos.y + 8f * scale;
		}
		}
	}

	private float passProgress() {
		return FastMath.clamp((shotTimer - closePassDelay) / Math.max(currentShot.duration - closePassDelay, 0.1f), 0f,
				1f);
	}

	/** Fit oriented hulls to the live lens, with room at the screen edges. */
	private void frameEntities(List<SubmarineSnapshot> subs, Vector3f position, Vector3f lookAt, int ... ids) {
		frameEntities(subs, position, lookAt, false, ids);
	}

	private void frameCloseEntity(List<SubmarineSnapshot> subs, Vector3f position, Vector3f lookAt, int id) {
		frameEntities(subs, position, lookAt, true, id);
	}

	private void frameEntities(
		List<SubmarineSnapshot> subs, Vector3f position, Vector3f lookAt, boolean close, int ... ids) {
		Vector3f offset = position.subtract(lookAt);
		float range = offset.length();
		if (range < 0.1f)
			return;
		offset.divideLocal(range);
		Vector3f forward = offset.negate();
		Vector3f up = (offset.y > 0.7f || offset.y < -0.995f) ? new Vector3f(0, 0, -1) : Vector3f.UNIT_Y;
		Vector3f right = forward.cross(up).normalizeLocal();
		up = right.cross(forward).normalizeLocal();
		float tanV = camera != null ? Math.abs(camera.getFrustumTop() / camera.getFrustumNear())
				: FastMath.tan(FastMath.DEG_TO_RAD * 22.5f);
		float tanH = camera != null ? Math.abs(camera.getFrustumRight() / camera.getFrustumNear()) : tanV * 16f / 9f;
		for (int id : ids) {
			Node node = findEntityNode(id);
			if (node == null)
				continue;
			boolean weapon = isTorpedoEntity(id);
			boolean ship = subs.stream().anyMatch(s -> s.id() == id && s.surfaceLocked());
			boolean closeSub = close && !weapon && !ship;
			float padding = closeSub ? 0.94f : 0.88f;
			float halfBeam = weapon ? 0.5f : ship ? 17f : closeSub ? 6.2f : 7f;
			float halfLength = weapon ? 3f : ship ? 85f : 42f;
			float halfHeight = weapon ? 1f : ship ? 38f : 8f;
			// Node bounds include particle emitters; use the body envelope instead.
			// Close submarine views use its asymmetric 73m hull and sail envelope,
			// so the safety margin does not push the name-reading pass back out.
			for (int corner = 0; corner < 8; corner++) {
				Vector3f point = new Vector3f((corner & 1) == 0 ? -halfBeam : halfBeam,
						closeSub ? ((corner & 2) == 0 ? -35f : 40f) : ((corner & 2) == 0 ? -halfLength : halfLength),
						closeSub ? ((corner & 4) == 0 ? -3.8f : 8.2f) : ((corner & 4) == 0 ? -halfHeight : halfHeight));
				node.getLocalRotation().mult(point, point);
				point.addLocal(node.getLocalTranslation()).subtractLocal(lookAt);
				float screenRange = Math.max(Math.abs(right.dot(point)) / (tanH * padding),
						Math.abs(up.dot(point)) / (tanV * padding));
				range = Math.max(range, offset.dot(point) + screenRange);
			}
		}
		position.set(lookAt).addLocal(offset.mult(range));
	}

	private boolean isUnderwaterShot(ShotType type) {
		return switch (type) {
		case IDLE_ORBIT, IDLE_HERO, IDLE_FLY_BY, TORPEDO_TRACK, TORPEDO_LAUNCH, TORPEDO_TERMINAL, NEAR_MISS,
				PING_DETECTION, SUB_DEATH, DETONATION, SCENIC, TORPEDO_CHASE, TORPEDO_POV, SONAR_WIDE ->
			true;
		case OPENING_FLYAROUND, CONTEXT_WIDE, IDLE_ESTABLISHING, AERIAL, OUTRO -> false;
		};
	}

	private Node findEntityNode(int id) {
		Node node = subNodes.get(id);
		if (node == null)
			node = torpedoNodes.get(id);
		return node;
	}

	private int findNearestSub(List<SubmarineSnapshot> subs, double x, double y) {
		int best = subs.isEmpty() ? 0 : subs.getFirst().id();
		double bestDist = Double.MAX_VALUE;
		for (var s : subs) {
			var p = s.pose().position();
			double dx = p.x() - x, dy = p.y() - y;
			double d = dx * dx + dy * dy;
			if (d < bestDist) {
				bestDist = d;
				best = s.id();
			}
		}
		return best;
	}

	private int findNearestSubExcept(List<SubmarineSnapshot> subs, double x, double y, int exceptId) {
		int best = -1;
		double bestDist = Double.MAX_VALUE;
		for (var s : subs) {
			if (s.id() == exceptId)
				continue;
			var p = s.pose().position();
			double dx = p.x() - x, dy = p.y() - y;
			double d = dx * dx + dy * dy;
			if (d < bestDist) {
				bestDist = d;
				best = s.id();
			}
		}
		return best >= 0 ? best : (subs.isEmpty() ? 0 : subs.getFirst().id());
	}
}
