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

import se.hirt.searobots.api.*;

import java.awt.*;
import java.lang.management.ManagementFactory;
import java.lang.management.ThreadMXBean;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.function.Supplier;

public final class SimulationLoop implements SimClock {

	private static final Color[] SUB_COLORS = {new Color(60, 220, 120), new Color(220, 80, 80), new Color(80, 140, 255),
			new Color(255, 180, 40), new Color(200, 80, 220), new Color(80, 220, 220), new Color(255, 125, 45),
			new Color(210, 220, 230)};

	public enum State {
		CREATED, INITIALIZING, RUNNING, PAUSED, STOPPED
	}

	/**
	 * Scoring state for a single submarine captured at the deciding tick (before any optional
	 * replay aftermath).
	 */
	public record ControllerOutcome(int hp, boolean forfeited, int torpedoesFired, long cpuNanos,
			String forfeitReason) {
	}

	/**
	 * Resolved combat or timeout outcome captured at the deciding tick (before any optional replay
	 * aftermath).
	 */
	public record MatchOutcome(long tick, List<ControllerOutcome> controllers) {
	}

	/**
	 * Optional runtime guardrails for untrusted controllers (such as automated league matches).
	 * Default is {@link #UNLIMITED}, which preserves standard local-development behavior where
	 * exceptions propagate directly and CPU time is uncapped.
	 *
	 * @param forfeitOnException
	 *            when true, uncaught exceptions and non-fatal errors from controller callbacks
	 *            forfeit that submarine cleanly instead of aborting the simulation
	 * @param maxCpuNanosPerTick
	 *            per-tick CPU budget in nanoseconds per submarine (shared with its active
	 *            torpedoes); {@code <= 0} disables the per-tick limit
	 * @param maxCpuNanosPerMatch
	 *            cumulative CPU budget in nanoseconds per submarine (shared with its active
	 *            torpedoes) across the whole match; {@code <= 0} disables the per-match limit
	 * @param maxTickOverruns
	 *            number of ticks allowed to exceed {@code maxCpuNanosPerTick} before forfeiting
	 *            ({@code <= 0} forfeits on the first overrun)
	 */
	public record ControllerLimits(boolean forfeitOnException, long maxCpuNanosPerTick, long maxCpuNanosPerMatch,
			int maxTickOverruns) {
		public static final ControllerLimits UNLIMITED = new ControllerLimits(false, 0L, 0L, 0);

		/**
		 * Conservative defaults for automated league matches: forfeit on controller exception, 250
		 * ms per-tick soft limit (up to 5 overruns to allow JIT warmup), and 30 s cumulative CPU
		 * budget per match.
		 */
		public static ControllerLimits leagueDefaults() {
			return new ControllerLimits(true, 250_000_000L, 30_000_000_000L, 5);
		}

		boolean tracksCpu() {
			return forfeitOnException || maxCpuNanosPerTick > 0 || maxCpuNanosPerMatch > 0;
		}
	}

	// Per-tick torpedo terminal-approach trace. Enable with -Dtorp.trace=true.
	// Logs the continuously-computed intercept/estimate point vs. the true target
	// so the final-approach geometry (and aim-point jitter) can be analysed.
	private static final boolean TORP_TRACE = Boolean.getBoolean("torp.trace");
	private static final double TORP_TRACE_RANGE = 500.0; // only trace inside this true range

	private final ClockControl clockControl;

	private final List<SubmarineEntity> entities = new ArrayList<>();
	private final List<TorpedoEntity> torpedoes = new ArrayList<>();
	private final List<TorpedoEntity> pendingLaunches = new ArrayList<>();
	private int nextTorpedoId = 1000; // torpedo IDs start at 1000 to avoid conflict with sub IDs
	private final java.util.Map<Integer, Integer> nextTube = new java.util.HashMap<>(); // per submarine: tubes fired
	private final TorpedoPhysics torpedoPhysics = new TorpedoPhysics();
	// Ticks to keep simulating once the outcome is decided (see setTicksAfterDecision)
	private volatile long ticksAfterDecision;
	private volatile ControllerLimits controllerLimits = ControllerLimits.UNLIMITED;
	private volatile long[] lastControllerCpuNanos = new long[0];
	private volatile String[] lastForfeitReasons = new String[0];
	private volatile MatchOutcome matchOutcome;

	public SimulationLoop() {
		this(new ClockControl());
	}

	SimulationLoop(ClockControl clockControl) {
		this.clockControl = Objects.requireNonNull(clockControl, "clockControl");
	}

	public void run(
		GeneratedWorld world, List<SubmarineController> controllers, List<VehicleConfig> vehicleConfigs,
		SimulationListener listener) {
		run(world, controllers, vehicleConfigs, null, null, listener);
	}

	/**
	 * Run the simulation with optional per-entity headings.
	 *
	 * @param headings
	 *            optional list of initial headings in radians, or null to use the default (face
	 *            toward center). Individual entries may be Double.NaN to use the default for that
	 *            entity.
	 */
	public void run(
		GeneratedWorld world, List<SubmarineController> controllers, List<VehicleConfig> vehicleConfigs,
		List<Double> headings, SimulationListener listener) {
		run(world, controllers, vehicleConfigs, headings, null, listener);
	}

	/**
	 * Run the simulation with optional per-entity headings and display colors.
	 *
	 * @param headings
	 *            optional list of initial headings in radians, or null to use the default (face
	 *            toward center). Individual entries may be Double.NaN to use the default for that
	 *            entity.
	 * @param colors
	 *            optional list of per-entity display colors, or null to use the default palette.
	 *            Individual entries may be null to fall back to the default palette for that slot.
	 */
	public void run(
		GeneratedWorld world, List<SubmarineController> controllers, List<VehicleConfig> vehicleConfigs,
		List<Double> headings, List<Color> colors, SimulationListener listener) {
		Objects.requireNonNull(vehicleConfigs, "vehicleConfigs must not be null");
		matchOutcome = null;
		final long correlationId = SimulationJfrEvents.nextRunId();
		clockControl.initialize();
		var config = world.config();
		var physics = new SubmarinePhysics(config, correlationId);
		var sonar = new SonarModel(config.worldSeed(), config.maxSubSpeed());
		double dt = 1.0 / config.tickRateHz();

		var envSnapshot = new EnvironmentSnapshot(world.terrain(), world.thermalLayers(), world.currentField());
		var matchContext = new MatchContext(config, world.terrain(), world.thermalLayers(), world.currentField());

		// Disambiguate duplicate controller display names (e.g., "Ship Drone 1", "Ship Drone 2")
		var baseNames = new ArrayList<String>(controllers.size());
		var nameCounts = new java.util.HashMap<String, Integer>();
		for (var ctrl : controllers) {
			String baseName = SubmarineEntity.resolveDisplayName(ctrl);
			baseNames.add(baseName);
			nameCounts.merge(baseName, 1, Integer::sum);
		}
		var nameIndices = new java.util.HashMap<String, Integer>();

		// Create entities at spawn points
		entities.clear();
		torpedoes.clear();
		pendingLaunches.clear();
		nextTorpedoId = 1000;
		nextTube.clear();
		lastInt.clear();
		var spawns = world.spawnPoints();
		for (int i = 0; i < controllers.size(); i++) {
			var spawn = i < spawns.size() ? spawns.get(i) : spawns.getFirst();
			double heading;
			if (headings != null && i < headings.size() && !Double.isNaN(headings.get(i))) {
				heading = headings.get(i);
			} else {
				// Pick a heading that doesn't point into shallow water
				double safeHeading = WorldGenerator.findSafeHeading(world.terrain(), spawn.x(), spawn.y());
				if (!Double.isNaN(safeHeading)) {
					heading = safeHeading;
				} else {
					heading = Math.atan2(-spawn.x(), -spawn.y()); // fallback: face center
					if (heading < 0)
						heading += 2 * Math.PI;
				}
			}
			var vCfg = i < vehicleConfigs.size() ? vehicleConfigs.get(i) : VehicleConfig.submarine();
			var effectiveSpawn = vCfg.surfaceLocked() ? new Vec3(spawn.x(), spawn.y(), 0.0) : spawn;
			var controller = controllers.get(i);
			String baseName = baseNames.get(i);
			String displayName;
			if (nameCounts.getOrDefault(baseName, 0) > 1) {
				String suffix = " " + nameIndices.merge(baseName, 1, Integer::sum);
				int maxBase = Math.max(0, SubmarineEntity.MAX_NAME_LENGTH - suffix.length());
				String trimmedBase = baseName.length() > maxBase ? baseName.substring(0, maxBase).trim() : baseName;
				displayName = trimmedBase + suffix;
			} else {
				displayName = baseName;
			}
			Color color = (colors != null && i < colors.size() && colors.get(i) != null) ? colors.get(i)
					: SUB_COLORS[i % SUB_COLORS.length];
			var entity = new SubmarineEntity(vCfg, i, controller, displayName, effectiveSpawn, heading, color,
					config.startingHp());
			entity.setTorpedoesRemaining(vCfg.surfaceLocked() ? 0 : config.torpedoCount());
			entities.add(entity);
		}

		final ControllerLimits limits = this.controllerLimits;
		final SubmarineOutput[] subOutputs = new SubmarineOutput[entities.size()];
		for (int i = 0; i < entities.size(); i++) {
			subOutputs[i] = entities.get(i).createOutput();
		}
		final long[] cpuNanos = new long[entities.size()];
		final long[] tickCpuNanos = new long[entities.size()];
		final int[] tickOverruns = new int[entities.size()];
		final String[] forfeitReasons = new String[entities.size()];
		Arrays.fill(forfeitReasons, "");
		final ThreadMXBean threadMx = limits.tracksCpu() ? ManagementFactory.getThreadMXBean() : null;
		final boolean cpuTimeEnabled = threadMx != null && threadMx.isCurrentThreadCpuTimeSupported()
				&& threadMx.isThreadCpuTimeEnabled();

		// Main loop (try-finally ensures onMatchEnd always fires,
		// even if the thread is interrupted during a control wait)
		boolean matchStarted = false;
		long decidedAt = -1;
		try {
			for (long tick = 0; tick < config.matchDurationTicks(); tick++) {
				// The simulation may start paused so viewers can register before the first tick.
				if (!clockControl.awaitFrame())
					break;
				long frameStartNanos = clockControl.frameStartNanos();
				var tickEvent = SimulationJfrEvents.beginTick();
				try {
					// Notify controllers on first active tick, not during setup pause.
					// This prevents controllers from gaining extra processing time
					// while viewers are initializing.
					if (!matchStarted) {
						for (var e : entities) {
							invokeGuarded(e, "onMatchStart", limits, cpuNanos, tickCpuNanos, forfeitReasons, threadMx,
									cpuTimeEnabled, () -> e.controller().onMatchStart(matchContext));
						}
						matchStarted = true;
					}
					// One-time onMatchStart work counts toward the cumulative match budget,
					// not tick 0's per-tick overrun budget.
					Arrays.fill(tickCpuNanos, 0L);

					final long currentTick = tick;

					// Compute sonar contacts (based on current positions, before controller runs)
					Map<Integer, SonarModel.SonarResult> sonarResults;
					var sonarEvent = SimulationJfrEvents.beginPhase();
					try {
						sonarResults = sonar.computeContacts(currentTick, entities, torpedoes, world.terrain(),
								world.thermalLayers());
					} finally {
						SimulationJfrEvents.finishPhase(sonarEvent, "sonar", correlationId, config.worldSeed(), tick,
								entities.size(), torpedoes.size());
					}

					// Build input, call controller, advance physics
					for (var entity : entities) {
						if (entity.forfeited())
							continue;

						if (entity.hp() <= 0) {
							// Dead sub: no controller, but physics still runs for sinking.
							// Disengage clutch (prop freewheels), flood ballast (sink).
							entity.setThrottle(0);
							entity.setEngineClutch(false);
							entity.setBallast(0); // full flood = maximum negative buoyancy
							entity.setRudder(0);
							entity.setSternPlanes(0);
							var physicsEvent = SimulationJfrEvents.beginPhase();
							try {
								physics.step(entity, dt, world.terrain(), world.currentField(), config.battleArea(),
										tick);
							} finally {
								SimulationJfrEvents.finishPhase(physicsEvent, "submarine physics", correlationId,
										config.worldSeed(), tick, entity, entities.size(), torpedoes.size());
							}
							continue;
						}

						var sr = sonarResults.getOrDefault(entity.id(),
								new SonarModel.SonarResult(List.of(), List.of(), 0));
						var explosionEvs = entity.drainExplosionEvents();
						var input = new SubmarineInput() {
							@Override
							public long tick() {
								return currentTick;
							}

							@Override
							public double deltaTimeSeconds() {
								return dt;
							}

							@Override
							public SubmarineState self() {
								return entity.state();
							}

							@Override
							public EnvironmentSnapshot environment() {
								return envSnapshot;
							}

							@Override
							public double recommendedTerrainClearance() {
								return entity.vehicleConfig().terrainClearance();
							}

							@Override
							public List<SonarContact> sonarContacts() {
								return sr.passiveContacts();
							}

							@Override
							public List<SonarContact> activeSonarReturns() {
								return sr.activeReturns();
							}

							@Override
							public int activeSonarCooldownTicks() {
								return sr.cooldownTicks();
							}

							@Override
							public List<ExplosionEvent> explosionEvents() {
								return explosionEvs;
							}
						};

						var controllerEvent = SimulationJfrEvents.beginPhase();
						try {
							SubmarineOutput outputFacade = subOutputs[entity.id()];
							invokeGuarded(entity, "onTick", limits, cpuNanos, tickCpuNanos, forfeitReasons, threadMx,
									cpuTimeEnabled, () -> entity.controller().onTick(input, outputFacade));
						} finally {
							SimulationJfrEvents.finishPhase(controllerEvent, "submarine controller", correlationId,
									config.worldSeed(), tick, entity, entities.size(), torpedoes.size());
						}
						if (entity.forfeited())
							continue;
						var physicsEvent = SimulationJfrEvents.beginPhase();
						try {
							physics.step(entity, dt, world.terrain(), world.currentField(), config.battleArea(), tick);
						} finally {
							SimulationJfrEvents.finishPhase(physicsEvent, "submarine physics", correlationId,
									config.worldSeed(), tick, entity, entities.size(), torpedoes.size());
						}
					}

					// Process pending torpedo launches
					for (var entity : entities) {
						var cmd = entity.pendingTorpedoLaunch();
						if (cmd != null) {
							entity.clearPendingTorpedoLaunch();
							if (entity.forfeited())
								continue;
							// Load the torpedo into the submarine's next tube. It rides in the tube (see TorpedoTubes) and
							// only gets its launch context, controller and physics once it has cleared the muzzle.
							int tubeIndex = nextTube.merge(entity.id(), 1, Integer::sum) - 1;
							var tube = TorpedoTubes.TUBES.get(tubeIndex % TorpedoTubes.TUBES.size());
							double fuseR = Double.isFinite(cmd.fuseRadius())
									? Math.clamp(cmd.fuseRadius(), config.minFuseRadius(), config.maxFuseRadius())
									: config.minFuseRadius();

							var customCtrl = callGuarded(entity, "createTorpedoController", limits, cpuNanos,
									tickCpuNanos, forfeitReasons, threadMx, cpuTimeEnabled,
									() -> entity.controller().createTorpedoController());
							if (entity.forfeited())
								continue;
							var torpCtrl = customCtrl != null ? customCtrl
									: new se.hirt.searobots.engine.ships.SimpleTorpedoController();
							var torp = new TorpedoEntity(nextTorpedoId++, entity.id(), VehicleConfig.torpedo(),
									torpCtrl, new Vec3(entity.x(), entity.y(), entity.z()), entity.heading(),
									entity.pitch(), fuseR, entity.color());
							String rawMission = cmd.missionData() != null ? cmd.missionData() : "";
							if (rawMission.length() > SubmarineEntity.MAX_MISSION_DATA_LENGTH) {
								rawMission = rawMission.substring(0, SubmarineEntity.MAX_MISSION_DATA_LENGTH);
							}
							torp.loadIntoTube(entity, tube, dt, rawMission);
							torp.setLaunchTick(tick);
							pendingLaunches.add(torp);
						}
						entity.decrementLaunchTransient();
					}
					torpedoes.addAll(pendingLaunches);
					pendingLaunches.clear();

					// Torpedo controller + physics
					for (var torp : torpedoes) {
						if (!torp.alive())
							continue;
						SubmarineEntity ownerEntity = torp.ownerId() >= 0 && torp.ownerId() < entities.size()
								? entities.get(torp.ownerId()) : null;

						// Still in its tube: carried by the submarine until it has cleared the muzzle, then released
						if (torp.inTube()) {
							var owner = torp.tubeOwner();
							boolean ownerGone = owner.hp() <= 0 || owner.forfeited();
							if (torp.advanceInTube(dt) || ownerGone) {
								torp.leaveTube();
								torp.setLaunchTick(tick);
								var launchPos = new Vec3(torp.x(), torp.y(), torp.z());
								var launchCtx = new TorpedoLaunchContext(config, world.terrain(), launchPos,
										torp.heading(), torp.pitch(), torp.missionData());
								if (!invokeGuarded(ownerEntity, "torpedo.onLaunch", limits, cpuNanos, tickCpuNanos,
										forfeitReasons, threadMx, cpuTimeEnabled,
										() -> torp.controller().onLaunch(launchCtx))) {
									torp.kill();
								}
							}
							continue;
						}

						// Sympathetically ignited warhead cooking off: guidance is dead; detonate at partial yield once delay elapses
						if (torp.isCookingOff()) {
							var physicsEvent = SimulationJfrEvents.beginPhase();
							try {
								torpedoPhysics.step(torp, dt, world.terrain(), world.currentField(),
										config.battleArea());
							} finally {
								SimulationJfrEvents.finishPhase(physicsEvent, "torpedo physics", correlationId,
										config.worldSeed(), tick, torp, entities.size(), torpedoes.size());
							}
							if (torp.alive() && !torp.detonated() && torp.advanceCookOff()) {
								torp.detonateSympathetically();
								handleDetonation(torp, entities, torpedoes, config, false, torp.detonationYield());
							}
							continue;
						}

						// Blast-disabled dud: motor, guidance, and fuze are dead; physics coasts it down to sink inertly
						if (torp.disabled()) {
							var physicsEvent = SimulationJfrEvents.beginPhase();
							try {
								torpedoPhysics.step(torp, dt, world.terrain(), world.currentField(),
										config.battleArea());
							} finally {
								SimulationJfrEvents.finishPhase(physicsEvent, "torpedo physics", correlationId,
										config.worldSeed(), tick, torp, entities.size(), torpedoes.size());
							}
							continue;
						}

						// Manual detonation request
						if (torp.detonateRequested()) {
							handleDetonation(torp, entities, torpedoes, config, false, 1.0);
							continue;
						}

						// Build torpedo input with sonar contacts
						var torpOutput = torp.createOutput();
						final long torpTick = tick;
						var torpSonar = sonarResults.getOrDefault(torp.id(),
								new SonarModel.SonarResult(List.of(), List.of(), 0));
						var torpInput = new TorpedoInput() {
							@Override
							public long tick() {
								return torpTick;
							}

							@Override
							public double deltaTimeSeconds() {
								return dt;
							}

							@Override
							public Pose self() {
								return torp.pose();
							}

							@Override
							public Velocity velocity() {
								return torp.velocity();
							}

							@Override
							public Vec3 groundVelocity() {
								var current = world.currentField().currentAt(torp.z());
								return torp.velocity().linear().add(new Vec3(current.x(), current.y(), 0));
							}

							@Override
							public double speed() {
								return torp.speed();
							}

							@Override
							public double fuelRemaining() {
								return torp.fuelRemaining();
							}

							@Override
							public List<SonarContact> sonarContacts() {
								return torpSonar.passiveContacts();
							}

							@Override
							public List<SonarContact> activeSonarReturns() {
								return torpSonar.activeReturns();
							}

							@Override
							public int activeSonarCooldownTicks() {
								return torpSonar.cooldownTicks();
							}
						};
						var controllerEvent = SimulationJfrEvents.beginPhase();
						boolean torpOk;
						try {
							torpOk = invokeGuarded(ownerEntity, "torpedo.onTick", limits, cpuNanos, tickCpuNanos,
									forfeitReasons, threadMx, cpuTimeEnabled,
									() -> torp.controller().onTick(torpInput, torpOutput));
						} finally {
							SimulationJfrEvents.finishPhase(controllerEvent, "torpedo controller", correlationId,
									config.worldSeed(), tick, torp, entities.size(), torpedoes.size());
						}
						if (!torpOk) {
							torp.kill();
							continue;
						}

						if (TORP_TRACE) {
							traceTorpedoApproach(tick, torp, entities);
						}

						// Check detonation request from controller
						if (torp.detonateRequested()) {
							handleDetonation(torp, entities, torpedoes, config, false, 1.0);
							continue;
						}

						// Torpedo physics
						var physicsEvent = SimulationJfrEvents.beginPhase();
						try {
							torpedoPhysics.step(torp, dt, world.terrain(), world.currentField(), config.battleArea());
						} finally {
							SimulationJfrEvents.finishPhase(physicsEvent, "torpedo physics", correlationId,
									config.worldSeed(), tick, torp, entities.size(), torpedoes.size());
						}
					}

					// Enforce per-tick CPU budget (shared by each submarine and its active torpedoes)
					if (limits.maxCpuNanosPerTick() > 0) {
						for (var entity : entities) {
							if (!entity.forfeited() && entity.hp() > 0
									&& tickCpuNanos[entity.id()] > limits.maxCpuNanosPerTick()) {
								tickOverruns[entity.id()]++;
								if (tickOverruns[entity.id()] > limits.maxTickOverruns()) {
									forfeitController(entity, forfeitReasons,
											"Per-tick CPU limit exceeded (" + tickOverruns[entity.id()] + " overruns)");
								}
							}
						}
					}

					var collisionEvent = SimulationJfrEvents.beginPhase();
					try {
						// Proximity fuse check against sub ellipsoid (only after arming delay)
						for (var torp : torpedoes) {
							checkProximityFuse(torp, entities, torpedoes, config, tick);
						}

						// Handle detonations that weren't from proximity fuse
						// (terrain impact, manual detonation, sympathetic cook-off impact)
						for (var t : torpedoes) {
							if (t.detonated() && !t.explosionProcessed()) {
								handleDetonation(t, entities, torpedoes, config, false, t.detonationYield());
							}
						}

						// Sub-to-sub collision (ramming)
						checkSubCollisions(entities, world.currentField(), world.terrain());
						for (var entity : entities) {
							physics.enforceCrushDepth(entity);
						}
					} finally {
						SimulationJfrEvents.finishPhase(collisionEvent, "collisions", correlationId, config.worldSeed(),
								tick, entities.size(), torpedoes.size());
					}

					// Snapshots BEFORE removing dead torpedoes, so the viewer sees
					// detonated torpedoes for one tick and can create explosion effects.
					var snapshots = entities.stream().map(SubmarineEntity::snapshot).toList();
					var torpSnapshots = torpedoes.stream().map(TorpedoEntity::snapshot).toList();

					// Clear per-tick published data after snapshot
					entities.forEach(SubmarineEntity::clearContactEstimates);
					entities.forEach(SubmarineEntity::clearWaypoints);
					entities.forEach(SubmarineEntity::clearStrategicWaypoints);
					entities.forEach(SubmarineEntity::clearFiringSolution);
					// Note: torpedo pings are NOT cleared here. They're cleared by the sonar
					// model on the next tick's computeContacts(), same as submarine pings.

					// Post-tick: consume pings, tick cooldowns
					sonar.postTick(entities);
					torpedoes.forEach(TorpedoEntity::decrementSonarCooldown);

					// Notify listener
					var listenerEvent = SimulationJfrEvents.beginPhase();
					try {
						listener.onTick(tick, snapshots, torpSnapshots);
					} finally {
						SimulationJfrEvents.finishPhase(listenerEvent, "listener", correlationId, config.worldSeed(),
								tick, entities.size(), torpedoes.size());
					}

					// Remove dead torpedoes (after snapshot and listener notification)
					final long logTick = tick;
					torpedoes.removeIf(t -> {
						if (t.alive())
							return false;
						String fate;
						if (t.detonated()) {
							fate = t.sympatheticDetonation()
									? String.format("SYMPATHETIC DETONATED (%.0f%% yield)", t.detonationYield() * 100.0)
									: "DETONATED";
						} else if (t.shatteredUnarmed()) {
							fate = "BLAST SHATTERED (unarmed)";
						} else if (t.disabled()) {
							fate = "BLAST DISABLED (sank)";
						} else if (t.speed() < TorpedoEntity.minimumSpeed()) {
							fate = "STALLED (sank)";
						} else if (t.fuelRemaining() <= 0 && t.speed() < 1) {
							fate = "FUEL DEPLETED (sank)";
						} else {
							fate = "TERRAIN/BOUNDARY";
						}
						System.out.printf(
								"[Torpedo %d] %s at tick %d  pos=(%.0f,%.0f,%.0f) speed=%.1f fuel=%.1f hp=%d/%d%n",
								t.id(), fate, logTick, t.x(), t.y(), t.z(), t.speed(), t.fuelRemaining(), t.hp(),
								t.maxHp());
						return true;
					});

					// End the match as soon as the outcome is decided: no point simulating
					// a lone survivor for the remaining duration.
					if (decidedAt < 0 && matchDecided(entities, torpedoes)) {
						decidedAt = tick;
						System.out.printf("[Match] Outcome decided at tick %d (%ds): ending %s%n", tick,
								tick / config.tickRateHz(),
								ticksAfterDecision > 0 ? "after " + ticksAfterDecision + " more ticks" : "early");
					}
					if (matchOutcome == null && (decidedAt >= 0 || tick + 1 == config.matchDurationTicks())) {
						var results = new ArrayList<ControllerOutcome>(entities.size());
						for (var entity : entities) {
							int startingTorpedoes = entity.vehicleConfig().surfaceLocked() ? 0 : config.torpedoCount();
							results.add(new ControllerOutcome(entity.hp(), entity.forfeited(),
									startingTorpedoes - entity.torpedoesRemaining(), cpuNanos[entity.id()],
									entity.forfeitReason()));
						}
						matchOutcome = new MatchOutcome(tick, List.copyOf(results));
					}
					if (decidedAt >= 0 && tick - decidedAt >= ticksAfterDecision)
						break;
				} finally {
					SimulationJfrEvents.finishTick(tickEvent, correlationId, config.worldSeed(), tick, entities.size(),
							torpedoes.size());
				}

				if (tick + 1 < config.matchDurationTicks() && !clockControl.pace(frameStartNanos, config.tickRateHz()))
					break;
			}
		} finally {
			clockControl.stop();
			// Match end: always called regardless of how the loop exits.
			// Guard against exceptions, without triggering post-match CPU forfeits.
			ControllerLimits endLimits = limits.forfeitOnException() ? new ControllerLimits(true, 0L, 0L, 0)
					: ControllerLimits.UNLIMITED;
			try {
				for (var e : entities) {
					if (!e.forfeitReason().isEmpty() && forfeitReasons[e.id()].isEmpty()) {
						forfeitReasons[e.id()] = e.forfeitReason();
					}
					invokeGuarded(e, "onMatchEnd", endLimits, cpuNanos, tickCpuNanos, forfeitReasons, threadMx,
							cpuTimeEnabled, () -> e.controller().onMatchEnd(new MatchResult(e.forfeited())));
				}
			} finally {
				this.lastControllerCpuNanos = cpuNanos.clone();
				this.lastForfeitReasons = forfeitReasons.clone();
				listener.onMatchEnd();
			}
		}
	}

	private static long nowCpuNanos(ThreadMXBean threadMx, boolean cpuTimeEnabled) {
		return cpuTimeEnabled ? threadMx.getCurrentThreadCpuTime() : System.nanoTime();
	}

	private static boolean invokeGuarded(
		SubmarineEntity owner, String phase, ControllerLimits limits, long[] cpuNanos, long[] tickCpuNanos,
		String[] forfeitReasons, ThreadMXBean threadMx, boolean cpuTimeEnabled, Runnable action) {
		if (!limits.tracksCpu()) {
			action.run();
			return true;
		}
		long start = nowCpuNanos(threadMx, cpuTimeEnabled);
		try {
			action.run();
			return checkMatchCpuBudget(owner, limits, cpuNanos, tickCpuNanos, forfeitReasons,
					Math.max(0L, nowCpuNanos(threadMx, cpuTimeEnabled) - start));
		} catch (Throwable t) {
			recordCpu(owner, cpuNanos, tickCpuNanos, Math.max(0L, nowCpuNanos(threadMx, cpuTimeEnabled) - start));
			if (!limits.forfeitOnException() || !isCatchable(t)) {
				throw t;
			}
			forfeitController(owner, forfeitReasons, phase + " threw " + t.getClass().getSimpleName()
					+ (t.getMessage() != null ? ": " + t.getMessage() : ""));
			return false;
		}
	}

	private static <T> T callGuarded(
		SubmarineEntity owner, String phase, ControllerLimits limits, long[] cpuNanos, long[] tickCpuNanos,
		String[] forfeitReasons, ThreadMXBean threadMx, boolean cpuTimeEnabled, Supplier<T> action) {
		if (!limits.tracksCpu()) {
			return action.get();
		}
		long start = nowCpuNanos(threadMx, cpuTimeEnabled);
		try {
			T result = action.get();
			if (!checkMatchCpuBudget(owner, limits, cpuNanos, tickCpuNanos, forfeitReasons,
					Math.max(0L, nowCpuNanos(threadMx, cpuTimeEnabled) - start))) {
				return null;
			}
			return result;
		} catch (Throwable t) {
			recordCpu(owner, cpuNanos, tickCpuNanos, Math.max(0L, nowCpuNanos(threadMx, cpuTimeEnabled) - start));
			if (!limits.forfeitOnException() || !isCatchable(t)) {
				throw t;
			}
			forfeitController(owner, forfeitReasons, phase + " threw " + t.getClass().getSimpleName()
					+ (t.getMessage() != null ? ": " + t.getMessage() : ""));
			return null;
		}
	}

	private static void recordCpu(SubmarineEntity owner, long[] cpuNanos, long[] tickCpuNanos, long elapsed) {
		if (owner != null && owner.id() >= 0 && owner.id() < cpuNanos.length) {
			cpuNanos[owner.id()] += elapsed;
			tickCpuNanos[owner.id()] += elapsed;
		}
	}

	private static boolean checkMatchCpuBudget(
		SubmarineEntity owner, ControllerLimits limits, long[] cpuNanos, long[] tickCpuNanos, String[] forfeitReasons,
		long elapsed) {
		recordCpu(owner, cpuNanos, tickCpuNanos, elapsed);
		if (owner != null && limits.maxCpuNanosPerMatch() > 0 && owner.id() >= 0 && owner.id() < cpuNanos.length
				&& cpuNanos[owner.id()] > limits.maxCpuNanosPerMatch()) {
			forfeitController(owner, forfeitReasons,
					"Match CPU budget exceeded (" + (cpuNanos[owner.id()] / 1_000_000L) + " ms)");
			return false;
		}
		return true;
	}

	private static boolean isCatchable(Throwable t) {
		return t instanceof Exception || t instanceof AssertionError || t instanceof StackOverflowError
				|| t instanceof LinkageError;
	}

	private static void forfeitController(SubmarineEntity entity, String[] forfeitReasons, String reason) {
		if (entity == null)
			return;
		boolean wasForfeited = entity.forfeited();
		entity.forfeit(reason);
		if (entity.id() >= 0 && entity.id() < forfeitReasons.length && forfeitReasons[entity.id()].isEmpty()) {
			forfeitReasons[entity.id()] = entity.forfeitReason();
		}
		if (!wasForfeited) {
			System.out.printf("[Guard] Sub %d (%s) forfeited: %s%n", entity.id(), entity.displayName(),
					entity.forfeitReason());
		}
	}

	/**
	 * True once a multi-vessel match can no longer change outcome: no torpedo is still running, and
	 * at most one relevant vessel is still alive. When two or more non-surface-locked combatants
	 * (submarines) entered the match, only those combatants determine the match outcome so
	 * surviving surface drones do not keep a decided submarine battle running. When fewer than two
	 * submarines are present (e.g. target practice against surface ships), all vessels count. Any
	 * live torpedo still delays match end: the blast damage in {@link #handleDetonation} has no
	 * owner exemption and the proximity fuse only spares the launcher for its first five seconds,
	 * so a lone survivor can still be sunk by its own weapon. Solo runs (navigation scenarios)
	 * never end early.
	 */
	static boolean matchDecided(List<SubmarineEntity> entities, List<TorpedoEntity> torpedoes) {
		if (entities.size() < 2)
			return false;
		int totalCombatants = 0;
		int aliveCombatants = 0;
		int aliveAll = 0;
		for (var e : entities) {
			boolean alive = e.hp() > 0 && !e.forfeited();
			if (alive)
				aliveAll++;
			if (!e.vehicleConfig().surfaceLocked()) {
				totalCombatants++;
				if (alive)
					aliveCombatants++;
			}
		}
		int remaining = totalCombatants >= 2 ? aliveCombatants : aliveAll;
		if (remaining > 1)
			return false;
		for (var t : torpedoes) {
			if (t.alive() && (!t.disabled() || t.isCookingOff()))
				return false;
		}
		return true;
	}

	/**
	 * Distance from a torpedo to the nearest point on a sub's hull ellipsoid.
	 */
	private static double distanceToHullSurface(TorpedoEntity torp, SubmarineEntity sub) {
		return HullGeometry.distanceToHull(torp, sub);
	}

	// ── Torpedo terminal-approach trace ──────────────────────────────

	// Tracks the previously logged intercept point per torpedo to report
	// tick-to-tick aim-point movement (the "jitter").
	private final java.util.Map<Integer, double[]> lastInt = new java.util.HashMap<>();

	private void traceTorpedoApproach(long tick, TorpedoEntity torp, List<SubmarineEntity> subs) {
		// Nearest living enemy sub = presumed target; report true closing geometry.
		SubmarineEntity target = null;
		double bestRange = Double.MAX_VALUE;
		for (var sub : subs) {
			if (sub.id() == torp.ownerId() || sub.hp() <= 0 || sub.forfeited())
				continue;
			double dx = sub.x() - torp.x(), dy = sub.y() - torp.y(), dz = sub.z() - torp.z();
			double r = Math.sqrt(dx * dx + dy * dy + dz * dz);
			if (r < bestRange) {
				bestRange = r;
				target = sub;
			}
		}
		if (target == null || bestRange > TORP_TRACE_RANGE)
			return;

		double intX = torp.diagIntX(), intY = torp.diagIntY(), intZ = torp.diagIntZ();
		double estX = torp.diagEstX(), estY = torp.diagEstY(), estZ = torp.diagEstZ();

		// Aim-point movement since last tick (how much the intercept point jumped).
		double intJump = Double.NaN;
		double[] prev = lastInt.get(torp.id());
		if (prev != null && !Double.isNaN(intX)) {
			intJump = Math.sqrt((intX - prev[0]) * (intX - prev[0]) + (intY - prev[1]) * (intY - prev[1])
					+ (intZ - prev[2]) * (intZ - prev[2]));
		}
		if (!Double.isNaN(intX))
			lastInt.put(torp.id(), new double[] {intX, intY, intZ});

		// Estimate error: how far the published target estimate is from truth.
		double estErr = Double.NaN;
		if (!Double.isNaN(estX)) {
			estErr = Math.sqrt((estX - target.x()) * (estX - target.x()) + (estY - target.y()) * (estY - target.y())
					+ (estZ - target.z()) * (estZ - target.z()));
		}

		// Heading error from torpedo heading to the intercept bearing.
		double hdgErr = Double.NaN;
		if (!Double.isNaN(intX)) {
			double brg = Math.atan2(intX - torp.x(), intY - torp.y());
			hdgErr = Math.toDegrees(normalizeAngle(brg - torp.heading()));
		}

		System.out.printf(
				"[TT] tick=%d id=%d phase=%-8s spd=%.1f rTrue=%.0f hdgErrInt=%s intJump=%s estErr=%s "
						+ "pos=(%.0f,%.0f,%.0f) est=(%.0f,%.0f,%.0f) int=(%.0f,%.0f,%.0f) tgt=(%.0f,%.0f,%.0f)%n",
				tick, torp.id(), torp.diagPhase(), torp.speed(), bestRange, fmt(hdgErr), fmt(intJump), fmt(estErr),
				torp.x(), torp.y(), torp.z(), estX, estY, estZ, intX, intY, intZ, target.x(), target.y(), target.z());
	}

	private static String fmt(double v) {
		return Double.isNaN(v) ? "  -  " : String.format("%.1f", v);
	}

	private static double normalizeAngle(double a) {
		while (a > Math.PI)
			a -= 2 * Math.PI;
		while (a < -Math.PI)
			a += 2 * Math.PI;
		return a;
	}

	// ── Torpedo explosion ────────────────────────────────────────────

	private static final int EXPLOSION_BASE_DAMAGE = 1200; // instant kill at point blank, heavy damage at close range
	private static final double EXPLOSION_IMPULSE = 15.0; // m/s velocity change at zero range (before mass division)
	// Sympathetic PBX warhead initiation requires being enveloped inside the primary flash (~13.9 m -> >= 625 raw damage).
	static final int SYMPATHETIC_IGNITION_DAMAGE = 625;
	static final double SYMPATHETIC_MIN_YIELD = 0.35;
	static final double SYMPATHETIC_MAX_YIELD = 0.85;
	private static final double TORPEDO_BLAST_IMPULSE_NS = 9600.0; // N*s peak hydrodynamic shock + bubble impulse (~16 m/s broadside at zero range)
	private static final double TORPEDO_BLAST_PULSE_SEC = 0.04; // ~2 ticks effective shock + initial cavity expansion pulse
	private static final double TORPEDO_BLAST_FIN_EFF_AREA = 0.075; // m^2 effective cruciform tail fin + shroud area
	private static final double TORPEDO_BLAST_TUMBLE_WINDOW_SEC = 2.5; // duration of elevated broadside tumble damping
	private static final double[] TORPEDO_HULL_STATIONS = {-2.0, -1.0, 0.0, 1.0, 2.0};

	/** Armed warheads respond to physical hulls, including wrecks with no remaining HP. */
	static void checkProximityFuse(TorpedoEntity torp, List<SubmarineEntity> subs, MatchConfig config, long tick) {
		checkProximityFuse(torp, subs, List.of(), config, tick);
	}

	static void checkProximityFuse(
		TorpedoEntity torp, List<SubmarineEntity> subs, List<TorpedoEntity> torpedoes, MatchConfig config, long tick) {
		if (!torp.alive() || torp.inTube() || torp.disabled() || torp.isCookingOff())
			return;
		torp.decrementArmingDelay();
		if (!torp.fuseArmed())
			return;
		for (var sub : subs) {
			if (sub.forfeited())
				continue;
			// Preserve launch clearance while the torpedo moves away from its owner.
			if (sub.id() == torp.ownerId() && tick - torp.launchTick() < 250)
				continue;
			// Use the warhead's bow point, with the same physical hull geometry as a living vessel.
			double hullDist = HullGeometry.bowDistanceToHull(torp, sub);
			if (hullDist < torp.fuseRadius()) {
				System.out.printf("[Torpedo %d] PROXIMITY FUSE at tick %d, hull dist=%.1fm to sub %d (%s)%n", torp.id(),
						tick, hullDist, sub.id(), sub.displayName());
				handleDetonation(torp, subs, torpedoes, config, true, 1.0);
				break;
			}
		}
	}

	static void handleDetonation(
		TorpedoEntity torp, List<SubmarineEntity> subs, MatchConfig config, boolean submarineHit) {
		handleDetonation(torp, subs, List.of(), config, submarineHit, torp.detonationYield());
	}

	public static void handleDetonation(
		TorpedoEntity torp, List<SubmarineEntity> subs, List<TorpedoEntity> torpedoes, MatchConfig config,
		boolean submarineHit, double yield) {
		double clampedYield = Math.clamp(yield, 0.05, 1.0);
		torp.setDetonationYield(clampedYield);
		torp.detonate();
		torp.setExplosionProcessed();
		// Hopkinson-Cranz cube-root scaling for blast radius; peak damage scales linearly with yield
		double blastRadius = config.blastRadius() * Math.cbrt(clampedYield);
		double baseDamage = EXPLOSION_BASE_DAMAGE * clampedYield;
		double baseImpulse = EXPLOSION_IMPULSE * Math.pow(clampedYield, 2.0 / 3.0);

		// Blast center is at the torpedo's bow (warhead in the nose)
		double cosP = Math.cos(torp.pitch()), sinP = Math.sin(torp.pitch());
		double halfLen = torp.vehicleConfig().hullHalfLength();
		double blastX = torp.x() + Math.sin(torp.heading()) * cosP * halfLen;
		double blastY = torp.y() + Math.cos(torp.heading()) * cosP * halfLen;
		double blastZ = torp.z() + sinP * halfLen;

		// Queue explosion events for all living submarines (delivered next tick)
		for (var sub : subs) {
			if (sub.hp() <= 0 || sub.forfeited())
				continue;
			double edx = blastX - sub.x();
			double edy = blastY - sub.y();
			double edz = blastZ - sub.z();
			double eRange = Math.sqrt(edx * edx + edy * edy + edz * edz);
			double eBearing = Math.atan2(edx, edy);
			if (eBearing < 0)
				eBearing += 2 * Math.PI;
			sub.addExplosionEvent(
					new ExplosionEvent(eBearing, eRange, sub.id() == torp.ownerId(), torp.id(), submarineHit));
		}

		for (var sub : subs) {
			if (sub.hp() <= 0 || sub.forfeited())
				continue;
			double dx = sub.x() - blastX;
			double dy = sub.y() - blastY;
			double dz = sub.z() - blastZ;
			double centerDist = Math.sqrt(dx * dx + dy * dy + dz * dz);

			// Use hull surface distance from blast point for damage
			double hullDist = HullGeometry.distanceToHull(blastX, blastY, blastZ, sub);
			if (hullDist < blastRadius) {
				// Quadratic falloff based on distance to hull surface
				double falloff = (1.0 - hullDist / blastRadius);
				falloff *= falloff;

				// Damage
				int damage = Math.max(1, (int) (baseDamage * falloff));
				sub.setHp(Math.max(0, sub.hp() - damage));

				// Impulse: push sub away from blast. Divide by mass so
				// heavier subs resist more. A submarine is thousands of tons,
				// so the velocity change is modest (shove, not launch).
				if (centerDist > 0.1) {
					double force = baseImpulse * falloff;
					double mass = sub.vehicleConfig().massSurge();
					double dv = force / (mass * 0.001); // scale: mass is in kg, want moderate push
					double nx = dx / centerDist, ny = dy / centerDist, nz = dz / centerDist;

					// Linear impulse: velocity change along sub heading
					double along = nx * Math.sin(sub.heading()) + ny * Math.cos(sub.heading());
					sub.setSpeed(sub.speed() + dv * along);
					sub.setVerticalSpeed(sub.verticalSpeed() + dv * nz * 0.5);

					// Angular impulse: very small. A torpedo blast nudges a
					// submarine's heading, it doesn't spin it around.
					double fwdX = Math.sin(sub.heading());
					double fwdY = Math.cos(sub.heading());
					double crossZ = nx * fwdY - ny * fwdX;
					double rotInertia = mass * sub.vehicleConfig().rotationalInertia();
					sub.setYawRate(sub.yawRate() + crossZ * force / rotInertia * 0.5);
					sub.setPitchRate(sub.pitchRate() + nz * force / rotInertia * 0.2);
				}
			}
		}

		// Apply blast shockwave, fin crippling, knockout, or sympathetic warhead ignition to nearby torpedoes
		for (var other : torpedoes) {
			if (other == torp || !other.alive() || other.detonated() || other.inTube())
				continue;
			double torpDist = HullGeometry.distanceToTorpedo(blastX, blastY, blastZ, other);
			if (torpDist >= blastRadius)
				continue;

			double falloff = 1.0 - torpDist / blastRadius;
			falloff *= falloff;
			int damage = Math.max(1, (int) (baseDamage * falloff));

			double dx = other.x() - blastX;
			double dy = other.y() - blastY;
			double dz = other.z() - blastZ;
			double centerDist = Math.sqrt(dx * dx + dy * dy + dz * dz);

			double sinH = Math.sin(other.heading()), cosH = Math.cos(other.heading());
			double sinOP = Math.sin(other.pitch()), cosOP = Math.cos(other.pitch());
			double fwdX = sinH * cosOP, fwdY = cosH * cosOP, fwdZ = sinOP;
			double rightX = cosH, rightY = -sinH;
			double upX = -sinH * sinOP, upY = -cosH * sinOP, upZ = cosOP;

			double nx, ny, nz;
			if (centerDist > 1e-4) {
				nx = dx / centerDist;
				ny = dy / centerDist;
				nz = dz / centerDist;
			} else {
				nx = -fwdX;
				ny = -fwdY;
				nz = -fwdZ;
			}

			// Symmetry-breaking turbulent eddy offset only when flying nearly dead-collinear (< ~10 deg) into a blast cavity
			double alongC = nx * fwdX + ny * fwdY + nz * fwdZ;
			double perpC = Math.hypot(nx * rightX + ny * rightY, nx * upX + ny * upY + nz * upZ);
			double effBlastX = blastX;
			double effBlastY = blastY;
			double effBlastZ = blastZ;
			if (alongC < -0.5 && perpC < 0.18) {
				double asymFrac = (1.0 - perpC / 0.18) * ((-alongC - 0.5) / 0.5);
				double eddyRadius = 0.22 * Math.max(3.0, centerDist) * asymFrac;
				double wakePhase = 2.39996323 * (torp.id() * 17 + other.id());
				double c = Math.cos(wakePhase), s = Math.sin(wakePhase);
				effBlastX -= eddyRadius * (c * rightX + s * upX);
				effBlastY -= eddyRadius * (c * rightY + s * upY);
				effBlastZ -= eddyRadius * (s * upZ);
			}

			// 5-station 3D vector shock integration along the 5m hull: yields outward linear impulse J
			// plus differential pressure-gradient torque across forebody vs afterbody.
			var oCfg = other.vehicleConfig();
			double stationScale = oCfg.hullHalfLength() / 2.5;
			double hullRadius = oCfg.hullHalfBeam();
			double yieldImpulseScale = Math.pow(clampedYield, 2.0 / 3.0);
			double weight = 1.0 / TORPEDO_HULL_STATIONS.length;

			double jx = 0, jy = 0, jz = 0;
			double mYawGrad = 0, mPitchGrad = 0;
			for (double baseU : TORPEDO_HULL_STATIONS) {
				double u = baseU * stationScale;
				double sx = other.x() + fwdX * u - effBlastX;
				double sy = other.y() + fwdY * u - effBlastY;
				double sz = other.z() + fwdZ * u - effBlastZ;
				double r = Math.sqrt(sx * sx + sy * sy + sz * sz);
				double surfDist = Math.max(0.0, r - hullRadius);
				if (surfDist >= blastRadius)
					continue;
				double snx = r > 1e-4 ? sx / r : -fwdX;
				double sny = r > 1e-4 ? sy / r : -fwdY;
				double snz = r > 1e-4 ? sz / r : -fwdZ;

				double lin = 1.0 - surfDist / blastRadius;
				double jMag = weight * TORPEDO_BLAST_IMPULSE_NS * Math.pow(lin, 1.25) * yieldImpulseScale;
				jx += jMag * snx;
				jy += jMag * sny;
				jz += jMag * snz;

				double pGradMag = weight * TORPEDO_BLAST_IMPULSE_NS * 1.45 * Math.pow(lin, 1.85) * yieldImpulseScale;
				double stationSide = pGradMag * (snx * rightX + sny * rightY);
				double stationUp = pGradMag * (snx * upX + sny * upY + snz * upZ);
				mYawGrad += u * stationSide;
				mPitchGrad += u * stationUp;
			}

			// Anisotropic added-mass linear velocity impulse: v_new = v_0 + dv
			double jParallel = jx * fwdX + jy * fwdY + jz * fwdZ;
			double jSide = jx * rightX + jy * rightY;
			double jUp = jx * upX + jy * upY + jz * upZ;
			double dvParallel = jParallel / oCfg.massSurge();
			double dvSide = jSide / oCfg.massSway();
			double dvUp = jUp / oCfg.massHeave();

			double dvx = dvParallel * fwdX + dvSide * rightX + dvUp * upX;
			double dvy = dvParallel * fwdY + dvSide * rightY + dvUp * upY;
			double dvz = dvParallel * fwdZ + dvUp * upZ;

			double prevSpeed = other.speed();
			double prevHeading = other.heading();
			double prevPitch = other.pitch();
			double vkNewX = prevSpeed * fwdX + other.driftVx() + dvx;
			double vkNewY = prevSpeed * fwdY + other.driftVy() + dvy;
			double vkNewZ = prevSpeed * fwdZ + other.driftVz() + dvz;

			// Angular impulse: hull pressure gradient + impulsive crossflow lift on tail fins during shock passage
			double avgFlowSpeed = Math.max(4.0, 0.5 * (prevSpeed + Math.max(0.0, prevSpeed + dvParallel)));
			double finImpulseFactor = 0.5 * 1025.0 * avgFlowSpeed * TORPEDO_BLAST_FIN_EFF_AREA * (2.0 * Math.PI)
					* oCfg.rudderArm() * TORPEDO_BLAST_PULSE_SEC;
			double dBodyYawRate = (mYawGrad + finImpulseFactor * dvSide) / oCfg.collisionYawInertia();
			double dPitchRate = (mPitchGrad + finImpulseFactor * dvUp) / oCfg.collisionPitchInertia();
			double dYawRate = dBodyYawRate / Math.max(0.5, Math.cos(prevPitch));

			double newYawRate = other.yawRate() + dYawRate;
			double newPitchRate = other.pitchRate() + dPitchRate;
			double dHeading = dYawRate * TORPEDO_BLAST_PULSE_SEC;
			double dPitch = dPitchRate * TORPEDO_BLAST_PULSE_SEC;
			double newHeading = wrapHeading(prevHeading + dHeading);
			double newPitch = Math.clamp(prevPitch + dPitch, -Math.PI / 3, Math.PI / 3);

			// Exact 3D velocity decomposition onto updated pose: newSpeed * nFwd + newDrift == vkNew
			double nSinH = Math.sin(newHeading), nCosH = Math.cos(newHeading);
			double nSinP = Math.sin(newPitch), nCosP = Math.cos(newPitch);
			double nFwdX = nSinH * nCosP, nFwdY = nCosH * nCosP, nFwdZ = nSinP;
			double newSpeed = Math.max(0.0, vkNewX * nFwdX + vkNewY * nFwdY + vkNewZ * nFwdZ);
			double newDriftVx = vkNewX - newSpeed * nFwdX;
			double newDriftVy = vkNewY - newSpeed * nFwdY;
			double newDriftVz = vkNewZ - newSpeed * nFwdZ;

			other.setHeading(newHeading);
			other.setPitch(newPitch);
			other.setYawRate(newYawRate);
			other.setPitchRate(newPitchRate);
			other.setSpeed(newSpeed);
			other.setDriftVelocity(newDriftVx, newDriftVy, newDriftVz);
			other.setBlastShockSeconds(Math.max(other.blastShockSeconds(), TORPEDO_BLAST_TUMBLE_WINDOW_SEC));

			if (damage >= SYMPATHETIC_IGNITION_DAMAGE) {
				if (other.fuseArmed()) {
					double overdrive = Math.clamp((damage - SYMPATHETIC_IGNITION_DAMAGE)
							/ (double) (EXPLOSION_BASE_DAMAGE - SYMPATHETIC_IGNITION_DAMAGE), 0.0, 1.0);
					double sympYield = SYMPATHETIC_MIN_YIELD
							+ (SYMPATHETIC_MAX_YIELD - SYMPATHETIC_MIN_YIELD) * overdrive;
					int cookTicks = 2 + (int) Math.round(4.0 * (1.0 - overdrive));
					other.triggerSympatheticCookOff(cookTicks, sympYield);
					System.out.printf(
							"[Torpedo %d] BLAST OVERWHELMED by torpedo %d at %.1fm: -%d hp -> SYMPATHETIC IGNITION in %d ticks (yield=%.0f%%)%n",
							other.id(), torp.id(), torpDist, damage, other.cookOffTicks(),
							other.pendingSympatheticYield() * 100.0);
				} else {
					other.shatterUnarmed();
					System.out.printf("[Torpedo %d] BLAST SHATTERED (unarmed) by torpedo %d at %.1fm (-%d hp)%n",
							other.id(), torp.id(), torpDist, damage);
				}
			} else {
				double normSide = Math.clamp(dvSide / 4.0, -1.0, 1.0);
				double normUp = Math.clamp(dvUp / 4.0, -1.0, 1.0);
				double bendR = Math.abs(normSide) > 0.04 ? Math.copySign(0.75 + 0.25 * Math.abs(normSide), normSide)
						: (((torp.id() + other.id()) & 1) == 0 ? 0.8 : -0.8);
				double bendP = Math.abs(normUp) > 0.04 ? Math.copySign(0.65 + 0.35 * Math.abs(normUp), normUp) : -0.35;
				other.applyBlastDamage(damage, bendR, bendP);
				double dYawDegS = Math.toDegrees(dYawRate);
				double dPitchDegS = Math.toDegrees(dPitchRate);
				double dSpd = newSpeed - prevSpeed;
				double slip = Math.sqrt(newDriftVx * newDriftVx + newDriftVy * newDriftVy + newDriftVz * newDriftVz);
				if (other.disabled()) {
					System.out.printf(
							"[Torpedo %d] BLAST KNOCKED OUT by torpedo %d at %.1fm: -%d hp -> 0/%d (disabled, sinking, dSpd=%+.1f m/s, slip=%.1f m/s, dOmega=(%+.0f,%+.0f)°/s)%n",
							other.id(), torp.id(), torpDist, damage, other.maxHp(), dSpd, slip, dYawDegS, dPitchDegS);
				} else if (other.controlAuthority() < 1.0) {
					System.out.printf(
							"[Torpedo %d] BLAST DAMAGED FINS from torpedo %d at %.1fm: -%d hp -> %d/%d (authority=%.0f%%, dSpd=%+.1f m/s, slip=%.1f m/s, dOmega=(%+.0f,%+.0f)°/s)%n",
							other.id(), torp.id(), torpDist, damage, other.hp(), other.maxHp(),
							other.controlAuthority() * 100.0, dSpd, slip, dYawDegS, dPitchDegS);
				} else {
					System.out.printf(
							"[Torpedo %d] BLAST DEFLECTED by torpedo %d at %.1fm: -%d hp -> %d/%d (dSpd=%+.1f m/s, slip=%.1f m/s, dOmega=(%+.0f,%+.0f)°/s)%n",
							other.id(), torp.id(), torpDist, damage, other.hp(), other.maxHp(), dSpd, slip, dYawDegS,
							dPitchDegS);
				}
			}
		}
	}

	private static double wrapHeading(double h) {
		h = h % (2 * Math.PI);
		return h < 0 ? h + 2 * Math.PI : h;
	}

	// ── Sub-to-sub collision ───────────────────────────────────────

	static void checkSubCollisions(List<SubmarineEntity> entities) {
		checkSubCollisions(entities, new CurrentField(List.of()));
	}

	static void checkSubCollisions(List<SubmarineEntity> entities, CurrentField currentField) {
		checkSubCollisions(entities, currentField, null);
	}

	static void checkSubCollisions(List<SubmarineEntity> entities, CurrentField currentField, TerrainMap terrain) {
		HullContactSolver.resolve(entities, currentField, terrain);
	}

	/** Check whether the full oriented hull ellipsoids intersect, including tangent contact. */
	static boolean ellipsoidsOverlap(SubmarineEntity a, SubmarineEntity b) {
		return HullOverlap.overlaps(a, b);
	}

	/**
	 * Keeps the match running for this many ticks after its outcome is decided, instead of ending
	 * on the deciding tick. A recording then includes the aftermath, such as a wreck sinking.
	 * Default 0. The match still ends at its configured duration.
	 */
	public void setTicksAfterDecision(long ticks) {
		if (ticks < 0)
			throw new IllegalArgumentException("ticks must not be negative");
		ticksAfterDecision = ticks;
	}

	/** Sets optional controller safety and CPU budget limits for subsequent {@link #run} calls. */
	public void setControllerLimits(ControllerLimits limits) {
		this.controllerLimits = Objects.requireNonNull(limits, "limits must not be null");
	}

	public ControllerLimits controllerLimits() {
		return controllerLimits;
	}

	/**
	 * Returns the resolved combat or timeout result captured before optional replay aftermath, or
	 * {@code null} if the simulation has not yet resolved (e.g. stopped early).
	 */
	public MatchOutcome matchOutcome() {
		return matchOutcome;
	}

	/** Cumulative CPU nanoseconds attributed to the given submarine id during the last run. */
	public long controllerCpuNanos(int submarineId) {
		long[] snap = lastControllerCpuNanos;
		return submarineId >= 0 && submarineId < snap.length ? snap[submarineId] : 0L;
	}

	/** Guard forfeit reason recorded for the given submarine id during the last run, or empty. */
	public String forfeitReason(int submarineId) {
		String[] snap = lastForfeitReasons;
		return submarineId >= 0 && submarineId < snap.length ? snap[submarineId] : "";
	}

	public double getSpeedMultiplier() {
		return clockControl.getSpeedMultiplier();
	}

	public void setSpeedMultiplier(double m) {
		clockControl.setSpeedMultiplier(m);
	}

	public State getState() {
		return clockControl.getState();
	}

	public void setPaused(boolean p) {
		clockControl.setPaused(p);
	}

	public boolean isPaused() {
		return clockControl.isPaused();
	}

	public void stepOnce() {
		clockControl.stepOnce();
	}

	public void stop() {
		clockControl.stop();
	}

	public boolean isStopped() {
		return clockControl.isStopped();
	}
}
