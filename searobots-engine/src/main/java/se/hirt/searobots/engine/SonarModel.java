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

import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.ThermalLayer;
import se.hirt.searobots.api.Vec3;
import se.hirt.searobots.api.VehicleConfig;

import java.util.*;

public final class SonarModel {

	// Detection
	static final double DETECTION_THRESHOLD_DB = 5.0;
	static final double AMBIENT_NOISE_DB = 55.0;
	// Self-noise is lower than radiated SL (hydrophones are isolated from machinery)
	static final double SELF_NOISE_OFFSET_DB = 35.0;
	// Cylindrical spreading for shallow water at our scale (surface + floor waveguide)
	static final double SPREADING_COEFFICIENT = 10.0;
	// Passive amplitude cannot separate range from uncertain propagation/calibration.
	static final double PASSIVE_LEVEL_BIAS_DB = 6.0;
	static final double PASSIVE_LEVEL_WANDER_DB = 2.0;
	static final double PASSIVE_LEVEL_CORRELATION_S = 30.0;

	// Baffles: ~100° blind cone behind sub (>130° from bow on each side)
	static final double BAFFLE_HALF_ARC = Math.toRadians(130);
	static final double BAFFLE_PENALTY_DB = 20.0;

	// Active sonar
	static final double ACTIVE_PING_SL_DB = 220.0;
	static final int ACTIVE_PING_COOLDOWN_TICKS = 250; // subs: 5 seconds
	static final int TORPEDO_PING_COOLDOWN_TICKS = 50; // torpedoes: 1 second (small transducer, fast cycle)
	static final double TARGET_STRENGTH_DB = 20.0;
	static final double RANGE_NOISE_FRACTION = 0.02; // 2% RMS range noise on active returns
	// Echo amplitude also depends on target reflection and array calibration. It is
	// not a second exact ranging channel alongside the measured time of flight.
	static final double ACTIVE_LEVEL_BIAS_DB = 3.0;
	static final double ACTIVE_LEVEL_WANDER_DB = 1.0;
	static final double ACTIVE_LEVEL_CORRELATION_S = 30.0;

	// Terrain occlusion: per-cell penalties (samples step at half-cell, so halved per sample)
	// Underwater ridge: up to 15 dB per cell of terrain above the sound path
	static final double RIDGE_OCCLUSION_PER_CELL_DB = 15.0;
	static final double RIDGE_FULL_EXCESS = 50.0; // meters above path for max per-cell penalty
	// Island (terrain above sea level): rock is essentially opaque to sound
	static final double ISLAND_OCCLUSION_PER_CELL_DB = 30.0;

	private final Random rng;
	private final long seed;
	private final double maxSubSpeed;
	private final Map<Long, ContactTracker> trackers = new HashMap<>();

	public SonarModel(long seed) {
		this(seed, 15.0);
	}

	public SonarModel(long seed, double maxSubSpeed) {
		this.rng = new Random(seed);
		this.seed = seed;
		this.maxSubSpeed = maxSubSpeed;
	}

	record SonarResult(List<SonarContact> passiveContacts, List<SonarContact> activeReturns, int cooldownTicks) {
	}

	// Classification (blade-rate tonal frequency + active echo extent + speed/broadband)
	private static final double CLASSIFY_MIN_SE_DB = 8.0;
	// Blade-rate frequency scales inversely with propeller/hull diameter: f = k * flowSpeed / halfBeam.
	// Torpedo (halfBeam 0.25 m): ~1100 Hz at 23 m/s, ~108 Hz coasting at 3 m/s (windmilling).
	// Submarine (halfBeam 6.0 m): ~30 Hz at 15 m/s, ~16 Hz at 8 m/s.
	// Surface ship (halfBeam 15.0 m): ~6 Hz at 8 m/s.
	private static final double BLADE_RATE_SPEED_FACTOR = 12.0;
	private static final double COASTING_BLADE_RATE_FACTOR = 0.75;
	private static final double TORPEDO_BLADE_RATE_HZ = 65.0;
	// Surface ship (halfBeam 15.0 m) tops out at ~6.4 Hz at 8 m/s; a submarine cruising at 9+ m/s is >= 18 Hz.
	private static final double SURFACE_SHIP_MAX_BLADE_RATE_HZ = 9.5;
	// Discrete tonal frequency is resolved more tightly than speed (which depends on unknown TPK):
	// ~15% error at 8 dB SE dropping to ~3% at 30 dB SE.
	private static final double TONAL_BASE_ERROR = 0.15;
	private static final double TONAL_GOOD_SE = 30.0;
	// Active echo highlight extent (meters): distinguishes a ~5 m torpedo from a ~75 m+ vessel.
	private static final double TORPEDO_MAX_ECHO_LENGTH_M = 20.0;

	/**
	 * Classify a passive sonar contact from its propeller blade-rate tonal frequency, speed, and
	 * broadband acoustic signature. Requires sufficient signal excess to classify; faint contacts
	 * are UNKNOWN.
	 */
	private static SonarContact.Classification classifyPassive(
		double signalExcess, double estimatedSpeed, double estimatedBladeRateHz, double estimatedSL,
		double estimatedDepth) {
		// Need enough signal to analyse the tonal structure
		if (signalExcess < CLASSIFY_MIN_SE_DB)
			return SonarContact.Classification.UNKNOWN;

		// High-frequency small-propeller blade rate (powered or windmilling coasting torpedo),
		// or high speed when no low-frequency large-screw tonal contradicts it.
		if (estimatedBladeRateHz > TORPEDO_BLADE_RATE_HZ
				|| ((Double.isNaN(estimatedBladeRateHz) || estimatedBladeRateHz <= 0) && estimatedSpeed > 18)) {
			return SonarContact.Classification.TORPEDO;
		}

		// Very loud + moderate speed + low blade rate = surface ship (big slow prop, machinery noise)
		// But only if near the surface: anything deeper than -30m is submerged.
		if (estimatedSL > 108 && estimatedSpeed >= 0 && estimatedSpeed < 12
				&& (Double.isNaN(estimatedBladeRateHz) || estimatedBladeRateHz <= SURFACE_SHIP_MAX_BLADE_RATE_HZ)
				&& (Double.isNaN(estimatedDepth) || estimatedDepth > -30)) {
			return SonarContact.Classification.SURFACE_SHIP;
		}

		// Default: submarine
		return SonarContact.Classification.SUBMARINE;
	}

	/**
	 * Classify an active sonar echo from its highlight extent (hull length), speed, and any paired
	 * passive source-level estimate. Does not depend on target HP or machinery state.
	 */
	private static SonarContact.Classification classifyActive(
		double signalExcess, double estimatedSpeed, double estimatedEchoLengthM, double estimatedSL,
		double estimatedDepth) {
		if (signalExcess < CLASSIFY_MIN_SE_DB)
			return SonarContact.Classification.UNKNOWN;

		// Compact weapon echo (~5 m torpedo vs ~75 m submarine / ~150 m ship) distinguishes even
		// a slow or spent coasting torpedo from a submarine hull.
		if (estimatedEchoLengthM > 0 && estimatedEchoLengthM < TORPEDO_MAX_ECHO_LENGTH_M) {
			return SonarContact.Classification.TORPEDO;
		}
		if (Double.isNaN(estimatedEchoLengthM) && estimatedSpeed > 18) {
			return SonarContact.Classification.TORPEDO;
		}

		if (estimatedSL > 108 && estimatedSpeed >= 0 && estimatedSpeed < 12
				&& (Double.isNaN(estimatedDepth) || estimatedDepth > -30)) {
			return SonarContact.Classification.SURFACE_SHIP;
		}

		return SonarContact.Classification.SUBMARINE;
	}

	static double bladeRateHz(VehicleConfig cfg, double flowSpeed, boolean powered) {
		double halfBeam = Math.max(cfg.hullHalfBeam(), 0.1);
		double slipFactor = powered ? 1.0 : COASTING_BLADE_RATE_FACTOR;
		return BLADE_RATE_SPEED_FACTOR * slipFactor * Math.abs(flowSpeed) / halfBeam;
	}

	static double estimateBladeRateHz(
		VehicleConfig cfg, double flowSpeed, boolean powered, double signalExcess, double unitError) {
		if (signalExcess < CLASSIFY_MIN_SE_DB)
			return Double.NaN;
		double trueHz = bladeRateHz(cfg, flowSpeed, powered);
		if (trueHz <= 0)
			return 0.0;
		double t = Math.clamp((signalExcess - CLASSIFY_MIN_SE_DB) / (TONAL_GOOD_SE - CLASSIFY_MIN_SE_DB), 0, 1);
		double errorFraction = TONAL_BASE_ERROR * (1.0 - t * 0.8); // 0.15 -> 0.03
		double factor = Math.max(0.25, 1.0 + unitError * errorFraction);
		return trueHz * factor;
	}

	private static double estimateEchoLengthMeters(VehicleConfig cfg, double signalExcess, double unitError) {
		if (signalExcess < CLASSIFY_MIN_SE_DB)
			return Double.NaN;
		double trueLength = 2.0 * cfg.hullHalfLength();
		double t = Math.clamp((signalExcess - CLASSIFY_MIN_SE_DB) / (TONAL_GOOD_SE - CLASSIFY_MIN_SE_DB), 0, 1);
		double errorFraction = TONAL_BASE_ERROR * (1.0 - t * 0.8);
		double factor = Math.max(0.25, 1.0 + unitError * errorFraction);
		return trueLength * factor;
	}

	/**
	 * Compute all sonar contacts, including free-swimming torpedoes as sources and listeners.
	 * Returns a map from entity ID to its sonar result.
	 */
	public Map<Integer, SonarResult> computeContacts(
		long tick, List<SubmarineEntity> entities, List<TorpedoEntity> torpedoes, TerrainMap terrain,
		List<ThermalLayer> thermalLayers) {

		// First: compute sub-to-sub contacts using the existing logic
		var results = computeSubToSubContacts(tick, entities, terrain, thermalLayers);

		// Second: submarines hear torpedoes and receive echoes from their own pings
		for (var listener : entities) {
			if (listener.forfeited() || listener.hp() <= 0)
				continue;
			var existing = results.get(listener.id());
			var extraPassive = new ArrayList<>(existing.passiveContacts());
			var extraActive = new ArrayList<>(existing.activeReturns());

			for (var torp : torpedoes) {
				if (!torp.alive() || torp.inTube())
					continue;
				double torpFlowSpeed = Math.hypot(torp.speed(), torp.verticalSpeed());
				boolean torpPowered = !torp.disabled() && torp.actualThrottle() > 0 && torp.fuelRemaining() > 0;
				var contact = passiveDetect(tick, sensorNoiseFor(tick, listener.id(), torp.id()), listener.x(),
						listener.y(), listener.z(), listener.heading(), listener.sourceLevelDb(),
						listener.vehicleConfig().sonarSelfNoiseOffsetDb(), torp.x(), torp.y(), torp.z(),
						torp.sourceLevelDb(), torp.speed(), torpFlowSpeed, torpPowered, torp.vehicleConfig(),
						isPinging(torp), terrain, thermalLayers);
				if (contact != null)
					extraPassive.add(contact);

				if (isPinging(listener)) {
					double bearing = Math.atan2(torp.x() - listener.x(), torp.y() - listener.y());
					double bafflePenalty = isInBaffles(listener.heading(), bearing) ? BAFFLE_PENALTY_DB : 0;
					var ret = activeDetect(tick, sensorNoiseFor(tick, listener.id(), torp.id()), listener.x(),
							listener.y(), listener.z(), listener.sourceLevelDb(),
							listener.vehicleConfig().sonarSelfNoiseOffsetDb(), bafflePenalty, torp.x(), torp.y(),
							torp.z(), torp.speed(), torp.vehicleConfig(), terrain, thermalLayers);
					if (ret != null)
						extraActive.add(ret);
				}
			}

			if (extraPassive.size() > existing.passiveContacts().size()
					|| extraActive.size() > existing.activeReturns().size()) {
				results.put(listener.id(),
						new SonarResult(List.copyOf(extraPassive), List.copyOf(extraActive), existing.cooldownTicks()));
			}
		}

		// Third: compute contacts FOR torpedo listeners (torpedoes hear subs)
		for (var torp : torpedoes) {
			if (!torp.alive() || torp.inTube() || torp.disabled())
				continue;
			var passive = new ArrayList<SonarContact>();
			var active = new ArrayList<SonarContact>();

			// Torpedo passive: bow hydrophone has good isolation (62 dB offset)
			double torpSonarOffset = torp.vehicleConfig().sonarSelfNoiseOffsetDb();
			for (var source : entities) {
				if (source.forfeited() || source.hp() <= 0)
					continue;
				boolean sourcePowered = source.engineClutch() && source.actualThrottle() != 0;
				var contact = passiveDetect(tick, sensorNoiseFor(tick, torp.id(), source.id()), torp.x(), torp.y(),
						torp.z(), torp.heading(), torp.sourceLevelDb(), torpSonarOffset, source.x(), source.y(),
						source.z(), source.sourceLevelDb(), source.speed(), Math.abs(source.speed()), sourcePowered,
						source.vehicleConfig(), isPinging(source), terrain, thermalLayers);
				if (contact != null)
					passive.add(contact);
			}

			// Torpedo active sonar returns
			if (isPinging(torp)) {
				for (var source : entities) {
					// A wreck's machinery is silent, but its solid hull still reflects a ping.
					if (source.forfeited())
						continue;
					var ret = activeDetect(tick, sensorNoiseFor(tick, torp.id(), source.id()), torp.x(), torp.y(),
							torp.z(), torp.sourceLevelDb(), torpSonarOffset, 0, source.x(), source.y(), source.z(),
							source.speed(), source.vehicleConfig(), terrain, thermalLayers);
					if (ret != null)
						active.add(ret);
				}
			}

			results.put(torp.id(),
					new SonarResult(List.copyOf(passive), List.copyOf(active), torp.activeSonarCooldown()));
		}

		// Consume requests only after every listener has observed this tick's pulses.
		// Controllers must see the cooldown that begins with the emitted ping.
		for (var entity : entities) {
			if (isPinging(entity))
				entity.setActiveSonarCooldown(ACTIVE_PING_COOLDOWN_TICKS);
			entity.setPingRequested(false);
			results.computeIfPresent(entity.id(), (id, result) -> new SonarResult(result.passiveContacts(),
					result.activeReturns(), entity.activeSonarCooldown()));
		}
		for (var torp : torpedoes) {
			if (isPinging(torp))
				torp.setActiveSonarCooldown(TORPEDO_PING_COOLDOWN_TICKS);
			torp.clearPingRequested();
			results.computeIfPresent(torp.id(), (id, result) -> new SonarResult(result.passiveContacts(),
					result.activeReturns(), torp.activeSonarCooldown()));
		}

		expireSensorNoise(tick);
		return results;
	}

	private static boolean isPinging(SubmarineEntity entity) {
		return entity.pingRequested() && entity.activeSonarCooldown() <= 0 && !entity.forfeited() && entity.hp() > 0;
	}

	private static boolean isPinging(TorpedoEntity torp) {
		return torp.pingRequested() && torp.activeSonarCooldown() <= 0 && torp.alive() && !torp.inTube()
				&& !torp.disabled();
	}

	public Map<Integer, SonarResult> computeContacts(
		long tick, List<SubmarineEntity> entities, TerrainMap terrain, List<ThermalLayer> thermalLayers) {
		return computeContacts(tick, entities, List.of(), terrain, thermalLayers);
	}

	/**
	 * Passive detection: can listener hear source? Returns contact or null.
	 */
	private SonarContact passiveDetect(
		long tick, SensorNoise noise, double lx, double ly, double lz, double lHeading, double lSLdB,
		double lSonarOffset, double sx, double sy, double sz, double sSLdB, double sSpeed, double sFlowSpeed,
		boolean sPowered, VehicleConfig sConfig, boolean sPinged, TerrainMap terrain,
		List<ThermalLayer> thermalLayers) {
		double distance = Math.sqrt((sx - lx) * (sx - lx) + (sy - ly) * (sy - ly) + (sz - lz) * (sz - lz));
		if (distance < 1.0)
			distance = 1.0;

		double trueBearing = Math.atan2(sx - lx, sy - ly);
		if (trueBearing < 0)
			trueBearing += 2 * Math.PI;

		double tl = transmissionLossDb(distance, new Vec3(lx, ly, lz), new Vec3(sx, sy, sz), terrain, thermalLayers);
		double sl = sSLdB;
		if (sPinged)
			sl = Math.max(sl, ACTIVE_PING_SL_DB);

		double selfNoiseDb = lSLdB - lSonarOffset;
		double nl = Math.max(AMBIENT_NOISE_DB, selfNoiseDb);
		if (isInBaffles(lHeading, trueBearing))
			nl += BAFFLE_PENALTY_DB;

		double se = sl - tl - nl;
		if (se > DETECTION_THRESHOLD_DB) {
			double measuredSe = measuredPassiveStrength(tick, se, noise);
			double bearingError = bearingStdDev(measuredSe);
			double noisyBearing = trueBearing + bearingError * noise.bearing.next(tick, rng);
			noisyBearing = ((noisyBearing % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI);
			// Speed and blade-rate tonal analysis (correlated noise)
			double speedUnitError = noise.speed.next(tick, rng);
			double estSpd = sSpeed > 0 ? estimateTargetSpeed(sSpeed, measuredSe, speedUnitError) : -1;
			double estBladeRateHz = estimateBladeRateHz(sConfig, sFlowSpeed, sPowered, measuredSe, speedUnitError);
			return new SonarContact(noisyBearing, measuredSe, 0, false, estSpd, bearingError, 0, Double.NaN, 0,
					Double.NaN, Double.NaN, classifyPassive(measuredSe, estSpd, estBladeRateHz, sSLdB, Double.NaN));
		}
		return null;
	}

	/**
	 * Passive strength errors for every listener/source pair, plus bearing and speed errors for
	 * pairs without a {@link ContactTracker}. Entries expire after inactivity; the calibration bias
	 * is stable across recreation so losing a contact cannot reroll its amplitude error.
	 */
	private static final class SensorNoise {
		final double levelBiasDb;
		final double activeLevelBiasDb;
		final CorrelatedNoise level = new CorrelatedNoise(PASSIVE_LEVEL_CORRELATION_S,
				ContactTracker.SENSOR_CORRELATED_FRACTION);
		final CorrelatedNoise activeLevel = new CorrelatedNoise(ACTIVE_LEVEL_CORRELATION_S,
				ContactTracker.SENSOR_CORRELATED_FRACTION);
		final CorrelatedNoise bearing = new CorrelatedNoise(ContactTracker.BEARING_CORRELATION_S,
				ContactTracker.SENSOR_CORRELATED_FRACTION);
		final CorrelatedNoise speed = new CorrelatedNoise(ContactTracker.SPEED_CORRELATION_S,
				ContactTracker.SENSOR_CORRELATED_FRACTION);
		long lastTick;

		SensorNoise(double levelBiasDb, double activeLevelBiasDb) {
			this.levelBiasDb = levelBiasDb;
			this.activeLevelBiasDb = activeLevelBiasDb;
		}
	}

	private static final long SENSOR_NOISE_EXPIRY_TICKS = 1500;
	private final Map<Long, SensorNoise> sensorNoise = new HashMap<>();

	private SensorNoise sensorNoiseFor(long tick, int listenerId, int sourceId) {
		var noise = sensorNoise.computeIfAbsent(trackerKey(listenerId, sourceId),
				k -> new SensorNoise(levelBias(k, PASSIVE_LEVEL_BIAS_DB),
						levelBias(k ^ 0xD1B54A32D192ED03L, ACTIVE_LEVEL_BIAS_DB)));
		noise.lastTick = tick;
		return noise;
	}

	private double levelBias(long pairKey, double standardDeviation) {
		// Mix the model seed and pair identity before sampling, independently of tick RNG.
		long mixed = seed + pairKey + 0x9E3779B97F4A7C15L;
		mixed = (mixed ^ (mixed >>> 30)) * 0xBF58476D1CE4E5B9L;
		mixed = (mixed ^ (mixed >>> 27)) * 0x94D049BB133111EBL;
		mixed ^= mixed >>> 31;
		return new Random(mixed).nextGaussian() * standardDeviation;
	}

	private double measuredPassiveStrength(long tick, double trueSe, SensorNoise noise) {
		return Math.max(DETECTION_THRESHOLD_DB,
				trueSe + noise.levelBiasDb + noise.level.next(tick, rng) * PASSIVE_LEVEL_WANDER_DB);
	}

	private double measuredActiveStrength(long tick, double trueSe, SensorNoise noise) {
		// Independent echo calibration prevents subtracting a simultaneously heard
		// known-strength source ping from its echo to cancel the passive measurement error.
		return Math.max(DETECTION_THRESHOLD_DB,
				trueSe + noise.activeLevelBiasDb + noise.activeLevel.next(tick, rng) * ACTIVE_LEVEL_WANDER_DB);
	}

	private static double estimateSourceLevel(double measuredSe, double listenerNoiseDb, double estimatedRange) {
		if (!Double.isFinite(measuredSe) || estimatedRange <= 0)
			return Double.NaN;
		// Only the existing range solution supplies spreading loss. Unknown target depth and
		// path losses cannot be recovered from the signature or from ground-truth coordinates.
		return measuredSe + listenerNoiseDb + SPREADING_COEFFICIENT * Math.log10(estimatedRange);
	}

	private void expireSensorNoise(long tick) {
		sensorNoise.values().removeIf(n -> tick - n.lastTick > SENSOR_NOISE_EXPIRY_TICKS);
	}

	/**
	 * Active sonar return: does the ping illuminate the target? Returns contact or null.
	 */
	private SonarContact activeDetect(
		long tick, SensorNoise noise, double lx, double ly, double lz, double lSLdB, double lSonarOffset,
		double bafflePenalty, double sx, double sy, double sz, double sSpeed, VehicleConfig sConfig, TerrainMap terrain,
		List<ThermalLayer> thermalLayers) {
		double distance = Math.sqrt((sx - lx) * (sx - lx) + (sy - ly) * (sy - ly) + (sz - lz) * (sz - lz));
		if (distance < 1.0)
			distance = 1.0;

		double trueBearing = Math.atan2(sx - lx, sy - ly);
		if (trueBearing < 0)
			trueBearing += 2 * Math.PI;

		double tl = transmissionLossDb(distance, new Vec3(lx, ly, lz), new Vec3(sx, sy, sz), terrain, thermalLayers);

		double selfNoiseDb = lSLdB - lSonarOffset;
		double nl = Math.max(AMBIENT_NOISE_DB, selfNoiseDb) + bafflePenalty;
		double activeSe = ACTIVE_PING_SL_DB - 2 * tl + TARGET_STRENGTH_DB - nl;

		if (activeSe > DETECTION_THRESHOLD_DB) {
			double measuredSe = measuredActiveStrength(tick, activeSe, noise);
			double bearingError = bearingStdDev(measuredSe);
			double noisyBearing = trueBearing + bearingError * rng.nextGaussian();
			noisyBearing = ((noisyBearing % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI);
			double rangeRmsNoise = distance * RANGE_NOISE_FRACTION;
			double noisyRange = distance + rangeRmsNoise * rng.nextGaussian();
			if (noisyRange < 0)
				noisyRange = 10;
			// Estimate target depth from vertical angle + range
			// True depth = listener depth + vertical component of range
			double trueDepthDiff = sz - lz; // positive = target above listener
			double depthNoiseRms = Math.max(0.5, distance * 0.02); // 2% of range, min 0.5m
			double estimatedDepth = lz + trueDepthDiff + depthNoiseRms * rng.nextGaussian();

			double estSpd = sSpeed > 0 ? sSpeed + rng.nextGaussian() * 2 : -1;
			double estEchoLength = estimateEchoLengthMeters(sConfig, measuredSe, rng.nextGaussian());
			// Active sonar reflects off the target; the "source level" is the echo
			// strength, not the target's own noise. Classification uses echo extent, speed,
			// and depth rather than radiated machinery noise.
			return new SonarContact(noisyBearing, measuredSe, noisyRange, true, estSpd, bearingError,
					noisyRange * RANGE_NOISE_FRACTION, Double.NaN, 0, Double.NaN, estimatedDepth,
					classifyActive(measuredSe, estSpd, estEchoLength, Double.NaN, estimatedDepth));
		}
		return null;
	}

	/**
	 * Submarine-to-submarine detection and contact tracking.
	 */
	private Map<Integer, SonarResult> computeSubToSubContacts(
		long tick, List<SubmarineEntity> entities, TerrainMap terrain, List<ThermalLayer> thermalLayers) {

		var results = new HashMap<Integer, SonarResult>();

		for (var listener : entities) {
			if (listener.forfeited() || listener.hp() <= 0) {
				results.put(listener.id(), new SonarResult(List.of(), List.of(), listener.activeSonarCooldown()));
				continue;
			}

			var passive = new ArrayList<SonarContact>();
			var active = new ArrayList<SonarContact>();
			var listenerPos = new Vec3(listener.x(), listener.y(), listener.z());

			// Self-noise: radiated SL minus isolation offset (hydrophones don't hear all own noise)
			double selfNoiseDb = listener.sourceLevelDb() - listener.vehicleConfig().sonarSelfNoiseOffsetDb();
			double nlBase = Math.max(AMBIENT_NOISE_DB, selfNoiseDb);

			// Track which source IDs were observed this tick (for decay)
			var observedSourceIds = new HashSet<Integer>();

			for (var source : entities) {
				if (source.id() == listener.id())
					continue;
				if (source.forfeited())
					continue;

				var sourcePos = new Vec3(source.x(), source.y(), source.z());
				double distance = listenerPos.distanceTo(sourcePos);
				if (distance < 1.0)
					distance = 1.0;

				// Bearing from listener to source (absolute, [0, 2pi))
				double trueBearing = Math.atan2(sourcePos.x() - listenerPos.x(), sourcePos.y() - listenerPos.y());
				if (trueBearing < 0)
					trueBearing += 2 * Math.PI;

				// Transmission loss
				double tl = transmissionLossDb(distance, listenerPos, sourcePos, terrain, thermalLayers);

				// --- Passive detection ---
				double radiatedSl = source.sourceLevelDb();
				double sl = radiatedSl;

				// If the source pinged this tick, their SL is the ping level
				// (everyone hears the ping as a passive contact)
				if (isPinging(source)) {
					sl = Math.max(sl, ACTIVE_PING_SL_DB);
				}

				// Noise level: base + baffle penalty
				boolean inBaffles = isInBaffles(listener.heading(), trueBearing);
				double nl = nlBase;
				if (inBaffles) {
					nl += BAFFLE_PENALTY_DB;
				}

				double se = sl - tl - nl;
				double measuredSe = Double.NaN;
				// Keep wrecks silent to passive sonar without suppressing their physical echo.
				if (source.hp() > 0 && se > DETECTION_THRESHOLD_DB) {
					// Measurement errors are drawn from the tracker's correlated
					// noise processes so consecutive ticks share most of their error.
					var tracker = getOrCreateTracker(listener.id(), source.id());
					measuredSe = measuredPassiveStrength(tick, se, sensorNoiseFor(tick, listener.id(), source.id()));
					double brgStdDev = bearingStdDev(measuredSe);
					double bearingError = tracker.bearingNoise.next(tick, rng) * brgStdDev;
					double reportedBearing = normalizeBearing(trueBearing + bearingError);
					double speedUnitError = tracker.speedNoise.next(tick, rng);
					double estSpeed = estimateTargetSpeed(source.speed(), measuredSe, speedUnitError);
					boolean sourcePowered = source.engineClutch() && source.actualThrottle() != 0;
					double estBladeRateHz = estimateBladeRateHz(source.vehicleConfig(), Math.abs(source.speed()),
							sourcePowered, measuredSe, speedUnitError);

					// Update contact tracker
					if (inBaffles) {
						// Hearing a source keeps its acoustic identity alive, but a degraded
						// bearing does not refresh the range or motion solution.
						tracker.decay(tick, maxSubSpeed);
					}
					tracker.update(tick, reportedBearing, measuredSe, listener.x(), listener.y(), listener.heading(),
							inBaffles, distance, source.x(), source.y(), rng);
					observedSourceIds.add(source.id());

					double estSL = estimateSourceLevel(measuredSe, nl, tracker.estimatedRange());
					passive.add(new SonarContact(reportedBearing, measuredSe, tracker.estimatedRange(), false, estSpeed,
							brgStdDev, tracker.rangeUncertainty(), estSL, tracker.solutionQuality(),
							tracker.estimatedHeading(), Double.NaN,
							classifyPassive(measuredSe, estSpeed, estBladeRateHz, radiatedSl, Double.NaN)));
				}

				// --- Active sonar returns (for the listener's own ping) ---
				if (isPinging(listener)) {
					// Round-trip: 2 * TL
					double activeSe = ACTIVE_PING_SL_DB - 2 * tl + TARGET_STRENGTH_DB - nl;
					if (activeSe > DETECTION_THRESHOLD_DB) {
						double measuredActiveSe = measuredActiveStrength(tick, activeSe,
								sensorNoiseFor(tick, listener.id(), source.id()));
						double activeBrgStdDev = bearingStdDev(measuredActiveSe);
						double bearingError = rng.nextGaussian() * activeBrgStdDev;
						double reportedBearing = normalizeBearing(trueBearing + bearingError);
						double rangeRmsNoise = distance * RANGE_NOISE_FRACTION;
						double rangeNoise = rangeRmsNoise * rng.nextGaussian();
						double reportedRange = Math.max(1.0, distance + rangeNoise);
						double estSpeed = estimateTargetSpeed(source.speed(), measuredActiveSe, rng.nextGaussian());
						double estSL = estimateSourceLevel(measuredSe, nl, reportedRange);
						double depthNoiseRms = Math.max(5.0, distance * 0.05);
						double estimatedDepth = source.z() + depthNoiseRms * rng.nextGaussian();
						double estEchoLength = estimateEchoLengthMeters(source.vehicleConfig(), measuredActiveSe,
								rng.nextGaussian());

						// Update contact tracker from ping
						var tracker = getOrCreateTracker(listener.id(), source.id());
						tracker.updateFromPing(tick, reportedRange);
						observedSourceIds.add(source.id());

						active.add(new SonarContact(reportedBearing, measuredActiveSe, reportedRange, true, estSpeed,
								activeBrgStdDev, reportedRange * RANGE_NOISE_FRACTION, estSL, tracker.solutionQuality(),
								tracker.estimatedHeading(), estimatedDepth,
								classifyActive(measuredActiveSe, estSpeed, estEchoLength, estSL, estimatedDepth)));
					}
				}
			}

			// Decay and expire trackers for this listener
			decayAndExpireTrackers(tick, listener.id(), observedSourceIds);

			results.put(listener.id(),
					new SonarResult(List.copyOf(passive), List.copyOf(active), listener.activeSonarCooldown()));
		}

		return results;
	}

	/**
	 * Post-tick: tick cooldowns only. Ping requests are NOT cleared here. They persist until
	 * sonar's computeContacts processes them on the next tick (sonar runs before the controller, so
	 * a ping requested on tick N must be visible to sonar on tick N+1).
	 */
	public void postTick(List<SubmarineEntity> entities) {
		for (var entity : entities) {
			if (entity.activeSonarCooldown() > 0) {
				entity.setActiveSonarCooldown(entity.activeSonarCooldown() - 1);
			}
		}
	}

	// ── Transmission loss ────────────────────────────────────────────

	static double transmissionLossDb(
		double distance, Vec3 src, Vec3 dst, TerrainMap terrain, List<ThermalLayer> layers) {
		double tl = SPREADING_COEFFICIENT * Math.log10(Math.max(distance, 1.0));
		tl += terrainOcclusionDb(src, dst, terrain);
		tl += thermoclineDb(src.z(), dst.z(), layers);
		return tl;
	}

	static double terrainOcclusionDb(Vec3 src, Vec3 dst, TerrainMap terrain) {
		double dx = dst.x() - src.x();
		double dy = dst.y() - src.y();
		double dist = Math.sqrt(dx * dx + dy * dy);
		if (dist < 1.0)
			return 0;

		// Step at half-cell resolution so no terrain cell is skipped
		double step = terrain.getCellSize() * 0.5;
		int samples = Math.max(2, (int) Math.ceil(dist / step));
		// Each sample represents half a cell, so per-sample penalty is halved
		double ridgePerSample = RIDGE_OCCLUSION_PER_CELL_DB * 0.5;
		double islandPerSample = ISLAND_OCCLUSION_PER_CELL_DB * 0.5;

		double totalDb = 0;
		for (int i = 1; i < samples; i++) {
			double t = (double) i / samples;
			double floor = terrain.elevationAt(src.x() + dx * t, src.y() + dy * t);
			double lineDepth = src.z() + (dst.z() - src.z()) * t;
			if (floor > lineDepth) {
				double excess = floor - lineDepth;
				if (floor >= 0) {
					totalDb += islandPerSample;
				} else {
					totalDb += ridgePerSample * Math.min(excess / RIDGE_FULL_EXCESS, 1.0);
				}
			}
		}
		return totalDb;
	}

	static double thermoclineDb(double srcZ, double dstZ, List<ThermalLayer> layers) {
		double totalDb = 0;
		for (var layer : layers) {
			double top = layer.top();
			double bottom = layer.bottom();
			// Classify each sub's position relative to the gradient band.
			// "Above" = clearly above the layer, "below" = clearly below it,
			// "inside" = within the gradient band.
			boolean srcAbove = srcZ > top;
			boolean srcBelow = srcZ < bottom;
			boolean dstAbove = dstZ > top;
			boolean dstBelow = dstZ < bottom;

			// Same clear side: waveguide bonus
			if ((srcAbove && dstAbove) || (srcBelow && dstBelow)) {
				totalDb -= 2.0;
			} else if (srcAbove != dstAbove && srcBelow != dstBelow) {
				// One is clearly above and the other clearly below: full crossing.
				double tempDiff = layer.gradient();
				double maxPenalty = Math.clamp(3.0 + 0.5 * tempDiff, 5.0, 12.0);
				totalDb += maxPenalty;
			} else {
				// One is inside the band, the other is outside on one side.
				// Partial crossing penalty proportional to fraction traversed.
				double tempDiff = layer.gradient();
				double maxPenalty = Math.clamp(3.0 + 0.5 * tempDiff, 5.0, 12.0);

				if (layer.thickness() < 1.0) {
					totalDb += maxPenalty;
				} else {
					double srcClamped = Math.clamp(srcZ, bottom, top);
					double dstClamped = Math.clamp(dstZ, bottom, top);
					double crossedFraction = Math.abs(srcClamped - dstClamped) / layer.thickness();
					totalDb += maxPenalty * crossedFraction;
				}
			}
		}
		return totalDb;
	}

	// ── Baffles ──────────────────────────────────────────────────────

	static boolean isInBaffles(double listenerHeading, double bearingToSource) {
		double relative = bearingToSource - listenerHeading;
		// Normalize to [-pi, pi]
		relative = relative % (2 * Math.PI);
		if (relative > Math.PI)
			relative -= 2 * Math.PI;
		if (relative < -Math.PI)
			relative += 2 * Math.PI;
		// Baffle zone: bearing from bow > BAFFLE_HALF_ARC
		return Math.abs(relative) > BAFFLE_HALF_ARC;
	}

	// ── Bearing accuracy ─────────────────────────────────────────────

	static double bearingStdDev(double signalExcessDb) {
		return Math.toRadians(Math.clamp(30.0 / signalExcessDb, 0.3, 10.0));
	}

	// ── Blade-rate speed estimation ──────────────────────────────────

	// Minimum SE to attempt blade-rate analysis (below this, tonals are buried in noise)
	private static final double SPEED_EST_MIN_SE = 5.0;
	// At this SE, speed estimate error is ~±50%; at 30 dB SE, ~±5%
	private static final double SPEED_EST_BASE_ERROR = 0.50;
	private static final double SPEED_EST_GOOD_SE = 30.0;

	/**
	 * Estimate target speed from blade-rate tonals. Accuracy depends on signal excess: close range
	 * (high SE) → tight estimate, long range (low SE) → noisy or unavailable.
	 *
	 * @param unitError
	 *            the N(0, 1) error sample to scale; from a {@link CorrelatedNoise} process for
	 *            passive tracking
	 * @return estimated speed in m/s, or -1 if SE too low for analysis
	 */
	static double estimateTargetSpeed(double actualSpeed, double signalExcess, double unitError) {
		if (signalExcess < SPEED_EST_MIN_SE)
			return -1;

		// Error fraction: 50% at threshold, dropping to ~5% at 30 dB SE
		// Linear interpolation clamped to [0.05, 0.50]
		double t = Math.clamp((signalExcess - SPEED_EST_MIN_SE) / (SPEED_EST_GOOD_SE - SPEED_EST_MIN_SE), 0, 1);
		double errorFraction = SPEED_EST_BASE_ERROR * (1.0 - t * 0.9); // 0.50 → 0.05

		double noise = unitError * errorFraction * Math.max(actualSpeed, 1.0);
		return Math.max(0, actualSpeed + noise);
	}

	private static double normalizeBearing(double bearing) {
		bearing = bearing % (2 * Math.PI);
		if (bearing < 0)
			bearing += 2 * Math.PI;
		return bearing;
	}

	// -- Contact tracker management --

	private static long trackerKey(int listenerId, int sourceId) {
		return ((long) listenerId << 32) | (sourceId & 0xFFFFFFFFL);
	}

	private ContactTracker getOrCreateTracker(int listenerId, int sourceId) {
		return trackers.computeIfAbsent(trackerKey(listenerId, sourceId), k -> new ContactTracker());
	}

	private void decayAndExpireTrackers(long tick, int listenerId, Set<Integer> observedSourceIds) {
		var iter = trackers.entrySet().iterator();
		while (iter.hasNext()) {
			var entry = iter.next();
			long key = entry.getKey();
			int keyListenerId = (int) (key >> 32);
			if (keyListenerId != listenerId)
				continue;

			int keySourceId = (int) key;
			var tracker = entry.getValue();

			if (!observedSourceIds.contains(keySourceId)) {
				tracker.decay(tick, maxSubSpeed);
			}
			if (tracker.isExpired(tick)) {
				iter.remove();
			}
		}
	}
}
