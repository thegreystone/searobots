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
import java.util.ArrayList;
import java.util.List;

public final class SubmarineEntity implements SubmarineOutput {

	public static final int MAX_NAME_LENGTH = 40;
	public static final int MAX_STATUS_LENGTH = 40;
	public static final int MAX_LABEL_LENGTH = 40;
	public static final int MAX_CONTACT_ESTIMATES_PER_TICK = 32;
	public static final int MAX_WAYPOINTS_PER_TICK = 256;
	public static final int MAX_STRATEGIC_WAYPOINTS_PER_TICK = 32;
	public static final int MAX_MISSION_DATA_LENGTH = 4096;

	private final VehicleConfig vehicleConfig;
	private final int id;
	private final SubmarineController controller;
	// sanitized display name and two-letter sail code, fixed for the match
	private final String displayName;
	private final String shortName;
	private final Color color;
	private final int maxHp;

	// state
	private double x, y, z;
	private double heading;
	private double pitch;
	private double speed;
	private double verticalSpeed;
	private int hp;
	private boolean forfeited;
	private String forfeitReason = "";
	private double noiseLevel;
	private double sourceLevelDb; // radiated noise in dB, computed by physics
	private double actualBallast = 0.5; // physical ballast state (lags behind commanded)
	private double previousActualBallast = 0.5; // for tracking ballast change rate
	private double actualThrottle; // physical engine state (lags behind commanded)
	private double swaySpeed; // lateral water-relative velocity, including collision impulses (m/s)
	private double yawRate; // angular velocity around vertical axis (rad/s)
	private double pitchRate; // angular velocity around lateral axis (rad/s)
	private double wreckFloodFraction; // fraction of continued hull flooding after destruction

	// sonar state
	private boolean pingRequested;
	private int activeSonarCooldown;

	// actuators (written by controller each tick)
	private double rudder; // commanded (-1..1)
	private double actualRudder; // slew-limited actual position
	private double sternPlanes; // commanded (-1..1)
	private double actualSternPlanes; // slew-limited actual position
	private double throttle;
	private double ballast = 0.5;
	private boolean engineClutch = true; // true = engaged
	private String status = "";

	// contact estimates (published by controller, cleared each tick)
	private final List<ContactEstimate> contactEstimates = new ArrayList<>();

	// navigation waypoints (published by controller, cleared each tick)
	private final List<Waypoint> waypoints = new ArrayList<>();

	// strategic waypoints (published by controller, cleared each tick)
	private final List<SubmarineSnapshot.StrategicWaypointViz> strategicWaypoints = new ArrayList<>();

	// firing solution (published by controller, cleared each tick)
	private FiringSolution firingSolution;

	// explosion events (written by SimulationLoop, drained and delivered to controller next tick)
	private final List<ExplosionEvent> pendingExplosionEvents = new ArrayList<>();

	// torpedo state
	private int torpedoesRemaining;
	private TorpedoLaunchCommand pendingTorpedoLaunch;
	private int launchTransientTicks; // noise spike after launch

	public SubmarineEntity(VehicleConfig vehicleConfig, int id, SubmarineController controller, Vec3 spawn,
			double heading, Color color, int maxHp) {
		this(vehicleConfig, id, controller, null, spawn, heading, color, maxHp);
	}

	public SubmarineEntity(VehicleConfig vehicleConfig, int id, SubmarineController controller, String displayName,
			Vec3 spawn, double heading, Color color, int maxHp) {
		this.vehicleConfig = vehicleConfig;
		this.id = id;
		this.controller = controller;
		String sanitizedOverride = (displayName != null && !displayName.isBlank())
				? sanitizeText(displayName, MAX_NAME_LENGTH) : "";
		this.displayName = !sanitizedOverride.isEmpty() ? sanitizedOverride : resolveDisplayName(controller);
		// Some tests drive an entity without a controller
		this.shortName = controller == null ? "XX"
				: SubmarineSnapshot.toShortName(safeShortName(controller, this.displayName), this.displayName);
		this.color = color;
		this.maxHp = maxHp;
		this.hp = maxHp;
		this.x = spawn.x();
		this.y = spawn.y();
		this.z = vehicleConfig.surfaceLocked() ? 0 : spawn.z();
		this.heading = heading;
	}

	static String resolveDisplayName(SubmarineController controller) {
		if (controller == null)
			return "Submarine";
		String raw = null;
		try {
			raw = controller.name();
		} catch (RuntimeException ignored) {
			// fall back to class simple name
		}
		if (raw == null || raw.isBlank()) {
			raw = controller.getClass().getSimpleName();
		}
		if (raw == null || raw.isBlank()) {
			return "Submarine";
		}
		String sanitized = sanitizeText(raw, MAX_NAME_LENGTH);
		return sanitized.isEmpty() ? "Submarine" : sanitized;
	}

	private static String safeShortName(SubmarineController controller, String fallback) {
		try {
			return controller.shortName();
		} catch (RuntimeException ignored) {
			return fallback;
		}
	}

	static String sanitizeText(String value, int maxLen) {
		if (value == null || value.isEmpty())
			return "";
		var sb = new StringBuilder(Math.min(value.length(), maxLen));
		for (int i = 0; i < value.length() && sb.length() < maxLen; i++) {
			char c = value.charAt(i);
			if (c == '\t' || c == '\r' || c == '\n') {
				sb.append(' ');
			} else if (!Character.isISOControl(c)) {
				sb.append(c);
			}
		}
		return sb.toString().trim();
	}

	public VehicleConfig vehicleConfig() {
		return vehicleConfig;
	}

	/**
	 * Living surface ships stay at their waterline; wrecks retain their ship geometry but can sink.
	 */
	public boolean surfaceConstrained() {
		return vehicleConfig.surfaceLocked() && hp > 0;
	}

	double wreckFloodFraction() {
		return wreckFloodFraction;
	}

	void setWreckFloodFraction(double fraction) {
		wreckFloodFraction = Math.clamp(fraction, 0, 1);
	}

	// ── SubmarineOutput ──

	/**
	 * Returns a delegating {@link SubmarineOutput} view that exposes only the controller output
	 * contract and cannot be cast back to {@link SubmarineEntity}.
	 */
	public SubmarineOutput createOutput() {
		return new SubmarineOutput() {
			@Override
			public void setRudder(double value) {
				SubmarineEntity.this.setRudder(value);
			}

			@Override
			public void setSternPlanes(double value) {
				SubmarineEntity.this.setSternPlanes(value);
			}

			@Override
			public void setThrottle(double value) {
				SubmarineEntity.this.setThrottle(value);
			}

			@Override
			public void setBallast(double value) {
				SubmarineEntity.this.setBallast(value);
			}

			@Override
			public void setStatus(String status) {
				SubmarineEntity.this.setStatus(status);
			}

			@Override
			public void activeSonarPing() {
				SubmarineEntity.this.activeSonarPing();
			}

			@Override
			public void publishContactEstimate(ContactEstimate estimate) {
				SubmarineEntity.this.publishContactEstimate(estimate);
			}

			@Override
			public void publishWaypoint(Waypoint waypoint) {
				SubmarineEntity.this.publishWaypoint(waypoint);
			}

			@Override
			public void publishFiringSolution(FiringSolution solution) {
				SubmarineEntity.this.publishFiringSolution(solution);
			}

			@Override
			public void launchTorpedo(TorpedoLaunchCommand command) {
				SubmarineEntity.this.launchTorpedo(command);
			}

			@Override
			public void setEngineClutch(boolean engaged) {
				SubmarineEntity.this.setEngineClutch(engaged);
			}

			@Override
			public void publishStrategicWaypoint(Waypoint waypoint, Purpose purpose) {
				SubmarineEntity.this.publishStrategicWaypoint(waypoint, purpose);
			}
		};
	}

	@Override
	public void setRudder(double value) {
		if (!Double.isFinite(value))
			return;
		this.rudder = Math.clamp(value, -1, 1);
	}

	@Override
	public void setSternPlanes(double value) {
		if (!Double.isFinite(value))
			return;
		this.sternPlanes = Math.clamp(value, -1, 1);
	}

	@Override
	public void setThrottle(double value) {
		if (!Double.isFinite(value))
			return;
		this.throttle = Math.clamp(value, -1, 1);
	}

	@Override
	public void setBallast(double value) {
		if (!Double.isFinite(value))
			return;
		this.ballast = Math.clamp(value, 0, 1);
	}

	@Override
	public void activeSonarPing() {
		if (activeSonarCooldown <= 0) {
			this.pingRequested = true;
		}
	}

	@Override
	public void setStatus(String status) {
		this.status = sanitizeText(status, MAX_STATUS_LENGTH);
	}

	@Override
	public void publishContactEstimate(ContactEstimate estimate) {
		if (estimate != null && contactEstimates.size() < MAX_CONTACT_ESTIMATES_PER_TICK) {
			String label = estimate.label();
			if (label.length() > MAX_LABEL_LENGTH) {
				estimate = new ContactEstimate(estimate.x(), estimate.y(), estimate.confidence(),
						estimate.contactAlive(), estimate.uncertaintyRadius(), estimate.estimatedHeading(),
						estimate.estimatedSpeed(), sanitizeText(label, MAX_LABEL_LENGTH));
			}
			contactEstimates.add(estimate);
		}
	}

	@Override
	public void publishWaypoint(Waypoint waypoint) {
		if (waypoint != null && waypoints.size() < MAX_WAYPOINTS_PER_TICK) {
			waypoints.add(waypoint);
		}
	}

	@Override
	public void publishFiringSolution(FiringSolution solution) {
		this.firingSolution = solution;
	}

	@Override
	public void launchTorpedo(TorpedoLaunchCommand command) {
		if (torpedoesRemaining > 0 && command != null && pendingTorpedoLaunch == null) {
			pendingTorpedoLaunch = command;
			torpedoesRemaining--;
			launchTransientTicks = 75; // ~1.5 seconds noise spike
		}
	}

	@Override
	public void publishStrategicWaypoint(Waypoint waypoint, Purpose purpose) {
		if (waypoint != null && purpose != null && strategicWaypoints.size() < MAX_STRATEGIC_WAYPOINTS_PER_TICK) {
			strategicWaypoints.add(new SubmarineSnapshot.StrategicWaypointViz(waypoint, purpose));
		}
	}

	@Override
	public void setEngineClutch(boolean engaged) {
		this.engineClutch = engaged;
	}

	public boolean engineClutch() {
		return engineClutch;
	}

	// ── accessors ──

	public int id() {
		return id;
	}

	public String name() {
		return displayName;
	}

	public SubmarineController controller() {
		return controller;
	}

	public Color color() {
		return color;
	}

	public double x() {
		return x;
	}

	public double y() {
		return y;
	}

	public double z() {
		return z;
	}

	public double heading() {
		return heading;
	}

	public double pitch() {
		return pitch;
	}

	public double speed() {
		return speed;
	}

	public double verticalSpeed() {
		return verticalSpeed;
	}

	public int hp() {
		return hp;
	}

	public int maxHp() {
		return maxHp;
	}

	public boolean forfeited() {
		return forfeited;
	}

	public String forfeitReason() {
		return forfeitReason;
	}

	public String displayName() {
		return displayName;
	}

	public double noiseLevel() {
		return noiseLevel;
	}

	public double sourceLevelDb() {
		return sourceLevelDb;
	}

	public double actualBallast() {
		return actualBallast;
	}

	public double previousActualBallast() {
		return previousActualBallast;
	}

	public boolean pingRequested() {
		return pingRequested;
	}

	public int activeSonarCooldown() {
		return activeSonarCooldown;
	}

	// Torpedo launch
	public int torpedoesRemaining() {
		return torpedoesRemaining;
	}

	public void setTorpedoesRemaining(int n) {
		torpedoesRemaining = n;
	}

	public TorpedoLaunchCommand pendingTorpedoLaunch() {
		return pendingTorpedoLaunch;
	}

	public void clearPendingTorpedoLaunch() {
		pendingTorpedoLaunch = null;
	}

	public int launchTransientTicks() {
		return launchTransientTicks;
	}

	public void decrementLaunchTransient() {
		if (launchTransientTicks > 0)
			launchTransientTicks--;
	}

	public double rudder() {
		return rudder;
	}

	public double actualRudder() {
		return actualRudder;
	}

	public void setActualRudder(double v) {
		actualRudder = v;
	}

	public double sternPlanes() {
		return sternPlanes;
	}

	public double actualSternPlanes() {
		return actualSternPlanes;
	}

	public void setActualSternPlanes(double v) {
		actualSternPlanes = v;
	}

	public double throttle() {
		return throttle;
	}

	public double ballast() {
		return ballast;
	}

	public String status() {
		return status;
	}

	public List<ContactEstimate> contactEstimates() {
		return List.copyOf(contactEstimates);
	}

	public void clearContactEstimates() {
		contactEstimates.clear();
	}

	public List<Waypoint> waypoints() {
		return List.copyOf(waypoints);
	}

	public void clearWaypoints() {
		waypoints.clear();
	}

	public List<SubmarineSnapshot.StrategicWaypointViz> strategicWaypoints() {
		return List.copyOf(strategicWaypoints);
	}

	public void clearStrategicWaypoints() {
		strategicWaypoints.clear();
	}

	public FiringSolution firingSolution() {
		return firingSolution;
	}

	public void clearFiringSolution() {
		firingSolution = null;
	}

	public void addExplosionEvent(ExplosionEvent event) {
		pendingExplosionEvents.add(event);
	}

	public List<ExplosionEvent> drainExplosionEvents() {
		if (pendingExplosionEvents.isEmpty())
			return List.of();
		var result = List.copyOf(pendingExplosionEvents);
		pendingExplosionEvents.clear();
		return result;
	}

	public void setX(double x) {
		this.x = x;
	}

	public void setY(double y) {
		this.y = y;
	}

	public void setZ(double z) {
		this.z = z;
	}

	public void setHeading(double heading) {
		this.heading = heading;
	}

	public void setPitch(double pitch) {
		this.pitch = pitch;
	}

	public void setSpeed(double speed) {
		this.speed = speed;
	}

	public void setVerticalSpeed(double vs) {
		this.verticalSpeed = vs;
	}

	public void setHp(int hp) {
		this.hp = hp;
	}

	public void setForfeited(boolean f) {
		this.forfeited = f;
	}

	public void forfeit(String reason) {
		this.forfeited = true;
		if (this.forfeitReason.isEmpty() && reason != null && !reason.isBlank()) {
			this.forfeitReason = sanitizeText(reason, 200);
		}
	}

	public void setNoiseLevel(double n) {
		this.noiseLevel = n;
	}

	public void setSourceLevelDb(double db) {
		this.sourceLevelDb = db;
	}

	public void setActualBallast(double b) {
		this.actualBallast = b;
	}

	public void setPreviousActualBallast(double b) {
		this.previousActualBallast = b;
	}

	public double actualThrottle() {
		return actualThrottle;
	}

	public void setActualThrottle(double t) {
		this.actualThrottle = t;
	}

	public double swaySpeed() {
		return swaySpeed;
	}

	public void setSwaySpeed(double s) {
		this.swaySpeed = s;
	}

	public double yawRate() {
		return yawRate;
	}

	public void setYawRate(double r) {
		this.yawRate = r;
	}

	public double pitchRate() {
		return pitchRate;
	}

	public void setPitchRate(double r) {
		this.pitchRate = r;
	}

	public void setPingRequested(boolean p) {
		this.pingRequested = p;
	}

	public void setActiveSonarCooldown(int ticks) {
		this.activeSonarCooldown = ticks;
	}

	public Pose pose() {
		return new Pose(new Vec3(x, y, z), heading, pitch, 0);
	}

	public Velocity velocity() {
		double vx = speed * Math.sin(heading) * Math.cos(pitch) + swaySpeed * Math.cos(heading);
		double vy = speed * Math.cos(heading) * Math.cos(pitch) - swaySpeed * Math.sin(heading);
		double vz = speed * Math.sin(pitch) + verticalSpeed;
		// The surface clips upward translation while still allowing an immediate dive.
		if (surfaceConstrained()) {
			vz = 0;
		} else if (z >= 0) {
			vz = Math.min(0, vz);
		}
		return new Velocity(new Vec3(vx, vy, vz), new Vec3(0, pitchRate, yawRate));
	}

	public SubmarineSnapshot snapshot() {
		return new SubmarineSnapshot(id, displayName, shortName, pose(), velocity(), speed, color, forfeited, hp,
				noiseLevel, sourceLevelDb, throttle, rudder, sternPlanes, status, pingRequested, torpedoesRemaining,
				contactEstimates(), waypoints(), strategicWaypoints(), firingSolution, vehicleConfig.surfaceLocked());
	}

	public SubmarineState state() {
		return new SubmarineState(pose(), velocity(), speed, hp, torpedoesRemaining);
	}
}
