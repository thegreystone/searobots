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

import se.hirt.searobots.api.Pose;
import se.hirt.searobots.api.Velocity;

import java.awt.*;

/**
 * Immutable snapshot of a torpedo's state for viewer rendering and replay.
 */
public record TorpedoSnapshot(int id, int ownerId, Pose pose, Velocity velocity, double speed, Color color,
		double fuelRemaining, boolean detonated, boolean alive, double sourceLevelDb, boolean pingRequested,
		double targetX, double targetY, double targetZ,
		// Guidance diagnostics (NaN if not published by controller)
		double diagEstX, double diagEstY, double diagEstZ, double diagEstHeading, double diagEstSpeed, double diagIntX,
		double diagIntY, double diagIntZ, String diagPhase, int hp, double controlAuthority, double detonationYield) {

	public static final int DEFAULT_MAX_HP = 250;

	public TorpedoSnapshot(int id, int ownerId, Pose pose, Velocity velocity, double speed, Color color,
			double fuelRemaining, boolean detonated, boolean alive, double sourceLevelDb, boolean pingRequested,
			double targetX, double targetY, double targetZ, double diagEstX, double diagEstY, double diagEstZ,
			double diagEstHeading, double diagEstSpeed, double diagIntX, double diagIntY, double diagIntZ,
			String diagPhase) {
		this(id, ownerId, pose, velocity, speed, color, fuelRemaining, detonated, alive, sourceLevelDb, pingRequested,
				targetX, targetY, targetZ, diagEstX, diagEstY, diagEstZ, diagEstHeading, diagEstSpeed, diagIntX,
				diagIntY, diagIntZ, diagPhase, DEFAULT_MAX_HP, 1.0, 1.0);
	}
}
