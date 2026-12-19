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
import se.hirt.searobots.api.*;
import se.hirt.searobots.engine.ships.DefaultAttackSub;
import se.hirt.searobots.engine.ships.SimpleTorpedoController;

import java.awt.Color;
import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class TorpedoBlastDamageTest {

	private static final MatchConfig CONFIG = MatchConfig.withDefaults(29L);

	@Test
	void outerBlastZoneDeflectsTrajectoryWhileKeepingFinsIntact() {
		// Donor bow at (0, 2.5, -100); trailer bow at (6, -34.5, -100) -> ~37 m distance (< 125 dmg)
		var donor = armedTorpedo(1000, new Vec3(0, 0, -100), 0.0);
		var lateral = armedTorpedo(1001, new Vec3(6, -37.0, -100), 0.0);
		var collinear = armedTorpedo(1002, new Vec3(0, -39.0, -100), 0.0);

		SimulationLoop.handleDetonation(donor, List.of(), List.of(donor, lateral, collinear), CONFIG, false, 1.0);

		assertTrue(
				lateral.hp() < TorpedoEntity.DEFAULT_MAX_HP
						&& lateral.hp() >= TorpedoEntity.CONTROL_DAMAGE_THRESHOLD_HP,
				"Outer blast zone should chip HP without crossing fin-damage threshold, got hp=" + lateral.hp());
		assertEquals(1.0, lateral.controlAuthority(), 1e-9, "Fins should remain at 100% authority in outer shock zone");
		assertFalse(lateral.disabled());
		assertFalse(lateral.isCookingOff());
		assertTrue(lateral.velocity().linear().x() > 0.30 && lateral.driftVx() > 0.12,
				"Starboard-offset torpedo should pick up outward starboard velocity and slip, vx="
						+ lateral.velocity().linear().x() + ", driftVx=" + lateral.driftVx());
		assertTrue(lateral.heading() > 0.004 && lateral.heading() < Math.PI,
				"Starboard-offset torpedo should kick starboard immediately, heading=" + lateral.heading());
		assertTrue(lateral.yawRate() > 0.10, "Shockwave should impart starboard angular yaw rate");
		assertTrue(lateral.speed() < 23.0, "Head-on shock component should brake forward speed");

		var physics = new TorpedoPhysics();
		for (int i = 0; i < 25; i++) {
			physics.step(lateral, 0.02, null, null, null);
			physics.step(collinear, 0.02, null, null, null);
		}
		assertTrue(lateral.heading() > Math.toRadians(4.0) && lateral.heading() < Math.PI,
				"Starboard-offset torpedo should deflect noticeably starboard over 0.5s, headingDeg="
						+ Math.toDegrees(lateral.heading()));
		assertTrue(lateral.x() > 6.5,
				"Outward slip + deflected heading should displace torpedo starboard, x=" + lateral.x());

		// Even a dead-collinear tailgating torpedo broaches off-boresight across the turbulent blast cavity
		double collinearDeviation = Math.min(collinear.heading(), 2 * Math.PI - collinear.heading());
		assertTrue(collinearDeviation > Math.toRadians(2.0) || Math.abs(collinear.pitch()) > Math.toRadians(1.5),
				"Collinear trailing torpedo should broach off-axis through the blast cavity");
	}

	@Test
	void blastAheadLeftAndAbovePushesOutwardAndDeflectsPoseDownAndRight() {
		// Acceptor at (0, 0, -100) travelling due North (heading = 0, pitch = 0, speed = 23 m/s -> v0 = (0, 23, 0)).
		// Donor warhead bow detonates at (-12, +24, -88): ahead (+Y), to the left (-X), and above (+Z).
		var acceptor = armedTorpedo(1001, new Vec3(0, 0, -100), 0.0);
		Vec3 vBefore = acceptor.velocity().linear();
		var donor = armedTorpedo(1000, new Vec3(-12.0, 21.5, -88.0), 0.0); // bow is +2.5m North -> (-12, 24, -88)

		SimulationLoop.handleDetonation(donor, List.of(), List.of(donor, acceptor), CONFIG, false, 1.0);

		Vec3 vAfter = acceptor.velocity().linear();
		Vec3 dv = vAfter.subtract(vBefore);
		assertTrue(dv.x() > 1.2, "Blast to the left (-X) must push 3D velocity right (+X), got dv.x=" + dv.x());
		assertTrue(dv.y() < -3.0, "Blast ahead (+Y) must brake forward velocity (-Y), got dv.y=" + dv.y());
		assertTrue(dv.z() < -1.2, "Blast above (+Z) must push 3D velocity downward (-Z), got dv.z=" + dv.z());

		// Pose and angular rates must immediately kick downward and to the right
		assertTrue(acceptor.heading() > 0.01 && acceptor.heading() < Math.PI / 2,
				"Pose heading should kick right (+heading), got deg=" + Math.toDegrees(acceptor.heading()));
		assertTrue(acceptor.pitch() < -0.01,
				"Pose pitch should kick downward (-pitch), got deg=" + Math.toDegrees(acceptor.pitch()));
		assertTrue(acceptor.yawRate() > 0.3, "Yaw rate should turn right, got " + acceptor.yawRate());
		assertTrue(acceptor.pitchRate() < -0.3, "Pitch rate should pitch downward, got " + acceptor.pitchRate());

		// Step 0.6s (30 ticks) of 3D hydrodynamics with neutral controls: verify outward shove + tangent alignment
		double initialDrift = Math.hypot(acceptor.driftVx(), Math.hypot(acceptor.driftVy(), acceptor.driftVz()));
		assertTrue(initialDrift > 1.5, "Initial 3D transverse slip should carry outward momentum");
		var physics = new TorpedoPhysics();
		for (int i = 0; i < 30; i++) {
			physics.step(acceptor, 0.02, null, null, null);
		}
		double remainingDrift = Math.hypot(acceptor.driftVx(), Math.hypot(acceptor.driftVy(), acceptor.driftVz()));
		assertTrue(acceptor.x() > 1.8, "Torpedo should translate outward to the right (+X), got x=" + acceptor.x());
		assertTrue(acceptor.z() < -101.8, "Torpedo should translate outward downward (-Z), got z=" + acceptor.z());
		assertTrue(acceptor.heading() > Math.toRadians(12.0) && acceptor.heading() < Math.PI / 2,
				"Pose should deflect substantially to the right, got headingDeg=" + Math.toDegrees(acceptor.heading()));
		assertTrue(acceptor.pitch() < -Math.toRadians(10.0),
				"Pose should deflect substantially downward, got pitchDeg=" + Math.toDegrees(acceptor.pitch()));
		assertTrue(remainingDrift < initialDrift * 0.35,
				"Broadside water drag should damp transient lateral slip smoothly (" + remainingDrift + " vs "
						+ initialDrift + ")");
	}

	@Test
	void abeamAndAsternBlastsObeyVectorMomentumAndDifferentialDeflection() {
		// 1. Pure abeam-left blast at (-26, 0, -100): pushes strongly right (+X) with minimal longitudinal speed change
		var abeamTorp = armedTorpedo(1001, new Vec3(0, 0, -100), 0.0);
		var abeamDonor = armedTorpedo(1000, new Vec3(-26.0, -2.5, -100.0), 0.0); // bow at (-26, 0, -100)
		Vec3 abeamV0 = abeamTorp.velocity().linear();
		SimulationLoop.handleDetonation(abeamDonor, List.of(), List.of(abeamDonor, abeamTorp), CONFIG, false, 1.0);
		Vec3 abeamDv = abeamTorp.velocity().linear().subtract(abeamV0);
		assertTrue(abeamDv.x() > 3.0, "Abeam-left blast must shove strongly right (+X), got dv.x=" + abeamDv.x());
		assertEquals(0.0, abeamDv.y(), 0.35, "Purely abeam blast should barely alter North velocity component");

		var physics = new TorpedoPhysics();
		for (int i = 0; i < 30; i++) {
			physics.step(abeamTorp, 0.02, null, null, null);
		}
		assertTrue(abeamTorp.x() > 2.5, "Abeam blast should bodily shove torpedo right, got x=" + abeamTorp.x());
		assertTrue(abeamTorp.heading() > Math.toRadians(8.0) && abeamTorp.heading() < Math.PI / 2,
				"Crossflow weathervaning should turn nose away from abeam blast, got headingDeg="
						+ Math.toDegrees(abeamTorp.heading()));

		// 2. Astern-left-above blast at (-12, -24, -88) vs symmetric ahead-left-above at (-12, +24, -88):
		// Astern blast accelerates forward speed (> 23 m/s) and deflects pose more gently than an ahead blast.
		var aheadTorp = armedTorpedo(1003, new Vec3(0, 0, -100), 0.0);
		var aheadDonor = armedTorpedo(1002, new Vec3(-12.0, 21.5, -88.0), 0.0);
		SimulationLoop.handleDetonation(aheadDonor, List.of(), List.of(aheadDonor, aheadTorp), CONFIG, false, 1.0);

		var asternTorp = armedTorpedo(1005, new Vec3(0, 0, -100), 0.0);
		var asternDonor = armedTorpedo(1004, new Vec3(-12.0, -26.5, -88.0), 0.0); // bow at (-12, -24, -88)
		SimulationLoop.handleDetonation(asternDonor, List.of(), List.of(asternDonor, asternTorp), CONFIG, false, 1.0);

		assertTrue(asternTorp.speed() > 26.0,
				"Astern blast must surge torpedo speed above 23 m/s, got " + asternTorp.speed());
		assertTrue(aheadTorp.speed() < 19.0,
				"Ahead blast must brake torpedo speed below 23 m/s, got " + aheadTorp.speed());
		for (int i = 0; i < 25; i++) {
			physics.step(aheadTorp, 0.02, null, null, null);
			physics.step(asternTorp, 0.02, null, null, null);
		}
		assertTrue(asternTorp.heading() > 0.01 && asternTorp.heading() < aheadTorp.heading(),
				"Astern blast should deflect heading outward more gently than ahead blast ("
						+ Math.toDegrees(asternTorp.heading()) + " vs " + Math.toDegrees(aheadTorp.heading()) + ")");
	}

	@Test
	void moderateBlastCripplesControlSurfacesWithBentFinBias() {
		// ~30 m from donor bow (0, 2.5, -100) -> ~192 dmg -> ~58/250 HP (< 125 fin threshold)
		var donor = armedTorpedo(1000, new Vec3(0, 0, -100), 0.0);
		var crippled = armedTorpedo(1001, new Vec3(8, -28.5, -100), 0.0);

		SimulationLoop.handleDetonation(donor, List.of(), List.of(donor, crippled), CONFIG, false, 1.0);

		assertTrue(crippled.hp() > 0 && crippled.hp() < TorpedoEntity.CONTROL_DAMAGE_THRESHOLD_HP,
				"Moderate blast should leave torpedo alive below 50% HP, got hp=" + crippled.hp());
		assertTrue(crippled.controlAuthority() > 0.15 && crippled.controlAuthority() < 0.90,
				"Fin authority should degrade proportionally, got " + crippled.controlAuthority());
		assertTrue(Math.abs(crippled.rudderBias()) > 0.15,
				"Blast shock should bend rudder with permanent trim bias, got " + crippled.rudderBias());
		assertFalse(crippled.disabled());

		// Neutral controller commands should still veer due to bent-fin trim bias (over 4s given 10s yaw tau at speed)
		crippled.setYawRate(0);
		crippled.setHeading(0);
		var out = crippled.createOutput();
		out.setRudder(0);
		out.setSternPlanes(0);
		out.setThrottle(1.0);
		var physics = new TorpedoPhysics();
		for (int i = 0; i < 200; i++) {
			physics.step(crippled, 0.02, null, null, null);
		}
		assertTrue(Math.abs(crippled.actualRudder()) > 0.15,
				"Bent fin bias should deflect actual rudder even when controller commands neutral");
		assertTrue(Math.abs(crippled.yawRate()) > 0.015,
				"Bent fin bias should cause continuous veer, got yawRate=" + crippled.yawRate());
	}

	@Test
	void heavyBlastOutsideFlashEnvelopeDisablesTorpedoToSinkSilentlyWithoutBlockingMatchEnd() {
		// ~22 m from donor bow (0, 2.5, -100) -> ~376 dmg -> 0/250 HP, but < 625 sympathetic ignition threshold
		var donor = armedTorpedo(1000, new Vec3(0, 0, -100), 0.0);
		var knockedOut = armedTorpedo(1001, new Vec3(4, -21.5, -100), 0.0);

		SimulationLoop.handleDetonation(donor, List.of(), List.of(donor, knockedOut), CONFIG, false, 1.0);

		assertEquals(0, knockedOut.hp());
		assertTrue(knockedOut.disabled(), "0 HP outside flash core should disable torpedo");
		assertFalse(knockedOut.isCookingOff(), "Outside ~14 m flash core, PBX warhead must not ignite");
		assertTrue(knockedOut.alive() && !knockedOut.detonated(), "Disabled torpedo stays in water to coast and sink");
		assertEquals(0.0, knockedOut.controlAuthority(), 1e-9);
		assertEquals(0.0, knockedOut.actualThrottle(), 1e-9);

		// Proximity fuse must be inert on a disabled dud even right against an enemy hull
		var nearbySub = new SubmarineEntity(VehicleConfig.submarine(), 1, new DefaultAttackSub(),
				new Vec3(knockedOut.x(), knockedOut.y() + 4, knockedOut.z()), 0, Color.RED, 1000);
		SimulationLoop.checkProximityFuse(knockedOut, List.of(nearbySub), List.of(knockedOut), CONFIG, 500);
		assertFalse(knockedOut.detonated(), "Disabled dud fuze must never trigger");
		assertEquals(1000, nearbySub.hp());

		// An inert sinking dud must not prevent matchDecided once only one submarine survives
		var deadSub = new SubmarineEntity(VehicleConfig.submarine(), 0, new DefaultAttackSub(), new Vec3(-500, 0, -100),
				0, Color.GREEN, 1000);
		deadSub.setHp(0);
		assertTrue(SimulationLoop.matchDecided(List.of(deadSub, nearbySub), List.of(knockedOut)),
				"Inert sinking dud cannot alter match outcome and must not block matchDecided");

		// Step physics over a shallow -135 m flat seafloor: dud coasts below 3 m/s, sinks nose-down, and breaks up silently
		double[] elev = {-135, -135, -135, -135};
		var floor = new TerrainMap(elev, 2, 2, -2000, -2000, 4000);
		var physics = new TorpedoPhysics();
		for (int i = 0; i < 2000 && knockedOut.alive(); i++) {
			physics.step(knockedOut, 0.02, floor, null, null);
		}
		assertFalse(knockedOut.alive(), "Disabled dud should terminate on reaching the seabed");
		assertFalse(knockedOut.detonated(), "Disabled dud hitting the seabed must break up silently without exploding");
	}

	@Test
	void flashEnvelopeTriggersDistanceDependentLowOrderSympatheticDetonation() {
		// Donor bow at (0, 2.5, -100)
		// Point-blank acceptor (~3.5 m from bow -> ~1037 dmg) vs flash-rim acceptor (~12.0 m from bow -> ~693 dmg)
		var donorA = armedTorpedo(1000, new Vec3(0, 0, -100), 0.0);
		var pointBlank = armedTorpedo(1001, new Vec3(3.8, 2.5, -100), 0.0);
		SimulationLoop.handleDetonation(donorA, List.of(), List.of(donorA, pointBlank), CONFIG, false, 1.0);

		var donorB = armedTorpedo(1002, new Vec3(0, 0, -100), 0.0);
		var flashRim = armedTorpedo(1003, new Vec3(12.3, 2.5, -100), 0.0);
		SimulationLoop.handleDetonation(donorB, List.of(), List.of(donorB, flashRim), CONFIG, false, 1.0);

		assertTrue(pointBlank.isCookingOff(), "Point-blank warhead inside flash must cook off");
		assertTrue(flashRim.isCookingOff(), "Warhead inside ~14 m flash boundary must cook off");
		assertTrue(
				flashRim.pendingSympatheticYield() >= SimulationLoop.SYMPATHETIC_MIN_YIELD
						&& flashRim.pendingSympatheticYield() < 0.55,
				"Rim sympathetic yield should be low-order, got " + flashRim.pendingSympatheticYield());
		assertTrue(
				pointBlank.pendingSympatheticYield() > flashRim.pendingSympatheticYield() + 0.20
						&& pointBlank.pendingSympatheticYield() <= SimulationLoop.SYMPATHETIC_MAX_YIELD,
				"Closer initiation should produce higher partial yield (" + pointBlank.pendingSympatheticYield()
						+ " vs " + flashRim.pendingSympatheticYield() + ")");
		assertTrue(pointBlank.cookOffTicks() <= flashRim.cookOffTicks(),
				"Stronger shock overdrive should cook off at least as quickly");

		// While cooking off, matchDecided MUST wait because the secondary blast can still deal damage
		var deadSub = new SubmarineEntity(VehicleConfig.submarine(), 0, new DefaultAttackSub(), new Vec3(-500, 0, -100),
				0, Color.GREEN, 1000);
		deadSub.setHp(0);
		var survivor = new SubmarineEntity(VehicleConfig.submarine(), 1, new DefaultAttackSub(),
				new Vec3(flashRim.x() + 26.0, flashRim.y(), flashRim.z()), 0, Color.RED, 1000);
		assertFalse(SimulationLoop.matchDecided(List.of(deadSub, survivor), List.of(flashRim)),
				"Cooking-off warhead can still explode and must delay matchDecided");

		// Advance cook-off and verify partial-yield detonation deals less damage than an equivalent 100%-yield blast
		var fullYieldControl = new SubmarineEntity(VehicleConfig.submarine(), 2, new DefaultAttackSub(),
				new Vec3(flashRim.x() + 26.0, flashRim.y(), flashRim.z()), 0, Color.BLUE, 1000);
		var fullYieldTorp = armedTorpedo(1099, new Vec3(flashRim.x(), flashRim.y(), flashRim.z()), flashRim.heading());
		fullYieldTorp.setPitch(flashRim.pitch());
		SimulationLoop.handleDetonation(fullYieldTorp, List.of(fullYieldControl), List.of(), CONFIG, false, 1.0);
		int fullDamage = 1000 - fullYieldControl.hp();

		while (!flashRim.advanceCookOff()) {
			// tick cook-off countdown
		}
		flashRim.detonateSympathetically();
		SimulationLoop.handleDetonation(flashRim, List.of(survivor), List.of(), CONFIG, false,
				flashRim.detonationYield());
		int partialDamage = 1000 - survivor.hp();

		assertTrue(flashRim.sympatheticDetonation());
		assertTrue(partialDamage > 0 && partialDamage < fullDamage,
				"Low-order sympathetic detonation should deal reduced damage (" + partialDamage + " vs full "
						+ fullDamage + ")");
	}

	@Test
	void inTubeTorpedoIsShieldedAndUnarmedTorpedoShattersWithoutSympatheticIgnition() {
		var launcher = new SubmarineEntity(VehicleConfig.submarine(), 0, new DefaultAttackSub(), new Vec3(0, 0, -100),
				0, Color.GREEN, 1000);
		var inTube = new TorpedoEntity(1001, 0, VehicleConfig.torpedo(), new SimpleTorpedoController(),
				new Vec3(0, 0, -100), 0, 0, 15.0, Color.GREEN);
		inTube.loadIntoTube(launcher, TorpedoTubes.TUBES.getFirst(), 0.02, "");

		var unarmed = new TorpedoEntity(1002, 0, VehicleConfig.torpedo(), new SimpleTorpedoController(),
				new Vec3(4.0, 36.0, -100), 0, 0, 15.0, Color.GREEN);
		assertFalse(unarmed.fuseArmed());

		var donor = armedTorpedo(1000, new Vec3(0, 33.5, -100), 0.0);
		SimulationLoop.handleDetonation(donor, List.of(launcher), List.of(donor, inTube, unarmed), CONFIG, true, 1.0);

		assertEquals(TorpedoEntity.DEFAULT_MAX_HP, inTube.hp(),
				"Torpedo inside submarine tube is shielded by the hull");
		assertTrue(inTube.alive() && !inTube.disabled() && !inTube.isCookingOff());

		assertFalse(unarmed.alive(), "Unarmed torpedo enveloped by blast should shatter");
		assertFalse(unarmed.detonated(), "Unarmed safe-and-arm barrier must prevent sympathetic detonation");
		assertFalse(unarmed.isCookingOff());
		assertTrue(unarmed.shatteredUnarmed());
	}

	@Test
	void liveSimulationExecutesSympatheticChainDetonationAndExposesDamageInSnapshots() {
		var base = GeneratedWorld.deepFlat();
		var world = new GeneratedWorld(base.config().withMatchDurationTicks(420), base.terrain(), base.thermalLayers(),
				base.currentField(), base.spawnPoints());
		var sim = new SimulationLoop();
		sim.setSpeedMultiplier(1e9);

		// Sub 0 fires two consecutive torpedoes on ticks 0 and 1, then commands the lead torpedo (1000) to detonate
		// once both have cleared the tubes and armed (~tick 300), catching trailer (1001) right inside its flash!
		SubmarineController salvoShooter = new SubmarineController() {
			int fired = 0;
			int controllersCreated = 0;

			@Override
			public String name() {
				return "SalvoTester";
			}

			@Override
			public TorpedoController createTorpedoController() {
				final int slot = controllersCreated++;
				return new TorpedoController() {
					@Override
					public void onLaunch(TorpedoLaunchContext context) {
					}

					@Override
					public void onTick(TorpedoInput input, TorpedoOutput output) {
						output.setThrottle(1.0);
						output.setRudder(0);
						output.setSternPlanes(0);
						if (slot == 0 && input.tick() >= 310) {
							output.detonate();
						}
					}
				};
			}

			@Override
			public void onTick(SubmarineInput input, SubmarineOutput output) {
				output.setThrottle(0.2);
				if (fired < 2 && (input.tick() == 0 || input.tick() == 8)) {
					fired++;
					output.launchTorpedo(new TorpedoLaunchCommand(0.0, 0.0, 15.0, ""));
				}
			}
		};

		SubmarineController passiveTarget = new SubmarineController() {
			@Override
			public String name() {
				return "PassiveTarget";
			}

			@Override
			public void onTick(SubmarineInput input, SubmarineOutput output) {
				output.setThrottle(0);
			}
		};

		List<TorpedoSnapshot> detonatedSnapshots = new ArrayList<>();
		boolean[] sawDamagedTrailer = {false};

		sim.run(world, List.of(salvoShooter, passiveTarget),
				List.of(VehicleConfig.submarine(), VehicleConfig.submarine()), new SimulationListener() {
					@Override
					public void onTick(long tick, List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps) {
						for (var t : torps) {
							if (t.id() == 1001 && t.hp() < TorpedoSnapshot.DEFAULT_MAX_HP) {
								sawDamagedTrailer[0] = true;
							}
							if (t.detonated()) {
								detonatedSnapshots.add(t);
							}
						}
					}

					@Override
					public void onMatchEnd() {
					}
				});

		assertTrue(sawDamagedTrailer[0], "Snapshots must expose blast HP loss on trailing torpedo");
		assertEquals(2, detonatedSnapshots.size(),
				"Lead manual detonation should sympathetically ignite close trailer");
		TorpedoSnapshot primary = detonatedSnapshots.stream().filter(t -> t.id() == 1000).findFirst().orElseThrow();
		TorpedoSnapshot secondary = detonatedSnapshots.stream().filter(t -> t.id() == 1001).findFirst().orElseThrow();
		assertEquals(1.0, primary.detonationYield(), 1e-6);
		assertTrue(
				secondary.detonationYield() >= SimulationLoop.SYMPATHETIC_MIN_YIELD
						&& secondary.detonationYield() <= SimulationLoop.SYMPATHETIC_MAX_YIELD,
				"Secondary sympathetic snapshot should carry partial detonationYield, got "
						+ secondary.detonationYield());
	}

	private static TorpedoEntity armedTorpedo(int id, Vec3 pos, double heading) {
		var torp = new TorpedoEntity(id, 0, VehicleConfig.torpedo(), new SimpleTorpedoController(), pos, heading, 0.0,
				15.0, Color.CYAN);
		torp.setSpeed(23.0);
		for (int i = 0; i < 100; i++) {
			torp.decrementArmingDelay();
		}
		assertTrue(torp.fuseArmed());
		return torp;
	}
}
