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
package se.hirt.searobots.viewer.showreel;

import java.time.LocalTime;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

import se.hirt.searobots.viewer.showreel.MatchIndex.Event;
import se.hirt.searobots.viewer.showreel.MatchIndex.Kind;
import se.hirt.searobots.viewer.showreel.MatchIndex.ScenicWindow;

/**
 * The edit of a showreel: a sequence of beats, each a camera shot over a stretch of the match.
 * Simulation time only moves forward, but at a speed that varies per beat: time-lapse while the
 * submarines hunt, real time for launches, slow motion into a detonation. A hard cut may skip
 * ahead. Built from a {@link MatchIndex}, so every beat is placed where the action will be.
 * <p>
 * Positions in beats are simulation coordinates (x east, y north, z up).
 */
public final class ShowreelPlan {

	/** The camera work of a beat. */
	public enum Shot {
		/**
		 * Low flight over the water towards an island, ending in a dive (focus, backdrop island).
		 */
		AERIAL,
		/** Bow-quarter pass along a submarine. */
		HERO,
		/** Orbit dipping beneath a submarine's keel into sunlit water, godrays and caustics. */
		ORBIT,
		/** A submarine sliding past a static camera. */
		FLY_BY,
		/** A submarine in front of a cliff or ridge (backdrop: the feature). */
		SCENIC,
		/** North-up overview of the whole fight, seabed visible, with tracks. */
		TACTICAL,
		/** Well off a submarine as it pings, the pulse swelling out from the hull. */
		SONAR,
		/**
		 * The launcher's bow as its tube doors open and the torpedo leaves; as the weapon glides
		 * past, the camera takes up its speed and swings round it.
		 */
		LAUNCH,
		/** Riding behind a torpedo, looking towards its target. */
		TORPEDO_CHASE,
		/** Torpedo and target framed together as they close. */
		TERMINAL,
		/** Over a torpedo's shoulder, looking at the target it is about to hit. */
		IMPACT,
		/** Around a detonation (focus: where it goes off). */
		DETONATION,
		/** Around a dying submarine as it sinks. */
		SINKING,
		/** Rising from the water towards an island (focus, backdrop island). */
		OUTRO
	}

	/** How a beat begins. */
	public enum Entry {
		/** Hard cut. */
		CUT,
		/** The camera glides from the previous shot. */
		SMOOTH,
		/** The camera dives from the air into the water. */
		DESCENT,
		/** Hard cut, fading in from black. */
		FADE_IN,
		/** Hard cut on a white flash. */
		FLASH,
		/** No cut: the previous beat's shot carries on, at this beat's speed. */
		CONTINUE
	}

	/** A full-screen title shown over a beat. */
	public enum Card {
		NONE, TITLE, END
	}

	/**
	 * One beat. It lasts {@code seconds} of video, starting at {@code fromTick}, with the
	 * simulation running at {@code startSpeed} times real time, changing linearly to
	 * {@code endSpeed}. {@code caption} is "TITLE|subtitle" or null.
	 */
	public record Beat(String label, Shot shot, int subject, int secondary, double seconds, long fromTick,
			double startSpeed, double endSpeed, Entry entry, Card card, String caption, boolean trails, boolean pings,
			double[] focus, double[] backdrop) {

		/** Simulation seconds elapsed {@code t} video seconds into the beat. */
		public double simSecondsAt(double t) {
			t = Math.max(0, Math.min(seconds, t));
			return startSpeed * t + (endSpeed - startSpeed) * t * t / (2 * seconds);
		}

		/** Playback speed {@code t} video seconds into the beat. */
		public double speedAt(double t) {
			return startSpeed + (endSpeed - startSpeed) * Math.max(0, Math.min(1, t / seconds));
		}

		public long toTick(int tickRateHz) {
			return fromTick + Math.round(simSecondsAt(seconds) * tickRateHz);
		}

		Beat withEntry(Entry e) {
			return new Beat(label, shot, subject, secondary, seconds, fromTick, startSpeed, endSpeed, e, card, caption,
					trails, pings, focus, backdrop);
		}
	}

	private final List<Beat> beats;
	private final int tickRateHz;
	private final long seed;

	ShowreelPlan(List<Beat> beats, int tickRateHz, long seed) {
		this.beats = List.copyOf(beats);
		this.tickRateHz = tickRateHz;
		this.seed = seed;
	}

	public List<Beat> beats() {
		return beats;
	}

	public int tickRateHz() {
		return tickRateHz;
	}

	public long seed() {
		return seed;
	}

	/** Length of the film in seconds. */
	public double length() {
		return beats.stream().mapToDouble(Beat::seconds).sum();
	}

	/** Seconds over which the film fades to black at the end. */
	public double fadeOutSeconds() {
		return 1.6;
	}

	public String describe() {
		var sb = new StringBuilder();
		sb.append(String.format(Locale.ROOT, "Showreel for seed %s: %d beats, %.1f s%n", Long.toHexString(seed),
				beats.size(), length()));
		double at = 0;
		for (var b : beats) {
			sb.append(String.format(Locale.ROOT, "  %5.1fs  %-14s %-13s %5.1fs  sim %s-%s  speed %5.2f-%-6.2f %s%s%n",
					at, b.label(), b.shot(), b.seconds(), clock(b.fromTick()), clock(b.toTick(tickRateHz)),
					b.startSpeed(), b.endSpeed(), b.entry(), b.caption() == null ? "" : "  \"" + b.caption() + "\""));
			at += b.seconds();
		}
		return sb.toString();
	}

	private String clock(long tick) {
		double s = tick / (double) tickRateHz;
		return String.format(Locale.ROOT, "%02d:%04.1f", (int) (s / 60), s % 60);
	}

	// ── Planning ──

	/** Fastest time-lapse: beyond this, a beat skips ahead rather than racing. */
	private static final double MAX_SPEED = 160;
	/** The run into a blast: video seconds, and the speed it slows to from real time. */
	private static final double IMPACT_KILL = 4, IMPACT_KILL_END = 0.25, IMPACT_HIT = 3.5, IMPACT_HIT_END = 0.3;

	/**
	 * Plans a film of about {@code targetSeconds} from a match: an aerial title over the islands,
	 * the two submarines introduced where the scenery is best, the hunt in time-lapse, then the
	 * launches, hits and kill as they happen, and an outro.
	 */
	public static ShowreelPlan create(MatchIndex index, long seed, double targetSeconds, LocalTime timeOfDay) {
		// Optional beats go one at a time when the film runs long, keeping the sunlit under-keel
		// godray orbit ahead of secondary cliff passes, pre-launch stalk, and counter-fire.
		boolean[][] options = {{true, true, true, true}, {true, false, true, true}, {true, false, true, false},
				{true, false, false, true}, {true, false, false, false}, {false, true, false, false},
				{false, false, false, false}};
		Plan plan = null;
		for (boolean[] opt : options) {
			plan = new Planner(index, timeOfDay).plan(opt[0], opt[1], opt[2], opt[3]);
			if (plan.length() <= targetSeconds + 3)
				break;
		}
		return new ShowreelPlan(plan.beats, index.tickRateHz(), seed);
	}

	private static final class Planner {
		final MatchIndex index;
		final int rate;
		final List<Beat> beats = new ArrayList<>();
		final double sunEast, sunNorth, sunElev; // direction & elevation of the sun
		long cursor; // simulation tick where the next beat starts, at the earliest

		Planner(MatchIndex index, LocalTime timeOfDay) {
			this.index = index;
			this.rate = index.tickRateHz();
			// As the viewer lights it: the sun rises in the east at 6:00 and sets in the west at 18:00
			double hour = timeOfDay.toSecondOfDay() / 3600.0;
			double arc = Math.max(0, Math.min(1, (hour - 6) / 12)) * Math.PI;
			double east = Math.cos(arc), north = 0.15, length = Math.hypot(east, north);
			sunEast = east / length;
			sunNorth = north / length;
			sunElev = hour > 6 && hour < 18 ? Math.sin(arc) : 0;
		}

		double length() {
			return beats.stream().mapToDouble(Beat::seconds).sum();
		}

		long ticks(double seconds) {
			return Math.round(seconds * rate);
		}

		void add(Beat beat) {
			if (beat.fromTick() < cursor)
				throw new IllegalStateException("Beat " + beat.label() + " starts before the previous one ends");
			if (!beats.isEmpty() && shouldSmoothWithinScene(beats.getLast(), beat)) {
				beat = beat.withEntry(Entry.SMOOTH);
			}
			beats.add(beat);
			cursor = beat.toTick(rate);
		}

		/**
		 * Smooth spline transitions are the default whenever switching camera angles continuously
		 * within the same local underwater scene (no time jump, no aerial/tactical mode change, and
		 * the two shots frame the same or nearby vehicles).
		 */
		boolean shouldSmoothWithinScene(Beat prev, Beat next) {
			if (next.entry() != Entry.CUT || next.card() != Card.NONE)
				return false;
			if (!isUnderwaterSceneShot(prev) || !isUnderwaterSceneShot(next))
				return false;
			if (next.fromTick() - prev.toTick(rate) > ticks(1.5))
				return false;
			if (sharesTrackedEntity(prev, next))
				return true;
			double[] p0 = approxPosition(prev, prev.toTick(rate));
			double[] p1 = approxPosition(next, next.fromTick());
			if (p0 == null || p1 == null)
				return false;
			double dx = p0[0] - p1[0], dy = p0[1] - p1[1], dz = p0[2] - p1[2];
			return dx * dx + dy * dy + dz * dz <= 320.0 * 320.0;
		}

		static boolean isUnderwaterSceneShot(Beat b) {
			return switch (b.shot()) {
			case AERIAL, OUTRO, TACTICAL -> false;
			case DETONATION -> b.focus() == null || b.focus()[2] <= -24.0;
			default -> true;
			};
		}

		static boolean sharesTrackedEntity(Beat a, Beat b) {
			if (a.subject() >= 0 && (a.subject() == b.subject() || a.subject() == b.secondary()))
				return true;
			return a.secondary() >= 0 && (a.secondary() == b.subject() || a.secondary() == b.secondary());
		}

		double[] approxPosition(Beat b, long tick) {
			if (b.focus() != null)
				return b.focus();
			int subId = b.subject() >= 0 && b.subject() < 1000 ? b.subject()
					: (b.secondary() >= 0 && b.secondary() < 1000 ? b.secondary() : -1);
			if (subId < 0)
				return null;
			var s = index.sampleAt(subId, tick);
			return s != null ? new double[] {s.x(), s.y(), s.z()} : null;
		}

		/** A beat at constant speed. */
		Beat beat(
			String label, Shot shot, int subject, int secondary, double seconds, long from, double speed, Entry entry,
			String caption) {
			return new Beat(label, shot, subject, secondary, seconds, Math.max(from, cursor), speed, speed, entry,
					Card.NONE, caption, false, false, null, null);
		}

		/**
		 * Time-lapse in the tactical view from the cursor to {@code until}, taking about
		 * {@code seconds}, slowing to a sixth of its speed at the end if {@code rampDown}.
		 */
		void timelapse(String label, long until, double seconds, boolean rampDown, String caption) {
			long span = until - cursor;
			if (span < ticks(2.5))
				return;
			double k = rampDown ? 1 / 6.0 : 1;
			double start = 2 * span / (double) rate / (seconds * (1 + k));
			long from = cursor;
			if (start > MAX_SPEED) {
				start = MAX_SPEED;
				from = until - Math.round(start * (1 + k) / 2 * seconds * rate); // jump the rest
			}
			add(new Beat(label, Shot.TACTICAL, -1, -1, seconds, from, start, start * k, Entry.CUT, Card.NONE, caption,
					true, start * k <= 2, null, null));
		}

		Plan plan(boolean sunlitOrbit, boolean scenicPass, boolean counterFire, boolean stalkBeat) {
			var subs = index.submarineIds();
			int first = subs.isEmpty() ? 0 : subs.getFirst();
			var launches = index.events(Kind.LAUNCH);
			var hits = index.events(Kind.DETONATION).stream().filter(d -> index.hit(d.subject())).toList();
			var deaths = index.events(Kind.DEATH);
			long firstLaunch = launches.isEmpty() ? index.endTick() - ticks(30) : launches.getFirst().tick();

			// Climax: the detonation that kills, else the last hit, else the nearest miss
			Event kill = null, climax = null;
			if (!deaths.isEmpty()) {
				var death = deaths.getFirst();
				kill = death;
				climax = blowAt(hits, death);
			}
			if (climax == null && !hits.isEmpty())
				climax = hits.getLast();
			if (climax == null)
				climax = index.events(Kind.CLOSEST).stream().min(Comparator.comparingDouble(Event::value))
						.map(c -> index.events(Kind.DETONATION).stream().filter(d -> d.subject() == c.subject())
								.findFirst().orElse(null))
						.orElse(null);
			long climaxTick = climax != null ? climax.tick() : index.endTick() - ticks(10);
			final long climaxAt = climaxTick;
			Event firstHit = hits.stream().filter(h -> h.tick() < climaxAt - ticks(14)).findFirst().orElse(null);
			boolean twoStrikes = firstHit != null;

			// ── Introductions: each submarine where its scenery & sunlit water read best ──
			var windows = new ArrayList<>(index.scenicWindows(0.55, ticks(4)));
			windows.sort(Comparator.comparingDouble(this::scenicRank).reversed());
			var sunlit = sunElev > 0.12 ? index.sunlitWindows(0.34, ticks(4.5)) : List.<ScenicWindow> of();
			long introCutoff = firstLaunch - ticks(50);
			ScenicWindow winA = null, winB = null;
			for (var w : windows) { // best first
				long bestTick = bestIntroTick(w, introCutoff);
				if (bestTick < 0)
					continue;
				if (winA == null)
					winA = w;
				else if (winB == null && w.subId() != winA.subId())
					winB = w;
			}
			long peakA = winA != null ? bestIntroTick(winA, introCutoff) : -1;
			long peakB = winB != null ? bestIntroTick(winB, introCutoff) : -1;
			if (winA != null && winB != null && peakB < peakA) {
				var t = winA;
				winA = winB;
				winB = t;
				long tp = peakA;
				peakA = peakB;
				peakB = tp;
			}
			int subA = winA != null ? winA.subId() : first, subB = -1;
			for (int id : subs)
				if (id != subA && subB < 0)
					subB = id;
			long introA = peakA >= 0 ? Math.max(ticks(12), peakA - ticks(2)) : ticks(15);

			long launchShot = firstLaunch - ticks(0.4);
			long estHuntStart = introA + ticks(12);
			boolean hasMidSunlit = sunlitOrbit
					&& findSunlitMoment(sunlit, estHuntStart + ticks(16), launchShot - ticks(9)) != null;

			// Opening: aerial towards the island nearest the first submarine, title over it; the
			// simulation runs on unseen until the dive reaches the submarine
			var sampleA = index.sampleAt(subA, introA);
			double[] focusA = sampleA != null ? new double[] {sampleA.x(), sampleA.y(), 0} : new double[] {0, 0, 0};
			double aerialSeconds = 8.5;
			beats.add(new Beat("opening", Shot.AERIAL, subA, -1, aerialSeconds, 0,
					introA / (double) rate / aerialSeconds, introA / (double) rate / aerialSeconds, Entry.FADE_IN,
					Card.TITLE, null, false, false, focusA, island(focusA)));
			cursor = beats.getLast().toTick(rate);
			add(beat("intro " + index.name(subA), Shot.HERO, subA, -1, 5, cursor, 1, Entry.DESCENT,
					introCaption(subA)));

			if (subB >= 0) {
				long introB = cursor + ticks(1);
				Shot shotB = Shot.HERO;
				double introSeconds = 4.5;
				double[] featureB = null;
				if (winB != null && peakB - ticks(2) > cursor) {
					introB = peakB - ticks(2);
					shotB = Shot.SCENIC;
					featureB = feature(subB, introB, winB.featureBearing());
				} else if (sunlitOrbit && !hasMidSunlit && sunElev > 0.12) {
					var sB = index.sampleAt(subB, introB);
					if (sB != null && sB.z() >= -160 && sB.scenery().clearance() >= 24) {
						shotB = Shot.ORBIT;
						introSeconds = 5.4;
					}
				}
				var b = beat("intro " + index.name(subB), shotB, subB, -1, introSeconds, introB, 1, Entry.CUT,
						introCaption(subB));
				add(new Beat(b.label(), b.shot(), b.subject(), b.secondary(), b.seconds(), b.fromTick(), 1, 1,
						b.entry(), b.card(), b.caption(), false, false, null, featureB));
			}

			// ── The hunt: time-lapse, with a sonar ping and a sunlit godray orbit or scenic pass ──
			// A launch shot opens just before the tube door does; the weapon clears the bow about three
			// seconds later (door, then sliding out of the tube) and its motor starts
			String huntCaption = "THE HUNT|passive sonar · target motion analysis";
			SunlitMoment sunMoment = sunlitOrbit ? findSunlitMoment(sunlit, cursor + ticks(16), launchShot - ticks(9))
					: null;
			ScenicWindow mid = null;
			if (scenicPass) {
				for (var w : windows)
					if (w.startTick() > cursor + ticks(25) && w.endTick() < launchShot - ticks(25)
							&& w.peakScore() >= 0.58
							&& (sunMoment == null || w.endTick() < sunMoment.startTick - ticks(20)
									|| w.startTick() > sunMoment.endTick + ticks(20))) {
						mid = w;
						break;
					}
			}
			long firstBeautyStart = sunMoment != null && mid != null
					? Math.min(sunMoment.startTick, Math.max(mid.startTick(), mid.peakTick() - ticks(2)))
					: sunMoment != null ? sunMoment.startTick
							: mid != null ? Math.max(mid.startTick(), mid.peakTick() - ticks(2)) : -1;
			long lastBeautyEnd = sunMoment != null && mid != null ? Math.max(sunMoment.endTick, mid.endTick())
					: sunMoment != null ? sunMoment.endTick : mid != null ? mid.endTick() : -1;

			// A ping: the time-lapse slows as one goes out, and the pulse is followed in slow
			// motion
			final long pingFrom = cursor + ticks(35), pingTo = launchShot - ticks(65);
			final SunlitMoment sunRef = sunMoment;
			final ScenicWindow midRef = mid;
			var ping = index.events(Kind.PING).stream()
					.filter(p -> p.tick() >= pingFrom && p.tick() <= pingTo
							&& (sunRef == null || p.tick() < sunRef.startTick - ticks(18)
									|| p.tick() > sunRef.endTick + ticks(18))
							&& (midRef == null || p.tick() < midRef.startTick() - ticks(18)
									|| p.tick() > midRef.endTick() + ticks(18)))
					.max(Comparator.comparingDouble(p -> -Math.abs(p.z() + 48.0))).orElse(null);
			if (ping != null && (firstBeautyStart < 0 || ping.tick() < firstBeautyStart)) {
				sonar(ping, huntCaption);
				huntCaption = null;
			}
			boolean scenicFirst = mid != null && (sunMoment == null
					|| Math.max(mid.startTick(), mid.peakTick() - ticks(2)) < sunMoment.startTick);
			if (scenicFirst) {
				long scenicStart = Math.max(mid.startTick(), mid.peakTick() - ticks(2));
				if (scenicStart >= cursor + ticks(3)) {
					timelapse("hunt", scenicStart, clampSeconds(scenicStart - cursor, 45, 3, 6), false, huntCaption);
					add(new Beat("scenic " + index.name(mid.subId()), Shot.SCENIC, mid.subId(), -1, 4.5, scenicStart, 1,
							1, Entry.CUT, Card.NONE, null, false, false, null,
							feature(mid.subId(), scenicStart, mid.featureBearing())));
					huntCaption = null;
				}
				if (ping != null && ping.tick() > mid.endTick()
						&& (sunMoment == null || ping.tick() < sunMoment.startTick)) {
					sonar(ping, huntCaption);
					huntCaption = null;
				}
			}
			if (sunMoment != null && sunMoment.startTick >= cursor + ticks(3)) {
				timelapse("hunt", sunMoment.startTick, clampSeconds(sunMoment.startTick - cursor, 45, 2.5, 5.0), false,
						huntCaption);
				add(beat("sunlit " + index.name(sunMoment.subId), Shot.ORBIT, sunMoment.subId, -1, 5.8,
						sunMoment.startTick, 1, Entry.CUT, null));
				huntCaption = null;
				if (ping != null && ping.tick() > sunMoment.endTick && (scenicFirst || mid == null
						|| ping.tick() < Math.max(mid.startTick(), mid.peakTick() - ticks(2)))) {
					sonar(ping, null);
				}
			}
			if (!scenicFirst && mid != null) {
				long scenicStart = Math.max(mid.startTick(), mid.peakTick() - ticks(2));
				if (scenicStart >= cursor + ticks(3)) {
					timelapse("hunt", scenicStart, clampSeconds(scenicStart - cursor, 45, 3, 6), false, huntCaption);
					add(new Beat("scenic " + index.name(mid.subId()), Shot.SCENIC, mid.subId(), -1, 4.5, scenicStart, 1,
							1, Entry.CUT, Card.NONE, null, false, false, null,
							feature(mid.subId(), scenicStart, mid.featureBearing())));
					huntCaption = null;
				}
				if (ping != null && ping.tick() > lastBeautyEnd) {
					sonar(ping, null);
				}
			}
			if (launches.isEmpty()) {
				timelapse("closing in", launchShot, clampSeconds(launchShot - cursor, 40, 2.5, 6), true, huntCaption);
				outro(surfaceAbove(subA, cursor));
				return new Plan(beats);
			}

			// ── Pre-launch suspense ("target lock"): slip behind the hunter's sail looking downrange
			// toward its prey in real time right before the torpedo tube doors slide open ──
			var opening = launches.getFirst();
			int shooter = opening.other();
			int targetSub = subs.stream().filter(id -> id != shooter).findFirst().orElse(-1);
			long stalkLead = (stalkBeat && targetSub >= 0 && launchShot - cursor >= ticks(5.5)) ? ticks(2.4) : 0;
			long closeUntil = launchShot - stalkLead;
			timelapse("closing in", closeUntil, clampSeconds(closeUntil - cursor, 40, 2.5, twoStrikes ? 4.2 : 6.0),
					true, huntCaption);
			if (stalkLead > 0 && closeUntil >= cursor) {
				add(beat("target lock", Shot.HERO, shooter, targetSub, 2.4, closeUntil, 1, Entry.CUT, null));
			}

			// ── Opening launch ──
			long salvo = launches.stream().filter(l -> l.other() == shooter && l.tick() - opening.tick() < ticks(5))
					.count();
			String launchCaption = salvo > 1 ? "TORPEDOES AWAY|" + index.name(shooter) + " fires a salvo"
					: "TORPEDO AWAY|" + index.name(shooter) + " opens fire";
			Entry launchEntry = stalkLead > 0 ? Entry.SMOOTH : Entry.CUT;
			add(beat("launch", Shot.LAUNCH, shooter, opening.subject(), 5.2, launchShot, 1, launchEntry,
					launchCaption));
			// The same shot carries on, slowed, as the camera picks up the weapon gliding past and
			// swings round it
			add(beat("torpedo", Shot.LAUNCH, shooter, opening.subject(), 5, cursor, 0.5, Entry.CONTINUE, null));

			// ── Counter-fire ──
			long nextAction = firstHit != null ? firstHit.tick() : climaxTick;
			if (counterFire) {
				var counter = launches.stream().filter(l -> l.other() != shooter && l.tick() > opening.tick() + ticks(8)
						&& l.tick() < nextAction - ticks(12)).findFirst();
				if (counter.isPresent()) {
					var c = counter.get();
					long at = c.tick() - ticks(0.4);
					timelapse("torpedoes running", at, clampSeconds(at - cursor, 25, 2, twoStrikes ? 3.2 : 4.0), true,
							null);
					if (at >= cursor)
						add(beat("counter-fire", Shot.LAUNCH, c.other(), c.subject(), 4.6, at, 1, Entry.CUT,
								index.name(c.other()).toUpperCase(Locale.ROOT) + " RETURNS FIRE|"));
				}
			}

			// ── First hit, short of the kill ──
			if (firstHit != null)
				strike(firstHit, false, null, Long.MAX_VALUE, twoStrikes);

			// ── Climax ──
			if (climax != null) {
				String caption = null;
				boolean killing = kill != null && climax.other() == kill.subject();
				if (killing) {
					int victim = kill.subject();
					int winner = subs.stream().filter(id -> id != victim).findFirst().orElse(-1);
					boolean mutual = deaths.size() > 1;
					caption = index.name(kill.subject()).toUpperCase(Locale.ROOT) + " DESTROYED|"
							+ (winner >= 0 && !mutual ? index.name(winner) + " wins" : "");
				}
				// When both die, the second kill follows the first: with its run-in if there is time
				// (the first sinking cut short to make room), else its blast, else its wreck
				Event second = killing && deaths.size() > 1 && deaths.get(1).tick() - kill.tick() < ticks(150)
						? deaths.get(1) : null;
				Event finalBlow = second != null ? blowAt(hits, second) : null;
				long holdUntil = Long.MAX_VALUE;
				if (finalBlow != null) {
					long firstBlastEnd = blastBeat(climax, true, null).toTick(rate);
					long run = impactFrom(finalBlow.tick(), true);
					holdUntil = run >= firstBlastEnd ? run : Math.max(firstBlastEnd, finalBlow.tick());
				}
				strike(climax, killing, caption, holdUntil, false);
				if (second != null) {
					String last = index.name(second.subject()).toUpperCase(Locale.ROOT) + " DESTROYED|no survivors";
					if (finalBlow != null && impactFrom(finalBlow.tick(), true) >= cursor) {
						strike(finalBlow, true, last, Long.MAX_VALUE, false);
					} else {
						if (finalBlow != null && finalBlow.tick() >= cursor)
							add(blastBeat(finalBlow, true, null));
						sinking(second.subject(), last, 5);
					}
				}
			}
			var lastBlast = beats.reversed().stream().filter(b -> b.shot() == Shot.DETONATION).findFirst();
			outro(lastBlast.map(b -> new double[] {b.focus()[0], b.focus()[1], 0})
					.orElseGet(() -> surfaceAbove(shooter, cursor)));
			return new Plan(beats);
		}

		double[] surfaceAbove(int sub, long tick) {
			var s = index.sampleAt(sub, tick);
			return s != null ? new double[] {s.x(), s.y(), 0} : new double[] {0, 0, 0};
		}

		record SunlitMoment(int subId, long startTick, long endTick, double score) {
		}

		long bestIntroTick(ScenicWindow w, long introCutoff) {
			long lo = Math.max(ticks(12), w.startTick());
			long hi = Math.min(introCutoff, w.endTick());
			if (hi < lo)
				return w.peakTick() >= ticks(12) && w.peakTick() <= introCutoff ? w.peakTick() : -1;
			if (sunElev <= 0.12)
				return Math.max(lo, Math.min(hi, w.peakTick()));
			long bestTick = Math.max(lo, Math.min(hi, w.peakTick()));
			double best = -1;
			for (var s : index.samples(w.subId())) {
				if (s.tick() < lo || s.tick() > hi || !s.alive())
					continue;
				double score = s.scenery().score() + 0.36 * MatchIndex.sunlitScore(s);
				if (score > best) {
					best = score;
					bestTick = s.tick();
				}
			}
			return bestTick;
		}

		SunlitMoment findSunlitMoment(List<ScenicWindow> sunlit, long fromTick, long toTick) {
			double durationSeconds = 5.8;
			long span = ticks(durationSeconds);
			SunlitMoment best = null;
			for (var w : sunlit) {
				long lo = Math.max(fromTick, w.startTick());
				long hi = Math.min(toTick - span, w.endTick() - span);
				if (hi < lo)
					continue;
				for (var s : index.samples(w.subId())) {
					long candStart = s.tick() - ticks(2.4);
					if (candStart < lo || candStart > hi)
						continue;
					var endSample = index.sampleAt(w.subId(), candStart + span);
					if (endSample == null || !endSample.alive() || endSample.z() > -12.0)
						continue;
					double score = 0.65 * MatchIndex.sunlitScore(s) + 0.35 * w.peakScore();
					if (best == null || score > best.score) {
						best = new SunlitMoment(w.subId(), candStart, candStart + span, score);
					}
				}
			}
			return best;
		}

		double scenicRank(ScenicWindow w) {
			var s = index.sampleAt(w.subId(), w.peakTick());
			if (s == null || sunElev <= 0.1)
				return w.peakScore();
			double photic = Math.max(0, Math.min(1, (s.z() + 215) / 165));
			return w.peakScore() + 0.28 * photic;
		}

		/**
		 * The time-lapse slowing towards a ping, then the pulse leaving the submarine in slow
		 * motion: sound crosses a kilometre a second here, too fast to follow at real time.
		 */
		void sonar(Event ping, String huntCaption) {
			long at = ping.tick() - ticks(0.05);
			timelapse("hunt", at, clampSeconds(at - cursor, 40, 3.5, 6), true, huntCaption);
			if (at < cursor)
				return;
			add(new Beat("sonar", Shot.SONAR, ping.subject(), -1, 4.5, at, 0.1, 0.1, Entry.CUT, Card.NONE,
					"ACTIVE SONAR|a ping reaches out for the enemy", false, true, null, null));
		}

		/**
		 * A torpedo strike: time-lapse up to it, the run in, the approach slowing to slow motion,
		 * the blast on a flash, and, if it kills, the sinking, ending by {@code holdUntil}. When a
		 * tight salvo lands two warheads within ~2.5 s on the same hull, the run-in follows the
		 * first arriving weapon so an earlier sibling explosion never shakes the IMPACT camera
		 * around an unexploded trailing torpedo.
		 */
		void strike(Event detonation, boolean kill, String sinkCaption, long holdUntil, boolean compactLeadIn) {
			int target = detonation.other();
			Event leadBlow = earliestClusterHit(detonation);
			int torpedo = leadBlow.subject();
			long blast = leadBlow.tick();
			// Over the weapon's shoulder into slow motion, landing on the first detonation tick
			double impactSeconds = kill ? IMPACT_KILL : IMPACT_HIT, impactEnd = kill ? IMPACT_KILL_END : IMPACT_HIT_END;
			long impactFrom = impactFrom(blast, kill);
			double leadSeconds = kill ? 3.5 : 2.5;
			long leadFrom = impactFrom - ticks(leadSeconds);
			boolean lead = leadFrom > cursor + ticks(1);
			long approach = lead ? leadFrom : impactFrom;
			timelapse(kill ? "final approach" : "torpedoes running", approach,
					clampSeconds(approach - cursor, 30, 2.2, compactLeadIn ? 3.4 : 5.0), true, null);
			if (impactFrom < cursor)
				return; // already past it
			boolean hadLead = lead && leadFrom >= cursor;
			if (hadLead)
				add(beat(kill ? "chase" : "closing", kill ? Shot.TORPEDO_CHASE : Shot.TERMINAL, torpedo, target,
						leadSeconds, leadFrom, 1, Entry.CUT, null));
			add(new Beat("impact", Shot.IMPACT, torpedo, target, impactSeconds, impactFrom, 1, impactEnd,
					hadLead ? Entry.SMOOTH : Entry.CUT, Card.NONE, null, false, false, null, null));
			// Land exactly on the first detonation tick
			cursor = Math.min(cursor, blast);
			if (kill) {
				var boom = blastBeat(leadBlow, detonation, true, null);
				double sink = Math.min(5, (holdUntil - boom.toTick(rate)) / (double) rate);
				if (sink < 1.5) {
					add(blastBeat(leadBlow, detonation, true, sinkCaption)); // no time to watch it sink
				} else {
					add(boom);
					sinking(target, sinkCaption, sink);
				}
				return;
			}
			// Count every hit landing while the blast is on screen (salvoes often arrive in pairs)
			long blastEnd = detonation.tick() + ticks(2.5);
			long hitsInBeat = index.events(Kind.HIT).stream()
					.filter(h -> h.subject() == target && h.tick() >= blast && h.tick() <= blastEnd).count();
			String name = index.name(target);
			add(blastBeat(leadBlow, detonation, false,
					hitsInBeat == 0 ? "NEAR MISS|" + name + " survives"
							: (hitsInBeat > 1 ? "DOUBLE HIT|" : "DIRECT HIT|") + name + " hull at "
									+ hullAfter(target, blastEnd) + "%"));
		}

		/**
		 * Earliest damaging detonation on the same target submarine within 2.5 s before
		 * {@code detonation}, so salvo approaches cut into DETONATION on first warhead impact.
		 */
		Event earliestClusterHit(Event detonation) {
			long windowStart = Math.max(cursor + ticks(3), detonation.tick() - ticks(2.5));
			return index.events(Kind.DETONATION).stream()
					.filter(d -> d.other() == detonation.other() && d.tick() >= windowStart
							&& d.tick() <= detonation.tick() && index.hit(d.subject()))
					.min(Comparator.comparingLong(Event::tick)).orElse(detonation);
		}

		/** Where the over-the-shoulder run into a blast at {@code blast} starts. */
		long impactFrom(long blast, boolean kill) {
			double seconds = kill ? IMPACT_KILL : IMPACT_HIT, end = kill ? IMPACT_KILL_END : IMPACT_HIT_END;
			return blast - Math.round(seconds * (1 + end) / 2 * rate);
		}

		/** The blast, on a flash, in slow motion. */
		Beat blastBeat(Event detonation, boolean kill, String caption) {
			return blastBeat(detonation, detonation, kill, caption);
		}

		Beat blastBeat(Event leadBlow, Event finalBlow, boolean kill, String caption) {
			double startSpd = kill ? 0.2 : 0.25;
			double endSpd = kill ? 0.8 : 1.0;
			double dur = kill ? 3.2 : 3.5;
			long spanTicks = Math.max(0L, finalBlow.tick() - leadBlow.tick());
			if (spanTicks > 0L) {
				startSpd = kill ? 0.25 : 0.30;
				endSpd = kill ? 0.95 : 1.0;
				double avgSpd = 0.5 * (startSpd + endSpd);
				double neededSim = spanTicks / (double) rate + 0.75;
				dur = Math.max(dur, Math.min(4.6, neededSim / avgSpd));
			}
			return new Beat(kill ? "kill" : "hit", Shot.DETONATION, leadBlow.subject(), finalBlow.other(), dur,
					leadBlow.tick(), startSpd, endSpd, Entry.FLASH, Card.NONE, caption, false, false,
					new double[] {leadBlow.x(), leadBlow.y(), leadBlow.z()}, null);
		}

		void sinking(int target, String caption, double seconds) {
			add(beat("sinking", Shot.SINKING, target, -1, seconds, cursor, 1, Entry.CUT, caption));
		}

		/**
		 * The damaging detonation on {@code death}'s submarine nearest the moment it died, or null.
		 */
		Event blowAt(List<Event> hits, Event death) {
			return hits.stream().filter(h -> h.other() == death.subject() && Math.abs(h.tick() - death.tick()) <= rate)
					.min(Comparator.comparingLong(h -> Math.abs(h.tick() - death.tick()))).orElse(null);
		}

		void outro(double[] focus) {
			add(new Beat("outro", Shot.OUTRO, -1, -1, 6.5, cursor, 1, 1, Entry.CUT, Card.END, null, false, false, focus,
					island(focus)));
		}

		/** The island to frame behind {@code focus}: big and tall, preferably near. */
		double[] island(double[] focus) {
			var islands = index.survey().islands();
			if (islands.isEmpty())
				return new double[] {focus[0] + 2000, focus[1], 0};
			var best = islands.stream().max(Comparator.comparingDouble(i -> {
				double dx = i.x() - focus[0], dy = i.y() - focus[1], d = Math.max(1, Math.hypot(dx, dy));
				// Looking towards the island should not mean looking into the sun and its glitter
				double glare = Math.max(0, (dx * sunEast + dy * sunNorth) / d);
				double clear = Math.max(0.05, 1 - 1.6 * Math.max(0, glare - 0.3));
				return i.peak() * Math.pow(Math.max(0.05, i.areaKm2()), 0.3) / (1 + d / 1500) * clear;
			})).orElseThrow();
			return new double[] {best.x(), best.y(), best.peak()};
		}

		/** A point on the terrain feature beside a submarine, from its position at {@code tick}. */
		double[] feature(int sub, long tick, double bearing) {
			var s = index.sampleAt(sub, tick);
			if (s == null)
				return null;
			return new double[] {s.x() + 300 * Math.sin(bearing), s.y() + 300 * Math.cos(bearing), s.z()};
		}

		int hullAfter(int sub, long tick) {
			int hp = 1000;
			for (var h : index.events(Kind.HIT))
				if (h.subject() == sub && h.tick() <= tick)
					hp -= (int) h.value();
			return hp <= 0 ? 0 : Math.max(1, Math.round(hp / 10f));
		}

		String introCaption(int sub) {
			String name = index.name(sub);
			String lower = name.toLowerCase(Locale.ROOT);
			String what = lower.startsWith("claude") ? "Claude-authored attack submarine"
					: lower.startsWith("codex") ? "Codex-authored attack submarine"
							: lower.startsWith("gemini") ? "Gemini-authored attack submarine" : "autonomous submarine";
			return name.toUpperCase(Locale.ROOT) + "|" + what;
		}

		double clampSeconds(long span, double speed, double min, double max) {
			return Math.max(min, Math.min(max, span / (double) rate / speed));
		}
	}

	private record Plan(List<Beat> beats) {
		double length() {
			return beats.stream().mapToDouble(Beat::seconds).sum();
		}
	}
}
