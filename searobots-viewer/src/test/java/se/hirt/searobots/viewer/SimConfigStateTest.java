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

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import se.hirt.searobots.viewer.SimConfigState.ColorOption;
import se.hirt.searobots.viewer.SimConfigState.RosterDraft;
import se.hirt.searobots.viewer.SimConfigState.VesselSlot;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class SimConfigStateTest {

	private List<SimConfigState.ShipOption> originalShipOptions;
	private List<VesselSlot> originalRoster;
	private List<VesselSlot> originalSavedFfa;
	private int originalSimType;
	private int originalSpeed;

	@BeforeEach
	void saveStaticState() {
		originalShipOptions = List.copyOf(SimConfigState.SHIP_OPTIONS);
		// Keep built-in options isolated from external controllers registered by other test classes
		if (SimConfigState.SHIP_OPTIONS.size() > 6) {
			SimConfigState.SHIP_OPTIONS.subList(6, SimConfigState.SHIP_OPTIONS.size()).clear();
		}
		originalRoster = SimConfigState.selectedRoster;
		originalSavedFfa = SimConfigState.savedFreeForAllRoster;
		originalSimType = SimConfigState.selectedSimType;
		originalSpeed = SimConfigState.selectedSpeedMultiplier;
	}

	@AfterEach
	void restoreStaticState() {
		SimConfigState.SHIP_OPTIONS.clear();
		SimConfigState.SHIP_OPTIONS.addAll(originalShipOptions);
		SimConfigState.selectedRoster = originalRoster;
		SimConfigState.savedFreeForAllRoster = originalSavedFfa;
		SimConfigState.selectedSimType = originalSimType;
		SimConfigState.selectedSpeedMultiplier = originalSpeed;
	}

	@Test
	void defaultDuelIsGeminiGreenVsClaudeRed() {
		var roster = SimConfigState.resolveInitialRoster(null, null, null);
		assertEquals(2, roster.size());
		assertEquals(new VesselSlot(SimConfigState.OPT_GEMINI, ColorOption.GREEN.ordinal()), roster.get(0));
		assertEquals(new VesselSlot(SimConfigState.OPT_CLAUDE, ColorOption.RED.ordinal()), roster.get(1));
	}

	@Test
	void presetsMatchAgreedVesselsAndColors() {
		assertEquals(
				List.of(new VesselSlot(SimConfigState.OPT_GEMINI, ColorOption.GREEN.ordinal()),
						new VesselSlot(SimConfigState.OPT_CLAUDE, ColorOption.RED.ordinal())),
				SimConfigState.duelPreset());

		assertEquals(
				List.of(new VesselSlot(SimConfigState.OPT_GEMINI, ColorOption.GREEN.ordinal()),
						new VesselSlot(SimConfigState.OPT_CLAUDE, ColorOption.RED.ordinal()),
						new VesselSlot(SimConfigState.OPT_CODEX, ColorOption.BLUE.ordinal())),
				SimConfigState.threeWayPreset());

		assertEquals(
				List.of(new VesselSlot(SimConfigState.OPT_GEMINI, ColorOption.GREEN.ordinal()),
						new VesselSlot(SimConfigState.OPT_CLAUDE, ColorOption.RED.ordinal()),
						new VesselSlot(SimConfigState.OPT_CODEX, ColorOption.BLUE.ordinal()),
						new VesselSlot(SimConfigState.OPT_SHIP_DRONE, ColorOption.SILVER.ordinal()),
						new VesselSlot(SimConfigState.OPT_SHIP_DRONE, ColorOption.GOLD.ordinal())),
				SimConfigState.threeWayWithShipsPreset());
	}

	@Test
	void parseShipsSpecHandlesColorsCountsAndAutoPalette() {
		var threeWay = SimConfigState.resolveInitialRoster("Gemini,Claude,Codex", null, null);
		assertEquals(SimConfigState.threeWayPreset(), threeWay);

		var threeWayAndTwoShips = SimConfigState.resolveInitialRoster("Gemini,Claude,Codex,Ship Drone*2", null, null);
		assertEquals(SimConfigState.threeWayWithShipsPreset(), threeWayAndTwoShips);

		var custom = SimConfigState.resolveInitialRoster("Gemini:cyan,Claude:red,Codex:blue,Ship Drone*3", null, null);
		assertEquals(6, custom.size());
		assertEquals(new VesselSlot(SimConfigState.OPT_GEMINI, ColorOption.CYAN.ordinal()), custom.get(0));
		assertEquals(new VesselSlot(SimConfigState.OPT_CLAUDE, ColorOption.RED.ordinal()), custom.get(1));
		assertEquals(new VesselSlot(SimConfigState.OPT_CODEX, ColorOption.BLUE.ordinal()), custom.get(2));
		assertEquals(new VesselSlot(SimConfigState.OPT_SHIP_DRONE, ColorOption.SILVER.ordinal()), custom.get(3));
		assertEquals(new VesselSlot(SimConfigState.OPT_SHIP_DRONE, ColorOption.GREEN.ordinal()), custom.get(4));
		assertEquals(new VesselSlot(SimConfigState.OPT_SHIP_DRONE, ColorOption.GOLD.ordinal()), custom.get(5));

		var explicitColorRepeated = SimConfigState.parseShipsSpec("ship drone:orange*2,sub drone*2:magenta");
		assertEquals(4, explicitColorRepeated.size());
		assertEquals(new VesselSlot(SimConfigState.OPT_SHIP_DRONE, ColorOption.ORANGE.ordinal()),
				explicitColorRepeated.get(0));
		assertEquals(new VesselSlot(SimConfigState.OPT_SHIP_DRONE, ColorOption.ORANGE.ordinal()),
				explicitColorRepeated.get(1));
		assertEquals(new VesselSlot(SimConfigState.OPT_SUB_DRONE, ColorOption.MAGENTA.ordinal()),
				explicitColorRepeated.get(2));
		assertEquals(new VesselSlot(SimConfigState.OPT_SUB_DRONE, ColorOption.MAGENTA.ordinal()),
				explicitColorRepeated.get(3));

		// Soft cap at MAX_VESSELS
		var capped = SimConfigState.parseShipsSpec("Ship Drone*20");
		assertEquals(SimConfigState.MAX_VESSELS, capped.size());

		// All-invalid spec falls back to default duel
		assertEquals(SimConfigState.duelPreset(), SimConfigState.resolveInitialRoster("NoSuchVessel", null, null));
	}

	@Test
	void legacyShip1AndShip2PropertiesRemainBackwardsCompatible() {
		var overridden = SimConfigState.resolveInitialRoster(null, "Codex", "Default");
		assertEquals(List.of(new VesselSlot(SimConfigState.OPT_CODEX, ColorOption.GREEN.ordinal()),
				new VesselSlot(SimConfigState.OPT_DEFAULT, ColorOption.RED.ordinal())), overridden);

		// Passing "empty" drops that slot (1-ship dev workflow)
		var soloSlot1 = SimConfigState.resolveInitialRoster(null, "Claude", "empty");
		assertEquals(List.of(new VesselSlot(SimConfigState.OPT_CLAUDE, ColorOption.GREEN.ordinal())), soloSlot1);

		var soloSlot2 = SimConfigState.resolveInitialRoster(null, "(empty)", "Codex");
		assertEquals(List.of(new VesselSlot(SimConfigState.OPT_CODEX, ColorOption.RED.ordinal())), soloSlot2);

		// -Dsearobots.ships takes precedence over ship1/ship2
		var precedence = SimConfigState.resolveInitialRoster("Gemini,Codex,Default", "Claude", "empty");
		assertEquals(3, precedence.size());
		assertEquals(SimConfigState.OPT_GEMINI, precedence.get(0).optionIndex());
		assertEquals(SimConfigState.OPT_CODEX, precedence.get(1).optionIndex());
		assertEquals(SimConfigState.OPT_DEFAULT, precedence.get(2).optionIndex());
	}

	@Test
	void addAndRemoveRosterControlsAutoPickUnusedTypesAndColors() {
		var draft = new RosterDraft(SimConfigState.MODE_FFA, SimConfigState.duelPreset(), null);

		// Add Sub picks unused subs in order: Codex -> Default -> Sub Drone -> Gemini (wraps)
		assertTrue(draft.addSub());
		assertEquals(new VesselSlot(SimConfigState.OPT_CODEX, ColorOption.BLUE.ordinal()), draft.roster.get(2));
		assertTrue(draft.addSub());
		assertEquals(new VesselSlot(SimConfigState.OPT_DEFAULT, ColorOption.GOLD.ordinal()), draft.roster.get(3));
		assertTrue(draft.addSub());
		assertEquals(new VesselSlot(SimConfigState.OPT_SUB_DRONE, ColorOption.MAGENTA.ordinal()), draft.roster.get(4));
		assertTrue(draft.addSub());
		assertEquals(new VesselSlot(SimConfigState.OPT_GEMINI, ColorOption.CYAN.ordinal()), draft.roster.get(5));

		// Add Surface Ship prefers Silver first, then next unused color (Orange)
		assertTrue(draft.addSurfaceShip());
		assertEquals(new VesselSlot(SimConfigState.OPT_SHIP_DRONE, ColorOption.SILVER.ordinal()), draft.roster.get(6));
		assertTrue(draft.addSurfaceShip());
		assertEquals(new VesselSlot(SimConfigState.OPT_SHIP_DRONE, ColorOption.ORANGE.ordinal()), draft.roster.get(7));

		// Remove down to 1 vessel, then further removals are refused
		while (draft.roster.size() > 1) {
			assertTrue(draft.removeSlot(draft.roster.size() - 1));
		}
		assertEquals(1, draft.roster.size());
		assertFalse(draft.removeSlot(0), "Cannot remove the last remaining vessel");
	}

	@Test
	void modeSwitchTrimsToTwoSubsAndRestoresFullFfaRoster() {
		var fiveShips = List.of(new VesselSlot(SimConfigState.OPT_SHIP_DRONE, ColorOption.SILVER.ordinal()),
				new VesselSlot(SimConfigState.OPT_GEMINI, ColorOption.CYAN.ordinal()),
				new VesselSlot(SimConfigState.OPT_CLAUDE, ColorOption.RED.ordinal()),
				new VesselSlot(SimConfigState.OPT_CODEX, ColorOption.BLUE.ordinal()),
				new VesselSlot(SimConfigState.OPT_SHIP_DRONE, ColorOption.GOLD.ordinal()));
		var draft = new RosterDraft(SimConfigState.MODE_FFA, fiveShips, null);

		// Switching Free-for-all -> Competition snapshots full roster and keeps first 2 subs
		draft.toggleMode();
		assertTrue(draft.isCompetition());
		assertEquals(List.of(new VesselSlot(SimConfigState.OPT_GEMINI, ColorOption.CYAN.ordinal()),
				new VesselSlot(SimConfigState.OPT_CLAUDE, ColorOption.RED.ordinal())), draft.roster);
		assertEquals(fiveShips, draft.savedFreeForAllRoster);

		// Add/remove disabled in Competition; option cycling stays submarine-only
		assertFalse(draft.addSub());
		assertFalse(draft.addSurfaceShip());
		assertFalse(draft.removeSlot(0));
		for (int step = 0; step < SimConfigState.SHIP_OPTIONS.size() + 2; step++) {
			var cycled = draft.cycleOption(0);
			assertFalse(cycled.option().isSurface(), "Competition mode must restrict cycling to submarines");
		}

		// Switching Competition -> Free-for-all restores the exact saved roster & colors
		draft.toggleMode();
		assertFalse(draft.isCompetition());
		assertEquals(fiveShips, draft.roster);
		assertNull(draft.savedFreeForAllRoster);
	}

	@Test
	void modeSwitchPadsWithDefaultSubsWhenFewerThanTwoSubmarinesPresent() {
		// Zero subs (surface ships only) -> pads to Gemini (Green) + Claude (Red)
		var surfaceOnly = List.of(new VesselSlot(SimConfigState.OPT_SHIP_DRONE, ColorOption.SILVER.ordinal()),
				new VesselSlot(SimConfigState.OPT_SHIP_DRONE, ColorOption.GOLD.ordinal()));
		var draft0 = new RosterDraft(SimConfigState.MODE_FFA, surfaceOnly, null);
		draft0.toggleMode();
		assertEquals(SimConfigState.duelPreset(), draft0.roster);
		draft0.toggleMode();
		assertEquals(surfaceOnly, draft0.roster);

		// One sub (Codex, Blue) + one surface ship -> keeps Codex (Blue) and pads with Gemini (Green)
		var oneSub = List.of(new VesselSlot(SimConfigState.OPT_CODEX, ColorOption.BLUE.ordinal()),
				new VesselSlot(SimConfigState.OPT_SHIP_DRONE, ColorOption.SILVER.ordinal()));
		var draft1 = new RosterDraft(SimConfigState.MODE_FFA, oneSub, null);
		draft1.toggleMode();
		assertEquals(List.of(new VesselSlot(SimConfigState.OPT_CODEX, ColorOption.BLUE.ordinal()),
				new VesselSlot(SimConfigState.OPT_GEMINI, ColorOption.GREEN.ordinal())), draft1.roster);
		draft1.toggleMode();
		assertEquals(oneSub, draft1.roster);
	}

	@Test
	void savedRosterPersistsAcrossCommitAndReopenAndPresetClearsBackup() {
		var fiveShips = SimConfigState.threeWayWithShipsPreset();
		var draft1 = new RosterDraft(SimConfigState.MODE_FFA, fiveShips, null);

		// Switch to Competition and confirm (Start)
		draft1.toggleMode();
		SimConfigState.commitDraft(draft1, 2);

		assertTrue(SimConfigState.isCompetitionMode());
		assertEquals(2, SimConfigState.currentRosterSize());
		assertEquals(List.of("Gemini", "Claude"), SimConfigState.currentNames());
		assertEquals(List.of(ColorOption.GREEN.awtColor(), ColorOption.RED.awtColor()), SimConfigState.currentColors());
		assertEquals(2, SimConfigState.currentControllers().size());
		assertEquals(2, SimConfigState.currentVehicleConfigs().size());
		assertEquals(2, SimConfigState.currentFactories().size());
		assertEquals(4, SimConfigState.getSpeedMultiplier());

		// Reopen F2 later and switch back to Free-for-all: full 5-vessel roster returns!
		var reopened = SimConfigState.openDraftFromSelection();
		assertTrue(reopened.isCompetition());
		reopened.toggleMode();
		assertFalse(reopened.isCompetition());
		assertEquals(fiveShips, reopened.roster);

		// Clicking a preset clears any stale backup
		reopened.toggleMode(); // saves fiveShips again
		assertNotNull(reopened.savedFreeForAllRoster);
		reopened.applyPreset(SimConfigState.duelPreset());
		assertEquals(SimConfigState.duelPreset(), reopened.roster);
		assertNull(reopened.savedFreeForAllRoster);
	}

	@Test
	void cliOverridesSupportExternalControllersShipSlotsAndMultiVesselFlag() {
		String customFqcn = ViewerLaunchArgsTest.CustomViewerSub.class.getName();

		// --ship1 / --ship2 override slots and dynamically register external FQCN
		SimConfigState.selectedRoster = SimConfigState.duelPreset();
		SimConfigState.applyCliOverrides(customFqcn, "codex", null, 4);
		assertEquals(2, SimConfigState.currentRosterSize());
		assertEquals("Custom Viewer Sub", SimConfigState.currentNames().get(0));
		assertEquals("Codex", SimConfigState.currentNames().get(1));
		assertEquals(ColorOption.GREEN.awtColor(), SimConfigState.currentColors().get(0));
		assertEquals(ColorOption.RED.awtColor(), SimConfigState.currentColors().get(1));
		assertEquals(4, SimConfigState.getSpeedMultiplier());

		// --ship2 empty drops slot 2 for solo dev workflow
		SimConfigState.selectedRoster = SimConfigState.duelPreset();
		SimConfigState.applyCliOverrides("claude", "empty", null, null);
		assertEquals(List.of("Claude"), SimConfigState.currentNames());
		assertEquals(List.of(ColorOption.GREEN.awtColor()), SimConfigState.currentColors());

		// --ships flag supports external FQCNs with custom colors and counts
		var parsed = SubmarineScene3D
				.parseLaunchArgs(new String[] {"--ships", customFqcn + ":cyan,Claude:red,Ship Drone*2"});
		assertEquals(customFqcn + ":cyan,Claude:red,Ship Drone*2", parsed.ships());
		SimConfigState.applyCliOverrides(parsed.ships(), parsed.ship1(), parsed.ship2(), parsed.extraCp(),
				parsed.speedMultiplier());
		assertEquals(4, SimConfigState.currentRosterSize());
		assertEquals(List.of("Custom Viewer Sub", "Claude", "Ship Drone (surface)", "Ship Drone (surface)"),
				SimConfigState.currentNames());
		assertEquals(List.of(ColorOption.CYAN.awtColor(), ColorOption.RED.awtColor(), ColorOption.SILVER.awtColor(),
				ColorOption.GREEN.awtColor()), SimConfigState.currentColors());
	}
}
