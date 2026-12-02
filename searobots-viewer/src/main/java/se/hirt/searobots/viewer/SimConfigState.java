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

import com.jme3.app.Application;
import com.jme3.app.SimpleApplication;
import com.jme3.app.state.BaseAppState;
import com.jme3.input.KeyInput;
import com.jme3.input.controls.ActionListener;
import com.jme3.input.controls.KeyTrigger;
import com.jme3.math.ColorRGBA;
import com.jme3.math.Vector3f;
import com.simsilica.lemur.*;
import com.simsilica.lemur.component.SpringGridLayout;
import com.simsilica.lemur.style.ElementId;
import se.hirt.searobots.api.SubmarineController;
import se.hirt.searobots.api.VehicleConfig;
import se.hirt.searobots.engine.ControllerLoader;

import java.awt.Color;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.function.Supplier;

/**
 * Lemur-based simulation configuration dialog ({@code F2}) with a dynamic Sins-style vessel roster,
 * per-vessel color selectors, quick presets, and mode switching with roster memory.
 */
final class SimConfigState extends BaseAppState {

	static final int MODE_FFA = 0;
	static final int MODE_COMPETITION = 1;
	static final int MAX_VESSELS = 12;

	static final int OPT_GEMINI = 0;
	static final int OPT_CLAUDE = 1;
	static final int OPT_CODEX = 2;
	static final int OPT_DEFAULT = 3;
	static final int OPT_SUB_DRONE = 4;
	static final int OPT_SHIP_DRONE = 5;

	enum ColorOption {
		GREEN("Green", new Color(60, 220, 120)),
		RED("Red", new Color(220, 80, 80)),
		BLUE("Blue", new Color(80, 140, 255)),
		GOLD("Gold", new Color(255, 180, 40)),
		MAGENTA("Magenta", new Color(200, 80, 220)),
		CYAN("Cyan", new Color(80, 220, 220)),
		ORANGE("Orange", new Color(255, 125, 45)),
		SILVER("Silver", new Color(210, 220, 230));

		private final String displayName;
		private final Color awtColor;
		private final ColorRGBA jmeColor;

		ColorOption(String displayName, Color awtColor) {
			this.displayName = displayName;
			this.awtColor = awtColor;
			this.jmeColor = new ColorRGBA(awtColor.getRed() / 255f, awtColor.getGreen() / 255f,
					awtColor.getBlue() / 255f, 1f);
		}

		String displayName() {
			return displayName;
		}

		Color awtColor() {
			return awtColor;
		}

		ColorRGBA jmeColor() {
			return jmeColor.clone();
		}
	}

	record ShipOption(String displayName, String className, Supplier<SubmarineController> factory,
			VehicleConfig vehicleConfig) {
		boolean isSurface() {
			return vehicleConfig != null && vehicleConfig.surfaceLocked();
		}

		@Override
		public String toString() {
			return displayName;
		}
	}

	record VesselSlot(int optionIndex, int colorIndex) {
		ShipOption option() {
			return SHIP_OPTIONS.get(optionIndex);
		}

		ColorOption color() {
			return ColorOption.values()[colorIndex];
		}
	}

	static final CopyOnWriteArrayList<ShipOption> SHIP_OPTIONS = initShipOptions();

	private static CopyOnWriteArrayList<ShipOption> initShipOptions() {
		var list = new CopyOnWriteArrayList<ShipOption>();
		for (String key : List.of("gemini", "claude", "codex", "default", "drone", "target")) {
			registerIfAbsent(list, ControllerLoader.resolve(key));
		}
		for (var b : ControllerLoader.allBuiltIns()) {
			registerIfAbsent(list, b);
		}
		ClassLoader extraLoader = resolveExtraClassLoader(System.getProperty("searobots.extraCp"));
		for (var sp : ControllerLoader.discoverServiceProviders(extraLoader)) {
			registerIfAbsent(list, sp);
		}
		String extraShips = System.getProperty("searobots.extraShips");
		if (extraShips != null && !extraShips.isBlank()) {
			for (String spec : extraShips.split(",")) {
				if (!spec.isBlank()) {
					try {
						registerIfAbsent(list, ControllerLoader.resolve(spec.trim(), extraLoader));
					} catch (RuntimeException e) {
						System.err
								.println("searobots.extraShips: cannot load '" + spec.trim() + "': " + e.getMessage());
					}
				}
			}
		}
		return list;
	}

	private static ClassLoader resolveExtraClassLoader(String extraCp) {
		ClassLoader base = SimConfigState.class.getClassLoader();
		if (extraCp == null || extraCp.isBlank()) {
			return base;
		}
		try {
			return ControllerLoader.createClassLoader(extraCp, base);
		} catch (Exception e) {
			System.err.println("Failed to load extra classpath '" + extraCp + "': " + e.getMessage());
			return base;
		}
	}

	private static int registerIfAbsent(List<ShipOption> list, ControllerLoader.ResolvedController rc) {
		for (int i = 0; i < list.size(); i++) {
			if (rc.className().equals(list.get(i).className())) {
				return i;
			}
		}
		list.add(new ShipOption(rc.displayName(), rc.className(), rc.factory(), rc.vehicleConfig()));
		return list.size() - 1;
	}

	private static final String[] SIM_TYPES = {"Free-for-all", "Competition (2-way)"};
	private static final String[] SPEED_OPTIONS = {"1x", "2x", "4x", "8x", "16x"};
	private static final ColorRGBA REMOVE_BUTTON_COLOR = new ColorRGBA(0.95f, 0.55f, 0.55f, 1f);
	private static final ColorRGBA HINT_COLOR = new ColorRGBA(0.72f, 0.80f, 0.88f, 1f);

	/**
	 * Mutable working state for the configuration dialog. Committed to static persistent fields on
	 * confirm and discarded on cancel, while also usable directly in headless unit tests.
	 */
	static final class RosterDraft {
		int simTypeIndex;
		List<VesselSlot> roster;
		List<VesselSlot> savedFreeForAllRoster;

		RosterDraft(int simTypeIndex, List<VesselSlot> roster, List<VesselSlot> savedFreeForAllRoster) {
			this.simTypeIndex = simTypeIndex;
			this.roster = new ArrayList<>(roster);
			this.savedFreeForAllRoster = savedFreeForAllRoster != null ? List.copyOf(savedFreeForAllRoster) : null;
		}

		boolean isCompetition() {
			return simTypeIndex == MODE_COMPETITION;
		}

		void toggleMode() {
			setMode(isCompetition() ? MODE_FFA : MODE_COMPETITION);
		}

		void setMode(int newMode) {
			if (newMode == simTypeIndex)
				return;
			if (newMode == MODE_COMPETITION) {
				savedFreeForAllRoster = List.copyOf(roster);
				roster = new ArrayList<>(trimForCompetition(roster));
			} else {
				if (savedFreeForAllRoster != null && !savedFreeForAllRoster.isEmpty()) {
					roster = new ArrayList<>(savedFreeForAllRoster);
					savedFreeForAllRoster = null;
				}
			}
			simTypeIndex = newMode;
		}

		void applyPreset(List<VesselSlot> preset) {
			roster = new ArrayList<>(preset);
			savedFreeForAllRoster = null;
		}

		boolean addSub() {
			if (isCompetition() || roster.size() >= MAX_VESSELS)
				return false;
			roster.add(nextSubSlot(roster));
			return true;
		}

		boolean addSurfaceShip() {
			if (isCompetition() || roster.size() >= MAX_VESSELS)
				return false;
			roster.add(nextSurfaceShipSlot(roster));
			return true;
		}

		boolean removeSlot(int index) {
			if (isCompetition() || roster.size() <= 1 || index < 0 || index >= roster.size())
				return false;
			roster.remove(index);
			return true;
		}

		VesselSlot cycleColor(int index) {
			var cur = roster.get(index);
			var next = new VesselSlot(cur.optionIndex(), (cur.colorIndex() + 1) % ColorOption.values().length);
			roster.set(index, next);
			return next;
		}

		VesselSlot cycleOption(int index) {
			var cur = roster.get(index);
			int nextOpt = nextAllowedOptionIndex(cur.optionIndex(), isCompetition());
			var next = new VesselSlot(nextOpt, cur.colorIndex());
			roster.set(index, next);
			return next;
		}
	}

	// Persistent selections (survive dialog close/reopen)
	// Default duel: Gemini (Green) vs Claude (Red).
	// Overridable via -Dsearobots.ships / --ships ("Gemini:cyan,Claude:red,Codex:blue,Ship Drone*2"),
	// or -Dsearobots.ship1 / -Dsearobots.ship2 / --ship1 / --ship2 with built-in names, indices,
	// or external SubmarineController FQCNs.
	static List<VesselSlot> selectedRoster = resolveInitialRoster(System.getProperty("searobots.ships"),
			System.getProperty("searobots.ship1"), System.getProperty("searobots.ship2"));
	static List<VesselSlot> savedFreeForAllRoster;
	static int selectedSpeedMultiplier = 1;
	static int selectedSimType = MODE_FFA;

	static List<VesselSlot> duelPreset() {
		return List.of(new VesselSlot(OPT_GEMINI, ColorOption.GREEN.ordinal()),
				new VesselSlot(OPT_CLAUDE, ColorOption.RED.ordinal()));
	}

	static List<VesselSlot> threeWayPreset() {
		return List.of(new VesselSlot(OPT_GEMINI, ColorOption.GREEN.ordinal()),
				new VesselSlot(OPT_CLAUDE, ColorOption.RED.ordinal()),
				new VesselSlot(OPT_CODEX, ColorOption.BLUE.ordinal()));
	}

	static List<VesselSlot> threeWayWithShipsPreset() {
		return List.of(new VesselSlot(OPT_GEMINI, ColorOption.GREEN.ordinal()),
				new VesselSlot(OPT_CLAUDE, ColorOption.RED.ordinal()),
				new VesselSlot(OPT_CODEX, ColorOption.BLUE.ordinal()),
				new VesselSlot(OPT_SHIP_DRONE, ColorOption.SILVER.ordinal()),
				new VesselSlot(OPT_SHIP_DRONE, ColorOption.GOLD.ordinal()));
	}

	static List<VesselSlot> resolveInitialRoster(String shipsProp, String ship1Prop, String ship2Prop) {
		ClassLoader extraLoader = resolveExtraClassLoader(System.getProperty("searobots.extraCp"));
		if (shipsProp != null && !shipsProp.isBlank()) {
			var parsed = parseShipsSpec(shipsProp, extraLoader);
			return parsed.isEmpty() ? duelPreset() : parsed;
		}

		int slot1Opt = resolveLegacyShipProperty("searobots.ship1", ship1Prop, OPT_GEMINI, extraLoader);
		int slot2Opt = resolveLegacyShipProperty("searobots.ship2", ship2Prop, OPT_CLAUDE, extraLoader);

		var roster = new ArrayList<VesselSlot>();
		if (slot1Opt >= 0) {
			roster.add(new VesselSlot(slot1Opt, ColorOption.GREEN.ordinal()));
		}
		if (slot2Opt >= 0) {
			roster.add(new VesselSlot(slot2Opt, ColorOption.RED.ordinal()));
		}
		return List.copyOf(roster);
	}

	/**
	 * Parses a comma-separated {@code -Dsearobots.ships} / {@code --ships} specification:
	 * {@code name[:color][*count]} (built-in display name substring, numeric index, or external
	 * {@link SubmarineController} FQCN; case-insensitive color match). Also tolerates
	 * {@code name[*count][:color]}.
	 */
	static List<VesselSlot> parseShipsSpec(String spec) {
		return parseShipsSpec(spec, resolveExtraClassLoader(System.getProperty("searobots.extraCp")));
	}

	static List<VesselSlot> parseShipsSpec(String spec, ClassLoader extraLoader) {
		var result = new ArrayList<VesselSlot>();
		if (spec == null || spec.isBlank())
			return List.of();

		for (String rawEntry : spec.split(",")) {
			String entry = rawEntry.trim();
			if (entry.isEmpty())
				continue;

			String namePart;
			String colorPart = null;
			int colon = entry.indexOf(':');
			if (colon >= 0) {
				namePart = entry.substring(0, colon).trim();
				colorPart = entry.substring(colon + 1).trim();
			} else {
				namePart = entry;
			}

			int count = 1;
			if (colorPart != null && colorPart.contains("*")) {
				int star = colorPart.lastIndexOf('*');
				count = parseCount(colorPart.substring(star + 1).trim(), entry);
				colorPart = colorPart.substring(0, star).trim();
			} else if (namePart.contains("*")) {
				int star = namePart.lastIndexOf('*');
				count = parseCount(namePart.substring(star + 1).trim(), entry);
				namePart = namePart.substring(0, star).trim();
			}

			int optIdx = resolveOrRegisterShip(namePart, extraLoader);
			if (optIdx < 0) {
				System.err.println("searobots.ships entry '" + entry + "' matches no vessel type; skipping");
				continue;
			}

			int explicitColor = -1;
			if (colorPart != null && !colorPart.isEmpty()) {
				explicitColor = findColorOptionIndex(colorPart);
				if (explicitColor < 0) {
					System.err.println("searobots.ships color '" + colorPart + "' in '" + entry
							+ "' matches no palette color; using automatic color");
				}
			}

			boolean surface = SHIP_OPTIONS.get(optIdx).isSurface();
			for (int i = 0; i < count && result.size() < MAX_VESSELS; i++) {
				int colorIdx = explicitColor >= 0 ? explicitColor : nextColorIndex(result, surface);
				result.add(new VesselSlot(optIdx, colorIdx));
			}
		}
		return List.copyOf(result);
	}

	private static int parseCount(String countText, String fullEntry) {
		try {
			int n = Integer.parseInt(countText);
			if (n >= 1)
				return n;
		} catch (NumberFormatException ignored) {
		}
		System.err.println("Invalid vessel count in '" + fullEntry + "'; using 1");
		return 1;
	}

	private static boolean isEmptySpec(String value) {
		if (value == null)
			return false;
		String needle = value.trim().toLowerCase(Locale.ROOT);
		return needle.equals("empty") || needle.equals("(empty)") || needle.equals("none");
	}

	private static int resolveLegacyShipProperty(
		String property, String value, int defaultIndex, ClassLoader extraLoader) {
		if (value == null || value.isBlank())
			return defaultIndex;
		if (isEmptySpec(value))
			return -1;
		int matched = resolveOrRegisterShip(value, extraLoader);
		if (matched >= 0)
			return matched;
		System.err.println(property + "=" + value + " matches no ship option; using default");
		return defaultIndex;
	}

	/**
	 * Resolves a ship selector (built-in display name match, numeric index, or external
	 * {@link SubmarineController} FQCN) and dynamically registers external controllers into
	 * {@link #SHIP_OPTIONS} so they also appear in the interactive configuration dialog.
	 *
	 * @return index into {@link #SHIP_OPTIONS}, or {@code -1} if unresolved or empty
	 */
	static int resolveOrRegisterShip(String spec, ClassLoader extraLoader) {
		if (spec == null || spec.isBlank()) {
			return -1;
		}
		String trimmed = spec.trim();
		String needle = trimmed.toLowerCase(Locale.ROOT);
		if (isEmptySpec(needle)) {
			return -1;
		}
		// 1. Exact class-name match against already-registered options
		for (int i = 0; i < SHIP_OPTIONS.size(); i++) {
			if (trimmed.equals(SHIP_OPTIONS.get(i).className())) {
				return i;
			}
		}
		// 2. Display name exact match, then substring match (for short names like "Claude", "Codex", "Gemini")
		if (!trimmed.contains(".")) {
			for (int i = 0; i < SHIP_OPTIONS.size(); i++) {
				if (SHIP_OPTIONS.get(i).displayName().toLowerCase(Locale.ROOT).equals(needle)) {
					return i;
				}
			}
			for (int i = 0; i < SHIP_OPTIONS.size(); i++) {
				if (SHIP_OPTIONS.get(i).displayName().toLowerCase(Locale.ROOT).contains(needle)) {
					return i;
				}
			}
		}
		// 3. Numeric index
		try {
			int index = Integer.parseInt(trimmed);
			if (index >= 0 && index < SHIP_OPTIONS.size()) {
				return index;
			}
		} catch (NumberFormatException ignored) {
		}
		// 4. External SubmarineController FQCN (or built-in alias via ControllerLoader)
		try {
			var rc = ControllerLoader.resolve(trimmed, extraLoader);
			return registerIfAbsent(SHIP_OPTIONS, rc);
		} catch (RuntimeException e) {
			return -1;
		}
	}

	static void applyCliOverrides(String ship1Spec, String ship2Spec, String extraCp, Integer speedMultiplier) {
		applyCliOverrides(null, ship1Spec, ship2Spec, extraCp, speedMultiplier);
	}

	static void applyCliOverrides(
		String shipsSpec, String ship1Spec, String ship2Spec, String extraCp, Integer speedMultiplier) {
		ClassLoader loader = resolveExtraClassLoader(
				extraCp != null ? extraCp : System.getProperty("searobots.extraCp"));
		for (var provider : ControllerLoader.discoverServiceProviders(loader)) {
			registerIfAbsent(SHIP_OPTIONS, provider);
		}
		if (shipsSpec != null && !shipsSpec.isBlank()) {
			var parsed = parseShipsSpec(shipsSpec, loader);
			if (!parsed.isEmpty()) {
				selectedRoster = parsed;
				savedFreeForAllRoster = null;
			} else {
				System.err.println("--ships=" + shipsSpec + " matched no vessel types");
			}
		} else {
			boolean hasShip1 = ship1Spec != null && !ship1Spec.isBlank();
			boolean hasShip2 = ship2Spec != null && !ship2Spec.isBlank();
			if (hasShip1 || hasShip2) {
				VesselSlot slot0 = !selectedRoster.isEmpty() ? selectedRoster.get(0)
						: new VesselSlot(OPT_GEMINI, ColorOption.GREEN.ordinal());
				VesselSlot slot1 = selectedRoster.size() > 1 ? selectedRoster.get(1)
						: new VesselSlot(OPT_CLAUDE, ColorOption.RED.ordinal());
				boolean keep0 = true;
				boolean keep1 = selectedRoster.size() > 1 || hasShip2;
				if (hasShip1) {
					if (isEmptySpec(ship1Spec)) {
						keep0 = false;
					} else {
						int idx = resolveOrRegisterShip(ship1Spec, loader);
						if (idx >= 0) {
							slot0 = new VesselSlot(idx, slot0.colorIndex());
						} else {
							System.err.println(
									"--ship1=" + ship1Spec + " matches no built-in ship or SubmarineController class");
						}
					}
				}
				if (hasShip2) {
					if (isEmptySpec(ship2Spec)) {
						keep1 = false;
					} else {
						int idx = resolveOrRegisterShip(ship2Spec, loader);
						if (idx >= 0) {
							slot1 = new VesselSlot(idx, slot1.colorIndex());
						} else {
							System.err.println(
									"--ship2=" + ship2Spec + " matches no built-in ship or SubmarineController class");
						}
					}
				}
				var updated = new ArrayList<VesselSlot>();
				if (keep0)
					updated.add(slot0);
				if (keep1)
					updated.add(slot1);
				for (int i = 2; i < selectedRoster.size(); i++) {
					updated.add(selectedRoster.get(i));
				}
				selectedRoster = List.copyOf(updated);
				savedFreeForAllRoster = null;
			}
		}
		if (speedMultiplier != null) {
			int[] speeds = {1, 2, 4, 8, 16};
			for (int i = 0; i < speeds.length; i++) {
				if (speeds[i] == speedMultiplier) {
					selectedSpeedMultiplier = i;
					break;
				}
			}
		}
	}

	static List<ShipOption> shipOptions() {
		return List.copyOf(SHIP_OPTIONS);
	}

	static int findShipOptionIndex(String query) {
		return resolveOrRegisterShip(query, resolveExtraClassLoader(System.getProperty("searobots.extraCp")));
	}

	static int findColorOptionIndex(String query) {
		if (query == null || query.isBlank())
			return -1;
		String needle = query.trim().toLowerCase(Locale.ROOT);
		ColorOption[] colors = ColorOption.values();
		for (int i = 0; i < colors.length; i++) {
			if (colors[i].displayName().toLowerCase(Locale.ROOT).equals(needle))
				return i;
		}
		for (int i = 0; i < colors.length; i++) {
			if (colors[i].displayName().toLowerCase(Locale.ROOT).startsWith(needle))
				return i;
		}
		for (int i = 0; i < colors.length; i++) {
			if (colors[i].displayName().toLowerCase(Locale.ROOT).contains(needle))
				return i;
		}
		return -1;
	}

	static List<VesselSlot> trimForCompetition(List<VesselSlot> ffaRoster) {
		var kept = new ArrayList<VesselSlot>(2);
		for (var slot : ffaRoster) {
			if (!slot.option().isSurface()) {
				kept.add(slot);
				if (kept.size() == 2)
					break;
			}
		}
		while (kept.size() < 2) {
			kept.add(nextSubSlot(kept));
		}
		return List.copyOf(kept);
	}

	static VesselSlot nextSubSlot(List<VesselSlot> existing) {
		int[] counts = new int[SHIP_OPTIONS.size()];
		for (var slot : existing) {
			if (slot.optionIndex() >= 0 && slot.optionIndex() < counts.length) {
				counts[slot.optionIndex()]++;
			}
		}
		int bestOpt = OPT_GEMINI;
		int bestCount = Integer.MAX_VALUE;
		for (int i = 0; i < SHIP_OPTIONS.size(); i++) {
			if (SHIP_OPTIONS.get(i).isSurface())
				continue;
			if (counts[i] < bestCount) {
				bestCount = counts[i];
				bestOpt = i;
			}
		}
		return new VesselSlot(bestOpt, nextColorIndex(existing, false));
	}

	static VesselSlot nextSurfaceShipSlot(List<VesselSlot> existing) {
		return new VesselSlot(OPT_SHIP_DRONE, nextColorIndex(existing, true));
	}

	static int nextColorIndex(List<VesselSlot> existing, boolean preferSilver) {
		ColorOption[] palette = ColorOption.values();
		int[] counts = new int[palette.length];
		for (var slot : existing) {
			if (slot.colorIndex() >= 0 && slot.colorIndex() < counts.length) {
				counts[slot.colorIndex()]++;
			}
		}
		int silverIdx = ColorOption.SILVER.ordinal();
		if (preferSilver && counts[silverIdx] == 0) {
			return silverIdx;
		}
		int bestColor = 0;
		int bestCount = Integer.MAX_VALUE;
		for (int i = 0; i < palette.length; i++) {
			if (counts[i] < bestCount) {
				bestCount = counts[i];
				bestColor = i;
			}
		}
		return bestColor;
	}

	static int nextAllowedOptionIndex(int currentIndex, boolean submarinesOnly) {
		int count = SHIP_OPTIONS.size();
		for (int step = 1; step <= count; step++) {
			int next = (currentIndex + step) % count;
			if (!submarinesOnly || !SHIP_OPTIONS.get(next).isSurface())
				return next;
		}
		return OPT_GEMINI;
	}

	private Container window;
	private RosterDraft draft;
	private int speedIndex;
	private Runnable onConfirm;
	private TextField seedField;
	private String currentSeedText = "";

	SubmarineScene3D scene; // for dialogOpen flag
	// Callback to set the seed externally
	java.util.function.LongConsumer onSeedChanged;
	java.util.function.LongSupplier seedSupplier;
	SimulationManager simManager;

	SimConfigState(Runnable onConfirm) {
		this.onConfirm = onConfirm;
	}

	@Override
	protected void initialize(Application app) {
	}

	@Override
	protected void onEnable() {
		if (scene != null)
			scene.dialogOpen = true;
		var app = (SimpleApplication) getApplication();

		draft = openDraftFromSelection();
		speedIndex = selectedSpeedMultiplier;
		currentSeedText = seedSupplier != null ? Long.toHexString(seedSupplier.getAsLong()) : "";

		rebuildWindow();

		// Ctrl+V paste into seed field (use GLFW to check Ctrl modifier)
		var im = app.getInputManager();
		im.addMapping("PasteSeed", new KeyTrigger(KeyInput.KEY_V));
		im.addListener((ActionListener) (name, isPressed, tpf) -> {
			if (!isPressed || seedField == null)
				return;
			long win = org.lwjgl.glfw.GLFW.glfwGetCurrentContext();
			int lctrl = org.lwjgl.glfw.GLFW.glfwGetKey(win, org.lwjgl.glfw.GLFW.GLFW_KEY_LEFT_CONTROL);
			int rctrl = org.lwjgl.glfw.GLFW.glfwGetKey(win, org.lwjgl.glfw.GLFW.GLFW_KEY_RIGHT_CONTROL);
			if (lctrl != org.lwjgl.glfw.GLFW.GLFW_PRESS && rctrl != org.lwjgl.glfw.GLFW.GLFW_PRESS)
				return;
			String clip = org.lwjgl.glfw.GLFW.glfwGetClipboardString(win);
			if (clip != null && !clip.isBlank()) {
				seedField.setText(clip.trim());
			}
		}, "PasteSeed");
	}

	private void rebuildWindow() {
		var app = (SimpleApplication) getApplication();
		if (seedField != null) {
			currentSeedText = seedField.getText();
		}
		if (window != null) {
			window.removeFromParent();
		}

		window = new Container(new SpringGridLayout(Axis.Y, Axis.X, FillMode.Even, FillMode.Last));
		window.addChild(new Label("Simulation Configuration", new ElementId("title")));
		window.addChild(new Label("")); // spacer

		// Mode selector
		var modeRow = window
				.addChild(new Container(new SpringGridLayout(Axis.X, Axis.Y, FillMode.None, FillMode.Last)));
		modeRow.addChild(new Label("Mode:  "));
		var modeBtn = modeRow.addChild(new Button(SIM_TYPES[draft.simTypeIndex]));
		modeBtn.addClickCommands(b -> {
			draft.toggleMode();
			rebuildWindow();
		});

		// Quick presets (visible in Free-for-all mode)
		if (!draft.isCompetition()) {
			var presetRow = window
					.addChild(new Container(new SpringGridLayout(Axis.X, Axis.Y, FillMode.None, FillMode.None)));
			presetRow.addChild(new Label("Presets:  "));
			addPresetButton(presetRow, "Duel", duelPreset());
			addPresetButton(presetRow, "3-Way FFA", threeWayPreset());
			addPresetButton(presetRow, "3-Way + 2 Ships", threeWayWithShipsPreset());
		}

		window.addChild(new Label("")); // spacer

		// Vessel roster header
		String rosterHeader = draft.isCompetition() && draft.savedFreeForAllRoster != null
				? String.format("Vessels (%d)  (2-way - full roster saved):", draft.roster.size())
				: String.format("Vessels (%d):", draft.roster.size());
		var headerLabel = window.addChild(new Label(rosterHeader));
		if (draft.isCompetition() && draft.savedFreeForAllRoster != null) {
			headerLabel.setColor(HINT_COLOR);
		}

		// Vessel rows grid (aligned columns: #slot | Color | Type | [x])
		var rosterGrid = window
				.addChild(new Container(new SpringGridLayout(Axis.Y, Axis.X, FillMode.None, FillMode.None)));
		boolean showRemove = !draft.isCompetition() && draft.roster.size() > 1;
		for (int i = 0; i < draft.roster.size(); i++) {
			final int rowIdx = i;
			var slot = draft.roster.get(i);
			var slotLabel = new Label(String.format("#%-2d", i + 1));
			slotLabel.setInsets(new Insets3f(2, 4, 2, 8));
			rosterGrid.addChild(slotLabel, i, 0);

			var colorOpt = slot.color();
			var colorBtn = new Button(formatColorButton(colorOpt));
			colorBtn.setInsets(new Insets3f(2, 4, 2, 8));
			applyColorStyle(colorBtn, colorOpt);
			colorBtn.addClickCommands(b -> {
				var updated = draft.cycleColor(rowIdx);
				colorBtn.setText(formatColorButton(updated.color()));
				applyColorStyle(colorBtn, updated.color());
				layoutWindow();
			});
			rosterGrid.addChild(colorBtn, i, 1);

			var typeBtn = new Button(formatOptionButton(slot.option()));
			typeBtn.setInsets(new Insets3f(2, 4, 2, 8));
			typeBtn.addClickCommands(b -> {
				var updated = draft.cycleOption(rowIdx);
				typeBtn.setText(formatOptionButton(updated.option()));
				layoutWindow();
			});
			rosterGrid.addChild(typeBtn, i, 2);

			if (showRemove) {
				var removeBtn = new Button("[x]");
				removeBtn.setColor(REMOVE_BUTTON_COLOR);
				removeBtn.setHighlightColor(ColorRGBA.White);
				removeBtn.setInsets(new Insets3f(2, 4, 2, 4));
				removeBtn.addClickCommands(b -> {
					if (draft.removeSlot(rowIdx)) {
						rebuildWindow();
					}
				});
				rosterGrid.addChild(removeBtn, i, 3);
			}
		}

		// Add vessel buttons (Free-for-all mode only)
		if (!draft.isCompetition()) {
			if (draft.roster.size() < MAX_VESSELS) {
				var addRow = window
						.addChild(new Container(new SpringGridLayout(Axis.X, Axis.Y, FillMode.None, FillMode.None)));
				var addSubBtn = addRow.addChild(new Button("+ Add Sub"));
				addSubBtn.setInsets(new Insets3f(4, 4, 2, 8));
				addSubBtn.addClickCommands(b -> {
					if (draft.addSub()) {
						rebuildWindow();
					}
				});
				var addShipBtn = addRow.addChild(new Button("+ Add Surface Ship"));
				addShipBtn.setInsets(new Insets3f(4, 4, 2, 4));
				addShipBtn.addClickCommands(b -> {
					if (draft.addSurfaceShip()) {
						rebuildWindow();
					}
				});
			} else {
				var capLabel = window.addChild(new Label("(Maximum " + MAX_VESSELS + " vessels reached)"));
				capLabel.setColor(HINT_COLOR);
			}
		}

		window.addChild(new Label("")); // spacer

		// Speed selector
		addSelector(window, "Initial speed:  ", SPEED_OPTIONS, speedIndex, i -> speedIndex = i);

		// Seed field
		var seedRow = window
				.addChild(new Container(new SpringGridLayout(Axis.X, Axis.Y, FillMode.None, FillMode.Last)));
		seedRow.addChild(new Label("Seed (hex):  "));
		seedField = seedRow.addChild(new TextField(currentSeedText));
		seedField.setPreferredSize(new Vector3f(220, 22, 0));

		window.addChild(new Label("")); // spacer

		// Simulation options
		if (simManager != null) {
			window.addChild(new Label("-- Options --"));
			addToggle(window, "Pause on ship death", simManager.pauseOnDeath, v -> simManager.pauseOnDeath = v);
			addToggle(window, "Pause on torpedo solution", simManager.pauseOnTorpedoSolution,
					v -> simManager.pauseOnTorpedoSolution = v);
			addToggle(window, "Pause on torpedo launch", simManager.pauseOnTorpedoLaunch,
					v -> simManager.pauseOnTorpedoLaunch = v);
			addToggle(window, "Inject competition objectives", simManager.injectObjectives,
					v -> simManager.injectObjectives = v);
		}

		window.addChild(new Label("")); // spacer

		// Buttons
		var buttonRow = window.addChild(new Container(new SpringGridLayout(Axis.X, Axis.Y)));
		var startBtn = buttonRow.addChild(new Button("Start"));
		startBtn.addClickCommands(b -> confirm());
		var cancelBtn = buttonRow.addChild(new Button("Cancel"));
		cancelBtn.addClickCommands(b -> close());

		app.getGuiNode().attachChild(window);
		layoutWindow();
	}

	private void addPresetButton(Container parent, String label, List<VesselSlot> preset) {
		var btn = parent.addChild(new Button(label));
		btn.setInsets(new Insets3f(2, 4, 2, 6));
		btn.addClickCommands(b -> {
			draft.applyPreset(preset);
			rebuildWindow();
		});
	}

	private static String formatColorButton(ColorOption color) {
		return String.format("[ %-7s ]", color.displayName());
	}

	private static String formatOptionButton(ShipOption option) {
		return String.format("%-20s", option.displayName());
	}

	private static void applyColorStyle(Button button, ColorOption color) {
		ColorRGBA base = color.jmeColor();
		ColorRGBA highlight = base.clone().interpolateLocal(ColorRGBA.White, 0.35f);
		button.setColor(base);
		button.setHighlightColor(highlight);
		button.setFocusColor(highlight);
	}

	@Override
	public void update(float tpf) {
		if (window != null)
			layoutWindow();
	}

	private void layoutWindow() {
		var camera = getApplication().getCamera();
		var size = window.getPreferredSize();
		float scale = Math.min(1f, Math.min((camera.getWidth() - 24f) / Math.max(1, size.x),
				(camera.getHeight() - 24f) / Math.max(1, size.y)));
		scale = Math.max(.1f, scale);
		window.setLocalScale(scale);
		window.setLocalTranslation((camera.getWidth() - size.x * scale) * .5f,
				(camera.getHeight() + size.y * scale) * .5f, 10);
	}

	private void addToggle(
		Container parent, String label, boolean initial, java.util.function.Consumer<Boolean> onChange) {
		var btn = parent.addChild(new Button((initial ? "[x] " : "[ ] ") + label));
		final boolean[] state = {initial};
		btn.addClickCommands(b -> {
			state[0] = !state[0];
			btn.setText((state[0] ? "[x] " : "[ ] ") + label);
			onChange.accept(state[0]);
		});
	}

	private void addSelector(
		Container parent, String label, String[] options, int selectedIndex, java.util.function.IntConsumer onChange) {
		var row = parent.addChild(new Container(new SpringGridLayout(Axis.X, Axis.Y, FillMode.None, FillMode.Last)));
		row.addChild(new Label(label));

		// Cycle-button: click to advance to the next option
		var btn = row.addChild(new Button(options[selectedIndex]));
		final int[] current = {selectedIndex};
		btn.addClickCommands(b -> {
			current[0] = (current[0] + 1) % options.length;
			btn.setText(options[current[0]]);
			onChange.accept(current[0]);
		});
	}

	private void confirm() {
		commitDraft(draft, speedIndex);

		// Parse seed if changed
		if (seedField != null && onSeedChanged != null) {
			String text = seedField.getText().trim();
			if (!text.isEmpty()) {
				try {
					onSeedChanged.accept(parseSeed(text));
				} catch (NumberFormatException e) {
					System.out.println("Invalid seed: " + text);
				}
			}
		}

		close();
		if (onConfirm != null)
			onConfirm.run();
	}

	static void commitDraft(RosterDraft draft, int speedIdx) {
		selectedSimType = draft.simTypeIndex;
		selectedRoster = List.copyOf(draft.roster);
		savedFreeForAllRoster = draft.savedFreeForAllRoster != null ? List.copyOf(draft.savedFreeForAllRoster) : null;
		selectedSpeedMultiplier = speedIdx;
	}

	static RosterDraft openDraftFromSelection() {
		var initialRoster = selectedRoster.isEmpty() ? duelPreset() : selectedRoster;
		return new RosterDraft(selectedSimType, initialRoster, savedFreeForAllRoster);
	}

	/**
	 * A seed as typed by the user: hexadecimal (with optional {@code 0x}/{@code 0X} prefix), as the
	 * viewer shows seeds (title bar, this dialog), or failing that a signed decimal number.
	 *
	 * @throws NumberFormatException
	 *             if the text is neither
	 */
	static long parseSeed(String text) {
		String trimmed = text.trim();
		if (trimmed.startsWith("0x") || trimmed.startsWith("0X")) {
			return Long.parseUnsignedLong(trimmed.substring(2), 16);
		}
		try {
			return Long.parseUnsignedLong(trimmed, 16);
		} catch (NumberFormatException e) {
			return Long.parseLong(trimmed);
		}
	}

	private void close() {
		if (window != null) {
			window.removeFromParent();
			window = null;
		}
		setEnabled(false);
	}

	@Override
	protected void onDisable() {
		if (scene != null)
			scene.dialogOpen = false;
		if (window != null) {
			window.removeFromParent();
			window = null;
		}
		seedField = null;
		var im = getApplication().getInputManager();
		if (im.hasMapping("PasteSeed")) {
			im.deleteMapping("PasteSeed");
		}
	}

	@Override
	protected void cleanup(Application app) {
	}

	// --- Static helpers ---

	static boolean isCompetitionMode() {
		return selectedSimType == MODE_COMPETITION;
	}

	static List<VesselSlot> currentRoster() {
		return List.copyOf(selectedRoster);
	}

	static int currentRosterSize() {
		return selectedRoster.size();
	}

	static List<SubmarineController> currentControllers() {
		var result = new ArrayList<SubmarineController>(selectedRoster.size());
		for (var slot : selectedRoster) {
			result.add(slot.option().factory().get());
		}
		return result;
	}

	static List<VehicleConfig> currentVehicleConfigs() {
		var result = new ArrayList<VehicleConfig>(selectedRoster.size());
		for (var slot : selectedRoster) {
			result.add(slot.option().vehicleConfig());
		}
		return result;
	}

	static List<String> currentNames() {
		var result = new ArrayList<String>(selectedRoster.size());
		for (var slot : selectedRoster) {
			result.add(slot.option().displayName());
		}
		return result;
	}

	static List<Supplier<SubmarineController>> currentFactories() {
		var result = new ArrayList<Supplier<SubmarineController>>(selectedRoster.size());
		for (var slot : selectedRoster) {
			result.add(slot.option().factory());
		}
		return result;
	}

	static List<Color> currentColors() {
		var result = new ArrayList<Color>(selectedRoster.size());
		for (var slot : selectedRoster) {
			result.add(slot.color().awtColor());
		}
		return result;
	}

	static int getSpeedMultiplier() {
		return new int[] {1, 2, 4, 8, 16}[selectedSpeedMultiplier];
	}
}
