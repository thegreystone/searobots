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
import com.jme3.math.ColorRGBA;
import com.simsilica.lemur.Axis;
import com.simsilica.lemur.Button;
import com.simsilica.lemur.Container;
import com.simsilica.lemur.FillMode;
import com.simsilica.lemur.Insets3f;
import com.simsilica.lemur.Label;
import com.simsilica.lemur.component.SpringGridLayout;
import com.simsilica.lemur.style.ElementId;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;
import java.util.function.BiConsumer;

/**
 * Lemur dialog shown when a {@code .zip} archive containing multiple {@code .srl} combat logs is
 * dropped onto the viewer (or opened from the command line / command palette), letting the user
 * inspect series results and pick which match to play.
 */
final class ReplayPickerState extends BaseAppState {

	static final int PAGE_SIZE = 14;

	private static final ColorRGBA SUBTITLE_COLOR = new ColorRGBA(0.68f, 0.86f, 0.96f, 1f);
	private static final ColorRGBA SUMMARY_COLOR = new ColorRGBA(0.86f, 0.92f, 0.98f, 1f);
	private static final ColorRGBA DECISIVE_COLOR = new ColorRGBA(0.45f, 0.95f, 0.68f, 1f);
	private static final ColorRGBA DRAW_COLOR = new ColorRGBA(0.68f, 0.76f, 0.84f, 1f);
	private static final ColorRGBA ACTIVE_BUTTON_COLOR = new ColorRGBA(1.0f, 0.90f, 0.42f, 1f);
	private static final ColorRGBA DECISIVE_BUTTON_COLOR = new ColorRGBA(0.82f, 0.98f, 0.90f, 1f);
	private static final ColorRGBA DRAW_BUTTON_COLOR = new ColorRGBA(0.80f, 0.86f, 0.92f, 1f);
	private static final ColorRGBA BEST_BUTTON_COLOR = new ColorRGBA(0.42f, 0.92f, 0.78f, 1f);
	private static final ColorRGBA META_COLOR = new ColorRGBA(0.75f, 0.83f, 0.90f, 1f);
	private static final ColorRGBA SPECTACLE_HIGH_COLOR = new ColorRGBA(1.0f, 0.84f, 0.38f, 1f);

	private final BiConsumer<ReplayArchive, ReplayArchive.MatchEntry> onSelectMatch;
	SubmarineScene3D scene;

	private ReplayArchive archive;
	private String activeEntryName;
	private boolean sortBySpectacle;
	private int pageIndex;
	private Container window;

	ReplayPickerState(BiConsumer<ReplayArchive, ReplayArchive.MatchEntry> onSelectMatch) {
		this.onSelectMatch = onSelectMatch;
	}

	void setArchive(ReplayArchive archive, String activeEntryName) {
		boolean differentArchive = this.archive == null || archive == null
				|| !this.archive.zipPath().equals(archive.zipPath());
		this.archive = archive;
		this.activeEntryName = activeEntryName;
		if (differentArchive) {
			this.sortBySpectacle = false;
			this.pageIndex = 0;
		}
		if (isEnabled() && getApplication() != null) {
			rebuildWindow();
		}
	}

	void setActiveEntryName(String activeEntryName) {
		this.activeEntryName = activeEntryName;
	}

	ReplayArchive archive() {
		return archive;
	}

	@Override
	protected void initialize(Application app) {
	}

	@Override
	protected void onEnable() {
		if (archive == null || archive.entries().isEmpty()) {
			setEnabled(false);
			return;
		}
		if (scene != null) {
			scene.dialogOpen = true;
		}
		rebuildWindow();
	}

	static List<ReplayArchive.MatchEntry> orderedEntries(ReplayArchive archive, boolean sortBySpectacle) {
		if (archive == null) {
			return List.of();
		}
		if (!sortBySpectacle || !archive.hasSpectacleScores()) {
			return archive.entries();
		}
		var copy = new ArrayList<>(archive.entries());
		copy.sort(Comparator
				.comparingDouble(
						(ReplayArchive.MatchEntry e) -> e.spectacle() != null ? -e.spectacle() : Double.MAX_VALUE)
				.thenComparingInt(ReplayArchive.MatchEntry::gameNumber));
		return List.copyOf(copy);
	}

	private void rebuildWindow() {
		var app = (SimpleApplication) getApplication();
		if (window != null) {
			window.removeFromParent();
			window = null;
		}
		if (archive == null || archive.entries().isEmpty()) {
			return;
		}

		window = new Container(new SpringGridLayout(Axis.Y, Axis.X, FillMode.Even, FillMode.Last));

		String zipName = archive.zipPath().getFileName() != null ? archive.zipPath().getFileName().toString()
				: archive.zipPath().toString();
		window.addChild(
				new Label("Select Match - " + zipName + " (" + archive.entries().size() + ")", new ElementId("title")));

		if (archive.matchup() != null && !archive.matchup().isBlank()) {
			var matchupLabel = window.addChild(new Label("Matchup: " + archive.matchup()));
			matchupLabel.setColor(SUBTITLE_COLOR);
		}
		if (archive.summary() != null && !archive.summary().isBlank()) {
			var summaryLabel = window.addChild(new Label(archive.summary()));
			summaryLabel.setColor(SUMMARY_COLOR);
		}

		window.addChild(new Label("")); // spacer

		List<ReplayArchive.MatchEntry> entries = orderedEntries(archive, sortBySpectacle);
		int totalPages = Math.max(1, (entries.size() + PAGE_SIZE - 1) / PAGE_SIZE);
		pageIndex = Math.clamp(pageIndex, 0, totalPages - 1);

		boolean hasSpectacle = archive.hasSpectacleScores();
		boolean showToolbar = hasSpectacle || totalPages > 1;
		if (showToolbar) {
			var toolbar = window
					.addChild(new Container(new SpringGridLayout(Axis.X, Axis.Y, FillMode.None, FillMode.None)));
			if (hasSpectacle) {
				archive.bestSpectacleEntry().ifPresent(best -> {
					String label = String.format(Locale.ROOT, "Play Best Spectacle (#%d - %.1f)", best.gameNumber(),
							best.spectacle());
					var bestBtn = toolbar.addChild(new Button(label));
					bestBtn.setColor(BEST_BUTTON_COLOR);
					bestBtn.setHighlightColor(ColorRGBA.White);
					bestBtn.setInsets(new Insets3f(2, 4, 2, 10));
					bestBtn.addClickCommands(b -> selectEntry(best));
				});

				var sortBtn = toolbar
						.addChild(new Button("Order: " + (sortBySpectacle ? "[ Spectacle ]" : "[ Game # ]")));
				sortBtn.setInsets(new Insets3f(2, 4, 2, 10));
				sortBtn.addClickCommands(b -> {
					sortBySpectacle = !sortBySpectacle;
					pageIndex = 0;
					rebuildWindow();
				});
			}
			if (totalPages > 1) {
				var prevBtn = toolbar.addChild(new Button("< Prev"));
				prevBtn.setInsets(new Insets3f(2, 4, 2, 6));
				prevBtn.addClickCommands(b -> {
					pageIndex = (pageIndex - 1 + totalPages) % totalPages;
					rebuildWindow();
				});
				var pageLabel = toolbar.addChild(new Label("Page " + (pageIndex + 1) + "/" + totalPages));
				pageLabel.setColor(META_COLOR);
				pageLabel.setInsets(new Insets3f(2, 6, 2, 6));
				var nextBtn = toolbar.addChild(new Button("Next >"));
				nextBtn.setInsets(new Insets3f(2, 6, 2, 4));
				nextBtn.addClickCommands(b -> {
					pageIndex = (pageIndex + 1) % totalPages;
					rebuildWindow();
				});
			}
			window.addChild(new Label("")); // spacer
		}

		boolean manifestCols = archive.hasManifestMetadata();
		var grid = window.addChild(new Container(new SpringGridLayout(Axis.Y, Axis.X, FillMode.None, FillMode.None)));

		int start = pageIndex * PAGE_SIZE;
		int end = Math.min(entries.size(), start + PAGE_SIZE);
		for (int idx = start; idx < end; idx++) {
			int row = idx - start;
			ReplayArchive.MatchEntry entry = entries.get(idx);
			boolean isActive = entry.entryName().equals(activeEntryName);
			boolean decisive = entry.isDecisive();

			var playBtn = new Button(entry.formatMatchButton(isActive));
			playBtn.setInsets(new Insets3f(2, 6, 2, 12));
			ColorRGBA btnColor = isActive ? ACTIVE_BUTTON_COLOR
					: (decisive ? DECISIVE_BUTTON_COLOR : DRAW_BUTTON_COLOR);
			playBtn.setColor(btnColor);
			playBtn.setHighlightColor(ColorRGBA.White);
			playBtn.addClickCommands(b -> selectEntry(entry));
			grid.addChild(playBtn, row, 0);

			if (manifestCols) {
				var outcomeLabel = new Label(entry.formatOutcome());
				outcomeLabel.setColor(decisive ? DECISIVE_COLOR : DRAW_COLOR);
				outcomeLabel.setInsets(new Insets3f(2, 6, 2, 12));
				grid.addChild(outcomeLabel, row, 1);

				var hpLabel = new Label(entry.formatHp());
				hpLabel.setColor(META_COLOR);
				hpLabel.setInsets(new Insets3f(2, 6, 2, 12));
				grid.addChild(hpLabel, row, 2);

				var durLabel = new Label(entry.formatDuration());
				durLabel.setColor(META_COLOR);
				durLabel.setInsets(new Insets3f(2, 6, 2, 12));
				grid.addChild(durLabel, row, 3);

				if (hasSpectacle) {
					var specLabel = new Label(entry.formatSpectacle());
					boolean highSpec = entry.spectacle() != null && entry.spectacle() >= 30.0;
					specLabel.setColor(highSpec ? SPECTACLE_HIGH_COLOR : DRAW_COLOR);
					specLabel.setInsets(new Insets3f(2, 6, 2, 4));
					grid.addChild(specLabel, row, 4);
				}
			} else {
				var vesselsLabel = new Label(entry.vesselsLabel() != null ? entry.vesselsLabel() : "");
				vesselsLabel.setColor(SUMMARY_COLOR);
				vesselsLabel.setInsets(new Insets3f(2, 6, 2, 12));
				grid.addChild(vesselsLabel, row, 1);

				var seedLabel = new Label(
						entry.seedHex() != null && !entry.seedHex().isBlank() ? "seed " + entry.seedHex() : "");
				seedLabel.setColor(META_COLOR);
				seedLabel.setInsets(new Insets3f(2, 6, 2, 12));
				grid.addChild(seedLabel, row, 2);

				var sizeLabel = new Label(entry.formatSizeOrSeed());
				sizeLabel.setColor(DRAW_COLOR);
				sizeLabel.setInsets(new Insets3f(2, 6, 2, 4));
				grid.addChild(sizeLabel, row, 3);
			}
		}

		window.addChild(new Label("")); // spacer
		var closeBtn = window.addChild(new Button("Close [Esc]"));
		closeBtn.addClickCommands(b -> close());

		app.getGuiNode().attachChild(window);
		layoutWindow();
	}

	private void selectEntry(ReplayArchive.MatchEntry entry) {
		ReplayArchive selectedArchive = this.archive;
		this.activeEntryName = entry.entryName();
		close();
		if (selectedArchive != null && onSelectMatch != null) {
			onSelectMatch.accept(selectedArchive, entry);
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
	public void update(float tpf) {
		if (window != null) {
			layoutWindow();
		}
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

	@Override
	protected void onDisable() {
		if (scene != null) {
			scene.dialogOpen = false;
		}
		if (window != null) {
			window.removeFromParent();
			window = null;
		}
	}

	@Override
	protected void cleanup(Application app) {
	}
}
