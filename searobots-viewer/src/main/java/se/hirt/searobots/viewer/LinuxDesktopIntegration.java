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

import java.util.Locale;
import java.util.Map;

import org.lwjgl.glfw.GLFW;

import com.jme3.app.Application;
import com.jme3.system.JmeContext;
import com.jme3.system.lwjgl.LwjglWindow;

/**
 * Linux desktop integration for the GLFW viewer window: a stable window identity (Wayland app_id
 * and X11 WM_CLASS), so GNOME and other desktops can name the window and match it to
 * {@code searobots-viewer.desktop}, and an event pump that answers the compositor's liveness ping
 * during long setup steps.
 */
final class LinuxDesktopIntegration {
	/**
	 * Wayland app_id and X11 WM_CLASS class name. Shown as the app name when no desktop entry
	 * matches.
	 */
	static final String APP_ID = "SeaRobots";
	/** X11 WM_CLASS instance name. */
	static final String X11_INSTANCE_NAME = "searobots-viewer";

	private static final boolean LINUX = System.getProperty("os.name", "").toLowerCase(Locale.ROOT).contains("linux");

	private LinuxDesktopIntegration() {
	}

	/**
	 * Makes every GLFW window jME creates (including F11 restarts) carry the SeaRobots identity.
	 * {@code LwjglWindow.createContext} calls {@code glfwDefaultWindowHints()}, which clears string
	 * hints set earlier, then runs the per-renderer entry of its private {@code RENDER_CONFIGS}
	 * map, then creates the window. Wrapping those entries is the only point between the reset and
	 * {@code glfwCreateWindow} that does not require copying {@code createContext} or switching to
	 * a custom renderer (which would change the requested OpenGL profile). If jME changes this
	 * internal, the viewer runs as before, just without the identity.
	 */
	static void installWindowIdentity() {
		if (!LINUX)
			return;
		try {
			addIdentityHints(renderConfigs());
		} catch (ReflectiveOperationException | RuntimeException e) {
			System.err.println("Window identity unavailable: " + e);
		}
	}

	@SuppressWarnings("unchecked")
	static Map<String, Runnable> renderConfigs() throws ReflectiveOperationException {
		var field = LwjglWindow.class.getDeclaredField("RENDER_CONFIGS");
		field.setAccessible(true);
		return (Map<String, Runnable>) field.get(null);
	}

	/**
	 * Wraps each renderer's window-hint setup so the identity hints follow it. Safe to call
	 * repeatedly.
	 */
	static void addIdentityHints(Map<String, Runnable> configs) {
		configs.replaceAll((renderer, config) -> isIdentityHints(config) ? config : new IdentityHints(config));
	}

	static boolean isIdentityHints(Runnable config) {
		return config instanceof IdentityHints;
	}

	/**
	 * Services pending window-system events between long render-thread setup steps, so the
	 * compositor does not flag the window as unresponsive. Call only from the update phase on the
	 * render thread: GLFW callbacks run synchronously here and a resize reshapes the viewports
	 * before this frame renders.
	 */
	static void pumpEvents(Application app) {
		if (LINUX && app.getContext() instanceof LwjglWindow window && window.getType() == JmeContext.Type.Display)
			GLFW.glfwPollEvents();
	}

	private record IdentityHints(Runnable config) implements Runnable {
		@Override
		public void run() {
			config.run();
			GLFW.glfwWindowHintString(GLFW.GLFW_WAYLAND_APP_ID, APP_ID);
			GLFW.glfwWindowHintString(GLFW.GLFW_X11_CLASS_NAME, APP_ID);
			GLFW.glfwWindowHintString(GLFW.GLFW_X11_INSTANCE_NAME, X11_INSTANCE_NAME);
		}
	}
}
