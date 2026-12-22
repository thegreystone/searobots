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

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.HashMap;
import java.util.Map;

import org.junit.jupiter.api.Test;

import com.jme3.system.AppSettings;

class LinuxDesktopIntegrationTest {
	@Test
	void jmeStillExposesPerRendererWindowHintSetup() throws ReflectiveOperationException {
		// The window identity hooks this jME internal; a jME upgrade that drops it must fail here.
		Map<String, Runnable> configs = LinuxDesktopIntegration.renderConfigs();
		assertTrue(configs.containsKey(AppSettings.LWJGL_OPENGL32), configs.keySet().toString());
	}

	@Test
	void identityHintsWrapEveryRendererOnce() {
		Runnable gl32 = () -> {
		};
		Runnable gl45 = () -> {
		};
		var configs = new HashMap<String, Runnable>(Map.of("gl32", gl32, "gl45", gl45));
		LinuxDesktopIntegration.addIdentityHints(configs);
		var wrapped = new HashMap<>(configs);
		LinuxDesktopIntegration.addIdentityHints(configs);

		assertEquals(2, configs.size());
		configs.forEach((renderer, config) -> {
			assertTrue(LinuxDesktopIntegration.isIdentityHints(config), renderer);
			assertSame(wrapped.get(renderer), config, renderer);
		});
		assertFalse(LinuxDesktopIntegration.isIdentityHints(gl32));
	}
}
