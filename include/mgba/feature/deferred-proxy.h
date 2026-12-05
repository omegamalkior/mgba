/* Copyright (c) 2013-2017 Jeffrey Pfau
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */
#ifndef VIDEO_DEFERRED_PROXY_H
#define VIDEO_DEFERRED_PROXY_H

#include <mgba-util/common.h>

CXX_GUARD_START

#include <mgba/feature/video-logger.h>

/* Same packets as the thread proxy, but kept in a buffer and rendered on the
 * calling thread when the frame is flushed. Rendering a whole frame at once
 * keeps the CPU emulation and the renderer from evicting each other's code
 * from a small instruction cache every scanline. */
struct mVideoDeferredProxy {
	struct mVideoLogger d;

	uint8_t* buffer;
	size_t capacity;
	size_t readOffset;
	size_t writeOffset;
	bool draining;

	unsigned vramBlocks; // VRAM blocks queued this frame
	unsigned heavyFrames;
};

void mVideoDeferredProxyCreate(struct mVideoDeferredProxy* renderer);

/* Call once per frame. Each VRAM block written during the frame is copied
 * twice per scanline it changes in; a game that keeps writing VRAM all frame
 * (bitmap modes, streamed graphics) pays more for that than deferring saves.
 * Returns true once that has lasted long enough to stop deferring. */
bool mVideoDeferredProxyFrameCheck(struct mVideoDeferredProxy* renderer);

CXX_GUARD_END

#endif
