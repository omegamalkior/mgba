/* Copyright (c) 2013-2017 Jeffrey Pfau
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/. */
#include <mgba/feature/deferred-proxy.h>

#include <mgba/internal/gba/video.h>

#define DEFERRED_CAPACITY 0x80000
#ifndef DEFERRED_HEAVY_BLOCKS
#define DEFERRED_HEAVY_BLOCKS 96
#endif
#define DEFERRED_HEAVY_FRAMES 30

static void _deferredInit(struct mVideoLogger* logger) {
	struct mVideoDeferredProxy* proxy = (struct mVideoDeferredProxy*) logger;
	proxy->capacity = DEFERRED_CAPACITY;
	proxy->buffer = malloc(proxy->capacity);
	proxy->readOffset = 0;
	proxy->writeOffset = 0;
	proxy->draining = false;
}

static void _deferredReset(struct mVideoLogger* logger) {
	struct mVideoDeferredProxy* proxy = (struct mVideoDeferredProxy*) logger;
	proxy->readOffset = 0;
	proxy->writeOffset = 0;
	proxy->vramBlocks = 0;
	proxy->heavyFrames = 0;
}

bool mVideoDeferredProxyFrameCheck(struct mVideoDeferredProxy* proxy) {
	if (proxy->vramBlocks >= DEFERRED_HEAVY_BLOCKS) {
		++proxy->heavyFrames;
	} else {
		proxy->heavyFrames = 0;
	}
	proxy->vramBlocks = 0;
	return proxy->heavyFrames >= DEFERRED_HEAVY_FRAMES;
}

static void _deferredDeinit(struct mVideoLogger* logger) {
	struct mVideoDeferredProxy* proxy = (struct mVideoDeferredProxy*) logger;
	free(proxy->buffer);
	proxy->buffer = NULL;
	proxy->capacity = 0;
	proxy->readOffset = 0;
	proxy->writeOffset = 0;
}

static void _deferredDrain(struct mVideoLogger* logger) {
	struct mVideoDeferredProxy* proxy = (struct mVideoDeferredProxy*) logger;
	if (proxy->draining) {
		return;
	}
	proxy->draining = true;
	while (proxy->readOffset < proxy->writeOffset) {
		if (!mVideoLoggerRendererRun(logger, false)) {
			mLOG(GBA_VIDEO, ERROR, "Deferred video queue got corrupted!");
			break;
		}
	}
	proxy->readOffset = 0;
	proxy->writeOffset = 0;
	proxy->draining = false;
}

static bool _deferredWriteData(struct mVideoLogger* logger, const void* data, size_t length) {
	struct mVideoDeferredProxy* proxy = (struct mVideoDeferredProxy*) logger;
	if (!proxy->buffer) {
		return false;
	}
	if (length == sizeof(struct mVideoLoggerDirtyInfo) && proxy->writeOffset + length + 0x1000 > proxy->capacity) {
		// A packet starts here and its payload (at most a VRAM block) might
		// not fit: render what is queued first
		_deferredDrain(logger);
	}
	if (proxy->writeOffset + length > proxy->capacity) {
		mLOG(GBA_VIDEO, ERROR, "Deferred video queue overflow");
		return false;
	}
	if (length == 0x1000) {
		++proxy->vramBlocks;
	}
	memcpy(&proxy->buffer[proxy->writeOffset], data, length);
	proxy->writeOffset += length;
	return true;
}

static bool _deferredReadData(struct mVideoLogger* logger, void* data, size_t length, bool block) {
	UNUSED(block);
	struct mVideoDeferredProxy* proxy = (struct mVideoDeferredProxy*) logger;
	if (proxy->readOffset + length > proxy->writeOffset) {
		return false;
	}
	if (data) {
		memcpy(data, &proxy->buffer[proxy->readOffset], length);
	}
	proxy->readOffset += length;
	return true;
}

static void _deferredPostEvent(struct mVideoLogger* logger, enum mVideoLoggerEvent event) {
	logger->handleEvent(logger, event);
}

static void _deferredNoop(struct mVideoLogger* logger) {
	UNUSED(logger);
}

void mVideoDeferredProxyCreate(struct mVideoDeferredProxy* renderer) {
	mVideoLoggerRendererCreate(&renderer->d, false);
	renderer->d.block = true;
	renderer->buffer = NULL;
	renderer->capacity = 0;
	renderer->readOffset = 0;
	renderer->writeOffset = 0;
	renderer->draining = false;
	renderer->vramBlocks = 0;
	renderer->heavyFrames = 0;

	renderer->d.init = _deferredInit;
	renderer->d.reset = _deferredReset;
	renderer->d.deinit = _deferredDeinit;
	renderer->d.lock = _deferredNoop;
	renderer->d.unlock = _deferredNoop;
	renderer->d.wait = _deferredDrain;
	renderer->d.wake = NULL;

	renderer->d.writeData = _deferredWriteData;
	renderer->d.readData = _deferredReadData;
	renderer->d.postEvent = _deferredPostEvent;
}

