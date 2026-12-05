#!/usr/bin/env python3
"""Test-only: add the Azahar timing hook to a standalone mGBA 3DS source tree.

Loads /mgba-test/rom.gba straight away, times every runFrame in emulated
ARM11 ticks, saves a few GBA frames and writes
sdmc:/mgba-test/out_<variant>/log.txt (variant read from
sdmc:/mgba-test/variant.txt). Works on 0.10.5, master and the dynarec branch.

usage: hook.py SOURCE_DIR
"""
import re
import sys

src = sys.argv[1]

HOOK = r'''
#if defined(__3DS__)
/* ---- Azahar test hook (test builds only) ---- */
#include <3ds.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <mgba/core/version.h>
#include <mgba/internal/arm/arm.h>
#if __has_include(<mgba/internal/arm/jit.h>)
#include <mgba/internal/arm/jit.h>
#define MAT_HAS_JIT 1
#endif
#define MAT_LAST 2400
static FILE* matLog = NULL;
static bool matDone = false;
static unsigned matFrames = 0;
static u64 matT0, matWin, matTotal, matMeasure, matWinStart;
static char matDir[96];

static void matRunBegin(struct mGUIRunner* runner) {
	(void) runner;
	if (!matLog && !matDone) {
		char variant[48] = "unknown";
		char name[128];
		FILE* v = fopen("sdmc:/mgba-test/variant.txt", "r");
		if (v) {
			if (fgets(variant, sizeof(variant), v)) {
				variant[strcspn(variant, "\r\n")] = '\0';
			}
			fclose(v);
		}
		mkdir("sdmc:/mgba-test", 0777);
		snprintf(matDir, sizeof(matDir), "sdmc:/mgba-test/out_%s", variant);
		mkdir(matDir, 0777);
		snprintf(name, sizeof(name), "%s/log.txt", matDir);
		matLog = fopen(name, "w");
		if (matLog) {
			fprintf(matLog, "variant %s version %s git %s\n", variant, projectVersion, gitCommit);
			fflush(matLog);
		}
		matWinStart = svcGetSystemTick();
	}
	matT0 = svcGetSystemTick();
}

static void matRunEnd(struct mGUIRunner* runner) {
	u64 d = svcGetSystemTick() - matT0;
	if (matDone || !matLog) {
		return;
	}
	++matFrames;
	matWin += d;
	matTotal += d;
	if (matFrames > 600) {
		matMeasure += d;
	}
	if (matFrames == 60 || matFrames == 1200) {
#ifdef MAT_HAS_JIT
		struct ARMCore* cpu = runner->core->cpu;
		fprintf(matLog, "jit %s\n", (cpu->jit && ARMJitIsEnabled(cpu)) ? "on" : "off");
#else
		fprintf(matLog, "jit none\n");
#endif
	}
	if (matFrames == 300 || matFrames == 900 || matFrames == 1500 || matFrames == 2100 || matFrames == 2399) {
		const void* pixels = NULL;
		size_t stride = 0;
		runner->core->getPixels(runner->core, &pixels, &stride);
		if (pixels) {
			char name[128];
			snprintf(name, sizeof(name), "%s/f%u_240x160.raw", matDir, matFrames);
			FILE* f = fopen(name, "wb");
			if (f) {
				unsigned y;
				for (y = 0; y < 160; ++y) {
					fwrite((const uint8_t*) pixels + y * stride * 2, 2, 240, f);
				}
				fclose(f);
			}
		}
	}
	if (matFrames % 60 == 0) {
		u64 now = svcGetSystemTick();
		fprintf(matLog, "frame %u run_ticks_per_frame %llu window_ticks %llu\n", matFrames,
		        (unsigned long long) (matWin / 60), (unsigned long long) (now - matWinStart));
		fflush(matLog);
		matWin = 0;
		matWinStart = now;
	}
	if (matFrames == MAT_LAST) {
		fprintf(matLog, "DONE frames %u avg_run_ticks_per_frame_after_600 %llu avg_all %llu\n", matFrames,
		        (unsigned long long) (matMeasure / (MAT_LAST - 600)), (unsigned long long) (matTotal / matFrames));
		fclose(matLog);
		matLog = NULL;
		matDone = true;
	}
}
#endif
'''

p = src + '/src/feature/gui/gui-runner.c'
s = open(p).read()
call = 'runner->core->runFrame(runner->core);'
assert s.count(call) == 1, s.count(call)
s = s.replace(call, 'matRunBegin(runner);\n\t\t\t' + call + '\n\t\t\tmatRunEnd(runner);')
fn = 'void mGUIRun(struct mGUIRunner* runner, const char* path) {'
assert s.count(fn) == 1
s = s.replace(fn, HOOK + '\n' + fn)
open(p, 'w').write(s)

p = src + '/src/platform/3ds/main.c'
s = open(p).read()
loop = 'mGUIRunloop(&runner);'
i = s.rfind(loop)
assert i >= 0
s = s[:i] + 'mGUIRun(&runner, "/mgba-test/rom.gba");' + s[i + len(loop):]
open(p, 'w').write(s)
print('hooked', src)
