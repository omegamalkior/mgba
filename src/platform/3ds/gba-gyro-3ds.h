/* Authentic GBA Cartridge Piezo Gyroscope Emulation for Nintendo 3DS
 * Models the NEC Tokin CG-L43 ceramic vibrating-beam gyroscope + 2.80V 12-bit
 * serial SAR ADC on the AGB-Y11 (WarioWare: Twisted! / Mawaru Made in Wario) PCB.
 *
 * Verified against:
 * - WarioWare: Twisted! (RZWE) ROM integrator: ((delta12 * 18000) >> 12) in 24.8
 *   fixed-point degrees/frame at 59.72750057 Hz -> 0.975333 ADC counts/(deg/s) for 1:1.
 * - GBATEK measured hardware points: 0x6C0 rest, 0x6DA at +27 deg/s, 0x73A at +125 deg/s,
 *   and asymmetric [0x354..0x9E3] op-amp saturation rails around Vref (~1.27V in 2.80V).
 * - CG-L43 2-pole synchronous demodulator low-pass response (~24.4 Hz -3 dB, tau = 4.2 ms
 *   x 2 critically damped, unity DC/integral gain, zero overshoot). */
#ifndef MGBA_3DS_GBA_GYRO_H
#define MGBA_3DS_GBA_GYRO_H

#include <3ds.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#define GBA_GYRO_CENTER_ADC      0x6C0
#define GBA_GYRO_MIN_ADC         0x354
#define GBA_GYRO_MAX_ADC         0x9E3
#define GBA_GYRO_COUNTS_PER_DPS  0.975333f
#define GBA_GYRO_DEADZONE_DPS    0.65f
#define GBA_GYRO_REJOIN_DPS      2.00f
#define GBA_GYRO_POLE_TAU_SEC    0.0042f
#define GBA_GYRO_LINEAR_KNEE_DPS 550.0f

struct CtrGbaGyroState {
	float dpsPerLsb;
	float lp1Dps;
	float lp2Dps;
	u64 lastTick;
	int32_t cachedAdc12;
	bool filterInit;
	bool hwGyroActive;
	bool hwAccelActive;
};

static inline void ctrGbaGyroResetFilter(struct CtrGbaGyroState* st) {
	if (st->dpsPerLsb <= 0.0f) {
		st->dpsPerLsb = 1.0f / 14.375f;
	}
	st->lp1Dps = 0.0f;
	st->lp2Dps = 0.0f;
	st->lastTick = 0;
	st->cachedAdc12 = GBA_GYRO_CENTER_ADC;
	st->filterInit = false;
}

static inline void ctrGbaGyroSetEnabled(struct CtrGbaGyroState* st, bool wantGyro, bool wantAccel) {
	if (wantGyro && !st->hwGyroActive) {
		HIDUSER_EnableGyroscope();
		float coeff = 0.0f;
		if (R_SUCCEEDED(HIDUSER_GetGyroscopeRawToDpsCoefficient(&coeff)) && coeff > 1.0f) {
			st->dpsPerLsb = 1.0f / coeff;
		} else {
			st->dpsPerLsb = 1.0f / 14.375f;
		}
		ctrGbaGyroResetFilter(st);
		st->hwGyroActive = true;
	} else if (!wantGyro && st->hwGyroActive) {
		HIDUSER_DisableGyroscope();
		st->hwGyroActive = false;
		ctrGbaGyroResetFilter(st);
	}

	if (wantAccel && !st->hwAccelActive) {
		HIDUSER_EnableAccelerometer();
		st->hwAccelActive = true;
	} else if (!wantAccel && st->hwAccelActive) {
		HIDUSER_DisableAccelerometer();
		st->hwAccelActive = false;
	}
}

static inline int32_t ctrGbaGyroSampleMGBARaw(void) {
	angularRate raw = *(const volatile angularRate*) &hidSharedMem[0x5C];
	return (int32_t) raw.y << 17;
}

static inline int32_t ctrGbaGyroSampleAdc12(struct CtrGbaGyroState* st) {
	int16_t rawZ;
	const volatile uint8_t* shm = (const volatile uint8_t*) hidSharedMem;
	uint32_t idx = *(const volatile uint32_t*) (shm + 0x168);
	if (idx < 32) {
		const volatile int16_t* entry = (const volatile int16_t*) (shm + 0x178 + idx * 6);
		rawZ = entry[2];
	} else {
		rawZ = (*(const volatile angularRate*) &hidSharedMem[0x5C]).y;
	}

	u64 now = svcGetSystemTick();
	u64 elapsed = now - st->lastTick;
	if (st->filterInit && elapsed < (SYSCLOCK_ARM11 / 4000)) {
		return st->cachedAdc12;
	}

	if (st->dpsPerLsb <= 0.0f) {
		st->dpsPerLsb = 1.0f / 14.375f;
	}
	float rawDps = (float) rawZ * st->dpsPerLsb;
	float absRaw = fabsf(rawDps);
	if (absRaw <= GBA_GYRO_DEADZONE_DPS) {
		rawDps = 0.0f;
	} else if (absRaw < GBA_GYRO_REJOIN_DPS) {
		float scaled = (absRaw - GBA_GYRO_DEADZONE_DPS) *
			(GBA_GYRO_REJOIN_DPS / (GBA_GYRO_REJOIN_DPS - GBA_GYRO_DEADZONE_DPS));
		rawDps = (rawDps > 0.0f) ? scaled : -scaled;
	}

	if (!st->filterInit || elapsed > (SYSCLOCK_ARM11 / 2)) {
		st->lp1Dps = rawDps;
		st->lp2Dps = rawDps;
		st->filterInit = true;
	} else {
		float dt = (float) elapsed * (1.0f / (float) SYSCLOCK_ARM11);
		float alpha = dt / (GBA_GYRO_POLE_TAU_SEC + dt);
		st->lp1Dps += alpha * (rawDps - st->lp1Dps);
		st->lp2Dps += alpha * (st->lp1Dps - st->lp2Dps);
	}
	st->lastTick = now;

	float rate = st->lp2Dps;
	float mag = fabsf(rate);
	float linCounts = GBA_GYRO_LINEAR_KNEE_DPS * GBA_GYRO_COUNTS_PER_DPS;
	float counts;
	if (mag <= GBA_GYRO_LINEAR_KNEE_DPS) {
		counts = mag * GBA_GYRO_COUNTS_PER_DPS;
	} else {
		float rail = (rate >= 0.0f)
			? (float) (GBA_GYRO_MAX_ADC - GBA_GYRO_CENTER_ADC)
			: (float) (GBA_GYRO_CENTER_ADC - GBA_GYRO_MIN_ADC);
		float excess = (mag - GBA_GYRO_LINEAR_KNEE_DPS) * GBA_GYRO_COUNTS_PER_DPS;
		float headroom = rail - linCounts;
		counts = linCounts + (excess * headroom) / (excess + headroom);
	}

	float signedCounts = (rate >= 0.0f) ? counts : -counts;
	int32_t adc12 = GBA_GYRO_CENTER_ADC +
		(int32_t) (signedCounts >= 0.0f ? (signedCounts + 0.5f) : (signedCounts - 0.5f));
	if (adc12 < GBA_GYRO_MIN_ADC) {
		adc12 = GBA_GYRO_MIN_ADC;
	} else if (adc12 > GBA_GYRO_MAX_ADC) {
		adc12 = GBA_GYRO_MAX_ADC;
	}
	st->cachedAdc12 = adc12;
	return adc12;
}

static inline int32_t ctrGbaGyroAdc12ToMGBASample(int32_t adc12) {
	return (int32_t) ((uint32_t) (adc12 - 0x700) << 21);
}

#endif
