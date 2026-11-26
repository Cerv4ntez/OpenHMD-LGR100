// Copyright 2018, Joey Ferwerda.
// SPDX-License-Identifier: BSL-1.0
/*
 * OpenHMD - Free and Open Source API and drivers for immersive technology.
 */

/* LG R100 (360VR) Driver */

#include <string.h>
#include "lgr100.h"

static float read_float_le(const unsigned char* p)
{
	uint32_t u = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
	float f;
	memcpy(&f, &u, sizeof(f));
	return f;
}

static uint32_t read_u32_le(const unsigned char* p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

bool decode_lgr100_imu_msg(lgr100_sensor_sample* smp, const unsigned char* buffer, int size)
{
	if(size < LGR100_SENSOR_REPORT_MIN_SIZE){
		LOGE("invalid sensor report size (expected at least %d, got %d)", LGR100_SENSOR_REPORT_MIN_SIZE, size);
		return false;
	}

	for(int i = 0; i < 3; i++)
		smp->gyro[i] = read_float_le(buffer + 1 + 4 * i);

	for(int i = 0; i < 3; i++)
		smp->accel[i] = read_float_le(buffer + 13 + 4 * i);

	smp->tick = read_u32_le(buffer + 26);

	return true;
}
