// Copyright 2018, Joey Ferwerda.
// SPDX-License-Identifier: BSL-1.0
/*
 * OpenHMD - Free and Open Source API and drivers for immersive technology.
 */

/* LG R100 (360VR) Driver */


#ifndef LGR100_H
#define LGR100_H

#include <stdint.h>
#include <stdbool.h>

#include "../openhmdi.h"

/*
 * The HID report descriptor declares five numbered reports (IDs 1-5), each
 * carrying 63 bytes of payload in both directions, so every report is 64
 * bytes including the report ID. The interrupt OUT endpoint does not accept
 * transfers (they time out), so commands must be sent as control transfers.
 */
#define LGR100_REPORT_SIZE	64

/* Byte 0 of each input report is its HID report ID. */
typedef enum {
	LGR100_REPORT_NULL		= 0,
	LGR100_REPORT_PROXIMITY	= 1, /* contents change with the proximity sensor; not decoded */
	LGR100_REPORT_BUTTONS	= 2,
	LGR100_REPORT_COMMAND	= 3, /* host -> device text commands */
	LGR100_REPORT_DEBUG		= 4,
	LGR100_REPORT_SENSORS	= 5,
} lgr100_report_id;

typedef enum
{
	LGR100_BUTTON_OK_ON    = 1,
	LGR100_BUTTON_BACK_ON  = 2,
	LGR100_BUTTON_BACK_OFF = 3,
	LGR100_BUTTON_OK_OFF   = 4,
} lgr100_button;

/* Sensor report (ID 5), measured at 200 Hz:
 *  [0]      report id (5)
 *  [1..12]  gyro x,y,z   little-endian float, rad/s
 *  [13..24] accel x,y,z  little-endian float, m/s^2
 *  [25]     unknown, varies
 *  [26..29] timestamp, uint32 little-endian, ~375 kHz (~1875 ticks/sample)
 *  [30..]   zero
 */
#define LGR100_SENSOR_REPORT_MIN_SIZE	30
#define LGR100_TICKS_PER_SEC			375000.0f

typedef struct
{
	float accel[3];
	float gyro[3];
	uint32_t tick;
} lgr100_sensor_sample;

/* Commands found in a firmware dump: report id 3, a length byte, then ASCII. */
/* Start command for the firmware */
static const unsigned char start_device[14] = {0x03, 0x0C,'V','R',' ','A','p','p',' ','S','t','a','r','t'};

static const unsigned char start_accel[10] = {0x03, 0x08,'A','c','c','e','l',' ','O','n'};
static const unsigned char start_gyro[9] = {0x03, 0x07,'G','y','r','o',' ','O','n'};

/* Stay Awake (ignore proximity sensor and keep tracking) */
static const unsigned char keep_alive[15] = {0x03, 0x0D,'S','l','e','e','p',' ','D','i','s','a','b','l','e'};

/*
 * Other strings found in the firmware (length byte = string length):
 *   getDebugInfo, getAATResult, Accel Off, Accel Selftest, Accel Get XYZ,
 *   Gyro Off, Gyro Selftest, Gyro Get XYZ, Compass On/Off/Get XYZ,
 *   Proximity On/Off/Cal/Get Data/Get Crosstalk/Set Regi/Get Regi,
 *   isDisplayReady, Reboot, Set Brightness, Set Mode, Set Backlight Control,
 *   Set LCD Pattern Test, Read MiniOS Result,
 *   Write {Motion,Proximity,Key,Earphone,HDMI,LCD,Reset} Result.
 *
 * Do NOT send:
 *   "R1 Shutdown" - disconnects the USB device in firmware, needs replug.
 *   "Gyro Cal" / "Accel Cal" - overwrite the stored sensor calibration.
 */

bool decode_lgr100_imu_msg(lgr100_sensor_sample* smp, const unsigned char* buffer, int size);

#endif
