// Copyright 2018, Joey Ferwerda.
// SPDX-License-Identifier: BSL-1.0
/*
 * OpenHMD - Free and Open Source API and drivers for immersive technology.
 */

/* LG R100 (360VR) Driver */

#include <string.h>
#include <hidapi.h>
#include "../openhmdi.h"

#include "lgr100.h"

typedef struct {
	ohmd_device base;
	hid_device* handle;
	int id;

	int controller_values[2];
	lgr100_sensor_sample sample;
	bool have_sample;
	fusion sensor_fusion;
	vec3f raw_accel, raw_gyro;
} lgr100_priv;

#define NOMINAL_DT (1.0f / 200.0f) // the IMU reports at 200 Hz
#define MAX_DT     0.1f            // larger gaps are treated as a single nominal step

static lgr100_priv* lgr100_priv_get(ohmd_device* device)
{
	return (lgr100_priv*)device;
}

/*
 * Map the sensor frame to the OpenHMD frame (+X right, +Y up, -Z forward).
 *
 * Measured on hardware: the IMU frame already matches OpenHMD. Worn upright,
 * accel reads +9.86 on Y; yawing left integrates positive about Y, pitching
 * up positive about X, rolling right negative about Z. Gyro is in rad/s.
 * Any change here must stay a proper rotation (even number of sign flips),
 * otherwise gyro and accel disagree.
 */
static void vec3f_from_lgr100(const float* smp, vec3f* out_vec)
{
	out_vec->x = smp[0];
	out_vec->y = smp[1];
	out_vec->z = smp[2];
}

static void handle_tracker_sensor_msg(lgr100_priv* priv, const unsigned char* buffer, int size)
{
	uint32_t last_tick = priv->sample.tick;

	if(!decode_lgr100_imu_msg(&priv->sample, buffer, size))
		return;

	float dt = NOMINAL_DT;
	if(priv->have_sample){
		uint32_t tick_delta = priv->sample.tick - last_tick; // unsigned: wraparound safe
		dt = tick_delta / LGR100_TICKS_PER_SEC;
		if(dt <= 0.0f || dt > MAX_DT)
			dt = NOMINAL_DT;
	}
	priv->have_sample = true;

	vec3f_from_lgr100(priv->sample.accel, &priv->raw_accel);
	vec3f_from_lgr100(priv->sample.gyro, &priv->raw_gyro);

	vec3f mag = {{0.0f, 0.0f, 0.0f}};

	ofusion_update(&priv->sensor_fusion, dt, &priv->raw_gyro, &priv->raw_accel, &mag);
}

static void handle_button_msg(lgr100_priv* priv, const unsigned char* buffer, int size)
{
	if(size < 2)
		return;

	switch(buffer[1]){
	case LGR100_BUTTON_OK_ON:    priv->controller_values[0] = 1; break;
	case LGR100_BUTTON_OK_OFF:   priv->controller_values[0] = 0; break;
	case LGR100_BUTTON_BACK_ON:  priv->controller_values[1] = 1; break;
	case LGR100_BUTTON_BACK_OFF: priv->controller_values[1] = 0; break;
	default:
		LOGD("unknown button state: %u", buffer[1]);
		break;
	}
}

static void update_device(ohmd_device* device)
{
	lgr100_priv* priv = lgr100_priv_get(device);
	unsigned char buffer[LGR100_REPORT_SIZE];

	// Drain every queued report; the handle is non-blocking.
	while(true){
		int size = hid_read(priv->handle, buffer, sizeof(buffer));
		if(size < 0){
			LOGE("error reading from device");
			return;
		} else if(size == 0) {
			return; // No more messages, return.
		}

		switch(buffer[0]){
		case LGR100_REPORT_SENSORS:
			handle_tracker_sensor_msg(priv, buffer, size);
			break;
		case LGR100_REPORT_BUTTONS:
			handle_button_msg(priv, buffer, size);
			break;
		case LGR100_REPORT_NULL:
		case LGR100_REPORT_PROXIMITY:
		case LGR100_REPORT_DEBUG:
			break;
		default:
			// With the libusb hidapi backend, 64 byte reports arrive as two
			// 32 byte reads; the second half lands here and is ignored.
			LOGD("ignoring report with id %u (size %d)", buffer[0], size);
			break;
		}
	}
}

static int getf(ohmd_device* device, ohmd_float_value type, float* out)
{
	lgr100_priv* priv = (lgr100_priv*)device;

	switch(type){
	case OHMD_ROTATION_QUAT: {
			*(quatf*)out = priv->sensor_fusion.orient;
			break;
		}

	case OHMD_POSITION_VECTOR:
		out[0] = out[1] = out[2] = 0;
		break;

	case OHMD_DISTORTION_K:
		// TODO this should be set to the equivalent of no distortion
		memset(out, 0, sizeof(float) * 6);
		break;

	case OHMD_CONTROLS_STATE:
		for (int i = 0; i < 2; i++){
			out[i] = priv->controller_values[i];
		}
		break;

	default:
		ohmd_set_error(priv->base.ctx, "invalid type given to getf (%ud)", type);
		return OHMD_S_INVALID_PARAMETER;
		break;
	}

	return OHMD_S_OK;
}

static void close_device(ohmd_device* device)
{
	lgr100_priv* priv = lgr100_priv_get(device);
	LOGD("closing lgr100 device");
	// Must be closed: with the libusb backend this also hands the interface
	// back to the kernel's usbhid driver.
	if(priv->handle)
		hid_close(priv->handle);
	free(device);
}

/*
 * Send a text command as a short output report on the interrupt OUT
 * endpoint (hid_write). Verified on hardware: after power-up the IMU stays
 * silent until "VR App Start" arrives this way; the firmware answers with a
 * debug line "do_VRAppStart: 1" and starts streaming at 200 Hz.
 *
 * Do not send commands as feature reports or control-transfer SET_REPORTs:
 * the device accepts them but they appear to wedge its command handling
 * until the next power cycle.
 *
 * Once the headset is running, the firmware stops draining the OUT endpoint
 * and every write blocks for ~5 s before timing out, so callers should check
 * is_streaming() first.
 */
static bool send_command(lgr100_priv* priv, const unsigned char* cmd, size_t len)
{
	if(hid_write(priv->handle, cmd, len) < 0){
		LOGW("failed to send command '%.*s'", (int)(len - 2), (const char*)cmd + 2);
		return false;
	}
	return true;
}

/* Wait up to timeout_ms for a sensor report; the IMU sends one every 5 ms. */
static bool is_streaming(lgr100_priv* priv, int timeout_ms)
{
	unsigned char buffer[LGR100_REPORT_SIZE];
	uint64_t start = ohmd_monotonic_get(priv->base.ctx);
	uint64_t limit = ohmd_monotonic_conv(timeout_ms, 1000, ohmd_monotonic_per_sec(priv->base.ctx));

	while(ohmd_monotonic_get(priv->base.ctx) - start < limit){
		int size = hid_read_timeout(priv->handle, buffer, sizeof(buffer), 10);
		if(size < 0)
			return false;
		if(size > 0 && buffer[0] == LGR100_REPORT_SENSORS)
			return true;
	}
	return false;
}

static ohmd_device* open_device(ohmd_driver* driver, ohmd_device_desc* desc)
{
	lgr100_priv* priv = ohmd_alloc(driver->ctx, sizeof(lgr100_priv));
	if(!priv)
		return NULL;

	priv->id = desc->id;
	priv->base.ctx = driver->ctx;

	// Open the HID device
	priv->handle = hid_open_path(desc->path);
	if(!priv->handle) {
		LOGE("could not open %s", desc->path);
		ohmd_set_error(driver->ctx, "Could not open LG R100. Check that the xr-hardware udev rules are installed.");
		goto cleanup;
	}

	if(hid_set_nonblocking(priv->handle, 1) == -1){
		ohmd_set_error(driver->ctx, "failed to set non-blocking on device");
		goto cleanup;
	}

	// After power-up the IMU is silent until 'VR App Start' arrives; 'Sleep
	// Disable' keeps it running when the proximity sensor reads FAR. Skip
	// both if the headset is already streaming (writes would block ~5 s each).
	if(is_streaming(priv, 250)){
		LOGI("lgr100: headset already streaming, not sending start commands");
	} else if(send_command(priv, start_device, sizeof(start_device))){
		send_command(priv, keep_alive, sizeof(keep_alive));
	}

	// Set default device properties
	ohmd_set_default_device_properties(&priv->base.properties);

	// Two 1.88" 4:3 panels (960x720, ~38.2 x 28.7 mm each) mounted sideways,
	// so the 1440x960 framebuffer spans 2 x 28.7 mm by 38.2 mm. Lens centres
	// are assumed to be at the centre of each panel (not measured); in
	// framebuffer terms that puts them hsize/2 apart and vsize/2 up.
	priv->base.properties.hsize = 0.057300f;
	priv->base.properties.vsize = 0.038200f;
	priv->base.properties.hres = 1440;
	priv->base.properties.vres = 960;
	priv->base.properties.lens_sep = 0.028650f;
	priv->base.properties.lens_vpos = 0.019100f;
	priv->base.properties.ratio = 960.0f / 720.0f; // per-eye view as seen through the lens (panel is mounted sideways)

	/*
	 * Lens data from LG's own viewer profile (assets/current_device_params
	 * in the LG 360 VR Manager app, Google Cardboard format): screen to
	 * lens 34 mm, lenses 63 mm apart, distortion
	 *   tan(eye angle) = s * (1 + 0.34 s^2 + 0.55 s^4),  s = screen offset / 34 mm
	 * With the lens centred on each 38.2 x 28.65 mm panel (as seen by the
	 * eye) that gives a per-eye half-FOV of 33.1 deg horizontally and
	 * 24.4 deg vertically (~85 deg diagonally across both).
	 *
	 * OpenHMD's PanoTools model can't express the s^4 term exactly, so
	 * a,b,c,d below are a least-squares fit (max error 0.2%) for
	 * WarpScale = hsize/2 - lens_sep/2 = 14.325 mm, with the texture
	 * scaled so its eye-horizontal edge is exactly the screen edge. That
	 * fixes the vertical render FOV at 2*atan(0.75 * 0.6526) = 52.17 deg.
	 */
	priv->base.properties.fov = DEG_TO_RAD(52.173f);
	ohmd_set_universal_distortion_k(&(priv->base.properties), 0.049713f, -0.001283f, 0.019654f, 0.858913f);

	// Some buttons and axes
	priv->base.properties.control_count = 2;
	priv->base.properties.controls_hints[0] = OHMD_BUTTON_A;
	priv->base.properties.controls_hints[1] = OHMD_BUTTON_B;
	priv->base.properties.controls_types[0] = OHMD_DIGITAL;
	priv->base.properties.controls_types[1] = OHMD_DIGITAL;

	/*
	 * Panel layout (verified with a test pattern): the 1440x960 signal is
	 * split into two 720x960 halves, one per eye, and each 960x720 panel is
	 * mounted sideways. The left eye sees its half rotated 90° counter-
	 * clockwise, the right eye sees its half rotated 90° clockwise.
	 *
	 * Build an ordinary landscape projection for what the eye sees (aspect
	 * 960:720) and then rotate the result in clip space, so the rendered half
	 * is pre-rotated the opposite way. Rotating in clip space (rotation * proj)
	 * rather than rotating the view (proj * rotation) keeps pixels square and
	 * keeps any lens offset on the eye's horizontal axis.
	 *
	 * The lenses are assumed to be centred on their panels (no offset) until
	 * measured.
	 */
	mat4x4f proj_base, rot, tmp;
	omat4x4f_init_perspective(&proj_base, priv->base.properties.fov, priv->base.properties.ratio,
		priv->base.properties.znear, priv->base.properties.zfar);

	// Left: eye-up -> framebuffer +x, eye-right -> framebuffer -y.
	omat4x4f_init_ident(&rot);
	rot.m[0][0] = 0.0f; rot.m[0][1] = 1.0f; rot.m[1][0] = -1.0f; rot.m[1][1] = 0.0f;
	omat4x4f_mult(&rot, &proj_base, &tmp);
	priv->base.properties.proj_left = tmp;

	// Right: eye-up -> framebuffer -x, eye-right -> framebuffer +y.
	rot.m[0][1] = -1.0f; rot.m[1][0] = 1.0f;
	omat4x4f_mult(&rot, &proj_base, &tmp);
	priv->base.properties.proj_right = tmp;

	// set up device callbacks
	priv->base.update = update_device;
	priv->base.close = close_device;
	priv->base.getf = getf;

	// initialize sensor fusion
	ofusion_init(&priv->sensor_fusion);

	return (ohmd_device*)priv;

cleanup:
	if(priv->handle)
		hid_close(priv->handle);
	free(priv);

	return NULL;
}

static void get_device_list(ohmd_driver* driver, ohmd_device_list* list)
{
	struct hid_device_info* devs = hid_enumerate(0x1004, 0x6374);
	int id = 0;

	for(struct hid_device_info* cur_dev = devs; cur_dev != NULL; cur_dev = cur_dev->next){
		if(list->num_devices >= OHMD_MAX_DEVICES)
			break;

		ohmd_device_desc* desc = &list->devices[list->num_devices++];

		strcpy(desc->driver, "OpenHMD LG R100 (360VR) Driver");
		strcpy(desc->vendor, "LG");
		strcpy(desc->product, "LGR100");

		strncpy(desc->path, cur_dev->path, OHMD_STR_SIZE - 1);
		desc->path[OHMD_STR_SIZE - 1] = '\0';

		desc->driver_ptr = driver;

		desc->device_flags = OHMD_DEVICE_FLAGS_ROTATIONAL_TRACKING;
		desc->device_class = OHMD_DEVICE_CLASS_HMD;

		desc->id = id++;
	}

	hid_free_enumeration(devs);
}

static void destroy_driver(ohmd_driver* drv)
{
	LOGD("shutting down lgr100 driver");
	free(drv);
}

ohmd_driver* ohmd_create_lgr100_drv(ohmd_context* ctx)
{
	ohmd_driver* drv = ohmd_alloc(ctx, sizeof(ohmd_driver));
	if(!drv)
		return NULL;

	drv->ctx = ctx;
	drv->get_device_list = get_device_list;
	drv->open_device = open_device;
	drv->destroy = destroy_driver;

	return drv;
}
