/*
	This file is part of the VESC firmware.

	The VESC firmware is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    The VESC firmware is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "hw.h"
#include "lispbm.h"
#include "lbm_vesc_utils.h"
#include "lispif.h"
#include "lispif_events.h"
#include "lispif_usb_extensions.h"
#include "tinyusb_cdc_acm.h"
#include "tinyusb_default_config.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdatomic.h>
#include <string.h>

_Static_assert(
	SOC_USB_UTMI_PHY_NUM > 0 && TUD_OPT_HIGH_SPEED, "USB OTG HS required"
);
_Static_assert(
	CFG_TUD_CDC == 1 && CFG_TUD_CDC_EP_BUFSIZE >= 512
		&& CFG_TUD_CDC_RX_BUFSIZE >= CFG_TUD_CDC_EP_BUFSIZE,
	"Invalid CDC configuration"
);

#ifdef HW_USB_CDC_VBUS_GPIO
#include "driver/gpio.h"
#define USB_ATTRIBUTES TUSB_DESC_CONFIG_ATT_SELF_POWERED
#else
#define USB_ATTRIBUTES 0
#endif

#define CONFIG_LEN (TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN)

static const uint8_t fs_config[] = {
	TUD_CONFIG_DESCRIPTOR(1, 2, 0, CONFIG_LEN, USB_ATTRIBUTES, 100),
	TUD_CDC_DESCRIPTOR(0, 0, 0x81, 16, 0x02, 0x82, 64)
};

static const uint8_t hs_config[] = {
	TUD_CONFIG_DESCRIPTOR(1, 2, 0, CONFIG_LEN, USB_ATTRIBUTES, 100),
	TUD_CDC_DESCRIPTOR(0, 0, 0x81, 16, 0x02, 0x82, 512)
};

static tusb_desc_device_t device = {
	.bLength            = sizeof(tusb_desc_device_t),
	.bDescriptorType    = TUSB_DESC_DEVICE,
	.bcdUSB             = 0x0200,
	.bDeviceClass       = TUSB_CLASS_MISC,
	.bDeviceSubClass    = MISC_SUBCLASS_COMMON,
	.bDeviceProtocol    = MISC_PROTOCOL_IAD,
	.bMaxPacketSize0    = 64,
	.bcdDevice          = 0x0100,
	.iManufacturer      = 1,
	.iProduct           = 2,
	.iSerialNumber      = 3,
	.bNumConfigurations = 1
};

static char names[3][32];
static const char *strings[] = {"\x09\x04", names[0], names[1], names[2]};
static bool running;

enum { RX_DISABLED, RX_ARMED, RX_PENDING, RX_SENT };
static atomic_int rx_state;

static void rx_ready(void) {
	int state = RX_ARMED;
	atomic_compare_exchange_strong(&rx_state, &state, RX_PENDING);
}

static void rx_callback(int itf, cdcacm_event_t *event) {
	rx_ready();
}

void lispif_usb_enable_rx(bool enable) {
	rx_state = enable ? RX_ARMED : RX_DISABLED;
	if (enable && running && tud_cdc_available()) {
		rx_ready();
	}
}

void lispif_usb_process_events(void) {
	if (rx_state != RX_PENDING) {
		return;
	}

	lispif_lock_lbm();
	int state = RX_PENDING;
	if (atomic_compare_exchange_strong(&rx_state, &state, RX_SENT)) {
		if (!lbm_event_unboxed(lbm_enc_sym(sym_event_usb_cdc_rx))) {
			state = RX_SENT;
			atomic_compare_exchange_strong(&rx_state, &state, RX_PENDING);
		}
	}
	lispif_unlock_lbm();
}

static bool is_integer(lbm_value value) {
	lbm_type type = lbm_type_of_functional(value);
	return lbm_is_number(value) && type != LBM_TYPE_FLOAT
		&& type != LBM_TYPE_DOUBLE;
}

static bool copy_name(char *dest, lbm_value value) {
	lbm_array_header_t *array = lbm_dec_array_r(value);
	if (!array || array->size < 2 || array->size > sizeof(names[0])) {
		return false;
	}

	const uint8_t *data = (const uint8_t *)array->data;
	if (data[array->size - 1] != '\0') {
		return false;
	}

	for (size_t i = 0; i < array->size - 1; i++) {
		if (data[i] < 32 || data[i] > 126) {
			return false;
		}
	}

	memcpy(dest, data, array->size);
	return true;
}

static lbm_value ext_usb_cdc_start(lbm_value *args, lbm_uint argn) {
	if (argn != 5 || !is_integer(args[0]) || !is_integer(args[1])) {
		return ENC_SYM_TERROR;
	}

	if (running || tud_inited()) {
		return ENC_SYM_NIL;
	}

	uint64_t vid = lbm_dec_as_u64(args[0]);
	uint64_t pid = lbm_dec_as_u64(args[1]);
	if (vid == 0 || vid >= UINT16_MAX || pid > UINT16_MAX) {
		return ENC_SYM_EERROR;
	}

	for (int i = 0; i < 3; i++) {
		if (!copy_name(names[i], args[i + 2])) {
			lbm_set_error_reason("Expected 1-31 printable ASCII characters");
			return ENC_SYM_TERROR;
		}
	}

	device.idVendor  = vid;
	device.idProduct = pid;

	tinyusb_config_t config = TINYUSB_CONFIG_HIGH_SPEED(NULL, NULL);

	config.descriptor.device            = &device;
	config.descriptor.string            = strings;
	config.descriptor.string_count      = 4;
	config.descriptor.full_speed_config = fs_config;
	config.descriptor.high_speed_config = hs_config;

#ifdef HW_USB_CDC_VBUS_GPIO
	esp_err_t err = gpio_install_isr_service(0);
	if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
		return ENC_SYM_NIL;
	}
	config.phy.self_powered    = true;
	config.phy.vbus_monitor_io = HW_USB_CDC_VBUS_GPIO;
#endif

	tinyusb_config_cdcacm_t cdc = {
		.cdc_port = TINYUSB_CDC_ACM_0, .callback_rx = rx_callback
	};
	if (tinyusb_cdcacm_init(&cdc) != ESP_OK) {
		return ENC_SYM_NIL;
	}

	running = tinyusb_driver_install(&config) == ESP_OK;
	if (!running) {
		tinyusb_cdcacm_deinit(TINYUSB_CDC_ACM_0);
	}
	return lbm_enc_bool(running);
}

bool lispif_usb_stop(void) {
	rx_state = RX_DISABLED;
	if (!running) {
		return true;
	}

	tud_disconnect();
	vTaskDelay(pdMS_TO_TICKS(20));

	if (tinyusb_driver_uninstall() != ESP_OK) {
		return false;
	}

	running = false;
	return tinyusb_cdcacm_deinit(TINYUSB_CDC_ACM_0) == ESP_OK;
}

static lbm_value ext_usb_cdc_stop(lbm_value *args, lbm_uint argn) {
	if (argn != 0) {
		return ENC_SYM_TERROR;
	}

	return lbm_enc_bool(lispif_usb_stop());
}

static lbm_value cdc_transfer(lbm_value *args, lbm_uint argn, bool write) {
	if (argn != 2 && argn != 3) {
		return ENC_SYM_TERROR;
	}

	if (!is_integer(args[1]) || (argn == 3 && !is_integer(args[2]))) {
		return ENC_SYM_TERROR;
	}

	lbm_array_header_t *array;
	if (write) {
		array = lbm_dec_array_r(args[0]);
	} else {
		array = lbm_dec_array_rw(args[0]);
	}

	if (!array) {
		return ENC_SYM_TERROR;
	}

	uint64_t len    = lbm_dec_as_u64(args[1]);
	uint64_t offset = argn == 3 ? lbm_dec_as_u64(args[2]) : 0;
	if (offset > array->size || len > array->size - offset) {
		return ENC_SYM_EERROR;
	}

	if (!len || !running || !tud_cdc_ready()) {
		return lbm_enc_u(0);
	}

	uint32_t avail = write ? tud_cdc_write_available() : tud_cdc_available();
	if (!avail) {
		return lbm_enc_u(0);
	}

	uint8_t *data  = (uint8_t *)array->data + offset;
	uint32_t count = len < avail ? len : avail;
	if (!write) {
		return lbm_enc_u(tud_cdc_read(data, count));
	}

	uint32_t written = tud_cdc_write(data, count);
	tud_cdc_write_flush();
	return lbm_enc_u(written);
}

static lbm_value ext_usb_cdc_read(lbm_value *args, lbm_uint argn) {
	lbm_value count = cdc_transfer(args, argn, false);
	if (rx_state == RX_SENT && !lbm_is_error(count)) {
		lispif_usb_enable_rx(true);
	}
	return count;
}

static lbm_value ext_usb_cdc_write(lbm_value *args, lbm_uint argn) {
	return cdc_transfer(args, argn, true);
}

static lbm_value ext_usb_cdc_state(lbm_value *args, lbm_uint argn) {
	if (argn != 0) {
		return ENC_SYM_TERROR;
	}

	bool mounted             = running && tud_mounted();
	uint8_t lines            = 0;
	uint16_t speed           = 0;
	cdc_line_coding_t coding = {0};

	if (mounted) {
		lines = tud_cdc_get_line_state();
		tud_cdc_get_line_coding(&coding);
		speed = tud_speed_get() == TUSB_SPEED_HIGH ? 480 : 12;
	}

	lbm_value baud = lbm_enc_u32(coding.bit_rate);
	if (lbm_is_error(baud)) {
		return baud;
	}

	lbm_value started    = lbm_enc_bool(running);
	lbm_value configured = lbm_enc_bool(mounted);
	lbm_value mbps       = lbm_enc_u(speed);
	lbm_value dtr        = lbm_enc_bool(lines & CDC_CONTROL_LINE_STATE_DTR);
	lbm_value rts        = lbm_enc_bool(lines & CDC_CONTROL_LINE_STATE_RTS);
	lbm_value stop_bits  = lbm_enc_u(coding.stop_bits);
	lbm_value parity     = lbm_enc_u(coding.parity);
	lbm_value data_bits  = lbm_enc_u(coding.data_bits);
	lbm_value suspended  = lbm_enc_bool(mounted && tud_suspended());

	return lbm_heap_allocate_list_init(
		10, started, configured, mbps, dtr, rts, baud, stop_bits, parity,
		data_bits, suspended
	);
}

void lispif_load_usb_extensions(void) {
	lbm_add_extension("usb-cdc-start", ext_usb_cdc_start);
	lbm_add_extension("usb-cdc-stop", ext_usb_cdc_stop);
	lbm_add_extension("usb-cdc-read", ext_usb_cdc_read);
	lbm_add_extension("usb-cdc-write", ext_usb_cdc_write);
	lbm_add_extension("usb-cdc-state", ext_usb_cdc_state);
}
