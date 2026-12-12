/*
	Copyright 2022 Benjamin Vedder	benjamin@vedder.se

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
#include "commands.h"
#include "comm_usb.h"
#include "packet.h"
#include "soc/soc_caps.h"

#if SOC_USB_SERIAL_JTAG_SUPPORTED

#include <string.h>
#include <stdbool.h>
#include <stdatomic.h>
#include "esp_log.h"
#include "hal/usb_serial_jtag_ll.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/ringbuf.h"
#include "esp_intr_alloc.h"
#include "soc/periph_defs.h"
#include "esp_private/periph_ctrl.h"
#include "driver/usb_serial_jtag.h"

#ifdef HW_USE_USB_RAW
#include "esp_timer.h"
#include "lispif.h"
#include "lispif_events.h"
#endif

static PACKET_STATE_t packet_state;
static SemaphoreHandle_t send_mutex;

#ifdef HW_USE_USB_RAW
#define VESC_IDLE_US			5000000
#define RAW_TX_TIMEOUT_US		20000
#define RAW_RX_TIMEOUT_MS		25
#define RAW_FRAME_TIMEOUT_MS	100

static atomic_uint raw_session;
static int64_t vesc_until;

static void send_raw_event(uint8_t *data, unsigned int len, unsigned int session) {
	if (!(session & 1) || !len) {
		return;
	}

	lispif_lock_lbm();
	while (len && raw_session == session) {
		unsigned int n = len > 128 ? 128 : len;
		lbm_flat_value_t v;
		if (!lbm_start_flatten(&v, 30 + n)) {
			break;
		}

		f_cons(&v);
		f_sym(&v, sym_event_usb_rx);
		f_cons(&v);
		f_lbm_array(&v, n, data);
		f_sym(&v, SYM_NIL);
		lbm_finish_flatten(&v);
		if (!lbm_event(&v)) {
			lbm_free(v.buf);
			break;
		}

		data += n;
		len -= n;
	}
	lispif_unlock_lbm();
}
#endif

static void rx_task(void *arg) {
#ifdef HW_USE_USB_RAW
	uint8_t *buf = packet_state.rx_buffer;
	unsigned int pending = 0;
	unsigned int session = 0;
	TickType_t started = 0;

	for (;;) {
		TickType_t wait = portMAX_DELAY;
		if (pending && (session & 1)) {
			wait = pdMS_TO_TICKS(RAW_RX_TIMEOUT_MS);
		}

		int n = usb_serial_jtag_read_bytes(buf + pending, PACKET_BUFFER_LEN - pending, wait);
		unsigned int current = raw_session;
		if (current != session) {
			memmove(buf, buf + pending, n);
			pending = 0;
			session = current;
		}

		TickType_t age = xTaskGetTickCount() - started;
		bool expired = !n || age >= pdMS_TO_TICKS(RAW_FRAME_TIMEOUT_MS);
		unsigned int flush = expired && (session & 1) ? pending : 0;
		unsigned int len = pending + n;
		unsigned int pos = 0;
		unsigned int raw = 0;

		while (pos < len) {
			int res = packet_try_decode(buf + pos, len - pos, packet_state.process_func);
			if (res == -2 && pos >= flush) {
				break;
			}

			if (res > 0) {
				send_raw_event(buf + raw, pos - raw, session);
				pos += res;
				raw = pos;
			} else {
				pos++;
			}
		}
		send_raw_event(buf + raw, pos - raw, session);

		if (!pending || pos) {
			started = xTaskGetTickCount();
		}
		pending = len - pos;
		if (pending && pos) {
			memmove(buf, buf + pos, pending);
		}
	}
#else
	for (;;) {
		uint8_t buf[1];
		usb_serial_jtag_read_bytes(buf, 1, portMAX_DELAY);
		packet_process_byte(buf[0], &packet_state);
	}
#endif
}

static void process_packet(unsigned char *data, unsigned int len) {
#ifdef HW_USE_USB_RAW
	xSemaphoreTake(send_mutex, portMAX_DELAY);
	vesc_until = INT64_MAX;
	xSemaphoreGive(send_mutex);
#endif
	commands_process_packet(data, len, comm_usb_send_packet);
#ifdef HW_USE_USB_RAW
	xSemaphoreTake(send_mutex, portMAX_DELAY);
	vesc_until = esp_timer_get_time() + VESC_IDLE_US;
	xSemaphoreGive(send_mutex);
#endif
}

static void send_packet_raw(unsigned char *buffer, unsigned int len) {
	unsigned int sent = 0;
	int fail_cnt = 0;

	while (sent < len) {
		int to_send = len - sent;
		if (to_send > 150) {
			to_send = 150;
		}

		unsigned int sent_now = usb_serial_jtag_write_bytes(buffer + sent, to_send, 10);
		sent += sent_now;

		if (sent_now == 0) {
			fail_cnt++;
		} else {
			fail_cnt = 0;
		}

		if (fail_cnt >= 3) {
			break;
		}
	}
}

void comm_usb_init(void) {
	usb_serial_jtag_driver_config_t usb_serial_jtag_config;
	usb_serial_jtag_config.rx_buffer_size = 1024;
	usb_serial_jtag_config.tx_buffer_size = 256;
	usb_serial_jtag_driver_install(&usb_serial_jtag_config);

	packet_init(send_packet_raw, process_packet, &packet_state);
	send_mutex = xSemaphoreCreateMutex();

	xTaskCreatePinnedToCore(rx_task, "usb_rx", 3072, NULL, 8, NULL, tskNO_AFFINITY);
}

// Packets are sent from several tasks and share the buffer of the packet state
void comm_usb_send_packet(unsigned char *data, unsigned int len) {
	xSemaphoreTake(send_mutex, portMAX_DELAY);
	packet_send_packet(data, len, &packet_state);
	xSemaphoreGive(send_mutex);
}

#ifdef HW_USE_USB_RAW
void comm_usb_set_raw(bool enabled) {
	if ((raw_session & 1) != enabled) {
		raw_session++;
	}
}

unsigned int comm_usb_write_raw(const unsigned char *data, unsigned int len) {
	if (!(raw_session & 1) || !send_mutex || !xSemaphoreTake(send_mutex, 0)) {
		return 0;
	}

	unsigned int sent = 0;
	int64_t start = esp_timer_get_time();
	if (start < vesc_until) {
		xSemaphoreGive(send_mutex);
		return 0;
	}

	while (sent < len && esp_timer_get_time() - start < RAW_TX_TIMEOUT_US) {
		unsigned int to_send = len - sent > 150 ? 150 : len - sent;
		int n = usb_serial_jtag_write_bytes(data + sent, to_send, 1);
		if (n <= 0) {
			break;
		}
		sent += n;
	}

	xSemaphoreGive(send_mutex);
	return sent;
}
#endif
#endif
