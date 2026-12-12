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

#ifndef MAIN_COMM_USB_H_
#define MAIN_COMM_USB_H_

#include <stdbool.h>

void comm_usb_init(void);
void comm_usb_send_packet(unsigned char *data, unsigned int len);

#if defined(HW_USE_USB_RAW) && SOC_USB_SERIAL_JTAG_SUPPORTED
void comm_usb_set_raw(bool enabled);
unsigned int comm_usb_write_raw(const unsigned char *data, unsigned int len);
#endif

#endif /* MAIN_COMM_USB_H_ */
