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

#ifndef LISPIF_USB_EXTENSIONS_H_
#define LISPIF_USB_EXTENSIONS_H_

#include <stdbool.h>

void lispif_load_usb_extensions(void);
void lispif_usb_enable_rx(bool enable);
void lispif_usb_process_events(void);
bool lispif_usb_stop(void);

#endif
