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

#include "lispif_storage_extensions.h"

#include "driver/spi_master.h"
#include "driver/sdspi_host.h"
#include "esp_vfs_fat.h"
#include "esp_vfs_fat_nand.h"

static spi_nand_flash_device_t *m_nand;
static spi_device_handle_t m_spi;
static bool mounted;

esp_err_t storage_mount_nand(int pin_mosi, int pin_miso, int pin_sck, int pin_cs, int freq) {
	esp_err_t res = storage_spi_init(pin_mosi, pin_miso, pin_sck);
	if (res != ESP_OK) {
		return res;
	}

	const spi_device_interface_config_t device_config = {
		.clock_speed_hz = freq * 1000,
		.mode = 0,
		.spics_io_num = pin_cs,
		.queue_size = 10,
		.flags = SPI_DEVICE_HALFDUPLEX,
	};

	res = spi_bus_add_device(SDSPI_DEFAULT_HOST, &device_config, &m_spi);
	if (res != ESP_OK) {
		storage_spi_free();
		return res;
	}

	spi_nand_flash_config_t nand_config = {
		.device_handle = m_spi,
	};

	res = spi_nand_flash_init_device(&nand_config, &m_nand);
	if (res == ESP_OK) {
		const esp_vfs_fat_mount_config_t mount_config = {
			.format_if_mount_failed = true,
			.max_files = 4,
			.allocation_unit_size = 16 * 1024
		};

		res = esp_vfs_fat_nand_mount("/nandflash", m_nand, &mount_config);
	}

	if (res == ESP_OK) {
		mounted = true;
	} else {
		storage_unmount_nand();
	}
	return res;
}

esp_err_t storage_get_nand_info(uint64_t *total, uint64_t *free_bytes) {
	return esp_vfs_fat_info("/nandflash", total, free_bytes);
}

esp_err_t storage_unmount_nand(void) {
	esp_err_t res;
	if (mounted) {
		res = esp_vfs_fat_nand_unmount("/nandflash", m_nand);
		if (res != ESP_OK) {
			return res;
		}
		mounted = false;
	}
	if (m_nand) {
		res = spi_nand_flash_deinit_device(m_nand);
		if (res != ESP_OK) {
			return res;
		}
		m_nand = NULL;
	}
	if (m_spi) {
		res = spi_bus_remove_device(m_spi);
		if (res != ESP_OK) {
			return res;
		}
		m_spi = NULL;
		return storage_spi_free();
	}
	return ESP_OK;
}
