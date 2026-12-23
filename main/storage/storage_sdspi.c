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

#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"

static sdmmc_host_t m_host = SDSPI_HOST_DEFAULT();
static sdmmc_card_t *m_card = NULL;

// A display may keep the storage bus in use after the card is removed.
static bool bus_owned;
static int8_t bus_mosi, bus_miso, bus_sck;

esp_err_t storage_spi_init(int mosi, int miso, int sck) {
	if (bus_owned) {
		return mosi == bus_mosi && miso == bus_miso && sck == bus_sck ? ESP_OK : ESP_ERR_INVALID_STATE;
	}

	const spi_bus_config_t config = {
		.mosi_io_num = mosi,
		.miso_io_num = miso,
		.sclk_io_num = sck,
		.quadwp_io_num = -1,
		.quadhd_io_num = -1,
		.max_transfer_sz = 4092,
	};

	esp_err_t res = spi_bus_initialize(SDSPI_DEFAULT_HOST, &config, SDSPI_DEFAULT_DMA);
	if (res == ESP_OK) {
		bus_owned = true;
		bus_mosi = mosi;
		bus_miso = miso;
		bus_sck = sck;
	}
	return res;
}

esp_err_t storage_spi_free(void) {
	if (!bus_owned) {
		return ESP_OK;
	}

	esp_err_t res = spi_bus_free(SDSPI_DEFAULT_HOST);
	if (res == ESP_OK) {
		bus_owned = false;
	}
	return res == ESP_ERR_INVALID_STATE ? ESP_OK : res;
}

esp_err_t storage_mount_card_sdspi(int pin_mosi, int pin_miso, int pin_sck, int pin_cs, int freq) {
	esp_err_t res = storage_spi_init(pin_mosi, pin_miso, pin_sck);
	if (res != ESP_OK) {
		return res;
	}

	m_host.max_freq_khz = freq;
	sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
	slot_config.gpio_cs = pin_cs;
	slot_config.host_id = m_host.slot;

	esp_vfs_fat_sdmmc_mount_config_t mount_config = {
		.format_if_mount_failed = true,
		.max_files = 5,
		.allocation_unit_size = 8192
	};

	res = esp_vfs_fat_sdspi_mount("/sdcard", &m_host, &slot_config, &mount_config, &m_card);
	if (res != ESP_OK) {
		storage_spi_free();
	}

	return res;
}

esp_err_t storage_get_card_info(uint64_t *total, uint64_t *free_bytes) {
	return esp_vfs_fat_info("/sdcard", total, free_bytes);
}

esp_err_t storage_unmount_card_sdspi(void) {
	if (!m_card) {
		return ESP_OK;
	}

	esp_err_t res = esp_vfs_fat_sdcard_unmount("/sdcard", m_card);
	m_card = NULL;
	esp_err_t bus_res = storage_spi_free();
	return res == ESP_OK ? bus_res : res;
}
