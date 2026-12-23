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

#if SOC_SDMMC_HOST_SUPPORTED
#include "conf_general.h"
#include "driver/sdmmc_host.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"

#ifdef HW_SDMMC_LDO_CHANNEL
#include "sd_pwr_ctrl_by_on_chip_ldo.h"
#endif

static sdmmc_card_t *m_card = NULL;
#ifdef HW_SDMMC_LDO_CHANNEL
static sd_pwr_ctrl_handle_t m_sd_power = NULL;
#endif

esp_err_t storage_mount_card_sdmmc(int slot, int width, int freq) {
	esp_err_t res;
	sdmmc_host_t host = SDMMC_HOST_DEFAULT();
	host.slot = slot;
	host.max_freq_khz = freq;

#ifdef HW_SDMMC_LDO_CHANNEL
	const sd_pwr_ctrl_ldo_config_t power_config = {
		.ldo_chan_id = HW_SDMMC_LDO_CHANNEL,
	};
	res = sd_pwr_ctrl_new_on_chip_ldo(&power_config, &m_sd_power);
	if (res != ESP_OK) {
		return res;
	}
	host.pwr_ctrl_handle = m_sd_power;
#endif

	sdmmc_slot_config_t slot_config = SDMMC_SLOT_CONFIG_DEFAULT();
	slot_config.width = width;
	slot_config.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

	esp_vfs_fat_sdmmc_mount_config_t mount_config = {
		.format_if_mount_failed = false,
		.max_files = 5,
		.allocation_unit_size = 8192
	};

	res = esp_vfs_fat_sdmmc_mount("/sdcard", &host, &slot_config, &mount_config, &m_card);
	if (res != ESP_OK) {
		storage_unmount_card_sdmmc();
	}

	return res;
}

esp_err_t storage_unmount_card_sdmmc(void) {
	esp_err_t res = ESP_OK;
	if (m_card) {
		res = esp_vfs_fat_sdcard_unmount("/sdcard", m_card);
		m_card = NULL;
	}

#ifdef HW_SDMMC_LDO_CHANNEL
	if (m_sd_power) {
		esp_err_t power_res = sd_pwr_ctrl_del_on_chip_ldo(m_sd_power);
		if (power_res == ESP_OK) {
			m_sd_power = NULL;
		} else if (res == ESP_OK) {
			res = power_res;
		}
	}
#endif
	return res;
}
#endif
