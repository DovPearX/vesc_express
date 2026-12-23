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

#include "esp_partition.h"
#include "esp_spiffs.h"

bool storage_has_spiffs(void) {
	return esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_SPIFFS, "storage") != NULL;
}

esp_err_t storage_mount_spiffs(void) {
	esp_vfs_spiffs_conf_t mount_config = {
		.base_path = "/storage",
		.partition_label = "storage",
		.max_files = 6,
		.format_if_mount_failed = true
	};

	return esp_vfs_spiffs_register(&mount_config);
}

esp_err_t storage_get_spiffs_info(uint64_t *total, uint64_t *free_bytes) {
	size_t size, used;
	esp_err_t res = esp_spiffs_info("storage", &size, &used);
	if (res == ESP_OK) {
		*total = size;
		*free_bytes = size - used;
	}

	return res;
}

esp_err_t storage_unmount_spiffs(void) {
	if (esp_spiffs_mounted("storage")) {
		return esp_vfs_spiffs_unregister("storage");
	}
	return ESP_OK;
}
