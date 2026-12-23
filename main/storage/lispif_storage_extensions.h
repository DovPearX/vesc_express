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

#ifndef LISPIF_STORAGE_EXTENSIONS_H_
#define LISPIF_STORAGE_EXTENSIONS_H_

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <pthread.h>
#include <stdatomic.h>
#include "esp_err.h"
#include "soc/soc_caps.h"
#include "lbm_types.h"
#include "commands.h"

extern const char *file_basepath;
extern pthread_mutex_t storage_mutex;
extern atomic_bool storage_zip_active;
void storage_mount_default(void);
esp_err_t storage_spi_init(int mosi, int miso, int sck);
esp_err_t storage_spi_free(void);
size_t storage_entry_size(const char *path, const char *name, bool is_dir);

// SD card (SDSPI and SDMMC)
esp_err_t storage_get_card_info(uint64_t *total, uint64_t *free_bytes);

// SDSPI
esp_err_t storage_mount_card_sdspi(int pin_mosi, int pin_miso, int pin_sck, int pin_cs, int freq);
esp_err_t storage_unmount_card_sdspi(void);

// SDMMC
#if SOC_SDMMC_HOST_SUPPORTED
esp_err_t storage_mount_card_sdmmc(int slot, int width, int freq);
esp_err_t storage_unmount_card_sdmmc(void);
#endif

// NAND flash
esp_err_t storage_mount_nand(int pin_mosi, int pin_miso, int pin_sck, int pin_cs, int freq);
esp_err_t storage_get_nand_info(uint64_t *total, uint64_t *free_bytes);
esp_err_t storage_unmount_nand(void);

// SPIFFS
bool storage_has_spiffs(void);
esp_err_t storage_mount_spiffs(void);
esp_err_t storage_get_spiffs_info(uint64_t *total, uint64_t *free_bytes);
esp_err_t storage_unmount_spiffs(void);

// VESC file commands
esp_err_t storage_close_transfers(void);
void storage_process_cmd(const uint8_t *data, unsigned int len, send_func_t reply_func);

// LispBM
void lispif_storage_register(void);
FILE *lispif_storage_file_from_arg(lbm_value arg);
esp_err_t lispif_storage_close_files(void);

#endif
