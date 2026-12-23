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
#include "lispbm.h"
#include "lbm_constants.h"
#include "lbm_vesc_utils.h"
#include "utils.h"
#include "sdmmc_cmd.h"
#include "conf_general.h"
#include "driver/gpio.h"
#include <dirent.h>
#include <limits.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#define MAX_FILES 5

typedef enum {
	MEDIUM_NONE,
	MEDIUM_SDSPI,
	MEDIUM_SDMMC,
	MEDIUM_NAND,
	MEDIUM_SPIFFS
} storage_medium_t;

const char *file_basepath;

// These handles belong to the current interpreter, not to VESC Tool.
static struct {
	FILE *file;
	uint32_t id;
} files[MAX_FILES];
static uint32_t next_id;

static bool integer_arg(lbm_value value, int32_t min, int32_t max, int32_t *out) {
	lbm_type type = lbm_type_of_functional(value);
	if (!lbm_is_number(value) || type == LBM_TYPE_FLOAT || type == LBM_TYPE_DOUBLE) {
		return false;
	}
	int64_t n = lbm_dec_as_i64(value);
	if (n < min || n > max || (n < 0 && type == LBM_TYPE_U64)) {
		return false;
	}
	*out = n;
	return true;
}

static lbm_value storage_error(esp_err_t res) {
	lbm_set_esp_error_reason(res);
	return ENC_SYM_EERROR;
}

static lbm_value encode_size(uint64_t bytes) {
	return bytes < (1ULL << 27) ? lbm_enc_i(bytes) : lbm_enc_u64(bytes);
}

size_t storage_entry_size(const char *path, const char *name, bool is_dir) {
	size_t len = strlen(path);
	char full[len + strlen(name) + 2];
	strcpy(full, path);
	if (len && path[len - 1] != '/') {
		strcat(full, "/");
	}
	strcat(full, name);

	size_t size = 0;
	if (is_dir) {
		DIR *d = opendir(full);
		if (d) {
			while (readdir(d) != NULL) {
				size++;
			}
			closedir(d);
		}
	} else {
		struct stat st;
		if (stat(full, &st) == 0) {
			size = (uint32_t)st.st_size;
		}
	}

	return size;
}

static int file_index(lbm_value arg) {
	int32_t id;
	if (storage_zip_active) {
		lbm_set_error_reason("ZIP transfer in progress.");
		return -1;
	}

	if (integer_arg(arg, 1, INT32_MAX, &id)) {
		for (int i = 0;i < MAX_FILES;i++) {
			if (files[i].file && files[i].id == (uint32_t)id) {
				return i;
			}
		}
	}
	lbm_set_error_reason("File not open.");
	return -1;
}

FILE *lispif_storage_file_from_arg(lbm_value arg) {
	int i = file_index(arg);
	return i < 0 ? NULL : files[i].file;
}

esp_err_t lispif_storage_close_files(void) {
	esp_err_t res = ESP_OK;
	for (int i = 0;i < MAX_FILES;i++) {
		if (files[i].file) {
			if (fclose(files[i].file) != 0) {
				res = ESP_FAIL;
			}
			files[i].file = NULL;
		}
	}
	return res;
}

static esp_err_t unmount(void) {
	esp_err_t res = storage_close_transfers();
	if (lispif_storage_close_files() != ESP_OK) {
		res = ESP_FAIL;
	}
	if (res != ESP_OK) {
		return res;
	}

	file_basepath = NULL;
	res = storage_unmount_card_sdspi();
#if SOC_SDMMC_HOST_SUPPORTED
	if (res == ESP_OK) {
		res = storage_unmount_card_sdmmc();
	}
#endif
	if (res == ESP_OK) {
		res = storage_unmount_nand();
	}
	if (res == ESP_OK) {
		res = storage_unmount_spiffs();
	}
	return res;
}

static esp_err_t change_medium(storage_medium_t medium, const int32_t *p) {
	if (storage_zip_active || pthread_mutex_trylock(&storage_mutex) != 0) {
		return ESP_ERR_INVALID_STATE;
	}
	esp_err_t res = unmount();
	if (res == ESP_OK) {
		const char *base = "/sdcard/";
		switch (medium) {
		case MEDIUM_NONE:
			base = NULL;
			break;
		case MEDIUM_SDSPI:
			res = storage_mount_card_sdspi(p[0], p[1], p[2], p[3], p[4]);
			break;
#if SOC_SDMMC_HOST_SUPPORTED
		case MEDIUM_SDMMC:
			res = storage_mount_card_sdmmc(p[0], p[1], p[2]);
			break;
#endif
		case MEDIUM_NAND:
			base = "/nandflash/";
			res = storage_mount_nand(p[0], p[1], p[2], p[3], p[4]);
			break;
		case MEDIUM_SPIFFS:
			base = "/storage/";
			res = storage_mount_spiffs();
			break;
		default:
			res = ESP_ERR_NOT_SUPPORTED;
			break;
		}
		if (res == ESP_OK) {
			file_basepath = base;
		}
	}
	pthread_mutex_unlock(&storage_mutex);
	return res;
}

// Resolve board defaults and validate arguments before closing any files.
static esp_err_t mount_medium(storage_medium_t medium, int32_t *p, unsigned int count) {
	if (medium == MEDIUM_SPIFFS) {
		if (count != 0) {
			return ESP_ERR_INVALID_ARG;
		}
		if (!storage_has_spiffs()) {
			return ESP_ERR_NOT_FOUND;
		}
	} else if (medium == MEDIUM_SDMMC) {
#if SOC_SDMMC_HOST_SUPPORTED
#ifdef HW_SDMMC_SLOT
		if (!count) {
			p[0] = HW_SDMMC_SLOT;
			p[1] = HW_SDMMC_WIDTH;
			count = 2;
		}
#endif
		if (count == 2) {
			p[2] = SDMMC_FREQ_DEFAULT;
		}
		if ((count != 2 && count != 3) || p[0] >= SOC_SDMMC_NUM_SLOTS ||
				(p[1] != 1 && p[1] != 4) || p[2] <= 0 || p[2] > 80000) {
			return ESP_ERR_INVALID_ARG;
		}
#else
		return ESP_ERR_NOT_SUPPORTED;
#endif
	} else {
#ifdef SD_PIN_MOSI
		if (medium == MEDIUM_SDSPI && !count) {
			p[0] = SD_PIN_MOSI;
			p[1] = SD_PIN_MISO;
			p[2] = SD_PIN_SCK;
			p[3] = SD_PIN_CS;
			count = 4;
		}
#endif
#ifdef NAND_PIN_MOSI
		if (medium == MEDIUM_NAND && !count) {
			p[0] = NAND_PIN_MOSI;
			p[1] = NAND_PIN_MISO;
			p[2] = NAND_PIN_SCK;
			p[3] = NAND_PIN_CS;
			p[4] = FLASH_FREQ_KHZ;
			count = 5;
		}
#endif
		if (count == 4) {
			p[4] = SDMMC_FREQ_DEFAULT;
		}
		if ((count != 4 && count != 5) || p[4] <= 0 || p[4] > 80000) {
			return ESP_ERR_INVALID_ARG;
		}
		for (int i = 0;i < 4;i++) {
			if (!utils_gpio_is_valid(p[i]) || (i != 1 && !GPIO_IS_VALID_OUTPUT_GPIO(p[i]))) {
				return ESP_ERR_INVALID_ARG;
			}
			for (int j = 0;j < i;j++) {
				if (p[i] == p[j]) {
					return ESP_ERR_INVALID_ARG;
				}
			}
		}
	}

	return change_medium(medium, p);
}

void storage_mount_default(void) {
#if defined(HW_SDMMC_SLOT) || defined(SD_PIN_MOSI) || defined(NAND_PIN_MOSI)
	int32_t params[5];
#ifdef HW_SDMMC_SLOT
	mount_medium(MEDIUM_SDMMC, params, 0);
#elif defined(SD_PIN_MOSI)
	mount_medium(MEDIUM_SDSPI, params, 0);
#else
	mount_medium(MEDIUM_NAND, params, 0);
#endif
#endif
}

// (f-mount 'sdspi|'nand [mosi miso sck cs [kHz]]) -> t
// (f-mount 'sdmmc [slot width [kHz]]) or (f-mount 'spiffs) -> t
static lbm_value ext_f_mount(lbm_value *args, lbm_uint argn) {
	LBM_CHECK_ARGN_RANGE(1, 6);
	if (!lbm_is_symbol(args[0])) {
		return ENC_SYM_TERROR;
	}

	const char *name = lbm_get_name_by_symbol(lbm_dec_sym(args[0]));
	if (!name) {
		return ENC_SYM_TERROR;
	}

	storage_medium_t medium;
	if (strcmp(name, "sdspi") == 0) {
		medium = MEDIUM_SDSPI;
	} else if (strcmp(name, "sdmmc") == 0) {
		medium = MEDIUM_SDMMC;
	} else if (strcmp(name, "nand") == 0) {
		medium = MEDIUM_NAND;
	} else if (strcmp(name, "spiffs") == 0) {
		medium = MEDIUM_SPIFFS;
	} else {
		lbm_set_error_reason("Unknown storage medium.");
		return ENC_SYM_TERROR;
	}

	int32_t params[5];
	for (lbm_uint i = 1;i < argn;i++) {
		if (!integer_arg(args[i], 0, INT32_MAX, &params[i - 1])) {
			return ENC_SYM_TERROR;
		}
	}

	esp_err_t res = mount_medium(medium, params, argn - 1);
	return res == ESP_OK ? ENC_SYM_TRUE : storage_error(res);
}

// (f-unmount) -> t
static lbm_value ext_f_unmount(lbm_value *args, lbm_uint argn) {
	(void)args;
	LBM_CHECK_ARGN(0);
	esp_err_t res = change_medium(MEDIUM_NONE, NULL);
	return res == ESP_OK ? ENC_SYM_TRUE : storage_error(res);
}

// (f-info) -> (free-bytes total-bytes)
static lbm_value ext_f_info(lbm_value *args, lbm_uint argn) {
	(void)args;
	LBM_CHECK_ARGN(0);
	if (!file_basepath) {
		return storage_error(ESP_ERR_INVALID_STATE);
	}

	uint64_t total, free_bytes;
	esp_err_t res;
	if (strcmp(file_basepath, "/sdcard/") == 0) {
		res = storage_get_card_info(&total, &free_bytes);
	} else if (strcmp(file_basepath, "/nandflash/") == 0) {
		res = storage_get_nand_info(&total, &free_bytes);
	} else {
		res = storage_get_spiffs_info(&total, &free_bytes);
	}
	if (res != ESP_OK) {
		return storage_error(res);
	}

	lbm_value size = encode_size(total);
	lbm_value avail = encode_size(free_bytes);
	if (size == ENC_SYM_MERROR || avail == ENC_SYM_MERROR) {
		return ENC_SYM_MERROR;
	}
	lbm_value out = lbm_cons(size, ENC_SYM_NIL);
	return out == ENC_SYM_MERROR ? out : lbm_cons(avail, out);
}

// (f-open path mode) -> handle or nil
static lbm_value ext_f_open(lbm_value *args, lbm_uint argn) {
	LBM_CHECK_ARGN(2);
	char *path = lbm_dec_str_check(args[0]);
	char *mode = lbm_dec_str_check(args[1]);
	if (!path || !mode) {
		return ENC_SYM_TERROR;
	}
	if (!file_basepath) {
		return storage_error(ESP_ERR_INVALID_STATE);
	}

	int slot = 0;
	while (slot < MAX_FILES && files[slot].file) {
		slot++;
	}
	if (slot == MAX_FILES) {
		lbm_set_error_reason("Too many files open.");
		return ENC_SYM_EERROR;
	}

	char full[strlen(file_basepath) + strlen(path) + 1];
	strcpy(full, file_basepath);
	strcat(full, path);
	FILE *f = fopen(full, mode);
	if (!f) {
		return ENC_SYM_NIL;
	}

	// Do not expose a FILE pointer or reuse a slot number as a handle.
	if (++next_id > 0x0FFFFFFF) {
		next_id = 1;
	}
	files[slot].file = f;
	files[slot].id = next_id;
	return lbm_enc_u(next_id);
}

// (f-close handle) -> t or nil
static lbm_value ext_f_close(lbm_value *args, lbm_uint argn) {
	LBM_CHECK_ARGN_NUMBER(1);
	int i = file_index(args[0]);
	if (i < 0) {
		return ENC_SYM_EERROR;
	}
	FILE *f = files[i].file;
	files[i].file = NULL;
	return fclose(f) == 0 ? ENC_SYM_TRUE : ENC_SYM_NIL;
}

static lbm_value read_data(lbm_value *args, bool line) {
	FILE *f = lispif_storage_file_from_arg(args[0]);
	if (!f) {
		return ENC_SYM_EERROR;
	}

	int32_t size;
	if (!integer_arg(args[1], line ? 2 : 1, INT32_MAX, &size) ||
			(uint32_t)size > lbm_memory_num_words() * LBM_WORD_SIZE) {
		lbm_set_error_reason("Invalid read size.");
		return ENC_SYM_TERROR;
	}

	lbm_value res;
	if (!lbm_create_array(&res, size)) {
		return ENC_SYM_MERROR;
	}

	lbm_array_header_t *arr = (lbm_array_header_t*)lbm_car(res);
	size_t rd;
	if (line) {
		char *str = fgets((char*)arr->data, size, f);
		rd = str ? strlen(str) + 1 : 0;
	} else {
		rd = fread(arr->data, 1, size, f);
	}

	if (rd == 0) {
		lbm_free(arr->data);
		arr->data = NULL;
		arr->size = 0;
		return ferror(f) ? ENC_SYM_EERROR : ENC_SYM_NIL;
	}
	if (rd < (size_t)size) {
		lbm_memory_shrink_bytes(arr->data, rd);
		arr->size = rd;
	}
	return res;
}

// (f-read handle bytes) -> byte array or nil at EOF
static lbm_value ext_f_read(lbm_value *args, lbm_uint argn) {
	LBM_CHECK_ARGN_NUMBER(2);
	return read_data(args, false);
}

// (f-readline handle max-bytes) -> NUL-terminated line or nil at EOF
static lbm_value ext_f_readline(lbm_value *args, lbm_uint argn) {
	LBM_CHECK_ARGN_NUMBER(2);
	return read_data(args, true);
}

// (f-write file buf [offset [length]]) -> t
static lbm_value ext_f_write(lbm_value *args, lbm_uint argn) {
	LBM_CHECK_ARGN_RANGE(2, 4);

	const uint8_t *data;
	size_t len;
	if (!lbm_is_number(args[0]) || !lbm_write_buffer_range(args + 1, argn - 1, &data, &len)) {
		lbm_set_error_reason((char*)lbm_error_str_incorrect_arg);
		return ENC_SYM_TERROR;
	}

	FILE *f = lispif_storage_file_from_arg(args[0]);
	if (!f) {
		return ENC_SYM_EERROR;
	}

	if (len && fwrite(data, 1, len, f) != len) {
		lbm_set_error_reason("Could not write to file.");
		return ENC_SYM_EERROR;
	}

	return ENC_SYM_TRUE;
}

// (f-sync file) -> t
static lbm_value ext_f_sync(lbm_value *args, lbm_uint argn) {
	LBM_CHECK_ARGN_NUMBER(1);

	FILE *f = lispif_storage_file_from_arg(args[0]);
	if (!f) {
		return ENC_SYM_EERROR;
	}

	if (fflush(f) != 0) {
		lbm_set_error_reason("Could not flush file.");
		return ENC_SYM_EERROR;
	}

	if (fsync(fileno(f)) != 0) {
		lbm_set_error_reason("Could not sync file.");
		return ENC_SYM_EERROR;
	}

	return ENC_SYM_TRUE;
}

// (f-tell handle) -> byte offset
static lbm_value ext_f_tell(lbm_value *args, lbm_uint argn) {
	LBM_CHECK_ARGN_NUMBER(1);
	FILE *f = lispif_storage_file_from_arg(args[0]);
	if (!f) {
		return ENC_SYM_EERROR;
	}
	long pos = ftell(f);
	return pos < 0 ? ENC_SYM_EERROR : lbm_enc_i32(pos);
}

// (f-seek handle pos) -> t or nil. Negative offsets are relative to EOF.
static lbm_value ext_f_seek(lbm_value *args, lbm_uint argn) {
	LBM_CHECK_ARGN_NUMBER(2);
	FILE *f = lispif_storage_file_from_arg(args[0]);
	if (!f) {
		return ENC_SYM_EERROR;
	}

	int32_t pos;
	if (!integer_arg(args[1], INT32_MIN, INT32_MAX, &pos)) {
		return ENC_SYM_TERROR;
	}
	if (pos >= 0) {
		return fseek(f, pos, SEEK_SET) == 0 ? ENC_SYM_TRUE : ENC_SYM_NIL;
	}

	long saved = ftell(f);
	if (saved < 0 || fseek(f, 0, SEEK_END) != 0) {
		return ENC_SYM_NIL;
	}
	long end = ftell(f);
	if (end >= 0 && pos >= -end && fseek(f, end + pos, SEEK_SET) == 0) {
		return ENC_SYM_TRUE;
	}
	fseek(f, saved, SEEK_SET);
	return ENC_SYM_NIL;
}

// (f-size path-or-handle) -> bytes or -1
static lbm_value ext_f_size(lbm_value *args, lbm_uint argn) {
	LBM_CHECK_ARGN(1);
	if (!file_basepath) {
		return storage_error(ESP_ERR_INVALID_STATE);
	}

	int32_t sz = -1;

	if (lbm_is_number(args[0])) {
		FILE *f = lispif_storage_file_from_arg(args[0]);
		if (!f) {
			return ENC_SYM_EERROR;
		}

		long pos = ftell(f);
		if (pos < 0 || fseek(f, 0, SEEK_END) != 0) {
			return lbm_enc_i32(-1);
		}
		sz = ftell(f);
		if (fseek(f, pos, SEEK_SET) != 0) {
			return ENC_SYM_EERROR;
		}
	} else {
		char *path = lbm_dec_str_check(args[0]);
		if (!path) {
			lbm_set_error_reason((char*)lbm_error_str_incorrect_arg);
			return ENC_SYM_TERROR;
		}

		char path_full[strlen(path) + strlen(file_basepath) + 1];
		strcpy(path_full, file_basepath);
		strcat(path_full, path);

		struct stat st;
		if (stat(path_full, &st) != 0 || S_ISDIR(st.st_mode)) {
			return lbm_enc_i32(-1);
		}
		if ((uint32_t)st.st_size > INT32_MAX) {
			return lbm_enc_u64((uint32_t)st.st_size);
		}
		sz = st.st_size;
	}

	return lbm_enc_i32(sz);
}

// (f-ls path [count [offset]] ['size]) -> ((name is-dir [size]) ...)
static lbm_value ext_f_ls(lbm_value *args, lbm_uint argn) {
	LBM_CHECK_ARGN_RANGE(1, 4);
	if (!file_basepath) {
		return storage_error(ESP_ERR_INVALID_STATE);
	}

	char *path = lbm_dec_str_check(args[0]);
	if (!path) {
		lbm_set_error_reason((char*)lbm_error_str_incorrect_arg);
		return ENC_SYM_TERROR;
	}

	bool report_size = false;
	int32_t count = INT32_MAX;
	int32_t offset = 0;
	int numbers = 0;
	for (lbm_uint i = 1;i < argn;i++) {
		const char *option = lbm_is_symbol(args[i]) ? lbm_get_name_by_symbol(lbm_dec_sym(args[i])) : NULL;
		if (!report_size && option && strcmp(option, "size") == 0) {
			report_size = true;
		} else if (numbers < 2 && integer_arg(args[i], 0, INT32_MAX, numbers ? &offset : &count)) {
			numbers++;
		} else {
			return ENC_SYM_TERROR;
		}
	}

	char path_full[strlen(path) + strlen(file_basepath) + 1];
	strcpy(path_full, file_basepath);
	strcat(path_full, path);

	lbm_value res = ENC_SYM_NIL;

	bool merror = false;
	struct dirent *dir;
	int32_t cur_offset = 0;
	int32_t cur_count = 0;
	DIR *d = opendir(path_full);
	if (d) {
		while ((dir = readdir(d)) != NULL) {
			if (cur_offset < offset) {
				cur_offset++;
				continue;
			}
			if (cur_count >= count) {
				break;
			}
			cur_count++;
			lbm_value current = ENC_SYM_NIL;

			int len_f = strlen(dir->d_name);

			if (report_size) {
				size_t size = storage_entry_size(path_full, dir->d_name, dir->d_type == DT_DIR);
				lbm_value bytes = encode_size(size);
				if (bytes == ENC_SYM_MERROR || (current = lbm_cons(bytes, current)) == ENC_SYM_MERROR) {
					merror = true;
					break;
				}
			}

			current = lbm_cons(dir->d_type == DT_DIR ? ENC_SYM_TRUE : ENC_SYM_NIL, current);

			lbm_value name_buf = ENC_SYM_MERROR;
			if (current != ENC_SYM_MERROR && lbm_create_array(&name_buf, len_f + 1)) {
				lbm_array_header_t *arr = (lbm_array_header_t*)lbm_car(name_buf);
				strcpy((char*)arr->data, dir->d_name);
				current = lbm_cons(name_buf, current);
			} else {
				merror = true;
				break;
			}

			if (current == ENC_SYM_MERROR || (res = lbm_cons(current, res)) == ENC_SYM_MERROR) {
				merror = true;
				break;
			}
		}

		closedir(d);
	}

	if (merror) {
		return ENC_SYM_MERROR;
	} else {
		return res;
	}
}

// (f-mkdir path) -> t, nil
static lbm_value ext_f_mkdir(lbm_value *args, lbm_uint argn) {
	LBM_CHECK_ARGN(1);
	if (!file_basepath) {
		return storage_error(ESP_ERR_INVALID_STATE);
	}

	char *path = lbm_dec_str_check(args[0]);
	if (!path) {
		lbm_set_error_reason((char*)lbm_error_str_incorrect_arg);
		return ENC_SYM_TERROR;
	}

	char path_full[strlen(path) + strlen(file_basepath) + 1];
	strcpy(path_full, file_basepath);
	strcat(path_full, path);

	return mkdir(path_full, 0775) == 0 ? ENC_SYM_TRUE : ENC_SYM_NIL;
}

// (f-rm path) -> t, nil
static lbm_value ext_f_rm(lbm_value *args, lbm_uint argn) {
	LBM_CHECK_ARGN(1);
	if (!file_basepath) {
		return storage_error(ESP_ERR_INVALID_STATE);
	}

	char *path = lbm_dec_str_check(args[0]);
	if (!path) {
		lbm_set_error_reason((char*)lbm_error_str_incorrect_arg);
		return ENC_SYM_TERROR;
	}

	char path_full[strlen(path) + strlen(file_basepath) + 1];
	strcpy(path_full, file_basepath);
	strcat(path_full, path);

	return utils_rmtree(path_full) ? ENC_SYM_TRUE : ENC_SYM_NIL;
}

// (f-rename oldname newname) -> t or nil
static lbm_value ext_f_rename(lbm_value *args, lbm_uint argn) {
	LBM_CHECK_ARGN(2);
	if (!file_basepath) {
		return storage_error(ESP_ERR_INVALID_STATE);
	}

	char *old_name = lbm_dec_str_check(args[0]);
	if (!old_name) {
		lbm_set_error_reason((char*)lbm_error_str_incorrect_arg);
		return ENC_SYM_TERROR;
	}

	char *new_name = lbm_dec_str_check(args[1]);
	if (!new_name) {
		lbm_set_error_reason((char*)lbm_error_str_incorrect_arg);
		return ENC_SYM_TERROR;
	}

	char *old_full = lbm_malloc(strlen(old_name) + strlen(file_basepath) + 1);
	if (!old_full) {
		return ENC_SYM_MERROR;
	}

	char *new_full = lbm_malloc(strlen(new_name) + strlen(file_basepath) + 1);
	if (!new_full) {
		lbm_free(old_full);
		return ENC_SYM_MERROR;
	}

	strcpy(old_full, file_basepath);
	strcat(old_full, old_name);

	strcpy(new_full, file_basepath);
	strcat(new_full, new_name);

	lbm_value res = rename(old_full, new_full) == 0 ? ENC_SYM_TRUE : ENC_SYM_NIL;

	lbm_free(old_full);
	lbm_free(new_full);

	return res;
}

void lispif_storage_register(void) {
	// Storage
	lbm_add_extension("f-mount", ext_f_mount);
	lbm_add_extension("f-unmount", ext_f_unmount);
	lbm_add_extension("f-info", ext_f_info);

	// File operations
	lbm_add_extension("f-open", ext_f_open);
	lbm_add_extension("f-close", ext_f_close);
	lbm_add_extension("f-read", ext_f_read);
	lbm_add_extension("f-readline", ext_f_readline);
	lbm_add_extension("f-write", ext_f_write);
	lbm_add_extension("f-sync", ext_f_sync);

	// Position and size
	lbm_add_extension("f-tell", ext_f_tell);
	lbm_add_extension("f-seek", ext_f_seek);
	lbm_add_extension("f-size", ext_f_size);

	// Directory operations
	lbm_add_extension("f-ls", ext_f_ls);
	lbm_add_extension("f-mkdir", ext_f_mkdir);
	lbm_add_extension("f-rm", ext_f_rm);
	lbm_add_extension("f-rename", ext_f_rename);
}
