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
#include "buffer.h"
#include "comm_wifi.h"
#include "crc.h"
#include "datatypes.h"
#include "mempools.h"
#include "utils.h"

#include <dirent.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

pthread_mutex_t storage_mutex = PTHREAD_MUTEX_INITIALIZER;

static FILE *read_stream;
static FILE *write_stream;

esp_err_t storage_close_transfers(void) {
	esp_err_t res = ESP_OK;
	if (read_stream && fclose(read_stream) != 0) {
		res = ESP_FAIL;
	}
	if (write_stream && fclose(write_stream) != 0) {
		res = ESP_FAIL;
	}
	read_stream = NULL;
	write_stream = NULL;
	return res;
}

static void list_files(const char *path, const char *from, send_func_t reply_func) {
	uint8_t *send_buffer = mempools_get_packet_buffer();
	int32_t ind = 0;
	send_buffer[ind++] = COMM_FILE_LIST;
	send_buffer[ind++] = 0; // Has more

	DIR *d = file_basepath ? opendir(path) : NULL;
	if (d) {
		bool from_found = *from == '\0';
		struct dirent *dir;
		while ((dir = readdir(d)) != NULL) {
			if (!from_found) {
				from_found = strcmp(dir->d_name, from) == 0;
				continue;
			}

			int len_f = strlen(dir->d_name);
			if (ind + len_f >= 400) {
				send_buffer[1] = 1;
				break;
			}

			bool is_dir = dir->d_type == DT_DIR;
			send_buffer[ind++] = is_dir;
			size_t size = storage_entry_size(path, dir->d_name, is_dir);
			buffer_append_int32(send_buffer, size, &ind);
			memcpy(send_buffer + ind, dir->d_name, len_f + 1);
			ind += len_f + 1;
		}
		closedir(d);
	}

	reply_func(send_buffer, ind);
	mempools_free_packet_buffer(send_buffer);
}

static void read_file(const char *path, int32_t offset, send_func_t reply_func) {
	static int32_t next_offset = 0;
	static int32_t file_size = 0;
	uint8_t *wifi_buffer = 0;

	uint8_t *send_buffer = 0;
	size_t send_size = 400;

	send_func_t reply_func_raw = 0;
	if (reply_func == comm_wifi_send_packet_local) {
		reply_func_raw = comm_wifi_send_raw_local;
	} else if (reply_func == comm_wifi_send_packet_hub) {
		reply_func_raw = comm_wifi_send_raw_hub;
	}

	if (reply_func_raw) {
		const int wifi_buffer_size = 4000;
		wifi_buffer = malloc(wifi_buffer_size);
		if (wifi_buffer) {
			send_buffer = wifi_buffer + 3;
			send_size = wifi_buffer_size - 100;
		} else {
			reply_func_raw = 0;
			send_buffer = mempools_get_packet_buffer();
		}
	} else {
		send_buffer = mempools_get_packet_buffer();
	}

	int32_t ind = 0;
	send_buffer[ind++] = COMM_FILE_READ;
	buffer_append_int32(send_buffer, offset, &ind);

	if (!read_stream || next_offset != offset) {
		if (read_stream) {
			fclose(read_stream);
		}

		read_stream = file_basepath && offset >= 0 ? fopen(path, "r") : NULL;
		if (read_stream) {
			file_size = fseek(read_stream, 0, SEEK_END) == 0 ? ftell(read_stream) : -1;
			if (offset > file_size || fseek(read_stream, offset, SEEK_SET) != 0) {
				fclose(read_stream);
				read_stream = NULL;
			} else {
				next_offset = offset;
			}
		}
	}

	if (read_stream) {
		buffer_append_int32(send_buffer, file_size, &ind);
		size_t rd = fread(send_buffer + ind, 1, send_size, read_stream);
		ind += rd;
		next_offset += rd;

		if (rd == 0 || next_offset >= file_size) {
			fclose(read_stream);
			read_stream = NULL;
		}
	} else {
		buffer_append_int32(send_buffer, 0, &ind);
	}

	if (reply_func_raw) {
		unsigned short crc = crc16(send_buffer, ind);
		int start = ind > 255 ? 0 : 1;
		if (start == 0) {
			wifi_buffer[0] = 3;
			wifi_buffer[1] = ind >> 8;
		} else {
			wifi_buffer[1] = 2;
		}
		wifi_buffer[2] = ind & 0xFF;
		ind += 3;
		wifi_buffer[ind++] = (uint8_t)(crc >> 8);
		wifi_buffer[ind++] = (uint8_t)(crc & 0xFF);
		wifi_buffer[ind++] = 3;
		reply_func_raw(wifi_buffer + start, ind - start);
		free(wifi_buffer);
	} else {
		reply_func(send_buffer, ind);
		mempools_free_packet_buffer(send_buffer);
	}
}

static bool write_file(const char *path, int32_t offset, int32_t size, const uint8_t *data, unsigned int len) {
	static int32_t next_offset = 0;

	bool ok = false;

	if (offset == 0) {
		if (write_stream) {
			fclose(write_stream);
		}

		write_stream = file_basepath ? fopen(path, "w") : NULL;
		next_offset = 0;
	}

	if (write_stream) {
		if (next_offset == offset) {
			ok = len == fwrite(data, 1, len, write_stream);
			if (ok) {
				next_offset += len;
			} else {
				fclose(write_stream);
				write_stream = NULL;
			}
		} else if (next_offset - len == offset) {
			// Acknowledge a retry of the previous chunk.
			ok = true;
		}
	}

	if (write_stream && next_offset == size) {
		if (fclose(write_stream) != 0) {
			ok = false;
		}
		write_stream = NULL;
	}

	return ok;
}

static void process_cmd(const uint8_t *data, unsigned int len, send_func_t reply_func) {
	if (len < 2) {
		return;
	}

	COMM_PACKET_ID packet_id = *data++;
	len--;

	const char *path = (const char*)data;
	size_t path_len = strnlen(path, len);
	if (path_len == len) {
		return;
	}

	const char *base = file_basepath ? file_basepath : "";
	char path_full[strlen(base) + path_len + 1];
	strcpy(path_full, base);
	strcat(path_full, path);

	data += path_len + 1;
	len -= path_len + 1;
	int32_t ind = 0;

	switch (packet_id) {
	case COMM_FILE_LIST:
		if (len && memchr(data, 0, len)) {
			list_files(path_full, (const char*)data, reply_func);
		}
		break;

	case COMM_FILE_READ:
		if (len >= 4) {
			read_file(path_full, buffer_get_int32(data, &ind), reply_func);
		}
		break;

	case COMM_FILE_WRITE: {
		if (len < 8) {
			return;
		}

		int32_t offset = buffer_get_int32(data, &ind);
		int32_t size = buffer_get_int32(data, &ind);
		bool ok = write_file(path_full, offset, size, data + ind, len - ind);

		uint8_t send_buffer[6];
		ind = 0;
		send_buffer[ind++] = packet_id;
		buffer_append_int32(send_buffer, offset, &ind);
		send_buffer[ind++] = ok;
		reply_func(send_buffer, ind);
	} break;

	case COMM_FILE_MKDIR:
	case COMM_FILE_REMOVE: {
		uint8_t send_buffer[2];
		send_buffer[0] = packet_id;
		if (packet_id == COMM_FILE_MKDIR) {
			send_buffer[1] = file_basepath && mkdir(path_full, 0775) == 0;
		} else {
			send_buffer[1] = file_basepath && utils_rmtree(path_full);
		}
		reply_func(send_buffer, sizeof(send_buffer));
	} break;

	default:
		break;
	}
}

void storage_process_cmd(const uint8_t *data, unsigned int len, send_func_t reply_func) {
	if (pthread_mutex_lock(&storage_mutex) == 0) {
		process_cmd(data, len, reply_func);
		pthread_mutex_unlock(&storage_mutex);
	}
}
