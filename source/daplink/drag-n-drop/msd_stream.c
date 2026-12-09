/**
 * @file    msd_stream.c
 * @brief   Image stream written through the CMSIS-DAP vendor commands
 *
 * DAPLink Interface Firmware
 * Copyright (c) 2026 Arm Limited, All Rights Reserved
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License"); you may
 * not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <string.h>

#include "msd_stream.h"
#include "file_stream.h"
#include "virtual_fs.h"

static uint8_t *sector;
static uint32_t sector_pos;
static bool is_open;
// ERROR_SUCCESS while the stream takes data; otherwise what ended it
static error_t ended;

static bool takes_more(error_t status)
{
    return (ERROR_SUCCESS == status) || (ERROR_SUCCESS_DONE_OR_CONTINUE == status);
}

static error_t write_sectors(const uint8_t *data, uint32_t size)
{
    error_t status = stream_write(data, size);
    if (!takes_more(status)) {
        ended = status;
    }
    return status;
}

error_t msd_stream_open(uint8_t stream_type, uint8_t *buffer)
{
    error_t status;

    if (is_open || (stream_type >= STREAM_TYPE_COUNT)) {
        return ERROR_INTERNAL;
    }
    status = stream_open((stream_type_t)stream_type);
    is_open = (ERROR_SUCCESS == status);
    sector = buffer;
    sector_pos = 0;
    ended = ERROR_SUCCESS;
    return status;
}

// Data after the end of the image, such as the blocks of another UF2 family,
// is accepted and dropped
error_t msd_stream_write(const uint8_t *data, uint32_t size)
{
    error_t status = ERROR_SUCCESS;

    if (!is_open) {
        return ERROR_INTERNAL;
    }
    if (ERROR_SUCCESS != ended) {
        return ended;
    }
    if ((0 == sector_pos) && (0 == (size % VFS_SECTOR_SIZE))) {
        return size ? write_sectors(data, size) : ERROR_SUCCESS;
    }
    while ((size > 0) && takes_more(status)) {
        uint32_t len = VFS_SECTOR_SIZE - sector_pos;
        if (len > size) {
            len = size;
        }
        memcpy(sector + sector_pos, data, len);
        sector_pos += len;
        data += len;
        size -= len;
        if (VFS_SECTOR_SIZE == sector_pos) {
            sector_pos = 0;
            status = write_sectors(sector, VFS_SECTOR_SIZE);
        }
    }
    return status;
}

error_t msd_stream_close(void)
{
    error_t status = ERROR_SUCCESS;

    if (!is_open) {
        return ERROR_INTERNAL;
    }
    if ((ERROR_SUCCESS == ended) && sector_pos) {
        status = write_sectors(sector, sector_pos);
    }
    is_open = false;
    if (takes_more(status) || (ERROR_SUCCESS_DONE == status)) {
        status = stream_close();
    } else {
        stream_close();
    }
    return status;
}
