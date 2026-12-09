/**
 * @file    msd_stream.h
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

#ifndef MSD_STREAM_H
#define MSD_STREAM_H

#include <stdint.h>

#include "error.h"

#ifdef __cplusplus
extern "C" {
#endif

// buffer holds one VFS sector, to gather writes into whole sectors
error_t msd_stream_open(uint8_t stream_type, uint8_t *buffer);
error_t msd_stream_write(const uint8_t *data, uint32_t size);
error_t msd_stream_close(void);

#ifdef __cplusplus
}
#endif

#endif
