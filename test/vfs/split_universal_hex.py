#!/usr/bin/env python3
#
# DAPLink Interface Firmware
# Copyright (c) 2026 Arm Limited
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License"); you may
# not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
# WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
"""Split a micro:bit Universal Hex into PREFIX-<board id>.hex and .bin.

A Universal Hex holds one image per board ID: a block start record (0x0A)
names the board, data comes as standard (0x00) or custom (0x0D) data
records, and padding records (0x0C) carry nothing. Data from --limit up,
such as the nRF UICR at 0x10001000, is dropped.
"""

import argparse

from intelhex import IntelHex

DATA, EXT_SEG, EXT_LIN = 0x00, 0x02, 0x04
BLOCK_START, PADDING, CUSTOM_DATA = 0x0A, 0x0C, 0x0D


def split(path, limit):
    images = {}
    board, base = None, 0
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line.startswith(':'):
                continue
            rec = bytes.fromhex(line[1:])
            count, addr, kind, data = rec[0], (rec[1] << 8) | rec[2], rec[3], rec[4:4 + rec[0]]
            if kind == BLOCK_START:
                board = '%02X%02X' % (data[0], data[1])
                images.setdefault(board, IntelHex())
            elif kind == EXT_LIN:
                base = ((data[0] << 8) | data[1]) << 16
            elif kind == EXT_SEG:
                base = ((data[0] << 8) | data[1]) << 4
            elif kind in (DATA, CUSTOM_DATA) and board is not None and base + addr < limit:
                images[board].puts(base + addr, bytes(data))
            assert count == len(data)
    return images


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('hex')
    parser.add_argument('prefix')
    parser.add_argument('--limit', type=lambda v: int(v, 0), default=0x10000000)
    args = parser.parse_args()

    for board, ih in split(args.hex, args.limit).items():
        ih.write_hex_file('%s-%s.hex' % (args.prefix, board))
        ih.tobinfile('%s-%s.bin' % (args.prefix, board))
        print('%s: %d bytes from 0x%08X' % (board, len(ih), ih.minaddr()))


if __name__ == '__main__':
    main()
