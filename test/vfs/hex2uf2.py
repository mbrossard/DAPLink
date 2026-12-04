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
"""Convert Intel HEX files to a UF2 file for the VFS tests.

Each input is HEX[:FAMILY]; several inputs are concatenated into one file,
each with its own block numbering, as for a multi-family UF2.
"""

import argparse
import struct

from intelhex import IntelHex

MAGIC_START0 = 0x0A324655
MAGIC_START1 = 0x9E5D5157
MAGIC_END = 0x0AB16F30
FLAG_NOFLASH = 0x00000001
FLAG_FAMILY_ID = 0x00002000


def block(flags, addr, payload, number, count, family):
    header = struct.pack('<8I', MAGIC_START0, MAGIC_START1, flags, addr, len(payload),
                         number, count, family)
    return header + payload.ljust(476, b'\0') + struct.pack('<I', MAGIC_END)


def convert(path, family, payload_size, comment):
    ih = IntelHex(path)
    chunks = []
    for start, end in ih.segments():
        addr = start - start % payload_size
        while addr < end:
            # Bytes outside the hex read as 0xFF, its gap fill
            chunks.append((addr, ih.tobinstr(start=addr, end=addr + payload_size - 1)))
            addr += payload_size
    flags = FLAG_FAMILY_ID if family is not None else 0
    blocks = []
    if comment:
        blocks.append((flags | FLAG_NOFLASH, 0, b'comment'))
    blocks += [(flags, a, d) for a, d in chunks]
    return b''.join(block(f, a, d, i, len(blocks), family or 0)
                    for i, (f, a, d) in enumerate(blocks))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('inputs', nargs='+', help='HEX[:FAMILY]')
    parser.add_argument('-o', '--output', required=True)
    parser.add_argument('--payload', type=int, default=256, help='bytes per block')
    parser.add_argument('--comment', action='store_true',
                        help='start each family with a no-flash block')
    args = parser.parse_args()

    out = b''
    for spec in args.inputs:
        path, _, family = spec.partition(':')
        out += convert(path, int(family, 0) if family else None, args.payload, args.comment)
    with open(args.output, 'wb') as f:
        f.write(out)


if __name__ == '__main__':
    main()
