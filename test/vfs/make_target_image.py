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
"""Write a target image for the VFS tests as NAME.hex and NAME.bin.

The data is pseudo-random from the seed, behind a vector table that passes
DAPLink's target image check. A gap between two segments, and an end that
is not block aligned, exercise the padding paths.
"""

import argparse
import random
import struct

from intelhex import IntelHex


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('name')
    parser.add_argument('--seed', type=int, default=1)
    parser.add_argument('--stack', type=lambda v: int(v, 0), default=0x20010000)
    args = parser.parse_args()

    rng = random.Random(args.seed)
    ih = IntelHex()
    vectors = struct.pack('<4I', args.stack, 0x101, 0x201, 0x301)
    first = vectors + bytes(rng.randrange(256) for _ in range(0x6000 - len(vectors)))
    second = bytes(rng.randrange(256) for _ in range(0x2345))
    ih.puts(0x0000, first)
    ih.puts(0x8000, second)
    ih.write_hex_file(args.name + '.hex')
    ih.tobinfile(args.name + '.bin')


if __name__ == '__main__':
    main()
