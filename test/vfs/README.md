# VFS Tests

## Building

From this directory run:
```
$ cmake -S . -B build
$ make -C build
```

## Test files

From DAPLink top-level directory:
```
$ python tools/progen_compile.py --parallel --clean \
    nrf52820_microbit_bl nrf52820_microbit_if \
    kl27z_microbit_bl kl27z_microbit_if
$ mkdir -p test/vfs/files
$ cp \
  ./projectfiles/make_gcc_arm/nrf52820_microbit_if/build/nrf52820_microbit_if_crc.bin \
  ./projectfiles/make_gcc_arm/nrf52820_microbit_if/build/nrf52820_microbit_if_crc.hex \
  ./projectfiles/make_gcc_arm/nrf52820_microbit_bl/build/nrf52820_microbit_bl_crc.bin \
  ./projectfiles/make_gcc_arm/nrf52820_microbit_bl/build/nrf52820_microbit_bl_crc.hex \
  ./projectfiles/make_gcc_arm/kl27z_microbit_bl/build/kl27z_microbit_bl_crc.bin \
  ./projectfiles/make_gcc_arm/kl27z_microbit_bl/build/kl27z_microbit_bl_crc.hex \
  ./projectfiles/make_gcc_arm/kl27z_microbit_if/build/kl27z_microbit_if_crc.bin \
  ./projectfiles/make_gcc_arm/kl27z_microbit_if/build/kl27z_microbit_if_crc.hex \
  test/vfs/files
```

Optionally, download `Out of box experience.hex` from
[Out of box experience](https://microbit.org/get-started/user-guide/out-of-box-experience/) into
`test/vfs/files`. It is a Universal Hex with an image for micro:bit V1 (board ID 9900, nRF51) and
one for V2 (9903, nRF52833); `split_universal_hex.py` writes each as hex and bin, without the UICR
data, which is not in the target's flash:

```
$ python split_universal_hex.py "files/Out of box experience.hex" files/OOBE
```

The UF2 files are made with `hex2uf2.py`, which needs the `intelhex` module from
`requirements.txt`. The nRF52820 interface has its own UF2 family, `0x820D9A5F`; the KL27Z has
none, so its files carry no family. The nRF51 family, `0x6B679AF1`, is DAPLink's own, as none
is registered for it; `OOBE.uf2` holds both micro:bit images, and each interface takes its own:

```
$ for i in files/kl27z*_crc.hex ; do \
  python hex2uf2.py -o files/$(basename $i .hex).uf2 $i ; \
done
$ for i in files/nrf*_crc.hex ; do \
  python hex2uf2.py -o files/$(basename $i .hex).uf2 $i:0x820D9A5F ; \
done
$ python hex2uf2.py -o files/OOBE-9903.uf2 files/OOBE-9903.hex:0x621E937A
$ python hex2uf2.py -o files/OOBE-9900.uf2 files/OOBE-9900.hex:0x6B679AF1
$ python hex2uf2.py -o files/OOBE.uf2 files/OOBE-9900.hex:0x6B679AF1 files/OOBE-9903.hex:0x621E937A
$ python hex2uf2.py -o files/OOBE-rev.uf2 files/OOBE-9903.hex:0x621E937A files/OOBE-9900.hex:0x6B679AF1
```

The target tests use a generated image for the nRF52833 target (family `0x621E937A`), and a
second one under another family to check that its blocks are skipped:

```
$ python make_target_image.py files/target
$ python make_target_image.py --seed 2 files/other
$ python hex2uf2.py -o files/target.uf2 files/target.hex:0x621E937A
$ python hex2uf2.py -o files/target-nofamily.uf2 files/target.hex
$ python hex2uf2.py --comment -o files/target-comment.uf2 files/target.hex:0x621E937A
$ python hex2uf2.py -o files/target-multi.uf2 files/other.hex:0x1B57745F files/target.hex:0x621E937A
$ python hex2uf2.py -o files/target-wrong.uf2 files/other.hex:0x1B57745F
$ python hex2uf2.py -o files/target-first.uf2 files/target.hex:0x621E937A files/other.hex:0x1B57745F
```

The out-of-box files are optional: a test whose file is missing is skipped.

## Running the tests

From this directory run the different test binaries; each prints `Success` and exits with 0 when
all its tests pass:
```
$ ./build/vfs_test_kl26z_if
[...]
$ ./build/vfs_test_kl27z_bl
[...]
$ ./build/vfs_test_kl27z_if
[...]
$ ./build/vfs_test_nrf52820_bl
[...]
$ ./build/vfs_test_nrf52820_if
[...]
```
