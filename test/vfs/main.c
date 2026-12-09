#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "error.h"
#include "file_stream.h"
#include "msd_stream.h"
#include "daplink_addr.h"
#include "daplink_debug.h"
#include "util.h"

typedef enum {
    TARGET_FLASH, INTF_FLASH_BL, INTF_FLASH_IF,
} flash_location_t;

typedef struct {
    char *input_file;
    char *ref_file;
    flash_location_t location;
    uint32_t write_size;    // Bytes per stream write, as several USB sectors; 0 for one sector
    error_t close_status;   // Expected from stream_close(); a failure needs no reference file
    bool vendor;            // Through the vendor commands: open by extension, every byte in write_size chunks
} vfs_tests_t;

// Target images from make_target_image.py and hex2uf2.py, in both
// interface builds: the test target is an nRF52833. Vendor writes of 62
// bytes are what fits in a 64-byte HID report.
#define TARGET_TESTS \
    { "files/target.hex", "files/target.bin", TARGET_FLASH }, \
    { "files/target.bin", "files/target.bin", TARGET_FLASH }, \
    { "files/target.uf2", "files/target.bin", TARGET_FLASH }, \
    { "files/target.uf2", "files/target.bin", TARGET_FLASH, 4096 }, \
    { "files/target-nofamily.uf2", "files/target.bin", TARGET_FLASH }, \
    { "files/target-comment.uf2", "files/target.bin", TARGET_FLASH }, \
    { "files/target-multi.uf2", "files/target.bin", TARGET_FLASH }, \
    { "files/target-multi.uf2", "files/target.bin", TARGET_FLASH, 4096 }, \
    { "files/target-wrong.uf2", NULL, TARGET_FLASH, 0, ERROR_FD_INCOMPATIBLE_IMAGE }, \
    { "files/target.hex", "files/target.bin", TARGET_FLASH, 62, ERROR_SUCCESS, true }, \
    { "files/target.bin", "files/target.bin", TARGET_FLASH, 62, ERROR_SUCCESS, true }, \
    { "files/target.uf2", "files/target.bin", TARGET_FLASH, 62, ERROR_SUCCESS, true }, \
    { "files/target.uf2", "files/target.bin", TARGET_FLASH, 1024, ERROR_SUCCESS, true }, \
    { "files/target-multi.uf2", "files/target.bin", TARGET_FLASH, 62, ERROR_SUCCESS, true }, \
    { "files/target-first.uf2", "files/target.bin", TARGET_FLASH, 62, ERROR_SUCCESS, true }, \
    { "files/target-first.uf2", "files/target.bin", TARGET_FLASH, 1024, ERROR_SUCCESS, true }, \
    { "files/target-wrong.uf2", NULL, TARGET_FLASH, 62, ERROR_FD_INCOMPATIBLE_IMAGE, true },

#if defined(INTERFACE_NRF52820)
#if defined(DAPLINK_BL)
vfs_tests_t tests[] = {
    {
        "files/nrf52820_microbit_if_crc.hex",
        "files/nrf52820_microbit_if_crc.bin",
        INTF_FLASH_IF
    },
    {
        "files/nrf52820_microbit_if_crc.bin",
        "files/nrf52820_microbit_if_crc.bin",
        INTF_FLASH_IF
    },
    {
        "files/nrf52820_microbit_if_crc.uf2",
        "files/nrf52820_microbit_if_crc.bin",
        INTF_FLASH_IF
    },
    { "files/nrf52820_microbit_if_crc.uf2", "files/nrf52820_microbit_if_crc.bin", INTF_FLASH_IF, 4096 },
};
#elif defined(DAPLINK_IF)
vfs_tests_t tests[] = {
    {
        "files/nrf52820_microbit_bl_crc.hex",
        "files/nrf52820_microbit_bl_crc.bin",
        INTF_FLASH_BL
    },
    {
        "files/nrf52820_microbit_bl_crc.bin",
        "files/nrf52820_microbit_bl_crc.bin",
        INTF_FLASH_BL
    },
    {
        "files/nrf52820_microbit_bl_crc.uf2",
        "files/nrf52820_microbit_bl_crc.bin",
        INTF_FLASH_BL
    },
    { "files/nrf52820_microbit_bl_crc.uf2", "files/nrf52820_microbit_bl_crc.bin", INTF_FLASH_BL, 4096 },
    TARGET_TESTS
    {
        "files/Out of box experience.hex",
        "files/OOBE-9903.bin",
        TARGET_FLASH
    },
    {
        "files/OOBE-9903.hex",
        "files/OOBE-9903.bin",
        TARGET_FLASH
    },
    {
        "files/OOBE-9903.bin",
        "files/OOBE-9903.bin",
        TARGET_FLASH
    },
    {
        "files/OOBE-9903.uf2",
        "files/OOBE-9903.bin",
        TARGET_FLASH
    },
    { "files/OOBE.uf2", "files/OOBE-9903.bin", TARGET_FLASH },
    { "files/OOBE-rev.uf2", "files/OOBE-9903.bin", TARGET_FLASH },
    { "files/OOBE-rev.uf2", "files/OOBE-9903.bin", TARGET_FLASH, 62, ERROR_SUCCESS, true },
};
#endif
#endif

#if defined(INTERFACE_KL27Z)
#if defined(DAPLINK_BL)
vfs_tests_t tests[] = {
    {
        "files/kl27z_microbit_if_crc.hex",
        "files/kl27z_microbit_if_crc.bin",
        INTF_FLASH_IF
    },
    {
        "files/kl27z_microbit_if_crc.bin",
        "files/kl27z_microbit_if_crc.bin",
        INTF_FLASH_IF
    },
    {
        "files/kl27z_microbit_if_crc.uf2",
        "files/kl27z_microbit_if_crc.bin",
        INTF_FLASH_IF
    },
    { "files/kl27z_microbit_if_crc.uf2", "files/kl27z_microbit_if_crc.bin", INTF_FLASH_IF, 4096 },
};
#elif defined(DAPLINK_IF)
vfs_tests_t tests[] = {
    {
        "files/kl27z_microbit_bl_crc.hex",
        "files/kl27z_microbit_bl_crc.bin",
        INTF_FLASH_BL
    },
    {
        "files/kl27z_microbit_bl_crc.bin",
        "files/kl27z_microbit_bl_crc.bin",
        INTF_FLASH_BL
    },
    {
        "files/kl27z_microbit_bl_crc.uf2",
        "files/kl27z_microbit_bl_crc.bin",
        INTF_FLASH_BL
    },
    { "files/kl27z_microbit_bl_crc.uf2", "files/kl27z_microbit_bl_crc.bin", INTF_FLASH_BL, 4096 },
    TARGET_TESTS
    {
        "files/Out of box experience.hex",
        "files/OOBE-9903.bin",
        TARGET_FLASH
    },
    {
        "files/OOBE-9903.hex",
        "files/OOBE-9903.bin",
        TARGET_FLASH
    },
    {
        "files/OOBE-9903.bin",
        "files/OOBE-9903.bin",
        TARGET_FLASH
    },
    {
        "files/OOBE-9903.uf2",
        "files/OOBE-9903.bin",
        TARGET_FLASH
    },
    { "files/OOBE.uf2", "files/OOBE-9903.bin", TARGET_FLASH },
    { "files/OOBE-rev.uf2", "files/OOBE-9903.bin", TARGET_FLASH },
    { "files/OOBE-rev.uf2", "files/OOBE-9903.bin", TARGET_FLASH, 62, ERROR_SUCCESS, true },
};
#endif
#endif

#if defined(INTERFACE_KL26Z)
vfs_tests_t tests[] = {
    {
        "files/Out of box experience.hex",
        "files/OOBE-9900.bin",
        TARGET_FLASH
    },
    {
        "files/OOBE-9900.hex",
        "files/OOBE-9900.bin",
        TARGET_FLASH
    },
    // No .bin: the nRF51 image starts with the MBR, whose initial SP is not
    // in RAM, so the generic vector table check does not take it
    {
        "files/OOBE-9900.uf2",
        "files/OOBE-9900.bin",
        TARGET_FLASH
    },
    { "files/OOBE.uf2", "files/OOBE-9900.bin", TARGET_FLASH },
    { "files/OOBE.uf2", "files/OOBE-9900.bin", TARGET_FLASH, 62, ERROR_SUCCESS, true },
    { "files/OOBE-rev.uf2", "files/OOBE-9900.bin", TARGET_FLASH },
};
#endif

extern uint32_t target_flash_addr;
extern uint32_t target_flash_size;
extern uint8_t target_flash_byte[];

extern uint32_t intf_flash_addr;
extern uint32_t intf_flash_size;
extern uint8_t intf_flash_byte[];

// The micro:bit out-of-box files are downloaded by hand (see README.md)
static bool is_optional(const char *path)
{
    return (strncmp(path, "files/OOBE", 10) == 0) || (strncmp(path, "files/Out of box", 16) == 0);
}

static bool missing(const char *path)
{
    FILE *f = path ? fopen(path, "rb") : NULL;
    if (f) {
        fclose(f);
        return false;
    }
    return path != NULL;
}

static uint8_t *flash_at(flash_location_t location, uint32_t pos, uint32_t size)
{
    switch (location) {
#if defined(DAPLINK_IF)
    case TARGET_FLASH:
        util_assert((pos + size) <= target_flash_size);
        return &(target_flash_byte[pos]);
#endif
    case INTF_FLASH_BL:
        util_assert((pos + size) <= DAPLINK_ROM_BL_SIZE);
        return &(intf_flash_byte[(DAPLINK_ROM_BL_START - DAPLINK_ROM_START) + pos]);
    case INTF_FLASH_IF:
        util_assert((pos + size) <= DAPLINK_ROM_IF_SIZE);
        return &(intf_flash_byte[(DAPLINK_ROM_IF_START - DAPLINK_ROM_START) + pos]);
    default:
        fprintf(stderr, "Unexpected location\r\n");
        exit(-1);
    }
}

static uint8_t stream_type_of(const char *path)
{
    const char *ext = strrchr(path, '.');
    return (ext && !strcmp(ext, ".hex")) ? STREAM_TYPE_HEX :
           (ext && !strcmp(ext, ".uf2")) ? STREAM_TYPE_UF2 : STREAM_TYPE_BIN;
}

static void run(const vfs_tests_t *test)
{
    static uint8_t buffer[4096];
    uint32_t to_read = test->write_size ? test->write_size : 512;
    uint32_t l, pos = 0;
    bool first_block = true;
    error_t status = ERROR_SUCCESS;
    FILE *f;

    util_assert(to_read <= sizeof(buffer) && (test->vendor || (to_read % 512) == 0));
#if defined(DAPLINK_IF)
    if (test->location == TARGET_FLASH) {
        // Start each target test from erased flash, so a gap reads 0xFF
        memset(target_flash_byte, 0xFF, target_flash_size);
    }
#endif

    f = fopen(test->input_file, "rb");
    if (test->vendor) {
        static uint8_t sector[512];
        status = msd_stream_open(stream_type_of(test->input_file), sector);
        while ((ERROR_SUCCESS == status) && ((l = fread(buffer, 1, to_read, f)) > 0)) {
            status = msd_stream_write(buffer, l);
            if (ERROR_SUCCESS_DONE == status || ERROR_SUCCESS_DONE_OR_CONTINUE == status) {
                status = ERROR_SUCCESS;
            }
        }
        if (status != ERROR_SUCCESS) {
            fprintf(stderr, "Error '%s' (%i): %s\r\n", test->input_file, status, error_get_string(status));
            exit(-1);
        }
    }
    while (!test->vendor && (l = fread(buffer, 1, to_read, f)) > 0) {
        if (first_block) {
            status = stream_open(stream_start_identify(buffer, l));
            if (status != ERROR_SUCCESS) {
                fprintf(stderr, "Error opening stream (%i): %s\r\n", status, error_get_string(status));
                exit(-1);
            }
            first_block = false;
        }
        status = stream_write(buffer, l);
        if (status != ERROR_SUCCESS_DONE && status != ERROR_SUCCESS_DONE_OR_CONTINUE && status != ERROR_SUCCESS) {
            fprintf(stderr, "Error '%s' (%i): %s\r\n", test->input_file, status, error_get_string(status));
            exit(-1);
        } else if (ERROR_SUCCESS_DONE == status) {
            break;
        }
    }
    fclose(f);

    status = test->vendor ? msd_stream_close() : stream_close();
    if (status != test->close_status) {
        fprintf(stderr, "Error '%s' closing stream: %s, expected %s\r\n", test->input_file,
                error_get_string(status), error_get_string(test->close_status));
        exit(-1);
    }
    if (test->ref_file == NULL) {
        fprintf(stderr, "Success '%s' (%s)\r\n", test->input_file, error_get_string(status));
        return;
    }

    f = fopen(test->ref_file, "rb");
    while ((l = fread(buffer, 1, sizeof(buffer), f)) > 0) {
        uint8_t *ptr = flash_at(test->location, pos, l);
        for (uint32_t b = 0; b < l; b++) {
            if (ptr[b] != buffer[b]) {
                fprintf(stderr, "Error '%s': mismatch at offset 0x%08x\r\n", test->input_file, pos + b);
                exit(-1);
            }
        }
        pos += l;
    }
    fclose(f);
    fprintf(stderr, "Success '%s', %u-byte %swrites (checked %u bytes)\r\n", test->input_file, to_read,
            test->vendor ? "vendor " : "", pos);
}

int main(int argc, char **argv)
{
    uint32_t skipped = 0;

    for (uint32_t t = 0; t < sizeof(tests) / sizeof(vfs_tests_t); t++) {
        const char *absent = missing(tests[t].input_file) ? tests[t].input_file :
                             missing(tests[t].ref_file) ? tests[t].ref_file : NULL;
        if (absent) {
            fprintf(stderr, "File '%s' not found\r\n", absent);
            if (!is_optional(absent)) {
                exit(-1);
            }
            skipped++;
            continue;
        }
        run(&tests[t]);
    }
    fprintf(stdout, "Success (%u skipped for missing optional files)\r\n", skipped);

    return 0;
}
