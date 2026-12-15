/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Offline Sony TM5800 experiments. Only the known four-bank capture. */
#include "qemu/osdep.h"
#include <zlib.h>
#include "qemu/bswap.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "hw/core/boards.h"
#include "system/address-spaces.h"
#include "target/tm5/cpu.h"

static void vaio_init(MachineState *ms)
{
    g_autofree char *sha = NULL;
    g_autofree uint8_t *image = NULL;
    gsize length;
    CPUTM5State *s;
    MemoryRegion *code;
    z_stream z = { 0 };
    uint8_t *rom;
    int ret;

    if (!ms->firmware ||
        !g_file_get_contents(ms->firmware, (char **)&image, &length, NULL) ||
        length != 0x200000) {
        error_report("vaio-c1msx needs the four Sony banks via -bios");
        exit(EXIT_FAILURE);
    }
    sha = g_compute_checksum_for_data(G_CHECKSUM_SHA256, image, length);
    if (strcmp(sha, "17b19a5ec90c75675c1a6fa3cf39b91c"
                    "160acf1fd1ee91c20a010227b5d85a73")) {
        error_report("unrecognized Sony flash image");
        exit(EXIT_FAILURE);
    }
    s = cpu_env(cpu_create(ms->cpu_type));
    s->sony = g_new0(SonyTM5, 1);
    s->sony->path = g_checksum_new(G_CHECKSUM_SHA256);
    s->start = SONY_CMS;
    s->end = SONY_IRAM + 0x2000;
    s->pc = 0x11add0;
    s->budget = 500000;
    s->stop = UINT32_MAX;
    s->data_base = 0;
    s->data_len = 0x304000;
    s->data = g_malloc0(s->data_len);
    s->rom_len = length;
    s->rom = g_steal_pointer(&image);
    rom = s->rom + 0xc0000;
    z.next_in = rom + ldl_le_p(rom + 8);
    z.avail_in = ldl_le_p(rom + 12) - ldl_le_p(rom + 8);
    z.next_out = s->data + SONY_CMS;
    z.avail_out = SONY_LENGTH;
    if (inflateInit2(&z, 31) != Z_OK) {
        error_report("cannot initialize CMS decompressor");
        exit(EXIT_FAILURE);
    }
    ret = inflate(&z, Z_FINISH);
    inflateEnd(&z);
    if (ret != Z_STREAM_END || z.total_out != SONY_LENGTH) {
        error_report("invalid Sony CMS gzip member");
        exit(EXIT_FAILURE);
    }
    code = g_new0(MemoryRegion, 1);
    memory_region_init_ram(code, NULL, "vaio.native", TM5_LIMIT, &error_fatal);
    memory_region_add_subregion(get_system_memory(), 0, code);
    s->sony->code = memory_region_get_ram_ptr(code);
    memcpy(s->sony->code + SONY_CMS, s->data + SONY_CMS, SONY_LENGTH);
    memory_region_set_readonly(code, true);
}

static void vaio_class_init(MachineClass *mc)
{
    mc->desc = "Sony C1MSX CMS install and seeded x86 interpreter experiment";
    mc->default_cpu_type = TYPE_TM5_CPU;
    mc->init = vaio_init;
    mc->max_cpus = 1;
    mc->no_floppy = true;
    mc->no_cdrom = true;
    mc->no_parallel = true;
    mc->no_serial = true;
}

DEFINE_MACHINE("vaio-c1msx", vaio_class_init)
