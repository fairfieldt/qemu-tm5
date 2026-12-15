/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Offline Sony TM5800 experiments. Only the known four-bank capture. */
#include "qemu/osdep.h"
#include <zlib.h>
#include "qemu/bswap.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "hw/core/boards.h"
#include "hw/core/irq.h"
#include "hw/dma/i8257.h"
#include "hw/intc/i8259.h"
#include "hw/vaio-ec.h"
#include "hw/vaio.h"
#include "hw/isa/isa.h"
#include "system/address-spaces.h"
#include "target/tm5/cpu.h"

typedef struct {
    MachineState parent_obj;
    uint32_t config[6];
    unsigned supplied;
    bool intr;
} SonyMachineState;

static void vaio_intr(void *opaque, int line, int level)
{
    SonyMachineState *ms = opaque;
    ms->intr = level != 0;
}

/* Post-setup fixture inferred from LongRun and PCI, not reset defaults. */
static const uint32_t *native_config(SonyMachineState *ms)
{
    static const uint32_t high[6] = { 0x40190188, 0x000e0000, 0x04381ad6 };
    return ms->supplied ? ms->config : high;
}

static char *get_native_config(Object *obj, Error **errp)
{
    const uint32_t *p = native_config((SonyMachineState *)obj);
    if (((SonyMachineState *)obj)->supplied == 6) {
        return g_strdup_printf("%08x:%08x:%08x:%08x:%08x:%08x",
                               p[0], p[1], p[2], p[3], p[4], p[5]);
    }
    if (((SonyMachineState *)obj)->supplied == 4) {
        return g_strdup_printf("%08x:%08x:%08x:%08x", p[0], p[1], p[2], p[3]);
    }
    return g_strdup_printf("%08x:%08x:%08x", p[0], p[1], p[2]);
}

static void set_native_config(Object *obj, const char *value, Error **errp)
{
    SonyMachineState *ms = (SonyMachineState *)obj;
    uint32_t config[6] = { 0 };
    size_t len = strlen(value);

    if ((len != 26 && len != 35 && len != 53) || value[8] != ':' || value[17] != ':' ||
        (len >= 35 && value[26] != ':') || (len == 53 && (value[35] != ':' || value[44] != ':'))) {
        error_setg(errp, "native-config expects 045c:047c:049c[:04bc[:043c:041c]]");
        return;
    }
    for (unsigned i = 0; i < (len + 1) / 9; i++) {
        for (unsigned j = 0; j < 8; j++) {
            int digit = g_ascii_xdigit_value(value[i * 9 + j]);
            if (digit < 0) {
                error_setg(errp, "native-config expects eight hex digits per word");
                return;
            }
            config[i] = (config[i] << 4) | digit;
        }
    }
    memcpy(ms->config, config, sizeof(config));
    ms->supplied = (len + 1) / 9;
}

static void vaio_member(uint8_t *rom, uint8_t *out, unsigned len)
{
    z_stream z = { 0 };
    int ret;

    z.next_in = rom + ldl_le_p(rom + 8);
    z.avail_in = ldl_le_p(rom + 12) - ldl_le_p(rom + 8);
    z.next_out = out;
    z.avail_out = len;
    if (inflateInit2(&z, 31) != Z_OK) {
        error_report("cannot initialize image decompressor");
        exit(EXIT_FAILURE);
    }
    ret = inflate(&z, Z_FINISH);
    inflateEnd(&z);
    if (ret != Z_STREAM_END || z.total_out != len) {
        error_report("invalid Sony gzip member");
        exit(EXIT_FAILURE);
    }
}

static void vaio_init(MachineState *ms)
{
    g_autofree char *sha = NULL;
    g_autofree uint8_t *image = NULL;
    gsize length;
    CPUTM5State *s;
    MemoryRegion *code;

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
    vaio_ide_reset(s->sony->ide);
    s->sony->config_override = ((SonyMachineState *)ms)->supplied >= 4;
    memcpy(s->sony->config, native_config((SonyMachineState *)ms),
           sizeof(s->sony->config));
    s->sony->path = g_checksum_new(G_CHECKSUM_SHA256);
    s->start = SONY_CMS;
    s->end = SONY_OEM;
    s->sony->pool_base = SONY_POOL_BASE;
    s->sony->pool_end = SONY_POOL_END;
    s->pc = 0x11add0;
    s->budget = 180000000;
    s->stop = UINT32_MAX;
    s->data_base = 0;
    s->data_len = 16 << 20;
    s->data = g_malloc0(s->data_len);
    s->rom_len = length;
    s->rom = g_steal_pointer(&image);
    vaio_member(s->rom + 0x7916c, s->data + 0x46000, 0x7320);
    vaio_member(s->rom + 0xc0000, s->data + SONY_CMS, SONY_LENGTH);
    code = g_new0(MemoryRegion, 1);
    memory_region_init_ram(code, NULL, "vaio.native", s->end, &error_fatal);
    memory_region_add_subregion(get_system_memory(), 0, code);
    s->sony->code = memory_region_get_ram_ptr(code);
    memcpy(s->sony->code + SONY_CMS, s->data + SONY_CMS, SONY_LENGTH);
    memory_region_set_readonly(code, true);
    ISABus *isa = isa_bus_new(NULL, get_system_memory(), get_system_io(), &error_fatal);
    isa_bus_register_input_irqs(isa, i8259_init(isa, qemu_allocate_irq(vaio_intr, ms, 0)));
    i8257_dma_init(OBJECT(ms), isa, false);
    vaio_keyboard_init(ms, I8042(isa_create_simple(isa, TYPE_I8042)));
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
    object_class_property_add_str(OBJECT_CLASS(mc), "native-config",
                                  get_native_config, set_native_config);
}

DEFINE_MACHINE_EXTENDED("vaio-c1msx", MACHINE, SonyMachineState,
                        vaio_class_init, false, NULL)
