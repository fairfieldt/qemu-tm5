/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Offline Sony TM5800 experiments. Only the known four-bank capture. */
#include "qemu/osdep.h"
#include <zlib.h>
#include "qemu/bswap.h"
#include "qemu/cutils.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "hw/core/boards.h"
#include "hw/core/irq.h"
#include "hw/dma/i8257.h"
#include "hw/intc/i8259.h"
#include "hw/ide/pci.h"
#include "hw/ide/piix.h"
#include "hw/pci/pci_host.h"
#include "system/reset.h"
#include "hw/vaio-ec.h"
#include "hw/vaio.h"
#include "hw/isa/isa.h"
#include "system/address-spaces.h"
#include "target/tm5/cpu.h"

typedef struct {
    MachineState parent_obj;
    uint32_t config[6];
    unsigned supplied;
    uint32_t bundle_limit;
    bool send_f1;
} SonyMachineState;

static bool get_send_f1(Object *obj, Error **errp)
{
    return ((SonyMachineState *)obj)->send_f1;
}

static void set_send_f1(Object *obj, bool enable, Error **errp)
{
    ((SonyMachineState *)obj)->send_f1 = enable;
}

static char *get_bundle_limit(Object *obj, Error **errp)
{
    uint32_t limit = ((SonyMachineState *)obj)->bundle_limit;
    return g_strdup_printf("%u", limit ? limit : 1600000000U);
}

static void set_bundle_limit(Object *obj, const char *value, Error **errp)
{
    uint32_t limit;
    if (qemu_strtoui(value, NULL, 10, &limit) < 0 || !limit || *value == '-') {
        error_setg(errp, "bundle-limit expects a positive 32-bit decimal count");
        return;
    }
    ((SonyMachineState *)obj)->bundle_limit = limit;
}

static void vaio_intr(void *opaque, int line, int level)
{
    SonyTM5 *cpu = opaque;
    qatomic_set(&cpu->intr, level != 0);
}

/* This is the external bus. The recovered CMS implements the integrated
 * Transmeta functions internally. Native instruction memory, including
 * the generated block pool, must stay outside the PCI address space. */
typedef struct {
    PCIHostState parent;
    MemoryRegion memory;
    AddressSpace as;
    MemoryRegion dma;
    AddressSpace dma_as;
    bool intx[PCI_NUM_PINS];
} VaioHost;

/* The PCI master sees committed x86 RAM. Never feed a PRD through the
 * QEMU system address space, which contains the native VLIW code. */
static MemTxResult vaio_dma_read(void *opaque, hwaddr addr, uint64_t *data,
                                 unsigned size, MemTxAttrs attrs)
{
    SonyTM5 *v = opaque;
    gpointer word;
    uint32_t key = 0x80000000U | addr;
    QEMU_LOCK_GUARD(&v->guest_lock);

    if (!v->guest_words || !g_hash_table_lookup_extended(v->guest_words,
        GUINT_TO_POINTER(key), NULL, &word) ||
        g_hash_table_contains(v->guest_words, GUINT_TO_POINTER(key + 1))) {
        return MEMTX_ERROR;
    }
    *data = GPOINTER_TO_UINT(word);
    fprintf(stderr, "dma-read %08x %08x\n", (uint32_t)addr, (uint32_t)*data);
    return MEMTX_OK;
}

static MemTxResult vaio_dma_write(void *opaque, hwaddr addr, uint64_t data,
                                  unsigned size, MemTxAttrs attrs)
{
    SonyTM5 *v = opaque;
    uint32_t key = 0x80000000U | addr;
    QEMU_LOCK_GUARD(&v->guest_lock);

    if (!v->guest_words) {
        return MEMTX_ERROR;
    }
    g_hash_table_insert(v->guest_words, GUINT_TO_POINTER(key), GUINT_TO_POINTER(data));
    g_hash_table_remove(v->guest_words, GUINT_TO_POINTER(key + 1));
    fprintf(stderr, "dma-write %08x %08x\n", (uint32_t)addr, (uint32_t)data);
    return MEMTX_OK;
}

static const MemoryRegionOps vaio_dma_ops = {
    .read_with_attrs = vaio_dma_read,
    .write_with_attrs = vaio_dma_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static AddressSpace *vaio_dma_address_space(PCIBus *bus, void *opaque, int devfn)
{
    VaioHost *host = opaque;
    return &host->dma_as;
}

static const PCIIOMMUOps vaio_dma_bus = {
    .get_address_space = vaio_dma_address_space,
};

static int vaio_map_irq(PCIDevice *dev, int pin)
{
    return pin;
}

static void vaio_intx(void *opaque, int pin, int level)
{
    VaioHost *host = opaque;
    host->intx[pin] = level != 0;
}

static void vaio_host_realize(DeviceState *dev, Error **errp)
{
    VaioHost *host = (VaioHost *)dev;
    memory_region_init(&host->memory, OBJECT(host), "vaio.pci", 1ULL << 32);
    address_space_init(&host->as, &host->memory, "vaio.pci");
    host->parent.bus = pci_register_root_bus(dev, "pci.0", vaio_intx, vaio_map_irq,
                                            host, &host->memory, get_system_io(),
                                            0, PCI_NUM_PINS, TYPE_PCI_BUS);
}

static void vaio_host_class_init(ObjectClass *oc, const void *data)
{
    DEVICE_CLASS(oc)->realize = vaio_host_realize;
    DEVICE_CLASS(oc)->user_creatable = false;
}

static const TypeInfo vaio_pci_types[] = {
    {
        .name = "vaio-tm5-host",
        .parent = TYPE_PCI_HOST_BRIDGE,
        .instance_size = sizeof(VaioHost),
        .class_init = vaio_host_class_init,
    }
};
DEFINE_TYPES(vaio_pci_types)

static void vaio_storage_reset(void *opaque)
{
    PCIDevice *ide = opaque;
    vaio_ide_reset(ide->config);
}

static PCIBus *vaio_pci_init(SonyTM5 *v)
{
    DeviceState *host = qdev_new("vaio-tm5-host");
    PCIBus *bus;
    PCIDevice *ide;

    sysbus_realize_and_unref(SYS_BUS_DEVICE(host), &error_fatal);
    bus = PCI_HOST_BRIDGE(host)->bus;
    v->pci_mem = &((VaioHost *)host)->as;
    VaioHost *h = (VaioHost *)host;
    qemu_mutex_init(&v->guest_lock);
    memory_region_init_io(&h->dma, OBJECT(host), &vaio_dma_ops, v, "vaio.x86-dma", 0xa0000);
    address_space_init(&h->dma_as, &h->dma, "vaio.x86-dma");
    pci_setup_iommu(bus, &vaio_dma_bus, h);
    pci_create_simple(bus, PCI_DEVFN(0x0c, 0), "VGA");
    ide = pci_create_simple(bus, PCI_DEVFN(0x10, 0), TYPE_PIIX3_IDE);
    pci_ide_create_devs(ide);
    ide->config_write = vaio_ide_write;
    qemu_register_reset(vaio_storage_reset, ide);
    return bus;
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
    s->sony->config_override = ((SonyMachineState *)ms)->supplied >= 4;
    memcpy(s->sony->config, native_config((SonyMachineState *)ms),
           sizeof(s->sony->config));
    s->sony->path = g_checksum_new(G_CHECKSUM_SHA256);
    s->start = SONY_CMS;
    s->end = SONY_OEM;
    s->sony->pool_base = SONY_POOL_BASE;
    s->sony->pool_end = SONY_POOL_END;
    s->pc = 0x11add0;
    s->budget = ((SonyMachineState *)ms)->bundle_limit;
    if (!s->budget) {
        s->budget = 1600000000;
    }
    s->sony->send_f1 = ((SonyMachineState *)ms)->send_f1;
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
    isa_bus_register_input_irqs(isa, i8259_init(isa, qemu_allocate_irq(vaio_intr, s->sony, 0)));
    i8257_dma_init(OBJECT(ms), isa, false);
    vaio_keyboard_init(ms, I8042(isa_create_simple(isa, TYPE_I8042)));
    s->sony->pci = vaio_pci_init(s->sony);
}

static void vaio_class_init(MachineClass *mc)
{
    mc->desc = "Sony C1MSX CMS install and seeded x86 interpreter experiment";
    mc->default_cpu_type = TYPE_TM5_CPU;
    mc->init = vaio_init;
    mc->max_cpus = 1;
    mc->block_default_type = IF_IDE;
    mc->no_floppy = true;
    mc->no_cdrom = true;
    mc->no_parallel = true;
    mc->no_serial = true;
    object_class_property_add_str(OBJECT_CLASS(mc), "native-config",
                                  get_native_config, set_native_config);
    object_class_property_add_str(OBJECT_CLASS(mc), "bundle-limit",
                                  get_bundle_limit, set_bundle_limit);
    object_class_property_add_bool(OBJECT_CLASS(mc), "send-f1",
                                   get_send_f1, set_send_f1);
}

DEFINE_MACHINE_EXTENDED("vaio-c1msx", MACHINE, SonyMachineState,
                        vaio_class_init, false, NULL)
