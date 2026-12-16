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
#include "hw/char/serial-isa.h"
#include "hw/dma/i8257.h"
#include "hw/intc/i8259.h"
#include "hw/ide/pci.h"
#include "hw/ide/piix.h"
#include "hw/pci/pci_host.h"
#include "hw/rtc/mc146818rtc.h"
#include "hw/timer/i8254.h"
#include "qemu/timer.h"
#include "system/block-backend.h"
#include "system/ioport.h"
#include "system/reset.h"
#include "system/runstate.h"
#include "hw/vaio-ec.h"
#include "hw/vaio.h"
#include "hw/isa/isa.h"
#include "system/address-spaces.h"
#include "migration/register.h"
#include "migration/qemu-file-types.h"
#include "target/tm5/cpu.h"

typedef struct {
    MachineState parent_obj;
    uint32_t config[6];
    unsigned supplied;
    uint64_t bundle_limit;
    bool bundle_limit_set;
    bool send_f1;
    bool no_trace;
    bool no_strict;
    bool cold_reset;
    bool no_stock_flash_check;
    char *save_mbr;
    char *load_mbr;
} SonyMachineState;

static char *get_save_mbr(Object *obj, Error **errp)
{
    return g_strdup(((SonyMachineState *)obj)->save_mbr ?: "");
}

static void set_save_mbr(Object *obj, const char *value, Error **errp)
{
    g_free(((SonyMachineState *)obj)->save_mbr);
    ((SonyMachineState *)obj)->save_mbr = *value ? g_strdup(value) : NULL;
}

static char *get_load_mbr(Object *obj, Error **errp)
{
    return g_strdup(((SonyMachineState *)obj)->load_mbr ?: "");
}

static void set_load_mbr(Object *obj, const char *value, Error **errp)
{
    g_free(((SonyMachineState *)obj)->load_mbr);
    ((SonyMachineState *)obj)->load_mbr = *value ? g_strdup(value) : NULL;
}

static bool get_send_f1(Object *obj, Error **errp)
{
    return ((SonyMachineState *)obj)->send_f1;
}

static void set_send_f1(Object *obj, bool enable, Error **errp)
{
    ((SonyMachineState *)obj)->send_f1 = enable;
}

static bool get_trace(Object *obj, Error **errp)
{
    return !((SonyMachineState *)obj)->no_trace;
}

static void set_trace(Object *obj, bool enable, Error **errp)
{
    ((SonyMachineState *)obj)->no_trace = !enable;
}

static bool get_strict(Object *obj, Error **errp)
{
    return !((SonyMachineState *)obj)->no_strict;
}

static void set_strict(Object *obj, bool enable, Error **errp)
{
    ((SonyMachineState *)obj)->no_strict = !enable;
}

static bool get_cold_reset(Object *obj, Error **errp)
{
    return ((SonyMachineState *)obj)->cold_reset;
}

static void set_cold_reset(Object *obj, bool enable, Error **errp)
{
    ((SonyMachineState *)obj)->cold_reset = enable;
}

static bool get_stock_flash_check(Object *obj, Error **errp)
{
    return !((SonyMachineState *)obj)->no_stock_flash_check;
}

static void set_stock_flash_check(Object *obj, bool enable, Error **errp)
{
    ((SonyMachineState *)obj)->no_stock_flash_check = !enable;
}

static char *get_bundle_limit(Object *obj, Error **errp)
{
    SonyMachineState *ms = (SonyMachineState *)obj;
    uint64_t limit = ms->bundle_limit_set ? ms->bundle_limit : 1600000000ULL;
    return g_strdup_printf("%" PRIu64, limit);
}

static void set_bundle_limit(Object *obj, const char *value, Error **errp)
{
    uint64_t limit;
    if (qemu_strtou64(value, NULL, 10, &limit) < 0 || *value == '-') {
        error_setg(errp, "bundle-limit expects a non-negative 64-bit decimal count (0 = unlimited)");
        return;
    }
    ((SonyMachineState *)obj)->bundle_limit = limit;
    ((SonyMachineState *)obj)->bundle_limit_set = true;
}

static void vaio_intr(void *opaque, int line, int level)
{
    SonyTM5 *cpu = opaque;
    qatomic_set(&cpu->intr, level != 0);
    if (level && first_cpu && first_cpu->halted) {
        qemu_cpu_kick(first_cpu);
    }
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
    qemu_irq *pic;
} VaioHost;

/* The PCI master sees committed x86 RAM. Never feed a PRD through the
 * QEMU system address space, which contains the native VLIW code. */
static MemTxResult vaio_dma_read(void *opaque, hwaddr addr, uint64_t *data,
                                 unsigned size, MemTxAttrs attrs)
{
    SonyTM5 *v = opaque;
    uint64_t val = 0;

    if (!v->guest_ram || addr + size > SONY_GUEST_RAM_SIZE) {
        return MEMTX_ERROR;
    }
    if (v->strict) {
        for (unsigned i = 0; i < size; i++) {
            uint32_t a = addr + i;
            if (!(qatomic_read(&v->guest_present[a >> 2]) & (1U << (a & 3)))) {
                return MEMTX_ERROR;
            }
        }
    }
    for (unsigned i = 0; i < size; i++) {
        val |= (uint64_t)v->guest_ram[addr + i] << (8 * i);
    }
    *data = val;
    if (v->trace) {
        fprintf(stderr, "dma-read %08x %08x\n", (uint32_t)addr, (uint32_t)val);
    }
    return MEMTX_OK;
}

static MemTxResult vaio_dma_write(void *opaque, hwaddr addr, uint64_t data,
                                  unsigned size, MemTxAttrs attrs)
{
    SonyTM5 *v = opaque;

    if (!v->guest_ram || addr + size > SONY_GUEST_RAM_SIZE) {
        return MEMTX_ERROR;
    }
    for (unsigned i = 0; i < size; i++) {
        uint32_t a = addr + i;
        v->guest_ram[a] = (data >> (8 * i)) & 0xff;
        uint8_t cur = qatomic_read(&v->guest_present[a >> 2]);
        qatomic_set(&v->guest_present[a >> 2], cur | (1U << (a & 3)));
    }
    if (v->trace) {
        fprintf(stderr, "dma-write %08x %08x\n", (uint32_t)addr, (uint32_t)data);
    }
    return MEMTX_OK;
}

static const MemoryRegionOps vaio_dma_ops = {
    .read_with_attrs = vaio_dma_read,
    .write_with_attrs = vaio_dma_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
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
    static const int pirq[PCI_NUM_PINS] = { 10, 11, 9, 11 };

    host->intx[pin] = level != 0;
    if (host->pic) {
        int irq = pirq[pin & 3];
        int active = 0;
        for (int i = 0; i < PCI_NUM_PINS; i++) {
            if (pirq[i] == irq && host->intx[i]) {
                active = 1;
                break;
            }
        }
        qemu_set_irq(host->pic[irq], active);
    }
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

static PCIBus *vaio_pci_init(SonyTM5 *v, qemu_irq *pic)
{
    DeviceState *host = qdev_new("vaio-tm5-host");
    PCIBus *bus;
    PCIDevice *ide;

    sysbus_realize_and_unref(SYS_BUS_DEVICE(host), &error_fatal);
    bus = PCI_HOST_BRIDGE(host)->bus;
    v->pci_mem = &((VaioHost *)host)->as;
    VaioHost *h = (VaioHost *)host;
    h->pic = pic;
    memory_region_init_io(&h->dma, OBJECT(host), &vaio_dma_ops, v, "vaio.x86-dma",
                          SONY_GUEST_RAM_SIZE);
    address_space_init(&h->dma_as, &h->dma, "vaio.x86-dma");
    pci_setup_iommu(bus, &vaio_dma_bus, h);
    pci_create_simple(bus, PCI_DEVFN(0x0c, 0), "VGA");
    ide = pci_create_simple(bus, PCI_DEVFN(0x10, 0), TYPE_PIIX3_IDE);
    pci_ide_create_devs(ide);
    ide->config_write = vaio_ide_write;
    qemu_register_reset(vaio_storage_reset, ide);
    return bus;
}

typedef struct {
    MemoryRegion pm_io;
    MemoryRegion smi_io;
    MemoryRegion port61_io;
    MemoryRegion a20_io;
    SonyTM5 *sony;
    PITCommonState *pit;
    uint8_t port61;
    uint8_t refresh;
    uint8_t a20;
} VaioPlatformIO;

static uint64_t vaio_tm5_pm_read(void *opaque, hwaddr addr, unsigned size)
{
    VaioPlatformIO *p = opaque;
    SonyTM5 *v = p->sony;

    if (addr >= 8 && addr <= 11) {
        uint32_t timer = muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                                  3579545, NANOSECONDS_PER_SECOND);
        return (timer & 0xffffff) >> (8 * (addr - 8));
    }
    return ldn_le_p(v->pm + addr, size);
}

static void vaio_tm5_pm_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    VaioPlatformIO *p = opaque;
    SonyTM5 *v = p->sony;

    vaio_pm_store(v->pm, v->eeprom, addr, val, size);
}

static const MemoryRegionOps vaio_tm5_pm_ops = {
    .read = vaio_tm5_pm_read,
    .write = vaio_tm5_pm_write,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static uint64_t vaio_tm5_smi_read(void *opaque, hwaddr addr, unsigned size)
{
    return ((VaioPlatformIO *)opaque)->sony->smi_command;
}

static void vaio_tm5_smi_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    SonyTM5 *v = ((VaioPlatformIO *)opaque)->sony;
    vaio_smi_latch(v->pmu, &v->smi_command, val);
    v->smi = true;
}

static const MemoryRegionOps vaio_tm5_smi_ops = {
    .read = vaio_tm5_smi_read,
    .write = vaio_tm5_smi_write,
    .valid = { .min_access_size = 1, .max_access_size = 1 },
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static uint64_t vaio_tm5_port61_read(void *opaque, hwaddr addr, unsigned size)
{
    VaioPlatformIO *p = opaque;
    PITChannelInfo info = { 0 };

    if (p->pit) {
        pit_get_channel_info(p->pit, 2, &info);
    }
    p->refresh ^= 0x10;
    return (p->port61 & 0x0f) | p->refresh | (info.out ? 0x20 : 0);
}

static void vaio_tm5_port61_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    VaioPlatformIO *p = opaque;
    p->port61 = val & 0x0f;
    if (p->pit) {
        pit_set_gate(p->pit, 2, val & 1);
    }
}

static const MemoryRegionOps vaio_tm5_port61_ops = {
    .read = vaio_tm5_port61_read,
    .write = vaio_tm5_port61_write,
    .valid = { .min_access_size = 1, .max_access_size = 1 },
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static uint64_t vaio_tm5_a20_read(void *opaque, hwaddr addr, unsigned size)
{
    return ((VaioPlatformIO *)opaque)->a20;
}

static void vaio_tm5_a20_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    VaioPlatformIO *p = opaque;
    if ((val & 1) && !(p->a20 & 1)) {
        qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
    }
    p->a20 = val & 2;
}

typedef struct {
    CPUTM5State *env;
    VaioPlatformIO *pio;
} VaioTM5SaveCtx;

static void vaio_tm5_save_state(QEMUFile *f, void *opaque)
{
    VaioTM5SaveCtx *ctx = opaque;
    tm5_save_vmstate(f, ctx->env);
    qemu_put_byte(f, ctx->pio ? ctx->pio->port61 : 0);
    qemu_put_byte(f, ctx->pio ? ctx->pio->refresh : 0);
    qemu_put_byte(f, ctx->pio ? ctx->pio->a20 : 0);
}

static int vaio_tm5_load_state(QEMUFile *f, void *opaque, int version_id)
{
    VaioTM5SaveCtx *ctx = opaque;
    int rc = tm5_load_vmstate(f, ctx->env);
    if (rc < 0) {
        return rc;
    }
    uint8_t p61 = qemu_get_byte(f);
    uint8_t ref = qemu_get_byte(f);
    uint8_t a20 = qemu_get_byte(f);
    if (ctx->pio) {
        ctx->pio->port61 = p61;
        ctx->pio->refresh = ref;
        ctx->pio->a20 = a20;
    }
    return 0;
}

static const SaveVMHandlers vaio_tm5_savevm = {
    .save_state = vaio_tm5_save_state,
    .load_state = vaio_tm5_load_state,
};

static const MemoryRegionOps vaio_tm5_a20_ops = {
    .read = vaio_tm5_a20_read,
    .write = vaio_tm5_a20_write,
    .valid = { .min_access_size = 1, .max_access_size = 1 },
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void vaio_tm5_rtc_reset(void *opaque)
{
    MC146818RtcState *rtc = opaque;
    rtc->no_ps2_century = true;
    for (unsigned i = 0; i < sizeof(vaio_cmos); i++) {
        mc146818rtc_set_cmos_data(rtc, 0x10 + i, vaio_cmos[i]);
    }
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
    SonyMachineState *sms = (SonyMachineState *)ms;
    if (!sms->no_stock_flash_check) {
        sha = g_compute_checksum_for_data(G_CHECKSUM_SHA256, image, length);
        if (strcmp(sha, "17b19a5ec90c75675c1a6fa3cf39b91c"
                        "160acf1fd1ee91c20a010227b5d85a73")) {
            error_report("unrecognized Sony flash image");
            exit(EXIT_FAILURE);
        }
    }
    s = cpu_env(cpu_create(ms->cpu_type));
    s->sony = g_new0(SonyTM5, 1);
    s->sony->config_override = sms->supplied >= 4;
    s->sony->trace = !sms->no_trace;
    s->sony->digest = !sms->no_trace;
    s->sony->strict = !sms->no_strict;
    s->sony->guest_ram = g_malloc0(SONY_GUEST_BACKING_SIZE);
    s->sony->guest_present = g_malloc0(SONY_GUEST_BACKING_SIZE >> 2);
    memset(s->sony->guest_present + (0xa8000 >> 2), 0x0f, 4);
    memcpy(s->sony->config, native_config(sms),
           sizeof(s->sony->config));
    if (s->sony->digest) {
        s->sony->path = g_checksum_new(G_CHECKSUM_SHA256);
    }
    s->start = sms->cold_reset ? 0 : SONY_CMS;
    s->end = SONY_OEM;
    s->sony->pool_base = sms->cold_reset ? 0x2db000U : SONY_POOL_BASE;
    s->sony->pool_end = sms->cold_reset ? SONY_OEM : SONY_POOL_END;
    s->pc = sms->cold_reset ? 0x03ff0000U : 0x11add0U;
    if (sms->bundle_limit_set) {
        s->budget = sms->bundle_limit ? sms->bundle_limit : UINT64_MAX;
    } else {
        s->budget = !sms->no_trace ? 1600000000ULL : UINT64_MAX;
    }
    s->sony->send_f1 = sms->send_f1;
    s->sony->save_mbr = sms->save_mbr ? g_strdup(sms->save_mbr) : NULL;
    s->stop = UINT32_MAX;
    s->data_base = 0;
    s->data_len = 16 << 20;
    s->data = g_malloc0(s->data_len);
    s->rom_len = length;
    s->rom = g_steal_pointer(&image);
    code = g_new0(MemoryRegion, 1);
    memory_region_init_ram(code, NULL, "vaio.native", s->end, &error_fatal);
    memory_region_add_subregion(get_system_memory(), 0, code);
    s->sony->code = memory_region_get_ram_ptr(code);
    if (sms->cold_reset) {
        SonyTM5 *v = s->sony;
        v->reset_mode = true;
        v->reset_selector = 1;
        if (!v->config_override) {
            v->config[3] = 0x003e1f5aU;
        }
        s->initialized = (1ULL << 63) - 1;
        s->link = 0;
        s->link_valid = true;
        v->csr[0] = 0;
        v->csr[1] = 0;
        v->csr[8] = 0x400a;
        v->csr[35] = 0;
        v->csr[36] = 0;
        v->csr[52] = 0;
        v->csr[59] = 0;
        v->csr_valid[0] = v->csr_valid[1] = v->csr_valid[8] = true;
        v->csr_valid[35] = v->csr_valid[36] = v->csr_valid[52] = v->csr_valid[59] = true;
        v->special[12] = 0;
        v->special[54] = 6;
        v->special_valid[12] = v->special_valid[54] = true;
        v->extra[0] = 0;
        v->extra_valid[0] = true;
        v->cfg[0x03] = 0;
        v->cfg[0x3b] = 0x092266a6U;
        v->cfg[0x53] = 0;
        v->cfg[0x59] = 0xbc;
        v->cfg[0x63] = 0;
        v->cfg[0x76] = 0;
        v->cfg_valid[0x03] = v->cfg_valid[0x3b] = v->cfg_valid[0x53] = true;
        v->cfg_valid[0x59] = v->cfg_valid[0x63] = v->cfg_valid[0x76] = true;
        v->scratch_valid[0x00] = v->scratch_valid[0x01] = true;
        v->scratch_valid[0x24] = v->scratch_valid[0x39] = true;
        v->scratch_valid[0x49] = v->scratch_valid[0x57] = true;
        v->scratch_valid[0x6f] = v->scratch_valid[0x70] = true;
        for (unsigned i = 0; i < 32; i++) {
            v->wide_valid[i] = true;
        }
        v->fp_control = 0x37f;
        v->tags = g_hash_table_new(g_direct_hash, g_direct_equal);
        vaio_isa_reset(v->isa);
        vaio_pmu_reset(v->pmu);
        memcpy(v->cmos + 0x10, vaio_cmos, sizeof(vaio_cmos));
        static const uint8_t rtc[] = {
            0x48, 0, 0x15, 0, 1, 0, 3, 0x15, 0x12, 0x26, 0x26
        };
        memcpy(v->cmos, rtc, sizeof(rtc));
        v->cmos[0x0b] = 2;
        v->cmos[0x0d] = 0x80;
        memset(v->eeprom, 0xff, sizeof(v->eeprom));
        v->isa[0x60] = v->isa[0x61] = 0x80;
        v->isa[0x77] = 0x0c;
        v->isa[0x78] = 2;
        v->isa[0x70] = 0x80;
        memset(v->isa_valid, 1, sizeof(v->isa_valid));
        memset(v->pmu_valid, 1, sizeof(v->pmu_valid));
    } else {
        vaio_member(s->rom + 0x7916c, s->data + 0x46000, 0x7320);
        vaio_member(s->rom + 0xc0000, s->data + SONY_CMS, SONY_LENGTH);
        memcpy(s->sony->code + SONY_CMS, s->data + SONY_CMS, SONY_LENGTH);
    }
    memory_region_set_readonly(code, true);
    ISABus *isa = isa_bus_new(NULL, get_system_memory(), get_system_io(), &error_fatal);
    qemu_irq *i8259 = i8259_init(isa, qemu_allocate_irq(vaio_intr, s->sony, 0));
    isa_bus_register_input_irqs(isa, i8259);
    i8257_dma_init(OBJECT(ms), isa, false);
    vaio_keyboard_init(ms, I8042(isa_create_simple(isa, TYPE_I8042)));
    VaioPlatformIO *pio = NULL;
    if (!s->sony->strict) {
        pio = g_new0(VaioPlatformIO, 1);
        pio->sony = s->sony;
        ISADevice *pit = i8254_pit_init(isa, 0x40, 0, NULL);
        pio->pit = PIT_COMMON(pit);
        MC146818RtcState *rtc = mc146818_rtc_init(isa, 2000, NULL);
        vaio_tm5_rtc_reset(rtc);
        qemu_register_reset(vaio_tm5_rtc_reset, rtc);
        serial_hds_isa_init(isa, 0, MAX_ISA_SERIAL_PORTS);
        memory_region_init_io(&pio->pm_io, OBJECT(ms), &vaio_tm5_pm_ops, pio,
                              "vaio.pm", sizeof(s->sony->pm));
        memory_region_add_subregion_overlap(get_system_io(), 0x8000, &pio->pm_io, 5);
        memory_region_init_io(&pio->smi_io, OBJECT(ms), &vaio_tm5_smi_ops, pio,
                              "vaio.smi", 1);
        memory_region_add_subregion_overlap(get_system_io(), 0xb1, &pio->smi_io, 5);
        memory_region_init_io(&pio->port61_io, OBJECT(ms), &vaio_tm5_port61_ops, pio,
                              "vaio.port61", 1);
        memory_region_add_subregion_overlap(get_system_io(), 0x61, &pio->port61_io, 5);
        memory_region_init_io(&pio->a20_io, OBJECT(ms), &vaio_tm5_a20_ops, pio,
                              "vaio.a20", 1);
        memory_region_add_subregion_overlap(get_system_io(), 0x92, &pio->a20_io, 5);
    }
    s->sony->pci = vaio_pci_init(s->sony, !s->sony->strict ? i8259 : NULL);
    {
        VaioTM5SaveCtx *sctx = g_new0(VaioTM5SaveCtx, 1);
        sctx->env = s;
        sctx->pio = pio;
        register_savevm_live("vaio-tm5-state", 0, 1, &vaio_tm5_savevm, sctx);
    }
    if (sms->load_mbr) {
        FILE *fp = fopen(sms->load_mbr, "rb");
        if (!fp) {
            error_report("cannot open load-mbr snapshot: %s", sms->load_mbr);
            exit(EXIT_FAILURE);
        }
        char magic[8];
        if (fread(magic, 1, 8, fp) != 8 || memcmp(magic, "TM5S0001", 8)) {
            error_report("invalid TM5 snapshot magic");
            exit(EXIT_FAILURE);
        }
        SonyTM5 *v = s->sony;
        uint8_t *saved_code = v->code;
        uint8_t *saved_gram = v->guest_ram;
        uint8_t *saved_gpres = v->guest_present;
        GChecksum *saved_path = v->path;
        PCIBus *saved_pci = v->pci;
        AddressSpace *saved_pcimem = v->pci_mem;
        bool saved_trace = v->trace, saved_digest = v->digest, saved_strict = v->strict;
        char *saved_save = v->save_mbr;
        uint8_t *saved_data = s->data;
        uint8_t *saved_rom = s->rom;
        uint64_t saved_budget = s->budget;

        if (fread(s, sizeof(*s), 1, fp) != 1 ||
            fread(v, sizeof(*v), 1, fp) != 1) {
            error_report("truncated TM5 snapshot header");
            exit(EXIT_FAILURE);
        }
        s->data = saved_data;
        s->rom = saved_rom;
        s->sony = v;
        s->budget = saved_budget;
        v->code = saved_code;
        v->guest_ram = saved_gram;
        v->guest_present = saved_gpres;
        v->path = saved_path;
        v->pci = saved_pci;
        v->pci_mem = saved_pcimem;
        v->remap = NULL;
        v->trace = saved_trace;
        v->digest = saved_digest;
        v->strict = saved_strict;
        v->save_mbr = saved_save;
        v->mbr_saved = true;
        v->tags = g_hash_table_new(g_direct_hash, g_direct_equal);
        uint32_t ntags = 0;
        if (fread(&ntags, sizeof(ntags), 1, fp) != 1) {
            error_report("truncated TM5 snapshot tags");
            exit(EXIT_FAILURE);
        }
        for (uint32_t i = 0; i < ntags; i++) {
            uint32_t kv[2];
            if (fread(kv, sizeof(kv), 1, fp) != 1) {
                error_report("truncated TM5 snapshot tag entry");
                exit(EXIT_FAILURE);
            }
            g_hash_table_insert(v->tags, GUINT_TO_POINTER(kv[0]), GUINT_TO_POINTER(kv[1]));
        }
        if (fread(s->data, 1, s->data_len, fp) != s->data_len ||
            fread(v->code, 1, s->end, fp) != s->end ||
            fread(v->guest_ram, 1, SONY_GUEST_BACKING_SIZE, fp) != SONY_GUEST_BACKING_SIZE ||
            fread(v->guest_present, 1, SONY_GUEST_BACKING_SIZE >> 2, fp) != (SONY_GUEST_BACKING_SIZE >> 2)) {
            error_report("truncated TM5 snapshot memory");
            exit(EXIT_FAILURE);
        }
        fclose(fp);
        v->mbr_post_reset = true;
        if (!v->strict) {
            v->local[0x1e] &= ~0x1000U;
        }
        /* Load current disk's MBR sector 0 into 0x7c00 so any disk works with one snapshot. */
        DriveInfo *dinfo = drive_get(IF_IDE, 0, 0);
        if (dinfo) {
            BlockBackend *blk = blk_by_legacy_dinfo(dinfo);
            if (blk && blk_pread(blk, 0, 512, v->guest_ram + 0x7c00, 0) >= 0) {
                memset(v->guest_present + (0x7c00 >> 2), 0x0f, 128);
            }
        }
        fprintf(stderr, "Loaded TM5 MBR snapshot %s (pc=%08x bundles=%" PRIu64 ")\n",
                sms->load_mbr, s->pc, s->steps);
    }
}

static void vaio_class_init(MachineClass *mc)
{
    mc->desc = "Sony C1MSX CMS install and seeded x86 interpreter experiment";
    mc->default_cpu_type = TYPE_TM5_CPU;
    mc->init = vaio_init;
    mc->max_cpus = 1;
    mc->block_default_type = IF_IDE;
    mc->no_floppy = true;
    mc->no_cdrom = false;
    mc->no_parallel = true;
    object_class_property_add_str(OBJECT_CLASS(mc), "native-config",
                                  get_native_config, set_native_config);
    object_class_property_add_str(OBJECT_CLASS(mc), "bundle-limit",
                                  get_bundle_limit, set_bundle_limit);
    object_class_property_add_bool(OBJECT_CLASS(mc), "send-f1",
                                   get_send_f1, set_send_f1);
    object_class_property_add_bool(OBJECT_CLASS(mc), "trace",
                                   get_trace, set_trace);
    object_class_property_add_bool(OBJECT_CLASS(mc), "strict",
                                   get_strict, set_strict);
    object_class_property_add_bool(OBJECT_CLASS(mc), "cold-reset",
                                   get_cold_reset, set_cold_reset);
    object_class_property_add_bool(OBJECT_CLASS(mc), "stock-flash-check",
                                   get_stock_flash_check, set_stock_flash_check);
    object_class_property_add_str(OBJECT_CLASS(mc), "save-mbr",
                                  get_save_mbr, set_save_mbr);
    object_class_property_add_str(OBJECT_CLASS(mc), "load-mbr",
                                  get_load_mbr, set_load_mbr);
}

DEFINE_MACHINE_EXTENDED("vaio-c1msx", MACHINE, SonyMachineState,
                        vaio_class_init, false, NULL)
