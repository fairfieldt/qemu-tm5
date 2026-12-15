/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "hw/vaio.h"
#include "hw/rtc/mc146818rtc.h"
#include "system/reset.h"
#include "hw/input/i8042.h"

typedef struct VaioEC {
    MemoryRegion ports[3], alias[2];
    uint8_t pm[0x100], eeprom[256];
    ISAKBDState *kbd;
    PCIDevice *pmu;
    bool command;
    uint8_t smi_command;
    uint8_t data[16];
    unsigned left;
} VaioEC;

static uint64_t vaio_ec_read(void *opaque, hwaddr addr, unsigned size)
{
    VaioEC *ec = opaque;
    uint64_t value;

    if (addr == 0 && ec->left) {
        return ec->data[--ec->left];
    }
    memory_region_dispatch_read(&ec->kbd->io[addr >> 2], 0, &value, MO_8,
                                MEMTXATTRS_UNSPECIFIED);
    return value | (addr == 4 && ec->left ? 1 : 0);
}

static void vaio_ec_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    VaioEC *ec = opaque;

    if (addr == 4) {
        ec->command = val == 0xbe;
        if (ec->command) {
            return;
        }
    } else if (ec->command) {
        ec->command = false;
        if (val == 0x88) {
            /* BIOS 72806 reads eight bytes into the controller version field. */
            ec->left = 8;
            memset(ec->data, ' ', ec->left);
            ec->data[0] = 0;
        }
        return;
    }
    memory_region_dispatch_write(&ec->kbd->io[addr >> 2], 0, val, MO_8,
                                 MEMTXATTRS_UNSPECIFIED);
}

static const MemoryRegionOps vaio_ec_ops = {
    .read = vaio_ec_read, .write = vaio_ec_write,
    .valid = { .min_access_size = 1, .max_access_size = 1 },
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void vaio_smi(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    VaioEC *ec = opaque;

    /* The table at A5EDC maps bit 6 of status 43 to the software SMI. */
    ec->smi_command = val;
    ec->pmu->config[0x43] |= 0x40;
    pc_acpi_smi_interrupt(first_cpu, 0, 1);
}

static uint64_t vaio_smi_read(void *opaque, hwaddr addr, unsigned size)
{
    return ((VaioEC *)opaque)->smi_command;
}

static const MemoryRegionOps vaio_smi_ops = {
    .read = vaio_smi_read, .write = vaio_smi,
    .valid = { .min_access_size = 1, .max_access_size = 1 },
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static uint64_t vaio_pm_read(void *opaque, hwaddr addr, unsigned size)
{
    VaioEC *ec = opaque;

    if (addr >= 8 && addr <= 11) {
        uint32_t timer = muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                                 3579545, NANOSECONDS_PER_SECOND);
        return (timer & 0xffffff) >> (8 * (addr - 8));
    }
    return ldn_le_p(ec->pm + addr, size);
}

static void vaio_pm_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    VaioEC *ec = opaque;
    uint8_t *pm = ec->pm;

    if (addr == 0x40) {
        pm[0x40] = 4;
    } else if (addr == 0x41 && val == 4) {
        pm[0x40] = 0x80;
    } else if (addr == 0x42) {
        /* EB297 and EB61A poll byte transactions at wire address AE/AF. */
        if ((pm[0x43] & 0xfe) == 0xae && pm[0x41] == 0x20) {
            if (pm[0x43] & 1) {
                pm[0x44] = ec->eeprom[pm[0x47]];
            } else {
                ec->eeprom[pm[0x47]] = pm[0x44];
            }
            pm[0x40] = 0x14;
        } else {
            pm[0x40] = 0x10;
        }
    } else {
        stn_le_p(pm + addr, size, val);
    }
}

static const MemoryRegionOps vaio_pm_ops = {
    .read = vaio_pm_read, .write = vaio_pm_write,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void vaio_ec_init(MachineState *machine)
{
    VaioEC *ec = g_new0(VaioEC, 1);

    /* The firmware has a first-boot initialization path for erased cells. */
    memset(ec->eeprom, 0xff, sizeof(ec->eeprom));
    memory_region_init_io(&ec->ports[2], OBJECT(machine), &vaio_pm_ops, ec,
                          "vaio.pm", sizeof(ec->pm));
    memory_region_add_subregion_overlap(get_system_io(), 0x8000, &ec->ports[2], 5);
    ec->pmu = pci_find_device(PC_MACHINE(machine)->pcibus, 0, PCI_DEVFN(0x11, 0));
    memory_region_init_io(&ec->ports[1], OBJECT(machine), &vaio_smi_ops, ec,
                          "vaio.smi", 1);
    memory_region_add_subregion_overlap(get_system_io(), 0xb1, &ec->ports[1], 5);
    ec->kbd = I8042(object_resolve_path_type("", TYPE_I8042, NULL));
    memory_region_init_io(ec->ports, OBJECT(machine), &vaio_ec_ops, ec, "vaio.ec", 5);
    for (unsigned i = 0; i < 2; i++) {
        MemoryRegion *port = &ec->alias[i];
        memory_region_init_alias(port, OBJECT(machine), "vaio.ec-port",
                                 ec->ports, 4 * i, 1);
        memory_region_add_subregion_overlap(get_system_io(), 0x60 + 4 * i, port, 5);
    }
}

#define TYPE_VAIO_PCI "vaio-config"

typedef struct VaioPCI {
    PCIDevice parent_obj;
    MemoryRegion probe[2];
} VaioPCI;

static void vaio_pci_class(ObjectClass *oc, const void *data)
{
    PCIDeviceClass *dc = PCI_DEVICE_CLASS(oc);

    dc->vendor_id = 0x1279;
    dc->device_id = 0x0396;
    dc->class_id = PCI_CLASS_MEMORY_RAM;
    dc->subsystem_vendor_id = 0x104d;
    dc->subsystem_id = 0x80ec;
    DEVICE_CLASS(oc)->user_creatable = false;
}

static const TypeInfo vaio_pci_info = {
    .name = TYPE_VAIO_PCI,
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(VaioPCI),
    .class_init = vaio_pci_class,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { },
    },
};

static void vaio_register_pci(void)
{
    type_register_static(&vaio_pci_info);
}
type_init(vaio_register_pci)

static void vaio_reset(void *opaque)
{
    PCMachineState *pc = opaque;
    PCIDevice *host = pci_find_device(pc->pcibus, 0, PCI_DEVFN(0, 0));
    PCIDevice *isa = pci_find_device(pc->pcibus, 0, PCI_DEVFN(7, 0));
    PCIDevice *ide = pci_find_device(pc->pcibus, 0, PCI_DEVFN(0x10, 0));
    PCIDevice *pmu = pci_find_device(pc->pcibus, 0, PCI_DEVFN(0x11, 0));
    MC146818RtcState *rtc = MC146818_RTC(X86_MACHINE(pc)->rtc);

    /* The boot table reads configuration from 37h, distinct from 32h. */
    rtc->no_ps2_century = true;
    pci_set_word(host->config, 0x1279);
    pci_set_word(host->config + 2, 0x0395);
    host->config[PCI_HEADER_TYPE] |= PCI_HEADER_TYPE_MULTI_FUNCTION;
    host->config[0xa1] = 6;
    host->config[0x4b] = 7;
    host->config[0x4d] = 1;
    host->config[0x4e] = 0x10;
    host->config[0x4f] = 4;
    pci_set_word(host->config + 0x2c, 0x104d);
    pci_set_word(host->config + 0x2e, 0x80ec);
    pci_set_word(isa->config, 0x10b9);
    pci_set_word(isa->config + 2, 0x1533);
    pci_set_word(isa->config + 0x2c, 0x104d);
    pci_set_word(isa->config + 0x2e, 0x80ec);
    pci_set_word(ide->config, 0x10b9);
    pci_set_word(ide->config + 2, 0x5229);
    pci_set_word(ide->config + 8, 0xa0c4);
    pci_set_word(ide->config + 0x2c, 0x104d);
    pci_set_word(ide->config + 0x2e, 0x80ec);
    pci_set_long(ide->config + 0x20, 0x1401);
    ide->config[PCI_INTERRUPT_PIN] = 1;
    ide->config[0x50] = 3;
    ide->config[0x52] = 0;
    ide->config[0x53] = 0x8b;
    ide->config[0x58] = 2;
    pmu->config[0xb5] = 0x0e;
    pmu->config[0x41] = 0x40;
    for (unsigned i = 0; i < sizeof(vaio_cmos); i++) {
        mc146818rtc_set_cmos_data(rtc, 0x10 + i, vaio_cmos[i]);
    }
}

/* C1MSX XP captured 1401h at BAR4. Preserve that assignment when the
 * generic BIOS allocator clears it. Sizing probes remain functional.
 * This models the observed resource, not general ALi BAR allocation. */
static void vaio_ide_write(PCIDevice *dev, uint32_t addr, uint32_t val, int len)
{
    if (addr == 0x20 && len == 4 && !(val & ~0xfu)) {
        val = 0x1401;
    }
    pci_default_write_config(dev, addr, val, len);
}

static void vaio_mem_write(PCIDevice *dev, uint32_t addr, uint32_t val, int len)
{
    VaioPCI *mem = (VaioPCI *)dev;

    pci_default_write_config(dev, addr, val, len);
    if (addr <= 0x41 && addr + len > 0x41) {
        /* E09A5..E09FC probe row/column aliases before enabling normal DRAM. */
        bool probing = addr == 0x41 && len == 1 && val == 5;
        for (unsigned i = 0; i < ARRAY_SIZE(mem->probe); i++) {
            memory_region_set_enabled(&mem->probe[i], probing);
        }
    }
}

static void vaio_pc_init(MachineState *machine)
{
    PCMachineState *pc = PC_MACHINE(machine);
    PCIDevice *host, *mem;

    if (machine->ram_size != 112 * MiB || !pc->i8042_enabled) {
        error_report("vaio-c1msx requires 112 MiB visible RAM and i8042");
        exit(1);
    }
    pc_i440fx_init(machine);
    mem = pci_create_simple(pc->pcibus, PCI_DEVFN(0x11, 0), TYPE_VAIO_PCI);
    pci_set_word(mem->config, 0x10b9);
    pci_set_word(mem->config + 2, 0x7101);
    pci_set_word(mem->config + PCI_CLASS_DEVICE, 0);
    for (int r = 0x42; r <= 0x53; r++) {
        if (r == 0x42 || r == 0x43 || (r >= 0x48 && r <= 0x4b) ||
            r == 0x4d || r >= 0x51) {
            mem->w1cmask[r] = 0xff;
            mem->wmask[r] = 0;
        }
    }
    vaio_ec_init(machine);
    host = pci_find_device(pc->pcibus, 0, 0);
    host->cap_present |= QEMU_PCI_CAP_MULTIFUNCTION;
    for (int func = 1; func < 3; func++) {
        mem = pci_create_simple_multifunction(pc->pcibus, PCI_DEVFN(0, func),
                                              TYPE_VAIO_PCI);
        pci_set_word(mem->config + 2, 0x0395 + func);
        memset(mem->wmask + 0x40, 0xff, 0xc0);
        if (func == 1) {
            VaioPCI *v = (VaioPCI *)mem;

            mem->config_write = vaio_mem_write;
            for (unsigned i = 0; i < 2; i++) {
                memory_region_init_alias(&v->probe[i], OBJECT(mem), "vaio.geometry",
                                         machine->ram, 0, 4096);
                memory_region_set_enabled(&v->probe[i], false);
                memory_region_add_subregion_overlap(get_system_memory(),
                    (32 * MiB) << (2 * i), &v->probe[i], 3);
            }
        }
    }
    qemu_register_reset(vaio_reset, pc);
    pci_find_device(pc->pcibus, 0, PCI_DEVFN(0x10, 0))->config_write =
        vaio_ide_write;
}

static void vaio_options(MachineClass *mc)
{
    pc_i440fx_machine_options(mc);
    mc->desc = "Sony VAIO C1MSX experimental Phoenix platform (x86)";
    mc->default_ram_size = 112 * MiB;
    mc->max_cpus = 1;
    mc->default_cpu_type = X86_CPU_TYPE_NAME("pentium3");
}

DEFINE_PC_MACHINE(vaio, "vaio-c1msx", vaio_pc_init, vaio_options);
