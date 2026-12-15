/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef HW_VAIO_EC_H
#define HW_VAIO_EC_H

#include "hw/input/i8042.h"
#include "system/address-spaces.h"

typedef struct VaioKbd {
    MemoryRegion port, alias[2];
    ISAKBDState *kbd;
    bool command;
    uint8_t data[8];
    unsigned left;
} VaioKbd;

static uint64_t vaio_ec_read(void *opaque, hwaddr addr, unsigned size)
{
    VaioKbd *ec = opaque;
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
    VaioKbd *ec = opaque;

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

static inline void vaio_keyboard_init(MachineState *machine, ISAKBDState *kbd)
{
    VaioKbd *ec = g_new0(VaioKbd, 1);
    ec->kbd = kbd;
    memory_region_init_io(&ec->port, OBJECT(machine), &vaio_ec_ops, ec, "vaio.ec", 5);
    for (unsigned i = 0; i < 2; i++) {
        MemoryRegion *port = &ec->alias[i];
        memory_region_init_alias(port, OBJECT(machine), "vaio.ec-port",
                                 &ec->port, 4 * i, 1);
        memory_region_add_subregion_overlap(get_system_io(), 0x60 + 4 * i, port, 5);
    }
}
#endif
