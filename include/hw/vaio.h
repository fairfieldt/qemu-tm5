/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef HW_VAIO_H
#define HW_VAIO_H

#include "hw/pci/pci_device.h"

/* G E09A5..E0D87 probes the first page at these two offsets. */
static const uint32_t vaio_geometry_alias[] = { 32U << 20, 128U << 20 };

/* PAB function 0, 4A..4B, captured top of guest-visible RAM. */
#define VAIO_TOM 0x0700U

/* PM 40..47. Synchronous byte protocol used by the two Sony machines. */
static inline void vaio_pm_store(uint8_t *pm, uint8_t *eeprom, unsigned addr,
                                 uint64_t val, unsigned size)
{
    if (addr == 0x40) {
        pm[0x40] = 4;
    } else if (addr == 0x41 && val == 4) {
        pm[0x40] = 0x80;
    } else if (addr == 0x42) {
        /* EB297 and EB61A poll byte transactions at wire address AE/AF. */
        if ((pm[0x43] & 0xfe) == 0xae && pm[0x41] == 0x20) {
            if (pm[0x43] & 1) {
                pm[0x44] = eeprom[pm[0x47]];
            } else {
                eeprom[pm[0x47]] = pm[0x44];
            }
            pm[0x40] = 0x14;
        } else {
            pm[0x40] = 0x10;
        }
    } else {
        stn_le_p(pm + addr, size, val);
    }
}

/* PCI identification and resources from XP Pci.bin. The i386 machine
 * has a PIIX IDE function behind this profile. */
static inline void vaio_isa_reset(uint8_t *cfg)
{
    stl_le_p(cfg, 0x153310b9);
    stw_le_p(cfg + 6, 0x0200);
    stl_le_p(cfg + 8, 0x06010000);
    cfg[0x0e] = 0x80;
    stl_le_p(cfg + 0x2c, 0x80ec104d);
}

static inline void vaio_ide_reset(uint8_t *cfg)
{
    stl_le_p(cfg, 0x522910b9);
    stw_le_p(cfg + 6, 0x0280);
    stl_le_p(cfg + 8, 0x0101a0c4);
    stl_le_p(cfg + 0x2c, 0x80ec104d);
    stl_le_p(cfg + 0x20, 0x1401);
    cfg[0x3d] = 1;
    cfg[0x50] = 3;
    cfg[0x52] = 0;
    cfg[0x53] = 0x8b;
    cfg[0x58] = 2;
}

/* C1MSX XP captured 1401h at BAR4. Preserve that assignment when the
 * generic BIOS allocator clears it. Sizing probes remain functional.
 * This models the observed resource, not general ALi BAR allocation. */
static inline void vaio_ide_write(PCIDevice *dev, uint32_t addr, uint32_t val, int len)
{
    if (addr == 0x20 && len == 4 && !(val & ~0xfu)) {
        val = 0x1401;
    }
    pci_default_write_config(dev, addr, val, len);
}

/* A5EDC routes bit 6 at status 43 to the B1 software SMI. */
static inline void vaio_smi_latch(uint8_t *cfg, uint8_t *command, uint8_t value)
{
    *command = value;
    cfg[0x43] |= 0x40;
}

static inline bool vaio_pmu_w1c(unsigned r)
{
    return r == 0x42 || r == 0x43 || (r >= 0x48 && r <= 0x4b) ||
           r == 0x4d || (r >= 0x51 && r <= 0x53);
}

/* M7101 matching the early Phoenix path. */
static inline void vaio_pmu_reset(uint8_t *cfg)
{
    stl_le_p(cfg, 0x710110b9);
    stl_le_p(cfg + 8, 0);
    cfg[0x41] = 0x40;
    cfg[0xb5] = 0x0e;
    cfg[0x80] = cfg[0xd1] = 0;
    cfg[0xe0] = cfg[0xe1] = cfg[0xe2] = cfg[0xe3] = 0;
}

/* Stable bytes 10h..7fh across the two C1MSX CMOS captures. */
static const uint8_t vaio_cmos[] = {
    0x00, 0xed, 0xf0, 0x05, 0x03, 0x80, 0x02, 0x00,
    0xfc, 0x01, 0x00, 0x00, 0x46, 0x34, 0xd6, 0x47,
    0x34, 0xd6, 0x87, 0x98, 0xc0, 0xc0, 0xff, 0x9f,
    0xff, 0x01, 0x00, 0x00, 0x00, 0xa4, 0x0b, 0xe6,
    0x00, 0xfc, 0x20, 0xc4, 0x97, 0x13, 0xff, 0x07,
    0x78, 0x0b, 0x60, 0xe0, 0x0a, 0xe4, 0x07, 0x00,
    0x00, 0x18, 0x0c, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x21, 0x63, 0xfd, 0x0b, 0xf8, 0x0b, 0x00, 0x44,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x40, 0x18, 0x0c, 0x00, 0x00,
    0x00, 0xc0, 0xc3, 0x00, 0x46, 0x27, 0x80, 0x14,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0xc5, 0x3a, 0x11, 0x8e,
};

#endif
