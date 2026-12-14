/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Strict, single-CPU bundle test machine. No peripherals or flash access. */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "hw/core/boards.h"
#include "system/address-spaces.h"
#include "target/tm5/cpu.h"

#define HEADER 296

static void test_init(MachineState *ms)
{
    const char *filename = ms->kernel_filename;
    g_autofree uint8_t *image = NULL;
    gsize length = 0;
    uint32_t code_len;
    CPUTM5State *s;
    MemoryRegion *code;
    uint8_t *buf;
    int i;

    if (!filename || !g_file_get_contents(filename, (char **)&image, &length,
                                          NULL) ||
        length < HEADER || memcmp(image, "TM5T", 4)) {
        error_report("tm5-test requires a TM5T fixture via -kernel");
        exit(EXIT_FAILURE);
    }
    s = cpu_env(cpu_create(ms->cpu_type));
    s->start = ldl_le_p(image + 4);
    code_len = ldl_le_p(image + 8);
    s->pc = ldl_le_p(image + 12);
    s->stop = ldl_le_p(image + 16);
    s->budget = ldl_le_p(image + 20);
    s->rom_base = ldl_le_p(image + 24);
    s->rom_len = ldl_le_p(image + 28);
    s->data_base = ldl_le_p(image + 32);
    s->data_len = ldl_le_p(image + 36);
    s->initialized = ldq_le_p(image + 40);
    if (s->start >= TM5_LIMIT || !code_len ||
        code_len > TM5_LIMIT - s->start ||
        s->rom_len > TM5_LIMIT || s->data_len > TM5_LIMIT ||
        (uint64_t)s->rom_base + s->rom_len > (1ULL << 32) ||
        (uint64_t)s->data_base + s->data_len > (1ULL << 32) ||
        s->pc < s->start || s->pc >= s->start + code_len ||
        ((s->start | code_len | s->pc | s->stop) & 7) ||
        ((s->rom_base | s->rom_len | s->data_base | s->data_len) & 3) ||
        !s->budget || s->budget > 1000000 || s->initialized >> 62 ||
        length != HEADER + code_len + s->rom_len + s->data_len) {
        error_report("invalid TM5T bounds or size");
        exit(EXIT_FAILURE);
    }
    s->end = s->start + code_len;
    for (i = 0; i < 62; i++) {
        s->r[i] = ldl_le_p(image + 48 + 4 * i);
    }
    code = g_new0(MemoryRegion, 1);
    memory_region_init_ram(code, NULL, "tm5.code", TM5_LIMIT,
                           &error_fatal);
    memory_region_add_subregion(get_system_memory(), 0, code);
    buf = memory_region_get_ram_ptr(code);
    memcpy(buf + s->start, image + HEADER, code_len);
    memory_region_set_readonly(code, true);
    s->rom = g_memdup2(image + HEADER + code_len, s->rom_len);
    s->data = g_memdup2(image + HEADER + code_len + s->rom_len, s->data_len);
}

static void test_class_init(MachineClass *mc)
{
    mc->desc = "Crusoe native bundle fixture";
    mc->default_cpu_type = TYPE_TM5_CPU;
    mc->init = test_init;
    mc->max_cpus = 1;
    mc->no_floppy = true;
    mc->no_cdrom = true;
    mc->no_parallel = true;
    mc->no_serial = true;
}

DEFINE_MACHINE("tm5-test", test_class_init)
