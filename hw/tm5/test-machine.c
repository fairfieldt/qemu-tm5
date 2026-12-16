/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Strict, single-CPU bundle test machine. No peripherals or flash access. */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "hw/core/boards.h"
#include "system/address-spaces.h"
#include "target/tm5/cpu.h"
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>

#define HEADER 296
#define DAEMON_MAX_BLOCKS 16384
#define DAEMON_MAX_CODE   (1U << 20)

#define TYPE_TM5_TEST_MACHINE MACHINE_TYPE_NAME("tm5-test")
OBJECT_DECLARE_SIMPLE_TYPE(TM5TestMachineState, TM5_TEST_MACHINE)

struct TM5TestMachineState {
    MachineState parent_obj;
    bool daemon;
    char *ram_file;
};

static bool read_exact(int fd, void *buf, size_t n)
{
    uint8_t *p = buf;
    while (n > 0) {
        ssize_t r = read(fd, p, n);
        if (r <= 0) {
            if (r < 0 && errno == EINTR) {
                continue;
            }
            return false;
        }
        p += r;
        n -= (size_t)r;
    }
    return true;
}

static bool write_exact(int fd, const void *buf, size_t n)
{
    const uint8_t *p = buf;
    while (n > 0) {
        ssize_t w = write(fd, p, n);
        if (w <= 0) {
            if (w < 0 && errno == EINTR) {
                continue;
            }
            return false;
        }
        p += w;
        n -= (size_t)w;
    }
    return true;
}

typedef struct {
    uint8_t *code;
    uint32_t len;
} DaemonBlock;

static G_NORETURN void run_daemon(CPUTM5State *s, const char *ram_file)
{
    DaemonBlock *blocks = g_new0(DaemonBlock, DAEMON_MAX_BLOCKS);
    uint8_t *ram_ptr = NULL;
    size_t ram_len = 0;
    int ram_fd = -1;

    if (ram_file && ram_file[0]) {
        struct stat st;
        ram_fd = open(ram_file, O_RDWR);
        if (ram_fd < 0 || fstat(ram_fd, &st) != 0 || st.st_size <= 0) {
            error_report("tm5-test daemon: cannot open ram-file '%s'", ram_file);
            exit(EXIT_FAILURE);
        }
        ram_len = (size_t)st.st_size;
        ram_ptr = mmap(NULL, ram_len, PROT_READ | PROT_WRITE, MAP_SHARED, ram_fd, 0);
        if (ram_ptr == MAP_FAILED) {
            error_report("tm5-test daemon: mmap failed for '%s'", ram_file);
            exit(EXIT_FAILURE);
        }
        s->data = ram_ptr;
        s->data_len = (uint32_t)ram_len;
    }

    for (;;) {
        uint32_t op = 0;
        if (!read_exact(STDIN_FILENO, &op, sizeof(op))) {
            break;
        }
        if (op == 1) {
            uint32_t hdr[2];
            uint32_t rc = 0;
            if (!read_exact(STDIN_FILENO, hdr, sizeof(hdr))) {
                break;
            }
            uint32_t bid = le32_to_cpu(hdr[0]);
            uint32_t clen = le32_to_cpu(hdr[1]);
            if (bid == 0 || bid >= DAEMON_MAX_BLOCKS ||
                clen == 0 || clen > DAEMON_MAX_CODE || (clen & 7)) {
                rc = 1;
                write_exact(STDOUT_FILENO, &rc, sizeof(rc));
                break;
            }
            g_free(blocks[bid].code);
            blocks[bid].code = g_malloc(clen);
            blocks[bid].len = clen;
            if (!read_exact(STDIN_FILENO, blocks[bid].code, clen)) {
                break;
            }
            if (!write_exact(STDOUT_FILENO, &rc, sizeof(rc))) {
                break;
            }
        } else if (op == 2) {
            uint8_t req[272]; /* bid, stop_pc, budget, data_base, init_mask(8), regs[62](248) */
            if (!read_exact(STDIN_FILENO, req, sizeof(req))) {
                break;
            }
            uint32_t bid = ldl_le_p(req + 0);
            uint32_t stop_pc = ldl_le_p(req + 4);
            uint32_t budget = ldl_le_p(req + 8);
            uint32_t data_base = ldl_le_p(req + 12);
            uint64_t init_mask = ldq_le_p(req + 16);
            int status = 2;
            if (bid > 0 && bid < DAEMON_MAX_BLOCKS && blocks[bid].code) {
                s->start = 0;
                s->end = blocks[bid].len;
                s->pc = 0;
                s->stop = stop_pc;
                s->budget = budget;
                s->steps = 0;
                s->commits = 0;
                s->pending = 0;
                s->flags = 0;
                s->link = 0;
                s->link_valid = false;
                s->initialized = init_mask;
                s->data_base = data_base;
                for (int i = 0; i < 62; i++) {
                    s->r[i] = ldl_le_p(req + 24 + 4 * i);
                }
                status = tm5_daemon_exec(s, blocks[bid].code);
            }
            uint8_t rsp[280];
            stl_le_p(rsp + 0, (uint32_t)status);
            stl_le_p(rsp + 4, s->pc);
            stq_le_p(rsp + 8, s->steps);
            stq_le_p(rsp + 16, s->commits);
            stq_le_p(rsp + 24, s->initialized);
            for (int i = 0; i < 62; i++) {
                stl_le_p(rsp + 32 + 4 * i, s->r[i]);
            }
            if (!write_exact(STDOUT_FILENO, rsp, sizeof(rsp))) {
                break;
            }
        } else {
            break;
        }
    }

    if (ram_ptr && ram_ptr != MAP_FAILED) {
        munmap(ram_ptr, ram_len);
    }
    if (ram_fd >= 0) {
        close(ram_fd);
    }
    for (unsigned i = 0; i < DAEMON_MAX_BLOCKS; i++) {
        g_free(blocks[i].code);
    }
    g_free(blocks);
    exit(EXIT_SUCCESS);
}

static bool test_get_daemon(Object *obj, Error **errp)
{
    return TM5_TEST_MACHINE(obj)->daemon;
}

static void test_set_daemon(Object *obj, bool value, Error **errp)
{
    TM5_TEST_MACHINE(obj)->daemon = value;
}

static char *test_get_ram_file(Object *obj, Error **errp)
{
    return g_strdup(TM5_TEST_MACHINE(obj)->ram_file);
}

static void test_set_ram_file(Object *obj, const char *value, Error **errp)
{
    TM5TestMachineState *tms = TM5_TEST_MACHINE(obj);
    g_free(tms->ram_file);
    tms->ram_file = g_strdup(value);
}

static void test_init(MachineState *ms)
{
    TM5TestMachineState *tms = TM5_TEST_MACHINE(ms);
    const char *filename = ms->kernel_filename;
    g_autofree uint8_t *image = NULL;
    gsize length = 0;
    uint32_t code_len;
    CPUTM5State *s;
    MemoryRegion *code;
    uint8_t *buf;
    int i;

    if (tms->daemon) {
        s = cpu_env(cpu_create(ms->cpu_type));
        run_daemon(s, tms->ram_file);
    }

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

static void test_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);
    mc->desc = "Crusoe native bundle fixture";
    mc->default_cpu_type = TYPE_TM5_CPU;
    mc->init = test_init;
    mc->max_cpus = 1;
    mc->no_floppy = true;
    mc->no_cdrom = true;
    mc->no_parallel = true;
    mc->no_serial = true;
    object_class_property_add_bool(oc, "daemon", test_get_daemon, test_set_daemon);
    object_class_property_add_str(oc, "ram-file", test_get_ram_file, test_set_ram_file);
}

static const TypeInfo test_machine_type = {
    .name = TYPE_TM5_TEST_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(TM5TestMachineState),
    .class_init = test_class_init,
};

static void test_machine_register(void)
{
    type_register_static(&test_machine_type);
}

type_init(test_machine_register)
