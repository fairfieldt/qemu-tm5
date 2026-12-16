/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Crusoe TM5xxx integer test target. No system interrupt model. */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "cpu.h"
#include "accel/tcg/cpu-ops.h"
#include "hw/core/sysemu-cpu-ops.h"
#include "exec/cputlb.h"
#include "exec/page-protection.h"
#include "exec/target_page.h"
#include "exec/translation-block.h"
#include "qemu/qemu-print.h"

static void set_pc(CPUState *cs, vaddr pc)
{
    TM5_CPU(cs)->env.pc = pc;
}

static vaddr get_pc(CPUState *cs)
{
    return TM5_CPU(cs)->env.pc;
}

static TCGTBCPUState get_tb(CPUState *cs)
{
    return (TCGTBCPUState){ .pc = get_pc(cs) };
}

static void sync_tb(CPUState *cs, const TranslationBlock *tb)
{
    set_pc(cs, tb->pc);
}

static void restore(CPUState *cs, const TranslationBlock *tb, const uint64_t *data)
{
    set_pc(cs, data[0]);
}

static int mmu_index(CPUState *cs, bool ifetch)
{
    return 0;
}

static bool fill(CPUState *cs, vaddr addr, int size, MMUAccessType access,
                 int index, bool probe, uintptr_t retaddr)
{
    vaddr page = addr & TARGET_PAGE_MASK;

    tlb_set_page(cs, page, page, PAGE_EXEC | PAGE_READ, index, TARGET_PAGE_SIZE);
    return true;
}

static bool tm5_has_work(CPUState *cs)
{
    CPUTM5State *s = &TM5_CPU(cs)->env;
    return s->sony && (qatomic_read(&s->sony->intr) || s->sony->smi);
}

static bool tm5_exec_halt(CPUState *cs)
{
    if (tm5_has_work(cs)) {
        cs->halted = false;
        return true;
    }
    return false;
}

static bool interrupt(CPUState *cs, int request)
{
    return false;
}

static void no_exception(CPUState *cs)
{
    cpu_abort(cs, "TM5 test target has no exception vector");
}

static hwaddr physical(CPUState *cs, vaddr address)
{
    return address;
}

static void dump(CPUState *cs, FILE *f, int flags)
{
    qemu_fprintf(f, "pc=%08x\n", TM5_CPU(cs)->env.pc);
}

static void realize(DeviceState *dev, Error **errp)
{
    CPUState *cs = CPU(dev);

    if (!cpu_exec_realizefn(cs, errp)) {
        return;
    }
    qemu_init_vcpu(cs);
    cpu_reset(cs);
    TM5_CPU_GET_CLASS(dev)->parent_realize(dev, errp);
}

static ObjectClass *by_name(const char *model)
{
    return !strcmp(model, "tm5") ? object_class_by_name(TYPE_TM5_CPU) : NULL;
}

static const SysemuCPUOps sysops = {
    .has_work = tm5_has_work,
    .get_phys_addr_debug = physical,
};

static void initialize(void)
{
}

static const TCGCPUOps ops = {
    .initialize = initialize,
    .guest_default_memory_order = TCG_MO_ALL,
    .translate_code = tm5_translate_code,
    .get_tb_cpu_state = get_tb,
    .synchronize_from_tb = sync_tb,
    .restore_state_to_opc = restore,
    .mmu_index = mmu_index,
    .tlb_fill = fill,
    .pointer_wrap = cpu_pointer_wrap_uint32,
    .cpu_exec_interrupt = interrupt,
    .cpu_exec_halt = tm5_exec_halt,
    .cpu_exec_reset = cpu_reset,
    .do_interrupt = no_exception,
};

static void tm5_class_init(ObjectClass *klass, const void *data)
{
    CPUClass *cc = CPU_CLASS(klass);
    TM5CPUClass *tc = TM5_CPU_CLASS(klass);

    device_class_set_parent_realize(DEVICE_CLASS(klass), realize,
                                    &tc->parent_realize);
    cc->set_pc = set_pc;
    cc->get_pc = get_pc;
    cc->class_by_name = by_name;
    cc->dump_state = dump;
    cc->sysemu_ops = &sysops;
    cc->tcg_ops = &ops;
}

static const TypeInfo types[] = {{
    .name = TYPE_TM5_CPU,
    .parent = TYPE_CPU,
    .instance_size = sizeof(TM5CPU),
    .instance_align = __alignof__(TM5CPU),
    .class_size = sizeof(TM5CPUClass),
    .class_init = tm5_class_init,
}};

DEFINE_TYPES(types)
