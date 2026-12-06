/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Tiny (~5.1 KiB) ARMv7 Linux 3.0.35 RAM soft-kexec jump module for Mazda Gen-1 CMU.
 * Reads a pre-staged zImage-dtb at physical 0x38000000 (validated by header at
 * 0x37ff1000 with FNV-1a checksum + ARM zImage magic), bypassing ARMv7's 11.86 MiB
 * MODULES_VADDR ceiling forever (supports payloads up to 64 MiB). ZERO flash writes.
 *
 * Target carrier: Stock Mazda Connect Gen-1 (74.00.324A NA, Linux 3.0.35, i.MX6Q rev 1.2,
 * VMSPLIT_2G, CONFIG_MODVERSIONS=n).
 */
#include <stdint.h>
#include <stddef.h>

extern const uint8_t oc_kexec_tramp_start[];
extern const uint8_t oc_kexec_tramp_end[];

typedef int (*printk_fn)(const char *fmt, ...);
typedef void *(*arm_ioremap_fn)(unsigned long phys_addr, size_t size, unsigned int mtype);
typedef void (*iounmap_fn)(volatile void *addr);
typedef void (*void_fn)(void);
typedef void (*setup_mm_fn)(char mode);

#define KSYM_PRINTK                 ((printk_fn)0x80350534u)
#define KSYM_ARM_IOREMAP            ((arm_ioremap_fn)0x8004f3e4u)
#define KSYM_IOUNMAP                ((iounmap_fn)0x8004f174u)
#define KSYM_SMP_SEND_STOP          ((void_fn)0x8004c3a4u)
#define KSYM_SETUP_MM_FOR_REBOOT    ((setup_mm_fn)0x8004f0d8u)
#define KSYM_V7_FLUSH_KERN_CACHE    ((void_fn)0x800509ccu)
#define KSYM_L2X0_FLUSH_ALL         ((void_fn)0x80051374u)
#define KSYM_L2X0_DISABLE           ((void_fn)0x80051324u)

#define PHYS_TRAMP    0x37ff0000u
#define PHYS_STAGING  0x38000000u
#define PHYS_ZIMAGE   0x12000000u
#define PHYS_UART2    0x021e8000u
#define PHYS_SRC      0x020d8000u
#define PHYS_GPC      0x020dc000u
#define PHYS_CCM      0x020c4000u
#define PHYS_ANATOP   0x020c8000u
#define PHYS_WDOG1    0x020bc000u
#define PHYS_SDMA     0x020ec000u
#define PHYS_USB      0x02184000u
#define PHYS_GPIO4    0x020a8000u
#define MT_DEVICE     0u

#define GLKX_MAGIC    0x474c4b58u /* "GLKX" */
#define ZIMAGE_MAGIC  0x016f2818u
#define MAX_PAYLOAD   (64u * 1024u * 1024u)

static void uart2_putc_mapped(volatile uint32_t *uart, char c) {
    for (unsigned i = 0; i < 100000u; ++i) {
        if ((uart[0xb4 / 4] & 0x10u) == 0u) break;
    }
    uart[0x40 / 4] = (uint32_t)(uint8_t)c;
}

static uint32_t rd_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline uint32_t current_cpu_id(void) {
    uint32_t mpidr = 0u;
    __asm__ volatile("mrc p15, 0, %0, c0, c0, 5" : "=r"(mpidr));
    return mpidr & 0x3u;
}

int init_module(void) {
    size_t tramp_sz = (size_t)(oc_kexec_tramp_end - oc_kexec_tramp_start);
    if (tramp_sz == 0 || tramp_sz > 4096u || (tramp_sz & 3u) != 0u) {
        KSYM_PRINTK("oc_kexec_jump: invalid tramp_sz=%u\n", (unsigned)tramp_sz);
        return -22;
    }

    /* Map 0x37ff0000..0x37ffffff (trampoline + 0x37ff1000 handoff header) */
    volatile uint32_t *tramp_page = (volatile uint32_t *)KSYM_ARM_IOREMAP(PHYS_TRAMP, 0x10000u, MT_DEVICE);
    if (!tramp_page) {
        KSYM_PRINTK("oc_kexec_jump: ioremap(tramp) failed\n");
        return -12;
    }
    volatile uint32_t *hdr = tramp_page + (0x1000u / 4u);

    /* Refuse execution on any secondary core: KSYM_SMP_SEND_STOP() would halt CPU 0 and
     * clearing SRC_SCR.CORE1_ENABLE (bit 22) would immediately hardware-reset ourselves! */
    uint32_t cpu_id = current_cpu_id();
    if (cpu_id != 0u) {
        KSYM_PRINTK("oc_kexec_jump: refusing kexec on non-CPU0 (cpu=%u); pin to CPU0 first\n",
                    cpu_id);
        hdr[0] = 0u;
        __asm__ volatile("dsb" ::: "memory");
        KSYM_IOUNMAP(tramp_page);
        return -22;
    }

    uint32_t magic = hdr[0];
    __asm__ volatile("dsb" ::: "memory");
    uint32_t pay_sz = hdr[1];
    uint32_t expect_hash = hdr[2];
    uint32_t zmagic_hdr = hdr[3];

    if (magic != GLKX_MAGIC || zmagic_hdr != ZIMAGE_MAGIC || pay_sz < 4096u || pay_sz > MAX_PAYLOAD) {
        KSYM_PRINTK("oc_kexec_jump: bad hdr magic=0x%08x sz=%u zm=0x%08x\n", magic, pay_sz, zmagic_hdr);
        KSYM_IOUNMAP(tramp_page);
        return -22;
    }
    uint32_t pay_aligned = (pay_sz + 31u) & ~31u;

    volatile uint32_t *stage = (volatile uint32_t *)KSYM_ARM_IOREMAP(PHYS_STAGING, pay_aligned, MT_DEVICE);
    if (!stage) {
        KSYM_PRINTK("oc_kexec_jump: ioremap(staging, %u) failed\n", pay_aligned);
        KSYM_IOUNMAP(tramp_page);
        return -12;
    }

    /* Verify ARM zImage magic + full FNV-1a word checksum directly from DDR3 */
    if (stage[0x24 / 4u] != ZIMAGE_MAGIC) {
        KSYM_PRINTK("oc_kexec_jump: DDR3 zImage magic mismatch 0x%08x\n", stage[0x24 / 4u]);
        hdr[0] = 0u;
        __asm__ volatile("dsb" ::: "memory");
        KSYM_IOUNMAP(stage);
        KSYM_IOUNMAP(tramp_page);
        return -5;
    }
    uint32_t hash = 2166136261u;
    uint32_t pay_words = pay_aligned / 4u;
    for (uint32_t i = 0; i < pay_words; ++i) {
        hash ^= stage[i];
        hash *= 16777619u;
    }
    if (hash != expect_hash) {
        KSYM_PRINTK("oc_kexec_jump: DDR3 checksum mismatch got=0x%08x exp=0x%08x\n", hash, expect_hash);
        hdr[0] = 0u;
        __asm__ volatile("dsb" ::: "memory");
        KSYM_IOUNMAP(stage);
        KSYM_IOUNMAP(tramp_page);
        return -5;
    }

    /* Free up to 64 MiB of vmalloc space BEFORE mapping MMIO peripherals (VMSPLIT_2G).
     * The MMU-off trampoline copies directly from physical 0x38000000. */
    KSYM_IOUNMAP(stage);
    stage = NULL;

    volatile uint32_t *uart2 = (volatile uint32_t *)KSYM_ARM_IOREMAP(PHYS_UART2, 4096u, MT_DEVICE);
    volatile uint32_t *src = (volatile uint32_t *)KSYM_ARM_IOREMAP(PHYS_SRC, 4096u, MT_DEVICE);
    volatile uint32_t *gpc = (volatile uint32_t *)KSYM_ARM_IOREMAP(PHYS_GPC, 4096u, MT_DEVICE);
    volatile uint32_t *ccm = (volatile uint32_t *)KSYM_ARM_IOREMAP(PHYS_CCM, 4096u, MT_DEVICE);
    volatile uint32_t *anatop = (volatile uint32_t *)KSYM_ARM_IOREMAP(PHYS_ANATOP, 4096u, MT_DEVICE);
    volatile uint16_t *wdog1 = (volatile uint16_t *)KSYM_ARM_IOREMAP(PHYS_WDOG1, 4096u, MT_DEVICE);
    volatile uint32_t *sdma = (volatile uint32_t *)KSYM_ARM_IOREMAP(PHYS_SDMA, 4096u, MT_DEVICE);
    volatile uint32_t *usb = (volatile uint32_t *)KSYM_ARM_IOREMAP(PHYS_USB, 4096u, MT_DEVICE);
    volatile uint32_t *gpio4 = (volatile uint32_t *)KSYM_ARM_IOREMAP(PHYS_GPIO4, 4096u, MT_DEVICE);
    if (!uart2 || !src || !gpc || !ccm || !anatop || !wdog1 || !sdma || !usb || !gpio4) {
        KSYM_PRINTK("oc_kexec_jump: critical MMIO ioremap failed, aborting safely\n");
        hdr[0] = 0u;
        __asm__ volatile("dsb" ::: "memory");
        if (gpio4) KSYM_IOUNMAP(gpio4);
        if (usb) KSYM_IOUNMAP(usb);
        if (sdma) KSYM_IOUNMAP(sdma);
        if (wdog1) KSYM_IOUNMAP(wdog1);
        if (anatop) KSYM_IOUNMAP(anatop);
        if (ccm) KSYM_IOUNMAP(ccm);
        if (gpc) KSYM_IOUNMAP(gpc);
        if (src) KSYM_IOUNMAP(src);
        if (uart2) KSYM_IOUNMAP(uart2);
        KSYM_IOUNMAP(tramp_page);
        return -12;
    }

    /* Re-verify CPU 0 immediately before installing trampoline / printing [OC]A (closes any
     * preemption migration window during FNV-1a verification if caller failed to pin CPU 0). */
    cpu_id = current_cpu_id();
    if (cpu_id != 0u) {
        KSYM_PRINTK("oc_kexec_jump: migrated off CPU0 (cpu=%u) before jump, aborting safely\n",
                    cpu_id);
        hdr[0] = 0u;
        __asm__ volatile("dsb" ::: "memory");
        KSYM_IOUNMAP(gpio4);
        KSYM_IOUNMAP(usb);
        KSYM_IOUNMAP(sdma);
        KSYM_IOUNMAP(wdog1);
        KSYM_IOUNMAP(anatop);
        KSYM_IOUNMAP(ccm);
        KSYM_IOUNMAP(gpc);
        KSYM_IOUNMAP(src);
        KSYM_IOUNMAP(uart2);
        KSYM_IOUNMAP(tramp_page);
        return -22;
    }

    /* Copy MMU-off trampoline to 0x37ff0000 and consume handoff header */
    size_t tramp_words = tramp_sz / 4u;
    for (size_t i = 0; i < tramp_words; ++i) {
        tramp_page[i] = rd_le32(oc_kexec_tramp_start + i * 4u);
    }
    hdr[0] = 0u;
    __asm__ volatile("dsb" ::: "memory");

    KSYM_PRINTK("oc_kexec_jump: verified %u bytes in DDR3 (fnv=0x%08x), jumping to Linux 7!\n",
                pay_sz, hash);
    uart2_putc_mapped(uart2, '\r');
    uart2_putc_mapped(uart2, '\n');
    uart2_putc_mapped(uart2, '[');
    uart2_putc_mapped(uart2, 'O');
    uart2_putc_mapped(uart2, 'C');
    uart2_putc_mapped(uart2, ']');
    uart2_putc_mapped(uart2, 'A');

    KSYM_SMP_SEND_STOP();
    if (src) {
        uint32_t scr = src[0];
        scr &= ~(1u << 22); /* CORE1_ENABLE = 0 */
        src[0] = scr;
        __asm__ volatile("dsb" ::: "memory");
    }
    if (wdog1) {
        wdog1[1] = 0x5555u;
        wdog1[1] = 0xaaaau;
    }
    __asm__ volatile("cpsid if" ::: "memory");

    if (usb) {
        usb[0x140 / 4] &= ~1u;
        usb[0x340 / 4] &= ~1u;
        for (volatile unsigned i = 0; i < 50000u; ++i) {}
        usb[0x140 / 4] = 2u;
        usb[0x340 / 4] = 2u;
        for (volatile unsigned i = 0; i < 50000u; ++i) {}
    }
    if (sdma) {
        sdma[0x08 / 4] = 0xffffffffu;
        sdma[0x0c / 4] = 0u;
        sdma[0x00 / 4] = 0u;
        sdma[0x38 / 4] = 0u;
        sdma[0x24 / 4] = 1u;
        for (volatile unsigned i = 0; i < 100000u; ++i) {
            if ((sdma[0x24 / 4] & 1u) == 0u) break;
        }
    }
    if (anatop && ccm && src && gpc) {
        uart2_putc_mapped(uart2, 'P');
        uint32_t vddpu = (anatop[0x140 / 4] >> 9) & 0x1fu;
        if (vddpu != 0u) {
            ccm[0x6c / 4] |= (0x3u << 24) | (0x3u << 26);
            ccm[0x74 / 4] |= (0x3u << 30);
            ccm[0x80 / 4] |= (0x3u << 14);
            __asm__ volatile("dsb" ::: "memory");

            const uint32_t pu_rst = (1u << 1) | (1u << 2) | (1u << 4);
            src[0] |= pu_rst;
            __asm__ volatile("dsb" ::: "memory");
            for (volatile unsigned i = 0; i < 200000u; ++i) {
                if ((src[0] & pu_rst) == 0u) break;
            }

            gpc[0x260 / 4] |= 1u;
            gpc[0x000 / 4] |= 1u;
            __asm__ volatile("dsb" ::: "memory");
            for (volatile unsigned i = 0; i < 200000u; ++i) {
                if ((gpc[0x000 / 4] & 1u) == 0u) break;
            }
            for (volatile unsigned i = 0; i < 50000u; ++i) {}
        }
        uart2_putc_mapped(uart2, 'Q');
    }
    if (gpio4) {
        gpio4[0] &= ~(1u << 25);
    }
    uart2_putc_mapped(uart2, '1');

    KSYM_SETUP_MM_FOR_REBOOT(0);
    uart2_putc_mapped(uart2, '2');

    KSYM_V7_FLUSH_KERN_CACHE();
    uart2_putc_mapped(uart2, '3');
    KSYM_L2X0_FLUSH_ALL();
    uart2_putc_mapped(uart2, '4');
    KSYM_L2X0_DISABLE();
    uart2_putc_mapped(uart2, '5');
    KSYM_V7_FLUSH_KERN_CACHE();
    uart2_putc_mapped(uart2, '6');

    register uint32_t r0 __asm__("r0") = PHYS_STAGING;
    register uint32_t r1 __asm__("r1") = PHYS_ZIMAGE;
    register uint32_t r2 __asm__("r2") = pay_aligned;
    register uint32_t r3 __asm__("r3") = PHYS_TRAMP;
    __asm__ volatile("bx %3" :: "r"(r0), "r"(r1), "r"(r2), "r"(r3) : "memory");

    for (;;) {
        __asm__ volatile("wfi");
    }
    return 0;
}

void cleanup_module(void) {}

struct oc_linux30_module {
    uint8_t pad0[0x0c];
    char name[64];
    uint8_t pad1[0xbc - (0x0c + 64)];
    int (*init)(void);
    uint8_t pad2[0x144 - (0xbc + 4)];
    void (*exit)(void);
    uint8_t pad3[0x14c - (0x144 + 4)];
};

_Static_assert(sizeof(struct oc_linux30_module) == 0x14c, "struct module size mismatch");
_Static_assert(offsetof(struct oc_linux30_module, name) == 0x0c, "name offset mismatch");
_Static_assert(offsetof(struct oc_linux30_module, init) == 0xbc, "init offset mismatch");
_Static_assert(offsetof(struct oc_linux30_module, exit) == 0x144, "exit offset mismatch");

__attribute__((section(".gnu.linkonce.this_module"), used))
struct oc_linux30_module __this_module = {
    .name = "oc_kexec_jump",
    .init = init_module,
    .exit = cleanup_module,
};

__attribute__((section(".modinfo"), used))
static const char modinfo_vermagic[] = "vermagic=3.0.35 SMP preempt mod_unload ARMv7 ";
__attribute__((section(".modinfo"), used))
static const char modinfo_license[] = "license=GPL";
__attribute__((section(".modinfo"), used))
static const char modinfo_depends[] = "depends=";
