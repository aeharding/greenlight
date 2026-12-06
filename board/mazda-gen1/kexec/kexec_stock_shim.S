/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Position-independent ARMv7 MMU-off hardware-quiesce + register-fixup shim for
 * Linux 7.3.7 -> Stock Mazda Connect 3.0.35 kexec software undo (Phase 2 Gate 2A, #46).
 *
 * Loaded at physical 0x10003000 by `greenlight-boot kexec-stock` (strictly above ATAGS
 * 0x10000000..0x10000fff and below Stock 3.0.35 head.S L1 page tables 0x10004000..0x10007fff).
 * Entered from mainline Linux 7.3.7 `relocate_new_kernel` on CPU0 with MMU, L1, and PL310 L2
 * disabled and IRQs/FIQs masked.
 *
 * Why hardware quiesce is mandatory here (empirically proven in live Test C):
 *   Mainline Linux 7.3.7 `imx-drm`/`ipu-v3` has no `.shutdown()` hook, leaving IPU1 scanning
 *   out LVDS with live pending VSYNC IRQs across `machine_kexec()`. When Stock 3.0.35
 *   `ipu_probe()` registers IRQ 38 (IPU1_SYNC_IRQ) before initializing its driver state,
 *   the pending IRQ fires immediately and NULL-derefs `0x00000210` in `ipu_irq_handler`.
 *
 * Sequence (every poll loop strictly bounded; every gated block ungated in CCM before access):
 *   1. Disable external HW watchdog: GPIO3_IO23 (DO_WDI_DISABLE) = output HIGH (matches IBC 0x913708).
 *   2. Ungate CCM_CCGR1/3/5/6 clocks for USB, SDMA, IPU1/2, UART2 before touching MMIO.
 *   3. Quiesce USB OTG (0x02184140) & Host1 (0x02184340) DMA controllers (RS=0 -> RST=1).
 *   4. Quiesce SDMA (0x020ec000) channels & assert SDMA soft reset.
 *   5. Reset IPU1 & IPU2 via SRC_SCR (SW_IPU1_RST | SW_IPU2_RST = 0x1008).
 *   6. If VDDPU (ANATOP_REG_CORE[13:9]) != 0, ungate GPU/VPU clocks and assert SRC_SCR
 *      SW_GPU_RST | SW_VPU_RST | SW_OPEN_VG_RST (0x16) while leaving VDDPU ON (matches Stock!).
 *   7. Disable & clear all pending IRQs in GIC Distributor (0x00a01000) & CPU IF (0x00a00100).
 *   8. Emit bounded "[KS]\r\n" breadcrumb on UART2 (0x021e8000, if UARTEN=1), drain TXDC,
 *      mask UART2 IRQ/DMA enables, and W1C sticky USR1/USR2 flags.
 *   9. ICIALLU + BPIALL + DSB + ISB, set r0=0, r1=mach_type, r2=atags_phys, pc=entry_phys.
 *
 * Assemble & verify:
 *   arm-linux-gnueabihf-gcc -march=armv7-a -marm -mfloat-abi=soft -c kexec_stock_shim.S -o shim.o
 *   arm-linux-gnueabihf-objcopy -O binary shim.o shim.bin
 *   (Final 12 bytes of shim.bin are the 3 parameterized words: [mach_type, atags_phys, entry_phys].)
 */
	.syntax unified
	.arm
	.text
	.balign 4
	.global kexec_stock_shim_start
	.global kexec_stock_shim_end

kexec_stock_shim_start:
	/* Ensure IRQs and FIQs are strictly masked */
	cpsid	if

	/* ── 1. Disable external HW watchdog (GPIO3_IO23 DO_WDI_DISABLE = 1, IBC 0x00913708) ── */
	ldr	r4, =0x020a4000		/* GPIO3_DR (+0x00), GPIO3_GDIR (+0x04) */
	ldr	r3, [r4, #0x00]
	orr	r3, r3, #(1 << 23)
	str	r3, [r4, #0x00]
	ldr	r3, [r4, #0x04]
	orr	r3, r3, #(1 << 23)
	str	r3, [r4, #0x04]
	dsb

	/* ── 2. Ungate CCM clocks for IPU1/2, SDMA, UART2, USB before touching their MMIO ── */
	ldr	r4, =0x020c4000		/* CCM base */
	/* CCM_CCGR3 (+0x74): ipu1, ipu1_di0, ipu1_di1, ipu2, ipu2_di0, ipu2_di1 (bits 11:0) */
	ldr	r3, [r4, #0x74]
	ldr	r2, =0x00000fff
	orr	r3, r3, r2
	str	r3, [r4, #0x74]
	/* CCM_CCGR5 (+0x7c): sdma (bits 7:6 = 0xc0) | uart_ipg+uart_serial (bits 27:24 = 0x0f000000) */
	ldr	r3, [r4, #0x7c]
	orr	r3, r3, #0x000000c0
	orr	r3, r3, #0x0f000000
	str	r3, [r4, #0x7c]
	/* CCM_CCGR6 (+0x80): usboh3 (bits 1:0 = 0x3) */
	ldr	r3, [r4, #0x80]
	orr	r3, r3, #0x00000003
	str	r3, [r4, #0x80]
	dsb
	isb

	/* ── 3. Quiesce USB OTG (+0x140) & Host1 (+0x340) DMA controllers ── */
	ldr	r5, =0x02184000		/* USB base */
	ldr	r3, [r5, #0x140]
	bic	r3, r3, #1		/* OTG USBCMD.RS = 0 */
	str	r3, [r5, #0x140]
	ldr	r3, [r5, #0x340]
	bic	r3, r3, #1		/* H1 USBCMD.RS = 0 */
	str	r3, [r5, #0x340]
	dsb
	ldr	r2, =50000
1:	subs	r2, r2, #1
	bne	1b
	mov	r3, #2			/* USBCMD.RST = 1 */
	str	r3, [r5, #0x140]
	str	r3, [r5, #0x340]
	dsb
	ldr	r2, =100000
2:	ldr	r3, [r5, #0x140]
	ldr	r1, [r5, #0x340]
	orr	r3, r3, r1
	tst	r3, #2
	beq	3f
	subs	r2, r2, #1
	bne	2b
3:

	/* ── 4. Quiesce SDMA (0x020ec000) channels & soft-reset ── */
	ldr	r5, =0x020ec000		/* SDMA base */
	mvn	r3, #0			/* 0xffffffff */
	str	r3, [r5, #0x08]		/* STOP_STAT = 0xffffffff */
	mov	r3, #0
	str	r3, [r5, #0x0c]		/* HSTART = 0 */
	str	r3, [r5, #0x00]		/* MC0PTR = 0 */
	str	r3, [r5, #0x38]		/* EVTOVR = 0 */
	mov	r3, #1
	str	r3, [r5, #0x24]		/* RESET = 1 */
	dsb
	ldr	r2, =100000
4:	ldr	r3, [r5, #0x24]
	tst	r3, #1
	beq	5f
	subs	r2, r2, #1
	bne	4b
5:

	/* ── 5. Reset IPU1 & IPU2 via SRC_SCR (eliminates Stock ipu_probe IRQ 38 panic!) ── */
	ldr	r5, =0x020d8000		/* SRC_SCR */
	ldr	r6, =0x00001008		/* SW_IPU1_RST (bit 3) | SW_IPU2_RST (bit 12) */
	ldr	r3, [r5, #0x00]
	orr	r3, r3, r6
	str	r3, [r5, #0x00]
	dsb
	ldr	r2, =200000
6:	ldr	r3, [r5, #0x00]
	tst	r3, r6
	beq	7f
	subs	r2, r2, #1
	bne	6b
7:

	/* ── 6. If VDDPU (ANATOP_REG_CORE[13:9]) != 0, reset GPU/VPU/VG (keep VDDPU ON!) ── */
	ldr	r6, =0x020c8140		/* ANATOP_REG_CORE */
	ldr	r3, [r6, #0x00]
	ldr	r2, =0x00003e00		/* REG1_TRG (VDDPU) mask: 0x1f << 9 */
	tst	r3, r2
	beq	9f

	/* Ungate GPU2D/3D (CCGR1 0x0f000000), OpenVG (CCGR3 0xc0000000), VPU (CCGR6 0x0000c000) */
	ldr	r3, [r4, #0x6c]
	orr	r3, r3, #0x0f000000
	str	r3, [r4, #0x6c]
	ldr	r3, [r4, #0x74]
	orr	r3, r3, #0xc0000000
	str	r3, [r4, #0x74]
	ldr	r3, [r4, #0x80]
	orr	r3, r3, #0x0000c000
	str	r3, [r4, #0x80]
	dsb

	/* Assert SW_GPU_RST (bit 1) | SW_VPU_RST (bit 2) | SW_OPEN_VG_RST (bit 4) = 0x16 */
	ldr	r3, [r5, #0x00]
	orr	r3, r3, #0x16
	str	r3, [r5, #0x00]
	dsb
	ldr	r2, =200000
8:	ldr	r3, [r5, #0x00]
	tst	r3, #0x16
	beq	9f
	subs	r2, r2, #1
	bne	8b
9:

	/* ── 7. Quiesce GIC Distributor (0x00a01000) & CPU Interface (0x00a00100) ── */
	ldr	r5, =0x00a01000		/* GIC_DIST */
	mov	r3, #0
	str	r3, [r5, #0x000]	/* ICDDCR = 0 */
	ldr	r1, [r5, #0x004]	/* ICDICTR / TYPER */
	and	r1, r1, #0x1f
	add	r1, r1, #1		/* nr_regs = (ITLinesNumber + 1), i.MX6Q = 5 */
	cmp	r1, #8
	movhi	r1, #8
	add	r6, r5, #0x180		/* ICDICER0 */
	add	r7, r5, #0x280		/* ICDICPR0 */
	mvn	r3, #0			/* 0xffffffff */
10:	str	r3, [r6], #4		/* Disable 32 IRQs */
	str	r3, [r7], #4		/* Clear 32 pending IRQs */
	subs	r1, r1, #1
	bne	10b
	ldr	r5, =0x00a00100		/* GIC_CPU */
	mov	r3, #0
	str	r3, [r5, #0x000]	/* ICCICR = 0 */
	dsb
	isb

	/* ── 8. Quiesce UART2 (0x021e8000): bounded "[KS]\r\n" breadcrumb + mask IRQs ── */
	ldr	r7, =0x021e8000		/* UART2 base */
	ldr	r3, [r7, #0x80]		/* UCR1 */
	tst	r3, #0x0001		/* UARTEN? */
	beq	14f

	adr	r6, uart_tag
	mov	r1, #6			/* "[KS]\r\n" */
11:	ldr	r2, =100000
12:	ldr	r3, [r7, #0xb4]		/* UTS */
	tst	r3, #0x10		/* TXFULL */
	beq	13f
	subs	r2, r2, #1
	bne	12b
13:	ldrb	r3, [r6], #1
	str	r3, [r7, #0x40]		/* UTXD */
	subs	r1, r1, #1
	bne	11b

	/* Bounded wait for USR2.TXDC (bit 3) */
	ldr	r2, =200000
15:	ldr	r3, [r7, #0x98]		/* USR2 */
	tst	r3, #0x08		/* TXDC */
	bne	14f
	subs	r2, r2, #1
	bne	15b

14:	mov	r3, #0x0001		/* UCR1: keep UARTEN, clear all IRQ/DMA enables */
	str	r3, [r7, #0x80]
	mov	r3, #0x0000		/* UCR4: clear all IRQ enables */
	str	r3, [r7, #0x8c]
	movw	r3, #0xffff		/* USR1/USR2: W1C sticky flags */
	str	r3, [r7, #0x94]
	str	r3, [r7, #0x98]
	dsb

	/* ── 9. Final cache/BP invalidate & legacy ARM ATAGS jump to Stock 3.0.35 ── */
	mov	r0, #0
	mcr	p15, 0, r0, c7, c5, 0	/* ICIALLU */
	mcr	p15, 0, r0, c7, c5, 6	/* BPIALL */
	dsb
	isb
	ldr	r1, lit_mach
	ldr	r2, lit_atags
	ldr	pc, lit_entry

uart_tag:
	.ascii	"[KS]\r\n"
	.balign 4
	.ltorg

	/* Parameterized 3-word tail (MUST remain exact final 12 bytes of shim!) */
	.balign 4
lit_mach:
	.word	0x00000efd
lit_atags:
	.word	0x10000100
lit_entry:
	.word	0x10008000
kexec_stock_shim_end:
