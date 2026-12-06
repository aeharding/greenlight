/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Position-independent ARMv7 MMU-off trampoline copied to physical 0x37ff0000.
 *
 * Entered at 0x37ff0000 (identity-mapped via setup_mm_for_reboot(0)) with:
 *   - CPU0 only (CPU1 stopped via offline + smp_send_stop)
 *   - IRQs & FIQs disabled (cpsid if)
 *   - L1 & PL310 L2 caches flushed and disabled
 *   - r0 = payload_src  (0x38000000)
 *   - r1 = payload_dst  (0x12000000)
 *   - r2 = payload_size (bytes, rounded up to 32-byte multiple)
 */
	.syntax unified
	.arm
	.section .rodata.tramp, "a"
	.balign 4
	.global oc_kexec_tramp_start
	.global oc_kexec_tramp_end

oc_kexec_tramp_start:
	/* Save arguments in r4, r5, r6 (registers preserved across everything) */
	mov	r4, r0			/* src  = 0x38000000 */
	mov	r5, r1			/* dst  = 0x12000000 */
	mov	r6, r2			/* size (bytes) */

	/* Disable MMU, D-cache, I-cache, branch prediction (SCTLR.M|C|I|Z = 0) */
	mrc	p15, 0, r0, c1, c0, 0
	bic	r0, r0, #0x0005		/* M (bit 0) + C (bit 2) */
	bic	r0, r0, #0x1800		/* Z (bit 11) + I (bit 12) */
	mcr	p15, 0, r0, c1, c0, 0
	dsb
	isb

	/* Invalidate I-cache + branch predictor + TLBs */
	mov	r0, #0
	mcr	p15, 0, r0, c7, c5, 0	/* ICIALLU */
	mcr	p15, 0, r0, c7, c5, 6	/* BPIALL */
	mcr	p15, 0, r0, c8, c7, 0	/* TLBIALL */
	dsb
	isb

	/* UART2 (0x021e8000) breadcrumb 'B' — proves MMU-OFF trampoline reached! */
	ldr	r7, =0x021e8000
1:	ldr	r3, [r7, #0xb4]		/* UTS */
	tst	r3, #0x10		/* TXFULL */
	bne	1b
	mov	r3, #'B'
	str	r3, [r7, #0x40]		/* UTXD */

	/* Skip MMU-off payload copy (0 ms!) when src == dst (in-place 0x38000000 boot
	 * for Linux 7 kernels with /chosen/greenlight,inplace-zreladdr + cacheable head.S). */
	cmp	r4, r5
	beq	3f

	/* Legacy copy payload from r4 (0x38000000) to r5 (0x12000000), 32 bytes/iter */
	mov	r0, r4
	mov	r1, r5
	add	r2, r4, r6
2:	cmp	r0, r2
	bhs	3f
	ldmia	r0!, {r8, r9, r10, r11}
	stmia	r1!, {r8, r9, r10, r11}
	ldmia	r0!, {r8, r9, r10, r11}
	stmia	r1!, {r8, r9, r10, r11}
	b	2b
3:
	dsb
	isb

	/* Final I-cache / branch predictor invalidate before jumping to zImage */
	mov	r0, #0
	mcr	p15, 0, r0, c7, c5, 0
	mcr	p15, 0, r0, c7, c5, 6
	dsb
	isb

	/* UART2 breadcrumb "C\r\n" — proves copy complete, jumping to Linux 7! */
4:	ldr	r3, [r7, #0xb4]
	tst	r3, #0x10
	bne	4b
	mov	r3, #'C'
	str	r3, [r7, #0x40]
5:	ldr	r3, [r7, #0xb4]
	tst	r3, #0x10
	bne	5b
	mov	r3, #'\r'
	str	r3, [r7, #0x40]
6:	ldr	r3, [r7, #0xb4]
	tst	r3, #0x10
	bne	6b
	mov	r3, #'\n'
	str	r3, [r7, #0x40]

	/* Wait for UART2 TX complete (USR2 @ 0x98 bit 3 TXDC == 1), then mask
	 * all stale 3.0.35 UART2 IRQ enables and W1C sticky status flags so
	 * mainline imx_uart_probe() gets a clean IRQ 26 with zero IRQ storm! */
7:	ldr	r3, [r7, #0x98]
	tst	r3, #0x08		/* USR2_TXDC */
	beq	7b
	mov	r3, #0x0001		/* UCR1: keep UARTEN only, clear all IRQ/DMA enables */
	str	r3, [r7, #0x80]
	mov	r3, #0x0000		/* UCR4: clear all IRQ enables */
	str	r3, [r7, #0x8c]
	movw	r3, #0xffff		/* USR1/USR2: W1C all sticky flags */
	str	r3, [r7, #0x94]
	str	r3, [r7, #0x98]

	/* Standard ARM Linux boot protocol for CONFIG_ARM_APPENDED_DTB=y:
	 *   r0 = 0
	 *   r1 = 0xffffffff (DT boot)
	 *   r2 = 0 (zImage finds appended DTB automatically)
	 *   pc = 0x12000000 (zImage entry)
	 */
	mov	r0, #0
	mvn	r1, #0
	mov	r2, #0
	bx	r5

	.ltorg
oc_kexec_tramp_end:

	.section .note.GNU-stack,"",%progbits
