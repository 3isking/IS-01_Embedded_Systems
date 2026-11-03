/*
 *----------------------------------------------------------------------
 *    micro T-Kernel 3.0 BSP
 *
 *    Copyright (C) 2021-2022 by Ken Sakamura.
 *    This software is distributed under the T-License 2.2.
 *----------------------------------------------------------------------
 *
 *    Released by TRON Forum(http://www.tron.org) at 2022/11.
 *
 *----------------------------------------------------------------------
 */

#include <sys/machine.h>
#ifdef CPU_CORE_ARMV6M

/*
 *	int_armv6m.c
 *
 *	Interrupt controller (ARMv6-M)
 */

#include <tk/tkernel.h>

#include "int_armv6m.h"

/*----------------------------------------------------------------------*/
/*
 * CPU Interrupt Control for ARMv6-M.
 *
 */
EXPORT UW disint(void)
{
	UW	intsts = get_primask();
	set_primask(1);

	return intsts;
}

/*----------------------------------------------------------------------*/
/*
 * Interrupt controller (NVIC) Control
 *
 */

/*
 * Enable interrupt for NVIC
 */
EXPORT void EnableInt_nvic( UINT intno, INT level )
{
	UINT	imask;
	
	DI(imask);
	/* ARMv6-M NVIC priorities require aligned 32-bit accesses, even though
	 * each field occupies one byte. A byte store can leave priority at 0.
	 * Preserve the other three fields in this word; local IRQ masking protects
	 * the read-modify-write against another setter on this processor. */
	UW reg = NVIC_IPR((intno / 4u) * 4u);
	UINT shift = (intno % 4u) * 8u;
	UW priority = (UW)(UB)INTPRI_GROUP(level, 0);
	out_w(reg, (in_w(reg) & ~(0xffu << shift)) | (priority << shift));

	/* Enables the specified interrupt. */
	out_w(NVIC_ISER(intno), 0x01u << (intno % 32u));

	EI(imask);
}

#endif /* CPU_CORE_ARMV6M */
