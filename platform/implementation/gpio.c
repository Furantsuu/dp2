/*
 * gpio.c
 *
 * Initial version:  EEE 158 AY2025-26 Sem 1 Handlers
 * Modifications by: DE VILLA, Alberto
 *
 * Pushbutton and LED logic
 */

#include "include.h"

#include "../init.h"

#include <xc.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <limits.h>

// ==========================================================================

// Initialize GPIO here
void platform_PB_LED_init(void)
{
	// PA15: Active-HI LED
	PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = (1 << 15);
	PORT_SEC_REGS->GROUP[0].PORT_DIRSET = (1 << 15);

	/*
	 * PA23: Active-LO, normally-open PB with external pull-up (thus, no
	 *       need for an internal pullup)
	 */
	PORT_SEC_REGS->GROUP[0].PORT_DIRCLR = (1 << 23);
	PORT_SEC_REGS->GROUP[0].PORT_PINCFG[23] = 0x02;

	/*
	 * PA23 maps to EXTINT_2, according to the pinout of the
	 * PIC32CM5164LS00048 device package.
	 *
	 * Configure EXTINT_2 for falling-edge-only operation.
	 *
	 * NOTE: Do not enable EIC yet. Once it is, most configurations will be
	 *       locked from further updates.
	 */
	// NOTE: CONFIG1 has Channels 8..15
	EIC_SEC_REGS->EIC_CONFIG0 |= 0x00000A00;
	EIC_SEC_REGS->EIC_DEBOUNCEN |= (1 << 2);	// Tied to mech button
	EIC_SEC_REGS->EIC_DPRESCALER = 0x0000000E;	// Mech input only
	EIC_SEC_REGS->EIC_INTENSET = (1 << 2);		// Unmask the interrupt

	/*
	 * Reroute PA23 from GPIO to EIC
	 *
	 * NOTE: PORT_PMUX[n] configures both Channel 2n and Channel (2n+1),
	 *       making direct bitmask operations risky. Hence, a
	 *       read-modify-write operation is needed.
	 *
	 * For PA23 (odd), 2n+1=23 yields n=11. Furthermore, EXTINT[2] is on
	 * Function A (cue: device pinout).
	 */
	PORT_SEC_REGS->GROUP[0].PORT_PMUX[23 >> 1] =
		(PORT_SEC_REGS->GROUP[0].PORT_PMUX[23 >> 1] & ~0xF0) | 0x00;
	PORT_SEC_REGS->GROUP[0].PORT_PINCFG[23] |= 0x01; // Enable PMUXEN

	// Done for now
	return;
}

// ==========================================================================

// IRQ handler for button press
void __attribute__((interrupt)) EIC_EXTINT_2_Handler(void)
{
	// ISR body here. Keep it short and simple!
	if ((EIC_SEC_REGS->EIC_INTFLAG & (1 << 2)) != 0) {
		// EXTINT_2 was signaled; configured for falling-edge only
		platform_evt_add(PLATFORM_EVT_PB_PRESS);

		/*
		 * To re-enable the interrupt, prior to returning from the ISR
		 * the corresponding bit in INTFLAG must be cleared.
		 *
		 * The datasheet specifies that a '1' be written to clear the
		 * bit, not a '0'.
		 */
		EIC_SEC_REGS->EIC_INTFLAG |= (1 << 2);
	}
}

// ==========================================================================

// These three should be self-explanatory... :)
void platform_LED_onboard_set(void)
{
	PORT_SEC_REGS->GROUP[0].PORT_OUTSET = (1 << 15);
}
void platform_LED_onboard_clear(void)
{
	PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = (1 << 15);
}
void platform_LED_onboard_toggle(void)
{
	PORT_SEC_REGS->GROUP[0].PORT_OUTTGL = (1 << 15);
}

// ==========================================================================