#include "platform.h"

#include <xc.h>

/*
    Initialization function based off code generated through Microchip Code Configurator. (c) Microchip Inc.
    Read/Write functions written by Allen.
*/

void SERCOM2_I2C_Clock_Init() {
    // All APB C bus peripheral clocks are enabled by default, so this isn't necessary
	// MCLK_REGS->MCLK_APBCMASK |= (1 << 3);
	
	// Set clock to Gen2
	GCLK_REGS->GCLK_PCHCTRL[19] = 0x00000042;
	while ((GCLK_REGS->GCLK_PCHCTRL[19] & 0x00000042) == 0)
		asm("nop");
	GCLK_REGS->GCLK_PCHCTRL[16] = 0x00000042;
	while ((GCLK_REGS->GCLK_PCHCTRL[16] & 0x00000042) == 0)
		asm("nop");
}

void SERCOM2_I2C_Abort();

void SERCOM2_I2C_Initialize(void)
{
    SERCOM2_I2C_Clock_Init();
    
    /* Reset the module */
    SERCOM2_REGS->I2CM.SERCOM_CTRLA = SERCOM_I2CM_CTRLA_SWRST_Msk ;

    /* Wait for synchronization */
    while((SERCOM2_REGS->I2CM.SERCOM_SYNCBUSY) != 0U)
    {
        /* Do nothing */
    }

    /* Enable smart mode, set smart mode response to ACK */
    SERCOM2_REGS->I2CM.SERCOM_CTRLB = SERCOM_I2CM_CTRLB_SMEN_Msk;

    /* Wait for synchronization */
    while((SERCOM2_REGS->I2CM.SERCOM_SYNCBUSY) != 0U)
    {
        /* Do nothing */
    }

    /* Baud rate - Master Baud Rate*/
    SERCOM2_REGS->I2CM.SERCOM_BAUD = 0xE8;
    
    // enable interrupts for ERROR, SB, MB (but not their NVIC interrupt lines)
    SERCOM2_REGS->I2CM.SERCOM_INTENSET |= SERCOM_I2CM_INTENSET_MB(1) | SERCOM_I2CM_INTENSET_SB(1) | SERCOM_I2CM_INTENSET_ERROR(1);
    
    // configure pins here
    // PA12 (SDA) and PA13 (SCL)
    PORT_SEC_REGS->GROUP[0].PORT_PMUX[6] = 0x22;
	PORT_SEC_REGS->GROUP[0].PORT_PINCFG[13] = 0x03;
	PORT_SEC_REGS->GROUP[0].PORT_PINCFG[12] = 0x03;

    /* Set Operation Mode (Master), SDA Hold time, run in stand by and i2c master enable */
    SERCOM2_REGS->I2CM.SERCOM_CTRLA = SERCOM_I2CM_CTRLA_INACTOUT(0x2) | SERCOM_I2CM_CTRLA_MODE_I2C_MASTER | SERCOM_I2CM_CTRLA_SDAHOLD_75NS | SERCOM_I2CM_CTRLA_SPEED_SM | SERCOM_I2CM_CTRLA_SCLSM(0UL) | SERCOM_I2CM_CTRLA_ENABLE_Msk;

    /* Wait for synchronization */
    while((SERCOM2_REGS->I2CM.SERCOM_SYNCBUSY) != 0U)
    {
        /* Do nothing */
    }

    /* Initial Bus State: IDLE */
    SERCOM2_REGS->I2CM.SERCOM_STATUS = (uint16_t)SERCOM_I2CM_STATUS_BUSSTATE(0x01UL);

    /* Wait for synchronization */
    while((SERCOM2_REGS->I2CM.SERCOM_SYNCBUSY) != 0U)
    {
        /* Do nothing */
    }
}


uint16_t SERCOM2_I2C_Write_Polled(uint8_t addr, uint8_t *buf, uint16_t len) {
    uint8_t flags = 0;
    uint16_t pos = 0;
    uint32_t timeout = I2C_TIMEOUT_CYCLES;

    // Step 0: Wait for IDLE with timeout
    while (((SERCOM2_REGS->I2CM.SERCOM_STATUS & SERCOM_I2CM_STATUS_BUSSTATE_Msk) >> SERCOM_I2CM_STATUS_BUSSTATE_Pos) != 0x1) {
        if (--timeout == 0U) {
            SERCOM2_I2C_Abort();
            return 0;
        }
    }

    // Step 1: Initialize transfer by writing to ADDR (7-bit address shifted left, R/W bit = 0 for write)
    SERCOM2_REGS->I2CM.SERCOM_ADDR = (addr << 1) | 0x0;

    // Step 2: Wait for MB or ERROR with timeout
    timeout = I2C_TIMEOUT_CYCLES;
    while (!(SERCOM2_REGS->I2CM.SERCOM_INTFLAG & (SERCOM_I2CM_INTFLAG_MB_Msk | SERCOM_I2CM_INTFLAG_ERROR_Msk))) {
        if (--timeout == 0U) {
            SERCOM2_I2C_Abort();
            return 0;
        }
    }

    if ((SERCOM2_REGS->I2CM.SERCOM_INTFLAG & SERCOM_I2CM_INTFLAG_ERROR_Msk) ||
        (SERCOM2_REGS->I2CM.SERCOM_STATUS & SERCOM_I2CM_STATUS_RXNACK_Msk)) {
        SERCOM2_I2C_Abort();
        return 0;
    }

    // Step 3: Write data bytes
    for (pos = 0; pos < len; pos++) {
        // Wait for MB (Master on Bus) flag to be set
        while ((SERCOM2_REGS->I2CM.SERCOM_INTFLAG & SERCOM_I2CM_INTFLAG_MB_Msk) == 0) {
            // Check for NACK or Bus Error
            if ((SERCOM2_REGS->I2CM.SERCOM_STATUS & SERCOM_I2CM_STATUS_RXNACK_Msk) ||
                (SERCOM2_REGS->I2CM.SERCOM_INTFLAG & SERCOM_I2CM_INTFLAG_ERROR_Msk)) {
                SERCOM2_I2C_Abort();
                return pos;
            }
        }

        // Check for arbitration loss or bus error
        if ((SERCOM2_REGS->I2CM.SERCOM_STATUS & SERCOM_I2CM_STATUS_ARBLOST_Msk) ||
            (SERCOM2_REGS->I2CM.SERCOM_INTFLAG & SERCOM_I2CM_INTFLAG_ERROR_Msk)) {
            SERCOM2_I2C_Abort();
            return pos;
        }

        // Write data byte (writing to SERCOM_DATA clears the MB flag)
        SERCOM2_REGS->I2CM.SERCOM_DATA = buf[pos];
    }
    
    // Wait for final byte transmission to complete (MB flag set)
    while ((SERCOM2_REGS->I2CM.SERCOM_INTFLAG & SERCOM_I2CM_INTFLAG_MB_Msk) == 0) {
        if ((SERCOM2_REGS->I2CM.SERCOM_STATUS & SERCOM_I2CM_STATUS_RXNACK_Msk) ||
            (SERCOM2_REGS->I2CM.SERCOM_INTFLAG & SERCOM_I2CM_INTFLAG_ERROR_Msk)) {
            SERCOM2_I2C_Abort();
            return pos;
        }
    }

    // Step 4: Issue stop condition (CMD = 0x3) and return state back to idle
    SERCOM2_REGS->I2CM.SERCOM_CTRLB = (SERCOM2_REGS->I2CM.SERCOM_CTRLB & ~SERCOM_I2CM_CTRLB_CMD_Msk) | SERCOM_I2CM_CTRLB_CMD(0x3);
    while ((SERCOM2_REGS->I2CM.SERCOM_SYNCBUSY) != 0) {
        // Wait for synchronization
    }

    // Wait for the state machine to return to IDLE (0b01)
    while ((SERCOM2_REGS->I2CM.SERCOM_STATUS & SERCOM_I2CM_STATUS_BUSSTATE_Msk) != SERCOM_I2CM_STATUS_BUSSTATE(0x01UL)) {
        // Wait for IDLE
    }

    return pos;
}

uint16_t SERCOM2_I2C_Read_Polled(uint8_t addr, uint8_t *buf, uint16_t len) {
    uint16_t pos = 0;
    
    // Step 0: Wait for the bus to become idle
    while ((SERCOM2_REGS->I2CM.SERCOM_STATUS & SERCOM_I2CM_STATUS_BUSSTATE_Msk) != SERCOM_I2CM_STATUS_BUSSTATE(0x01UL)) {
        // Wait for IDLE state
    }

    // Step 1: Initialize transfer by writing address with R/W bit = 1 (Read)
    SERCOM2_REGS->I2CM.SERCOM_ADDR = (addr << 1) | 0x1;

    // Step 2 & 3: Read data bytes
    for (pos = 0; pos < len; pos++) {
        // Wait for SB (Client on Bus / Data Ready) flag
        while ((SERCOM2_REGS->I2CM.SERCOM_INTFLAG & SERCOM_I2CM_INTFLAG_SB_Msk) == 0) {
            if ((SERCOM2_REGS->I2CM.SERCOM_INTFLAG & SERCOM_I2CM_INTFLAG_ERROR_Msk) ||
                (SERCOM2_REGS->I2CM.SERCOM_STATUS & SERCOM_I2CM_STATUS_ARBLOST_Msk)) {
                SERCOM2_I2C_Abort();
                return pos;
            }
        }

        // If this is the last byte, we need to prepare NACK and STOP before reading the final byte
        if (pos == len - 1) {
            // Set ACKACT to 1 (NACK) for the final read
            SERCOM2_REGS->I2CM.SERCOM_CTRLB |= SERCOM_I2CM_CTRLB_ACKACT_Msk;
            
            // Issue STOP command (CMD = 0x3)
            SERCOM2_REGS->I2CM.SERCOM_CTRLB = (SERCOM2_REGS->I2CM.SERCOM_CTRLB & ~SERCOM_I2CM_CTRLB_CMD_Msk) | SERCOM_I2CM_CTRLB_CMD(0x3);
            while ((SERCOM2_REGS->I2CM.SERCOM_SYNCBUSY) != 0);
        }

        // Read data from SERCOM_DATA (in Smart Mode, reading this automatically sends ACK or NACK based on ACKACT)[cite: 11]
        buf[pos] = SERCOM2_REGS->I2CM.SERCOM_DATA;
    }

    // Wait for the state machine to return to IDLE
    while ((SERCOM2_REGS->I2CM.SERCOM_STATUS & SERCOM_I2CM_STATUS_BUSSTATE_Msk) != SERCOM_I2CM_STATUS_BUSSTATE(0x01UL)) {
        // Wait for IDLE
    }

    return pos;
}

void SERCOM2_I2C_Abort() {
    // turn it off and on again
    SERCOM2_REGS->I2CM.SERCOM_CTRLA &= ~SERCOM_I2CM_CTRLA_ENABLE_Msk;
    while((SERCOM2_REGS->I2CM.SERCOM_SYNCBUSY) != 0);

    SERCOM2_REGS->I2CM.SERCOM_CTRLA |= SERCOM_I2CM_CTRLA_ENABLE_Msk;
    while((SERCOM2_REGS->I2CM.SERCOM_SYNCBUSY) != 0);

    // reinitialize state to idle
    SERCOM2_REGS->I2CM.SERCOM_STATUS = (uint16_t)SERCOM_I2CM_STATUS_BUSSTATE(0x01UL);
    while((SERCOM2_REGS->I2CM.SERCOM_SYNCBUSY) != 0);    
}