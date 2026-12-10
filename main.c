#include "dp1.h"

int main(int argc, char** argv) {
    GCLK_REGS->GCLK_PCHCTRL[24] = GCLK_PCHCTRL_CHEN_Msk | GCLK_PCHCTRL_GEN_GCLK0; // TC2
    while ((GCLK_REGS->GCLK_PCHCTRL[24] & GCLK_PCHCTRL_CHEN_Msk) == 0);

    GPIO_init();
    TC0_Initialize();
    TC2_Initialize();
    ADC_Initialize();

    // start from the current button levels so a held button is not seen as a new press
    Button_Init(&btn_pb,  (PORT_SEC_REGS->GROUP[0].PORT_IN & PIN_PB_CNANO) == 0);
    Button_Init(&btn_sw1, (PORT_SEC_REGS->GROUP[0].PORT_IN & PIN_SW1) == 0);
    Button_Init(&btn_sw3, (PORT_SEC_REGS->GROUP[0].PORT_IN & PIN_SW3) == 0);

    __DMB();
    __enable_irq();
    NVIC_SetPriority(TC0_IRQn, 2);   
    NVIC_EnableIRQ(TC0_IRQn);
    NVIC_SetPriority(TC2_IRQn, 3);
    NVIC_EnableIRQ(TC2_IRQn);

    if (BOOT_LOCAL_IF_OK){
        if (Trip_Is_Asserted()) Enter_Tripped();   // A1
        else                    Enter_Local();     // A1.1
    }
    else {
        Enter_Tripped();                           // A1
    }

    uint32_t last_pot_ms = 0;

    while(1){
        uint32_t now_ms = system_ticks_ms;

        Button_Update(&btn_pb,  (PORT_SEC_REGS->GROUP[0].PORT_IN & PIN_PB_CNANO) == 0, now_ms);
        Button_Update(&btn_sw1, (PORT_SEC_REGS->GROUP[0].PORT_IN & PIN_SW1) == 0, now_ms);
        Button_Update(&btn_sw3, (PORT_SEC_REGS->GROUP[0].PORT_IN & PIN_SW3) == 0, now_ms);

        // MILESTONE A2: nTRIP is checked on every pass
        if (sys_mode == MODE_LOCAL && Trip_Is_Asserted()) {
            Enter_Tripped();
        }

        if (sys_mode == MODE_TRIPPED) {
            // MILESTONE A3: 2 Hz blink, commands ignored
            if ((((now_ms - trip_start_ms) / 250) & 1) == 0) {
                PORT_SEC_REGS->GROUP[0].PORT_OUTSET = LED_CNANO_PIN;
            } else {
                PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = LED_CNANO_PIN;
            }
            btn_sw1.press_event = false;
            btn_sw3.press_event = false;

            // MILESTONE A4: leave Tripped only on a fresh press while nTRIP is clear
            if (btn_pb.press_event) {
                btn_pb.press_event = false;
                if (!Trip_Is_Asserted()) {
                    Enter_Local();
                }
            }   
        }
        else { // MILESTONE A5: MODE_LOCAL
            Process_B1_Interlock();

            if (now_ms - last_pot_ms >= POT_SAMPLE_MS) {   // B2 / B3
                last_pot_ms = now_ms;
                pot_speed_rpm = Process_Potentiometer_Speed(ADC_Read_Potentiometer());
            }

            Process_Speed_Ramp(now_ms);
            Update_Indicators();
        }
    }
    return (EXIT_SUCCESS);
}