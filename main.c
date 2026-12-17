#include "dp1.h"
#include "platform/init.h"
#include "platform/usart.h"
#include <stdio.h>
#include "platform/platform.h"

static const char banner_top[] =
"\033[2J\033[1;1H"
"+----------------------------------------------------------------+\r\n"
"| EEE 158: Electrical and Electronics Engineering Laboratory V   |\r\n"
"|          Academic Year 2026-2027, Semester 1                   |\r\n"
"|                                                                |\r\n"
"| Machine Problem 2                                              |\r\n"
"|                                                                |\r\n"
"| Author:  Franz Elienai S. Briones                              |\r\n"
"| Date:    17 December 2026                                      |\r\n"
"+----------------------------------------------------------------+\r\n";

// Program state data
typedef struct prog_state_type
{
	uint16_t tx_flags;
	unsigned int state_id;

	// Transmit stuff
	struct platform_ro_buf_desc tx_desc[5];
	uint16_t tx_nr_desc;
	char tx_buf[1024];
	unsigned int tx_buf_len;

	// Receiver stuff
	struct platform_usart_recv_data_type rx_info;
	char rx_buf[16];

    SystemMode_t system_mode;
    MotorDirection_t set_motor_direction;
    int trip_reason;
    int set_speed;
    int curr_speed;
    MotorDirection_t curr_motor_direction;
} prog_state_t;

static const char *mode_str(SystemMode_t m) {
    switch (m) {
        case MODE_TRIPPED: return "Tripped";
        case MODE_LOCAL:   return "Local";
        default:           return "Remote";
    }
}

static const char *dir_str(MotorDirection_t d) {
    // Map your enum values cleanly to "OFF", "CW", "CCW"
    if (d == DIR_CW)  return "CW";
    if (d == DIR_CCW) return "CCW";
    return "OFF";
}

static const char *trip_str(int reason) {
    if (reason == 1) return "External";
    return "None";
}

static bool prev_valid = false;
static SystemMode_t prev_mode;
static MotorDirection_t prev_set_dir;
static int prev_trip;
static int prev_set_spd;
static int prev_curr_spd;
static MotorDirection_t prev_curr_dir;
static SystemMode_t last_mode = (SystemMode_t)0xFF;

#define IO_EXPANDER1_ADDR 0x25U // LEDs (outputs)
#define IO_EXPANDER2_ADDR 0x24U // Joystick + SW1..SW3 (inputs, active-low)

#define MCP_REG_IODIR     0x00U
#define MCP_REG_GPPU      0x06U
#define MCP_REG_GPIO      0x09U
#define MCP_REG_OLAT      0x0AU

// Active-low bit masks on Expander 2 (0x24)
#define EXP2_JOY_LEFT_Msk  (1U << 1) // LOCAL.CCW
#define EXP2_JOY_RIGHT_Msk (1U << 3) // LOCAL.CW
#define EXP2_JOY_PUSH_Msk  (1U << 4) // Local <-> Remote toggle
#define EXP2_SW2_Msk       (1U << 6) // Replaces PB_CNANO


static bool terminal_active = true;
static uint32_t last_keypress_ms = 0;

static uint8_t exp2_debounced_state = 0xFFU; // 1 = released, 0 = pressed
static uint8_t exp2_prev_state      = 0xFFU;

static void prog_loop_do_one_tx(prog_state_t *ps)
{
	if (platform_usart_cdc_tx_busy()) {
		ps->tx_flags |= 0x8000;
		return;
	}
	ps->tx_flags &= ~0x8000;
	if (ps->tx_flags == 0) {
		return;
	}

	ps->tx_nr_desc = 0;

	if ((ps->tx_flags & 0x0001) != 0) {
		ps->tx_flags &= ~0x0001;

		ps->tx_buf_len = snprintf(
            ps->tx_buf, sizeof(ps->tx_buf),
            "%s"
            "Mode: %-7s | SetDir: %-3s | Trip: %-8s | SetSpd: %3d%% | CurrSpd: %4d%% | ActDir: %-3s\r\n",
            banner_top,
            mode_str(ps->system_mode),
            dir_str(ps->set_motor_direction),
            trip_str(ps->trip_reason),
            ps->set_speed,
            ps->curr_speed,
            dir_str(ps->curr_motor_direction)
        );

		prev_mode = ps->system_mode;
        prev_set_dir = ps->set_motor_direction;
        prev_trip = ps->trip_reason;
        prev_set_spd = ps->set_speed;
        prev_curr_spd = ps->curr_speed;
        prev_curr_dir = ps->curr_motor_direction;
        prev_valid = true;

        ps->tx_desc[ps->tx_nr_desc].buf = ps->tx_buf;
        ps->tx_desc[ps->tx_nr_desc].len = ps->tx_buf_len;
        ps->tx_nr_desc += 1;
	} else if ((ps->tx_flags & 0x0002U) != 0U) {                // update only when something has changed   
        ps->tx_flags &= ~0x0002U;
        ps->tx_buf_len = 0;

        if (!prev_valid || ps->system_mode != prev_mode) {
            ps->tx_buf_len += (unsigned int)snprintf(
                ps->tx_buf + ps->tx_buf_len, sizeof(ps->tx_buf) - ps->tx_buf_len,
                "\033[10;7H%-7s", mode_str(ps->system_mode)
            );
            prev_mode = ps->system_mode;
        }
        if (!prev_valid || ps->set_motor_direction != prev_set_dir) {
            ps->tx_buf_len += (unsigned int)snprintf(
                ps->tx_buf + ps->tx_buf_len, sizeof(ps->tx_buf) - ps->tx_buf_len,
                "\033[10;25H%-3s", dir_str(ps->set_motor_direction)
            );
            prev_set_dir = ps->set_motor_direction;
        }
        if (!prev_valid || ps->trip_reason != prev_trip) {
            ps->tx_buf_len += (unsigned int)snprintf(
                ps->tx_buf + ps->tx_buf_len, sizeof(ps->tx_buf) - ps->tx_buf_len,
                "\033[10;37H%-8s", trip_str(ps->trip_reason)
            );
            prev_trip = ps->trip_reason;
        }
        if (!prev_valid || ps->set_speed != prev_set_spd) {
            ps->tx_buf_len += (unsigned int)snprintf(
                ps->tx_buf + ps->tx_buf_len, sizeof(ps->tx_buf) - ps->tx_buf_len,
                "\033[10;56H%3d%%", ps->set_speed
            );
            prev_set_spd = ps->set_speed;
        }
        if (!prev_valid || ps->curr_speed != prev_curr_spd) {
            ps->tx_buf_len += (unsigned int)snprintf(
                ps->tx_buf + ps->tx_buf_len, sizeof(ps->tx_buf) - ps->tx_buf_len,
                "\033[10;72H%4d%%", ps->curr_speed
            );
            prev_curr_spd = ps->curr_speed;
        }
        if (!prev_valid || ps->curr_motor_direction != prev_curr_dir) {
            ps->tx_buf_len += (unsigned int)snprintf(
                ps->tx_buf + ps->tx_buf_len, sizeof(ps->tx_buf) - ps->tx_buf_len,
                "\033[10;88H%-3s", dir_str(ps->curr_motor_direction)
            );
            prev_curr_dir = ps->curr_motor_direction;
        }
        prev_valid = true;

        if (ps->tx_buf_len > 0U) {
            ps->tx_desc[ps->tx_nr_desc].buf = ps->tx_buf;
            ps->tx_desc[ps->tx_nr_desc].len = ps->tx_buf_len;
            ps->tx_nr_desc += 1;
        }
    }

	if (ps->tx_nr_desc > 0) {
		platform_usart_cdc_send_async(&ps->tx_desc[0], ps->tx_nr_desc);
		ps->tx_flags |= 0x8000;
	}
}

static void prog_loop_do_one_rx(prog_state_t *ps)
{
	switch (ps->state_id) {
	case 0:
		if (platform_usart_cdc_recv_async(ps->rx_buf, sizeof(ps->rx_buf))) {
			ps->state_id += 1;
		}
		break;
	case 1:
		if (platform_usart_cdc_recv_get(&ps->rx_info)) {
			ps->state_id += 1;
		} else {
			break;
		}
	case 2:
		if ((ps->tx_flags & 0x8000) != 0) {
			break;
		}

		if (ps->rx_info.len > 0) {
			char c = ps->rx_info.buf[0];

			// Refresh: <Ctrl>+E
			if (c == 0x05) {
                last_keypress_ms = system_ticks_ms;
                terminal_active = true;
                ps->tx_flags |= 0x0001;
            } else if (terminal_active) {
                last_keypress_ms = system_ticks_ms;

                if (sys_mode == MODE_REMOTE) { // D3.3, D4, D5
                    if (c == ' ') {
                        requested_dir = DIR_OFF;
                        remote_speed_pct = 0;
                        remote_speed_rpm = 0.0f;
                    } else if (c == '\033' && ps->rx_info.len >= 3 && ps->rx_info.buf[1] == '[') {
                        char dir = ps->rx_info.buf[2];
                        if (requested_dir != DIR_OFF){
                            if (dir == 'A') {        // UP arrow: +10%, no wrap-around
                                remote_speed_pct = (remote_speed_pct <= 90) ? (remote_speed_pct + 10) : 100;
                                remote_speed_rpm = ((float)remote_speed_pct / 100.0f) * (float)MAX_SPEED_RPM;
                            } else if (dir == 'B') { // DOWN arrow: -10%, no wrap-around
                                remote_speed_pct = (remote_speed_pct >= 10) ? (remote_speed_pct - 10) : 0;
                                remote_speed_rpm = ((float)remote_speed_pct / 100.0f) * (float)MAX_SPEED_RPM;
                            }
                        }
                        if (dir == 'C') { // RIGHT arrow: CW
                            requested_dir = DIR_CW;
                        } else if (dir == 'D') { // LEFT arrow: CCW
                            requested_dir = DIR_CCW;
                        }
                    }
                }
            }
		}

		ps->state_id = 0;
		break;
	default:
		platform_do_sys_reset();
	}
}

static void update_USART_data(prog_state_t *ps) {
    ps->system_mode          = sys_mode;
    ps->set_motor_direction  = requested_dir;
    ps->trip_reason          = (sys_mode == MODE_TRIPPED) ? 1 : 0;
    ps->curr_motor_direction = active_dir;

    int set_pct;
    if (sys_mode == MODE_TRIPPED){
        set_pct = 0;
    }
    else if (sys_mode == MODE_REMOTE) {
        set_pct = remote_speed_pct;
    } else {
        set_pct = (int)(((pot_speed_rpm * 100.0f) / (float)MAX_SPEED_RPM) + 0.5f);
    }
    if (set_pct < 0)   set_pct = 0;
    if (set_pct > 100) set_pct = 100;
    ps->set_speed = set_pct;

    // -100% for CW, +100% for CCW
    int ramp_pct = (int)(((current_rpm * 100.0f) / (float)MAX_SPEED_RPM) + 0.5f);
    if (ramp_pct < 0)   ramp_pct = 0;
    if (ramp_pct > 100) ramp_pct = 100;
    if (active_dir == DIR_CW && ramp_pct > 0) {
        ramp_pct = -ramp_pct;
    }
    ps->curr_speed = ramp_pct;

    if (sys_mode != last_mode) {
        last_mode = sys_mode;
        ps->tx_flags |= 0x0002;
    }

    bool is_val_updated =
        (ps->set_motor_direction != prev_set_dir) ||
        (ps->system_mode != prev_mode) ||
        (ps->trip_reason != prev_trip) ||
        (ps->set_speed != prev_set_spd) ||
        (ps->curr_speed != prev_curr_spd) ||
        (ps->curr_motor_direction != prev_curr_dir);

    if (is_val_updated) {
        ps->tx_flags |= 0x0002;
    }
}

void Update_Indicators(void) {
    if (sys_mode == MODE_TRIPPED) {
        PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = DRV_EN_PIN;
        Set_Rgb(false, false, false);
        return;
    }

    if (active_dir != DIR_OFF) {
        // Motor enabled (DRV.EN = 1) in Local or Remote
        PORT_SEC_REGS->GROUP[1].PORT_OUTSET = DRV_EN_PIN;

        if (current_rpm >= MIN_SPEED_RPM) {
            // CCW or CW running: Red, continuous
            Set_Rgb(true, false, false);
        } else {
            // Zero-speed with DRV.EN = 1: 750 ms Red, 250 ms Yellow (Red + Green)
            uint32_t phase_ms = system_ticks_ms % 1000U;
            if (phase_ms < 750U) {
                Set_Rgb(true, false, false); // Red
            } else {
                Set_Rgb(true, true, false);  // Yellow (Red + Green)
            }
        }
    } else {
        // Motor disabled / OFF (DRV.EN = 0)
        PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = DRV_EN_PIN;

        if (sys_mode == MODE_REMOTE) {
            if (terminal_active) {
                // Remote + Present + OFF: Cyan (Green + Blue), continuous
                Set_Rgb(false, true, true);
            } else {
                // Remote + Absent + OFF: Blue, blink at 1 Hz (500 ms ON / 500 ms OFF)
                bool blue_on = (((system_ticks_ms / 500U) & 1U) == 0U);
                Set_Rgb(false, false, blue_on);
            }
        } else {
            // Local + OFF: Green, continuous
            Set_Rgb(false, true, false);
        }
    }
}

static void i2c_init_delay(void) {
    for (volatile uint32_t d = 0; d < 25000U; d++) {
        asm("nop");
    }
}

static void Expander_Initialize(void) {
    uint8_t tx_buf[2];

    // Expander 1 (0x25): all outputs, all LEDs OFF
    tx_buf[0] = MCP_REG_IODIR;
    tx_buf[1] = 0x00U;
    SERCOM2_I2C_Write_Polled(IO_EXPANDER1_ADDR, tx_buf, 2);
    i2c_init_delay();

    tx_buf[0] = MCP_REG_OLAT;
    tx_buf[1] = 0xFFU;
    SERCOM2_I2C_Write_Polled(IO_EXPANDER1_ADDR, tx_buf, 2);
    i2c_init_delay();

    // Expander 2 (0x24): single sequential write for regs 0x00..0x06
    // IODIR=0xFF, IPOL=0x00, GPINTEN=0x00, DEFVAL=0x00, INTCON=0x00, IOCON=0x00, GPPU=0xFF
    uint8_t exp2_cfg[8] = {
        MCP_REG_IODIR, 0xFFU, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0xFFU
    };
    SERCOM2_I2C_Write_Polled(IO_EXPANDER2_ADDR, exp2_cfg, sizeof(exp2_cfg));
    i2c_init_delay();
}
static void Expander_Poll_Debounced(void) {
    static uint32_t last_poll_ms = 0U;
    static uint8_t prev_raw = 0xFFU;

    if ((system_ticks_ms - last_poll_ms) < 5U) {
        return;
    }
    last_poll_ms = system_ticks_ms;

    uint8_t reg = MCP_REG_GPIO;
    uint8_t raw = 0xFFU;
    if (SERCOM2_I2C_Write_Polled(IO_EXPANDER2_ADDR, &reg, 1) == 1U) {
        // Give ESP32 FreeRTOS slave task ~150 us to arm TX FIFO after pointer write
        for (volatile uint16_t d = 0; d < 400U; d++) {
            asm("nop");
        }
        if (SERCOM2_I2C_Read_Polled(IO_EXPANDER2_ADDR, &raw, 1) == 1U) {
            if (raw == prev_raw) {
                exp2_prev_state      = exp2_debounced_state;
                exp2_debounced_state = raw;
            }
            prev_raw = raw;
        }
    }
}

int main(int argc, char** argv) {
    GCLK_REGS->GCLK_PCHCTRL[24] = GCLK_PCHCTRL_CHEN_Msk | GCLK_PCHCTRL_GEN_GCLK0; // TC2
    while ((GCLK_REGS->GCLK_PCHCTRL[24] & GCLK_PCHCTRL_CHEN_Msk) == 0);
    
    platform_init_early();
    EIC_Initialize();
    platform_usart_cdc_init();
    platform_init_late();
    
    GPIO_init();
    SERCOM2_I2C_Initialize();
    Expander_Initialize();
    TC0_Initialize();
    TC1_Initialize();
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
    
    uint32_t last_pot_ms = 0;

    prog_state_t ps;                               // USART init
    int evt = 0;
    
    memset(&ps, 0, sizeof(ps));

    last_keypress_ms = system_ticks_ms;
    int last_update_ms = system_ticks_ms;
    ps.tx_flags = 0x0001;

    // Let TC1 capture at least 2 full 3.74 kHz cycles (~0.6 ms) before checking boot state
    uint32_t boot_wait = system_ticks_ms;
    while ((system_ticks_ms - boot_wait) < 3U) {
        asm("nop");
    }

    if (BOOT_LOCAL_IF_OK){
        if (Trip_Is_Asserted()) Enter_Tripped();   // A1
        else                    Enter_Local();     // A1.1
        update_USART_data(&ps);
    }
    else {
        Enter_Tripped();                           // A1
        update_USART_data(&ps);
    }
    
    while(1){
        uint32_t now_ms = system_ticks_ms;

        if(terminal_active && (now_ms - last_keypress_ms > 15000)) {             // C2
            terminal_active = false;
            ps.tx_flags &= ~(0x0001 | 0x0002); // Clear update flags
        }
        
        prog_loop_do_one_rx(&ps);
        Expander_Poll_Debounced();
        
        if ((sys_mode == MODE_LOCAL || sys_mode == MODE_REMOTE) && Trip_Is_Asserted()) {
            Enter_Tripped();
            update_USART_data(&ps);
        }

        evt = platform_evt_get();
		if ((evt & PLATFORM_EVT_PB_PRESS) != 0) {
			ps.tx_flags |= 0x0001;
		}

        // MILESTONE A2: nTRIP is checked on every pass

        if (sys_mode == MODE_TRIPPED) {
            // MILESTONE A3: 2 Hz blink, commands ignored
            if ((((now_ms - trip_start_ms) / 250) & 1) == 0) {
                PORT_SEC_REGS->GROUP[0].PORT_OUTSET = LED_CNANO_PIN;
            } else {
                PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = LED_CNANO_PIN;
            }
            btn_sw1.press_event = false;
            btn_sw3.press_event = false;
            btn_pb.press_event = false;
            bool sw2_pressed = ((exp2_prev_state & EXP2_SW2_Msk) != 0U) && ((exp2_debounced_state & EXP2_SW2_Msk) == 0U);
    
            // MILESTONE A4: leave Tripped only on a fresh press while nTRIP is clear
            if (sw2_pressed) {
                exp2_prev_state &= ~EXP2_SW2_Msk; // Consume edge immediately
            }

            if (sw2_pressed && !Trip_Is_Asserted()) {
                Enter_Local();
                update_USART_data(&ps);
            }
        }
        else if (sys_mode == MODE_LOCAL) { // MILESTONE A5: MODE_LOCAL
            bool joy_ccw = (exp2_debounced_state & EXP2_JOY_LEFT_Msk) == 0U;
            bool joy_cw  = (exp2_debounced_state & EXP2_JOY_RIGHT_Msk) == 0U;
            bool sw2_pressed = ((exp2_prev_state & EXP2_SW2_Msk) != 0U) &&
                            ((exp2_debounced_state & EXP2_SW2_Msk) == 0U);

            if (sw2_pressed) {
                exp2_prev_state &= ~EXP2_SW2_Msk;
                requested_dir = DIR_OFF;
            } else if (joy_ccw && !joy_cw) {
                requested_dir = DIR_CCW;
            } else if (joy_cw && !joy_ccw) {
                requested_dir = DIR_CW;
            }
            update_USART_data(&ps);
            if (now_ms - last_pot_ms >= POT_SAMPLE_MS) {   // B2 / B3
                last_pot_ms = now_ms;
                pot_speed_rpm = Process_Potentiometer_Speed(ADC_Read_Potentiometer());
            }
            if (requested_dir == DIR_OFF) {
                pot_speed_rpm = 0.0f; 
            }

            bool joy_push = ((exp2_prev_state & EXP2_JOY_PUSH_Msk) != 0U) &&
                            ((exp2_debounced_state & EXP2_JOY_PUSH_Msk) == 0U);
            if (joy_push && !Trip_Is_Asserted() && active_dir == DIR_OFF) {
                exp2_prev_state &= ~EXP2_JOY_PUSH_Msk;
                Enter_Remote();
                update_USART_data(&ps);
            }
            Process_Speed_Ramp(now_ms);
            Update_Indicators();
            update_USART_data(&ps);
        }
        else if (sys_mode == MODE_REMOTE) { // C3: MODE_REMOTE
            Process_Speed_Ramp(now_ms);
            Update_Indicators();

            bool joy_push = ((exp2_prev_state & EXP2_JOY_PUSH_Msk) != 0U) &&
                            ((exp2_debounced_state & EXP2_JOY_PUSH_Msk) == 0U);
            if (joy_push && !Trip_Is_Asserted() && active_dir == DIR_OFF) {
                exp2_prev_state &= ~EXP2_JOY_PUSH_Msk;
                Enter_Local();
                update_USART_data(&ps);
            }
            update_USART_data(&ps);
        }

        if (terminal_active) {
            if(now_ms - last_update_ms >= 3000) {
                last_update_ms = now_ms;
                update_USART_data(&ps);
            }
			prog_loop_do_one_tx(&ps);
		} else {
			ps.tx_flags &= ~(0x0001 | 0x0002); // Clear update flags
			(void)platform_usart_cdc_tx_busy();
		}
    }
    return 1;
}