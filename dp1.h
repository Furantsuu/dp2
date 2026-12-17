#ifndef dp1_base
#define dp1_base

#include <xc.h>
#include <stdbool.h>
#include <stdint.h>

// Stepper driver outputs
#define DRV_STEP_PIN    (1 << 20)  // PA20 (DRV.STEP)
#define DRV_DIR_PIN     (1 << 14)  // PA14 (DRV.DIR)
#define DRV_EN_PIN      (1 << 23)  // PB23 (DRV.EN)

// Inputs
#define DRV_nTRIP_PIN   (1 << 22)  // PB22 (DRV.nTRIP, active LOW)
#define PIN_PB_CNANO    (1 << 23)  // PA23 (active LOW)
#define PIN_SW1         (1 << 0)   // PA00 (SW1 = CCW, active LOW)
#define PIN_SW3         (1 << 1)   // PA01 (SW3 = CW,  active LOW)

// LEDs
#define LED_CNANO_PIN   (1 << 15)  // PA15
#define LED_R_PIN       (1 << 3)   // PA03
#define LED_G_PIN       (1 << 6)   // PA06
#define LED_B_PIN       (1 << 3)   // PB03

// Motion constants
#define MAX_SPEED_RPM         150.0f
#define MIN_SPEED_RPM         3.0f
#define RAMP_STEP_RPM         1.5f
#define RAMP_INTERVAL_MS      20UL
#define STEPS_PER_REV         400.0f      // 0.9 deg/step. Put the gear ratio in here if your spec has one
#define STEP_TIMER_HZ         3000000UL    // GCLK0 24 MHz / DIV8

#define POT_SAMPLE_MS         10UL
#define ADC_HYSTERESIS_COUNTS 6           // 16 mV / (3.3 V / 1024) = 4.97 counts, rounded up
#define SMOOTH_SPEED          0           // 0 = 5 speed levels (B3), 1 = linear speed (bonus)

#define DEBOUNCE_MS           20UL
#define DIR_LEVEL_CW          1           // DRV.DIR level for CW, flip if the shaft turns the wrong way
#define BOOT_LOCAL_IF_OK      1           // 1 = A1.1, boot into Local if nTRIP is clear. 0 = always boot Tripped

#define NTRIP_TC1_CLK_HZ        3000000UL
#define NTRIP_TARGET_FREQ_HZ    3740UL      
#define NTRIP_TOLERANCE_PCT     5UL
#define NTRIP_EDGE_TIMEOUT_MS   20U
#define NTRIP_NOMINAL_TICKS     (NTRIP_TC1_CLK_HZ / NTRIP_TARGET_FREQ_HZ)
#define NTRIP_MIN_PERIOD_TICKS  ((NTRIP_NOMINAL_TICKS * (100UL - NTRIP_TOLERANCE_PCT)) / 100UL)
#define NTRIP_MAX_PERIOD_TICKS  ((NTRIP_NOMINAL_TICKS * (100UL + NTRIP_TOLERANCE_PCT)) / 100UL)
#define NTRIP_TARGET_DUTY_X100  6700UL
#define NTRIP_MIN_DUTY_X100     6200U
#define NTRIP_MAX_DUTY_X100     7200U

#define NTRIP_LOSS_MS  20U

volatile uint32_t dbg_edges = 0, dbg_good = 0, dbg_rej = 0, dbg_missed_fall = 0;    // debug
volatile uint16_t dbg_bad_dt = 0, dbg_bad_h = 0;


static volatile bool ntrip_has_prev_rise = false;

typedef enum {
    MODE_TRIPPED,
    MODE_LOCAL,
    MODE_REMOTE             // C3
} SystemMode_t;

typedef enum {
    DIR_OFF = 0,
    DIR_CW,
    DIR_CCW
} MotorDirection_t;

typedef struct {
    bool     raw_last;       // last raw sample
    bool     stable;         // debounced level, true = pressed
    bool     press_event;    // set on a debounced press, cleared by the reader
    uint32_t last_change_ms;
} Button_t;

volatile MotorDirection_t active_dir = DIR_OFF;     // direction currently applied on DRV.DIR
volatile MotorDirection_t requested_dir = DIR_OFF;  // latched command from the buttons
volatile SystemMode_t sys_mode = MODE_TRIPPED;

volatile float target_rpm = 0.0f;
volatile float current_rpm = 0.0f;
volatile float pot_speed_rpm = 0.0f;
static int   remote_speed_pct = 0;     // 0..100 % (Milestone D5)
static float remote_speed_rpm = 0.0f;  // Scaled to 0..MAX_SPEED_RPM

volatile uint32_t system_ticks_ms = 0;
volatile uint32_t trip_start_ms = 0;   // blink phase reference, so every trip starts with the LED lit

// STEP generator state, shared with TC0_Handler
volatile uint16_t step_cc = 0;
volatile bool step_running = false;
static uint16_t step_cc_applied = 0;

static Button_t btn_pb, btn_sw1, btn_sw3; 

typedef struct {
    volatile uint16_t last_rise_cc;
    volatile uint16_t period_ticks;
    volatile uint16_t high_ticks;
    volatile uint32_t last_edge_ms;
    volatile uint32_t last_good_ms;     // new
    volatile bool     valid_cycle;      // now means "at least one good cycle seen"
} ntrip_pwm_t;

static volatile ntrip_pwm_t ntrip_pwm = {0};

/* ---------------------------------------------------------------- GPIO */

void GPIO_init(void){
    // Driver outputs: EN (PB23), STEP (PA20), DIR (PA14). STEP and DIR were never made outputs before.
    PORT_SEC_REGS->GROUP[1].PORT_DIRSET = DRV_EN_PIN;
    PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = DRV_EN_PIN;
    PORT_SEC_REGS->GROUP[0].PORT_DIRSET = DRV_STEP_PIN | DRV_DIR_PIN;
    PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = DRV_STEP_PIN | DRV_DIR_PIN;

    // nTRIP is driven by the motor circuit: input only, NO internal pull-up.
    // PWM pin for ntrip
    PORT_SEC_REGS->GROUP[1].PORT_DIRCLR = DRV_nTRIP_PIN;
    PORT_SEC_REGS->GROUP[1].PORT_PINCFG[22] = PORT_PINCFG_INEN_Msk | PORT_PINCFG_PMUXEN_Msk;
    PORT_SEC_REGS->GROUP[1].PORT_PMUX[11] = (PORT_SEC_REGS->GROUP[1].PORT_PMUX[11] & ~PORT_PMUX_PMUXE_Msk) | PORT_PMUX_PMUXE_A;

    // LEDs
    PORT_SEC_REGS->GROUP[0].PORT_DIRSET = LED_CNANO_PIN | LED_R_PIN | LED_G_PIN;
    PORT_SEC_REGS->GROUP[1].PORT_DIRSET = LED_B_PIN;
    PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = LED_CNANO_PIN | LED_R_PIN | LED_G_PIN;
    PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = LED_B_PIN;

    // Curiosity Nano push button (PA23), pull-up, pressed = LOW
    PORT_SEC_REGS->GROUP[0].PORT_DIRCLR = PIN_PB_CNANO;
    PORT_SEC_REGS->GROUP[0].PORT_PINCFG[23] = PORT_PINCFG_INEN_Msk | PORT_PINCFG_PULLEN_Msk;
    PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PIN_PB_CNANO;

    // SW1 / SW3, pull-up, pressed = LOW
    PORT_SEC_REGS->GROUP[0].PORT_DIRCLR = PIN_SW1 | PIN_SW3;
    PORT_SEC_REGS->GROUP[0].PORT_PINCFG[0] = PORT_PINCFG_INEN_Msk | PORT_PINCFG_PULLEN_Msk;
    PORT_SEC_REGS->GROUP[0].PORT_PINCFG[1] = PORT_PINCFG_INEN_Msk | PORT_PINCFG_PULLEN_Msk;
    PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PIN_SW1 | PIN_SW3;
}

static bool Trip_Check_Once(void) {
    __disable_irq();
    uint32_t now_ms    = system_ticks_ms;
    uint32_t last_good = ntrip_pwm.last_good_ms;
    bool     ready     = ntrip_pwm.valid_cycle;
    __enable_irq();

    return !ready || (now_ms - last_good) > NTRIP_LOSS_MS;
}

static bool Trip_Is_Asserted(void) {
    return Trip_Check_Once();
}

static void Set_Rgb(bool r, bool g, bool b) {
    if (r) PORT_SEC_REGS->GROUP[0].PORT_OUTSET = LED_R_PIN; else PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = LED_R_PIN;
    if (g) PORT_SEC_REGS->GROUP[0].PORT_OUTSET = LED_G_PIN; else PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = LED_G_PIN;
    if (b) PORT_SEC_REGS->GROUP[1].PORT_OUTSET = LED_B_PIN; else PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = LED_B_PIN;
}

static void Set_Dir_Pin(MotorDirection_t d) {
    bool high = (d == DIR_CW) ? (DIR_LEVEL_CW != 0) : (DIR_LEVEL_CW == 0);
    if (high) PORT_SEC_REGS->GROUP[0].PORT_OUTSET = DRV_DIR_PIN;
    else      PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = DRV_DIR_PIN;
}

/* ------------------------------------------------------------- Buttons */

static void Button_Init(Button_t *b, bool raw) {
    b->raw_last = raw;
    b->stable = raw;
    b->press_event = false;
    b->last_change_ms = 0;
}

// raw = true while physically pressed. A press is reported once, after the level has been stable for DEBOUNCE_MS.
static void Button_Update(Button_t *b, bool raw, uint32_t now_ms) {
    if (raw != b->raw_last) {
        b->raw_last = raw;
        b->last_change_ms = now_ms;
    } else if (raw != b->stable && (now_ms - b->last_change_ms) >= DEBOUNCE_MS) {
        b->stable = raw;
        if (raw) b->press_event = true;
    }
}

/* -------------------------------------------------------------- Timers */

// TC2: 1 ms system tick
void __attribute__((interrupt())) TC2_Handler(void) {
    if (TC2_REGS->COUNT16.TC_INTFLAG & TC_INTFLAG_MC0_Msk)
    {
        system_ticks_ms++;
        TC2_REGS->COUNT16.TC_INTFLAG = TC_INTFLAG_MC0_Msk;
    }
}

// TC0: STEP generator. Every match is one half period, so toggling STEP gives a 50% duty square wave.
void __attribute__((interrupt())) TC0_Handler(void) {
    TC0_REGS->COUNT16.TC_INTFLAG = TC_INTFLAG_MC0_Msk;
    if (!step_running) return;

    PORT_SEC_REGS->GROUP[0].PORT_OUTTGL = DRV_STEP_PIN;

    uint16_t cc = step_cc;
    if (cc != step_cc_applied) {
        step_cc_applied = cc;
        TC0_REGS->COUNT16.TC_CC[0] = cc;
    }
}

static void TC0_Initialize(void) {
    MCLK_REGS->MCLK_APBCMASK |= MCLK_APBCMASK_TC0_Msk;
    GCLK_REGS->GCLK_PCHCTRL[TC0_GCLK_ID] = GCLK_PCHCTRL_CHEN_Msk | GCLK_PCHCTRL_GEN_GCLK0;
    while ((GCLK_REGS->GCLK_PCHCTRL[TC0_GCLK_ID] & GCLK_PCHCTRL_CHEN_Msk) == 0);

    TC0_REGS->COUNT16.TC_CTRLA = TC_CTRLA_SWRST_Msk;
    while (TC0_REGS->COUNT16.TC_SYNCBUSY & TC_SYNCBUSY_SWRST_Msk);

    TC0_REGS->COUNT16.TC_CTRLA = TC_CTRLA_MODE_COUNT16 | TC_CTRLA_PRESCALER_DIV8 | TC_CTRLA_PRESCSYNC_PRESC;
    TC0_REGS->COUNT16.TC_WAVE = TC_WAVE_WAVEGEN_MFRQ;   // counter resets on CC0 match
    TC0_REGS->COUNT16.TC_CC[0] = 0xFFFF;
    while (TC0_REGS->COUNT16.TC_SYNCBUSY);

    TC0_REGS->COUNT16.TC_INTENSET = TC_INTENSET_MC0_Msk;
    // left disabled, Step_Update() starts it
}

volatile uint32_t tc1_hit_count = 0;
volatile uint16_t tc1_last_cap  = 0;
volatile bool     tc1_last_pin  = false;

static void TC1_Initialize(void) {
    MCLK_REGS->MCLK_APBCMASK |= MCLK_APBCMASK_TC1_Msk;
    GCLK_REGS->GCLK_PCHCTRL[TC1_GCLK_ID] =
        GCLK_PCHCTRL_CHEN_Msk | GCLK_PCHCTRL_GEN_GCLK0;
    while ((GCLK_REGS->GCLK_PCHCTRL[TC1_GCLK_ID] & GCLK_PCHCTRL_CHEN_Msk) == 0U);

    TC1_REGS->COUNT16.TC_CTRLA = TC_CTRLA_SWRST_Msk;
    while (TC1_REGS->COUNT16.TC_SYNCBUSY & TC_SYNCBUSY_SWRST_Msk);

    ntrip_has_prev_rise = false;
    ntrip_pwm.period_ticks = 0;
    ntrip_pwm.high_ticks = 0;
    ntrip_pwm.last_edge_ms = 0;
    ntrip_pwm.valid_cycle = false;
    ntrip_pwm.last_good_ms = 0;

    // Free-running 16-bit counter at 24 MHz / 8 = 3 MHz
    TC1_REGS->COUNT16.TC_CTRLA =
        TC_CTRLA_MODE_COUNT16 |
        TC_CTRLA_PRESCALER_DIV8 |
        TC_CTRLA_PRESCSYNC_GCLK;

    TC1_REGS->COUNT16.TC_CTRLA |= TC_CTRLA_ENABLE_Msk;
    while (TC1_REGS->COUNT16.TC_SYNCBUSY & TC_SYNCBUSY_ENABLE_Msk);
}

static void TC2_Initialize(void) {
    MCLK_REGS->MCLK_APBCMASK |= MCLK_APBCMASK_TC2_Msk;

    TC2_REGS->COUNT16.TC_CTRLA = TC_CTRLA_SWRST_Msk;
    while (TC2_REGS->COUNT16.TC_SYNCBUSY & TC_SYNCBUSY_SWRST_Msk);

    TC2_REGS->COUNT16.TC_CTRLA = TC_CTRLA_MODE_COUNT16 | TC_CTRLA_PRESCALER_DIV64 | TC_CTRLA_PRESCSYNC_PRESC;
    TC2_REGS->COUNT16.TC_WAVE = TC_WAVE_WAVEGEN_MFRQ;
    TC2_REGS->COUNT16.TC_CC[0] = 375; // 1ms updated for raise PL of usart template

    while (TC2_REGS->COUNT16.TC_SYNCBUSY);

    TC2_REGS->COUNT16.TC_INTENSET = TC_INTENSET_MC0_Msk;

    TC2_REGS->COUNT16.TC_CTRLA |= TC_CTRLA_ENABLE_Msk;
    while (TC2_REGS->COUNT16.TC_SYNCBUSY & TC_SYNCBUSY_ENABLE_Msk);
}

static void EVSYS_Initialize_nTRIP(void) {
    MCLK_REGS->MCLK_APBCMASK |= MCLK_APBCMASK_EVSYS_Msk;

    EVSYS_SEC_REGS->EVSYS_USER[EVENT_ID_USER_TC1_EVU] = 0x01;
    EVSYS_SEC_REGS->CHANNEL[0].EVSYS_CHANNEL = 0x217;
}

static void EIC_Initialize(void) {
    MCLK_REGS->MCLK_APBAMASK |= MCLK_APBAMASK_EIC_Msk;

    // Ensure EIC is disabled before modifying enable-protected CONFIG0 / INTENSET
    EIC_SEC_REGS->EIC_CTRLA &= ~EIC_CTRLA_ENABLE_Msk;
    while (EIC_SEC_REGS->EIC_SYNCBUSY & EIC_SYNCBUSY_ENABLE_Msk);

    // 0xB = FILTEN6 (3-sample filter) | SENSE6 = 0x3 (BOTH edges)
    EIC_SEC_REGS->EIC_CONFIG0 =
        (EIC_SEC_REGS->EIC_CONFIG0 & ~(0xFUL << 24)) | (0xBUL << 24);
    EIC_SEC_REGS->EIC_INTFLAG = (1UL << 6);
    EIC_SEC_REGS->EIC_INTENSET = (1UL << 6);

    NVIC_ClearPendingIRQ(EIC_EXTINT_6_IRQn);
    NVIC_SetPriority(EIC_EXTINT_6_IRQn, 1);
    NVIC_EnableIRQ(EIC_EXTINT_6_IRQn);
}

static volatile bool ntrip_waiting_fall = false;

void __attribute__((interrupt())) EIC_EXTINT_6_Handler(void) {
    EIC_SEC_REGS->EIC_INTFLAG = (1UL << 6);
    dbg_edges++;

    TC1_REGS->COUNT16.TC_CTRLBSET = TC_CTRLBSET_CMD_READSYNC;
    while (TC1_REGS->COUNT16.TC_SYNCBUSY & TC_SYNCBUSY_COUNT_Msk);
    uint16_t now = (uint16_t)TC1_REGS->COUNT16.TC_COUNT;

    bool pin_high = (PORT_SEC_REGS->GROUP[1].PORT_IN & DRV_nTRIP_PIN) != 0U;
    ntrip_pwm.last_edge_ms = system_ticks_ms;

    if (pin_high) {
        if (ntrip_has_prev_rise) {
            if (ntrip_waiting_fall) {
                dbg_missed_fall++;                 // two rising edges with no falling edge between them
            } else {
                uint16_t dt = (uint16_t)(now - ntrip_pwm.last_rise_cc);
                uint16_t h  = ntrip_pwm.high_ticks;
                bool ok = false;
                if (dt >= NTRIP_MIN_PERIOD_TICKS && dt <= NTRIP_MAX_PERIOD_TICKS && h != 0U && h < dt) {
                    uint32_t duty = ((uint32_t)h * 10000U) / dt;
                    ok = (duty >= NTRIP_MIN_DUTY_X100 && duty <= NTRIP_MAX_DUTY_X100);
                }
                if (ok) {
                    ntrip_pwm.period_ticks = dt;
                    ntrip_pwm.last_good_ms = system_ticks_ms;
                    ntrip_pwm.valid_cycle  = true;
                    dbg_good++;
                } else {
                    dbg_rej++; dbg_bad_dt = dt; dbg_bad_h = h;
                }
            }
        }
        ntrip_pwm.last_rise_cc = now;
        ntrip_has_prev_rise    = true;
        ntrip_waiting_fall     = true;
    } else if (ntrip_has_prev_rise && ntrip_waiting_fall) {
        uint16_t dt = (uint16_t)(now - ntrip_pwm.last_rise_cc);
        if (dt > 50U && dt < 2000U) {
            ntrip_pwm.high_ticks = dt;
            ntrip_waiting_fall   = false;
        } else {
            ntrip_has_prev_rise = false;
            ntrip_waiting_fall  = false;
        }
    }
}

void __attribute__((interrupt())) TC1_Handler(void) {
    uint32_t intflag = TC1_REGS->COUNT16.TC_INTFLAG;

    if (intflag & TC_INTFLAG_OVF_Msk) {
        TC1_REGS->COUNT16.TC_INTFLAG = TC_INTFLAG_OVF_Msk;
        ntrip_has_prev_rise = false;
        ntrip_pwm.valid_cycle = false;
        return;
    }

    if (intflag & TC_INTFLAG_MC0_Msk) {
        uint16_t p = (uint16_t)TC1_REGS->COUNT16.TC_CC[0];
        TC1_REGS->COUNT16.TC_INTFLAG = TC_INTFLAG_MC0_Msk;

        if (!ntrip_has_prev_rise) {
            // Discard first partial interval before initial rising edge
            ntrip_has_prev_rise = true;
            ntrip_pwm.valid_cycle = false;
        } else if (p != 0U) {
            ntrip_pwm.period_ticks = p;
            ntrip_pwm.last_edge_ms = system_ticks_ms;
        }
    }

    if (intflag & TC_INTFLAG_MC1_Msk) {
        uint16_t h = (uint16_t)TC1_REGS->COUNT16.TC_CC[1];
        TC1_REGS->COUNT16.TC_INTFLAG = TC_INTFLAG_MC1_Msk;

        if (ntrip_has_prev_rise && h != 0U && ntrip_pwm.period_ticks != 0U) {
            ntrip_pwm.high_ticks = h;
            ntrip_pwm.valid_cycle = true;
            ntrip_pwm.last_edge_ms = system_ticks_ms;
        }
    }
}

/* ---------------------------------------------------------- STEP output */

static void Step_Update(float rpm) {
    float freq_hz = rpm * STEPS_PER_REV / 60.0f;
    uint32_t half_counts = (uint32_t)((float)STEP_TIMER_HZ / (2.0f * freq_hz));
    if (half_counts < 2)     half_counts = 2;
    if (half_counts > 65536) half_counts = 65536;
    step_cc = (uint16_t)(half_counts - 1);

    if (!step_running) {
        step_cc_applied = step_cc;
        TC0_REGS->COUNT16.TC_CC[0] = step_cc;
        TC0_REGS->COUNT16.TC_COUNT = 0;
        while (TC0_REGS->COUNT16.TC_SYNCBUSY);

        step_running = true;
        TC0_REGS->COUNT16.TC_CTRLA |= TC_CTRLA_ENABLE_Msk;
        while (TC0_REGS->COUNT16.TC_SYNCBUSY & TC_SYNCBUSY_ENABLE_Msk);
    }
}

static void Step_Stop(void) {
    if (step_running) {
        step_running = false;   // ISR ignores any match that is still pending
        TC0_REGS->COUNT16.TC_CTRLA &= ~TC_CTRLA_ENABLE_Msk;
        while (TC0_REGS->COUNT16.TC_SYNCBUSY & TC_SYNCBUSY_ENABLE_Msk);
    }
    PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = DRV_STEP_PIN;
}

/* ----------------------------------------------------------------- ADC */

static void ADC_Initialize(void) { // MILESTONE B2.1
    PORT_SEC_REGS->GROUP[1].PORT_DIRCLR = (1 << 2);                  // PB02 input
    PORT_SEC_REGS->GROUP[1].PORT_PINCFG[2] = PORT_PINCFG_PMUXEN_Msk; // enable mux
    PORT_SEC_REGS->GROUP[1].PORT_PMUX[1] = (PORT_SEC_REGS->GROUP[1].PORT_PMUX[1] & ~PORT_PMUX_PMUXE_Msk) | PORT_PMUX_PMUXE_B;

    MCLK_REGS->MCLK_APBCMASK |= MCLK_APBCMASK_ADC_Msk;
    GCLK_REGS->GCLK_PCHCTRL[ADC_GCLK_ID] = GCLK_PCHCTRL_CHEN_Msk | GCLK_PCHCTRL_GEN_GCLK0;
    while ((GCLK_REGS->GCLK_PCHCTRL[ADC_GCLK_ID] & GCLK_PCHCTRL_CHEN_Msk) == 0);

    ADC_REGS->ADC_CTRLA = ADC_CTRLA_SWRST_Msk;
    while (ADC_REGS->ADC_SYNCBUSY & ADC_SYNCBUSY_SWRST_Msk);

    ADC_REGS->ADC_CTRLC = ADC_CTRLC_RESSEL_10BIT;
    ADC_REGS->ADC_CTRLB = ADC_CTRLB_PRESCALER_DIV8;
    // INTVCC1 is VDDANA/2, which made the pot saturate at about half travel. INTVCC2 is the full VDDANA.
    ADC_REGS->ADC_REFCTRL = ADC_REFCTRL_REFSEL_INTVCC2;
    ADC_REGS->ADC_INPUTCTRL = ADC_INPUTCTRL_MUXPOS_AIN10 | ADC_INPUTCTRL_MUXNEG_AVSS;
    ADC_REGS->ADC_SAMPCTRL = ADC_SAMPCTRL_SAMPLEN(15);

    ADC_REGS->ADC_CTRLA |= ADC_CTRLA_ENABLE_Msk;
    while (ADC_REGS->ADC_SYNCBUSY & ADC_SYNCBUSY_ENABLE_Msk);
}

static uint16_t ADC_Read_Potentiometer(void) {
    static uint16_t last_value = 0;

    ADC_REGS->ADC_SWTRIG = ADC_SWTRIG_START_Msk;

    // bounded wait, so a stuck ADC can never freeze the main loop (and with it the nTRIP check)
    uint32_t guard = 100000UL;
    while (!(ADC_REGS->ADC_INTFLAG & ADC_INTFLAG_RESRDY_Msk) && --guard);

    if (guard) last_value = (uint16_t)ADC_REGS->ADC_RESULT;
    return last_value;
}

// B3: 5 speed levels (0, 25, 50, 75, 100 % of max) with hysteresis at every band edge
float Process_Potentiometer_Speed(uint16_t adc_val) {
    if(SMOOTH_SPEED){
        static uint16_t filtered_adc = 0;

        if (adc_val > (filtered_adc + ADC_HYSTERESIS_COUNTS)) {
            filtered_adc = adc_val - ADC_HYSTERESIS_COUNTS;
        } else if (filtered_adc > ADC_HYSTERESIS_COUNTS && adc_val < (filtered_adc - ADC_HYSTERESIS_COUNTS)) {
            filtered_adc = adc_val + ADC_HYSTERESIS_COUNTS;
        }

        float speed = ((float)filtered_adc / 1023.0f) * MAX_SPEED_RPM;
        if (speed < MIN_SPEED_RPM) speed = 0.0f;
        return speed;
    }
    else{
        static const uint16_t edge[4] = { 128, 384, 640, 896 };   // 12.5 / 37.5 / 62.5 / 87.5 % of 1024
        static uint8_t band = 0;

        // move up only once the reading is HYST above the edge, move down only once it is HYST below it
        while (band < 4 && adc_val >= (uint16_t)(edge[band] + ADC_HYSTERESIS_COUNTS)) band++;
        while (band > 0 && adc_val <  (uint16_t)(edge[band - 1] - ADC_HYSTERESIS_COUNTS)) band--;

        return MAX_SPEED_RPM * (float)band / 4.0f;
    }
}

/* -------------------------------------------------------- Mode changes */

// A1 / A2 / A6: stop at once (no ramp), driver disabled, no command kept
void Enter_Tripped(void){
    sys_mode = MODE_TRIPPED;

    Step_Stop();
    PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = DRV_EN_PIN;

    requested_dir = DIR_OFF;
    active_dir = DIR_OFF;
    current_rpm = 0.0f;
    target_rpm = 0.0f;

    Set_Rgb(false, false, false);                           // A3.2
    trip_start_ms = system_ticks_ms;
    PORT_SEC_REGS->GROUP[0].PORT_OUTSET = LED_CNANO_PIN;    // A3.3: blink starts lit
}

// B1: starts OFF, driver disabled, green
void Enter_Local(void){
    sys_mode = MODE_LOCAL;

    Step_Stop();
    PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = DRV_EN_PIN;

    requested_dir = DIR_OFF;
    active_dir = DIR_OFF;
    current_rpm = 0.0f;
    target_rpm = 0.0f;

    btn_sw1.press_event = false;
    btn_sw3.press_event = false;

    PORT_SEC_REGS->GROUP[0].PORT_OUTSET = LED_CNANO_PIN;    // A5: continuous outside Tripped
    Set_Rgb(false, true, false);
}

void Enter_Remote(void){
    sys_mode = MODE_REMOTE;

    Step_Stop();
    PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = DRV_EN_PIN;

    requested_dir = DIR_OFF;
    active_dir = DIR_OFF;
    current_rpm = 0.0f;
    target_rpm = 0.0f;

    PORT_SEC_REGS->GROUP[0].PORT_OUTSET = LED_CNANO_PIN;    // A5: continuous outside Tripped
    Set_Rgb(false, true, false);
}

/* ------------------------------------------------------ Local behaviour */

// B1 interlocked latch: PB = OFF, SW3 = CW, SW1 = CCW, both held = no change
void Process_B1_Interlock(void) {
    if (btn_pb.press_event) {
        btn_pb.press_event = false;
        btn_sw1.press_event = false;
        btn_sw3.press_event = false;
        requested_dir = DIR_OFF;
        return;
    }

    if (btn_sw3.press_event && !btn_sw1.stable) {
        requested_dir = DIR_CW;
    } else if (btn_sw1.press_event && !btn_sw3.stable) {
        requested_dir = DIR_CCW;
    }
    btn_sw1.press_event = false;
    btn_sw3.press_event = false;
}

void Process_Speed_Ramp(uint32_t now_ms) { // B2 / B4
    static uint32_t last_ramp_time = 0;

    if (now_ms - last_ramp_time < RAMP_INTERVAL_MS) {
        return;
    }
    last_ramp_time = now_ms;

    float active_setpoint_rpm = (sys_mode == MODE_REMOTE) ? remote_speed_rpm : pot_speed_rpm;

    // Only run at setpoint speed when applied direction matches requested; otherwise decelerate to 0 first
    if (requested_dir == DIR_OFF || requested_dir != active_dir) {
        target_rpm = 0.0f;
    } else {
        target_rpm = active_setpoint_rpm;
        if (target_rpm > MAX_SPEED_RPM) target_rpm = MAX_SPEED_RPM;
    }

    if (current_rpm < target_rpm) {
        current_rpm += RAMP_STEP_RPM;
        if (current_rpm > target_rpm) current_rpm = target_rpm;
    } else if (current_rpm > target_rpm) {
        current_rpm -= RAMP_STEP_RPM;
        if (current_rpm < target_rpm) current_rpm = target_rpm;
    }

    // DRV.DIR only changes at standstill
    if (current_rpm <= 0.0f && active_dir != requested_dir) {
        if (requested_dir != DIR_OFF) Set_Dir_Pin(requested_dir);
        active_dir = requested_dir;
    }

    if (active_dir != DIR_OFF && current_rpm >= MIN_SPEED_RPM) {
        Step_Update(current_rpm);
    } else {
        Step_Stop();
    }
}

// B1.1: ON (also while decelerating) = EN high + red, OFF = EN low + green


#endif

/* ----------------------------------------------------------------- main */

// int main(int argc, char** argv) {
//     GCLK_REGS->GCLK_PCHCTRL[24] = GCLK_PCHCTRL_CHEN_Msk | GCLK_PCHCTRL_GEN_GCLK0; // TC2
//     while ((GCLK_REGS->GCLK_PCHCTRL[24] & GCLK_PCHCTRL_CHEN_Msk) == 0);

//     GPIO_init();
//     TC0_Initialize();
//     TC2_Initialize();
//     ADC_Initialize();

//     // start from the current button levels so a held button is not seen as a new press
//     Button_Init(&btn_pb,  (PORT_SEC_REGS->GROUP[0].PORT_IN & PIN_PB_CNANO) == 0);
//     Button_Init(&btn_sw1, (PORT_SEC_REGS->GROUP[0].PORT_IN & PIN_SW1) == 0);
//     Button_Init(&btn_sw3, (PORT_SEC_REGS->GROUP[0].PORT_IN & PIN_SW3) == 0);

//     __DMB();
//     __enable_irq();
//     NVIC_SetPriority(TC0_IRQn, 2);   
//     NVIC_EnableIRQ(TC0_IRQn);
//     NVIC_SetPriority(TC2_IRQn, 3);
//     NVIC_EnableIRQ(TC2_IRQn);

//     if (BOOT_LOCAL_IF_OK){
//         if (Trip_Is_Asserted()) Enter_Tripped();   // A1
//         else                    Enter_Local();     // A1.1
//     }
//     else {
//         Enter_Tripped();                           // A1
//     }

//     uint32_t last_pot_ms = 0;

//     while(1){
//         uint32_t now_ms = system_ticks_ms;

//         Button_Update(&btn_pb,  (PORT_SEC_REGS->GROUP[0].PORT_IN & PIN_PB_CNANO) == 0, now_ms);
//         Button_Update(&btn_sw1, (PORT_SEC_REGS->GROUP[0].PORT_IN & PIN_SW1) == 0, now_ms);
//         Button_Update(&btn_sw3, (PORT_SEC_REGS->GROUP[0].PORT_IN & PIN_SW3) == 0, now_ms);

//         // MILESTONE A2: nTRIP is checked on every pass
//         if (sys_mode == MODE_LOCAL && Trip_Is_Asserted()) {
//             Enter_Tripped();
//         }

//         if (sys_mode == MODE_TRIPPED) {
//             // MILESTONE A3: 2 Hz blink, commands ignored
//             if ((((now_ms - trip_start_ms) / 250) & 1) == 0) {
//                 PORT_SEC_REGS->GROUP[0].PORT_OUTSET = LED_CNANO_PIN;
//             } else {
//                 PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = LED_CNANO_PIN;
//             }
//             btn_sw1.press_event = false;
//             btn_sw3.press_event = false;

//             // MILESTONE A4: leave Tripped only on a fresh press while nTRIP is clear
//             if (btn_pb.press_event) {
//                 btn_pb.press_event = false;
//                 if (!Trip_Is_Asserted()) {
//                     Enter_Local();
//                 }
//             }   
//         }
//         else { // MILESTONE A5: MODE_LOCAL
//             Process_B1_Interlock();

//             if (now_ms - last_pot_ms >= POT_SAMPLE_MS) {   // B2 / B3
//                 last_pot_ms = now_ms;
//                 pot_speed_rpm = Process_Potentiometer_Speed(ADC_Read_Potentiometer());
//             }

//             Process_Speed_Ramp(now_ms);
//             Update_Indicators();
//         }
//     }
//     return (EXIT_SUCCESS);
// }