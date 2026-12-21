#include <stdio.h>
#include "at32f4xx.h"
#include "board.h"
#include "stdinout.h"
#include "debug.h"
#include "uart.h"
#include "flash.h"
#include "dma.h"
#include "i2c.h"
#include "pwm.h"
#include "clock.h"
#include "io_expander.h"
#include "io_expander/pca9538.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "usb_core.h"
#include "usbd_int.h"
#include "cdc_class.h"
#include "cdc_desc.h"
#include "cdc_dual_desc.h"
#include "si5351.h"

#ifdef ENABLE_DEBUG_BOARD
#define DBG_TAG "BOARD : "
#define DBG_BOARD_INF(...) DBG_INF(DBG_TAG __VA_ARGS__)
#define DBG_BOARD_WRN(...) DBG_WRN(DBG_TAG __VA_ARGS__)
#define DBG_BOARD_ERR(...) DBG_ERR(DBG_TAG __VA_ARGS__)
#define DBG_BOARD_PRINT(...) DBG_PRINT(__VA_ARGS__)
#else
#define DBG_BOARD_INF(...)
#define DBG_BOARD_WRN(...)
#define DBG_BOARD_ERR(...)
#define DBG_BOARD_PRINT(...)
#endif

#define TIMER_GATE              TMR10
#define COUNTER_B_LSB           TMR1
#define COUNTER_B_MSB           TMR3
#define COUNTER_A               TMR2
#define TIMER_PPS               TMR9
#define TIMER_DAC               TMR11

#define ADC_STATUS_RDY          (1 << 0)
#define ADC_STATUS_DIV          (1 << 1)
#define ADC_STATUS_CAL          (1 << 2)
#define ADC_STATUS_RES          (1 << 3)
#define ADC_CR2_EXSEL_SWSTART   (ADC_CTRL2_EXTREN | (7 << 17))
#define ADC_CR2_JEXSEL_JSWSTART (ADC_CTRL2_JEXTREN | (7 << 12))

#define TMR_CTRL2_MMSEL_RST     (0 << 4)
#define TMR_CTRL2_MMSEL_ENABLE  (1 << 4)
#define TMR_CTRL2_MMSEL_UPDATE  (2 << 4)
#define TMR_CTRL2_MMSEL_C1DT    (3 << 4)
#define TMR_CTRL2_MMSEL_C1ORAW  (4 << 4)
#define TMR_CTRL2_MMSEL_C2ORAW  (5 << 4)
#define TMR_CTRL2_MMSEL_C3ORAW  (6 << 4)
#define TMR_CTRL2_MMSEL_C4ORAW  (7 << 4)
#define TMR_SMC_TRGSEL_IS0      (0 << 4)
#define TMR_SMC_TRGSEL_IS1      (1 << 4)
#define TMR_SMC_TRGSEL_IS2      (2 << 4)
#define TMR_SMC_TRGSEL_IS3      (3 << 4)
#define TMR_SMC_TRGSEL_RAW      (4 << 4)
#define TMR_SMC_TRGSEL_C1IF1    (5 << 4)
#define TMR_SMC_TRGSEL_C1IF2    (6 << 4)
#define TMR_SMC_TRGSEL_EXT      (7 << 4)
#define TMR_SMC_SMSEL_RST       (4 << 0)
#define TMR_SMC_SMSEL_SUS       (5 << 0)
#define TMR_SMC_SMSEL_TRG       (6 << 0)
#define TMR_SMC_SMSEL_EXT       (7 << 0)
#define TMR_CCM1_C1C_OUT        (0 << 0)
#define TMR_CCM1_C1C_C1IFP1     (1 << 0)
#define TMR_CCM1_C1C_C2IFP1     (2 << 0)
#define TMR_CCM1_C1C_STCI       (3 << 0)
#define TMR_CCM1_C1OCTRL_C1ORAW_HIGH    (1 << 4)
#define TMR_CCM1_C1OCTRL_C1ORAW_LOW     (2 << 4)
#define TMR_CCM1_C1OCTRL_C1ORAW_TOGGLE  (3 << 4)
#define TMR_CCM1_C1OCTRL_PWMA   (6 << 4)
#define TMR_CCM1_C1OCTRL_PWMB   (7 << 4)
#define TMR_CCM1_C2C_OUT        (0 << 8)
#define TMR_CCM1_C2C_C2IFP2     (1 << 8)
#define TMR_CCM1_C2C_C1IFP2     (2 << 8)
#define TMR_CCM1_C2C_STCI       (3 << 8)
#define TMR_CCM1_C2OCTRL_C1ORAW_HIGH    (1 << 12)
#define TMR_CCM1_C2OCTRL_C1ORAW_LOW     (2 << 12)
#define TMR_CCM1_C2OCTRL_C1ORAW_TOGGLE  (3 << 12)
#define TMR_CCM1_C2OCTRL_PWMA   (6 << 12)
#define TMR_CCM1_C2OCTRL_PWMB   (7 << 12)

#define TMR_CCM2_C3C_OUT        (0 << 0)
#define TMR_CCM2_C3C_C3IFP3     (1 << 0)
#define TMR_CCM2_C3C_C4IFP3     (2 << 0)
#define TMR_CCM2_C3C_STCI       (3 << 0)
#define TMR_CCM2_C3OCTRL_C3ORAW_HIGH    (1 << 4)
#define TMR_CCM2_C3OCTRL_C3ORAW_LOW     (2 << 4)
#define TMR_CCM2_C3OCTRL_C3ORAW_TOGGLE  (3 << 4)
#define TMR_CCM2_C3OCTRL_PWMA   (6 << 4)
#define TMR_CCM2_C3OCTRL_PWMB   (7 << 4)
#define TMR_CCM2_C4C_OUT        (0 << 8)
#define TMR_CCM2_C4C_C4IFP4     (1 << 8)
#define TMR_CCM2_C4C_C3IFP4     (2 << 8)
#define TMR_CCM2_C4C_STCI       (3 << 8)
#define TMR_CCM2_C4OCTRL_C4ORAW_HIGH    (1 << 12)
#define TMR_CCM2_C4OCTRL_C4ORAW_LOW     (2 << 12)
#define TMR_CCM2_C4OCTRL_C4ORAW_TOGGLE  (3 << 12)
#define TMR_CCM2_C4OCTRL_PWMA   (6 << 12)
#define TMR_CCM2_C4OCTRL_PWMB   (7 << 12)

enum adc_smtp {
    ADC_SMTP_1_5 = 0,
    ADC_SMTP_7_5,
    ADC_SMTP_13_5,
    ADC_SMTP_28_5,
    ADC_SMTP_41_5,
    ADC_SMTP_55_5,
    ADC_SMTP_71_5,
    ADC_SMTP_239_5,
};

typedef struct adc {
    uint32_t vref_raw;
} adc_t;

#ifdef ENABLE_FLS_EEPROM
extern uint32_t _seeprom, _eeeprom; // declared on linker script
static uint8_t eep_buf[EEPROM_BUF_SIZE];

static nvdata_t fls_eep = {
    .sector = {
        .start = (uint32_t)&_seeprom,
        .end = (uint32_t)&_eeeprom,
        .init = NULL,
        .read = FLASH_Read,
        .write = FLASH_Write,
        .erase = Flash_EraseSector},
    .nvb = {.size = 0, .next = NULL, .data = NULL}};
#endif

static QueueHandle_t serial1_queue;

/**
 * Serial1 can be uart1 or vcp
 */
#ifndef ENABLE_VCP
static serialbus_t uart1;
extern void UART_SetRxCb(serialbus_t *serialbus, void (*cb)(uint8_t));
int uart1_available(void) { return UART_Available(&uart1); }
int uart1_read(char *buf, int len) { return UART_Read(&uart1, (uint8_t *)buf, len); }
int uart1_write(const char *buf, int len) { return UART_Write(&uart1, (const uint8_t *)buf, len); }
static void serial1RxHandler(uint8_t c){ xQueueSendFromISR(serial1_queue, &c, 0); }

stdinout_t serial1 = {
    .available = uart1_available,
    .read = uart1_read,
    .write = uart1_write};

#else
#define ENABLE_USBD
static otg_core_type otg_core;

int vcp_available(void) { return usb_vcp_available(&otg_core.dev); }
int vcp_read(uint8_t *buf) { return usb_vcp_read(&otg_core.dev, buf);}
int vcp_write(const char *buf, int len)
{
    if(usbd_connect_state_get(&otg_core.dev) != USB_CONN_STATE_CONFIGURED)
        return 0;

    while(usb_vcp_write(&otg_core.dev, (const uint8_t *)buf, len) == 0){
        //taskYIELD();
    }

    return len;
}

static void vcp1RxHandler(uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++){
        xQueueSendFromISR(serial1_queue, &data[i], 0);
    }
}

#if ENABLE_VCP_DUAL
int vcp1_available(void) { usb_vcp_select(0); return vcp_available(); }
int vcp1_read(char *buf, int len) { (void)len; usb_vcp_select(0); return vcp_read((uint8_t *)buf);}
int vcp1_write(const char *buf, int len){usb_vcp_select(0); return vcp_write(buf, len);}
#else
int vcp1_available(void) { return vcp_available(); }
int vcp1_read(char *buf, int len) { (void)len; return vcp_read((uint8_t *)buf); }
int vcp1_write(const char *buf, int len){ return vcp_write(buf, len); }
#endif

stdinout_t serial1 = {
    .available = vcp1_available,
    .read = vcp1_read,
    .write = vcp1_write
};

/**
 * Serial3 is only available with dual vcp
 */
#ifdef ENABLE_VCP_DUAL
static QueueHandle_t serial3_queue;

int vcp2_available(void) { usb_vcp_select(1); return vcp_available(); }
int vcp2_read(char *buf, int len) { (void)len; usb_vcp_select(1); return vcp_read((uint8_t *)buf); }
int vcp2_write(const char *buf, int len){ usb_vcp_select(1); return vcp_write(buf, len); }

static void vcp2RxHandler(uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++){
        xQueueSendFromISR(serial3_queue, &data[i], 0);
    }
}

stdinout_t serial3 = {
    .available = vcp2_available,
    .read = vcp2_read,
    .write = vcp2_write
};
#endif

static void vcpConnectTask(void *ptr)
{
    (void)ptr;

    TickType_t xLastWakeTime = xTaskGetTickCount();
    usbd_conn_state_type cur_state = USB_CONN_STATE_DEFAULT;

    while(1){
        if(usbd_connect_state_get(&otg_core.dev) != cur_state){
            cur_state = usbd_connect_state_get(&otg_core.dev);
            if(cur_state == USB_CONN_STATE_CONFIGURED){
                #ifdef ENABLE_VCP_DUAL
                usb_vcp_select(0);
                usb_vcp_rx_callback_set(&otg_core.dev, vcp1RxHandler);
                usb_vcp_select(1);
                usb_vcp_rx_callback_set(&otg_core.dev, vcp2RxHandler);
                #else
                usb_vcp_rx_callback_set(&otg_core.dev, vcp1RxHandler);
                #endif
            }
        }
        vTaskDelayUntil( &xLastWakeTime, pdMS_TO_TICKS(1000) );
    }
}

#endif

/**
 * Serial2 is fixed to uart2
 */
#ifdef ENABLE_SERIAL2
static serialbus_t uart2;

int uart2_available(void) { return UART_Available(&uart2); }
int uart2_read(char *buf, int len) { return UART_Read(&uart2, (uint8_t *)buf, len); }
int uart2_write(const char *buf, int len) { return UART_Write(&uart2, (const uint8_t *)buf, len); }

stdinout_t serial2 = {
    .available = uart2_available,
    .read = uart2_read,
    .write = uart2_write};
#endif

#ifdef ENABLE_SPI
static spibus_t hspi;
#endif

#ifdef ENABLE_COUNT
static void (*counterHandler)(countres_t);
#endif

#ifdef ENABLE_I2C
static i2cbus_t i2cbus;
#endif

#ifdef ENABLE_ADC
static adc_t hadc;
#endif

#ifdef ENABLE_IOEXPANDER
static ioexp_t *ioexp = &pca9538_ioexp;
#endif

#ifdef ENABLE_PPS
static void (*ppsHandler)(void);
#endif

/**
 * @brief Blocking character read from serial port
 * @param
 * @return
 */
char readChar(void)
{
    char c;
    while(xQueueReceive(serial1_queue, &c, portMAX_DELAY) != pdPASS){
        ;
    }
    return c;
}

void mco(enum mco_src src, enum mco_div div)
{
    CLOCK_Output((div << 4) | src);
}

void ledSet(enum led_tag tag, uint8_t state)
{
#if defined(ENABLE_I2C) && defined(ENABLE_IOEXPANDER)
    uint8_t mask;

    switch (tag)
    {
    case LED_PPS_RGB:
        ioexp->set(&i2cbus, LED_PPS_RGB_MASK);
        ioexp->clr(&i2cbus, (state << LED_PPS_B_Pos) & LED_PPS_RGB_MASK);
        return;
    case LED_PPS_R:
        mask = LED_PPS_R_MASK;
        break;
    case LED_PPS_G:
        mask = LED_PPS_G_MASK;
        break;
    case LED_PPS_B:
        mask = LED_PPS_B_MASK;
        break;
    case LED_LOCK:
        mask = LED_LOCK_MASK;
        break;
    case LED_ALM:
        mask = LED_ALM_MASK;
        break;
    case LED_ALL:
        mask = LED_ALL_MASK;
        break;

    default:
        mask = 0;
        break;
    }

    if (state)
        ioexp->clr(&i2cbus, mask);
    else
        ioexp->set(&i2cbus, mask);
#else
    (void)tag;
    (void)state;
#endif
}

#ifdef ENABLE_EEPROM
/**
 * @brief Initializes eeprom data structures
 *
 * @param size  number of bytes requested by
 *              application for eeprom
 * @return      Pointer to eeprom data bytes
 */
uint8_t *eepromInit(uint16_t size)
{
    #ifdef ENABLE_FLS_EEPROM
    if (!fls_eep.nvb.size)
    {
        size = NVDATA_BLK_SZ(size);

        if(size > EEPROM_BUF_SIZE){
            return NULL;
        }

        fls_eep.nvb.data = eep_buf;
        fls_eep.nvb.size = size;

        NV_Init(&fls_eep);
    }

    return eep_buf;
    #else
    UNUSED(size);
    return NULL;
    #endif
}

uint32_t eepromWrite(uint16_t offset, const uint8_t *data, uint32_t count)
{
    return NV_Write(offset, data, count);
}

uint32_t eepromSave(void)
{
    return NV_Sync();
}

uint32_t eepromErase(void)
{
    return NV_Erase();
}

#endif

#ifdef ENABLE_I2C
uint16_t i2cWrite(uint8_t addr, const uint8_t *data, uint16_t size)
{
    return I2C_Write(&i2cbus, addr, data, size);
}

uint16_t i2cRead(uint8_t addr, uint8_t *data, uint16_t size)
{
    return I2C_Read(&i2cbus, addr, data, size);
}
#endif

enum clk_sel clockSelectGet(void)
{
    return GPIO_Read(CLK_SEL_PIN);;
}


/**
 * @brief Selects main clock output, MCO generated by SOC
 * or synthesizer output
 *
 * @param sel
 */
void clockSelect(enum clk_sel sel)
{
    GPIO_Write(CLK_SEL_PIN, (uint16_t)sel);
}

void clockFrequencySet(uint32_t freq)
{
    (void)freq;
    mco(MCO_HEXT, MCO_DIV_1);
}

#ifdef ENABLE_SPI
/**
 * @brief
 * @param data
 */
void spiWrite(uint8_t data)
{
    SPI_Xchg(&hspi, &data, 1);
}

/**
 * @brief
 * @param
 * @return
 */
uint8_t spiRead(void)
{
    uint8_t data = 0xFF;
    SPI_Xchg(&hspi, &data, 1);
    return data;
}
#endif

#ifdef ENABLE_COUNT
uint32_t countConfig(enum count_cfg cfg)
{
    if(cfg == COUNT_CFG_DIRECT){
        /**
         *  Direct count implementation.
         *   A timer is configured for counting external clocks using
         *   EXT input. Each rising edge increments counter and
         *   a stable external 1Hz triggers capture of the counter.
         *
         *   There is no "gate" on this implementation, each rising
         *   edge captures current counter value and triggers an interrupt.
         *   The interrupt then reads the captured value and sends
         *   the difference from last captured value to a callback.
         *
         *   Frequency is determined by the number of clocks between each capture,
         *   for this system captures can be triggered by gps module and then should
         *   match the frequency feeded to counter timer (EXT 10MHz/INT 150MHz)
         *
         * */

        /**
         * Configure 32bit counter with external clock counter
         * */
        // Enable 32bit with plus mode
        COUNTER_A->CTRL1 = TMR_CTRL1_PMEN;
        // Count 32bit
        COUNTER_A->AR = 0xFFFFFFFF;
        COUNTER_A->DIV = 0;
        #if COUNT_DIRECT_EXT
        // Slave mode, external clock mode B
        COUNTER_A->SMC = TMR_SMC_ECLKEN |
                         TMR_SMC_SMSEL_EXT |
                         TMR_SMC_TRGSEL_EXT;
        #else
        // No slave, count internal clock
        COUNTER_A->SMC = 0;
        #endif
        // Start counting
        COUNTER_A->CTRL1 |= TMR_CTRL1_CNTEN;

        /**
         * Configure capture mode with interrupt
         * */
        COUNTER_A->CCM1 = TMR_CCM1_C2C_C2IFP2;
        // Generate interrupt on capture
        COUNTER_A->DIE = TMR_DIE_C2IE;
        // Enable interrupt
        NVIC_EnableIRQ(TMR2_GLOBAL_IRQn);
        // Force gate open
        countGateEn(GATE_EN_GPIO);
    }else{
        /**
         *  Reciprocal count implementation.
         *   This implementation requires an external FF and AND gate to perciselly
         *   enable count. With this logic counting is started and stopped exactly
         *   at input signal rising edges.
         *
         *   First counter is composed by a 32bit timer configured for counting
         *   clocks using dedicated TMRx_EXT input. Count occurs at  rising edges
         *   and only if gate is "open" by external control logic.
         *
         *   Secont counter is composed by two 16bit timers connected in cascade to
         *   form a 32bit counter. This counter operates exactly as the first
         *
         *   To control the gate, a timer is configured to operate in PWM mode A.
         *   With PWM mode, gate is closed while timer count is < than match register
         *   otherwise is open. Enabling one cycle mode ensures a single control pulse,
         *   and setting gate time is achieved by limiting maximum timer count.
         *   When timer overflowes, it generates an interrupt on wich frequency is calculated
         *   and forwared to application.
         * */
        /**
         * Reference/Standard counter A:
         *      32bit external clock counter.
         *      Slave mode: External clock mode B
         * */
        // Enable 32bit with plus mode
        COUNTER_A->CTRL1 = TMR_CTRL1_PMEN;
        // Count 32bit
        COUNTER_A->AR = 0xFFFFFFFF;
        COUNTER_A->DIV = 0;
        #if COUNT_RECIPROCAL_EXT
        // Slave mode: External clock mode B
        COUNTER_A->SMC = TMR_SMC_ECLKEN;
        #else
        // Slave, count internal clock
        COUNTER_A->SMC = TMR_SMC_SMSEL_SUS |
                         TMR_SMC_TRGSEL_EXT;
        #endif
        // Disable any interrupt
        COUNTER_A->DIE = 0;

        /**
         * Input counter LSB 16bit.
         * Slave mode: External clock mode B
         * */
        // Clear configuration
        COUNTER_B_LSB->CTRL1 = 0;
        // Count 16bit
        COUNTER_B_LSB->AR = 0xFFFF;
        // Slave mode: Count clocks on EXT pin, Enable Master
        COUNTER_B_LSB->SMC = TMR_SMC_ECLKEN | TMR_SMC_MSMODE;
        // Master output, Update for timer cascading
        COUNTER_B_LSB->CTRL2 = TMR_CTRL2_MMSEL_UPDATE;

        /**
         * Input counter MSB 16bit.
         * Slave mode: External clock mode A
         */
        // Clear configuration
        COUNTER_B_MSB->CTRL1 = 0;
        // Count 16bit
        COUNTER_B_MSB->AR = 0xFFFF;
        // Slave mode: External clock from IS0
        COUNTER_B_MSB->SMC = TMR_SMC_SMSEL_EXT |
                            TMR_SMC_TRGSEL_IS0 ;

        /**
         * Gate timer
         */
        // One pulse mode
        TIMER_GATE->CTRL1 = TMR_CTRL1_OPMODE;
        // Count units of 4ms
        TIMER_GATE->DIV = (CLOCK_Get(CLOCK_CLK4) / 4000) - 1;
        // Count 16bit, Gate time
        TIMER_GATE->AR = 100 << 2;
        TIMER_GATE->CC1 = 1;
        // Compare mode, CxORAW high when CNT > CCx
        TIMER_GATE->CCM1 = TMR_CCM1_C1OCTRL_PWMA;
        // Enable channel, Invert pulse
        TIMER_GATE->CCE = TMR_CCE_C1EN | TMR_CCE_C1P;

        // Enable counting
        COUNTER_A->CTRL1 |= TMR_CTRL1_CNTEN;
        COUNTER_B_LSB->CTRL1 |= TMR_CTRL1_CNTEN;
        COUNTER_B_MSB->CTRL1 |= TMR_CTRL1_CNTEN;
        TIMER_GATE->CTRL1 |= TMR_CTRL1_CNTEN;

        // Enable interrupt
        NVIC_EnableIRQ(TMR1_OV_TMR10_IRQn);
        // Give gate control to gate timer
        countGateEn(GATE_EN_TMR);
    }

    return 1;
}
/**
 * @brief   Frequency counter initialization
 * @param
 * @return  1: on success
 */
uint32_t countInit(void)
{
    GPIO_Config(CLK_FS_PIN, GPIO_REMAP_PA15_TMR2_EXT);
    GPIO_Config(CLK_FX_PIN, GPIO_REMAP_PA0_TMR1_EXT);

    CLOCK_Enable(COUNTER_A, ENABLE);
    CLOCK_Enable(COUNTER_B_LSB, ENABLE);
    CLOCK_Enable(COUNTER_B_MSB, ENABLE);
    CLOCK_Enable(TIMER_GATE, ENABLE);

    return countConfig(COUNT_CFG_RECIPROCAL);
}

/**
 * @brief
 * @param cb
 */
void countEocSet(void(*cb)(countres_t))
{
    if(cb){
        counterHandler = cb;
        // Generate interrupt on capture
        TIMER_GATE->DIE = TMR_DIE_UEVIE;
    }else{
        TIMER_GATE->DIE = 0;
    }
}

/**
 * @brief
 * @param cb
 */
void countStart(void)
{
    if(counterHandler){
        if(COUNTER_A->DIE & TMR_DIE_C2IE){
            // Direct mode
            COUNTER_A->CCE = TMR_CCE_C2EN;
            // Forced open gate
            TIMER_GATE->CC1 = 0;
        }else{
            TIMER_GATE->CTRL1 |= TMR_CTRL1_CNTEN;
            // Open gate on first clock
            TIMER_GATE->CC1 = 1;
        }
    }
}

void countStop(void)
{
    if(COUNTER_A->DIE & TMR_DIE_C2IE){
        COUNTER_A->CCE = 0;
    }
}

/**
 * @brief Set Gate time
 * @param ms    100ms to 16000ms
 */
void countGateTimeSet(uint32_t ms)
{
    if(ms < 100 || ms > 16000){
        return;
    }

    if(!(COUNTER_A->DIE & TMR_DIE_C2IE)){
        TIMER_GATE->AR = ms << 2;
    }
}

/**
 * @brief Get current gate time
 * @param
 * @return time ms 100-16000
 */
uint32_t countGateTimeGet(void)
{
    return TIMER_GATE->AR >> 2;
}

void countGateEn(enum gate_en en)
{
    if(en == GATE_EN_GPIO){
        // Force external gate open
        GPIO_Config(GATE_EN_PIN, GPO_LS);
        GPIO_Write(GATE_EN_PIN, GPIO_PIN_HIGH);
    }else{
        GPIO_Config(GATE_EN_PIN, GPO_MS_AF);
    }
}

/**
 * @brief Selects input to be counted
 *
 * @param sel   GATE_SEL_CLKO - Output clock
 *              GATE_SEL_EXT  - External input clock
 */
void countGateSelect(enum gate_sel sel)
{
    GPIO_Write(CNT_SEL_PIN, sel);
}

/**
 * @brief
 */
enum count_cfg countModeGet(void)
{
    return (COUNTER_A->DIE & TMR_DIE_C2IE) ?
            COUNT_CFG_DIRECT :
            COUNT_CFG_RECIPROCAL;
}
#endif

#ifdef ENABLE_PPS
/**
 * @brief PPS generation from external 32768kHz oscillator
 * @param
 * @return
 */
static uint32_t ppsInit(void)
{
    #ifdef ENABLE_PPS_RTC
    uint8_t retry = 10;
    CLOCK_Enable(PWR, ENABLE);
    // Enable write on ERTC
    PWR->CTRL |= PWR_CTRL_DBP;
    // Reset to ensure that is stable
    RCC->BDC |= RCC_BDC_BDRST;
    RCC->BDC &= ~RCC_BDC_BDRST;
    // Enable external low speed oscillator with bypass
    RCC->BDC |= RCC_BDC_LSEEN | RCC_BDC_LSEBYPS;

    do{
        asm ("nop");
        if(!(--retry)){
            return 0;
        }
    }while(!(RCC->BDC & RCC_BDC_LSESTBL));

    // Enable RTC and use LEXT
    RCC->BDC |= RCC_BDC_ERTCEN | RCC_BDC_ERTCSEL_LSE;

    /* Configure ERTC */

    /* disable the write protection */
    ERTC->WPR = 0xCA;
    ERTC->WPR = 0x53;

    ERTC->CTRL &= ~(ERTC_CTRL_CALOE | ERTC_CTRL_OSEL | ERTC_CTRL_OPOL | ERTC_CTRL_CALSEL);
    ERTC->CTRL |= ERTC_CTRL_CALOE | ERTC_CTRL_CALSEL;

    /* alarm output push pull */
    ERTC->TPAF |= ERTC_TPAF_ALAOUTTYPE;

    /* enable the write protection */
    ERTC->WPR = 0;

    // Enable 1Hz output on PC13
    GPIO_Config(PC_13, GPO_MS_AF);
    #else
    /**
     * Generate PPS signal derived from cpu clock
     * and interrupt on pps input.
     * To study, as cpu clock is generated from pll
     * does this introduces jitter?
     */
    CLOCK_Enable(TIMER_PPS, ENABLE);
    // Clear configuration
    TIMER_PPS->CTRL1 = 0;
    // Div by 10000, Ftmr = 10kHz
    TIMER_PPS->DIV = (CLOCK_Get(CLOCK_CLK4) / 10000UL) - 1;
    // Div again by 10000 for 1Hz
    TIMER_PPS->AR = 10000 - 1;
    // Generate PPS with PWM mode A, capture pps input
    TIMER_PPS->CCM1 = TMR_CCM1_C2OCTRL_PWMA |
                      TMR_CCM1_C1C_C1IFP1;
    // Slave mode: Start on trigger (Rising edge on PA2)
    //TIMER_PPS->SMC = TMR_SMC_SMSEL_TRG |
    //                 TMR_SMC_TRGSEL_C1IF1;
    // Set 50% duty
    TIMER_PPS->CC2 = TIMER_PPS->AR >> 1;
    // Enable channels
    TIMER_PPS->CCE = TMR_CCE_C2EN | TMR_CCE_C1EN;
    // Enable timer
    TIMER_PPS->CTRL1 = TMR_CTRL1_CNTEN;
    // Config output pin
    GPIO_Config(PPS_OUT_PIN, GPO_HS_AF);
    // Config input pin
    GPIO_Config(PPS_SYNC_PIN, GPI_PD);
    #endif /* ENABLE_PPS_RTC */
    return 1;
}

/**
 * @brief Sets pulse width in units of
 * 1/10 ms
 * @param unit number of 100us units
 */
void ppsPulseSet(uint16_t unit)
{
    #ifdef ENABLE_PPS_RTC
    (void)unit;
    #else
    if(unit < TIMER_PPS->AR)
        TIMER_PPS->CC2 = unit;
    #endif
}

/**
 * @brief Synchronizes pps with external sync pulse
 * This implementation does not control prescaller,
 * meaning that exact timer start is dependent of current
 * prescaller count thus creating a delay between 0 and 100us
 *
 * @param
 */
void ppsSync(void)
{
    #ifndef ENABLE_PPS_RTC
    // Stop timer
    TIMER_PPS->CTRL1 &= ~TMR_CTRL1_CNTEN;
    // Reset counter
    TIMER_PPS->EVEG = TMR_EVEG_UEVG;
    #endif
}

/**
 * @brief Attaches a handler to pps input pin
 * @param cb
 */
void ppsInt(void (*cb)(void))
{
    if(cb){
        ppsHandler = cb;
        // Enable interrupt on capture
        TIMER_PPS->DIE = TMR_DIE_C1IE;
        NVIC_EnableIRQ(TMR1_BRK_TMR9_IRQn);
    }else{
        TIMER_PPS->DIE = 0;
    }
}

/**
 * @brief Selects PPS output between PPS generated
 * by SOC and PPS from GPS module.
 *
 * Also it is possible to make signal input connetor
 * an output of pps signal from GPS module. This allow
 * to observe the two pps signals.
 *
 * @param input
 */
void ppsSelect(enum pps_sel sel)
{
    GPIO_Write(PPS_SEL_PIN, sel & 1);
}

/**
 * @brief Enable/disable GPS pps to EXT_IN connetor
 * @param
 */
void ppsTest(enum pps_test en)
{
    GPIO_Write(GPS_OUT_EN_PIN, en & 1);
}

enum pps_sel ppsSelectGet(void)
{
    return GPIO_Read(PPS_SEL_PIN) ? PPS_SEL_GPS : PPS_SEL_SOC;
}

uint8_t ppsGpsOutEnGet(void)
{
    return !GPIO_Read(GPS_OUT_EN_PIN);
}
#endif /* ENABLE_PPS */

#ifdef ENABLE_DAC
/**
 * @brief 1 Channel PWM for DAC
 *
 * @param
 */
static void dacInit(void)
{
    CLOCK_Enable(TIMER_DAC, ENABLE);

    TIMER_DAC->CTRL1 = 0;
    TIMER_DAC->DIV = (CLOCK_Get(CLOCK_CLK4) / 1000000) - 1;   // 1MHz clock, counts units of 1us
    TIMER_DAC->AR = DAC_MAX_VAL;

    TIMER_DAC->CCM1 = (6 << 4);
    TIMER_DAC->CCE = TMR_CCE_C1EN;

    TIMER_DAC->CC1 = TIMER_DAC->AR >> 2;    // 25%

    // Enable timer
    TIMER_DAC->CTRL1 = TMR_CTRL1_CNTEN;
}

void dacEnable(uint8_t en)
{
    /** PA7 on rev B does not work */
    if(revisionGet() == 'B'){
        GPIO_Config(PB_9, en ?  GPO_MS_AF : GPI_FLOAT);
    }else{
        GPIO_Config(PA_7, en ? (GPIO_REMAP_PA7_TMR11_CH1 | GPO_HS_AF) : GPI_FLOAT);
    }
}

uint16_t dacValueGet()
{
    return TIMER_DAC->CC1;
}

void dacValueSet(uint16_t val)
{
    if(val > DAC_MAX_VAL){
        return;
    }

    TIMER_DAC->CC1 = val;
}
#endif

#ifdef ENABLE_ADC
/**
 * @brief Wait for a bit in a register until desired state or timeout
 * @param reg   Addres of register
 * @param flag  bitmask of flag
 * @param mask  bitmask of state
 * @return 0 on success, 1 on timeout
 */
static uint32_t adcWaitFlag(volatile uint32_t *reg, uint32_t flag, uint32_t mask)
{
    uint32_t t = 0xFFFF;
    while (((*reg & flag) != mask) && --t) { __NOP(); }
    return t == 0;
}
/**
 * @brief Configure sample time for one adc channel
 *
 * */
static void adcSampleTime(uint8_t ch, enum adc_smtp time)
{
    uint32_t shift;
    __IO uint32_t *smpt;

    if (ch > 17){
        return;
    }

    if (ch < 10){
        smpt = &ADC1->SMPT2;
    }else{
        ch = ch % 10;
        smpt = &ADC1->SMPT1;
    }

    shift = (3 * ch);
    *smpt = (*smpt & ~(7 << shift)) | (time << shift);
}

/**
 * @brief Add analog channel to preemptive conversion sequence
 *
 * @param ch    Number of analog channel 0..17
 * @param idx   Index on conversion sequence 0..3
 */
static void  adcAddChannel(uint8_t channel, uint8_t idx)
{
    /* Using preemptive channels due to dedicated result register*/
    uint32_t temp = ADC1->JSQ;
    uint8_t shift = (idx * 5);
    uint8_t mask = (0x1f << shift);
    uint8_t len = (temp >> 20) & 3;

    if(len == 3){
        return;
    }

    idx &= 3;
    channel &= 0x1f;
    // Clear len and channel fields
    temp = (temp & ~((3 << 20) | mask));

    if(idx > len){
        len = idx;
    }
    // Comfigure channel and len
    ADC1->JSQ = temp | (len << 20) | (channel << shift);;
}

/**
 * @brief calibrate ADC based
 * on the 1.20V internal reference
 * @return adc raw value for 1.2V internal reference, 0 on failure
 * */
uint32_t adcCalibrate(void)
{
    // Disable adc
    ADC1->CTRL2 &= ~ADC_CTRL2_ADON;
    // Reset adc calibration
    ADC1->CTRL2 |= ADC_CTRL2_RSTCAL;
    if(adcWaitFlag(&ADC1->CTRL2, ADC_CTRL2_RSTCAL, 0)) return 0;
    // Config sample time
    adcSampleTime(ADC_CHANNEL_INTRV, ADC_SMTP_55_5);
    // Enable adc
    ADC1->CTRL2 |= ADC_CTRL2_ADON;
    // Start calibration
    ADC1->CTRL2 |= ADC_CTRL2_CAL;
    if(adcWaitFlag(&ADC1->CTRL2, ADC_CTRL2_CAL, 0)) return 0;
    // Configure singular regular conversion of internal reference
    ADC1->RSQ1 = 0;
    ADC1->RSQ3 = (ADC_CHANNEL_INTRV << 0);
    // average 16 times
    uint32_t sum = 0;
    const uint32_t N = 16;
    for (uint32_t i = 0; i < N; i++) {
        ADC1->STS &= ~ADC_STS_EC;
        ADC1->CTRL2 |= ADC_CTRL2_SWSTR;
        if(adcWaitFlag(&ADC1->STS, ADC_STS_EC, ADC_STS_EC)) return 0;
        sum += ADC1->RDOR;
    }
    uint32_t vref_raw = sum / N;
    // Plausibility only: VDDA roughly 2.0 V .. 3.6 V
    //if (vref_raw < 1365 || vref_raw > 2457)
    if (vref_raw < 1450 || vref_raw > 1530)
        return 0;
    // VDDA in mV (full precision), then derive whatever you need
    //hadc.vdda_mv = (1200UL * 4095UL + vref_raw / 2) / vref_raw;
    hadc.vref_raw = vref_raw;

    return vref_raw;
}


/**
 * @brief   Configure ADC to read 4 channels
 *          The 4 channels are read with preemptive channels,
 *          whit this implementation each analog channel has his own
 *          data register and DMA is not necessary.
 * */
static uint32_t adcInit(void)
{
    GPIO_Config(PA_4, GPI_ANALOG);
    GPIO_Config(PA_5, GPI_ANALOG);
    GPIO_Config(PA_6, GPI_ANALOG);
    GPIO_Config(PB_0, GPI_ANALOG);

    /* Enable and reset ADC1 */
    RCC->APB2EN |= RCC_APB2EN_ADC1EN;
    RCC->APB2RST |= RCC_APB2EN_ADC1EN;
    RCC->APB2RST &= ~RCC_APB2EN_ADC1EN;
    /* Set ADC clock to 18.5MHz (assuming PCLK2 75MHz) */
    //RCC->CFG = (RCC->CFG & ~RCC_CFG_ADCPSC) | RCC_CFG_ADCPSC_0;
    /* Configure ADC for software trigger */
    ADC1->CTRL2 = ADC_CR2_JEXSEL_JSWSTART | ADC_CR2_EXSEL_SWSTART;
    // wake up Vrefint
    ADC1->CTRL2 |= ADC_CTRL2_TSREF;
    /* Configure channel sequence scan */
    ADC1->CTRL1 |= ADC_CTRL1_SCN;
    return 1;
}

/**
 * @brief Initialize analog channel by setting conversion
 * sample time and adding it to conversion sequence.
 *
 * NOTE: Floating configured channel will interfere with other
 * channels on sequence
 *
 * @param channel
 * @param idx
 * @return
 */
uint32_t adcInitChannel(uint8_t channel, uint8_t idx)
{
    if(channel > 17){
        return 1;
    }
    /* Configure Sample time to aprox RAIN ~10K */
    adcSampleTime(channel, ADC_SMTP_239_5);
    // Add channel to sequence with index
    adcAddChannel(channel, idx);
    // If external AIN channel, configure io pin
    if(channel < 10){
        GPIO_Config((channel < 8) ? PA_0 + channel : PB_0 + (channel & 7), GPI_ANALOG);
    }

    return 0;
}

/**
 * @brief   Start preemptive channels
 * conversion.
 * @param wait  0: returns immediately
 *              1: Block untile conversion is done or timeout
 *
 * @return 1: if wait is 0 signaling ok
 *            or conversion is done if wait is 1
 *         0: only if wait is 1 and conversion timed out
 * */
uint8_t adcConversionStart(uint8_t wait)
{
    ADC1->STS = 0;
    ADC1->CTRL2 |= ADC_CTRL2_JSWSTR | ADC_CTRL2_SWSTR;

    return wait ? !adcWaitFlag(&ADC1->STS, ADC_STS_JEC, ADC_STS_JEC) : 1;
}

/**
 * @brief   Get raw conversion data for a given
 * channel
 *
 * @param ch    Analog channel
 * @return      Channel raw data, 0xFFFF if
 *              conversion is not ready
 */
uint16_t adcConversionGet(uint8_t ch)
{
    if(ADC1->STS & ADC_STS_JEC){
        switch(ch){
        case ADC_CHANNEL_INTRV:
            return ADC1->RDOR;
        case ADC_CHANNEL_OXCO_VCC:
            return ADC1->JDOR1;
        case ADC_CHANNEL_TS_EXT:
            return ADC1->JDOR2;
        case ADC_CHANNEL_VDD:
            return ADC1->JDOR3;
        case ADC_CHANNEL_DAC_FB:
            return ADC1->JDOR4;
        default: break;
        }
    }

    return 0xFFFF;
}

/**
 * @brief Get voltage of a given
 * channel. Channels with voltage dividers
 * are considered and value adjusted
 *
 * @param ch    Analog channel
 *
 * @return      Channel voltage in mV
 */
int32_t adcVoltageGet(uint8_t ch)
{
    uint32_t raw = adcConversionGet(ch);
    // raw * 1200 / vref_raw, rounded. Max 4095*1200 ≈ 4.9M, no overflow
    raw = (raw * ADC_INTRV_VALUE + hadc.vref_raw / 2) / hadc.vref_raw;
    // Adjust value to knonw channels with voltage divider
    if(ch == ADC_CHANNEL_OXCO_VCC || ch == ADC_CHANNEL_VDD){
        raw = raw << 1;
    }
    return (int32_t)raw;
}
#endif

#ifdef ENABLE_GPS
/**
 * @brief
 * @param en
 */
void gpsEnableSet(uint8_t en)
{
    if(revisionGet() != 'B')
        GPIO_Write(GPS_EN_PIN, en);
}
#endif

char revisionGet(void)
{
    uint8_t rev = (DCI->UID[2] >> 12);
    return 'A' + (rev & 7);
}

int main(void)
{
    // Enable gpio peripherals
    RCC->APB2EN |= RCC_APB2EN_GPIOAEN | RCC_APB2EN_GPIOBEN | RCC_APB2EN_GPIODEN |
                   RCC_APB2EN_GPIOCEN | RCC_APB2EN_GPIOFEN | RCC_APB2EN_AFIOEN;

    AFIO->MAP = AFIO_MAP_SWJTAG_CONF_JTAGDISABLE;

    // Configure cpu and bus clock's
    SystemConfigClockSrc(RCC_CFG_SYSCLKSEL_HSI);
    // Bypass oscillator
    RCC->CTRL |= RCC_CTRL_HSEBYPS;
    int32_t sclk = SystemConfigPll(RCC_CFG_PLLRC_HSE, HSE_VALUE, CPU_FREQUENCY);

    if (sclk > 0) {
        SystemConfigClockSrc(RCC_CFG_SYSCLKSEL_PLL);
        SystemCoreClockUpdate();
    #ifdef ENABLE_CFD
        RCC->CTRL |= RCC_CTRL_HSECFDEN;
    #endif
    }

#ifndef ENABLE_VCP
    uart1.bus = UART_BUS0;
    uart1.speed = 115200;
    uart1.cfg_gpio = 1;

    UART_Init(&uart1);
    uart1_write("\e[2J\r", 5);

    UART_SetRxCb(&uart1, serial1RxHandler);
#endif

    serial1_queue = xQueueCreate(SERIAL1_QUEUE_SIZE, 1);
    if(!serial1_queue){
        DBG_BOARD_ERR("Serial1 Queue create");
    }

#ifdef ENABLE_VCP_DUAL
    serial3_queue = xQueueCreate(SERIAL3_QUEUE_SIZE, 1);
    if(!serial3_queue){
        DBG_BOARD_ERR("Serial3 Queue create");
    }
#endif

#if defined(ENABLE_DEBUG)
    dbg_init(&serial1);
    DBG_BOARD_INF("Debug started");
#endif

    switch(sclk){
        case -1:
            DBG_BOARD_ERR("PLL is in use");
            break;
        case -2:
            DBG_BOARD_ERR("HEXT fail to start");
            break;
        case -3:
            DBG_BOARD_ERR("HSI Fail to start");
            break;
        case -4:
            DBG_BOARD_ERR("Bad pll multiplier");
            break;
        default: break;
    }

#ifdef ENABLE_BUZZER
    tone_pwm_init_t tone_init;
    tone_init.ch = BUZ_TIM_CH;
    tone_init.pin = BUZ_PIN;
    tone_init.pin_idle = BUZ_PIN_IDLE;
    tone_init.tmr = BUZ_TIM;
    tone_init.volume = BUZ_DEFAULT_VOLUME;

    if (TONE_PwmInit(&tone_init) == TONE_IDLE) {
        DBG_BOARD_WRN("Buzzer Initialized");
    }
#endif

#ifdef ENABLE_SPI
    hspi.bus = SPI_BUS1;
    hspi.freq = 4000;
    hspi.cfg = SPI_MODE0;

    if (SPI_Init(&hspi) == SPI_OK){
        DBG_BOARD_INF("SPI Initialized");
    }else{
        DBG_BOARD_ERR("SPI fail");
    }
#endif

#ifdef ENABLE_DAC
    dacInit();
    dacEnable(1);
    DBG_BOARD_INF("DAC Initialized");
#endif

#ifdef ENABLE_ADC
    adcInit();

    adcInitChannel(ADC_CHANNEL_OXCO_VCC, 0);
    adcInitChannel(ADC_CHANNEL_TS_EXT, 1);
    adcInitChannel(ADC_CHANNEL_VDD, 2);
    adcInitChannel(ADC_CHANNEL_DAC_FB, 3);

    uint16_t cal = adcCalibrate();

    if(cal){
        DBG_BOARD_INF("ADC Initialized: %d", cal);
    }else{
        DBG_BOARD_ERR("ADC Fail");
    }
#endif

#ifdef ENABLE_I2C
    i2cbus.addr = 0;
    i2cbus.speed = 100;
    i2cbus.bus_num = I2C_BUS3;
    i2cbus.cfg = I2C_CFG_DMA | I2C_CFG_PINS;

    if (I2C_Init(&i2cbus) == I2C_SUCCESS)
    {
        DBG_BOARD_INF("I2C Initialized");
    }
    else
    {
        DBG_BOARD_ERR("I2C fail");
    }
#endif

#ifdef ENABLE_PPS
    if(!ppsInit()){
        DBG_BOARD_ERR("Fail to start pps");
    }
    GPIO_Config(PPS_SEL_PIN, GPO_LS);
    GPIO_Write(GPS_OUT_EN_PIN, GPIO_PIN_HIGH);
    GPIO_Config(GPS_OUT_EN_PIN, GPO_LS);
#endif

#ifdef ENABLE_COUNT
    countInit();
    DBG_BOARD_INF("Fcount Initialized");
#endif

#ifdef ENABLE_SERIAL2
    uart2.bus = UART_BUS2;
    uart2.speed = 115200;
    uart2.cfg_gpio = 1;

    UART_Init(&uart2);
    GPIO_Config(GPS_EN_PIN, GPO_LS);
    GPIO_Write(GPS_EN_PIN, GPIO_PIN_LOW);
#endif

#ifdef ENABLE_IOEXPANDER
    ioexp->init(&i2cbus);
#endif

    /* Log reset reason
    // LPRSTF - bit7, Low power reset
    // WWDTRSTF - bit 6, window watchdog
    // WDTRSTF - bit 5, independent watchdog
    // SWRSTF - bit 4, Software reset
    // PORRSTF - bit 3, Power on reset
    // NRSTF - bit 2, nRST pin
    // RSTFC - bit 0, Reset flags clear
    */
    if (RCC->CTRLSTS)
    {
        DBG_BOARD_WRN("Reset reason: 0x%x ", RCC->CTRLSTS >> 24);
        RCC->CTRLSTS = RCC_CTRLSTS_RSTFC;
    }

    SCB->VTOR = FLASH_BASE;

#ifdef ENABLE_VCP
    /* Use HICK as USB clock */
    // Disable DIV by 6
    RCC->MISC |= RCC_MISC_HSI_DIV_EN;
    // Rout HICK to USB
    RCC->MISC2 |= RCC_MISC2_HSI_FOR_USB;
    // Enable USB clock
    RCC->AHBEN |= RCC_AHBEN_USBEN;
    // Shoul output 3MHz signal
    //CLOCK_Output(MCO_USB | (MCO_DIV_16 << 4));

    usbd_init(&otg_core,
        USB_FULL_SPEED_CORE_ID,
        USB_ID,
        &cdc_class_handler,
        &cdc_desc_handler
    );

    GPIO_Config(PA_11, GPO_HS_AF);
    GPIO_Config(PA_12, GPO_HS_AF);
    NVIC_EnableIRQ(USBOTG_IRQn);
#endif

#if ENABLE_CLOCK_GEN
    uint8_t tmp;
    if(i2cRead(SI5351_BUS_BASE_ADDR, &tmp, 1) > 0){
        if(Si5351_Init(&i2cbus, 0, 0) != 0){
            DBG_BOARD_INF("Clock gen initialized");
        }
    }
#endif

    GPIO_Config(CLK_SEL_PIN, GPO_LS);
    GPIO_Config(CNT_SEL_PIN, GPO_LS);
    GPIO_Config(PPS_IN_PIN, GPO_MS_AF);
    GPIO_Config(PPS_SYNC_PIN, GPI_PD);

    NVIC_SetPriorityGrouping(0);
    NVIC_SetPriority(USART1_IRQn, 15);
    NVIC_SetPriority(TMR2_GLOBAL_IRQn, 15);
    NVIC_SetPriority(TMR1_BRK_TMR9_IRQn, 15);
    NVIC_SetPriority(TMR1_OV_TMR10_IRQn, 15);
    NVIC_SetPriority(USBOTG_IRQn, 15);

    extern void app(void*);

    xTaskCreate(app,
        "app",
        configMINIMAL_STACK_SIZE,
        NULL,
        0,      // Lowest priority
        NULL);

#if ENABLE_VCP
    xTaskCreate(vcpConnectTask,
        "usb connect",
        configMINIMAL_STACK_SIZE,
        NULL,
        0,      // Lowest priority
        NULL);
#endif

    vTaskStartScheduler();

    return 0;
}

/**
 * Interrupt handlers
 */

#if ENABLE_COUNT
// Direct count
void TMR2_GLOBAL_IRQHandler(void)
{
    static uint32_t count_last_cap = 0;
    uint32_t Nx = COUNTER_A->CC2;
    COUNTER_A->STS = 0;
    counterHandler((countres_t)(Nx - count_last_cap));
    count_last_cap = Nx;
}

// Reciprocal count
void TMR1_OV_TMR10_IRQHandler(void)
{
    countres_t Ns, count;
    uint64_t Nx;

    Ns.fp = COUNTER_A->CNT - 1;
    Nx = ((COUNTER_B_MSB->CNT << 16) | COUNTER_B_LSB->CNT) - 1;

    /**
     * fx = Nx/Ns * Fs
     *
     * Fs = Frequency of standard (10MHz)
     *
     */

    Nx *= CPU_FREQUENCY;

    count.fp = Nx / Ns.fp;

    // Reset timers
    COUNTER_A->EVEG = TMR_EVEG_UEVG;
    COUNTER_B_LSB->EVEG = TMR_EVEG_UEVG;
    COUNTER_B_MSB->EVEG = TMR_EVEG_UEVG;
    COUNTER_B_LSB->STS = 0;
    COUNTER_B_MSB->STS = 0;
    TIMER_GATE->STS = 0;

    counterHandler(count);
}
#endif

#ifdef ENABLE_PPS
void TMR1_BRK_TMR9_IRQHandler(void)
{
    TIMER_PPS->STS = 0;
    ppsHandler();
}
#endif

#if defined(ENABLE_CFD)
void NMI_Handler(void)
{
    const char cfd_message [] = VT100_RED"\n\n!!!! HSE clock failure detected !!!!\n\n";

    #if !defined(ENABLE_VCP)
    RCC->CFG = 0;               // Clear clock prescallers
    USART1->BAUDR = HSI_VALUE / 115200;
    USART1->CTRL1 = 0x2008;
    GPIOA->CTRLH = 0x88844494;  // Cfg PA9 as AF
    #endif

    serial1.write(cfd_message, sizeof(cfd_message));

    while(1){}
}
#endif

#ifdef ENABLE_USBD
void USBOTG_IRQHandler(void)
{
  usbd_irq_handler(&otg_core);
}
#endif