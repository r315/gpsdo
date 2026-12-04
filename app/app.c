
#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include "board.h"
#include "gps.h"
#include "logger.h"
#include "cli_simple.h"
#include "clock_gen.h"
#include "wdt.h"
#include "clock.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "debug.h"

#ifndef VERSION
#define VERSION "vx.x.x"
#endif

#define SYS_LOG_TICK          100   /* ms */
#define WDT_TIMEOUT           3000  /* ms */
#define ENABLE_APP_PRINT

#if defined(ENABLE_APP_PRINT)

#if defined(ENABLE_DEBUG)
#define APP_PRINT       DBG_PRINT
#define APP_PRINT_CHAR  DBG_CHAR
#else
#define APP_PRINT(...)
#define APP_PRINT_CHAR(...)
#endif

#endif

enum sys_evt {
    SYS_EVT_PPS,
    SYS_EVT_COUNT,
    SYS_EVT_OCXO,
    SYS_EVT_GPS,
};

typedef struct app_tsk {
    TaskFunction_t pxTaskCode;
    const char * const pcName;
    const configSTACK_DEPTH_TYPE uxStackDepth;
    void * const pvParameters;
    UBaseType_t uxPriority;
}app_tsk_t;

typedef struct app_eep {
    uint32_t gps_serial_speed;
    uint32_t ocxo_dac_cal;
    uint32_t clk_out_freq;
}app_eep_t;

typedef struct app_state {
    uint32_t log_temp    : 1;
    uint32_t log_vref    : 1;
    uint32_t log_count   : 1;
    uint32_t log_pps     : 1;
    uint32_t log_vocxo   : 1;
    uint32_t count_mode  : 1;
    uint32_t gps_fix     : 1;
    uint32_t gps_tunnel  : 1;
    uint32_t ready       : 1;

    app_eep_t eep;
    uint32_t log_tick;
    uint64_t up_time;
    QueueHandle_t event;
}app_t;

static app_t sys;

#if defined(ENABLE_I2C) && defined(ENABLE_CLI)
static uint8_t i2c_device_addr;
#endif

#if defined(ENABLE_COUNT) && defined(ENABLE_CLI)
static countres_t count;

static void countHandler(countres_t cnt)
{
    count = cnt;
    if(sys.ready){
        enum sys_evt evt = SYS_EVT_COUNT;
        xQueueSendFromISR(sys.event, &evt, 0);
    }
}
#endif

#ifdef ENABLE_PPS
static void ppsHandler(void)
{
    if(sys.ready){
        enum sys_evt evt = SYS_EVT_PPS;
        xQueueSendFromISR(sys.event, &evt, 0);
    }
}
#endif

#if defined(ENABLE_APP_PRINT)
/**
 * @brief
 * @param start
 * @param mid
 * @param end
 * @param len
 */
static void titleLine(char start, char mid, char end, uint8_t len)
{
    char buf[len + 2];

    buf[0] = start;
    buf[len + 1] = end;
    memset(buf+1, mid, len);
    APP_PRINT(buf);
}
#endif

#if defined(ENABLE_ADC) && defined(ENABLE_APP_PRINT)

static size_t put_u32(char *p, uint32_t v)
{
    char tmp[10]; size_t n = 0, i;
    do { tmp[n++] = '0' + v % 10; v /= 10; } while (v);
    for (i = 0; i < n; i++) p[i] = tmp[n - 1 - i];
    return n;
}

static size_t put_i32(char *p, int32_t v)
{
    if (v < 0) { *p = '-'; return 1 + put_u32(p + 1, (uint32_t)(-(int64_t)v)); }
    return put_u32(p, (uint32_t)v);
}

static int plotAdc(const uint8_t *channels, uint8_t count)
{
    char buf[16 + count * 12];
    size_t len = 0;

    buf[len++] = '$';
    len += put_u32(buf + len, pdTICKS_TO_MS(xTaskGetTickCount()));
    for (uint8_t i = 0; i < count; i++) {
        buf[len++] = ',';
        len += put_i32(buf + len, adcVoltageGet(channels[i]));
    }
    buf[len++] = '\n';

    serial2.write(buf, len);
    return 0;
}

/**
 * @brief Obtain external temperature using adc and k type thermistor
 * @param
 * @return temperature in degre C
 */
static float tempRead(void)
{
    int voltage = adcConversionGet(ADC_CHANNEL_TS_EXT);
    int oxco_vcc = adcConversionGet(ADC_CHANNEL_OXCO_VCC) * 2;

    if (voltage == 0)
        return -273.15f;

    // Calculate thermistor resistance
    float r_ntc = (THM_R_FIXED * voltage) / (oxco_vcc - voltage);

    // Apply Beta formula to get temperature in Kelvin
    float temp_k = 1.0f / ( (1.0f / THM_T0) + (1.0f / THM_BETA) * log(r_ntc / THM_R0) );

    // Convert Kelvin to Celsius
    return temp_k - 273.15f;
}
#endif

#ifdef ENABLE_CLI
static QueueHandle_t cli_queue;
#ifdef ENABLE_ADC

static int adcCmd(int argc, char **argv)
{

    if(CLI_IS_PARM_1("help") || argc == 1){
        APP_PRINT("Usage: adc [args]\n");
        APP_PRINT("  chv,  print all channel voltages\n");
        APP_PRINT("  cal,  recalibrate adc\n");
        return CLI_OK;
    }

    adcConversionStart(TRUE);

    if(CLI_IS_PARM_1("cal")){
        APP_PRINT(" vref_raw  : %ld\n", adcCalibrate());
        adcConversionStart(TRUE);
        APP_PRINT(" vref      : %ldmV\n", adcVoltageGet(ADC_CHANNEL_INTRV));
        return CLI_OK;
    }

    if(CLI_IS_PARM_1("chv")){
        APP_PRINT(" VTHT  : %ldmV\n", adcVoltageGet(ADC_CHANNEL_TS_EXT));
        APP_PRINT(" VREF  : %ldmV\n", adcVoltageGet(ADC_CHANNEL_INTRV));
        APP_PRINT(" VDD   : %ldmV\n", adcVoltageGet(ADC_CHANNEL_VDD));
        #ifdef ENABLE_DAC
        APP_PRINT(" VDAC  : %ldmV\n", adcVoltageGet(ADC_CHANNEL_DAC_FB));
        #endif
        APP_PRINT(" VOXCO : %ldmV\n", adcVoltageGet(ADC_CHANNEL_OXCO_VCC));
        return CLI_OK;
    }

    if(CLI_IS_PARM_1("raw")){
        APP_PRINT(" VTHT  : %d\n", adcConversionGet(ADC_CHANNEL_TS_EXT));
        APP_PRINT(" VREF  : %d\n", adcConversionGet(ADC_CHANNEL_INTRV));
        APP_PRINT(" VDD   : %d\n", adcConversionGet(ADC_CHANNEL_VDD));
        #ifdef ENABLE_DAC
        APP_PRINT(" VDAC  : %d\n", adcConversionGet(ADC_CHANNEL_DAC_FB));
        #endif
        APP_PRINT(" VOXCO : %d\n", adcConversionGet(ADC_CHANNEL_OXCO_VCC));
        return CLI_OK;
    }

    return CLI_BAD_PARAM;
}
#endif

#ifdef ENABLE_I2C
static int i2cCmd(int argc, char **argv)
{
    int32_t val;
    uint8_t count;
    uint8_t read = 0;
    uint8_t i2c_buf[64];

    if(!strcmp("help", argv[1]) || argc == 1){
        APP_PRINT("Usage: i2c <operation>\n");
        APP_PRINT("\tscan              scan i2c bus\n");
        APP_PRINT("\tslave <addr>      set slave address (0-7F) for read/write registers\n");
        APP_PRINT("\trd [count]        Read from current location, count (1-64)\n");
        APP_PRINT("\trr <reg> [count]  Read register, reg (0-ff), count (1-64)\n");
        APP_PRINT("\twr <reg> <data>   Write register, reg (0-ff), data (multiple)\n");
        return CLI_OK;
    }

    if(!strcmp("slave", argv[1])){
        if(CLI_Ha2i(argv[2], (uint32_t*)&val)){
            i2c_device_addr = val;
            return CLI_OK;
        }
    }

    if(!strcmp("rd", argv[1])){
        read = 1;
    }

    if( !strcmp("rr", argv[1])){
        read = 2;
    }

    if(read){
        if (read == 2){
            if(CLI_Ha2i(argv[2], (uint32_t*)&val)){
                i2cWrite(i2c_device_addr, (uint8_t*)&val, 1);
                val = 3; // next parameter
            }else{
                return CLI_BAD_PARAM;
            }
        }else{
            val = 2; // next parameter
        }

        count = CLI_Ia2i(argv[val], &val) ? val : 1;

        if(i2cRead(i2c_device_addr, i2c_buf, count) > 0){
            for(uint8_t i = 0; i < count; i ++){
                if( (i & 15) == 0) {
                    if(i == (count - 1)){
                        APP_PRINT_CHAR('\n');
                    }else{
                        APP_PRINT("\n%02X: ", i & 0xF0);
                    }
                }
                APP_PRINT("%02X ", i2c_buf[i]);
            }
            return CLI_OK_LF;
        }else{
            APP_PRINT("I2C Error\n");
        }
        return CLI_OK;
    }

    if(!strcmp("wr", argv[1])){
        if(CLI_Ha2i(argv[2], (uint32_t*)&val)){
            i2c_buf[0] = val;
            if(CLI_Ha2i(argv[3], (uint32_t*)&val)){
                i2c_buf[1] = val;
                i2cWrite(i2c_device_addr, i2c_buf, 2);
            }
        }
        return CLI_OK;
    }

    if( !strcmp("scan", argv[1])){
        APP_PRINT("\n   ");

        for(int i = 0; i < 16; i++){
            APP_PRINT("%02X ", i);
        }

        for(int i = 0; i < 128; i++){
            if( (i & 15) == 0)
                APP_PRINT("\n%02X ", i & 0xF0);

            if(i2cRead(i, &count, 1) == 0){
                APP_PRINT("-- ");
            }else{
                APP_PRINT("%02X ", i);
            }

            //vTaskDelay(1);
        }
        APP_PRINT_CHAR('\n');

        return CLI_OK;
    }

    return CLI_BAD_PARAM;
}
#endif

static int clearCmd(int argc, char **argv)
{
    (void)argc;(void)argv;
    CLI_Clear();
    return CLI_OK;
}

static int clockCmd(int argc, char **argv)
{
    int32_t value;

    if(CLI_IS_PARM_1("help") || argc == 1){
        APP_PRINT("Usage: clk <0|1>\n");
        APP_PRINT("  Select OCXO/LO\n");
        return CLI_OK;
    }

    if(CLI_Ia2i(argv[1], &value)){
        clockSelect((enum clk_sel)(value &1));
        return CLI_OK;
    }

    return CLI_BAD_PARAM;
}

#if ENABLE_CLOCK_GEN
static int clockGenCmd(int argc, char **argv)
{
    uint64_t freq;
    int32_t value;
    i2cbus_t *i2c = board_i2c_get();

    if(CLI_IS_PARM(1, "init")){
        if(clock_gen_init() != CLOCK_OK){
            APP_PRINT("Failed to initialize Si5351\n");
        }
    }

    if (CLI_IS_PARM(1, "start")){
        if(clock_gen_init() != CLOCK_OK){
            APP_PRINT("Failed to initialize clock generator\n");
            return CLI_OK;
        }

        if(CLI_GET_INT_PARM(2, value)){
            if(parseFreq(&freq, argv[3])){
                if(clock_gen_set_frequency(value, freq) == CLOCK_OK){
                    return CLI_OK;
                }
            }
        }

        APP_PRINT("Usage: start <clk> <freq>\n");
    }

    if(!strcmp("trim", argv[1])){
        if(CLI_Ia2i(argv[2], &value)){
            //freq = (10000000 - 1000) * SI5351_FREQ_MULT;
            //parseFreq(&freq, argv[3]);
            int32_t val2 = 0;
            freq = 0;
            //CLI_Ia2i(argv[3], (int32_t*)&val2);
            CLI_Ia2i(argv[3], (int32_t*)&freq);
            freq *= SI5351_FREQ_MULT;
            char c;
            do{
                APP_PRINT("%lu    \r", (uint32_t)(freq + val2));
                c = getchar();
                switch(c){
                    case '+':  val2++; break;
                    case '-':  val2--; break;
                    case '1':  val2 -= 100; break;
                    case '2':  val2 += 100; break;
                    case '3':  val2 -= 1000; break;
                    case '4':  val2 += 1000; break;
                    //case 'r': freq = DAC_MAX_VAL >> 1; break;
                    default: break;
                }
                Si5351_FreqSet((enum si5351_clock)value, freq + val2);
            }while(c != 'q');
        }
    }

    if(!strcmp("reset", argv[1])){
        Si5351_Reset();
    }

     if(!strcmp("enable", argv[1])){
        if(CLI_Ha2i(argv[2], (uint32_t*)&value)){
            Si5351_ClockPwrSet((enum si5351_clock)value, 1);
            Si5351_OutputEnableSet((enum si5351_clock)value, 1);
        }
    }

    if(!strcmp("disable", argv[1])){
        if(CLI_Ha2i(argv[2], (uint32_t*)&value)){
            Si5351_ClockPwrSet((enum si5351_clock)value, 0);
            Si5351_OutputEnableSet((enum si5351_clock)value, 0);
        }
    }
/*
    if (!strcmp("drive", argv[1])){
        uint32_t val1, val2;
        if(CLI_Ha2i(argv[2], &val1)){
            if(CLI_Ha2i(argv[3], &val2)){
                val2 &= 3;
                Si5351_OutputDriveStrengthSet((enum si5351_clock)val1, (enum si5351_drive)val2);
            }
        }
    }

    if (!strcmp("clk-sel", argv[1])){
        int32_t val1, val2;
        if(CLI_Ia2i(argv[2], &val1)){
            if(CLI_Ia2i(argv[3], &val2)){
                Si5351_ClockSourceSet((enum si5351_clock)val1, (enum si5351_clock_source)val2);
            }
        }
    }

    if (!strcmp("clk-r-div", argv[1])){
        int32_t val1, val2;
        if(CLI_Ia2i(argv[2], &val1)){
            if(CLI_Ia2i(argv[3], &val2)){
                Si5351_ClockRdivSet((enum si5351_clock)val1, (enum si5351_clock_r_div)val2);
            }
        }
    }
*/
    return CLI_OK;
}
#endif

#ifdef ENABLE_COUNT
static int countCmd(int argc, char **argv)
{
    if(CLI_IS_PARM_1("help") || argc == 1){
        APP_PRINT("Usage: count [args]\n");
        APP_PRINT("  start\n");
        APP_PRINT("  stop\n");
        APP_PRINT("  mode <0|1>,\t0: Reciprocal, 1: Direct\n");
        APP_PRINT("  src <0|1>,\t0: CLK_OUT, 1: CLK_IN\n");
        return CLI_OK;
    }

    if(CLI_IS_PARM_1("start")){
        countEocSet(countHandler);
        countStart();
        return CLI_OK;
    }

    if(CLI_IS_PARM_1("stop")){
        countStop();
        return CLI_OK;
    }

    if(CLI_IS_PARM_1("mode")){
        sys.count_mode = !!(argv[2][0] == '1');
        countConfig(sys.count_mode ?
            COUNT_CFG_DIRECT : COUNT_CFG_RECIPROCAL);
        return CLI_OK;
    }

    if(CLI_IS_PARM_1("src")){
        countGateSelect(argv[2][0] == '1' ?
            GATE_SEL_EXT : GATE_SEL_CLKO);
        return CLI_OK;
    }

    return CLI_BAD_PARAM;
}
#endif

#ifdef ENABLE_DAC
static int dacCmd(int argc, char **argv)
{
    int32_t val;

    if(!strcmp("help", argv[1]) || argc == 1){
        APP_PRINT("Usage: dac [args]\n");
        APP_PRINT("\tNo args for current duty value\n");
        APP_PRINT("\tset <val>,\tset duty cycle 0-4095\n");
        APP_PRINT("\ttrim <+|-|r|q>, Enter trim mode\n\n");

        APP_PRINT("Val: %d\n", dacValueGet());
        return CLI_OK;
    }

    if(!strcmp("set", argv[1])){
        if(CLI_Ia2i(argv[2], &val)){
            dacValueSet(val);
            return CLI_OK;
        }
    }

    if(!strcmp("trim", argv[1])){
        val = dacValueGet();
        char c;
        do{
            APP_PRINT("%lu    \r", val);

            xQueueReceive(cli_queue, &c, portMAX_DELAY);

            switch(c){
                case '+': if(val < DAC_MAX_VAL) val++; break;
                case '-': if(val > 0) val--; break;
                case 'r': val = DAC_MAX_VAL >> 1; break;
                default: break;
            }
            dacValueSet(val);
        }while(c != 'q');

        return CLI_OK;
    }

    return CLI_BAD_PARAM;
}
#endif

#ifdef ENABLE_GPS
static int gpsCmd(int argc, char **argv)
{
    if(CLI_IS_PARM_1("help") || argc == 1){
        APP_PRINT("Usage: gps [args]\n");
        APP_PRINT("  en <0|1>      Enable gps module\n");
        APP_PRINT("  tunnel <0|1>  Print NMEA sentences\n");
        return CLI_OK;
    }

    if(CLI_IS_PARM_1("en")){
        gpsEnableSet(argv[2][0] == '1');
        return CLI_OK;
    }

    if(CLI_IS_PARM_2("tunnel")){
        sys.gps_tunnel = !!(argv[3][0] == '1');
        return CLI_OK;
    }

    return CLI_BAD_PARAM;
}
#endif

#ifdef ENABLE_PPS
static int ppsCmd(int argc, char **argv)
{
    if(CLI_IS_PARM_1("help") || argc == 1){
        APP_PRINT("Usage: pps [args]\n");
        APP_PRINT("  src <0|1>,\t0: PPS_SOC, 1: PPS_GPS\n");
        APP_PRINT("  sync          Sync pps with external pps\n");
        APP_PRINT("  pulse <val>   pulse in 100us units 0..9999\n");
        //APP_PRINT("  int <0|1>     attach interrupt to pps\n");
        return CLI_OK;
    }

    if(CLI_IS_PARM_1("sync")){
        ppsSync();
        return CLI_OK;
    }

    if(CLI_IS_PARM_1("pulse")){
        int32_t unit;
        if(CLI_GET_INT_PARM(2, unit)){
            if(unit < 10000){
                ppsPulseSet(unit);
                return CLI_OK;
            }
        }
    }

    //if(CLI_IS_PARM_1("int")){
    //    ppsInt((argv[2][0] == '1') ? ppsHandler : NULL);
    //    return CLI_OK;
    //}

    if(CLI_IS_PARM_1("src")){
        ppsSelect((argv[2][0] == '0') ? PPS_SEL_SOC : PPS_SEL_GPS);
        return CLI_OK;
    }

    return CLI_BAD_PARAM;
}
#endif

static int resetCmd(int argc, char **argv)
{
    (void)argc;(void)argv;
    board_reset();
    return CLI_OK;
}

static int sysCmd(int argc, char **argv)
{
    if(CLI_IS_PARM_1("help") || argc == 1){
        APP_PRINT("Usage: sys [args]\n");
        APP_PRINT("  log <temp|adc|count> <0|1>   Log enable\n");
        APP_PRINT("  mco <src> <div>              Main clock output 0-15 0-15\n");
        APP_PRINT("  status\n");

        return CLI_OK;
    }

    if(CLI_IS_PARM_1("mco")){
        int32_t src, div;
    #ifdef BOARD_DK415
        if(CLI_GET_INT_PARM(2, src) && CLI_GET_INT_PARM(3, div)){
            mco(src, div);
        }
    #else
        if(CLI_GET_INT_PARM(2, src)){
            mco(src);
        }
    #endif
        return CLI_OK;
    }

    if(CLI_IS_PARM_1("log")){
        if(CLI_IS_PARM_2("temp")){
            sys.log_temp = !!(argv[3][0] == '1');
            return CLI_OK;
        }

        if(CLI_IS_PARM_2("adc")){
            sys.log_vref = !!(argv[3][0] == '1');
            return CLI_OK;
        }
    }

    if(CLI_IS_PARM_1("status")){
        float temp = tempRead();
        APP_PRINT(" OCXO Temp  : %d.%d\xf8\x43\n", (int)temp, (int)(temp*10)%10);
        //APP_PRINT(" VOXCO      : %ldmV\n", adcVoltageGet(ADC_CHANNEL_OXCO_VCC) * 2);
        //APP_PRINT(" VDAC OUT   : %ldmV\n", adcVoltageGet(ADC_CHANNEL_DAC_FB));
        //APP_PRINT(" ADC VREF   : %ldmV\n", adcVoltageGet(ADC_CHANNEL_INTRV));
        //APP_PRINT(" VDD        : %ldmV\n", adcVoltageGet(ADC_CHANNEL_INTRV)); // Assemble voltage divider
    #ifdef ENABLE_COUNT
        APP_PRINT(" Last count : %lu\n", count.integer);
    #endif
    #ifdef ENABLE_PPS
        APP_PRINT(" PPS Out    : %s\n", ppsSelectGet() == PPS_SEL_GPS ? "GPS" : "SOC");
    #endif
        APP_PRINT(" CLK Out    : %s\n", clockSelectGet() == CLK_SEL_SOC ? "SOC" : "LO");
    #ifdef ENABLE_GPS
        APP_PRINT(" GPS -> EXT : %d\n", ppsGpsOutEnGet());
    #endif
        // DAC output % ?
        // GPS Locked / PPS available
        // PLL status
        // ADC status
        uint32_t totalSec   = sys.up_time / 1000;
        uint32_t totalHours = totalSec / 3600;
        uint8_t hh = totalHours;
        uint8_t mm = (totalSec / 60) % 60;
        uint8_t ss = totalSec % 60;

        APP_PRINT("Up Time: %02d:%02d:%02d\n", hh, mm, ss);
        return CLI_OK;
    }

    return CLI_BAD_PARAM;
}

static int testCmd(int argc, char **argv)
{
    if(CLI_IS_PARM_1("help") || argc == 1){
        APP_PRINT("Usage: test [args]\n");
        APP_PRINT("  leds,      Cycle all leds\n");
        APP_PRINT("  pps <0|1>, Route PPS_GPS to EXT_IN\n");
        return CLI_OK;
    }

    if(CLI_IS_PARM_1("leds")){
        ledSet(LED_ALL, 0);
        for(enum led_tag i = LED_LOCK; i < LED_ALL; i++){
            ledSet(i, 1);
            vTaskDelay(pdMS_TO_TICKS(800));
            ledSet(i, 0);
        }

        vTaskDelay(pdMS_TO_TICKS(500));
        return CLI_OK;
    }

    if(CLI_IS_PARM_1("pps")){
        ppsTest((argv[2][0] == '0') ? PPS_TEST_OFF : PPS_TEST_ON);
    }

    // ADC
    // DAC
    return CLI_BAD_PARAM;
}

static int helpCmd(int argc, char **argv)
{
    (void)argc; (void)argv;
    APP_PRINT("\nBase commands:\n");
    APP_PRINT("  reset   system reset\n");
    APP_PRINT("  clear   clear window\n");
    APP_PRINT("  sys     system control\n");
    APP_PRINT("  test    system blocks\n");

    APP_PRINT("\nFeature commands:\n");
#ifdef ENABLE_I2C
    APP_PRINT("  i2c     i2c subsystem\n");
#endif
#ifdef ENABLE_DAC
    APP_PRINT("  dac     dac subsystem\n");
#endif
#ifdef ENABLE_ADC
    APP_PRINT("  adc     adc subsystem\n");
#endif
#ifdef ENABLE_CLK
    APP_PRINT("  clk     clock output\n");
#endif
#ifdef ENABLE_GPS
    APP_PRINT("  gps     gps subsystem\n");
#endif
#ifdef ENABLE_PPS
    APP_PRINT("  pps     pps subsystem\n");
#endif
#ifdef ENABLE_PPS
    APP_PRINT("  count   Frequency counter\n");
#endif

    APP_PRINT_CHAR('\n');

    return CLI_OK;
}

cli_command_t cli_cmds [] = {
    {"help", helpCmd},
    {"reset", resetCmd},
    {"clear", clearCmd},
    {"sys", sysCmd},
    {"test", testCmd},
    {"clk", clockCmd},
#ifdef ENABLE_I2C
    {"i2c", i2cCmd},
#endif
#ifdef ENABLE_GPS
    {"gps", gpsCmd},
#endif
#ifdef ENABLE_DAC
    {"dac", dacCmd},
#endif
#ifdef ENABLE_ADC
    {"adc", adcCmd},
#endif
#if ENABLE_CLOCK_GEN
    {"pll", pllCmd},
#endif
#ifdef ENABLE_COUNT
    {"count", countCmd},
#endif
#ifdef ENABLE_PPS
    {"pps", ppsCmd},
#endif
};

static void cliRxHandler(uint8_t c){ xQueueSendFromISR(cli_queue, &c, 0); }

static void cliTask(void *arg)
{
    (void)arg;

    cli_queue = xQueueCreate(10, 1);
    serial1SetRxCb(cliRxHandler);

    CLI_Init("gpsdo >", &serial1);
    CLI_RegisterCommand(cli_cmds, sizeof(cli_cmds) / sizeof(cli_command_t));

    CLI_LineProcess();

    for(;;){
        uint8_t c;
        if(xQueueReceive(cli_queue, &c, portMAX_DELAY) != pdPASS){
            continue;
        }

        if(CLI_LinePushChar(c) == CLI_LINE_READ){
            CLI_LineProcess();
        }
    }
}
#endif /* ENABLE_CLI */

static void sysTask(void *arg)
{
    (void)arg;
    enum sys_evt evt;

    sys.event = xQueueCreate(4, 1);
    sys.ready = TRUE;

    for( ;; ){
        TickType_t start_ticks = xTaskGetTickCount();
        if(xQueueReceive(sys.event, &evt, portMAX_DELAY) != pdPASS){
            continue;
        }

        switch(evt){
            case SYS_EVT_PPS:
            #ifdef ENABLE_I2C
                static uint8_t pps_led_color;
                pps_led_color = (pps_led_color < 6) ? pps_led_color + 1 : 1;
                ledSet(LED_PPS_RGB, pps_led_color);
            #endif
            break;

            case SYS_EVT_COUNT:
            #if defined(ENABLE_COUNT) && defined(ENABLE_CLI)
                if(sys.count_mode){
                    int int_part = count.integer;
                    int frac_part = (int)((count.integer - int_part) * 1000);
                    APP_PRINT("\r%d.%03d ", int_part, frac_part);
                }
            #endif
            break;
            case SYS_EVT_GPS:
            #ifdef ENABLE_GPS
                if(sys.gps_tunnel){
                    const char *sentence = nmeaSentenceGet();
                    if(sentence){
                        APP_PRINT("%s", sentence);
                    }
                }
            #endif
            break;
            case SYS_EVT_OCXO:
            break;
            default:
            break;
        }

        TickType_t elapsed_ticks = xTaskGetTickCount() - start_ticks;
        sys.up_time += pdTICKS_TO_MS(elapsed_ticks);;
    }
}

static void logTask(void *arg)
{
    (void)arg;
    TickType_t xLastWakeTime;

    xLastWakeTime = xTaskGetTickCount();

    for( ;; ) {
        /* Print log data */
#if defined(ENABLE_ADC) && defined(ENABLE_APP_PRINT)
        adcConversionStart(TRUE);
        if(sys.log_temp){
            float temp = tempRead();
            APP_PRINT("\rTemp %d.%d ", (int)temp, (int)(temp*10)%10);
        }

        if(sys.log_vref){
            //APP_PRINT("Vrefint %ldmV", adcVoltageGet(ADC_CHANNEL_INTRV));
            plotAdc((const uint8_t[]){
                ADC_CHANNEL_INTRV,
                ADC_CHANNEL_VDD,
                ADC_CHANNEL_OXCO_VCC,
                ADC_CHANNEL_DAC_FB
            }, 4);
        }
#endif
        vTaskDelayUntil( &xLastWakeTime, pdMS_TO_TICKS( SYS_LOG_TICK ) );
    }
}

/**
  * @brief  main function.
  * @param  none
  * @retval none
  */
void app(void *arg)
{
    (void)arg;

    #ifdef ENABLE_APP_PRINT
    sysclock_t clocks;
    CLOCK_GetAll(&clocks);

    APP_PRINT_CHAR('\n');
    // using encoding CP437
    titleLine('\xc9', '\xcd', '\xbb', 40);
    APP_PRINT_CHAR('\n');
    APP_PRINT("\xba gpsdo %s                           \xba\n", VERSION);
    APP_PRINT("\xba core speed\t%3dMHz                   \xba\n", (uint16_t)(clocks.cpu/1000000UL));
    APP_PRINT("\xba revision\t %c                       \xba\n", revisionGet());
    APP_PRINT("\xba pclk1 \t%3dMHz                   \xba\n", (uint16_t)(clocks.clk1/1000000UL));
    APP_PRINT("\xba pclk2 \t%3dMHz                   \xba\n", (uint16_t)(clocks.clk2/1000000UL));
    APP_PRINT("\xba adcclk\t%3dMHz                   \xba\n", (uint16_t)(clocks.clk3/1000000UL));
    titleLine('\xc8', '\xcd', '\xbc', 40);
    APP_PRINT_CHAR('\n');
    #endif

    //memset(&sys, 0, sizeof(sys));

    #ifdef ENABLE_EEPROM
    eepromInit(sizeof(app_eep_t));
    #endif

    #ifdef ENABLE_DAC
    dacValueSet(2603); //sys.eep.ocxo_dac_cal);
    dacEnable(1);
    #endif

    #ifdef ENABLE_GPS
    gpsInit(&serial2);
    #endif

    #ifdef ENABLE_PPS
    ppsInt(ppsHandler);
    #endif

    WDT_Init(WDT_TIMEOUT);

    clockFrequencySet(10000000);
    clockSelect(CLK_SEL_SOC);

#ifdef ENABLE_COUNT
    countGateSelect(GATE_SEL_CLKO);
#endif
#ifdef ENABLE_PPS
    ppsSelect(PPS_SEL_SOC);
#endif

    const app_tsk_t app_tasks [] = {
        {sysTask, "sys", configMINIMAL_STACK_SIZE, NULL, 1},
        {logTask, "log", configMINIMAL_STACK_SIZE, NULL, 1},
        #ifdef ENABLE_CLI
        {cliTask, "cli", configMINIMAL_STACK_SIZE * 8, NULL, 1},
        #endif
    };

    uint8_t napptks = sizeof(app_tasks) / sizeof(app_tsk_t);
    TaskHandle_t happtsk[napptks];
    const char *tresult;

    for(uint8_t i = 0; i < napptks; i++){
        if(xTaskCreate(
            app_tasks[i].pxTaskCode,
            app_tasks[i].pcName,
            app_tasks[i].uxStackDepth,
            app_tasks[i].pvParameters,
            app_tasks[i].uxPriority,
            (happtsk + i)) != pdPASS){
            tresult = "failed";
        }else{
            tresult = "started";
        }

        DBG_INF("Task %s %s", app_tasks[i].pcName, tresult);
    }

    vTaskDelete(NULL);
}

#if configUSE_IDLE_HOOK == 1
void vApplicationIdleHook()
{
    for(;;) {
        WDT_Reset();
    }
}
#endif

