
#include "board.h"
#include "si5351.h"
#include "clock_gen.h"
#include "cli_simple.h"

#define CLOCK_GEN_CLK   SI5351_CLK2

/**
 * @brief Convert numeric string into decimal number
 *
 * @param out   pointer to converted number
 * @param str   numeric string in IIII.DD format
 * @return
 */
static uint8_t parseFreq(uint64_t *out, char *str)
{
    uint64_t freq = 0;
    int32_t value;

    char *ptr = str;

    while(*ptr != '\0') {
        if(*ptr == '.'){
            *(ptr++) = '\0';
            // and truncate decimal part into two digits, assuming
            // that buffer has at least three more bytes after '.'
            ptr[2] = '\0';
            // ensure two digits
            if(ptr[1] == '\0'){
                ptr[1] = '0';
            }
            break;
        }
        ptr++;
    }

    // Parse integer part
    CLI_Ia2i(str, &value);
    freq = value * SI5351_FREQ_MULT;
    // Parse decimal part
    value = 0;
    CLI_Ia2i(ptr, &value);
    freq += value;

    if(freq > SI5351_MULTISYNTH_DIVBY4_FREQ * SI5351_FREQ_MULT){
        return 0;
    }

    *out = freq;
    return 1;
}

clockres_t clock_gen_set_frequency_from_string(char *str)
{
    uint64_t freq;

    if(parseFreq(&freq, str)){
        return clock_gen_set_frequency(freq);
    }

    return CLOCK_FAIL;
}

/**
 * @brief Set synthesizer frequency to be generated
 *
 * @param frequency Hz * 10^2
 * @return
 */
clockres_t clock_gen_set_frequency(uint32_t frequency)
{
    enum si5351_clock clk = CLOCK_GEN_CLK;

    return Si5351_FreqSet(clk, frequency) ? CLOCK_FAIL : CLOCK_OK;
}

clockres_t clock_gen_shutdown(void)
{
    enum si5351_clock clk = CLOCK_GEN_CLK;

    Si5351_ClockPwrSet(clk, 0);
    Si5351_OutputEnableSet(clk, 0);

    return CLOCK_OK;
}

clockres_t clock_gen_powerup(void)
{
    enum si5351_clock clk = CLOCK_GEN_CLK;

    if(Si5351_DeviceStatusGet().status.LOL_A == 1){
        Si5351_ClockPwrSet(clk, 1);
        Si5351_OutputEnableSet(clk, 1);
        return CLOCK_OK;
    }

    return CLOCK_FAIL;
}