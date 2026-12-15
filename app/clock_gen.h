#ifndef CLOCK_GEN_H
#define CLOCK_GEN_H

#ifdef __cplusplus
extern "C" {
#endif

// Include necessary headers
#include <stdint.h>

typedef enum {
    CLOCK_OK = 0,
    CLOCK_FAIL,

}clockres_t;

/**
 * @brief Sets the frequency of the clock generator.
 *
 * @param frequency Desired frequency in Hz.
 * @return int CLOCK_GEN_SUCCESS on success, CLOCK_GEN_ERROR on failure.
 */
clockres_t clock_gen_set_frequency(uint32_t frequency);

clockres_t clock_gen_set_frequency_from_string(char *str);

/**
 * @brief Gets the current frequency of the clock generator.
 *
 * @return uint32_t Current frequency in Hz.
 */
uint32_t clock_gen_get_frequency(void);

/**
 * @brief Shuts down the clock generator.
 *
 * @return int CLOCK_GEN_SUCCESS on success, CLOCK_GEN_ERROR on failure.
 */
clockres_t clock_gen_shutdown(void);
clockres_t clock_gen_powerup(void);

#ifdef __cplusplus
}
#endif

#endif // CLOCK_GEN_H