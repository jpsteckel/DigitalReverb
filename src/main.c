#include "UAC.h"
#include <stm32h750xx.h>

#include <stdint.h>
#include <stdio.h>

#define ECHO_CHUNK_PAIRS 128U
#define ECHO_DELAY_PAIRS 480U

void sys_init(void)
{
    __NOP();
}

int main(void)
{
    static int32_t echo_buffer[ECHO_CHUNK_PAIRS * 2U];
    bool echo_primed = false;

    sys_init();
    UAC_Init();

    while (1)
    {
        if (!UAC_IsStreamActive()) {
            echo_primed = false;
            __NOP();
            continue;
        }

        uint32_t available = UAC_AvailableInputSamples();
        if (!echo_primed) {
            if (available < (ECHO_DELAY_PAIRS + ECHO_CHUNK_PAIRS)) {
                __NOP();
                continue;
            }
            echo_primed = true;
        }

        if (available <= ECHO_DELAY_PAIRS) {
            __NOP();
            continue;
        }

        uint32_t readable = available - ECHO_DELAY_PAIRS;
        if (readable > ECHO_CHUNK_PAIRS) {
            readable = ECHO_CHUNK_PAIRS;
        }
        uint32_t read = UAC_ReadInputSamples(echo_buffer, readable);
        if (read != 0U) {
            uint32_t written = UAC_WriteOutputSamples(echo_buffer, read);
            while (written < read) {
                uint32_t remaining = read - written;
                uint32_t accepted = UAC_WriteOutputSamples(
                    &echo_buffer[written * 2U], remaining);
                if (accepted == 0U) {
                    __NOP();
                    continue;
                }
                written += accepted;
            }
        } else {
            __NOP();
        }
    }

    return 0;
}