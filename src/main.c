#include "UAC.h"
#include <stm32h750xx.h>

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <time.h>

#define ECHO_CHUNK_PAIRS 128U
#define OUTPUT_STARTUP_PREFILL_PAIRS 480U

#define DELAY_MS WWDG_CFR_W_4
#define DECAY_GAIN_Q15 14746 /* 0.45 in Q15 fixed-point */
#define SAMPLE_RATE 48000U
#define AUDIO_SAMPLE_MAX 8388607
#define AUDIO_SAMPLE_MIN (-8388608)
#define MIN(a, b) ((a) < (b) ? (a) : (b))

#define CHANNELS 4U

static volatile uint32_t systick_ms = 0;

static int32_t saturate_to_s24(int64_t sample)
{
    if (sample > AUDIO_SAMPLE_MAX)
    {
        return AUDIO_SAMPLE_MAX;
    }
    if (sample < AUDIO_SAMPLE_MIN)
    {
        return AUDIO_SAMPLE_MIN;
    }
    return (int32_t)sample;
}

void sys_init(void)
{
    // SystemCoreClockUpdate();
    // SysTick_Config(SystemCoreClock / 1000U);
}
/*
void SysTick_Handler(void) {
    systick_ms++;
    if (systick_ms >= 5000U) {
        systick_ms = 0;
    }
}
*/
int main(void)
{
    uint32_t echo_delay_pairs_left[CHANNELS] = {1447, 1721, 2039, 2417};
    uint32_t echo_delay_pairs_right[CHANNELS] = {1459, 1733, 2053, 2437};
    static int32_t channel_echo_buffer_left[CHANNELS][ECHO_CHUNK_PAIRS];
    static int32_t channel_echo_buffer_right[CHANNELS][ECHO_CHUNK_PAIRS];
    static int32_t echo_buffer_left[ECHO_CHUNK_PAIRS];
    static int32_t echo_buffer_right[ECHO_CHUNK_PAIRS];
    static int32_t input_buffer[ECHO_CHUNK_PAIRS * 2U];
    static int32_t output_buffer[ECHO_CHUNK_PAIRS * 2U];
    static int32_t silence_buffer[ECHO_CHUNK_PAIRS * 2U];
    int32_t *echo_ring_left[CHANNELS] = {NULL};
    int32_t *echo_ring_right[CHANNELS] = {NULL};
    uint32_t ring_write_left[CHANNELS] = {0U, 0U, 0U, 0U};
    uint32_t ring_write_right[CHANNELS] = {0U, 0U, 0U, 0U};

    bool streams_were_active = false;
    bool output_prefilled = false;

    for (uint32_t i = 0U; i < CHANNELS; i++)
    {
        echo_ring_left[i] = malloc(echo_delay_pairs_left[i] * sizeof(*echo_ring_left[i]));
        echo_ring_right[i] = malloc(echo_delay_pairs_right[i] * sizeof(*echo_ring_right[i]));
        if (echo_ring_left[i] == NULL || echo_ring_right[i] == NULL)
        {
            for (uint32_t j = 0U; j <= i; j++)
            {
                free(echo_ring_left[j]);
                free(echo_ring_right[j]);
            }
            return 1;
        }
        memset(echo_ring_left[i], 0, echo_delay_pairs_left[i] * sizeof(*echo_ring_left[i]));
        memset(echo_ring_right[i], 0, echo_delay_pairs_right[i] * sizeof(*echo_ring_right[i]));
        ring_write_left[i] = 0U;
        ring_write_right[i] = 0U;
    }

    sys_init();
    UAC_Init();

    while (1)
    {
        if (!UAC_AreBothStreamsActive())
        {
            if (streams_were_active)
            {
                __NOP();
            }
            streams_were_active = false;
            output_prefilled = false;
            __NOP();
            continue;
        }
        streams_were_active = true;

        if (!output_prefilled)
        {
            uint32_t prefilled = 0U;
            while (prefilled < OUTPUT_STARTUP_PREFILL_PAIRS)
            {
                uint32_t remaining = OUTPUT_STARTUP_PREFILL_PAIRS - prefilled;
                uint32_t chunk = MIN(remaining, ECHO_CHUNK_PAIRS);
                uint32_t accepted = UAC_WriteOutputSamples(silence_buffer, chunk);
                if (accepted == 0U)
                {
                    __NOP();
                    continue;
                }
                prefilled += accepted;
            }
            output_prefilled = true;
        }

        uint32_t available = UAC_AvailableInputSamples();
        if (available == 0U)
        {
            __NOP();
            continue;
        }

        uint32_t readable = MIN(available, ECHO_CHUNK_PAIRS);

        uint32_t read = UAC_ReadInputSamples(input_buffer, readable);
        if (read != 0U)
        {
            for (uint32_t i = 0U; i < read; i++)
            {
                echo_buffer_left[i] = input_buffer[i * 2U];
                echo_buffer_right[i] = input_buffer[i * 2U + 1U];
            }

            for (uint32_t ch = 0U; ch < CHANNELS; ch++)
            {
                uint32_t ring_index_left = ring_write_left[ch];
                uint32_t ring_index_right = ring_write_right[ch];
                for (uint32_t i = 0U; i < read; i++)
                {
                    int32_t delayed_left = echo_ring_left[ch][ring_index_left];
                    int32_t delayed_right = echo_ring_right[ch][ring_index_right];

                    int64_t feedback_left =
                        ((int64_t)delayed_left * DECAY_GAIN_Q15) / 32768;
                    int64_t feedback_right =
                        ((int64_t)delayed_right * DECAY_GAIN_Q15) / 32768;

                    echo_ring_left[ch][ring_index_left] = saturate_to_s24(
                        (int64_t)echo_buffer_left[i] + feedback_left);
                    echo_ring_right[ch][ring_index_right] = saturate_to_s24(
                        (int64_t)echo_buffer_right[i] + feedback_right);

                    channel_echo_buffer_left[ch][i] = delayed_left;
                    channel_echo_buffer_right[ch][i] = delayed_right;

                    ring_index_left++;
                    if (ring_index_left == echo_delay_pairs_left[ch])
                    {
                        ring_index_left = 0U;
                    }
                    ring_index_right++;
                    if (ring_index_right == echo_delay_pairs_right[ch])
                    {
                        ring_index_right = 0U;
                    }
                }
                ring_write_left[ch] = ring_index_left;
                ring_write_right[ch] = ring_index_right;
            }

            for (uint32_t i = 0U; i < read; i++)
            {
                // Scale each comb output by 1/CHANNELS (>> 2 for 4 channels) and apply wet/dry mix
                int64_t wet_left = 0;
                int64_t wet_right = 0;
                for (uint32_t ch = 0U; ch < CHANNELS; ch++)
                {
                    wet_left += channel_echo_buffer_left[ch][i];
                    wet_right += channel_echo_buffer_right[ch][i];
                }
                wet_left >>= 2; // Divide by 4 (CHANNELS)
                wet_right >>= 2;

                // Example: 75% Dry + 50% Wet (adjust gains in Q15)
                echo_buffer_left[i] = (int32_t)(((int64_t)echo_buffer_left[i] * 24576 + wet_left * 16384) >> 15);
                echo_buffer_right[i] = (int32_t)(((int64_t)echo_buffer_right[i] * 24576 + wet_right * 16384) >> 15);
                output_buffer[i * 2U] = echo_buffer_left[i];
                output_buffer[i * 2U + 1U] = echo_buffer_right[i];
            }

            uint32_t written = 0U;
            while (written < read)
            {
                uint32_t remaining = read - written;
                uint32_t accepted = UAC_WriteOutputSamples(
                    &output_buffer[written * 2U], remaining);
                if (accepted == 0U)
                {
                    __NOP();
                    continue;
                }
                written += accepted;
            }
        }
        else
        {
            __NOP();
        }
    }

    return 0;
}