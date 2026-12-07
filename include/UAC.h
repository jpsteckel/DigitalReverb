#ifndef UAC_HELPER_H
#define UAC_HELPER_H

#include "stm32h750xx.h"
#include <stdint.h>
#include <stdbool.h>

/*
 * Initialization enables the HSI48 USB clock and OTG FS device, configures
 * endpoints, and starts enumeration. Call once before using any other API.
 */
void UAC_Init(void);

/* Disconnect and disable the USB peripheral and stream callbacks. */
void UAC_DeInit(void);

/* Returns true after either playback or capture alternate interface is active. */
bool UAC_IsStreamActive(void);

/* Returns true only while both playback and capture interfaces are active. */
bool UAC_AreBothStreamsActive(void);

/* Call/dispatch this from OTG_FS_IRQHandler, or leave OTG_FS_IRQHandler in UAC.c. */
void UAC_IRQHandler(void);

/*
 * Audio format is 24-bit-significant signed 32-bit stereo pairs:
 * dst[i*2] = left, dst[i*2+1] = right.
 *
 * AvailableInputSamples: PC playback samples waiting for the DSP.
 * ReadInputSamples: consume PC -> STM32 playback data.
 * WriteOutputSamples: submit STM32 -> PC capture data.
 * All counts are stereo sample pairs, not bytes or individual channels.
 */
uint32_t UAC_AvailableInputSamples(void);
uint32_t UAC_ReadInputSamples(int32_t *dst_interleaved, uint32_t sample_pairs);
uint32_t UAC_WriteOutputSamples(const int32_t *src_interleaved, uint32_t sample_pairs);

/*
 * Optional weak application callbacks:
 * stream callback reports USB AudioStreaming alternate-setting changes;
 * mute callback reports the Feature Unit mute state (volume_db is reserved).
 */
void UAC_OnStreamStateChanged(bool out_active, bool in_active);
void UAC_OnVolumeOrMuteChanged(bool muted, int16_t volume_db);

#endif // UAC_HELPER_H