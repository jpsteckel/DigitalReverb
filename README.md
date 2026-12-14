# I'm attempting to make a digital reverb pedal for my guitar using DSP

Here's a basic summary of my constraints
| Item | Constraint | Reason |
| --- | --- | --- |
| Microcontroller | STM32H750xx | I had it laying around and it has the 480 MHz clock capable of handling this project. Specifically I'm using the WeAct Studio mini H750VBT dev board. |
| ADC | Built-in 16-bit ADCs | External ADCs are expensive. I want this to be as low-cost as possible. I'll implement Dual-Gain Ranging to try to get the best audio quality I can. If I do design a PCB for this project, I'll probably add an external 24-bit ADC. |
| DAC | TBD | |
|Testing | HIL using USB Audio Class (UAC) | At the moment, I'm using UAC because it's reasonably easy to use for testing. I can simply set my input and output to the device using sounddevice python library or DAWs like Audacity. |
| Knobs | TBD, likely size, tone, mix (wet/dry), etc | I plan to eventually build a PCB with DAC-inputs from potentiometers as user-interface. |
| Framework & language | CMSIS, C | I'm using CMSIS rather than Arduino because I learned it for a course and quite liked the level of control it gives me. If I had known CMSIS was compatible with C++ when I started, I would be using that, but too late. Also, I am using the PlatformIO IDE. |
| Reverb type | Feedback-delay network | This is a simple method that can be processed on my microcontroller. I believe I will be sacrificing some latency, but it's a good starting point. |

## How it works
### The basics
The reverb works on the principle of a feedback delay.

![Example of feedback delay](Images/Delay-line_block_diagram.png))

Where the delayed signal is multiplied by some gain and fed back into the main signal, causing an echo effect. Real-life room reverb is really the same as an echo, but with many more diffused echos at effectively random delays.

To emulate that effect, we use multi-channel delays. Here, I am using 4 channels due to processing time constraints on the microprocessor. Each channel is delayed by a different number of samples.

The DSP uses four internal FDN channels, but the firmware's USB Audio Class
playback and capture streams are mono.

### Feedback Delay Network

The different delay times selected are mutually prime numbers, so that their multiples overlap as little as possible.

![Mutually prime numbers](Images/Simulated_4-channel_mutual_primes.png)
Delay values represented in Desmos

Here, the x axis is in samples and the y axis is in % decay (from the original signal), with a decay gain of 90%. Each spike is an echo, and each color represents a channel.

Notice that because we are using mutually prime numbers, the resulting echos almost never line up on the x-axis. This is a simple way to get perceived random echos without wasting processing power.

The output of the channels is then combined, divided by the number of channels, and this wet signal is then added back to the dry signal for a complete mixed reverb-ish effect.

Here is the audio output with these exact parameters:
![4-channel audio signal](Images/click_4-channel_d90.png)

### Diffusion

The problem is that you still hear discrete echos using this method. The next step is to implement a multi-channel all-pass filter to acheive diffusion. The goal is to get out the same total amount of "energy" over time as you put into the filter, without changing its spectrum, while diffusing the signal over time.

Each diffusion works like this:
- The four channels are delayed by different numbers of samples determined by mutual primes *(note: these delay times are much less than that of the main FDN loop)*
- The delayed channels are inverted and shuffled
- The shuffled signal is multiplied by a Hadamard matrix, a type of energy-preserving matrix that is used to spread the delayed signals accross the channels.

I combined two of these diffusion steps in series (3 caused processing time issues), resulting in a diffused audio signal in each channel with minimal coloration.

My reverb sends the signal through 2 steps of diffusion, and then runs the diffuse signal through the feedback delay network. This causes the diffuse echos to overlap, much like they would in a real room.

Here is a dry guitar signal (synthesized), and its resulting HIL test output (USB Audio Class):
<video controls src="Audio_tests/guitar_example.mp4"></video>

My final addition to the reverb was a single-pole low-pass filter in the feedback loop with a cuttoff of 8kHz. I added this to prevent high-frequency noise buildup. As you can hear (if the audio works in github's markdown renderer), the guitar audio, especially the strum, has a long, gently decaying tail added to it. For the above example, I'm using a 1x multiplier on the dry signal summed with a 1.5x multiplier on the wet. The next step is to introduce ADC inputs and tunable parameters.

## Implementing Analog Inputs

The room-size control uses a linear potentiometer between 3.3 V and GND, with
its wiper connected to PC2 (ADC3 channel 12). ADC3 is configured for 12-bit
conversion, and TIM5 requests a measurement every 500 ms. The main loop averages
16 conversions and maps the result to 33 room-size settings from 0.5x to 1x
the base delay lengths. The delay buffers keep their original allocation; only
their active lengths change, and their contents are cleared when the setting
changes.

For additional controls, read and smooth their ADC values at this slow rate,
then publish mapped DSP parameters for the audio-processing loop. Give each
control an intentional range and suitable deadband/quantization; avoid heap
allocation or blocking peripheral work in the per-sample processing path.

## Thanks for checking this project out!

Check out processed audio samples yourself in the [Audio tests folder](Audio_tests) I plan to add more on this project to my portfolio website [jpsteckel.github.io/portfolio](https://jpsteckel.github.io/portfolio)