# I'm attempting to make a digital reverb pedal for my guitar using DSP

Here's a basic summary of my constraints
| Item | Constraint | Reason |
| --- | --- | --- |
| Microcontroller | STM32H750xx | I had it laying around and it has the 480 MHz clock capable of this project. Specifically I'm using the WeAct Studio mini H750VBT dev board. |
| ADC | Built-in 16-bit ADCs | External ADCs are expensive. I want this to be as low-cost as possible. I'll implement Dual-Gain Ranging to try to get the best audio quality I can. If I do design a PCB for this project, I'll probably add an external 24-bit ADC. |
| DAC | TBD | |
|Testing | HIL using USB Audio Class (UAC) | At the moment, I'm using UAC because it's reasonably easy to use for testing. I can simply set my input and output to the device using sounddevice python library or DAWs like Audacity. |
| Knobs | TBD, likely size, tone, mix (wet/dry), etc | I plan to eventually build a PCB with DAC-inputs from potentiometers as user-interface. |
| Framework & language | CMSIS, C | I'm using CMSIS rather than Arduino because I learned it for a course and quite liked the level of control it gives me. If I had known CMSIS was compatible with C++ when I started, I would be using that, but too late. Also, I am using the PlatformIO IDE. |

Check out processed audio samples yourself in the [Audio tests folder](Audio_tests)

I plan to add more on this project to my portfolio website [jpsteckel.github.io/portfolio](https://jpsteckel.github.io/portfolio)

Thanks for checking this project out!