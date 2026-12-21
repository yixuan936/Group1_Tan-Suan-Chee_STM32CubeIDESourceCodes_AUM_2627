# EEEE2072 Doppler Radar Speed Detector (Group 1)

STM32CubeIDE project for the NUCLEO-L476RG with the LCD keypad shield. It measures the Doppler frequency of an HB100-type signal (or a function generator) and shows the speed on the LCD.

Two measurement methods run at the same time:

| Method | Input pin | How it works | Files |
|---|---|---|---|
| ADC + FFT (Tasks 3, 6) | PA1 (A1) | TIM6 triggers ADC1 at 4 kHz, DMA fills 1024 samples, CMSIS-DSP FFT with Hann window and parabolic interpolation | `adc.c/.h`, `processing.c/.h` |
| Comparator (Task 4) | PC5 (CN10 pin 6) | COMP1 vs 1/2 VREFINT (~0.61 V), rising edges counted over a 1 s TIM7 window | `comparator.c/.h` |

`display.c/.h` (Task 5) contains the LCD driver and the menu:
- **UP** switches the method (Comparator / ADC).
- **DOWN** cycles the unit (m/s, mph, km/h).

Results are also printed over USART2 (115200 baud).

Speed: v = f x c / (2 x 10.525 GHz), about f x 0.01425 m/s. Valid band: 185 to 600 Hz.

## Build and run
1. In STM32CubeIDE: **File > Import > Existing Projects into Workspace**, select this folder.
2. **Project > Build Project**, then **Run**.
3. With no hardware attached, set `SIGNAL_SOURCE 1` in `main.c` to use a built-in 512 Hz test signal. The ADC mode should show 7.30 m/s.
