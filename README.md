## In-Game Reset (IGR) + Dual / Multiple Frequency Oscillator (DFO / MFO) для PlayStation One
Модификация для PlayStation One / PSone (Slim) основана на микроконтроллере RP2040 (Pi, Zero, Tiny), реализует функцию сброса консоли (IGR), функцию смены диска в многодисковых играх (In-Game Disk Switch, IGDS), а так же управляет генератором Si5351 (DFO / MFO).<br><br>
Использование функции IGDS возможно только для XStation или PicoStation. Для PSIO использование этой функции возможно, но только при внутреннем способе установки. Суть работы этой функции заключается в "открытии" лотка диска на короткое время. Не физически, а электрически. Для этого необходим N-канальный MOSFET (например, IRLML2402 или BSS123) и резистор 100К.

### Комбинации кнопок
| Кнопки | Функция |
|--------|---------|
| <kbd>L1 + R1 + SELECT + START</kbd> или <kbd>L2 + R2 + SELECT + START</kbd> | Сброс |
| <kbd>L1 + R1 + SELECT + X</kbd> или <kbd>L2 + R2 + SELECT + X</kbd> | Длинный сброс (возврат в меню XStation) |
| <kbd>L1 + R1 + SELECT + O</kbd> или <kbd>L2 + R2 + SELECT + O</kbd> | Сигнал "открытия" лотка диска |

### Точки подключения
IGR / IGDS:
| Контакт     |    | Назначение |
|-------------|----|------------|
| 3V3         | <- | Цепь питания 3.3V на материнской плате консоли |
| GND         | <- | GND на материнской плате консоли |
| GPIO 1      | -> | Сигнал сброса (IGR) на материнской плате консоли |
| GPIO 2      | -> | Сигнал "отрытия" лотка диска (IGDS) на затвор (GATE) MOSFET |
| GPIO 4      | <- | Контакт 1 в порте 1 консоли (Data) |
| GPIO 5      | <- | Контакт 6 в порте 1 консоли (Attention / Chip Select) |
| GPIO 6      | <- | Контакт 7 в порте 1 консоли (Clock) |

DFO / MFO:
| Контакт     |    | Назначение |
|-------------|----|------------|
| GPIO 12     | -> | Si5351 SDA |
| GPIO 13     | -> | Si5351 SCL |
| GPIO 14     | <- | Cигнал выбора PAL(0) / NTSC(1) от GPU |
| Si5351 VIN  | <- | Цепь питания 3.3V на материнской плате консоли |
| Si5351 GND  | <- | GND на материнской плате консоли |
| Si5351 CLK0 | -> | Тактовый сигнал для GPU, переключается между 53.2034 MHz (PAL) / 53.6931 MHz (NTSC) по уровню сигнала на GPIO 14 |
| Si5351 CLK1 | -> | Тактовый сигнал для GPU, всегда 53.6931 MHz (NTSC) |
| Si5351 CLK2 | -> | Тактовый сигнал поднесущей для видео энкодера, переключается между 4.43 MHz (PAL) / 3.57 MHz (NTSC) по уровню сигнала на GPIO 14 |

Если `GPIO 14` соединить с `GND` или `GPIO 15`, то `CLK0` зафиксируется на частоте 53.2034 MHz (PAL).<br>
Если `GPIO 11` соединить с `GND` или `GPIO 10`, то `CLK2` зафиксируется на частоте 4.43 MHz (PAL).

<p align="center"><img src="/guide/pinout.png"/></p>

Подробные схемы установки находятся в подкаталоге `guide`.


#English Translation:

## In-Game Reset (IGR) + Dual / Multiple Frequency Oscillator (DFO / MFO) for PlayStation One
Modification for PlayStation One / PSone (Slim) based on the RP2040 (Pi, Zero, Tiny) microcontroller, implements the console reset function (IGR), the disc-swapping function in multi-disc games (In-Game Disk Switch, IGDS), and also controls the Si5351 clock generator (DFO / MFO).<br><br>
The IGDS function is only available for XStation or PicoStation. This function can be used with the PSIO, but only with an internal installation. The function works by "opening" the disc tray for a brief moment—not physically, but electrically. This requires an N-channel MOSFET (such as the IRLML2402 or BSS123) and a 100k resistor.

### Button combinations
| Buttons | Function |
|--------|---------|
| <kbd>L1 + R1 + SELECT + START</kbd> or <kbd>L2 + R2 + SELECT + START</kbd> | Reset |
| <kbd>L1 + R1 + SELECT + X</kbd> or <kbd>L2 + R2 + SELECT + X</kbd> | Long reset (return to XStation menu) |
| <kbd>L1 + R1 + SELECT + O</kbd> or <kbd>L2 + R2 + SELECT + O</kbd> | Disc tray "open" signal |

### Wiring
IGR / IGDS:
| Contact     |    | Purpose |
|-------------|----|------------|
| 3V3         | <- | 3.3V power rail on the console motherboard |
| GND         | <- | GND on the console's motherboard |
| GPIO 1      | -> | Reset signal (IGR) on the console motherboard |
| GPIO 2      | -> | "Disc tray open" signal (IGDS) to the MOSFET gate (GATE) |
| GPIO 4      | <- | Pin 1 in controller port 1 (Data) |
| GPIO 5      | <- | Pin 6 in controller port 1 (Attention / Chip Select) |
| GPIO 6      | <- | Pin 7 in controller port 1 (Clock) |

DFO / MFO:
| Contact     |    | Purpose |
|-------------|----|------------|
| GPIO 12     | -> | Si5351 SDA |
| GPIO 13     | -> | Si5351 SCL |
| GPIO 14     | <- | PAL(0) / NTSC(1) selection signal from the GPU |
| Si5351 VIN  | <- | 3.3V power rail on the console motherboard |
| Si5351 GND  | <- | GND on the console's motherboard |
| Si5351 CLK0 | -> | The GPU clock signal switches between 53.2034 MHz (PAL) and 53.6931 MHz (NTSC) based on the signal level at GPIO 14. |
| Si5351 CLK1 | -> | Clock signal for the GPU, always 53.6931 MHz (NTSC) |
| Si5351 CLK2 | -> | The subcarrier clock signal for the video encoder is switched between 4.43 MHz (PAL) / 3.57 MHz (NTSC) based on the signal level at GPIO 14 |

If `GPIO 14` is connected to `GND` or `GPIO 15`, `CLK0` will be locked to a frequency of 53.2034 MHz (PAL).<br>
If `GPIO 11` is connected to `GND` or `GPIO 10`, `CLK2` will be locked to a frequency of 4.43 MHz (PAL).

<p align="center"><img src="/guide/pinout.png"/></p>

Detailed installation diagrams are located in the subdirectory. `guide`.

