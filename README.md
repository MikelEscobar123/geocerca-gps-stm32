# Geocerca GPS (versión final simplificada) – NUCLEO-F091RC

> *GPS geofence on an STM32 NUCLEO-F091RC. Press a button to store your position as the origin; the board parses NMEA frames, computes the distance with the Haversine formula and drives three LEDs (PWM brightness, alarm beyond 30 m, status). Live telemetry goes to a Web Serial monitor in the browser. Documentation in Spanish.*

![Monitor web](docs/monitor.png)

Pulsas un botón y la placa guarda tu posición GPS como origen. A partir de ahí:

| LED | Pin | Comportamiento |
|---|---|---|
| Rojo | PA8 (D7) | Encendido si d > 30 m. Sin GPS conserva su estado |
| Amarillo | PA9 (D8), TIM1_CH2 PWM 1 kHz (PSC 47, ARR 999) | Brillo = distancia / 30 m. Apagado sin GPS u origen |
| Verde | PA10 (D2) | Rápido = sin GPS · lento = listo para guardar · fijo = origen guardado |

Es la misma geocerca que el proyecto completo, sin el simulador:

- **USART1 (RX en PB7, 4800):** solo recibe las tramas del GPS Parallax.
- **USART2 (ST-LINK, 115200):** solo envía la telemetría para `tools/monitor.html`. No recibe nada.

## Código (`Core/Src/main.c`)

Funciones en `USER CODE 0`:

| Función | Qué hace |
|---|---|
| `aGrados` | `ddmm.mmmm` → grados decimales |
| `calcularDistancia` | Haversine |
| `leerGGA` | Posición, satélites y HDOP → distancia y alarma |
| `leerGSV` | Lista de satélites (solo para el monitor) |
| `guardarOrigen` | Pulsador: guarda la posición como origen |
| `actualizarLEDs` | PWM amarillo, rojo y verde (registros `CCR1` y `BSRR`) |
| `checksumOK`, `separarCampos` | Comprueban la trama y la separan en campos |
| `procesarTrama` | Si es GGA o GSV, pasa los campos a `leerGGA` / `leerGSV` |
| `enviarTelemetria` | USART2: líneas `GPS=...` (4 por segundo) y `SAT ...` (1 por segundo) |

Callbacks de la UART en `USER CODE 4`:

| Función | Qué hace |
|---|---|
| `HAL_UART_RxCpltCallback` | USART1, byte a byte: `$` empieza, `
` termina → `trama[]` + `rxFlag` |
| `HAL_UART_ErrorCallback` | Reactiva la recepción si hay un error |

El bucle principal procesa la trama nueva (`rxFlag`), comprueba los 3 s sin posición,
atiende los pulsadores (`flagDownPB3`, `flagDownPB4`), actualiza los LEDs y envía la telemetría.
Las interrupciones del SysTick (`ms++`) y de los pulsadores (antirrebote) están en `stm32f0xx_it.c`.

Diferencias con la versión anterior: sin `__WFI()` (el bucle no duerme), LEDs por registros,
telemetría en dos `if` independientes y el código adaptado al estilo de los ejercicios de clase.

Los parámetros (radio, satélites mínimos, HDOP, tiempos) están en `Core/Inc/main.h`.

`sprintf` imprime decimales con `%f` gracias a `-u _printf_float` en `CMakeLists.txt`. Por eso la
pila y el heap están a 4 KB (en `STM32F091xx_FLASH.ld` y en `geocerca.ioc`).

## Conexiones

| Desde | Hacia |
|---|---|
| GPS 28146 pin 1 GND | GND |
| GPS 28146 pin 2 VCC | +5 V |
| GPS 28146 pin 3 SIO | resistencia 1 kΩ → PB7 (CN7 pin 21) |
| GPS 28146 pin 4 /RAW | GND (activa NMEA a 4800 bit/s) |
| PA8 (D7) | 330 Ω → LED rojo → GND |
| PA9 (D8) | 330 Ω → LED amarillo → GND |
| PA10 (D2) | 330 Ω → LED verde → GND |
| PB3 (D3) | pulsador → GND (pull-up interno) |
| PB4 (D5) | pulsador → GND (pull-up interno) |

## Compilar y grabar

- **VS Code:** preset **Debug** y **F5** (*STM32Cube: Geocerca (ST-LINK)*).
- **Sin VS Code:** arrastra `build/Debug/geocerca.bin` a la unidad **NODE_F091RC**.

## Monitor

Abre `tools/monitor.html` con Chrome o Edge, pulsa **Conectar placa** y elige
*STLink Virtual COM Port*. Muestra los LEDs, la distancia, el mapa, los satélites y la gráfica.
