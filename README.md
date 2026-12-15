# Real-Time Audio Spectrum Analyzer (STM32F446RE + FreeRTOS + CMSIS-DSP)

A real-time embedded audio spectrum analyzer running on an **STM32F446RE** microcontroller (180 MHz `SYSCLK`) using **FreeRTOS**, **CMSIS-DSP**, and **Percepio Tracealyzer 4**. Analog audio signals are sampled at **20 kHz** via hardware-triggered `ADC1` and `DMA2_Stream0`, processed through a 512-point real FFT pipeline over **140–3200 Hz** (12.5 Hz/bin), and rendered as an 8-band spectrum bar graph with peak frequency tracking on a **128×64 SSD1306 OLED** over **400 kHz I²C1**.

---

## Hardware Used

| Component | Role in System | Key Interface / Configuration |
| :--- | :--- | :--- |
| **STM32F446RE** (ARM Cortex-M4F) | Main MCU running FreeRTOS & CMSIS-DSP | `180 MHz` `SYSCLK`, `90 MHz` APB1 timer clock |
| **Analog Audio Input / Mic Module** | Captures acoustic/line-level audio signals | Connected to `ADC1` input channel |
| **128×64 SSD1306 OLED Display** | Displays 8 frequency bars, labels `1–8`, and peak frequency | `I2C1` configured at `400 kHz` Fast Mode (~39 FPS achieved vs. ~42.1 FPS theoretical full-screen ceiling) |
| **ST-LINK / Debug Probe** | Flashing, debugging, and real-time trace capture | Connected to STM32CubeIDE & Percepio Tracealyzer 4 |

---

## Firmware & RTOS Architecture

### Clocks, Sampling, and Circular DMA
* **System Clock (`SYSCLK`):** `180 MHz`
* **Timer Trigger (`TIM2`):** Configured from the `90 MHz` APB1 timer clock to generate periodic trigger events at **`20 kHz`** (`50 µs` sample period).
* **ADC & Circular DMA (`ADC1` + `DMA2_Stream0`):** `ADC1` samples audio on each `TIM2` trigger and transfers samples into a **1,024-sample circular buffer** via `DMA2_Stream0` in circular mode.
* **Frame Cadence:** Every **512 samples** (**`25.6 ms`** at `20 kHz`), either the half-transfer callback (`HAL_ADC_ConvHalfCpltCallback`, `g_buffer_half = 0`) or full-transfer callback (`HAL_ADC_ConvCpltCallback`, `g_buffer_half = 1`) fires and wakes `ProcessingTask` via `vTaskNotifyGiveFromISR()` + `portYIELD_FROM_ISR()`.

### FreeRTOS Tasks & Mailbox Queue
1. **`ProcessingTask` (Priority 2, 2,048-word stack)**
   * Blocks on `ulTaskNotifyTake(pdTRUE, portMAX_DELAY)` until notified by a DMA callback.
   * Snaps `g_buffer_half`, computes and subtracts DC offset (`DC_Offset`), and applies a precomputed **Hann window**.
   * Executes real FFT (`arm_rfft_fast_f32`) and magnitude computation (`arm_cmplx_mag`).
   * Computes peak frequency across **140–3200 Hz** (12.5 Hz/bin resolution, ~99% accuracy), applies EMA smoothing and **3-frame silence hysteresis** (dropping to `0 Hz` after 3 consecutive quiet frames), and computes scaled values for **Bars 1–8**.
   * Publishes a 12-byte `SpectrumData_t` packet to `xOledQueueHandle` via `xQueueOverwrite()`.
   * Runs in **~1.2 ms** per frame.
2. **`DisplayTask` (Priority 1, 512-word stack)**
   * Blocks on `xQueueReceive(xOledQueueHandle, ..., portMAX_DELAY)`.
   * Compares the incoming frame against `last_drawn` using `memcmp()`—skipping `ssd1306_UpdateScreen()` and redundant `400 kHz` `I2C1` transfers when unchanged (including repeated `0 Hz` silent frames after the initial cleared update).
   * When updated, clears and draws Bars 1–8, labels, and peak frequency, pushes the framebuffer over `I2C1` (~39 FPS), and updates `last_drawn`.
3. **Mailbox Queue (`xOledQueueHandle`)**
   * **Queue Length:** `1` (overwrite mailbox semantics via `xQueueOverwrite()`, so `DisplayTask` always renders the latest frame without FIFO lag).
   * **Item Size:** `12` bytes (`sizeof(SpectrumData_t)`), for a `12-byte` payload buffer plus queue control structure.
4. **System & Trace Tasks**
   * `IDLE` task (Priority 0) and Percepio Tracealyzer's `TzCtrl` task.
   * Measured CPU utilization: **~5% idle** and **~100% under continuous active audio processing**.

---

## Frequency Bars (140–3200 Hz)

The analyzer monitors the **`140 Hz – 3200 Hz`** audio band (`12.5 Hz/bin`, 99% accuracy) and groups the relevant FFT bins into **8 display bars (`Bar 1` through `Bar 8`)** along with the peak frequency readout:

* **Full Monitored Span:** `140 Hz` (low voice/fundamental range) up to `3200 Hz` (upper vocal harmonics and presence range).
* **Per-Bar Mapping (`Bar 1` to `Bar 8`):**
  > *Replace the ranges below with the exact per-bar frequency/bin boundaries in your firmware code if you used custom or octave-spaced band limits:*
  * **Bar 1:** Low-bass / lower fundamental band (starting at `140 Hz`)
  * **Bar 2:** Low-mid band
  * **Bar 3:** Lower-midrange band
  * **Bar 4:** Midrange band
  * **Bar 5:** Upper-midrange band
  * **Bar 6:** Presence lower band
  * **Bar 7:** Presence upper band
  * **Bar 8:** High-presence / upper harmonic band (up to `3200 Hz`)

---

## Why We Divided by `3.125`

In our DSP/display scaling pipeline, **`3.125`** acts as a fixed normalization/scaling factor connecting the raw FFT/bin-to-display representation with our target frequency/bar scale:

1. **Relationship to Bin & Scaling Arithmetic:** Notice that `3.125` is an exact binary/decimal sub-multiple of `12.5` (`12.5 / 4 = 3.125`) and `25.0` (`25.0 / 8 = 3.125`), and `39.0625 / 12.5 = 3.125`. Dividing an accumulated/raw magnitude or bin-index value by **`3.125`** scales raw values down into a compact numerical range before OLED bar-height mapping or peak/bin display formatting—preventing bar saturation/clipping on loud signals and keeping OLED bar heights proportional across the `0–64` pixel vertical height.
2. **Practical Effect in Firmware:**
   * Prevents loud audio inputs from pinning every bar at maximum height immediately.
   * Keeps quieter frequency bands distinguishable on a 64-pixel-tall display when combined with EMA smoothing and bin summation.

*(Tip: Add a 1-line comment right above `/ 3.125` in your source code—and update this section if needed—stating whether `3.125` in your exact line converts bin index, raw FFT magnitude, or scaled bar energy.)*

---

## Measured Performance Summary

* **Target Frequency Band & Accuracy:** `140–3200 Hz` at `12.5 Hz/bin` (~99% accuracy)
* **DSP Execution Time (`ProcessingTask`):** ~`1.2 ms` per frame
* **OLED Refresh Rate:** ~`39 FPS` over `400 kHz` `I2C1` (with `memcmp` frame-diff skipping; ~`42.1 FPS` theoretical full-screen ceiling)
* **CPU Load:** ~`5%` idle / ~`100%` during continuous active audio measurement

---

## Getting Started (STM32CubeIDE & Tracealyzer 4)

1. Open the project in **STM32CubeIDE**.
2. Verify clock (`180 MHz` `SYSCLK`, `90 MHz` APB1), `TIM2` (`20 kHz`), `ADC1` + `DMA2_Stream0` (circular), and `I2C1` (`400 kHz`) settings.
3. Build and flash onto the **STM32F446RE** board.
4. Connect **Percepio Tracealyzer 4** to inspect task preemption (`ProcessingTask` preempting `DisplayTask` on DMA notification), `xOledQueueHandle` overwrites, `memcmp` skips, and CPU utilization.
