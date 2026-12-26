# RTM STM32 Firmware

> Acquisition and processing firmware for an STM32 radiometer using the
> Nucleo-F303RE board, HMC349 RF switch, ADL5902 detector, and SHT3x
> reference-temperature sensor.

---

## Main Firmware Modules

| Module | Responsibility |
| --- | --- |
| `config.h` | Board pins, RF switching and ADC timings, decimation, Allan and RFI parameters, detector linearization, UART, and sensor settings |
| `types.h` | RF sources, operating modes, decimated samples, and telemetry frames exchanged with the host |
| `rf_hal.h` / `rf_hal.cpp` | HMC349 switch, TIM2 switching, TIM6 sampling, ADC1/DMA1 acquisition, and SHT3x I2C temperature polling |
| `dsp_pipeline.h` / `dsp_pipeline.cpp` | Trimmed-mean filtering, RFI rejection and counting, detector linearization, decimation, asymmetry compensation, calibration interpolation, and antenna-temperature calculation |
| `allan_tracker.h` / `allan_tracker.cpp` | Allan deviation over accepted samples, `tau_opt` selection, integration-time median filtering, and readiness reporting |
| `telemetry.h` / `telemetry.cpp` | Serial command parsing and CRC-protected ASCII frame transmission |

---

## Hardware Acquisition

### RF and sensor connections

- **HMC349 antenna/reference switch**
  - `D8` selects antenna or 50-ohm reference.
  - `D9` enables the switch. The switch is enabled with a low level.
- **ADC input:** `A0` / `PA0` / ADC1 channel 1
- **Reference-temperature sensor:** SHT3x, I2C address `0x44`

### Timing and buffers

- Current configuration uses a Dicke frequency of **2 Hz**, with **250-ms half
  periods** and a **200-ms blanking interval**.
- This leaves about 50 ms in each phase for acquisition; the 256 ADC samples
  take about 2.048 ms at 125 kHz.
- DMA acquisition starts after the configured blanking interval.
- TIM6 triggers ADC1 at **125 kHz**.
- ADC1 collects **256 samples** for each phase.
- The antenna and reference phase data use ping-pong DMA storage.

---

## Measurement Flow

1. TIM2 switches between the antenna and 50-ohm reference at the configured
   Dicke frequency.
2. TIM6 starts ADC1/DMA1 acquisition after the configured blanking interval.
3. Each 256-sample half-phase buffer is sorted and filtered with a 12.5%
   symmetric trimmed mean.
4. Dicke cycles are decimated toward the 10-Hz target telemetry rate. Since
   the current Dicke rate is 2 Hz, `DECIMATION_FACTOR` is 1 and the firmware
   produces about two telemetry samples per second; it does not upsample to
   10 Hz.
5. The ADL5902 voltage is linearized into the detector power scale.
6. Asymmetry compensation and Allan-deviation/adaptive filtering are applied.
7. The antenna-temperature estimate is calculated using the SHT3x reference
   temperature.
8. The result is sent over UART at 460800 baud as a CRC-protected ASCII frame.

At the current 2-Hz sample rate, Allan evaluation starts after 32 accepted
samples (about 16 seconds), refreshes every eight accepted samples (about
4 seconds), and retains up to 128 samples (about 64 seconds). The octave search
covers averaging factors from 1 through 32, with the selected `tau_opt`
stabilized by a five-estimate median.

The SHT3x temperature is polled asynchronously once per second. Incoming sensor
bytes are checked using the Sensirion SHT3x CRC-8 polynomial before the
temperature is updated.

---

## Asymmetry Calibration

`CMD:CAL_ASYM` begins asymmetry calibration. The firmware averages ten
decimated antenna and reference samples before calculating the asymmetry
coefficient `k`. At the current 2-Hz sample rate, collecting ten samples takes
about five seconds.

After calibration, the firmware:

- switches back to measuring mode;
- creates a piecewise-linear kappa interpolation across the calibration interval;
- recalculates the retained measurement history, up to 300 samples (about
  150 seconds at the current 2-Hz sample rate);
- sends the retrospectively corrected samples as `$RTM_COR` frames.

Measurement samples enter the 300-sample history buffer. Calibration samples
are processed separately and are not added to the measurement history.

## RFI Rejection

The DSP rejects a sample if either detector voltage reaches 3100 mV or if the
reference voltage jumps more than 20 mV from its tracked baseline. The baseline
uses an EMA with `alpha = 0.10` and is updated only from accepted samples. A
rejected sample is still transmitted for diagnostics, marked by
`rfi_rejected=1`, and included in the cumulative `rfi_reject_count`; it is not
added to the Allan tracker, calibration accumulator, or retrospective history,
so calculations use accepted samples only. The displayed filtered result
remains based on the last accepted samples. The count resets with `CMD:RESET`,
and the reference baseline is reinitialized after asymmetry calibration.

---

## Serial Telemetry

### Operational Frame

```text
$RTM,<counter>,<timestamp_ms>,<mode>,<ready>,<V_ant>,<V_et>,<dV_cor>,<T_A>,<T_et>,<kappa>,<tau_opt>,<sigma_T>,<rfi_rejected>,<rfi_reject_count>*<CRC16>
```

The frame uses:

- CRC-16-CCITT with initial value `0xFFFF` and polynomial `0x1021`;
- values formatted for host logging and plotting;
- `rfi_rejected` is `1` when the current sample is rejected, otherwise `0`;
- `rfi_reject_count` counts rejected RFI samples since the last study reset;
- clients may omit these trailing fields when reading older `$RTM` frames;
- uppercase hexadecimal CRC digits padded to four characters.

### Retrospective Correction Frame

```text
$RTM_COR,<timestamp_ms>,<dV_interp>,<T_A_interp>,<k_interp>*<CRC16>
```

This frame is emitted after a completed asymmetry calibration to report the
historical samples corrected with interpolated kappa.

### Commands

Send commands as newline-terminated ASCII text:

| Command | Action |
| --- | --- |
| `CMD:START` | Switch to measuring mode |
| `CMD:STOP` | Stop acquisition and wait in idle mode |
| `CMD:RESET` | Reset DSP history, decimation accumulators, RFI tracking/count, and Allan buffers without changing the selected calibration or discarding transport settings |
| `CMD:CAL_ASYM` | Calibrate asymmetry coefficient `k` |
| `CMD:KCAL=<value>` | Set the detector scale in linearized units per degree C |
| `CMD:DTDOP=<value>` | Set the allowed temperature-ready error in degrees C |

Numeric command values must be finite and within the firmware validation
ranges. `START`, `STOP`, `RESET`, and `CAL_ASYM` produce `OK:<command>` status
acknowledgements.

---

## Configuration

- Hardware pins and acquisition/processing constants: [`include/config.h`](include/config.h)
- Main project settings: [`platformio.ini`](platformio.ini)

### Build and upload

```sh
platformio run --target upload
```

### Serial monitor

The serial monitor should use 460800 baud:

```sh
platformio device monitor --baud 460800
```

---

## Tests

The native test environment covers trimmed mean filtering, ADL5902
linearization, asymmetry calibration/interpolation, history-buffer wraparound,
Allan-deviation edge behavior, RFI rejection, CRC-16-CCITT, and serial command
validation, including `CMD:RESET`.

### Run native unit tests

```sh
platformio test -e native
```

### Build the STM32 firmware

```sh
platformio run -e nucleo_f303re
```
