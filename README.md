# Real-Time FFT Spectrum Analyzer on PSoC 5LP

<p align="center">
  <img alt="Platform" src="https://img.shields.io/badge/Platform-PSoC%205LP-285C82?style=flat-square">
  <img alt="Firmware" src="https://img.shields.io/badge/Firmware-C-526777?style=flat-square">
  <img alt="RTOS" src="https://img.shields.io/badge/RTOS-FreeRTOS-31734B?style=flat-square">
  <img alt="Dashboard" src="https://img.shields.io/badge/Dashboard-Python%20%2F%20Qt-3776AB?style=flat-square">
  <img alt="FFT" src="https://img.shields.io/badge/FFT-128%20point-7556A3?style=flat-square">
  <img alt="Sampling" src="https://img.shields.io/badge/Sampling-100%20kHz-285C82?style=flat-square">
</p>

A real-time embedded spectrum analyzer built for the **CY8CKIT-059 PSoC 5LP prototyping kit**. The microcontroller acquires an analog signal, optionally filters it, computes a complete 128-point fixed-point FFT, and streams the resulting spectrum to a classic laboratory-style Python desktop instrument over USB CDC.

The design combines ping-pong DMA, FreeRTOS task scheduling, exact fixed-point arithmetic and interrupt-driven USB servicing to sustain the full nominal throughput of **781.25 spectra/s at 100 kHz**, with the digital low-pass filter both enabled and disabled, in measured steady-state tests.

<!-- Optional: after capturing a real screenshot of the final instrument, upload it as docs/dashboard.png and uncomment the line below. -->
<!-- ![Live spectrum analyzer with applied LPF and peak measurements](docs/dashboard.png) -->

## Performance at a glance

| Metric | Measured / configured result |
| :--- | ---: |
| Maximum supported sampling frequency | **100 kHz** |
| Nominal sustained spectrum generation rate | **781.25 spectra/s** |
| Nominal achieved performance score | **78,125,000** |
| FFT length / unique output bins | 128 / 65 |
| Median DSP time, LPF off / on | 607 / 745 µs |
| Maximum observed DSP time, LPF off / on | 857 / 1,016 µs |
| Frame interval at 100 kHz | 1,280 µs |
| CPU clock | 76 MHz |
| Flash / SRAM utilization | 11.9% / 29.9% |

> Results are from the final `-O3` hardware benchmarks, using approximately 20-second steady-state windows per sampling rate and filter mode. They are not formal worst-case or endurance guarantees.

## Contents

- [Features](#features)
- [System architecture](#system-architecture)
- [Performance score](#performance-score)
- [Measured results](#measured-results)
- [Repository layout](#repository-layout)
- [Hardware and software requirements](#hardware-and-software-requirements)
- [Firmware setup](#firmware-setup)
- [Python dashboard setup](#python-dashboard-setup)
- [Programming and hardware connections](#programming-and-hardware-connections)
- [Using the dashboard](#using-the-dashboard)
- [Accuracy validation](#accuracy-validation)
- [Engineering optimizations](#engineering-optimizations)
- [Troubleshooting](#troubleshooting)
- [Third-party software and licensing](#third-party-software-and-licensing)

## Features

| Embedded firmware | PC instrument |
| :--- | :--- |
| 12-bit SAR ADC, ping-pong DMA | Live 65-bin spectrum and waterfall |
| 10, 25, 50 and 100 kHz sampling | Hann-specific sub-bin peak estimation |
| Seven-stage radix-2 Q15 FFT | Peak frequency and amplitude annotations |
| Q2.30 second-order Butterworth LPF, true bypass | Applied and draft filter overlays on a separate dB axis |
| Safe runtime configuration transactions | Explicit draft, accepted and applied configuration states |
| FreeRTOS queues and interrupt notifications | DSP and host throughput and score readouts |
| DWT cycle-counter profiling | Multi-tone reference validation and CSV export |
| CRC-protected USB CDC records | Max hold, freeze, scale lock, screenshots and contextual help |

## System architecture

```mermaid
flowchart TD
    IN[Analog signal at P0.0] --> ADC[12-bit SAR ADC]
    CLK[Configurable sampling clock] --> ADC
    ADC --> DMA[Ping-pong DMA: 128 samples per block]
    DMA --> Q[Frame notification queue]
    subgraph MCU[PSOC 5LP - FreeRTOS DSP task]
        Q --> CONV[ADC codes to Q15]
        CONV --> EN{LPF enabled?}
        EN -->|Yes| LPF[Q2.30 Butterworth biquad]
        EN -->|No| BYP[True bypass]
        LPF --> DC[DC correction]
        BYP --> DC
        DC --> WIN[Q15 Hann window]
        WIN --> FFT[128-point fixed-point FFT]
        FFT --> MAG[65 magnitude bins: Q12.4 mV]
        MAG --> PERF[Record completed spectrum and GPIO pulse]
    end
    PERF --> TX[Telemetry queue / USB task]
    TX -->|USB CDC| RX[Python serial receiver]
    RX --> GUI[Live spectrum and peak estimation]
    GUI --> VAL[Reference accuracy validation]
    classDef hw fill:#e1edf6,stroke:#38688d,color:#17354c
    classDef dsp fill:#e0f1e8,stroke:#43816a,color:#183d31
    classDef host fill:#f3ead8,stroke:#a78240,color:#49361a
    class ADC,CLK,DMA,Q hw
    class CONV,EN,LPF,BYP,DC,WIN,FFT,MAG,PERF dsp
    class RX,GUI,VAL host
```

The FFT is computed entirely on the PSoC. The PC receives the 65 unique magnitudes of a real-input transform, including DC and Nyquist, rather than reconstructing the FFT from raw time-domain samples. Host-side interpolation estimates isolated peaks between bins without increasing the underlying FFT resolution.

### Runtime configuration

```mermaid
sequenceDiagram
    participant U as User / dashboard
    participant C as USB communication task
    participant D as DSP task
    U->>U: Edit local draft
    U->>C: Apply configuration (transaction ID)
    C-->>U: Accepted ACK
    C->>D: Pending configuration
    Note over D: Commit at a safe frame boundary
    D-->>C: Applied or failure status
    C-->>U: Final ACK
    D->>C: Spectra under active configuration
    C-->>U: Matching live telemetry
```

Editing a control does not change the acquisition state until Apply is requested and confirmed. The dashboard tracks the local draft and device-applied state separately; failed or timed-out transactions are not treated as successful changes.

### USB communication protocol

| Record | Sync bytes | Record size |
| :--- | :---: | ---: |
| Spectrum telemetry | `AA 55` | 144 bytes |
| Configuration acknowledgement | `AA 56` | 144 bytes |
| Diagnostic telemetry | `AA 57` | 144 bytes |
| Configuration command | `55 AA` | 38 bytes |

Records use CRC-16/CCITT-FALSE. The parser supports partial records and multiple records in a byte stream. Configuration packets include the sampling rate, LPF enable state, cutoff, quantized coefficients and a transaction identifier. The nominal CDC line coding is 115,200 baud; this is not a physical UART throughput limit.

## Performance score

The project evaluation metric combines the **maximum supported sampling frequency** and the **number of complete spectra generated per second on the PSoC**, independently of PC rendering or USB reception:

$$S = F_{s,\max}\,R_{\mathrm{DSP}}$$

For this design, consecutive non-overlapping FFT blocks contain $N=128$ samples. At a selected sampling rate $F_s$, the nominal acquisition-limited update rate is

$$R_{\max}=\frac{F_s}{N}.$$

The nominal score at the maximum supported sampling rate is therefore

$$S_{\max}=\frac{F_{s,\max}^2}{128}=\frac{100000^2}{128}=\boxed{78,125,000}.$$

| Active sample rate | Frame interval | Nominal spectra/s | Active-rate score ceiling |
| ---: | ---: | ---: | ---: |
| 10 kHz | 12.80 ms | 78.125 | 781,250 |
| 25 kHz | 5.12 ms | 195.3125 | 4,882,812.5 |
| 50 kHz | 2.56 ms | 390.625 | 19,531,250 |
| 100 kHz | 1.28 ms | 781.25 | 78,125,000 |

The dashboard displays the active-rate DSP score (`Fs × R_DSP`), which becomes the official metric at 100 kHz, and a separate host score (`Fs × R_host`) for end-to-end reception. It never uses the screen redraw rate as the spectrum generation rate.

The firmware records completion after successful FFT and magnitude processing, before USB queuing. DWT measures elapsed time, and a nominal 2 µs pulse on **P2[0]** provides an independent way to measure the completed-spectrum rate with an oscilloscope or counter. Expect a pulse repetition rate near 781.25 Hz at full 100 kHz throughput. The firmware reports integer spectra/s in the live spectrum records, so a display of 781/s and score 78,100,000 is normal.

## Measured results

### Spectrum throughput

| Sample rate | Nominal spectra/s | PSoC off | PSoC on | Host off | Host on |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 10 kHz | 78.125 | 78.111 | 78.119 | 78.119 | 78.124 |
| 25 kHz | 195.3125 | 195.284 | 195.313 | 195.310 | 195.292 |
| 50 kHz | 390.625 | 390.629 | 390.629 | 390.636 | 390.567 |
| 100 kHz | 781.25 | 781.250 | 781.252 | 781.314 | 781.394 |

Rates are spectra/s; **off/on** denotes LPF bypass/enabled. At 100 kHz, the device completed 15,625 spectra in each approximately 20-second diagnostic interval. Small deviations around the nominal rate reflect finite measurement windows. No DMA overruns, copy failures, USB queue drops, sequence gaps or CRC errors were observed in the final steady-state windows. Transitions and disconnected-host periods are excluded from this zero-loss claim.

### DSP timing and headroom at 100 kHz

```mermaid
flowchart LR
    A["Frame budget<br/>1,280 µs"] --> B["LPF bypass<br/>607 µs median"]
    A --> C["LPF enabled<br/>745 µs median"]
    B --> D["673 µs median headroom"]
    C --> E["535 µs median headroom"]
    classDef available fill:#e1edf6,stroke:#38688d,color:#17354c
    classDef measured fill:#e0f1e8,stroke:#43816a,color:#183d31
    class A available
    class B,C,D,E measured
```

| Timing metric | LPF bypass | LPF enabled |
| :--- | ---: | ---: |
| Median elapsed DSP time | 607 µs | 745 µs |
| Maximum observed spectrum-reported DSP time | 857 µs | 1,016 µs |
| Median timing margin | 52.58% | 41.80% |
| Margin at observed maximum | 33.05% | 20.63% |

Timing margin is `100 × (1 − DSP time / frame interval)`. The measurement may include preemption; it is not total CPU idle time or a certified worst-case execution time.

The archived successful Creator build reported 31,168 of 262,144 bytes of flash and 19,609 of 65,536 bytes of SRAM used. Development regression tests compared 9,752 raw FFT vectors and 1,600 full DSP frames bit-for-bit against the preceding implementation across four compiler optimization levels. Separate arithmetic tests verified DC, magnitude, square root and biquad calculations. Across development, 2,000 configuration stress transactions completed successfully. These are development results, not tests automatically run by this repository.

Physical function-generator checks were reported successful by the project team. Individual measured errors are not included here, so the accuracy limits below should not be read as independently certified worst-case accuracy.

## Repository layout

```text
.
├── firmware/
│   ├── PSoC_Spectrum_Analyzer.cywrk
│   └── SpectrumAnalyzer.cydsn/
│       ├── SpectrumAnalyzer.cyprj
│       ├── SpectrumAnalyzer.cydwr
│       ├── TopDesign/TopDesign.cysch
│       ├── main.c
│       ├── app_config.h
│       ├── acq_dma.c / acq_dma.h
│       ├── dsp_engine.c / dsp_engine.h
│       ├── pc_comm.c / pc_comm.h
│       ├── perf_monitor.c / perf_monitor.h
│       ├── cyapicallbacks.h
│       └── FreeRTOS/
├── dashboard/
│   ├── main.py
│   ├── dashboard_ui.py
│   ├── serial_worker.py
│   ├── protocol.py
│   ├── filter_design.py
│   ├── peak_analysis.py
│   ├── peak_label_layout.py
│   ├── accuracy.py
│   ├── validation_panel.py
│   ├── config_view_state.py
│   ├── instrument_help.py
│   └── requirements.txt
└── README.md
```

Generated component code, build intermediates and machine-specific settings are intended to be regenerated locally by PSoC Creator. The source tree preserves the workspace, hardware design, configuration and application-owned callback definitions.

| Module | Responsibility |
| :--- | :--- |
| [`main.c`](firmware/SpectrumAnalyzer.cydsn/main.c) | FreeRTOS application, configuration lifecycle and DSP coordination |
| [`acq_dma.c`](firmware/SpectrumAnalyzer.cydsn/acq_dma.c) | Ping-pong acquisition and sampling-rate changes |
| [`dsp_engine.c`](firmware/SpectrumAnalyzer.cydsn/dsp_engine.c) | Fixed-point DSP pipeline |
| [`pc_comm.c`](firmware/SpectrumAnalyzer.cydsn/pc_comm.c) | USB CDC protocol, buffering and callbacks |
| [`perf_monitor.c`](firmware/SpectrumAnalyzer.cydsn/perf_monitor.c) | DWT timing and spectrum completion rate |
| [`dashboard_ui.py`](dashboard/dashboard_ui.py) | Interactive instrument UI |
| [`peak_analysis.py`](dashboard/peak_analysis.py) | Hann-specific peak estimator |
| [`accuracy.py`](dashboard/accuracy.py) | Reference matching and accuracy verdicts |

## Hardware and software requirements

| Component | Requirement |
| :--- | :--- |
| Board | CY8CKIT-059 PSoC 5LP Prototyping Kit |
| Device | CY8C5888LTI-LP097, ARM Cortex-M3 |
| Firmware IDE | PSoC Creator 4.4 with ARM GCC 5.4.1 |
| Host | Windows (tested platform) |
| Python | Python 3.11 or 3.12 recommended for a fresh environment; compatible dependency wheels required |
| Programmer | KitProg or compatible SWD programmer |
| Data | USB data cable to target native USB interface |
| Signal source | Function generator / conditioned analog signal |
| Reference equipment | Oscilloscope or calibrated source for validation |

Python dependencies: PyQt5, PyQtGraph, PySerial, NumPy and SciPy. See [`requirements.txt`](dashboard/requirements.txt) for minimum versions.

## Firmware setup

1. Download the repository using **Code → Download ZIP** on GitHub and extract it locally, or clone it using Git.
2. Install [PSoC Creator](https://www.infineon.com/cms/en/design-support/tools/sdk/psoc-software/psoc-creator/) 4.4 with PSoC 5LP device support and the ARM GCC toolchain.
3. Open `firmware/PSoC_Spectrum_Analyzer.cywrk`. Select `SpectrumAnalyzer` as the active project.
4. Verify device `CY8C5888LTI-LP097`. Select the **Debug** configuration, the configuration used for the measured build.
5. Under Project → Build Settings, verify the Cortex-M3 GCC optimization level is **Speed (`-O3`)** and link-time optimization is disabled. Do not switch to Release just for its name.
6. Preserve the supplied TopDesign schematic and Design Wide Resources, including pin mappings, ADC, clock, DMA and USB configuration.
7. Clean and rebuild the project. Creator should regenerate the component APIs and programming output. Confirm the build succeeds and its compiler invocation contains `-O3`.

> **Important:** Preserve `cyapicallbacks.h`. It enables the application USB endpoint interrupt callbacks. Missing callbacks can severely reduce streaming throughput.

The source-only layout relies on Creator's generation process; if generated files are missing, run Generate Application / Build before compiling. The published layout should be tested with a clean Creator rebuild.

## Python dashboard setup

Open PowerShell at the repository root:

```powershell
cd dashboard
python --version
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
python -c "import PyQt5, pyqtgraph, serial, numpy, scipy; print('Dependencies OK')"
```

If PowerShell blocks activation, there is no need to change the execution policy. Use the environment interpreter directly:

```powershell
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

The virtual environment is created locally and is not tracked in the repository.

## Programming and hardware connections

### Program the device

1. Connect KitProg / the SWD programming interface to the PC and ensure the target is correctly powered.
2. In PSoC Creator, select the active project and the correct debug target (Debug → Select Debug Target if necessary).
3. Select Debug → Program or use the Program toolbar button. Wait for a successful programming result and reset the target if required.
4. Connect the target's **native USB interface** for USB CDC data. The programming interface and target USB data interface have distinct roles.

### Wiring

```mermaid
flowchart LR
    FG[Function generator] -->|Conditioned analog signal| ADC["P0[0] ADC input"]
    FG ---|Common ground| GND[Board GND]
    subgraph BOARD[CY8CKIT-059]
        ADC
        GND
        USB[Native USB]
        SWD[KitProg / SWD]
        DBG["P2[0] completion pulse"]
    end
    USB <-->|USB CDC data| PC[Host PC / dashboard]
    SWD <-->|Programming| PC
    DBG --> OSC[Optional oscilloscope / counter]
```

| Function | Pin / connection |
| :--- | :--- |
| Analog input | `Pin_AdcIn`, P0[0] |
| Signal ground | GND, shared with signal source |
| Native USB D+ / D− | P15[6] / P15[7], use the board USB connector |
| Status LED | `Pin_LED`, P2[1] |
| Spectrum-completion pulse | `Pin_Debug`, P2[0] |

> [!WARNING]
> Verify the ADC input voltage, bias, reference and generator termination before connecting a signal. The firmware assumes a nominal single-ended range of 0–2.048 V, centered at 1.024 V, with a provisional 1,024 mV peak calibration. This is not an absolute-maximum pin rating. A verified 1 Vpp sine centered at 1.024 V spans 0.524–1.524 V nominally. Allow headroom and do not apply negative or out-of-range voltages. The digital LPF runs after sampling and cannot prevent analog aliasing.

## Using the dashboard

With the virtual environment active, from `dashboard/`:

```powershell
python .\main.py
```

Or without activation:

```powershell
.\.venv\Scripts\python.exe .\main.py
```

1. Plug the programmed board into the PC via native USB using a data-capable cable. Wait for Windows to enumerate the CDC COM port.
2. Click **SCAN**, select the board's USB serial COM port and click **Connect**.
3. Confirm DEVICE READY and fresh spectrum telemetry.
4. Select 10, 25, 50 or 100 kHz. Set the desired LPF enable state and cutoff (100 Hz to 45% of the requested sample rate).
5. Click **APPLY TO DEVICE**. Wait for the applied acknowledgement and matching telemetry before interpreting the trace under the new configuration.
6. For an LPF demonstration, use **Hold Y scale**, adjust cutoff, then apply. Observe actual attenuation in the measured spectrum.

| Control | Purpose |
| :--- | :--- |
| Revert Draft | Restore acknowledged settings without transmitting |
| LPF overlay | Modelled response on an independent dB axis |
| Full Span (`F5`) | Restore frequency span and amplitude auto-range |
| Hold Y scale | Preserve amplitude scale during attenuation comparisons |
| Max Hold / Clear Hold | Track or reset maximum displayed bin magnitudes |
| Freeze | Pause displayed trace without stopping acquisition |
| Peak labels | Toggle estimated frequency and amplitude annotations |
| Accuracy (`Ctrl+Shift+A`) | Reference validation alongside the live spectrum |
| Lab Tools | Accuracy, Waterfall, LPF response and Diagnostics |
| Hide setup / Hide stats | More plotting space |
| CSV / PNG | Export the spectrum or save the instrument window |

Blue is the actual measured FFT trace; green is the applied filter model, amber dashed is the local draft design, and purple markers represent accuracy references. Draft settings never modify received measurement data. Click the spectrum to inspect the nearest raw bin; hover over controls and metrics for definitions and formulas.

## Accuracy validation

The project acceptance limits for each significant spectral component are **±10% amplitude** and **±1 FFT frequency bin**.

$$E_A=100\frac{A_{\mathrm{measured}}-A_{\mathrm{reference}}}{A_{\mathrm{reference}}},\qquad E_f=\frac{|f_{\mathrm{measured}}-f_{\mathrm{reference}}|}{F_s/128}.$$

A reference tone meets the numerical limits when $|E_A|\le10\%$ and $E_f\le1$.

| Sample rate | Bin spacing / maximum absolute frequency error | Nyquist |
| ---: | ---: | ---: |
| 10 kHz | 78.125 Hz | 5 kHz |
| 25 kHz | 195.3125 Hz | 12.5 kHz |
| 50 kHz | 390.625 Hz | 25 kHz |
| 100 kHz | 781.25 Hz | 50 kHz |

### Reference capture procedure

1. Use a known stable signal, verify its actual amplitude and frequency with suitable reference equipment, and start with LPF bypassed.
2. Set the sample rate, apply the settings and allow the signal and processing state to settle.
3. Open **Accuracy** and enter the independently known reference values, using mV peak, mV peak-to-peak or V RMS. For a sine wave, 1 Vpp is 500 mV peak and 1 V RMS is approximately 1,414.21 mV peak; observe the ADC limits.
4. Add reference tones as needed. Start with tones at least four bins apart; the validator rejects references less than two bins apart. Set the significance threshold appropriately.
5. Select a 1–30 s capture interval. Start capture with fresh telemetry and no pending configuration. The estimator does not use the entered reference to calculate measured peak values.
6. Review measured medians, worst observed errors and PASS / FAIL / REVIEW verdicts; export results to CSV.

Validation captures fresh displayed frames at up to 20 Hz, not every spectrum generated by the device. REVIEW indicates a limitation such as ambiguous close tones, edge bins or unlisted significant peaks; it is not a pass. Low-amplitude signals, clipping, calibration and aliasing can affect accuracy.

For LPF-enabled validation, compare with the expected **filtered** amplitude. Select Expected spectrum amplitude to enter an independently known expected output, or Input amplitude + LPF model to predict the output from the acknowledged Q2.30 coefficients. At the ideal Butterworth cutoff, a 500 mV peak tone is attenuated to approximately 353.55 mV peak. Model-based comparison is not independent analog calibration.

Useful reproduction cases at 100 kHz: a bin-centered 10,156.25 Hz tone, a half-bin 10,546.875 Hz tone, a 10,000 Hz arbitrary tone, several safe amplitude levels, and multiple separated tones. Square and triangular waveforms can demonstrate harmonic content when the relevant harmonics are within the sampled bandwidth.

## Engineering optimizations

The design was refined by measuring the full pipeline rather than assuming the FFT was the only bottleneck.

| Optimization | Effect |
| :--- | :--- |
| Safe DMA rate-change lifecycle | Apply settings at safe boundaries without tearing down DMA unnecessarily |
| Interrupt-driven USB endpoint servicing | Avoid slow polling-only endpoint servicing |
| Batching complete protocol records | Reduce transfer termination overhead under backpressure |
| True LPF bypass | Eliminate unused biquad computation |
| Specialized FFT butterflies | Exact trivial-twiddle arithmetic and a real-input first stage |
| DC, Hann and biquad optimizations | Preserve tested rounding and state behavior while reducing arithmetic |
| Exact magnitude normalization | Avoid expensive 64-bit division without lowering magnitude precision |

Measured median DSP time at 100 kHz with LPF bypassed decreased from 3,148 µs in the initial Debug benchmark to 607 µs in the final optimized benchmark (about **5.19×** speedup). End-to-end host throughput improved from 229.127 to 781.314 spectra/s (about **3.41×**). No FFT points or unique spectral bins were removed. The LPF state is reset on enable/disable, coefficient changes and sample-rate resets as appropriate; allow settling after configuration changes.

## Troubleshooting

| Symptom | Action |
| :--- | :--- |
| COM port missing | Check target power, native USB cable, CDC driver and Device Manager; rescan |
| Port busy | Close other serial monitors / dashboard instances |
| No fresh spectrum | Verify firmware programming and correct native USB port |
| Configuration unchanged | Apply the draft, then wait for applied ACK and matching telemetry |
| Low throughput | Verify Debug `-O3` and application USB callbacks; inspect Diagnostics |
| LPF attenuation unclear | Check applied LPF state and lock Y scale |
| Unexpected amplitude / frequency | Verify reference, units, bias, clipping, Nyquist and calibration |
| Validation will not start | Enter valid references, unfreeze and finish pending changes |
| Python import error | Install dependencies with the same environment interpreter |
| Crowded display | Hide setup/stats, resize Lab Tools or disable peak labels |

## License

This repository contains separately licensed components:

| Component | License |
| :--- | :--- |
| Original embedded application firmware | [MIT](firmware/LICENSE) |
| Python desktop application | [GPL-3.0-only](dashboard/LICENSE) |
| FreeRTOS Kernel | MIT (original copyright notices retained) |
| PSoC Creator generated components | Applicable Cypress / Infineon license terms |

Copyright (c) 2026 The Project Contributors.

Third-party components retain their respective copyright notices and licenses. The project licenses do not supersede any third-party licensing terms.

## Acknowledgements

- [Infineon PSoC Creator](https://www.infineon.com/) — Embedded development environment and hardware component generation.
- [FreeRTOS](https://www.freertos.org/) — Real-time operating system.
- [Python](https://www.python.org/) — Desktop application development.
- [PyQt5](https://www.riverbankcomputing.com/software/pyqt/) — Graphical user interface.
- [PyQtGraph](https://www.pyqtgraph.org/) — Real-time spectrum visualization.
- [PySerial](https://pyserial.readthedocs.io/) — USB CDC communication.
- [NumPy](https://numpy.org/) and [SciPy](https://scipy.org/) — Numerical processing and digital filter design.
