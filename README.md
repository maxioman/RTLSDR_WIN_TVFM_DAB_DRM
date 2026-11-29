# RTL-SDR Spectrum, Analog TV, DAB+ & DRM Analyser (Windows Edition)

A native Windows (and cross-platform macOS / Linux) C++17 OpenGL3 / Dear ImGui application ported from [maxioman/RTLSDR_TV_Spectrum](https://github.com/maxioman/RTLSDR_TV_Spectrum) and extended with **DAB+ (ETSI EN 300 401)** and **DRM30 / DRM+ (ETSI ES 201 980)** tuning, OFDM analysis, band scanning, and Windows audio routing.

---

## Features

### 1. Analog TV Viewer
- **Real-time AM-VSB Demodulation**: Decodes live 8-bit I/Q streams into a `720x576` (PAL/SECAM) or `720x480` (NTSC) raster with flywheel PLL sync, progressive deinterlacing, and live IRE scanline oscilloscope.
- **Supported TV Standards**: PAL B/G, PAL I, PAL D/K, NTSC M, SECAM L.
- **Channel Presets**: VHF Band I/III (CH 1–12) and UHF Band IV/V (CH 14–69).

![Analog TV Viewer](docs/images/analog_tv_viewer.jpg)

### 2. VHF / UHF Spectrum Analyser & 2D Waterfall
- Real-time radix-2 FFT power spectrum with Max Hold, exponential averaging, peak readout, and 2D scrolling waterfall spectrogram (**Turbo**, **Viridis**, **Plasma**, **Fire**).

![VHF/UHF Spectrum Analyser & 2D Waterfall](docs/images/spectrum_waterfall.jpg)

### 3. AM / FM & MW / SW Wideband Spectrum Sweep & Demodulator
- Stepped wideband scanner with stitched spectrum, waterfall, click-to-tune, and real-time **AM / NFM / WFM** demodulation with selectable 50 µs / 75 µs de-emphasis, squelch, RSSI meter, and AF audio scope.
- **LW / MW / Shortwave Analog AM Sweep**: One-click presets for **LW (`0.15–0.30 MHz`)**, **MW (`0.53–1.71 MHz`)**, individual SW broadcast meter bands (**49m, 41m, 31m, 25m, 19m, 16m**), **SW Low (`3–14.4 MHz`)**, and **SW Full (`3–26.1 MHz`)** with automatic **4096-point high-resolution FFT** for narrow spans, `±9/5/1 kHz` channel stepper, and inline HF Direct Sampling controls.

![AM/FM & MW/SW Wideband Sweep & Demodulator](docs/images/am_fm_sweep_demod.jpg)

### 4. DAB+ Tuner & Mode I OFDM Analyzer
- **Complete ETSI EN 300 401 Channel Tables**: All **41 VHF Band III blocks** (`5A` 174.928 MHz – `13F` 239.200 MHz) and **23 L-Band blocks** (`LA` 1452.960 MHz – `LW` 1490.624 MHz).
- **Mode I OFDM Engine**: Automatic resampling to 2.048 MSPS (plus one-click `Set 2.048 MSPS` button), Null-symbol frame envelope dip detection, Cyclic-Prefix fine timing & CFO tracking, 2048-point FFT 1536-carrier **DQPSK Constellation**, **MER / SNR (dB)**, **Channel Impulse Response (PRS CIR)**, and **1.536 MHz spectral mask**.
- **Band Auto-Scanner**: Automatically steps across Band III or L-Band and builds a clickable table of detected ensembles.

![DAB+ Digital Radio Tuner & Mode I OFDM Analyzer](docs/images/dab_plus_tuner.jpg)

### 5. Native DRM30 & DRM+ Demodulator and Audio Decoder (ETSI ES 201 980 + Fraunhofer FDK-AAC)
- **Full In-App ETSI ES 201 980 Receiver**: Runs natively inside the app with zero external software required — 8-symbol peak-to-valley cyclic-prefix mode auto-detection (**Modes A / B / C / D / E**, rejecting AM/CW carriers and white noise), integer + fractional CFO acquisition, time-reference pilot frame sync, 2D pilot-aided channel equalization, **FAC** (CRC-8), **SDC** (CRC-16, Entities 0/1/8/9/12: multiplex config, UTF-8 service labels, UTC time, audio config), **MSC** cell de-interleaving (`D=1/5/6`) + iterative Multistage Decoding (MSD) K=7 Viterbi, and Clause 6.5 **Text Message** decoding.
- **Built-in Fraunhofer `fdk-aac` Audio Decoder**: Vendored statically in `vendor/fdk-aac/` for native in-app **xHE-AAC (USAC)** and **DRM HE-AAC / SBR / PS** decoding straight to your speakers, with clickable decoded service selection.
- **Regional Broadcast Lists & Region Scanner**: Built-in regional DRM30/DRM+ tables (**Middle East / MENA**, **Europe**, **Asia-Pacific**, **Americas**, **DRM+ VHF**) with transmitter site, power, propagation notes, live UTC clock, and one-click **SCAN REGION**.
- **HF Front-End Controls**: One-click **RTL-SDR Direct Sampling** (`Off`, `I-ADC`, `Q-ADC` for RTL-SDR Blog V3/V4), **Invert I/Q (`V3 >14.4 MHz`)**, and **HF Upconverter LO Offset** (`0 MHz`, `SpyVerter +120 MHz`, `Ham It Up +125 MHz`, or custom MHz).
- **Optional 12 kHz-IF Dream Bridge**: Still available in the Audio Output dropdown if you want to pipe a 12 kHz real IF carrier via VB-Audio Virtual Cable to external Dream DRM.

![Native DRM30 & DRM+ Demodulator and Audio Decoder](docs/images/drm_tuner_decoder.jpg)

### 6. Native Windows Support
- **Winsock2 `rtl_tcp` Client**: Connects to local `rtl_tcp.exe` or a remote Raspberry Pi.
- **Dynamic Windows USB `rtlsdr.dll` Loader**: Works out of the box when Osmocom 64-bit `rtlsdr.dll` + `libusb-1.0.dll` are placed next to `RtlSdrTvSpectrum.exe` (with Zadig WinUSB driver installed) — no recompile needed.
- **Native Windows WinMM Audio Output**: Low-latency 48 kHz playback with selectable audio output devices.
- **Multi-Standard Synthetic RF Generator**: Built-in offline RF generator simulating PAL TV (`175.25 MHz`), AM/FM/Airband/Ham/ISM, **DAB+ Mode I ensembles (`5A`, `11C`, `12B`)**, **DRM30 Mode B (`6095`, `9580`, `15220 kHz`)**, and **DRM+ Mode E (`87.6`, `107.9 MHz`)**.

---

## Building on Windows

GLFW 3.4, Dear ImGui, ImPlot, Fraunhofer `fdk-aac`, and `stb_image` are all vendored in `vendor/`, so no external package manager is required.

### Prerequisites
- CMake >= 3.16
- A C++17 Windows compiler: **Visual Studio 2022 Build Tools** (MSVC) or **MinGW-w64 / WinLibs** (`g++`)

### Build Steps
```powershell
.\build_windows.ps1
```
Or via Command Prompt:
```cmd
build_windows.bat
```

The compiled executable will be placed at `build_windows\RtlSdrTvSpectrum.exe` (or `build_windows\Release\RtlSdrTvSpectrum.exe` for MSVC) alongside `test_pattern.bmp`, and a headless DSP test suite is built as `dsp_selftest.exe`.

---

## Using Real RTL-SDR Hardware on Windows

### Option A: Direct Local USB (`rtlsdr.dll`)
1. Plug in your RTL-SDR dongle and install the **WinUSB** driver for `Bulk-In, Interface (Interface 0)` using [Zadig](https://zadig.akeo.ie/).
2. Download the 64-bit Windows Osmocom `rtl-sdr` release and copy `rtlsdr.dll` and `libusb-1.0.dll` into the same directory as `RtlSdrTvSpectrum.exe`.
3. Launch the app, choose **Local USB RTL-SDR (rtlsdr.dll)** in the top bar, and click **CONNECT**.

### Option B: `rtl_tcp` (Local Windows or Remote Raspberry Pi)
1. Start `rtl_tcp`:
   ```cmd
   rtl_tcp.exe -a 127.0.0.1 -p 1234
   ```
2. Select **rtl_tcp Network**, enter the host and port, and click **CONNECT**.

### Native In-App DRM30 / DRM+ Reception on Windows
1. Open the **[DRM] DRM30 & DRM+ Tuner** tab, leave **Audio Output** set to `Native In-App DRM Audio (FDK-AAC)`, select your speakers/headphones under **Win Audio Dev**, and check **Enable DRM Audio Output**.
2. For offline testing without an RTL-SDR, connect to **Synthetic Multi-Band RF Gen** and click **6095 kHz** (DRM30 Mode B) or **DRM+ 87.6M** (Mode E) to watch real FAC/SDC/MSC/Text/Audio decode live.
3. Optional external Dream bridge: switch **Audio Output** to `12 kHz-IF Output (Dream DRM / VB-Cable)` and select `CABLE Input` to feed Dream DRM.
