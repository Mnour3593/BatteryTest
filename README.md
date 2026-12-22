# Multi-Channel Battery Tester (XIAO ESP32-C3)

A USB-C powered, 3-channel battery tester for **18650 Li-ion**, **9V alkaline**, and **AA 1.5V** cells built on a `60 × 80 mm` perfboard. It uses a **Seeed Studio XIAO ESP32-C3**, a **1.8″ ST7735S TFT display**, a **50 Hz-synced noise filter**, and an automated **AA double-pulse load test** to estimate internal resistance and real-world battery health.

---

## Features

- **3 Independent Channels:** Voltage dividers scale 18650 (`3.00–4.20 V`), 9V (`7.00–9.00 V`), and AA (`1.05–1.55 V`) safely below `3.3 V`.
- **50 Hz Noise Filter (`gaussianMean`):** Averages 32 samples over `20 ms` (one mains cycle) and drops spikes beyond `max(2σ, 15 mV)`.
- **AA Double-Pulse Load Test (~1.18 s):** Pulses a `33 Ω SMD` load twice (`250 ms` each, `~34–42 mA`) via a `2N7000` MOSFET to measure voltage sag and internal resistance (`R_int`).
- **Flicker-Free UI:** Two screen modes (**Summary** & **Detail** live scope) rendered off-screen with `GFXcanvas16`.
- **Auto Reset:** Clears stored AA load results automatically when a cell is removed or swapped (`> ±0.12 V`).

---

## Wiring & Pinout

| XIAO Pin | Connection | Notes |
| :--- | :--- | :--- |
| `D0` (`A0`) | 18650 (+) | `10 kΩ / 10 kΩ` divider → GND (`k = 1.978`) |
| `D1` (`A1`) | AA 1.5V (+) | `10 kΩ / 10 kΩ` divider → GND (`k = 1.961`) |
| `D2` (`A2`) | 9V (+) | `33 kΩ / 10 kΩ` divider → GND (`k = 4.16`) |
| `D3` (`A3`) | Left Button (`L*`) | `INPUT_PULLUP` to GND |
| `D4 / D5 / D6` | ST7735S `DC / RST / CS` | 3.3 V display control |
| `D7` | `2N7000` Gate | Source → GND, Drain → `33 Ω SMD` → AA(+) |
| `D8 / D10` | ST7735S `SCK / SDA` | Hardware SPI (`MISO = -1` to free `D9`) |
| `D9` | Right Button (`R*`) | `INPUT_PULLUP` to GND *(do not hold on boot)* |
| `3.3V / GND` | Power Rail | `47 µF` bulk capacitor across `3.3 V` and `GND` |

> **Power & Safety:** Powered via USB-C only (`5 V → 3.3 V`). Batteries only feed high-resistance dividers (`< 0.22 mA` idle) with a shared `GND`.

---

## Bill of Materials

- 1× **Seeed Studio XIAO ESP32-C3**
- 1× **1.8″ ST7735S SPI TFT Display** (`128 × 160`)
- 1× **47 µF Electrolytic Capacitor** (`3.3 V` to `GND`)
- 1× **2N7000 N-Channel MOSFET** (TO-92)
- 5× **10 kΩ**, 1× **33 kΩ** Resistors (`1/4 W`)
- 1× **33 Ω SMD Resistor** (AA load)
- 1× **6-Pin Screw Terminal Block** (`5.08 mm` pitch)
- 2× **Momentary Push Buttons** (`L*`, `R*`)
- 1× **Perfboard** (`60 × 80 mm`) & female headers

---

## Controls

| Button | Tap (Short Press) | Hold (≥ 700 ms) |
| :--- | :--- | :--- |
| **`L*` (`D3`)** | Next battery channel | Run AA Double-Pulse Load Test |
| **`R*` (`D9`)** | Previous battery channel | Toggle Summary / Detail (Scope) |

---

## Getting Started

1. **Install Board Support:** Add `esp32` by Espressif Systems in Arduino IDE and select **`XIAO_ESP32C3`**.
2. **Board Settings:** Set **`USB CDC On Boot: Enabled`**.
3. **Install Libraries:**
   - `Adafruit GFX Library`
   - `Adafruit ST7735 and ST7789 Library`
4. **Flash Firmware:** Open `BatteryTest.ino`, select the COM port, and upload.
5. **Serial Monitor:** Open at **`115200` baud** to view live ADC stats and AA load test logs.

---

## AA Verdict Logic

The double-pulse routine computes internal resistance using `R_load = 36 Ω` (`33 Ω` resistor + `~3 Ω` MOSFET):

```text
R_int = R_load × (V_open − V_load) / V_load
```

- **`READY`** (Green): Pulses match, `V_load ≥ 1.25 V`, `R_avg ≤ 1.50 Ω`, recovery OK
- **`LIGHT USE`** (Yellow): Pulses match, between `READY` and `REPLACE`
- **`REPLACE`** (Red): Pulses match, `V_load < 1.05 V` or `R_avg > 4.50 Ω`
- **`RETEST`** (Cyan): `|R1 − R2| > max(0.50 Ω, 15% of R_avg)` (poor contact)

---

## Calibration

Divider ratios (`k`) are defined in `BatteryTest.ino`:

```cpp
BatteryInfo batteries[3] = {
    { "18650",   PIN_18650, 1.978f, 3.00f, 4.20f, 0.30f, 999.0f, -1.0f },
    { "9V BAT",  PIN_9V,    4.16f,  7.00f, 9.00f, 0.50f, 999.0f, -1.0f },
    { "AA 1.5V", PIN_AA,    1.961f, 1.05f, 1.55f, 0.30f, 999.0f, -1.0f }
};
```

To recalibrate against a multimeter:

```text
k_new = (V_multimeter / V_screen) × k_old
```

---

## Repository Structure

```text
.
├── BatteryTest.ino   # Main Arduino firmware
└── README.md         # Project documentation
```
