# Piezoelectric Microgripper — Embedded Control and Strain Sensing

**ME 470: Senior Design | University of Illinois Urbana-Champaign | Fall 2026**

## Overview

This project develops an embedded sensing and actuation system for a piezoelectric robotic microgripper designed for integration with a Mecademic Meca500 robot. The electrical system uses a Seeed Studio XIAO ESP32-S3 to acquire strain measurements from a quarter-bridge Wheatstone circuit and generate voltage commands for a piezoelectric actuator (PZT).

The sensing circuit monitors deformation of the compliant microgripper, while the actuation circuit controls the voltage applied to the PZT. The two subsystems communicate with the microcontroller through I²C. Strain feedback provides a foundation for future closed-loop control; the development actuation firmware is open-loop and does not independently verify the applied high voltage.

## System architecture

```mermaid
flowchart LR
    SG[350 Ω strain gauge] --> WB[Quarter Wheatstone bridge]
    WB --> ADC[NAU7802 ADC]
    ADC -->|I²C strain data| MCU[XIAO ESP32-S3]
    MCU -->|I²C voltage commands| DAC[MCP4728 DAC]
    DAC -->|Analog command| AMP[PDu100B amplifier]
    AMP -->|High-voltage output| PZT[Piezoelectric actuator]
    PZT --> GRIP[Microgripper]
    GRIP -. Mechanical deformation .-> SG
```

The dashed connection represents physical strain in the microgripper, not an implemented closed-loop controller.

## Hardware

| Component | Specification / purpose |
| --- | --- |
| Seeed Studio XIAO ESP32-S3 | Microcontroller for sensing and actuation |
| Strain gauge | 350 Ω nominal resistance; bonded to the compliant mechanism |
| Bridge completion resistors | Three 350 Ω resistors, nominal 0.1% tolerance |
| NAU7802 | 24-bit ADC with programmable gain amplifier |
| MCP4728 | 12-bit, four-channel I²C DAC; development code uses Channel A |
| PiezoDrive PDu100B | High-voltage piezoelectric driver |
| Piezoelectric actuator (PZT) | Mechanical actuation of the microgripper |
| 1 µF capacitor | Supply decoupling shown in the sensing schematic |
| TCA9548A | Optional I²C multiplexer considered during integration |
| Regulated external supply | 5 V supply used in development of the actuation circuit |

## 1. Strain gauge and signal acquisition

### ESP32-S3 pin assignments

| XIAO pin | ESP32-S3 GPIO | NAU7802 pin | Function |
| --- | --- | --- | --- |
| D4 | GPIO 5 | SDA | I²C serial data |
| D5 | GPIO 6 | SCL | I²C serial clock |
| 3V3 | — | VIN / VCC | 3.3 V supply |
| GND | — | GND | Common ground |

**I²C address:** `0x2A`

### Wheatstone bridge connections

| Bridge terminal | NAU7802 terminal | Function |
| --- | --- | --- |
| E+ | E+ | Positive bridge excitation |
| E− | E− | Negative bridge excitation |
| A+ | A+ / AIN+ | Positive differential signal |
| A− | A− / AIN− | Negative differential signal |

The bridge consists of one active 350 Ω strain gauge and three nominally matched 350 Ω resistors. The strain gauge changes resistance as the compliant mechanism deforms, producing a small differential voltage between the two bridge midpoints.

**Wiring note:** A+ and A− are separate bridge midpoints and must not be electrically shorted together. Verify continuity and the actual breakout-board terminal labels before powering the circuit. A temporary resistor substitution was made during prototyping; any resulting bridge imbalance must be accounted for before calibration.

### Signal processing

The development firmware uses the NAU7802 to sample the bridge voltage. The signal acquisition procedure includes:

1. Initialize I²C and the ADC.
2. Configure ADC gain and sample rate (development settings: gain 32, 80 samples/s).
3. Acquire 200 initial readings with the microgripper unloaded and calculate their average as the tare reference.
4. Subtract the tare reference from subsequent readings.
5. Convert calibrated ADC counts into differential voltage, then estimate strain using the quarter-bridge relationship.
6. Report the measured microstrain through the serial interface.

For small strain and a nominally balanced quarter bridge, the magnitude of the strain is approximately:

```math
|\varepsilon| \approx \frac{4 |\Delta V_{out}|}{GF\,V_{exc}}
```

```math
\varepsilon_{\mu\varepsilon} = \varepsilon \times 10^6
```

Where:

- `ΔVout` is the tare-corrected differential bridge voltage in volts.
- `GF` is the strain gauge factor (2.0 was used as a development assumption; verify the gauge datasheet).
- `Vexc` is the measured bridge excitation voltage (3.3 V was assumed in development).
- `ε` is dimensionless strain; its sign depends on the bridge configuration and ADC polarity.

A tare removes initial offsets but does not establish the sensitivity of the bridge. Conversion from strain to jaw displacement or gripping force requires independent experimental calibration; local strain is not directly equivalent to jaw displacement.

## 2. Piezoelectric actuation circuit

### ESP32-S3 pin assignments

| XIAO pin | ESP32-S3 GPIO | MCP4728 pin | Function |
| --- | --- | --- | --- |
| D4 | GPIO 5 | SDA | I²C serial data |
| D5 | GPIO 6 | SCL | I²C serial clock |
| GND | — | GND | Common reference ground |
| 3V3 / regulated 5 V supply* | — | VDD / VIN | DAC supply |

**I²C address:** `0x60` (typical default; confirm with an I²C scan).

\* The MCP4728 was initially powered at 3.3 V, and a 5 V DAC configuration was later evaluated. The final as-built supply must be verified. If the DAC is operated at 5 V, ensure appropriate I²C logic-level translation and pull-up voltages; ESP32-S3 GPIOs must not be exposed to 5 V. Do not assume the XIAO 5 V pin can supply the amplifier or safely accept external power while USB is connected.

### MCP4728 and PDu100B interface

The following table records the intended ground-referenced, unipolar configuration discussed during development, not a verified final as-built pinout. Confirm the exact amplifier revision, switch settings, enable polarity and actuator ratings against the manufacturer's documentation before use.

| Source | Destination | Function |
| --- | --- | --- |
| MCP4728 VA (Channel A) | PDu100B Vup | Analog voltage command |
| MCP4728 GND | PDu100B g | Common signal reference |
| Regulated external 5 V supply | PDu100B Vs | Driver supply |
| Supply negative | PDu100B g | Supply return |
| Driver enable circuit | PDu100B en | Enable control per driver documentation |
| PDu100B + | PZT positive terminal | Unipolar actuation output |
| PDu100B g | PZT return | Ground-referenced output return |

`Vbp` is not the selected signal input in the intended unipolar-input configuration. Follow the amplifier documentation for unused inputs and output terminals.

### DAC and amplifier operation

The ESP32 sends a digital command to the MCP4728. Channel A produces an analog voltage that is passed to the PDu100B, which amplifies the command to actuate the PZT and deform the compliant gripping mechanism.

| Development parameter | Value / status |
| --- | --- |
| DAC resolution | 12-bit (0–4095) |
| DAC channel | A |
| DAC reference | VDD, gain 1× in development code |
| Nominal amplifier gain | 27.5 V/V (verify actual mode and gain) |
| Intended PZT operating ceiling | 75 V, subject to actuator rating and measured output |
| Control method | Open-loop voltage command |

For the development DAC reference configuration, the ideal conversion is:

```math
V_{DAC} = V_{DD}\frac{D}{4096}
```

where `D` is the integer DAC code. Actual DAC output, amplifier input offset, output range and clipping must be verified experimentally. The PDu100B has configuration-dependent gain and bias; multiplying the DAC voltage by 27.5 alone is not sufficient to determine its actual output in every mode.

The 75 V value is a project command limit, not a verified hardware protection limit. A software command is not a measurement of the applied voltage.

## 3. Firmware setup

### Software requirements

- Arduino IDE with the Espressif ESP32 board package
- Seeed Studio XIAO ESP32-S3 board selection
- Arduino `Wire` library
- SparkFun Qwiic Scale NAU7802 Arduino Library
- Adafruit MCP4728 library if using the Adafruit-based DAC sketch (match the library to the actual firmware)

### I²C initialization

Both development circuits use the following I²C assignments:

```cpp
#include <Wire.h>

void setup() {
    Serial.begin(115200);
    Wire.begin(5, 6);  // SDA = D4/GPIO5, SCL = D5/GPIO6
}

void loop() {
    // Add strain acquisition or DAC control logic from the project firmware.
}
```

This is a minimal initialization example, not the complete project firmware. Confirm the serial baud rate and library versions in the actual sketches.

When the ADC and DAC share a controller, they can use the same compatible I²C bus because their nominal device addresses differ. A TCA9548A was considered during development for separating the buses, with the ADC on channel 0 and DAC on channel 1. Its final use has not been confirmed. If used for different logic voltages, follow the manufacturer's pull-up and translation requirements.

### Getting started

1. Install the board package and libraries listed above.
2. Open the project's strain acquisition or actuation sketch in Arduino IDE.
3. Select the XIAO ESP32-S3 and the appropriate serial port.
4. With the high-voltage driver disabled and disconnected from the actuator, verify the low-voltage wiring and scan for the expected I²C addresses.
5. Upload the sensing sketch, verify stable ADC readings and tare the unloaded bridge.
6. Verify the DAC supply and analog output independently using suitable low-voltage measurement equipment.
7. Only proceed to powered piezo testing after an appropriate high-voltage safety review and verification of the driver configuration.

## 4. Testing and limitations

- The strain acquisition firmware was developed with tare correction and microstrain conversion. ADC gain-configuration and timeout issues were encountered during troubleshooting.
- Both 3.3 V and 5 V DAC supply configurations were evaluated. The final configuration requires reconciliation with the physical wiring.
- The actuation firmware commands the DAC but does not directly measure the PDu100B output voltage.
- Reliable voltage-to-displacement and strain-to-displacement calibration, repeatability characterization and integrated closed-loop control remain areas for further validation.
- The pin tables document development wiring and intended connections; they should not be treated as a fully validated production schematic.

> **High-voltage safety:** The PDu100B can generate hazardous voltages, and piezoelectric actuators may retain electrical charge after power is removed. Use suitable insulation, a rated enclosure, appropriate measurement equipment, and the manufacturer's safe discharge procedure. Do not handle exposed conductors or change wiring while energized. Respect the actuator's voltage and polarity limits.

## Suggested repository organization

The following is a suggested structure for uploading the existing firmware and supporting files. The filenames are placeholders, not a claim that these files are already present.

```text
microgripper-control/
├── README.md
├── firmware/
│   ├── strain_acquisition/
│   │   └── strain_acquisition.ino
│   └── piezo_actuation/
│       └── piezo_actuation.ino
├── schematics/
│   └── control_circuit.png
└── results/
    └── calibration_data.csv
```

## References

- [Seeed Studio XIAO ESP32-S3 — Pin multiplexing and pinout](https://wiki.seeedstudio.com/xiao_esp32s3_pin_multiplexing/)
- [PiezoDrive PDu100B — Product documentation](https://www.piezodrive.com/modules/pdu100b-miniature-piezo-driver/)
- [SparkFun NAU7802 Arduino Library](https://github.com/sparkfun/SparkFun_Qwiic_Scale_NAU7802_Arduino_Library)
- [Adafruit MCP4728 Arduino Library](https://github.com/adafruit/Adafruit_MCP4728)

## Project affiliation

Developed as part of the ME 470 robotic end-effector senior design project at the University of Illinois Urbana-Champaign, Fall 2026.
