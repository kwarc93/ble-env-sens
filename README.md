# Bluetooth LE Environmental sensor

BLE sensor (thermometer, hygrometer, pressure) running on 'Arduino Nano 33 BLE Sense board' (ABX00031)

## Features:

 - Temperature measurement
 - Relative Humidity measurement
 - Barometric pressure measurement
 - (TODO) Luminous intensity/flux measurement
 - Low power consumption: ~8uA at advertising, ~16uA at connection

## Overview

Low power Bluetooth Low Energy sensor. Uses standard BLE Environmental Sensing Service to share sensor data.
Sensors used for measurements: HTS221, LPS22HB, APDS-9960. Battery Service is used to show supply voltage (3V CR2032 cell).
CO2 concentration is measured by an SCD41 in its default 5-second periodic mode and exposed through the Environmental Sensing Service.
The sensor accepts new pairing attempts for 30 seconds after each boot, then
advertises to bonded peers only. Bonds are retained across power cycles, up to
four bonded peers.

The user-provided six-digit passkey must be provided during build:
```sh
make all PASS_KEY=123456
```

## Dependencies

- NRF5 SDK (v17.1.0 or higher)
- GNU ARM Toolchain (v10.3.1 or higher)
