# AGENTS.md — N.E.R.D. 2 Sensor Node ESP32 Ethernet/PoE

## Project overview

This repository contains the ESP32-S3 Sensor Node firmware for
the N.E.R.D. 2 Advanced Watermakers Controller system.

Developed by CobrAm GmbH / BlueGold Watermakers.

Hardware:
- ESP32-S3
- W5500 SPI Ethernet interface
- Ethernet/PoE sensor node hardware
- ESP-IDF 5.5.4

The node communicates with the N.E.R.D. 2 ESP32-P4 controller
exclusively through Ethernet using an HTTP API.

## Production baseline

The imported firmware is based on the latest identified
Ethernet Sensor Node implementation.

Preserve existing behavior unless changes are explicitly requested.

Do not perform unrelated refactoring, dependency upgrades,
or automatic code formatting.

This source must not be described as hardware-validated until
its build and physical operation have been verified.

## Sensor interfaces

The firmware includes:
- Flow sensor pulse acquisition
- TDS analog voltage acquisition
- Pressure sensor analog voltage acquisition
- Five DS18B20 temperature sensors using OneWire

Preserve existing:
- ADC configuration and scaling
- Flow pulse measurement and conversion
- Temperature sensor identification and ordering
- DS18B20 error handling
- Sensor validity reporting

Do not change calibration values without explicit authorization.

## Ethernet communication

Hardware: W5500 SPI Ethernet.

Static network configuration:
- Sensor Node: 192.168.0.81
- ESP32-P4 Controller: 192.168.0.80

Preserve:
- W5500 GPIO assignments
- Ethernet initialization
- Static IP configuration
- HTTP endpoints
- JSON field names and data formats
- Sensor polling compatibility with the P4

Do not introduce RS485 or Modbus communication unless
explicitly requested.

RS485 belongs to a separate N.E.R.D. 1 architecture.

## Temperature sensors

The node supports up to five DS18B20 sensors.

Current hardware configuration:
- OneWire GPIO38
- External pull-up: 4.7 kohm
- Maximum sensors: 5

Do not modify sensor enumeration, addressing, conversion
timing, validity flags, or error thresholds without approval.

## Safety and reliability

This node provides measurements used by a controller operating
marine reverse-osmosis equipment.

Incorrect data can affect pressure regulation and safety.

Do not silently substitute invalid sensor measurements with
plausible values.

Preserve error reporting, validation, and communication
failure behavior.

Do not claim a hardware test has passed without actual testing.

## Development workflow

Before changing firmware:
1. Inspect relevant source files and configurations.
2. Explain the intended change.
3. Identify affected interfaces and safety implications.
4. Make minimal, reversible modifications.

After changing firmware:
1. Review the Git diff.
2. Build with ESP-IDF 5.5.4.
3. Report build errors and warnings.
4. Verify compatibility with the ESP32-P4 HTTP client.
5. Require physical validation before release.

Do not flash hardware without explicit authorization.

## Git and documentation

- Preserve the initial imported baseline.
- Use descriptive commits.
- Do not rewrite production history.
- Do not publish the repository without approval.
- Do not modify or archive other repositories automatically.
- Keep documentation consistent with verified behavior.

The repository is initially PRIVATE.
