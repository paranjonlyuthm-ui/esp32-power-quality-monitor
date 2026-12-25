# ESP32 Power Quality Monitor

Firmware for "Real-Time IoT-Based Power Quality Monitoring and Fault Detection for Single-Phase AC Devices" (Master's Project 2, UTHM).

## Hardware
- ESP32 Dev Module
- ZMPT101B voltage sensor on GPIO34
- ACS712-5A current sensor on GPIO35 (10 kOhm / 10 kOhm divider, 100 nF capacitors)

## What it does
- Samples voltage and current at 1 kHz in frames of 256 samples
- Measures RMS voltage, RMS current, frequency (zero-crossing) and THD (FFT)
- Detects undervoltage, overvoltage, overcurrent, frequency deviation and excessive THD
- Sends values and fault alerts to Blynk and Google Sheets (Build 2)

## Builds
- Build 1 (as uploaded): Wi-Fi, Blynk and Google Sheets are OFF (WIFI_ENABLED, BLYNK_ENABLED and SHEETS_ENABLED are 0)
- Build 2: set the three options to 1 and replace every REPLACE_... value (Wi-Fi name and password, Blynk template ID and token, Google Sheets URL and token) with your own

## Requirements
- Arduino IDE with the ESP32 board package
- Blynk library (for Build 2)

## Test commands (Serial Monitor, 115200 baud, No Line Ending)
o = overvoltage, t = THD, b = scenario B (needs a real undervoltage), c = scenario C, d = scenario D, x = stop.

Credentials have been removed. The Google Apps Script for the Sheets log is not included.
