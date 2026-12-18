Implemented automatic solar azimuth tracking using ESP32, NEO-M8N GPS, DM542 V3 driver and NEMA23 stepper motor with a 25:1 worm gearbox.

The system calculates solar azimuth and elevation using GPS coordinates, date and UTC time. Solar calculations update every 60 seconds, and motor position corrections occur every 7 minutes.

HARDWARE CONNECTIONS

GPS Module:
- GPS TX → ESP32 GPIO25
- GPS RX → ESP32 GPIO26
- GPS GND → ESP32 GND
- UART2 baud rate: 9600

DM542 V3 Motor Driver:
- GPIO18 → 1kΩ resistor → BC337 Q1 base
- Q1 collector → PUL−
- GPIO19 → 1kΩ resistor → BC337 Q2 base
- Q2 collector → DIR−
- Both transistor emitters → Common GND
- 10kΩ resistor between each base and emitter
- PUL+ and DIR+ → Regulated 5V
- ENA+ and ENA− → Unconnected
- Motor driver supply → 24V/5A

MOTOR CONFIGURATION

- Step angle: 1.8°
- Microstepping: 2
- Gearbox ratio: 25:1
- Output pulses per revolution: 10,000
- Angular resolution: 0.036° per pulse

SERIAL MONITOR COMMANDS

First-time direction calibration:

1. tracker-reference 180 CONFIRM_PHYSICAL_REFERENCE
   Set the manually established starting angle and arm the motor.

2. tracker-jog 1 CONFIRM_UNLOADED_JOG
   Rotate approximately 1° to check physical direction.

3. tracker-direction-confirm CONFIRM_DIRECTION_MAPPING
   Use only after observing correct rotation. Saves direction calibration in NVS.

4. tracker-track-start
   Start automatic solar tracking for the first session.

NORMAL OPERATION AFTER CALIBRATION

tracker-reference 180 CONFIRM_PHYSICAL_REFERENCE

Enter this command after obtaining a valid GPS fix and physically establishing the starting angle at 180°. Replace 180 with the actual starting angle when necessary.

The motor automatically arms, aligns with the calculated solar azimuth and performs corrections every 7 minutes.

ADDITIONAL COMMANDS

tracker-status
Display GPS, motor and tracking status.

tracker-preview
Display calculated solar azimuth and proposed movement.

tracker-stop
Stop automatic tracking and disarm the motor.

tracker-arm
Re-arm the motor when a valid reference exists.

tracker-direction-clear
Clear saved direction calibration while disarmed if wiring or mechanical orientation changes.

TRACKING PARAMETERS

- Operating window: 06:00–18:00 IST
- Solar calculation interval: 60 seconds
- Motor correction interval: 420 seconds
- Motor control: ESP32 RMT peripheral
- Position estimation: Open-loop pulse counting

Developed using ESP-IDF v5.5.3, Embedded C and FreeRTOS.

Current stage: Single-axis azimuth tracking and unloaded motor bench testing.
