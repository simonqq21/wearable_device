# Hardware Specs
- ESP32-S3
- i2c OLED display for UI
- 2 pushbuttons for UI
- power button
- Native USB interface 
- USB charging
- battery voltage sensing
- IMU
- heart rate sensor
- SD card slot
- 4-channel ERM brushed motor driver

# Pinout:
- Power button circuit
    - POWER_BUTTON_SENSE: 1
    - POWER_BUTTON_HOLD: 2
    - VBAT_DIVIDER: 3
- Haptics
    - HAPTIC_CH1: 4
    - HAPTIC_CH2: 5
    - HAPTIC_CH3: 6
    - HAPTIC_CH4: 7
- Buttons
   - BTN_1: 8
   - BTN_2: 9
- LSM6DS3TR IMU
    - LSM6DS3_SD0: 10
    - LSM6DS3_CS: 11
    - LSM6DS3_INT1: 12 
    - LSM6DS3_INT2: 13
    - L2M6DS3_I2C_SDA: 17
    - L2M6DS3_I2C_SCL: 18
- MAX30102 PPG HRM
    - MAX30102_INT: 14
    - MAX30102_I2C_SDA: 17
    - MAX30102_I2C_SCL: 18
- Battery charging and monitoring
    - VBAT_DIVIDER_EN: 15
    - CHARGER_STAT1: 16
- OLED display
    - OLED_I2C_SDA: 17
    - OLED_I2C_SCL: 18
- Native USB interface 
    - USB_DN: 19
    - USB_DP: 20 
- SD card
    - SD_CLK: 38
    - SD_CMD: 39
    - SD_DAT0: 40
    - SD_DAT1: 41
    - SD_DAT2: 42
    - SD_DAT3_CS: 47




