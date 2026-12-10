#pragma once

#if !defined(_PINNUM)
#define _PINNUM(port, pin) ((port) * 32 + (pin))
#endif

#define Pin_NotUsed (-1)

// Active-high user button with an internal pulldown.
#define Button_Pin _PINNUM(0, 6)

// AG3335 GNSS
#define GPS_UART      Serial1
#define GPS_PinRx     _PINNUM(0, 14) // GNSS TX -> nRF RX
#define GPS_PinTx     _PINNUM(0, 13) // nRF TX -> GNSS RX
#define GPS_PinEna    _PINNUM(1, 11) // active high
#define GPS_PinReset  _PINNUM(1, 15) // reset is asserted HIGH, idle LOW
#define GPS_PinReset_StateOn HIGH
#define GPS_PinReset_StateIdle LOW
#define GPS_PinPPS    Pin_NotUsed
#define GPS_PinEna_StateOn HIGH
#define GPS_PinVrtc   _PINNUM(0, 8)
#define GPS_PinVrtc_StateOn HIGH
#define GPS_PinSleepInt _PINNUM(1, 12)
#define GPS_PinSleepInt_StateOn HIGH
#define GPS_PinRtcInt _PINNUM(0, 15)
#define GPS_PinRtcInt_StateOn LOW
#define GPS_PinResetBOut _PINNUM(1, 14)

// LR1110
#define Radio_PinMISO _PINNUM(1, 8)
#define Radio_PinMOSI _PINNUM(1, 9)
#define Radio_PinSCK  _PINNUM(0, 11)
#define Radio_PinCS   _PINNUM(0, 12)
#define Radio_PinRST  _PINNUM(1, 10)
#define Radio_PinIRQ1 _PINNUM(1, 1)
#define Radio_PinBusy _PINNUM(0, 7)
#define Radio_TCXO_Voltage Voltage1V6
#define Radio_LR11X0_DIO_AS_RF_SWITCH

// QMA6100P accelerometer and on-board temperature/light sensors.
#define I2C_PinSDA      _PINNUM(0, 26)
#define I2C_PinSCL      _PINNUM(0, 27)
#define IMU_PinEnable   _PINNUM(1, 7)
#define IMU_PinEnable_StateOn HIGH
#define IMU_PinInterrupt _PINNUM(1, 2)

#define Sensor_PinEnable _PINNUM(1, 6)
#define Sensor_PinEnable_StateOn HIGH
#define Sensor_PowerEnable_Pin _PINNUM(0, 4)
#define Sensor_PowerEnable_StateOn HIGH
#define Temperature_Pin _PINNUM(0, 31) // NTC thermistor
#define Light_Pin       _PINNUM(0, 29) // ambient light sensor

// Board indicators and battery sense
#define LED_PinRed    _PINNUM(0, 24) // green LED, active high
#define LED_StateOn   HIGH
#define LED_StateOff  LOW

// Battery ADC; P0.2 is always connected through the divider.
#define Battery_Pin     _PINNUM(0, 2)
#define Battery_Divider 2.0f

// On-board buzzer and its active-high enable.
#define Buzzer_Pin        _PINNUM(0, 25)
#define Buzzer_Enable_Pin _PINNUM(1, 5)
#define Buzzer_Enable_StateOn HIGH

// No display, menu, external flash or external RF-switch control pins.
