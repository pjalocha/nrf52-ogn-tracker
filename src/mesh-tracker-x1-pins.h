#pragma once

#if !defined(_PINNUM)
#define _PINNUM(port, pin) ((port) * 32 + (pin))
#endif

#define Pin_NotUsed (-1)

// User button: active high with an internal pulldown.
#define Button_Pin _PINNUM(0, 6)

// Dual-band GNSS and its control signals.
#define GPS_UART      Serial1
#define GPS_PinRx     _PINNUM(0, 14) // GNSS TX -> nRF RX
#define GPS_PinTx     _PINNUM(0, 13) // nRF TX -> GNSS RX
#define GPS_PinPPS    _PINNUM(0, 4)
#define GPS_PinEna    _PINNUM(1, 11)
#define GPS_PinEna_StateOn HIGH
#define GPS_PinReset  _PINNUM(0, 8) // active high reset, held low for normal operation
#define GPS_PinReset_StateOn HIGH
#define GPS_PinVrtc   _PINNUM(1, 13)
#define GPS_PinVrtc_StateOn HIGH
#define GPS_PinSleepInt _PINNUM(0, 30)
#define GPS_PinSleepInt_StateOn HIGH
#define GPS_PinRtcInt _PINNUM(0, 29)
#define GPS_PinRtcInt_StateOn LOW

// Semtech LR2021.
#define Radio_PinRST  _PINNUM(1, 10)
#define Radio_PinSCK  _PINNUM(0, 11)
#define Radio_PinMOSI _PINNUM(1, 9)
#define Radio_PinMISO _PINNUM(1, 8)
#define Radio_PinCS   _PINNUM(0, 12)
#define Radio_PinIRQ1 _PINNUM(1, 1) // nRF IRQ wire; LR2021 routes IRQ to radio DIO8
#define Radio_PinBusy _PINNUM(0, 7)
#define Radio_IRQ_DIO_NUM 8
#define Radio_TCXO_Voltage Voltage1V6
#define Radio_LR2021_RegulatorLDO // board profile uses LDO until the SIMO inductor is confirmed

// I2C sensor bus.
#define I2C_PinSDA _PINNUM(1, 15)
#define I2C_PinSCL _PINNUM(1, 14)

// SPA06 pressure sensor rail.
#define SPA06_PowerEnable_Pin _PINNUM(1, 7)
#define SPA06_PowerEnable_StateOn HIGH

// RGB status LED, active high.
#define LED_PinRed   _PINNUM(0, 3)
#define LED_PinGreen _PINNUM(0, 24)
#define LED_PinBlue  _PINNUM(0, 28)
#define LED_StateOn  HIGH
#define LED_StateOff LOW

// Battery sense divider enable and ADC input.
#define Battery_Pin        _PINNUM(0, 2)
#define Battery_Divider    2.0f
#define Battery_Enable_Pin _PINNUM(1, 6)
#define Battery_Enable_StateOn HIGH

// Piezo buzzer.
#define Buzzer_Pin _PINNUM(0, 25)

