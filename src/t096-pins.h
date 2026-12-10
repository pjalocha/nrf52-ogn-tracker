#pragma once

#if !defined(_PINNUM)
#define _PINNUM(port, pin) ((port) * 32 + (pin))
#endif

#define Pin_NotUsed   (-1)

// UC6580 GNSS
#define GPS_UART      Serial1
#define GPS_PinTx     _PINNUM(0, 25) // nRF TX -> GNSS RX
#define GPS_PinRx     _PINNUM(0, 23) // nRF RX <- GNSS TX
#define GPS_PinPPS    _PINNUM(1, 11)
#define GPS_PinEna    _PINNUM(0,  6) // active low
#define GPS_PinEna_StateOn LOW
#define GPS_PinReset  _PINNUM(1, 14) // active low, held high when released
#define GPS_PinReset_StateOn LOW
#define GPS_PinReset_StateIdle HIGH

// SX1262
#define Radio_PinCS   _PINNUM(0,  5)
#define Radio_PinSCK  _PINNUM(1,  8)
#define Radio_PinMOSI _PINNUM(0, 11)
#define Radio_PinMISO _PINNUM(0, 14)
#define Radio_PinRST  _PINNUM(0, 16)
#define Radio_PinBusy _PINNUM(0, 19)
#define Radio_PinIRQ1 _PINNUM(0, 21)
#define Radio_PinEnable   _PINNUM(0, 30) // FEM LDO enable
#define Radio_PinPAEnable _PINNUM(0, 12) // KCT8103L CSD, active high
#define Radio_PinRXEN Pin_NotUsed
#define Radio_PinTXEN _PINNUM(1,  9) // KCT8103L CTX: low in RX, high in TX
#define Radio_DIO2AsRfSwitch         // KCT8103L CPS is controlled by SX1262 DIO2
#define Radio_TCXO_Voltage Voltage1V8

// Status LED
#define LED_PinRed    _PINNUM(0, 28) // green LED, active high
#define LED_StateOn   HIGH
#define LED_StateOff  LOW

// Battery sense
#define Battery_PinADC       _PINNUM(0,  3)
#define Battery_PinEna       _PINNUM(1, 15) // ADC divider enable, active high
#define Battery_Enable_StateOn HIGH
#define Battery_Divider      4.916f
