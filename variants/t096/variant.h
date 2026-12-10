#ifndef _VARIANT_T096_
#define _VARIANT_T096_

#include "WVariant.h"

#define VARIANT_MCK (64000000ul)
#define USE_LFXO

#ifdef __cplusplus
extern "C" {
#endif

#define PINS_COUNT (48u)
#define NUM_DIGITAL_PINS (48u)
#define NUM_ANALOG_INPUTS (8u)
#define NUM_ANALOG_OUTPUTS (0u)

#define PIN_LED1 (28u) // P0.28, green LED
#define LED_BUILTIN PIN_LED1
#define LED_GREEN PIN_LED1
#define LED_STATE_ON 1
#define LED_STATE_OFF 0

#define PIN_BUTTON1 (42u) // P1.10 (not used by this firmware profile yet)

#define PIN_A0 (2u)
#define PIN_A1 (3u)
#define PIN_A2 (4u)
#define PIN_A3 (28u)
#define PIN_A4 (29u)
#define PIN_A5 (30u)
#define PIN_A6 (31u)
#define PIN_A7 (5u)
#define ADC_RESOLUTION 14

#define PIN_SERIAL1_RX (23u) // P0.23, GNSS TX -> nRF RX
#define PIN_SERIAL1_TX (25u) // P0.25, nRF TX -> GNSS RX

#define SPI_INTERFACES_COUNT 1
#define PIN_SPI_MISO (14u)
#define PIN_SPI_MOSI (11u)
#define PIN_SPI_SCK (40u) // P1.08

static const uint8_t SS = 5u; // P0.05, SX1262 CS
static const uint8_t MOSI = PIN_SPI_MOSI;
static const uint8_t MISO = PIN_SPI_MISO;
static const uint8_t SCK = PIN_SPI_SCK;

#define WIRE_INTERFACES_COUNT 1
#define PIN_WIRE_SDA (7u)
#define PIN_WIRE_SCL (8u)

#ifdef __cplusplus
}
#endif

#endif
