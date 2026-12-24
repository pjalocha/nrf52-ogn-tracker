#ifndef _VARIANT_MESH_TRACKER_X1_
#define _VARIANT_MESH_TRACKER_X1_

#include "WVariant.h"

#define VARIANT_MCK (64000000ul)
#define USE_LFXO

#ifdef __cplusplus
extern "C" {
#endif

// Keep Arduino pin numbers identical to nRF port/pin numbers.
#define PINS_COUNT (48u)
#define NUM_DIGITAL_PINS (48u)
#define NUM_ANALOG_INPUTS (8u)
#define NUM_ANALOG_OUTPUTS (0u)

#define PIN_LED1 (3u) // P0.03, red LED
#define LED_BUILTIN PIN_LED1
#define LED_BLUE PIN_LED1
#define LED_STATE_ON 1
#define LED_STATE_OFF 0

#define PIN_BUTTON1 (6u) // P0.06, active high
#define PIN_A0 (2u) // P0.02, battery voltage
#define ADC_RESOLUTION 14

#define PIN_SERIAL1_RX (14u)
#define PIN_SERIAL1_TX (13u)

#define SPI_INTERFACES_COUNT 1
#define PIN_SPI_MISO (40u) // P1.08
#define PIN_SPI_MOSI (41u) // P1.09
#define PIN_SPI_SCK (11u) // P0.11
static const uint8_t SS = 12u; // P0.12
static const uint8_t MOSI = PIN_SPI_MOSI;
static const uint8_t MISO = PIN_SPI_MISO;
static const uint8_t SCK = PIN_SPI_SCK;

#define WIRE_INTERFACES_COUNT 1
#define PIN_WIRE_SDA (47u) // P1.15
#define PIN_WIRE_SCL (46u) // P1.14

#ifdef __cplusplus
}
#endif

#endif
