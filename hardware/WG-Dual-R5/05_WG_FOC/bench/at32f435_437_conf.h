/* R5 / 16 MHz crystal. Requires the official AT32F435_437 library v2.2.7. */
#ifndef __AT32F435_437_CONF_H
#define __AT32F435_437_CONF_H
#define HEXT_VALUE             16000000u
#define HEXT_STARTUP_TIMEOUT   0x8000u
#define HICK_VALUE             8000000u
#define LEXT_VALUE             32768u
#define CRM_MODULE_ENABLED
#include "at32f435_437_crm.h"
#define FLASH_MODULE_ENABLED
#include "at32f435_437_flash.h"
#define PWC_MODULE_ENABLED
#include "at32f435_437_pwc.h"
#define GPIO_MODULE_ENABLED
#include "at32f435_437_gpio.h"
#define ADC_MODULE_ENABLED
#include "at32f435_437_adc.h"
#define SPI_MODULE_ENABLED
#include "at32f435_437_spi.h"
#define USART_MODULE_ENABLED
#include "at32f435_437_usart.h"
#define CAN_MODULE_ENABLED
#include "at32f435_437_can.h"
#endif
