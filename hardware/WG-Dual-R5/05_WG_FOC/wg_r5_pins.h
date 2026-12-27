/* AT32F435RGT7 LQFP64. DS 2.12 + RM 2.09 + both saved JLCEDA netlists. */
#ifndef WG_R5_PINS_H
#define WG_R5_PINS_H

/* PORT = bank index 0=A, 1=B, 2=C, 7=H. PIN = bit number. MUX = GPIO mux. */

/* PC14 pin 3 GPIO */
#define WG_R5_A_FLT_PORT 2u
#define WG_R5_A_FLT_PIN 14u
#define WG_R5_A_FLT_PAD 3u

/* PH0 pin 5 HEXT_IN */
#define WG_R5_OSC_IN_PORT 7u
#define WG_R5_OSC_IN_PIN 0u
#define WG_R5_OSC_IN_PAD 5u

/* PH1 pin 6 HEXT_OUT */
#define WG_R5_OSC_OUT_PORT 7u
#define WG_R5_OSC_OUT_PIN 1u
#define WG_R5_OSC_OUT_PAD 6u

/* PC0 pin 8 ADC1_IN10 */
#define WG_R5_A_MNTC_PORT 2u
#define WG_R5_A_MNTC_PIN 0u
#define WG_R5_A_MNTC_PAD 8u
#define WG_R5_A_MNTC_ADC 1u
#define WG_R5_A_MNTC_CHANNEL 10u

/* PC1 pin 9 ADC1_IN11 */
#define WG_R5_B_MNTC_PORT 2u
#define WG_R5_B_MNTC_PIN 1u
#define WG_R5_B_MNTC_PAD 9u
#define WG_R5_B_MNTC_ADC 1u
#define WG_R5_B_MNTC_CHANNEL 11u

/* PC2 pin 10 ADC1_IN12 */
#define WG_R5_VDC_PORT 2u
#define WG_R5_VDC_PIN 2u
#define WG_R5_VDC_PAD 10u
#define WG_R5_VDC_ADC 1u
#define WG_R5_VDC_CHANNEL 12u

/* PC3 pin 11 ADC1_IN13 */
#define WG_R5_A_NTC_PORT 2u
#define WG_R5_A_NTC_PIN 3u
#define WG_R5_A_NTC_PAD 11u
#define WG_R5_A_NTC_ADC 1u
#define WG_R5_A_NTC_CHANNEL 13u

/* PA0 pin 14 ADC3_IN0 */
#define WG_R5_A_SW_PORT 0u
#define WG_R5_A_SW_PIN 0u
#define WG_R5_A_SW_PAD 14u
#define WG_R5_A_SW_ADC 3u
#define WG_R5_A_SW_CHANNEL 0u

/* PA1 pin 15 ADC2_IN1 */
#define WG_R5_A_SV_PORT 0u
#define WG_R5_A_SV_PIN 1u
#define WG_R5_A_SV_PAD 15u
#define WG_R5_A_SV_ADC 2u
#define WG_R5_A_SV_CHANNEL 1u

/* PA2 pin 16 ADC1_IN2 */
#define WG_R5_A_SU_PORT 0u
#define WG_R5_A_SU_PIN 2u
#define WG_R5_A_SU_PAD 16u
#define WG_R5_A_SU_ADC 1u
#define WG_R5_A_SU_CHANNEL 2u

/* PA3 pin 17 ADC3_IN3 */
#define WG_R5_B_SW_PORT 0u
#define WG_R5_B_SW_PIN 3u
#define WG_R5_B_SW_PAD 17u
#define WG_R5_B_SW_ADC 3u
#define WG_R5_B_SW_CHANNEL 3u

/* PA4 pin 20 ADC2_IN4 */
#define WG_R5_B_SV_PORT 0u
#define WG_R5_B_SV_PIN 4u
#define WG_R5_B_SV_PAD 20u
#define WG_R5_B_SV_ADC 2u
#define WG_R5_B_SV_CHANNEL 4u

/* PA5 pin 21 ADC1_IN5 */
#define WG_R5_B_SU_PORT 0u
#define WG_R5_B_SU_PIN 5u
#define WG_R5_B_SU_PAD 21u
#define WG_R5_B_SU_ADC 1u
#define WG_R5_B_SU_CHANNEL 5u

/* PA6 pin 22 ADC1_IN6 */
#define WG_R5_B_NTC_PORT 0u
#define WG_R5_B_NTC_PIN 6u
#define WG_R5_B_NTC_PAD 22u
#define WG_R5_B_NTC_ADC 1u
#define WG_R5_B_NTC_CHANNEL 6u

/* PC4 pin 24 GPIO */
#define WG_R5_A_EN_PORT 2u
#define WG_R5_A_EN_PIN 4u
#define WG_R5_A_EN_PAD 24u

/* PC5 pin 25 GPIO */
#define WG_R5_IRQ_PORT 2u
#define WG_R5_IRQ_PIN 5u
#define WG_R5_IRQ_PAD 25u

/* PB1 pin 27 GPIO */
#define WG_R5_LED_G_PORT 1u
#define WG_R5_LED_G_PIN 1u
#define WG_R5_LED_G_PAD 27u

/* PB2 pin 28 GPIO */
#define WG_R5_LED_R_PORT 1u
#define WG_R5_LED_R_PIN 2u
#define WG_R5_LED_R_PAD 28u

/* PB10 pin 29 SPI2_SCK */
#define WG_R5_SPI_CLK_PORT 1u
#define WG_R5_SPI_CLK_PIN 10u
#define WG_R5_SPI_CLK_PAD 29u
#define WG_R5_SPI_CLK_MUX 5u
#define WG_R5_SPI_CLK_UART_MUX 7u

/* PB11 pin 30 GPIO */
#define WG_R5_CD_CS_PORT 1u
#define WG_R5_CD_CS_PIN 11u
#define WG_R5_CD_CS_PAD 30u
#define WG_R5_CD_CS_UART_MUX 7u

/* PB12 pin 33 CAN2_RX */
#define WG_R5_CAN_RX_PORT 1u
#define WG_R5_CAN_RX_PIN 12u
#define WG_R5_CAN_RX_PAD 33u
#define WG_R5_CAN_RX_MUX 9u

/* PB13 pin 34 CAN2_TX */
#define WG_R5_CAN_TX_PORT 1u
#define WG_R5_CAN_TX_PIN 13u
#define WG_R5_CAN_TX_PAD 34u
#define WG_R5_CAN_TX_MUX 9u

/* PB14 pin 35 SPI2_MISO */
#define WG_R5_SPI_MISO_PORT 1u
#define WG_R5_SPI_MISO_PIN 14u
#define WG_R5_SPI_MISO_PAD 35u
#define WG_R5_SPI_MISO_MUX 5u

/* PB15 pin 36 SPI2_MOSI */
#define WG_R5_SPI_IO_PORT 1u
#define WG_R5_SPI_IO_PIN 15u
#define WG_R5_SPI_IO_PAD 36u
#define WG_R5_SPI_IO_MUX 5u

/* PC7 pin 38 GPIO */
#define WG_R5_B_FLT_PORT 2u
#define WG_R5_B_FLT_PIN 7u
#define WG_R5_B_FLT_PAD 38u

/* PC8 pin 39 GPIO */
#define WG_R5_B_EN_PORT 2u
#define WG_R5_B_EN_PIN 8u
#define WG_R5_B_EN_PAD 39u

/* PC9 pin 40 GPIO */
#define WG_R5_ARM_PORT 2u
#define WG_R5_ARM_PIN 9u
#define WG_R5_ARM_PAD 40u

/* PA8 pin 41 TMR1_CH1 */
#define WG_R5_B_PW_PORT 0u
#define WG_R5_B_PW_PIN 8u
#define WG_R5_B_PW_PAD 41u
#define WG_R5_B_PW_MUX 1u

/* PA9 pin 42 TMR1_CH2 */
#define WG_R5_B_PV_PORT 0u
#define WG_R5_B_PV_PIN 9u
#define WG_R5_B_PV_PAD 42u
#define WG_R5_B_PV_MUX 1u

/* PA10 pin 43 TMR1_CH3 */
#define WG_R5_B_PU_PORT 0u
#define WG_R5_B_PU_PIN 10u
#define WG_R5_B_PU_PAD 43u
#define WG_R5_B_PU_MUX 1u

/* PA11 pin 44 USART6_TX */
#define WG_R5_UTX_PORT 0u
#define WG_R5_UTX_PIN 11u
#define WG_R5_UTX_PAD 44u
#define WG_R5_UTX_MUX 8u

/* PA12 pin 45 USART6_RX */
#define WG_R5_URX_PORT 0u
#define WG_R5_URX_PIN 12u
#define WG_R5_URX_PAD 45u
#define WG_R5_URX_MUX 8u

/* PA13 pin 46 SWDIO */
#define WG_R5_SWDIO_PORT 0u
#define WG_R5_SWDIO_PIN 13u
#define WG_R5_SWDIO_PAD 46u
#define WG_R5_SWDIO_MUX 0u

/* PH2 pin 47 GPIO */
#define WG_R5_B_CS_PORT 7u
#define WG_R5_B_CS_PIN 2u
#define WG_R5_B_CS_PAD 47u
#define WG_R5_B_CS_ABZ_MUX 2u

/* PA14 pin 49 SWCLK */
#define WG_R5_SWCLK_PORT 0u
#define WG_R5_SWCLK_PIN 14u
#define WG_R5_SWCLK_PAD 49u
#define WG_R5_SWCLK_MUX 0u

/* PA15 pin 50 GPIO */
#define WG_R5_SCOPE_OUT_PORT 0u
#define WG_R5_SCOPE_OUT_PIN 15u
#define WG_R5_SCOPE_OUT_PAD 50u

/* PC10 pin 51 SPI3_SCK */
#define WG_R5_B_SCK_PORT 2u
#define WG_R5_B_SCK_PIN 10u
#define WG_R5_B_SCK_PAD 51u
#define WG_R5_B_SCK_MUX 6u
#define WG_R5_B_SCK_ABZ_MUX 2u

/* PC11 pin 52 SPI3_MISO */
#define WG_R5_B_MISO_PORT 2u
#define WG_R5_B_MISO_PIN 11u
#define WG_R5_B_MISO_PAD 52u
#define WG_R5_B_MISO_MUX 6u

/* PC12 pin 53 SPI3_MOSI */
#define WG_R5_B_MOSI_PORT 2u
#define WG_R5_B_MOSI_PIN 12u
#define WG_R5_B_MOSI_PAD 53u
#define WG_R5_B_MOSI_MUX 6u

/* PB3 pin 55 SPI1_SCK */
#define WG_R5_A_SCK_PORT 1u
#define WG_R5_A_SCK_PIN 3u
#define WG_R5_A_SCK_PAD 55u
#define WG_R5_A_SCK_MUX 5u

/* PB4 pin 56 SPI1_MISO */
#define WG_R5_A_MISO_PORT 1u
#define WG_R5_A_MISO_PIN 4u
#define WG_R5_A_MISO_PAD 56u
#define WG_R5_A_MISO_MUX 5u
#define WG_R5_A_MISO_ABZ_MUX 2u

/* PB5 pin 57 SPI1_MOSI */
#define WG_R5_A_MOSI_PORT 1u
#define WG_R5_A_MOSI_PIN 5u
#define WG_R5_A_MOSI_PAD 57u
#define WG_R5_A_MOSI_MUX 5u
#define WG_R5_A_MOSI_ABZ_MUX 2u

/* PB6 pin 58 TMR4_CH1 */
#define WG_R5_A_PW_PORT 1u
#define WG_R5_A_PW_PIN 6u
#define WG_R5_A_PW_PAD 58u
#define WG_R5_A_PW_MUX 2u

/* PB7 pin 59 TMR4_CH2 */
#define WG_R5_A_PV_PORT 1u
#define WG_R5_A_PV_PIN 7u
#define WG_R5_A_PV_PAD 59u
#define WG_R5_A_PV_MUX 2u

/* PB8 pin 61 TMR4_CH3 */
#define WG_R5_A_PU_PORT 1u
#define WG_R5_A_PU_PIN 8u
#define WG_R5_A_PU_PAD 61u
#define WG_R5_A_PU_MUX 2u

/* PB9 pin 62 GPIO */
#define WG_R5_A_CS_PORT 1u
#define WG_R5_A_CS_PIN 9u
#define WG_R5_A_CS_PAD 62u

#endif
