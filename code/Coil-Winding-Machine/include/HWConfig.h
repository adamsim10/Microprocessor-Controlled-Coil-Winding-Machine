#pragma once
#include <Arduino.h>
#include <SPI.h>

namespace HWConfig {
    
    constexpr float DRV8434_MAX_IFS_MA = 2500.0f;
    constexpr uint32_t STEP_SPI_FREQ_HZ = 1000000UL;

    // --- Pomocná struktura pro mapování PWM / Timer pinů ---
    struct TimerPinConfig {
        uint32_t     pin;
        TIM_TypeDef* tim;
        uint32_t     channel;
        uint32_t     af;      // Alternate Function z datasheetu STM32G4 (GPIO_AFx_TIMy)
    };

    // =========================================================================
    // DRV8313 (BLDC) - SimpleFOC 3-PWM
    // =========================================================================
    constexpr uint32_t BLDC_IN1     = PA8;   // TIM1_CH1 (PWM A)
    constexpr uint32_t BLDC_IN2     = PA9;   // TIM1_CH2 (PWM B)
    constexpr uint32_t BLDC_IN3     = PA10;  // TIM1_CH3 (PWM C)
    constexpr uint32_t BLDC_nRESET  = PB6;   // GPIO_OUT
    constexpr uint32_t BLDC_nFAULT  = PB5;   // GPIO_EXTI5_PULLUP

    constexpr TimerPinConfig BLDC_PWM_A = { BLDC_IN1, TIM1, 1, GPIO_AF6_TIM1 };
    constexpr TimerPinConfig BLDC_PWM_B = { BLDC_IN2, TIM1, 2, GPIO_AF6_TIM1 };
    constexpr TimerPinConfig BLDC_PWM_C = { BLDC_IN3, TIM1, 3, GPIO_AF6_TIM1 };

    // =========================================================================
    // Proudy BLDC (Current Sensing)
    // =========================================================================
    constexpr uint32_t BLDC_CURR_A  = PA0;   // ADC1_IN1
    constexpr uint32_t BLDC_CURR_B  = PB2;   // ADC2_IN12

    // =========================================================================
    // AS5048A (Magnetický enkodér - SPI2)
    // =========================================================================
    constexpr uint32_t ENC_SPI_SCK  = PB13;  // SPI2_SCK
    constexpr uint32_t ENC_SPI_MISO = PB14;  // SPI2_MISO
    constexpr uint32_t ENC_SPI_MOSI = PA11;  // SPI2_MOSI
    constexpr uint32_t AS5048A_CS   = PB1;   // GPIO_OUT (CSn)

    // =========================================================================
    // DRV8434S (Krokové motory #1, #2, #3 - sdílené SPI3)
    // =========================================================================
    // Sdílená sběrnice SPI3 a Enable
    constexpr uint32_t STEP_SPI_SCK  = PC10; // SPI3_SCK
    constexpr uint32_t STEP_SPI_MISO = PC11;  // SPI3_MISO
    constexpr uint32_t STEP_SPI_MOSI = PC12; // SPI3_MOSI
    constexpr uint32_t MOTOR_EN      = PB7;  // GPIO_OUT
    inline SPIClass spi3(STEP_SPI_MOSI, STEP_SPI_MISO, STEP_SPI_SCK);

    // DRV8434S #1
    constexpr uint32_t M1_STEP       = PA15; // TIM2_CH1
    constexpr uint32_t M1_DIR        = PB9;  // GPIO_OUT
    constexpr uint32_t M1_nSCS       = PB0;  // GPIO_OUT (CS1)

    inline TIM_TypeDef* const M1_TIM = TIM2;
    constexpr TimerPinConfig M1_STEP_CFG = { M1_STEP, TIM2, 1, GPIO_AF1_TIM2 };

    // DRV8434S #2
    constexpr uint32_t M2_STEP       = PA12; // TIM4_CH2
    constexpr uint32_t M2_DIR        = PC5;  // GPIO_OUT
    constexpr uint32_t M2_nSCS       = PC4;  // GPIO_OUT (CS2)
    inline TIM_TypeDef* const M2_TIM = TIM4;
    constexpr TimerPinConfig M2_STEP_CFG = { M2_STEP, TIM4, 2, GPIO_AF10_TIM4 };

    // DRV8434S #3
    constexpr uint32_t M3_STEP       = PB15; // TIM2_CH4
    constexpr uint32_t M3_DIR        = PA7;  // GPIO_OUT
    constexpr uint32_t M3_nSCS       = PA6;  // GPIO_OUT (CS3)
    inline TIM_TypeDef* const M3_TIM = TIM15;
    constexpr TimerPinConfig M3_STEP_CFG = { M3_STEP, TIM15, 2, GPIO_AF1_TIM15 };

    // =========================================================================
    // Nextion NX8048T070 (Displej - USART3)
    // =========================================================================
    // POZOR: viz poznámka níže ohledně prohozených TX/RX v Excelu!
    constexpr uint32_t NEXTION_TX    = PB10; // USART3_TX (připojit na RX displeje)
    constexpr uint32_t NEXTION_RX    = PB11; // USART3_RX (připojit na TX displeje)

    // =========================================================================
    // Rotační enkodér (Uživatelský)
    // =========================================================================
    constexpr uint32_t ROT_ENC_A     = PC6;  // TIM3_CH1
    constexpr uint32_t ROT_ENC_B     = PA4;  // TIM3_CH2
    constexpr uint32_t ROT_ENC_BTN   = PB12; // GPIO_EXTI11_PENDIG

    constexpr TimerPinConfig ENC_A_CFG = { ROT_ENC_A, TIM3, 1, GPIO_AF2_TIM3 };
    constexpr TimerPinConfig ENC_B_CFG = { ROT_ENC_B, TIM3, 2, GPIO_AF2_TIM3 };

    // =========================================================================
    // Optické koncáky (Endstops)
    // =========================================================================
    constexpr uint32_t END_LIN       = PC7;  // GPIO_EXTI7
    constexpr uint32_t END_BLDC_L    = PC8;  // GPIO_EXTI8
    constexpr uint32_t END_BLDC_R    = PC9;  // GPIO_EXTI9
    constexpr uint32_t ROT_WIND      = PD2;  // GPIO_EXTI2
    constexpr uint32_t ROT_UNWIND    = PC3;  // GPIO_EXTI3 (v Excelu překlep ROT_UNWNID)

    // =========================================================================
    // NUCLEO Deska (LED, Tlačítko, VCP)
    // =========================================================================
    constexpr uint32_t LED_USER      = PA5;  // LD2 (GPIO_OUT)
    constexpr uint32_t BTN_USER      = PC13; // B1 (GPIO_IN)
    constexpr uint32_t VCP_RX        = PA3;
    constexpr uint32_t VCP_TX        = PA2;
}
