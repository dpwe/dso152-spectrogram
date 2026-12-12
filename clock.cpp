// System clock: 72 MHz from the DSO152's 8 MHz crystal (HSE x 9).
//
// Replaces the board core's weak SystemClock_Config, which runs from the
// internal RC oscillator at 64 MHz (HSI/2 x 16). The crystal is both faster
// and far more accurate (the RC oscillator is only good to about 1%, which
// shows up directly as frequency-axis error). If the crystal doesn't start,
// fall back to the core's 64 MHz HSI setup.
#include <Arduino.h>

extern "C" void SystemClock_Config(void) {
  RCC_OscInitTypeDef osc = {};
  osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  osc.HSEState = RCC_HSE_ON;
  osc.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  osc.PLL.PLLState = RCC_PLL_ON;
  osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  osc.PLL.PLLMUL = RCC_PLL_MUL9;  // 8 MHz x 9 = 72 MHz
  if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
    osc = {};
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
    osc.PLL.PLLMUL = RCC_PLL_MUL16;  // 4 MHz x 16 = 64 MHz
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();
  }

  RCC_ClkInitTypeDef clk = {};
  clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
  clk.APB1CLKDivider = RCC_HCLK_DIV2;  // APB1 max 36 MHz; its timers still run at 2x
  clk.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) Error_Handler();
}
