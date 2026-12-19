/* Host-only override of the three Cortex-M IRQ intrinsics. Target code uses
 * real CMSIS. Mock tests are single-threaded; they do not prove ISR timing. */
#include "stm32f4xx_hal.h"
#define __get_PRIMASK() (0u)
#define __disable_irq() ((void)0)
#define __set_PRIMASK(x) ((void)(x))
