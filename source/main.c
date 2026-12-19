//#include "fsl_device_registers.h"
//#include "fsl_debug_console.h"
//#include "board.h"
//#include "app.h"
//#include "fsl_pwm.h"
//#include "peripherals.h"
//#include "pin_mux.h"
//#include "hbridge.h"
//#include "fsl_common.h"
//#include "Config.h"
//#include "fsl_gpio.h"    // pentru GPIO_PinRead
//#include <stdint.h>
//#include <stdbool.h>
//
//
//#define DEBUG_LF 1
//
///* ==========================================================
//   UTILITARE
//   ========================================================== */
//
//#ifndef SystemCoreClock
//extern uint32_t SystemCoreClock;
//#endif
//
//static inline void delay_us_blocking(uint32_t us)
//{
//    // Dacă SDK are funcție de delay, folosește-o pentru precizie:
//    SDK_DelayAtLeastUs(us, SystemCoreClock);
//}
//
//static inline void delay_ms_blocking(uint32_t ms)
//{
//    SDK_DelayAtLeastUs(ms * 1000U, SystemCoreClock);
//}
//
///* ==========================================================
//   SENZORI — definește citirile S10…S17
//   ========================================================== */
//
//// Citește direct pinii declarați în pin_mux.h (BOARD_INITPINS_Sx_GPIO/_PIN)
//static inline uint8_t raw_S10(void) { return GPIO_PinRead(BOARD_INITPINS_S10_GPIO, BOARD_INITPINS_S10_GPIO_PIN); }
//static inline uint8_t raw_S11(void) { return GPIO_PinRead(BOARD_INITPINS_S11_GPIO, BOARD_INITPINS_S11_GPIO_PIN); }
//static inline uint8_t raw_S12(void) { return GPIO_PinRead(BOARD_INITPINS_S12_GPIO, BOARD_INITPINS_S12_GPIO_PIN); }
//static inline uint8_t raw_S13(void) { return GPIO_PinRead(BOARD_INITPINS_S13_GPIO, BOARD_INITPINS_S13_GPIO_PIN); }
//static inline uint8_t raw_S14(void) { return GPIO_PinRead(BOARD_INITPINS_S14_GPIO, BOARD_INITPINS_S14_GPIO_PIN); }
//static inline uint8_t raw_S15(void) { return GPIO_PinRead(BOARD_INITPINS_S15_GPIO, BOARD_INITPINS_S15_GPIO_PIN); }
//static inline uint8_t raw_S16(void) { return GPIO_PinRead(BOARD_INITPINS_S16_GPIO, BOARD_INITPINS_S16_GPIO_PIN); }
//static inline uint8_t raw_S17(void) { return GPIO_PinRead(BOARD_INITPINS_S17_GPIO, BOARD_INITPINS_S17_GPIO_PIN); }
//
//
//
//uint8_t read_sensors(){
//	uint8_t sensors = 0;
//	if (raw_S10()) sensors |= (1 << 0);
//	if (raw_S11()) sensors |= (1 << 1);
//	if (raw_S12()) sensors |= (1 << 2);
//	if (raw_S13()) sensors |= (1 << 3);
//	if (raw_S14()) sensors |= (1 << 4);
//	if (raw_S15()) sensors |= (1 << 5);
//	if (raw_S16()) sensors |= (1 << 6);
//	if (raw_S17()) sensors |= (1 << 7);
//
//	return sensors;
//}
//
//void binprintf(uint8_t v)
//{
//    uint8_t mask=1<<((sizeof(uint8_t)<<3)-1);
//    while(mask) {
//    	PRINTF("%d", (v&mask ? 1 : 0));
//        mask >>= 1;
//    }
//}
//
///* ==========================================================
//   MAIN
//   ========================================================== */
//
//int main(void)
//{
//    BOARD_InitHardware();
//    BOARD_InitBootPins();
//    BOARD_InitBootPeripherals();
//
//    HbridgeInit(&g_hbridge,
//                CTIMER0_PERIPHERAL,
//                CTIMER0_PWM_PERIOD_CH,
//                CTIMER0_PWM_1_CHANNEL,
//                CTIMER0_PWM_2_CHANNEL,
//                GPIO0, 24U,
//                GPIO0, 27U);
//
//    // Warm-up mic pentru stabilizare
//    delay_ms_blocking(100);
//
//#if DEBUG_LF
//    PRINTF("Line Follower start\r\n");
//#endif
//
//    int16_t speedL = 20;
//    int16_t speedR = 20;
//
//    while (1)
//    {
//    	//controlul motoarelor
//		HbridgeSpeed(&g_hbridge, speedL, speedR);
//
//		//franarea motoarelor
////		HbridgeBrake(&g_hbridge);
//
//#if DEBUG_LF
//        PRINTF("S=");
//        binprintf(read_sensors());
//        PRINTF("\r\n");
//#endif
//
//        // ~200 Hz ciclu de control
//        delay_ms_blocking(5);
//    }
//}

//#include "fsl_device_registers.h"
//#include "fsl_debug_console.h"
//#include "board.h"
//#include "app.h"
//#include "peripherals.h"
//#include "pin_mux.h"
//#include "fsl_common.h"
//#include "fsl_gpio.h"
//#include <stdint.h>
//
//#ifndef SystemCoreClock
//extern uint32_t SystemCoreClock;
//#endif
//
//static inline uint8_t raw_S10(void)
//{
//    return GPIO_PinRead(BOARD_INITPINS_S10_GPIO, BOARD_INITPINS_S10_GPIO_PIN);
//}
//
//static inline uint8_t raw_S11(void)
//{
//    return GPIO_PinRead(BOARD_INITPINS_S11_GPIO, BOARD_INITPINS_S11_GPIO_PIN);
//}
//
//static inline uint8_t raw_S12(void)
//{
//    return GPIO_PinRead(BOARD_INITPINS_S12_GPIO, BOARD_INITPINS_S12_GPIO_PIN);
//}
//
//static inline uint8_t raw_S13(void)
//{
//    return GPIO_PinRead(BOARD_INITPINS_S13_GPIO, BOARD_INITPINS_S13_GPIO_PIN);
//}
//
//static inline uint8_t raw_S14(void)
//{
//    return GPIO_PinRead(BOARD_INITPINS_S14_GPIO, BOARD_INITPINS_S14_GPIO_PIN);
//}
//
//static inline uint8_t raw_S15(void)
//{
//    return GPIO_PinRead(BOARD_INITPINS_S15_GPIO, BOARD_INITPINS_S15_GPIO_PIN);
//}
//
//static inline uint8_t raw_S16(void)
//{
//    return GPIO_PinRead(BOARD_INITPINS_S16_GPIO, BOARD_INITPINS_S16_GPIO_PIN);
//}
//
//static inline uint8_t raw_S17(void)
//{
//    return GPIO_PinRead(BOARD_INITPINS_S17_GPIO, BOARD_INITPINS_S17_GPIO_PIN);
//}
//
//int main(void)
//{
//    BOARD_InitHardware();
//    BOARD_InitBootPins();
//    BOARD_InitBootPeripherals();
//
//    while (1)
//    {
//        /* Citește fiecare senzor o dată; bitul 0 este S10, bitul 7 este S17. */
//        const uint8_t s10 = raw_S10();
//        const uint8_t s11 = raw_S11();
//        const uint8_t s12 = raw_S12();
//        const uint8_t s13 = raw_S13();
//        const uint8_t s14 = raw_S14();
//        const uint8_t s15 = raw_S15();
//        const uint8_t s16 = raw_S16();
//        const uint8_t s17 = raw_S17();
//
//        const uint8_t mask =
//            (uint8_t)((s10 << 0) |
//                      (s11 << 1) |
//                      (s12 << 2) |
//                      (s13 << 3) |
//                      (s14 << 4) |
//                      (s15 << 5) |
//                      (s16 << 6) |
//                      (s17 << 7));
//
//        PRINTF("S10..S17=%u%u%u%u%u%u%u%u  mask=0x%02X\r\n",
//               (unsigned)s10, (unsigned)s11,
//               (unsigned)s12, (unsigned)s13,
//               (unsigned)s14, (unsigned)s15,
//               (unsigned)s16, (unsigned)s17,
//               (unsigned)mask);
//
//        SDK_DelayAtLeastUs(200000U, SystemCoreClock);
//    }
//}

#include "fsl_device_registers.h"
#include "fsl_debug_console.h"
#include "board.h"
#include "app.h"
#include "peripherals.h"
#include "pin_mux.h"
#include "hbridge.h"
#include "fsl_common.h"
#include "fsl_gpio.h"
#include <stdint.h>

#ifndef SystemCoreClock
extern uint32_t SystemCoreClock;
#endif

static inline void delay_ms_blocking(uint32_t ms)
{
    for (volatile uint32_t i = 0; i < ms * 30000U; ++i) {
        __NOP();
    }
}

static inline uint8_t raw_S10(void)
{
    return GPIO_PinRead(BOARD_INITPINS_S10_GPIO, BOARD_INITPINS_S10_GPIO_PIN);
}

static inline uint8_t raw_S11(void)
{
    return GPIO_PinRead(BOARD_INITPINS_S11_GPIO, BOARD_INITPINS_S11_GPIO_PIN);
}

static inline uint8_t raw_S12(void)
{
    return GPIO_PinRead(BOARD_INITPINS_S12_GPIO, BOARD_INITPINS_S12_GPIO_PIN);
}

static inline uint8_t raw_S13(void)
{
    return GPIO_PinRead(BOARD_INITPINS_S13_GPIO, BOARD_INITPINS_S13_GPIO_PIN);
}

static inline uint8_t raw_S14(void)
{
    return GPIO_PinRead(BOARD_INITPINS_S14_GPIO, BOARD_INITPINS_S14_GPIO_PIN);
}

static inline uint8_t raw_S15(void)
{
    return GPIO_PinRead(BOARD_INITPINS_S15_GPIO, BOARD_INITPINS_S15_GPIO_PIN);
}

static inline uint8_t raw_S16(void)
{
    return GPIO_PinRead(BOARD_INITPINS_S16_GPIO, BOARD_INITPINS_S16_GPIO_PIN);
}

static inline uint8_t raw_S17(void)
{
    return GPIO_PinRead(BOARD_INITPINS_S17_GPIO, BOARD_INITPINS_S17_GPIO_PIN);
}

int main(void)
{
			BOARD_InitHardware();
    BOARD_InitBootPins();
    BOARD_InitBootPeripherals();

    HbridgeInit(&g_hbridge,
                CTIMER0_PERIPHERAL,
                CTIMER0_PWM_PERIOD_CH,
                CTIMER0_PWM_1_CHANNEL,
                CTIMER0_PWM_2_CHANNEL,
                GPIO0, 24U,
                GPIO0, 27U);

    HbridgeSpeed(&g_hbridge, 0, 0);

    PRINTF("S17 -> S10: 1=alb, 0=negru\r\n");

    while (1)
    {
        /* Convert the hardware reading: raw 0 means white; raw 1 means black. */
        const uint8_t s17 = (raw_S17() == 0U) ? 1U : 0U;
        const uint8_t s16 = (raw_S16() == 0U) ? 1U : 0U;
        const uint8_t s15 = (raw_S15() == 0U) ? 1U : 0U;
        const uint8_t s14 = (raw_S14() == 0U) ? 1U : 0U;
        const uint8_t s13 = (raw_S13() == 0U) ? 1U : 0U;
        const uint8_t s12 = (raw_S12() == 0U) ? 1U : 0U;
        const uint8_t s11 = (raw_S11() == 0U) ? 1U : 0U;
        const uint8_t s10 = (raw_S10() == 0U) ? 1U : 0U;

        const uint8_t mask =
            (uint8_t)((s17 << 0) | (s16 << 1) |
                      (s15 << 2) | (s14 << 3) |
                      (s13 << 4) | (s12 << 5) |
                      (s11 << 6) | (s10 << 7));

        PRINTF("S17..S10=%u%u%u%u%u%u%u%u  mask=0x%02X\r\n",
               (unsigned)s17, (unsigned)s16,
               (unsigned)s15, (unsigned)s14,
               (unsigned)s13, (unsigned)s12,
               (unsigned)s11, (unsigned)s10,
               (unsigned)mask);

        delay_ms_blocking(50U);
    }
}


