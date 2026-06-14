/* Minimal CMSIS core for GCC - replaces Keil-specific core_cm3.c */
#include <stdint.h>

#define __ASM            __asm
#define __INLINE         static __inline
#define __STATIC_INLINE  static __inline

/* Memory mapping */
#define SCS_BASE            (0xE000E000UL)
#define SysTick_BASE        (SCS_BASE + 0x0010UL)
#define NVIC_BASE           (SCS_BASE + 0x0100UL)
#define SCB_BASE            (SCS_BASE + 0x0D00UL)

#define NVIC                ((NVIC_Type *) NVIC_BASE)
#define SCB                 ((SCB_Type *) SCB_BASE)
#define SysTick             ((SysTick_Type *) SysTick_BASE)

typedef struct {
    volatile uint32_t ISER[8];
    uint32_t RESERVED0[24];
    volatile uint32_t ICER[8];
    uint32_t RESERVED1[24];
    volatile uint32_t ISPR[8];
    uint32_t RESERVED2[24];
    volatile uint32_t ICPR[8];
    uint32_t RESERVED3[24];
    volatile uint32_t IABR[8];
    uint32_t RESERVED4[56];
    volatile uint8_t  IP[240];
    uint32_t RESERVED5[644];
    volatile uint32_t STIR;
} NVIC_Type;

typedef struct {
    volatile uint32_t CPUID;
    volatile uint32_t ICSR;
    volatile uint32_t VTOR;
    volatile uint32_t AIRCR;
    volatile uint32_t SCR;
    volatile uint32_t CCR;
    volatile uint8_t  SHP[12];
    volatile uint32_t SHCSR;
    volatile uint32_t CFSR;
    volatile uint32_t HFSR;
    volatile uint32_t DFSR;
    volatile uint32_t MMFAR;
    volatile uint32_t BFAR;
    volatile uint32_t AFSR;
} SCB_Type;

typedef struct {
    volatile uint32_t CTRL;
    volatile uint32_t LOAD;
    volatile uint32_t VAL;
    volatile uint32_t CALIB;
} SysTick_Type;

#define __NVIC_PRIO_BITS    4

__STATIC_INLINE void NVIC_SetPriorityGrouping(uint32_t PriorityGroup)
{
    uint32_t reg_value;
    reg_value = SCB->AIRCR;
    reg_value &= ~((0xFFFFUL << 16) | (7UL << 8));
    reg_value = (reg_value | ((0x5FAUL << 16) | (PriorityGroup << 8)));
    SCB->AIRCR = reg_value;
}

__STATIC_INLINE uint32_t NVIC_GetPriorityGrouping(void)
{
    return ((SCB->AIRCR >> 8) & 7);
}

__STATIC_INLINE void NVIC_EnableIRQ(int32_t IRQn)
{
    NVIC->ISER[((uint32_t)(IRQn) >> 5UL)] = (uint32_t)(1UL << (((uint32_t)(IRQn) & 0x1FUL)));
}

__STATIC_INLINE void NVIC_DisableIRQ(int32_t IRQn)
{
    NVIC->ICER[((uint32_t)(IRQn) >> 5UL)] = (uint32_t)(1UL << (((uint32_t)(IRQn) & 0x1FUL)));
}

__STATIC_INLINE uint32_t NVIC_GetPendingIRQ(int32_t IRQn)
{
    return (uint32_t)((NVIC->ISPR[((uint32_t)(IRQn) >> 5UL)] & (1UL << (((uint32_t)(IRQn) & 0x1FUL)))) ? 1UL : 0UL);
}

__STATIC_INLINE void NVIC_SetPendingIRQ(int32_t IRQn)
{
    NVIC->ISPR[((uint32_t)(IRQn) >> 5UL)] = (uint32_t)(1UL << (((uint32_t)(IRQn) & 0x1FUL)));
}

__STATIC_INLINE void NVIC_ClearPendingIRQ(int32_t IRQn)
{
    NVIC->ICPR[((uint32_t)(IRQn) >> 5UL)] = (uint32_t)(1UL << (((uint32_t)(IRQn) & 0x1FUL)));
}

__STATIC_INLINE uint32_t NVIC_GetActive(int32_t IRQn)
{
    return (uint32_t)((NVIC->IABR[((uint32_t)(IRQn) >> 5UL)] & (1UL << (((uint32_t)(IRQn) & 0x1FUL)))) ? 1UL : 0UL);
}

__STATIC_INLINE void NVIC_SetPriority(int32_t IRQn, uint32_t priority)
{
    if ((int32_t)(IRQn) >= 0) {
        NVIC->IP[((uint32_t)(IRQn))] = (uint8_t)((priority << (8 - __NVIC_PRIO_BITS)) & 0xFF);
    } else {
        SCB->SHP[(((uint32_t)(IRQn) & 0xFUL) - 4UL)] = (uint8_t)((priority << (8 - __NVIC_PRIO_BITS)) & 0xFF);
    }
}

__STATIC_INLINE uint32_t NVIC_GetPriority(int32_t IRQn)
{
    if ((int32_t)(IRQn) >= 0) {
        return (((uint32_t)NVIC->IP[((uint32_t)(IRQn))] >> (8 - __NVIC_PRIO_BITS)));
    } else {
        return (((uint32_t)SCB->SHP[(((uint32_t)(IRQn) & 0xFUL) - 4UL)] >> (8 - __NVIC_PRIO_BITS)));
    }
}

__STATIC_INLINE uint32_t SysTick_Config(uint32_t ticks)
{
    if ((ticks - 1) > 0x00FFFFFFUL) return 1;
    SysTick->LOAD = (uint32_t)(ticks - 1);
    NVIC_SetPriority(-1, (1 << __NVIC_PRIO_BITS) - 1);
    SysTick->VAL = 0UL;
    SysTick->CTRL = 0x00000007UL; /* CLKSOURCE + TICKINT + ENABLE */
    return 0;
}

#if 0 /* Not needed for this project */
__STATIC_INLINE void __enable_irq(void)  { __ASM volatile ("cpsie i"); }
__STATIC_INLINE void __disable_irq(void) { __ASM volatile ("cpsid i"); }
#endif
