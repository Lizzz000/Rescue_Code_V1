#ifndef TEST_ADC_LL_H
#define TEST_ADC_LL_H
#ifndef BSP_ADC_HOST_TEST
#error "ADC calibration stub is for the isolated host test only"
#endif

#include <stdint.h>

extern uint16_t factory_cal;
#define VREFINT_CAL_ADDR (&factory_cal)
#define VREFINT_CAL_VREF 3300UL

#endif
