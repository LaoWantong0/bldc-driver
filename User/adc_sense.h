#ifndef __ADC_SENSE_H
#define __ADC_SENSE_H

#include "board.h"

void     adc_sense_init(void);   /* 上电时电机必须停转：内部做电流零点校准 */
uint16_t adc_current_ma(void);
uint16_t adc_vbus_mv(void);

#endif
