#ifndef CODE_MW_TOF_H_
#define CODE_MW_TOF_H_

#include "zf_common_headfile.h"

extern uint8_t Tof_ready;

typedef struct
{
    uint16_t dist;
    uint8_t conf;

} Tof_DataTypeDef;


void Processing_Data(uint8_t RXdata);
uint8_t Tof_GetData(Tof_DataTypeDef *tofdata);


#endif /* CODE_MW_TOF_H_ */
