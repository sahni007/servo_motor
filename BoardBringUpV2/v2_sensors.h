#ifndef V2_SENSORS_H
#define V2_SENSORS_H

#include "stm8s.h"

typedef struct
{
    uint8_t hw_version_code;
    uint16_t temp1_counts;
    uint16_t temp2_counts;
    uint16_t temp1_mv;
    uint16_t temp2_mv;
} V2SensorData;

void V2Sensors_Init(void);
void V2Sensors_Read(V2SensorData *data);

#endif
