/*
 * Bno.h
 * Created on: Oct 12, 2025
 * Author: salon
 */

#ifndef SRC_BNO_H_
#define SRC_BNO_H_

#include "main.h"

typedef struct {
    float eulerX, eulerY, eulerZ;
    float quatW, quatX, quatY, quatZ;
    float gyroX, gyroY, gyroZ;
    float accelX, accelY, accelZ;
    float magX, magY, magZ;
    float linAccX, linAccY, linAccZ;
    float gravX, gravY, gravZ;
    float temperature;
} BNOData;

typedef struct {
    float temperature;
    float pressure;
    float altitude;
} BMPData;

void BMP_Init(void);
BMPData BMP_ReadAll(void);
void BNO_Init(void);
BNOData BNO_ReadAll(void);

#endif
