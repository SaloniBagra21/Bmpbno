#include "Bno.h"

extern I2C_HandleTypeDef hi2c1;

#define BNO_ADDR        (0x28 << 1)   // BNO055 default address
#define BNO_OPR_MODE    0x3D
#define BNO_PAGE_ID     0x07

#define BNO_EULER_START 0x1A
#define BNO_QUAT_START  0x20
#define BNO_GYRO_START  0x14
#define BNO_ACCEL_START 0x08
#define BNO_MAG_START   0x0E
#define BNO_LINACC_START 0x28
#define BNO_GRAV_START  0x2E
#define BNO_TEMP        0x34

static void BNO_ReadBytes(uint8_t reg, uint8_t *buf, uint8_t len)
{
    HAL_I2C_Mem_Read(&hi2c1, BNO_ADDR, reg, 1, buf, len, HAL_MAX_DELAY);
}

void BNO_Init(void)
{
    uint8_t mode = 0x00; // CONFIGMODE
    HAL_I2C_Mem_Write(&hi2c1, BNO_ADDR, BNO_OPR_MODE, 1, &mode, 1, HAL_MAX_DELAY);
    HAL_Delay(25);

    mode = 0x0C; // NDOF (fusion mode)
    HAL_I2C_Mem_Write(&hi2c1, BNO_ADDR, BNO_OPR_MODE, 1, &mode, 1, HAL_MAX_DELAY);
    HAL_Delay(25);
}

BNOData BNO_ReadAll(void)
{
    BNOData d;
    uint8_t buf[24];

    // Euler (unit: 1 degree = 16 LSB)
    BNO_ReadBytes(BNO_EULER_START, buf, 6);
    d.eulerX = (int16_t)(buf[0] | (buf[1] << 8)) / 16.0f;
    d.eulerY = (int16_t)(buf[2] | (buf[3] << 8)) / 16.0f;
    d.eulerZ = (int16_t)(buf[4] | (buf[5] << 8)) / 16.0f;

    // Quaternion (unit: 1 = 1/16384)
    BNO_ReadBytes(BNO_QUAT_START, buf, 8);
    d.quatW = (int16_t)(buf[0] | (buf[1] << 8)) / 16384.0f;
    d.quatX = (int16_t)(buf[2] | (buf[3] << 8)) / 16384.0f;
    d.quatY = (int16_t)(buf[4] | (buf[5] << 8)) / 16384.0f;
    d.quatZ = (int16_t)(buf[6] | (buf[7] << 8)) / 16384.0f;

    // Gyro (unit: 1 rad/s = 900 LSB)
    BNO_ReadBytes(BNO_GYRO_START, buf, 6);
    d.gyroX = (int16_t)(buf[0] | (buf[1] << 8)) / 900.0f;
    d.gyroY = (int16_t)(buf[2] | (buf[3] << 8)) / 900.0f;
    d.gyroZ = (int16_t)(buf[4] | (buf[5] << 8)) / 900.0f;

    // Accel (m/s² = 100 LSB)
    BNO_ReadBytes(BNO_ACCEL_START, buf, 6);
    d.accelX = (int16_t)(buf[0] | (buf[1] << 8)) / 100.0f;
    d.accelY = (int16_t)(buf[2] | (buf[3] << 8)) / 100.0f;
    d.accelZ = (int16_t)(buf[4] | (buf[5] << 8)) / 100.0f;

    // Mag (µT = 16 LSB)
    BNO_ReadBytes(BNO_MAG_START, buf, 6);
    d.magX = (int16_t)(buf[0] | (buf[1] << 8)) / 16.0f;
    d.magY = (int16_t)(buf[2] | (buf[3] << 8)) / 16.0f;
    d.magZ = (int16_t)(buf[4] | (buf[5] << 8)) / 16.0f;

    // Linear acceleration (m/s² = 100 LSB)
    BNO_ReadBytes(BNO_LINACC_START, buf, 6);
    d.linAccX = (int16_t)(buf[0] | (buf[1] << 8)) / 100.0f;
    d.linAccY = (int16_t)(buf[2] | (buf[3] << 8)) / 100.0f;
    d.linAccZ = (int16_t)(buf[4] | (buf[5] << 8)) / 100.0f;

    // Gravity (m/s² = 100 LSB)
    BNO_ReadBytes(BNO_GRAV_START, buf, 6);
    d.gravX = (int16_t)(buf[0] | (buf[1] << 8)) / 100.0f;
    d.gravY = (int16_t)(buf[2] | (buf[3] << 8)) / 100.0f;
    d.gravZ = (int16_t)(buf[4] | (buf[5] << 8)) / 100.0f;

    // Temperature (°C)
    BNO_ReadBytes(BNO_TEMP, buf, 1);
    d.temperature = (float)buf[0];

    return d;
}

// -------------------- BMP280 --------------------
#define BMP_ADDR (0x77 << 1)

static uint16_t dig_T1, dig_P1;
static int16_t dig_T2, dig_T3, dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;
static int32_t t_fine;

static uint16_t read16(uint8_t reg) {
    uint8_t d[2];
    HAL_I2C_Mem_Read(&hi2c1, BMP_ADDR, reg, 1, d, 2, 100);
    return (d[1] << 8) | d[0];
}
static int16_t readS16(uint8_t reg) { return (int16_t)read16(reg); }

void BMP_Init(void)
{
    dig_T1 = read16(0x88); dig_T2 = readS16(0x8A); dig_T3 = readS16(0x8C);
    dig_P1 = read16(0x8E); dig_P2 = readS16(0x90); dig_P3 = readS16(0x92);
    dig_P4 = readS16(0x94); dig_P5 = readS16(0x96); dig_P6 = readS16(0x98);
    dig_P7 = readS16(0x9A); dig_P8 = readS16(0x9C); dig_P9 = readS16(0x9E);

    uint8_t ctrl_meas[2] = {0xF4, 0x27}; // oversampling x1, normal mode
    HAL_I2C_Master_Transmit(&hi2c1, BMP_ADDR, ctrl_meas, 2, 100);
}

//BMPData BMP_ReadAll(void)
//{
//    BMPData bmp;
//    uint8_t raw[6];
//    HAL_I2C_Mem_Read(&hi2c1, BMP_ADDR, 0xF7, 1, raw, 6, 100);
//
//    int32_t adc_P = ((int32_t)raw[0] << 12) | ((int32_t)raw[1] << 4) | (raw[2] >> 4);
//    int32_t adc_T = ((int32_t)raw[3] << 12) | ((int32_t)raw[4] << 4) | (raw[5] >> 4);
//
//    int32_t var1 = ((((adc_T >> 3) - ((int32_t)dig_T1 << 1))) * ((int32_t)dig_T2)) >> 11;
//    int32_t var2 = (((((adc_T >> 4) - ((int32_t)dig_T1)) * ((adc_T >> 4) - ((int32_t)dig_T1))) >> 12) * ((int32_t)dig_T3)) >> 14;
//    t_fine = var1 + var2;
//    bmp.temperature = (t_fine * 5 + 128) >> 8;
//    bmp.temperature /= 100.0f;
//
//    int64_t var1p, var2p, p;
//    var1p = ((int64_t)t_fine) - 128000;
//    var2p = var1p * var1p * (int64_t)dig_P6;
//    var2p += ((var1p * (int64_t)dig_P5) << 17);
//    var2p += (((int64_t)dig_P4) << 35);
//    var1p = ((var1p * var1p * (int64_t)dig_P3) >> 8) + ((var1p * (int64_t)dig_P2) << 12);
//    var1p = (((((int64_t)1) << 47) + var1p)) * ((int64_t)dig_P1) >> 33;
//
//    if (var1p == 0) {
//        bmp.pressure = 0;
//        bmp.altitude = 0;
//        return bmp;
//    }
//
//    p = 1048576 - adc_P;
//    p = (((p << 31) - var2p) * 3125) / var1p;
//    var1p = (((int64_t)dig_P9) * (p >> 13) * (p >> 13)) >> 25;
//    var2p = (((int64_t)dig_P8) * p) >> 19;
//    p = ((p + var1p + var2p) >> 8) + (((int64_t)dig_P7) << 4);
//    bmp.pressure = p / 25600.0f;
//
//    bmp.altitude = 44330.0f * (1.0f - powf(bmp.pressure / 1013.25f, 0.1903f));
//
//    return bmp;
//}
BMPData BMP_ReadAll(void)
{
    BMPData bmp;
    uint8_t raw[6];
    HAL_I2C_Mem_Read(&hi2c1, BMP_ADDR, 0xF7, 1, raw, 6, 100);

    int32_t adc_P = ((int32_t)raw[0] << 12) | ((int32_t)raw[1] << 4) | (raw[2] >> 4);
    int32_t adc_T = ((int32_t)raw[3] << 12) | ((int32_t)raw[4] << 4) | (raw[5] >> 4);

    // ----- Temperature compensation -----
    int32_t var1 = ((((adc_T >> 3) - ((int32_t)dig_T1 << 1))) * ((int32_t)dig_T2)) >> 11;
    int32_t var2 = (((((adc_T >> 4) - ((int32_t)dig_T1)) * ((adc_T >> 4) - ((int32_t)dig_T1))) >> 12) * ((int32_t)dig_T3)) >> 14;
    t_fine = var1 + var2;
    bmp.temperature = (t_fine * 5 + 128) >> 8;
    bmp.temperature /= 100.0f;

    // ----- Pressure compensation -----
    int64_t var1p, var2p, p;
    var1p = ((int64_t)t_fine) - 128000;
    var2p = var1p * var1p * (int64_t)dig_P6;
    var2p += ((var1p * (int64_t)dig_P5) << 17);
    var2p += (((int64_t)dig_P4) << 35);
    var1p = ((var1p * var1p * (int64_t)dig_P3) >> 8) + ((var1p * (int64_t)dig_P2) << 12);
    var1p = (((((int64_t)1) << 47) + var1p)) * ((int64_t)dig_P1) >> 33;

    if (var1p == 0) {
        bmp.pressure = 0;
        bmp.altitude = 0;
        return bmp;
    }

    p = 1048576 - adc_P;
    p = (((p << 31) - var2p) * 3125) / var1p;
    var1p = (((int64_t)dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    var2p = (((int64_t)dig_P8) * p) >> 19;
    p = ((p + var1p + var2p) >> 8) + (((int64_t)dig_P7) << 4);
    bmp.pressure = p / 25600.0f;

    // ----- Calibration section -----
    // Your sensor reads ~24 hPa too low in Manipal (~986 hPa vs expected ~1010 hPa)
    const float PRESSURE_OFFSET = 24.0f;       // hPa
    bmp.pressure += PRESSURE_OFFSET;

    // Optionally compute sea-level reference once for accurate altitude
    const float LOCAL_ALTITUDE_M = 73.0f;      // actual altitude of Manipal
    float seaLevel_hPa = bmp.pressure / powf(1.0f - (LOCAL_ALTITUDE_M / 44330.0f), 5.255f);

    // Corrected altitude calculation
    bmp.altitude = 44330.0f * (1.0f - powf(bmp.pressure / seaLevel_hPa, 0.1903f));

    return bmp;
}
