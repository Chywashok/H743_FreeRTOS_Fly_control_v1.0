/*
 * qmc5883l.c
 *
 *  Created on: May 19, 2025
 *      Author: Konstantin
 */

#include "QMC5883L/qmc5883l.h"
#include "cmsis_os.h"


#define QMC5883L_ADDR  (0x0D << 1)  // Адрес магнитометра (сдвинут для записи/чтения)
#define REG_CONTROL    0x09       // Регистр управления
#define REG_DATA       0x00       // Регистр начала данных
#define REG_STATUS     0x06       // Регистр статуса

float32_t Magnitometr[3] = {0};
float32_t MagnitCalibr[3] = {0};

float32_t MagnitShift[3] = {1714.425119, 993.819003, 2109.189415};
float32_t MagnitM[3][3] = {
        {0.973370f, -0.024210f, -0.009250f},
        {-0.024210f, 1.000154f, 0.004532f},
        {-0.009250f, 0.004532f, 0.980644f}
    };
float32_t MagnitFilter[3];
void QMC5883L_Init(I2C_HandleTypeDef *i2c1) {
    uint8_t data[2];

    // Устанавливаем режим работы: OSR=512, Full Scale=8Gauss, ODR=200Hz, Continuous Mode
    data[0] = REG_CONTROL;
    data[1] = 0x1D;  // 00011101: OSR=512, RNG=8G, ODR=200Hz, Continuous mode
    HAL_I2C_Master_Transmit(i2c1, QMC5883L_ADDR, data, 2, HAL_MAX_DELAY);
}

void QMC5883L_ReadRawData(I2C_HandleTypeDef *i2c1) {
    uint8_t data[6];
    uint8_t reg = REG_DATA;  // Переменная для хранения адреса регистра


//    HAL_I2C_Master_Transmit(i2c1, QMC5883L_ADDR, &reg, 1, HAL_MAX_DELAY);  // Используем адрес переменной
//    HAL_I2C_Master_Receive(i2c1, QMC5883L_ADDR, data, 6, HAL_MAX_DELAY);
      HAL_I2C_Mem_Read(i2c1, QMC5883L_ADDR, reg, 1, data, 6, HAL_MAX_DELAY);


    Magnitometr[0] = ((int16_t)((data[1] << 8) | data[0])) - MagnitShift[0];  // X ось
    Magnitometr[1] = ((int16_t)((data[3] << 8) | data[2])) - MagnitShift[1];  // Y ось
    Magnitometr[2] = ((int16_t)((data[5] << 8) | data[4])) - MagnitShift[2];  // Z ось


}

