/*
 * MPU6050.h
 *
 *  Created on: Nov 4, 2025
 *      Author: Eralo
 */
#ifndef INC_MPU6050_H_
#define INC_MPU6050_H_

#include <main.h>

#define DEVICE_ADDR  (0b1101000<<1)+0


// -------- REGISTERIES -------- \\
#define DEVICE_ADDR  (0b1101000<<1)+0

//configure the power mode and clock source.
//It also provides a bit for resetting the entire device
//and a bit for disabling the temperature sensor
#define REG_CONFIG_CLOCK 107
#define CLOCK_RESET 0

//determines which sensor measurements are loaded into the FIFO buffer
#define REG_CONFIG_FIFO 35

//accelerometer and gyroscope are filtered
//according to the value of DLPF_CFG
#define REG_CONFIG_BANDWIDTH 26

//used to trigger gyroscope self-test
//and configure the gyroscopes’ full scale range
#define REG_CONFIG_GYRO 27
#define FS_GYRO_250 0
#define FS_GYRO_500 8
#define FS_GYRO_1000 9
#define FS_Gyro_2000 10

//used to trigger accelerometer self test
//and configure the accelerometer full scale range
#define REG_CONFIG_ACC 28
#define FS_ACC_2G 0
#define FS_ACC_4G 8
#define FS_ACC_8G 9
#define FS_ACC_16G 10

//store the most recent accelerometer measurements
#define REG_DATA_ACC 59

//store the most recent gyroscope measurements
#define REG_DATA_GYRO 67


// -------- CONVERSIONS --------  \\
// You can find LSB values per FS using the datasheets
// Assuming for now :
// 		- ACCEL ±4g (8192 LSB/g)
//		- GYRO ±500°/s (65.5 LSB/(°/s))
#define ACC_LSB_PER_G        8192.0f   // ±4 g → 8192 LSB/g
#define GYRO_LSB_PER_DPS     65.5f     // ±500 °/s → 65.5 LSB/(°/s)
#define M_PI 3.14159265f

typedef struct {
    int16_t ax, ay, az;
    int16_t temp;
    int16_t gx, gy, gz;
} MPU6050_Raw;

typedef struct {
    float   ax, ay, az; // linear acceleration [m/s^2]
    float   gx,  gy,  gz;  // angular rate [rad/s]
    float   temp;                    // temperature [°C]
    uint32_t ts;             // HAL_GetTick()
} MPU6050_Event;


void MPU6050_Init();
HAL_StatusTypeDef MPU6050_Read_Acc(int16_t* X_acc, int16_t *Y_acc, int16_t *Z_acc);
HAL_StatusTypeDef MPU6050_Read_Gyro(int16_t* X_acc, int16_t *Y_acc, int16_t *Z_acc);

void MPU6050_Set_Bias(float accel_bias_mps2[3], float gyro_bias_rad[3]);

HAL_StatusTypeDef MPU6050_GetEvent(MPU6050_Event *event);
HAL_StatusTypeDef MPU6050_Calibrate(uint16_t samples, uint16_t delay_ms);

#endif /* INC_MPU6050_H_ */
