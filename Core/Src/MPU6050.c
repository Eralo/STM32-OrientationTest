/*
 * MPU6050.c
 *
 *  Created on: Nov 4, 2025
 *      Author: Eralo
 */

#include <MPU6050.h>
#include <stdio.h>
#include <math.h>
#include <main.h>
extern I2C_HandleTypeDef hi2c1;

float    acc_bias[3] = {0,0,0};    // [m/s^2]
float    gyr_bias[3] = {0,0,0};    // [rad/s]


void MPU6050_Init() {

	  HAL_StatusTypeDef status = HAL_I2C_IsDeviceReady(&hi2c1, DEVICE_ADDR, 1, 100);
	  if (status==HAL_OK) {
		  printf("Device is ready\n");

		  //setting full scale range at 500°/s
		  uint8_t param_value = FS_GYRO_500;
		  HAL_StatusTypeDef result = HAL_I2C_Mem_Write(&hi2c1, DEVICE_ADDR, REG_CONFIG_GYRO, 1, &param_value, 1, 100);
		  if (result==HAL_OK) {
			  printf("Gyro set to 500°/s\n");
		  }
		  else {
			  printf("Device connected but unable to write register %d \n", REG_CONFIG_GYRO);
		  }

		  //setting full scale range at 500G
		  param_value = FS_ACC_4G;
		  result = HAL_I2C_Mem_Write(&hi2c1, DEVICE_ADDR, REG_CONFIG_ACC, 1, &param_value, 1, 100);
		  if (result==HAL_OK) {
			  printf("Acc set to 4G\n");
		  }
		  else {
			  printf("Device connected but unable to write register %d \n", REG_CONFIG_ACC);
		  }

		  //exiting sleep mode by resetting clock
		  param_value = CLOCK_RESET;
		  result = HAL_I2C_Mem_Write(&hi2c1, DEVICE_ADDR, REG_CONFIG_CLOCK, 1, &param_value, 1, 100);
		  if (result==HAL_OK) {
			  printf("Exited sleep mode\n");
		  }
		  else {
			  printf("Device connected but unable to write register %d \n", REG_CONFIG_CLOCK);
		  }
	  }
	  else {
		  printf("Device not connected, check connection\n");
	  }
}


HAL_StatusTypeDef MPU6050_Read_Acc(int16_t* X_acc, int16_t *Y_acc, int16_t *Z_acc) {

	uint8_t data[6];

	HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c1, DEVICE_ADDR, REG_DATA_ACC, 1, data, 6, 100);
	if (status == HAL_OK) {
		X_acc = ((int16_t) data[0]<<8)|data[1]; //Result is given in 2 bytes
		Y_acc = ((int16_t) data[2]<<8)|data[3]; //Result is given in 2 bytes
		Z_acc = ((int16_t) data[4]<<8)|data[5]; //Result is given in 2 bytes
	}

	printf("----------- \n");
	printf("X acceleration : %d \n", X_acc);
	printf("Y acceleration : %d \n", Y_acc);
	printf("Z acceleration : %d \n", Z_acc);
	printf("-----------\n\n\n");


	return status;
}

HAL_StatusTypeDef MPU6050_Read_Gyro(int16_t* X_acc, int16_t *Y_acc, int16_t *Z_acc) {

	uint8_t data[6];

	HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c1, DEVICE_ADDR, REG_DATA_GYRO, 1, data, 6, 100);
	if (status == HAL_OK) {
		X_acc = ((int16_t) data[0]<<8)|data[1]; //Result is given in 2 bytes
		Y_acc = ((int16_t) data[2]<<8)|data[3]; //Result is given in 2 bytes
		Z_acc = ((int16_t) data[4]<<8)|data[5]; //Result is given in 2 bytes
	}

	printf("----------- \n");
	printf("X orientation : %d \n", X_acc);
	printf("Y orientation : %d \n", Y_acc);
	printf("Z orientation : %d \n", Z_acc);
	printf("-----------\n\n\n");

	return status;
}

void MPU6050_Set_Bias(float accel_bias_mps2[3], float gyro_bias_rad[3]) {
    for (int i=0;i<3;i++) {
        acc_bias[i] = accel_bias_mps2 ? accel_bias_mps2[i] : 0.f;
        gyr_bias[i] = gyro_bias_rad   ? gyro_bias_rad[i]   : 0.f;
    }
}


static inline int16_t be16(uint8_t hi, uint8_t lo) { return (int16_t)((int16_t)hi << 8 | lo); }


HAL_StatusTypeDef MPU6050_GetEvent(MPU6050_Event *evt) {
    //STEP 1: read 14 bytes atomically (acc 6 + temp 2 + gyro 6)
    uint8_t data[14];
	HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c1, DEVICE_ADDR, REG_DATA_ACC, 1, data, 14, 100);
    if (status != HAL_OK) return status;

    MPU6050_Raw raw = {
        .ax   = be16(data[0],  data[1]),
        .ay   = be16(data[2],  data[3]),
        .az   = be16(data[4],  data[5]),
        .temp = be16(data[6],  data[7]),
        .gx   = be16(data[8],  data[9]),
        .gy   = be16(data[10], data[11]),
        .gz   = be16(data[12], data[13]),
    };


    //STEP 2: convert raw -> physical units
    // Convert accel: raw -> g -> m/s^2
    const float G_STD = 9.80665f;
    float ax_mps2 = ((float)raw.ax / ACC_LSB_PER_G) * G_STD;
    float ay_mps2 = ((float)raw.ay / ACC_LSB_PER_G) * G_STD;
    float az_mps2 = ((float)raw.az / ACC_LSB_PER_G) * G_STD;

    // Convert gyro: raw -> deg/s -> rad/s
    const float D2R = M_PI / 180.0f;
    float gx_rad = ((float)raw.gx / GYRO_LSB_PER_DPS) * D2R;
    float gy_rad = ((float)raw.gy / GYRO_LSB_PER_DPS) * D2R;
    float gz_rad = ((float)raw.gz / GYRO_LSB_PER_DPS) * D2R;

    // Temperature: datasheet formula
    float temp_c = ((float)raw.temp) / 340.0f + 36.53f;


    //STEP 3: subtract biases (already in physical units) ---
    ax_mps2 -= acc_bias[0];
    ay_mps2 -= acc_bias[1];
    az_mps2 -= acc_bias[2];

    gx_rad  -= gyr_bias[0];
    gy_rad  -= gyr_bias[1];
    gz_rad  -= gyr_bias[2];


    // --- STEP 4: pack output ---
    if (evt) {
        evt->ax = ax_mps2;
        evt->ay = ay_mps2;
        evt->az = az_mps2;
        evt->gx  = gx_rad;
        evt->gy  = gy_rad;
        evt->gz  = gz_rad;
        evt->temp  = temp_c;
        evt->ts = HAL_GetTick();
    }

    return HAL_OK;
}

// Quick-and-dirty calibration: keep sensor flat & still during sampling.
// Acc target is [0, 0, +1g]; Gyro target is [0, 0, 0].
HAL_StatusTypeDef MPU6050_Calibrate(uint16_t samples, uint16_t delay_ms) {
    double sax=0, say=0, saz=0, sgx=0, sgy=0, sgz=0;
    uint8_t data[14];
    for (uint16_t i=0;i<samples;i++) {
    	HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c1, DEVICE_ADDR, REG_DATA_ACC, 1, data, 14, 100);
        if (status != HAL_OK) return HAL_ERROR;
        sax += (double)be16(data[0],  data[1]);
        say += (double)be16(data[2],  data[3]);
        saz += (double)be16(data[4],  data[5]);
        sgx += (double)be16(data[8],  data[9]);
        sgy += (double)be16(data[10], data[11]);
        sgz += (double)be16(data[12], data[13]);
        HAL_Delay(delay_ms);
    }
    double axr = sax / samples, ayr = say / samples, azr = saz / samples;
    double gxr = sgx / samples, gyr = sgy / samples, gzr = sgz / samples;

    const float G_STD = 9.80665f;
    const float D2R = (float)M_PI / 180.0f;

    // Acc bias s.t. az ≈ +1g when flat, ax≈0, ay≈0
    acc_bias[0] = ((float)axr / ACC_LSB_PER_G) * G_STD - 0.0f;
    acc_bias[1] = ((float)ayr / ACC_LSB_PER_G) * G_STD - 0.0f;
    acc_bias[2] = ((float)azr / ACC_LSB_PER_G) * G_STD - 1.0f*G_STD;

    // Gyro bias to drive still measurement to 0
    gyr_bias[0] = ((float)gxr / GYRO_LSB_PER_DPS) * D2R;
    gyr_bias[1] = ((float)gyr / GYRO_LSB_PER_DPS) * D2R;
    gyr_bias[2] = ((float)gzr / GYRO_LSB_PER_DPS) * D2R;

    return HAL_OK;
}
