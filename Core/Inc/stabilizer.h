/*
 * stabilizer.h
 *
 *  Created on: Nov 5, 2025
 *      Author: Eralo
 */

#ifndef INC_STABILIZER_H_
#define INC_STABILIZER_H_

#include <stdint.h>
#include <MPU6050.h>

//typedef struct {
//    float   ax, ay, az; // linear acceleration [m/s^2]
//    float   gx,  gy,  gz;  // angular rate [rad/s]
//    float   temp;                    // temperature [°C]
//    uint32_t ts;



#define CF_ALPHA 0.98f
#define PID_LIMIT 0.6f

// ---- Stabilizer Settings ----
#define KP_ANG  6.0f   // angle correction (roll/pitch)
#define KD_RATE  0.15f // angular speed
#define KA_ACC  0.05f  // lateral acceleration
#define KY_YAW  0.07f  // yaw reduction

// ---- Constants ----
#define G_ACCEL         9.81f     // gravity [m/s^2]
#define STAB_ALPHA      0.98f     // complementary filter: gyro weight
#define STAB_ACC_LPF    0.20f     // accel low-pass (0..1), higher=faster
#define DT_MIN        0.001f    // 1 ms  (protect against dt=0)
#define DT_MAX        0.030f    // 30 ms (protect against long gaps)


void  stabilizer_update(const MPU6050_Event* e, float base_throttle, float motor_output[4]);



#endif /* INC_STABILIZER_H_ */
