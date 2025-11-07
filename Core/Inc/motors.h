/*
 * motors.h
 *
 *  Created on: Nov 4, 2025
 *      Author: Eralo
 */

#ifndef INC_MOTORS_H_
#define INC_MOTORS_H_


// Assuming for now :
// 		- ACCEL ±4g (8192 LSB/g)
//		- GYRO ±500°/s (65.5 LSB/(°/s))

// Motors Placements (X) : 0=FL, 1=FR, 2=RR, 3=RL
// Indicate each rotor orientiation (+1 pour CCW, -1 pour CW) :

static const int YAW_SIGN[4] = { +1, -1, +1, -1 };


#define ACC_LSB_PER_G        8192.0f   // ±4 g → 8192 LSB/g
#define GYRO_LSB_PER_DPS     65.5f     // ±500 °/s → 65.5 LSB/(°/s)

//conversions
#define RAD2DEG 57.2957795f
#define DEG2RAD 0.0174532925f

// Current gains (small, to adjust)
#define KP_R 1.0f
#define KD_R 0.03f
#define KP_P 1.0f
#define KD_P 0.03f
#define KD_Y 0.02f   //brake only on yawn

#define CF_ALPHA 0.98f  // additional filter
#define MIN_COS_TILT 0.6f    // limit for inclination compensation

//Motor output range
#define THROTTLE_MIN_PCT     0.0f
#define THROTTLE_MAX_PCT     100.0f


#endif /* INC_MOTORS_H_ */
