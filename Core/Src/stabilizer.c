///*
// * stabilizer.c
// *
// *  Created on: Nov 5, 2025
// *      Author: Eralo
// */
//// ===== motor_control.c (or below your IMU code) =====

// stabilizer.c
// Entrées : MPU6050_Event (ax,ay,az en m/s² ; gx,gy,gz en rad/s ; ts en ms)
// API :
//   void  stabilizer_init(void);
//   void  stabilizer_set_gains(float kp_ang, float kd_rate, float ka_acc, float ky_yaw);
//   void  stabilizer_set_gyro_bias(float bx, float by, float bz); // optionnel
//   void  stabilizer_update(const MPU6050_Event* e, float base_throttle_0_100, float out_4[4]);
// Sorties : out_4 = [M1, M2, M3, M4] en 0..100

#include <stabilizer.h>
#include <math.h>
#include <stdint.h>
#include <stdbool.h>

MPU6050_Event mpu_event;


static bool isStarted = 0;
static uint32_t last_ts = 0;

static float roll = 0.0f;   // radians
static float pitch = 0.0f;  // radians
static float yaw = 0.0f;    // radians

static float axf = 0.0f, ayf = 0.0f, azf = 9.81f;


static inline float clamp1(float x) {
    if (x < 0.0f) return 0.0f;
    if (x > 1.0f) return 1.0f;
    return x;
}
static inline float clamp(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}



// Mtor mix (X-quad)
//   M1: Front-Left  (CCW)
//   M2: Front-Right (CW)
//   M3: Rear-Right  (CCW)
//   M4: Rear-Left   (CW)
// Mix :
//   M1 = T +  P - R + Y
//   M2 = T +  P + R - Y
//   M3 = T -  P + R + Y
//   M4 = T -  P - R - Y

static void motor_mix(float throttle, float u_roll, float u_pitch, float u_yaw, float out[4]) {
    // normalise le throttle en 0..1 pour mixer puis re-étale en 0..100
    float T = clamp1(throttle/ 100.0f);
    float R = u_roll;
    float P = u_pitch;
    float Y = u_yaw;

    float m1 = T +  P - R + Y;
    float m2 = T +  P + R - Y;
    float m3 = T -  P + R + Y;
    float m4 = T -  P - R - Y;

    // clamp 0..1 puis repasse en 0..100
    out[0] = clamp1(m1) * 100.0f;
    out[1] = clamp1(m2) * 100.0f;
    out[2] = clamp1(m3) * 100.0f;
    out[3] = clamp1(m4) * 100.0f;
}

void stabilizer_update(const MPU6050_Event* e, float base_throttle, float motor_output[4]) {
    if (!isStarted) {
        last_ts = e->ts;
        axf = e->ax; ayf = e->ay; azf = e->az;
        isStarted = true;
        motor_output[0]=motor_output[1]=motor_output[2]=motor_output[3]=clamp(base_throttle,0.0f,100.0f);
        return;
    }

    // dt sécurisé
    float dt = (e->ts - last_ts) * 0.001f;
    last_ts = e->ts;
    if (dt < DT_MIN) dt = DT_MIN;
    if (dt > DT_MAX) dt = DT_MAX;

    // LPF sur accel (diminue le bruit avant l'usage 'KA_ACC' et la gravité pour tilt)
    axf += STAB_ACC_LPF * (e->ax - axf);
    ayf += STAB_ACC_LPF * (e->ay - ayf);
    azf += STAB_ACC_LPF * (e->az - azf);

    // Estimation roll/pitch (complémentaire)
    // Angles accel (approx) : roll_acc = atan2(ay, az) ; pitch_acc = atan2(-ax, sqrt(ay^2+az^2))
    float roll_acc  = atan2f(ayf, azf);
    float pitch_acc = atan2f(-axf, sqrtf(ayf*ayf + azf*azf));

    float roll_pred  = roll  + e->gx * dt;
    float pitch_pred = pitch + e->gy * dt;

    roll  = STAB_ALPHA * roll_pred  + (1.0f - STAB_ALPHA) * roll_acc;
    pitch = STAB_ALPHA * pitch_pred + (1.0f - STAB_ALPHA) * pitch_acc;
    yaw  += (e->gz) * dt; // pas de ref absolue sans magnétomètre

    // Contrôleurs : on veut (roll,pitch)->0, gz->0, et amortir accel latérales (ax, ay)->0
    // Erreurs (cibles à 0)
    float err_roll  = -roll;      // rad
    float err_pitch = -pitch;     // rad
    float err_gx    = - (e->gx);          // rad/s
    float err_gy    = - (e->gy);          // rad/s
    float err_gz    = - (e->gz);          // rad/s
    float err_ax    = -axf;       // m/s² (avant/arrière)
    float err_ay    = -ayf;       // m/s² (gauche/droite)

    // Commandes normalisées (restent modestes)
    float u_roll  =  (KP_ANG * err_roll)  + (KD_RATE * err_gx) + (KA_ACC * err_ay);
    float u_pitch =  (KP_ANG * err_pitch) + (KD_RATE * err_gy) + (KA_ACC * err_ax);
    float u_yaw   =   KY_YAW * err_gz;

    // Évite des corrections trop grandes (simple saturation douce)
    u_roll  = clamp(u_roll,  -0.3f, 0.3f);
    u_pitch = clamp(u_pitch, -0.3f, 0.3f);
    u_yaw   = clamp(u_yaw,   -0.2f, 0.2f);

    // Mixage + clamp en 0..100
    motor_mix(clamp(base_throttle, 0.0f, 100.0f), u_roll, u_pitch, u_yaw, motor_output);
}

