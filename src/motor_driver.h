//
// Created by mathis on 2/9/26.
//

#ifndef MICRO_ROS_ROVER_MOTOR_DRIVER_H
#define MICRO_ROS_ROVER_MOTOR_DRIVER_H

#include <Arduino.h>


static constexpr int PIN_PWMA = 25; // S0
static constexpr int PIN_PWMB = 26; // S5

static constexpr int PIN_AIN1 = 21; // S2
static constexpr int PIN_AIN2 = 17; // S1
static constexpr int PIN_BIN1 = 22; // S3
static constexpr int PIN_BIN2 = 23; // S4

// ================= PWM config =================
static constexpr int PWM_FREQ = 20000;
static constexpr int PWM_BITS = 10;
static constexpr int CH_A = 0;
static constexpr int CH_B = 1;

// ================= Limits =====================
static constexpr float MAX_LIN = 0.6f;
static constexpr float MAX_ANG = 1.0f; // Réduit pour augmenter la sensibilité (car on divise par MAX_ANG)
static constexpr float MIX_L   = 1.0f; // Augmenté pour plus d'effet de rotation

// ================= Helpers ====================
static inline float clampf(float x, float a, float b) {
  return (x < a) ? a : (x > b) ? b : x;
}

// ================= Driver =====================
static inline void motor_init() {
  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT);
  pinMode(PIN_BIN2, OUTPUT);

  ledcSetup(CH_A, PWM_FREQ, PWM_BITS);
  ledcSetup(CH_B, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PIN_PWMA, CH_A);
  ledcAttachPin(PIN_PWMB, CH_B);

  digitalWrite(PIN_AIN1, LOW);
  digitalWrite(PIN_AIN2, LOW);
  digitalWrite(PIN_BIN1, LOW);
  digitalWrite(PIN_BIN2, LOW);
  ledcWrite(CH_A, 0);
  ledcWrite(CH_B, 0);
}

static inline void set_motor_A(float u) {
  u = clampf(u, -1.0f, 1.0f);
  int pwm = static_cast<int>(fabsf(u) * ((1 << PWM_BITS) - 1));

  if (u > 0.001f) {
    digitalWrite(PIN_AIN1, HIGH);
    digitalWrite(PIN_AIN2, LOW);
  } else if (u < -0.001f) {
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, HIGH);
  } else {
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, LOW);
    pwm = 0;
  }
  ledcWrite(CH_A, pwm);
}

static inline void set_motor_B(float u) {
  u = clampf(u, -1.0f, 1.0f);
  int pwm = (int)(fabsf(u) * ((1 << PWM_BITS) - 1));

  if (u > 0.001f) {
    digitalWrite(PIN_BIN1, HIGH);
    digitalWrite(PIN_BIN2, LOW);
  } else if (u < -0.001f) {
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, HIGH);
  } else {
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, LOW);
    pwm = 0;
  }
  ledcWrite(CH_B, pwm);
}

static inline void drive_from_twist(float v, float w) {
  v = clampf(v / MAX_LIN, -1.0f, 1.0f);
  w = clampf(w / MAX_ANG, -1.0f, 1.0f);

  // Inversion de w pour corriger le sens de rotation
  // Augmentation de l'effet de w avec MIX_L
  float left  = v + MIX_L * w;
  float right = v - MIX_L * w;

  float m = fmaxf(fabsf(left), fabsf(right));
  if (m > 1.0f) { left /= m; right /= m; }

  set_motor_A(left);   // gauche
  set_motor_B(right);  // droite
}

#endif //MICRO_ROS_ROVER_MOTOR_DRIVER_H