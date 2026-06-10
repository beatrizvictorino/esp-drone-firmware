#include <string.h>

#include "power_distribution.h"

#include <string.h>
#include "log.h"
#include "param.h"
#include "num.h"
#include "platform.h"
#include "motors.h"
#define DEBUG_MODULE "PWR_DIST"
#include "debug_cf.h"

static bool motorSetEnable = false;

// 1. add o m5 na estrutura de potência principal
static struct {
  uint32_t m1;
  uint32_t m2;
  uint32_t m3;
  uint32_t m4;
  uint32_t m5; // add
} motorPower;

// 2. add o m5 na estrutura de potência de teste (manual)
static struct {
  uint16_t m1;
  uint16_t m2;
  uint16_t m3;
  uint16_t m4;
  uint16_t m5; // add
} motorPowerSet;

#ifndef DEFAULT_IDLE_THRUST
#define DEFAULT_IDLE_THRUST 0
#endif

static uint32_t idleThrust = DEFAULT_IDLE_THRUST;

void powerDistributionInit(void)
{
  motorsInit(platformConfigGetMotorMapping());
}

bool powerDistributionTest(void)
{
  bool pass = true;

  pass &= motorsTest();

  return pass;
}

#define limitThrust(VAL) limitUint16(VAL)

void powerStop()
{
  motorsSetRatio(MOTOR_M1, 0);
  motorsSetRatio(MOTOR_M2, 0);
  motorsSetRatio(MOTOR_M3, 0);
  motorsSetRatio(MOTOR_M4, 0);
  motorsSetRatio(MOTOR_M5, 0); // add (parar se houver emergência)
} // <-- A CHAVE QUE FALTAVA FOI ADICIONADA AQUI!

void powerDistribution(const control_t *control)
{
  // 3.  MATEMÁTICA DO VOO 
  // O Motor 5 (Central) assume o empuxo principal para levantar o drone
  motorPower.m5 = limitThrust(control->thrust);
  
  // Os motores 1 a 4 recebem uma fração do empuxo (ex: dividimos por 5, o que dá 20%) 
  // Eles precisam dessa base de giro para não desligarem enquanto fazem a estabilização
  uint32_t base_thrust_m1_m4 = control->thrust / 5; 

  #ifdef QUAD_FORMATION_X
    int16_t r = control->roll / 2.0f;
    int16_t p = control->pitch / 2.0f;
    motorPower.m1 = limitThrust(base_thrust_m1_m4 - r + p + control->yaw);
    motorPower.m2 = limitThrust(base_thrust_m1_m4 - r - p - control->yaw);
    motorPower.m3 =  limitThrust(base_thrust_m1_m4 + r - p + control->yaw);
    motorPower.m4 =  limitThrust(base_thrust_m1_m4 + r + p - control->yaw);
  #else // QUAD_FORMATION_NORMAL
    motorPower.m1 = limitThrust(base_thrust_m1_m4 + control->pitch + control->yaw);
    motorPower.m2 = limitThrust(base_thrust_m1_m4 - control->roll - control->yaw);
    motorPower.m3 =  limitThrust(base_thrust_m1_m4 - control->pitch + control->yaw);
    motorPower.m4 =  limitThrust(base_thrust_m1_m4 + control->roll - control->yaw);
  #endif

  // Modo de Teste Manual
  if (motorSetEnable)
  {
    motorsSetRatio(MOTOR_M1, motorPowerSet.m1);
    motorsSetRatio(MOTOR_M2, motorPowerSet.m2);
    motorsSetRatio(MOTOR_M3, motorPowerSet.m3);
    motorsSetRatio(MOTOR_M4, motorPowerSet.m4);
    motorsSetRatio(MOTOR_M5, motorPowerSet.m5); // add - controle manual do motor 5
  }
  // Modo de Voo Normal
  else
  {
    if (motorPower.m1 < idleThrust) {
      motorPower.m1 = idleThrust;
    }
    if (motorPower.m2 < idleThrust) {
      motorPower.m2 = idleThrust;
    }
    if (motorPower.m3 < idleThrust) {
      motorPower.m3 = idleThrust;
    }
    if (motorPower.m4 < idleThrust) {
      motorPower.m4 = idleThrust;
    }
    if (motorPower.m5 < idleThrust) { // add rotação mínima pro motor central
      motorPower.m5 = idleThrust;
    }

    // Envia a velocidade calculada para os motores físicos
    motorsSetRatio(MOTOR_M1, motorPower.m1);
    motorsSetRatio(MOTOR_M2, motorPower.m2);
    motorsSetRatio(MOTOR_M3, motorPower.m3);
    motorsSetRatio(MOTOR_M4, motorPower.m4);
    motorsSetRatio(MOTOR_M5, motorPower.m5); // add
  }
}

// 4. parâmetros e logs: add o m5 para conseguirmos ver a telemetria dele no pc
PARAM_GROUP_START(motorPowerSet)
PARAM_ADD(PARAM_UINT8, enable, &motorSetEnable)
PARAM_ADD(PARAM_UINT16, m1, &motorPowerSet.m1)
PARAM_ADD(PARAM_UINT16, m2, &motorPowerSet.m2)
PARAM_ADD(PARAM_UINT16, m3, &motorPowerSet.m3)
PARAM_ADD(PARAM_UINT16, m4, &motorPowerSet.m4)
PARAM_ADD(PARAM_UINT16, m5, &motorPowerSet.m5) // add - controle manual do motor 5
PARAM_GROUP_STOP(motorPowerSet)

PARAM_GROUP_START(powerDist)
PARAM_ADD(PARAM_UINT32, idleThrust, &idleThrust)
PARAM_GROUP_STOP(powerDist)

LOG_GROUP_START(motor)
LOG_ADD(LOG_UINT32, m1, &motorPower.m1)
LOG_ADD(LOG_UINT32, m2, &motorPower.m2)
LOG_ADD(LOG_UINT32, m3, &motorPower.m3)
LOG_ADD(LOG_UINT32, m4, &motorPower.m4)
LOG_ADD(LOG_UINT32, m5, &motorPower.m5) // add - log do motor 5
LOG_GROUP_STOP(motor)