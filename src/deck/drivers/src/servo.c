/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie control firmware
 *
 * Copyright (C) 2011-2024 Bitcraze AB
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, in version 3.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 *
 * servo.c - Servo driver
 *
 * Using contributions from: Eric Ewing, Will Wu
 */
#define DEBUG_MODULE "SERVO"

#include <stdbool.h>

/* ST includes */
#include "stm32fxxx.h"

//FreeRTOS includes
#include "FreeRTOS.h"
#include "task.h"
#include "debug.h"
#include <string.h>
#include <inttypes.h>
#include "motors.h"
#include "param.h"
#include "log.h"
#include "deck.h"

static uint16_t servo_MIN_us = 125;
static uint16_t servo_MAX_us = 250;

#include "servo.h"

// #define DEBUG_SERVO

static bool isInit = false;

const MotorPerifDef* servoMap;
extern const MotorPerifDef* servoMapIO1;
extern const MotorPerifDef* servoMapIO2;
extern const MotorPerifDef* servoMapIO3;
extern const MotorPerifDef* servoMapRX2;
extern const MotorPerifDef* servoMapTX2;
extern const MotorPerifDef* servoMapMOSI;

/* Private functions */
static uint16_t motorsBLConv16ToBits(uint16_t bits)
{
  return (SERVO_BL_PWM_CNT_FOR_HIGH + ((bits * SERVO_BL_PWM_CNT_FOR_HIGH) / 0xFFFF));
}

/* Public functions */
static uint16_t servo_idle = 0; // No Signal to motor in idle
static uint16_t s_servo_angle;
static uint16_t servo_range = 65535; // Max Motor PWM value
static uint8_t servo_signal_mode = 0;        // 0: PWM, 1: DSHOT
static uint8_t servo_signal_mode_active = 0; // Effective mode after capability checks
static bool dshotFallbackWarned = false;

#define SERVO_SIGNAL_MODE_PWM   0
#define SERVO_SIGNAL_MODE_DSHOT 1

static void servoSignalModeApply(void)
{
  if (servo_signal_mode == SERVO_SIGNAL_MODE_DSHOT) {
#ifdef CONFIG_MOTORS_ESC_PROTOCOL_DSHOT
    servo_signal_mode_active = SERVO_SIGNAL_MODE_DSHOT;
#else
    servo_signal_mode_active = SERVO_SIGNAL_MODE_PWM;
    DEBUG_PRINT("DSHOT selected in param but DSHOT build option is disabled, using PWM\n");
#endif
  } else {
    servo_signal_mode_active = SERVO_SIGNAL_MODE_PWM;
  }
}

static void servoSetAnglePwm(uint16_t ratio)
{
  // Guard the only dereference of servoMap in this driver. servoMap is NULL
  // until servoMapInit() runs, and servoMapInit() only runs if this deck is
  // actually loaded -- which, because servo_deck has .vid/.pid = 0x00 and so
  // cannot be enumerated over 1-wire, happens *only* via CONFIG_DECK_FORCE.
  // Clearing that string while leaving CONFIG_DECK_SERVO=y therefore compiles
  // the stabilizer's call sites in (they are gated on the config symbol, not
  // on runtime init) with no initialised servoMap behind them.
  //
  // That is not a benign NULL deref on this part. Address 0x00000000 is
  // aliased to main flash on the STM32F405, so loading servoMap->setCompare
  // returns a word of the vector table (~offset 0x4C) instead of faulting.
  // Every vector in that region is a weak alias to Default_Handler, which is
  // "b Infinite_Loop" -- so this line became a call into an infinite loop from
  // the stabilizer task at priority 5, starving the syslink task at priority 3
  // until its 8-deep RX queue overflowed and tripped ASSERT(0) in
  // uart_syslink.c. The console then blamed the syslink queue, four priority
  // levels away from the actual cause, and the assert record failed the next
  // boot's self test, so the failure regenerated on every power cycle.
  //
  // Guarding here rather than in the three public entry points is deliberate:
  // this is the single point of dereference, so it also covers
  // servoSetAngleDshot()'s fallback and any future caller. Guarding on
  // servoMap rather than isInit is also deliberate -- servoInit() emits the
  // first idle pulse at servoSetAngle() *before* setting isInit, and an isInit
  // guard would silently swallow it. A BLHeli_S ESC waits for that pulse to
  // arm, so suppressing it would trade a crash for a motor that never starts.
  if (!servoMap) {
    return;
  }

  servoMap->setCompare(servoMap->tim, motorsBLConv16ToBits(ratio));
}

static void servoSetAngleDshot(uint16_t ratio)
{
  (void)ratio;
  // Placeholder: full DSHOT generation/telemetry RX will be added next.
  if (!dshotFallbackWarned) {
    DEBUG_PRINT("DSHOT mode selected, using PWM fallback until DSHOT backend is implemented\n");
    dshotFallbackWarned = true;
  }
  servoSetAnglePwm(ratio);
}

void servoMapInit(const MotorPerifDef* servoMapSelect)
{
  servoMap = servoMapSelect;

  GPIO_InitTypeDef GPIO_InitStructure;
  TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;
  TIM_OCInitTypeDef  TIM_OCInitStructure;

  //clock the servo pin and the timers
  RCC_AHB1PeriphClockCmd(servoMap->gpioPerif, ENABLE);
  RCC_APB1PeriphClockCmd(servoMap->timPerif, ENABLE);

  //configure gpio for timer out
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_NOPULL;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
  GPIO_InitStructure.GPIO_Pin = servoMap->gpioPin;
  GPIO_Init(servoMap->gpioPort, &GPIO_InitStructure);

  //map timer to alternate function
  GPIO_PinAFConfig(servoMap->gpioPort, servoMap->gpioPinSource, servoMap->gpioAF);

  //Timer configuration
  TIM_TimeBaseStructure.TIM_Period = SERVO_BL_PWM_PERIOD;
  TIM_TimeBaseStructure.TIM_Prescaler = SERVO_BL_PWM_PRESCALE;
  TIM_TimeBaseStructure.TIM_ClockDivision = 0;
  TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
  TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;
  TIM_TimeBaseInit(servoMap->tim, &TIM_TimeBaseStructure);

  // PWM channels configuration
  TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
  TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
  TIM_OCInitStructure.TIM_Pulse = 0;
  TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
  TIM_OCInitStructure.TIM_OCIdleState = TIM_OCIdleState_Set;

  // Configure OC1
  servoMap->ocInit(servoMap->tim, &TIM_OCInitStructure);
  servoMap->preloadConfig(servoMap->tim, TIM_OCPreload_Enable);


  //Enable the timer PWM outputs
  TIM_CtrlPWMOutputs(servoMap->tim, ENABLE);
  servoMap->setCompare(servoMap->tim, 0x00);

  //Enable the timer
  TIM_Cmd(servoMap->tim, ENABLE);

 // Calculate tick duration in seconds
    double tickDuration = 1.0 / (TIM_CLOCK_HZ / (servoMap->timPrescaler + 1));
    
    // Convert timPeriod to milliseconds
    double timPeriod_ms = servoMap->timPeriod * tickDuration * 1000;

    // Print the converted period in milliseconds
    DEBUG_PRINT("SERVO: Timer=%lu, Period=%.2f ms, Prescaler=%lu\n",  
                (unsigned long)servoMap->tim, 
                timPeriod_ms, 
                (unsigned long)servoMap->timPrescaler);



}

void servoInit()
{
  if (isInit){
    return;
  }

  #ifdef CONFIG_DECK_SERVO_USE_IO1
    servoMapInit(servoMapIO1);
    DEBUG_PRINT("Init on IO1 [OK]\n");
  #elif CONFIG_DECK_SERVO_USE_IO2
    servoMapInit(servoMapIO2);
    DEBUG_PRINT("Init on IO2 [OK]\n");
  #elif CONFIG_DECK_SERVO_USE_IO3
    servoMapInit(servoMapIO3);
    DEBUG_PRINT("Init on IO3 [OK]\n");
  #elif CONFIG_DECK_SERVO_USE_RX2
    servoMapInit(servoMapRX2);
    DEBUG_PRINT("Init on RX2 [OK]\n"); // not working on Bolt 1.1...
  #elif CONFIG_DECK_SERVO_USE_MOSI
    servoMapInit(servoMapMOSI);
    DEBUG_PRINT("Init on MOSI [OK]\n");
  #elif CONFIG_DECK_SERVO_USE_TX2
    servoMapInit(servoMapTX2);
    DEBUG_PRINT("Init on TX2 [OK]\n"); // not working on Bolt 1.1...
  #else
    isInit = false;
    DEBUG_PRINT("Failed to configure servo pin!\n");
    return;
  #endif
  
  servoSignalModeApply();
  servoSetAngle(saturateAngle(servo_idle));

  s_servo_angle = servo_idle;

  isInit = true;
}

bool servoTest(void)
{
  return isInit;
}

void servoSetAngle(uint16_t angle)
{
  // set CCR register
  // Duty% = CCR/ARR*100, so CCR = Duty%/100 * ARR

  //double pulse_length_us = (double)(angle) / servo_range * (servo_MAX_us - servo_MIN_us) + servo_MIN_us;
  //double pulse_length_s = pulse_length_us / 1000000;
  //const uint32_t ccr_val = (uint32_t)(pulse_length_s * SERVO_PWM_PERIOD * SERVO_PWM_FREQUENCY_HZ);
  uint16_t ratio = angle;
  if (servo_signal_mode_active == SERVO_SIGNAL_MODE_DSHOT) {
    servoSetAngleDshot(ratio);
  } else {
    servoSetAnglePwm(ratio);
  }
  
  // Keep this behind DEBUG_SERVO. servoSetAngle() is reachable from the
  // servo.servoAngle PARAM CALLBACK, so with the guard commented out every param
  // write emitted a console line back over the radio. The ground station writes
  // that param to drive the propulsion ESC, so the print rate tracks the throttle
  // update rate -- tens to hundreds of lines per second, each one a CRTP console
  // packet competing with telemetry on the same link. That is what produced the
  // "WARNING: LOG packets drop detected" storm. The two hot paths that update the
  // servo every control cycle (servoSetAngleFast, servoFailsafeIdle) already
  // avoid printing for exactly this reason; this one was the hole left open.
  #ifdef DEBUG_SERVO
    DEBUG_PRINT("Set Ratio: %u /65535 \n", angle);
  #endif
}

uint16_t saturateAngle(uint16_t angle)
{
  if (angle > servo_range) {
    return servo_range;
  }
  else if (angle < 0) {
    return 0;
  }
  else {
    return angle;
  }

}

void servoFailsafeIdle(void)
{
  // Drive the propulsion ESC/servo to its idle (off) value and reset the last
  // commanded angle, so a dropped radio link cannot leave the motor spinning.
  // Called from the stabilizer loop while the link is down, so unlike
  // servoSetAngle() it deliberately avoids DEBUG_PRINT.
  const uint16_t idle = saturateAngle(servo_idle);
  s_servo_angle = servo_idle;
  if (servo_signal_mode_active == SERVO_SIGNAL_MODE_DSHOT) {
    servoSetAngleDshot(idle);
  } else {
    servoSetAnglePwm(idle);
  }
}

void servoSetAngleFast(uint16_t angle)
{
  // Print-free servo update for the manual fast-override path, which drives the
  // propulsion ESC directly from the stabilizer loop (up to 1 kHz). Unlike
  // servoSetAngle() this never calls DEBUG_PRINT, so it will not flood the debug
  // console or stall the control loop. Keeps s_servo_angle in sync so a later
  // param read / failsafe sees the last commanded value.
  const uint16_t ratio = saturateAngle(angle);
  s_servo_angle = ratio;
  if (servo_signal_mode_active == SERVO_SIGNAL_MODE_DSHOT) {
    servoSetAngleDshot(ratio);
  } else {
    servoSetAnglePwm(ratio);
  }
}

void servoAngleCallBack(void)
{
  servoSetAngle(saturateAngle(s_servo_angle));
}

void servoSignalModeCallBack(void)
{
  servoSignalModeApply();
  servoSetAngle(saturateAngle(s_servo_angle));
}

static const DeckDriver servo_deck = {
  .vid = 0x00,
  .pid = 0x00,
  .name = "bcServo",

  #ifdef CONFIG_DECK_SERVO_USE_IO1
    .usedPeriph = DECK_USING_TIMER4,
    .usedGpio = DECK_USING_IO_1,
  #elif CONFIG_DECK_SERVO_USE_IO2
    .usedPeriph = DECK_USING_TIMER3,
    .usedGpio = DECK_USING_IO_2,
  #elif CONFIG_DECK_SERVO_USE_IO3
    .usedPeriph = DECK_USING_TIMER3,
    .usedGpio = DECK_USING_IO_3,
  #elif CONFIG_DECK_SERVO_USE_RX2
    .usedPeriph = DECK_USING_TIMER5,
    .usedGpio = DECK_USING_PA3,
  #elif CONFIG_DECK_SERVO_USE_MOSI
    .usedPeriph = DECK_USING_TIMER14,
    .usedGpio = DECK_USING_PA7,
  #elif CONFIG_DECK_SERVO_USE_TX2
    .usedPeriph = DECK_USING_TIMER5,
    .usedGpio = DECK_USING_PA2,
  #else
    .usedPeriph = 0,
    .usedGpio = 0,
  #endif
  
  .init = servoInit,
  .test = servoTest,
};

DECK_DRIVER(servo_deck);

PARAM_GROUP_START(deck)

PARAM_ADD_CORE(PARAM_UINT8 | PARAM_RONLY, bcServo, &isInit)
PARAM_GROUP_STOP(deck)

/**
 * "Servo" deck parameters
 */
PARAM_GROUP_START(servo)

/**
 * @brief PWM pulse width for minimal servo position (in microseconds)
 */
PARAM_ADD(PARAM_UINT16 | PARAM_PERSISTENT, servoMINus, &servo_MIN_us)
/**
 * @brief PWM pulse width for maximal servo position (in microseconds)
 */
PARAM_ADD(PARAM_UINT16 | PARAM_PERSISTENT, servoMAXus, &servo_MAX_us)
/**
 * @brief Servo range, i.e. angle between the min and max positions (in degrees)
 */
PARAM_ADD(PARAM_UINT16 | PARAM_PERSISTENT, servoRange, &servo_range)
/**
 * @brief Servo idle (startup) angular position (in degrees, min = 0, max = servoRange)
 */
PARAM_ADD(PARAM_UINT16 | PARAM_PERSISTENT, servoIdle, &servo_idle)
/**
 * @brief Servo angular position (in degrees, min = 0, max = servoRange)
 */
PARAM_ADD_WITH_CALLBACK(PARAM_UINT16 , servoAngle, &s_servo_angle, &servoAngleCallBack)
/**
 * @brief Signal mode: 0 = PWM, 1 = DSHOT (falls back to PWM if unavailable)
 */
PARAM_ADD_WITH_CALLBACK(PARAM_UINT8 | PARAM_PERSISTENT, signalMode, &servo_signal_mode, &servoSignalModeCallBack)
/**
 * @brief Active signal mode after runtime/build checks: 0 = PWM, 1 = DSHOT
 */
PARAM_ADD(PARAM_UINT8 | PARAM_RONLY, signalModeActive, &servo_signal_mode_active)

PARAM_GROUP_STOP(servo)

/**
 * "Servo" deck telemetry
 */
LOG_GROUP_START(servo)

/**
 * @brief Angle last applied to the propulsion output, 0..65535
 *
 * This exists so the ground station can log what the DECK did rather than what
 * the host asked for. servo_cmd in the host's Motor.csv is the host's own
 * last_servo_value, so it can never disagree with the command and can never
 * reveal a stalled param queue, a dropped write or a failsafe idle. This one
 * can: it is written by the param framework before servoAngleCallBack runs, by
 * servoSetAngleFast() on the streamed override path, and by
 * servoFailsafeIdle() when the link drops -- i.e. every route that reaches the
 * timer. Comparing the two traces on one time axis turns "the motor lags the
 * throttle" into a measurement of WHERE the lag is: host-side queueing if
 * servo.angle trails servo_cmd, ESC/motor if they agree and the RPM still
 * lags.
 *
 * Note this is the commanded ratio, not the CCR actually in the timer; the
 * conversion (motorsBLConv16ToBits) quantises to 3231 steps. That matters for
 * a resolution argument but not for a latency one.
 */
LOG_ADD(LOG_UINT16, angle, &s_servo_angle)

LOG_GROUP_STOP(servo)
