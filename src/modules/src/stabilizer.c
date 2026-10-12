/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie Firmware
 *
 * Copyright (C) 2011-2022 Bitcraze AB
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
 *
 */
#define DEBUG_MODULE "STAB"

#include <math.h>

#include "FreeRTOS.h"
#include "task.h"

#include "system.h"
#include "log.h"
#include "param.h"
#include "debug.h"
#include "motors.h"
#include "pm.h"
#include "platform.h"

#include "stabilizer.h"

#include "sensors.h"
#include "commander.h"
#include "crtp.h"
#include "crtp_commander.h"
#include "crtp_commander_high_level.h"
#include "crtp_localization_service.h"
#ifdef CONFIG_DECK_SERVO
#include "servo.h"
#endif
#include "controller.h"
#include "power_distribution.h"
#include "collision_avoidance.h"
#include "health.h"
#include "supervisor.h"

#include "filter.h"

#include "estimator.h"
#include "usddeck.h"
#include "quatcompress.h"
#include "statsCnt.h"
#include "static_mem.h"
#include "rateSupervisor.h"
#include "inttypes.h"
static bool isInit;

static uint32_t inToOutLatency;

int testVar;

// Fixed-wing servo output direction (+1 normal, -1 reversed)
static int8_t servoRollSign = -1;
static int8_t servoPitchSign = -1;
static int8_t servoYawSign = 1;

// State variables for the stabilizer
static setpoint_t setpoint;
static sensorData_t sensorData;
static state_t state;
static control_t control;

static motors_thrust_uncapped_t motorThrustUncapped;
static motors_thrust_uncapped_t motorThrustBatCompUncapped;
static motors_thrust_pwm_t motorPwm;

// Actuator output low-pass filter (helps reduce high-frequency servo oscillations)
static uint8_t actuatorLpfEnable = 0;              // 0=off, 1=on
static float actuatorLpfCutoffHz = 25.0f;          // Hz
static lpf2pData actuatorLpf[STABILIZER_NR_OF_MOTORS];
static bool actuatorLpfInitialized = false;
static bool actuatorLpfNeedsReset = true;

// Per-surface trim parameters: servo center each control surface actuates around
static uint16_t trimRoll  = 32767;
static uint16_t trimPitch = 32767;
static uint16_t trimYaw   = 32767;

// Fixed-wing servo mixer map: which control surface each motor channel (M1-M4)
// drives. 0 = unused (held at hardware center), 1 = roll/aileron,
// 2 = pitch/elevator, 3 = yaw/rudder, 4 = propulsion throttle. Defaults
// reproduce the legacy hardcoded mixer (M1/M4 = ailerons, M2 = elevator,
// M3 = rudder) -- no channel is propulsion unless the pilot assigns one, so
// this change is inert on an unconfigured deck.
//
// Code 4 exists because the four M* JST connectors already emit textbook
// standard PWM (1.000-2.000 ms at 50.0 Hz, push-pull, non-inverted -- see
// MOTORS_BL_* in motors.h), while the servo-deck pin that carries propulsion
// today is OneShot125 (125-250 us at 2 kHz). An ESC that wants standard PWM
// therefore needs no retiming at all, just a different connector. Which
// connector is a runtime param, not a build option, so the throttle can be
// moved between JSTs without a reflash.
#define SURFACE_PROPULSION 4
static uint8_t surfM1 = 1;
static uint8_t surfM2 = 2;
static uint8_t surfM3 = 3;
static uint8_t surfM4 = 1;

// Per-channel command invert (0 = normal, 1 = reversed), applied on top of the
// per-surface base direction (servo{Roll,Pitch,Yaw}Sign). Defaults reproduce
// the legacy mixer: M3 (rudder) and M4 (opposing aileron) were reversed.
static uint8_t invM1 = 0;
static uint8_t invM2 = 0;
static uint8_t invM3 = 1;
static uint8_t invM4 = 1;

// Manual fast-override (streamed raw motor/servo command on the setpoint channel).
// If no manual packet arrives within manualOverrideTimeoutMs the stabilizer
// reverts to the normal controller output and cuts propulsion, so a lost link or
// closed GUI can never latch the motors on. manualOverrideActive is a read-only
// log flag: 1 while a fresh manual command is driving the outputs.
static uint16_t manualOverrideTimeoutMs = 500;
static uint8_t manualOverrideActive = 0;

// Streamed propulsion throttle in NORMAL flight (metaPropulsionSet meta-command
// on generic-setpoint channel 1). Same freshness contract as the manual
// override, but it drives ONLY the ESC and never the surfaces. The timeout is
// shorter than the override's 500 ms because this one is the propulsion stream
// in ordinary flight: if the host stops talking, a spinning prop should stop
// sooner than a servo needs to be released. propulsionStreamActive is a
// read-only log flag, and doubles as the latch that decides whether a stale
// stream should cut propulsion -- see controlMotors().
static uint16_t propulsionTimeoutMs = 250;
static uint8_t propulsionStreamActive = 0;

// Throttle value a SURFACE_PROPULSION channel holds when nothing is streaming:
// at boot, between sessions, and the instant a stream goes stale. 0 maps to the
// minimum pulse the M* timers produce (1.000 ms), which a standard-PWM ESC reads
// as closed throttle.
//
// This is a parameter of the stabilizer rather than a reuse of the deck's
// servo.servoIdle for two reasons. The deck param describes the deck pin and is
// compiled out with CONFIG_DECK_SERVO, which would silently take the idle with
// it; and an ESC on an M* connector may well want a different closed-throttle
// value than whatever the deck pin was calibrated to.
//
// It matters more than an idle value normally would because there is no arming
// gate anywhere in this path -- motorsSetRatio() converts and writes whatever it
// is handed, and the stabilizer's gate is literally `if (true)`. Nothing
// downstream will refuse a throttle, so "off unless commanded" has to be
// structural here.
static uint16_t propIdle = 0;

// For scratch storage - never logged or passed to other subsystems.
static setpoint_t tempSetpoint;

static StateEstimatorType estimatorType;
static ControllerType controllerType;

static STATS_CNT_RATE_DEFINE(stabilizerRate, 500);
static rateSupervisor_t rateSupervisorContext;
static bool rateWarningDisplayed = false;
SemaphoreHandle_t xRateSupervisorSemaphore;

static struct {
  // position - mm
  int16_t x;
  int16_t y;
  int16_t z;
  // velocity - mm / sec
  int16_t vx;
  int16_t vy;
  int16_t vz;
  // acceleration - mm / sec^2
  int16_t ax;
  int16_t ay;
  int16_t az;
  // compressed quaternion, see quatcompress.h
  int32_t quat;
  // angular velocity - milliradians / sec
  int16_t rateRoll;
  int16_t ratePitch;
  int16_t rateYaw;
} stateCompressed;

static struct {
  // position - mm
  int16_t x;
  int16_t y;
  int16_t z;
  // velocity - mm / sec
  int16_t vx;
  int16_t vy;
  int16_t vz;
  // acceleration - mm / sec^2
  int16_t ax;
  int16_t ay;
  int16_t az;
} setpointCompressed;

STATIC_MEM_TASK_ALLOC(stabilizerTask, STABILIZER_TASK_STACKSIZE);
STATIC_MEM_TASK_ALLOC(rateSupervisorTask, RATE_SUPERVISOR_TASK_STACKSIZE);

static void stabilizerTask(void* param);
static void rateSupervisorTask(void* param);

static void calcSensorToOutputLatency(const sensorData_t *sensorData)
{
  uint64_t outTimestamp = usecTimestamp();
  inToOutLatency = outTimestamp - sensorData->interruptTimestamp;
}

static void compressState()
{
  stateCompressed.x = state.position.x * 1000.0f;
  stateCompressed.y = state.position.y * 1000.0f;
  stateCompressed.z = state.position.z * 1000.0f;

  stateCompressed.vx = state.velocity.x * 1000.0f;
  stateCompressed.vy = state.velocity.y * 1000.0f;
  stateCompressed.vz = state.velocity.z * 1000.0f;

  stateCompressed.ax = state.acc.x * 9.81f * 1000.0f;
  stateCompressed.ay = state.acc.y * 9.81f * 1000.0f;
  stateCompressed.az = (state.acc.z + 1) * 9.81f * 1000.0f;

  float const q[4] = {
    state.attitudeQuaternion.x,
    state.attitudeQuaternion.y,
    state.attitudeQuaternion.z,
    state.attitudeQuaternion.w};
  stateCompressed.quat = quatcompress(q);

  float const deg2millirad = ((float)M_PI * 1000.0f) / 180.0f;
  stateCompressed.rateRoll = sensorData.gyro.x * deg2millirad;
  stateCompressed.ratePitch = -sensorData.gyro.y * deg2millirad;
  stateCompressed.rateYaw = sensorData.gyro.z * deg2millirad;
}

static void compressSetpoint()
{
  setpointCompressed.x = setpoint.position.x * 1000.0f;
  setpointCompressed.y = setpoint.position.y * 1000.0f;
  setpointCompressed.z = setpoint.position.z * 1000.0f;

  setpointCompressed.vx = setpoint.velocity.x * 1000.0f;
  setpointCompressed.vy = setpoint.velocity.y * 1000.0f;
  setpointCompressed.vz = setpoint.velocity.z * 1000.0f;

  setpointCompressed.ax = setpoint.acceleration.x * 1000.0f;
  setpointCompressed.ay = setpoint.acceleration.y * 1000.0f;
  setpointCompressed.az = setpoint.acceleration.z * 1000.0f;
}

void stabilizerInit(StateEstimatorType estimator)
{
  if(isInit)
    return;

  sensorsInit();
  stateEstimatorInit(estimator);
  controllerInit(ControllerTypeAutoSelect);
  powerDistributionInit();
  motorsInit(platformConfigGetMotorMapping());
  collisionAvoidanceInit();
  estimatorType = stateEstimatorGetType();
  controllerType = controllerGetType();

  STATIC_MEM_TASK_CREATE(stabilizerTask, stabilizerTask, STABILIZER_TASK_NAME, NULL, STABILIZER_TASK_PRI);

  isInit = true;
}

bool stabilizerTest(void)
{
  bool pass = true;

  pass &= sensorsTest();
  pass &= stateEstimatorTest();
  pass &= controllerTest();
  pass &= powerDistributionTest();
  
  pass &= motorsTest();
  pass &= collisionAvoidanceTest();

  return pass;
}

static void batteryCompensation(const motors_thrust_uncapped_t* motorThrustUncapped, motors_thrust_uncapped_t* motorThrustBatCompUncapped)
{
  float supplyVoltage = pmGetBatteryVoltage();

  for (int motor = 0; motor < STABILIZER_NR_OF_MOTORS; motor++)
  {
    motorThrustBatCompUncapped->list[motor] = motorsCompensateBatteryVoltage(motor, motorThrustUncapped->list[motor], supplyVoltage);
  }
}

static void setMotorRatios(const motors_thrust_pwm_t* motorPwm)
{
  uint16_t m[STABILIZER_NR_OF_MOTORS] = {
    motorPwm->motors.m1,
    motorPwm->motors.m2,
    motorPwm->motors.m3,
    motorPwm->motors.m4,
  };

  if (actuatorLpfEnable && actuatorLpfCutoffHz > 0.0f) {
    if (!actuatorLpfInitialized) {
      for (int i = 0; i < STABILIZER_NR_OF_MOTORS; i++) {
        lpf2pInit(&actuatorLpf[i], 1000.0f, actuatorLpfCutoffHz);
      }
      actuatorLpfInitialized = true;
      actuatorLpfNeedsReset = true;
    }

    for (int i = 0; i < STABILIZER_NR_OF_MOTORS; i++) {
      const float in = (float)m[i];
      float out = actuatorLpfNeedsReset ? lpf2pReset(&actuatorLpf[i], in) : lpf2pApply(&actuatorLpf[i], in);
      if (out < 0.0f) {
        out = 0.0f;
      } else if (out > (float)UINT16_MAX) {
        out = (float)UINT16_MAX;
      }
      m[i] = (uint16_t)out;
    }
    actuatorLpfNeedsReset = false;
  } else {
    actuatorLpfInitialized = false;
    actuatorLpfNeedsReset = true;
  }

  motorsSetRatio(MOTOR_M1, m[0]);
  motorsSetRatio(MOTOR_M2, m[1]);
  motorsSetRatio(MOTOR_M3, m[2]);
  motorsSetRatio(MOTOR_M4, m[3]);
}

static void updateStateEstimatorAndControllerTypes() {
  if (stateEstimatorGetType() != estimatorType) {
    stateEstimatorSwitchTo(estimatorType);
    estimatorType = stateEstimatorGetType();
  }

  if (controllerGetType() != controllerType) {
    controllerInit(controllerType);
    controllerType = controllerGetType();
  }
}

static void logCapWarning(const bool isCapped) {
  #ifdef CONFIG_LOG_MOTOR_CAP_WARNING
  static uint32_t nextReportTick = 0;

  if (isCapped) {
    uint32_t now = xTaskGetTickCount();
    if (now > nextReportTick) {
      DEBUG_PRINT("Warning: motor thrust saturated\n");
      nextReportTick = now + M2T(3000);
    }
  }
  #endif
}

static int32_t toServoPwm(const int16_t axisCmd, const int8_t axisSign, const uint16_t trim)
{
  // Map signed controller output around this surface's trim value
  const int32_t signedCmd = (axisSign < 0) ? -(int32_t)axisCmd : (int32_t)axisCmd;
  int32_t pwm = (int32_t)trim + signedCmd;

  if (pwm < 0) {
    pwm = 0;
  } else if (pwm > UINT16_MAX) {
    pwm = UINT16_MAX;
  }

  return pwm;
}

// Resolve one motor channel's servo PWM from its assigned control surface and
// optional per-channel invert. Surface codes match fwSurfMap.* params:
//   0 = unused, 1 = roll/aileron, 2 = pitch/elevator, 3 = yaw/rudder,
//   4 = propulsion throttle.
static int32_t channelServoPwm(const control_t* control, const uint8_t surface, const uint8_t invert)
{
  int16_t axisCmd;
  int8_t axisSign;
  uint16_t trim;
  switch (surface) {
    case 1:  axisCmd = control->roll;  axisSign = servoRollSign;  trim = trimRoll;  break;
    case 2:  axisCmd = control->pitch; axisSign = servoPitchSign; trim = trimPitch; break;
    case 3:  axisCmd = control->yaw;   axisSign = servoYawSign;   trim = trimYaw;   break;
    case SURFACE_PROPULSION:
      // Throttle is not a surface: it has no trim to sit around, no sign to
      // reverse, and no controller axis feeding it. controlMotors() overwrites
      // this channel with the live throttle further down -- idle here is the
      // value that survives if nothing is streaming.
      //
      // Returning propIdle rather than falling through to the default below is
      // the whole safety argument for this case existing. The default is
      // UINT16_MAX/2, which on these timers is a 1.5 ms pulse: dead centre for
      // a servo, and roughly half throttle for an ESC. A throttle channel must
      // never be able to reach that line.
      return (int32_t)propIdle;
    default: return (int32_t)UINT16_MAX / 2;  // unused: hold at hardware center
  }
  if (invert) {
    axisSign = (int8_t)-axisSign;
  }
  return toServoPwm(axisCmd, axisSign, trim);
}

static void controlMotors(const control_t* control, int testVar) {
  powerDistribution(control, &motorThrustUncapped);
  batteryCompensation(&motorThrustUncapped, &motorThrustBatCompUncapped);
  const bool isCapped = powerDistributionCap(&motorThrustBatCompUncapped, &motorPwm);
  logCapWarning(isCapped);
  // Fixed-wing servo mixer: each channel drives its assigned surface (surfM*),
  // with an optional per-channel invert (invM*). See fwSurfMap.* params.
  motorPwm.motors.m1 = channelServoPwm(control, surfM1, invM1);
  motorPwm.motors.m2 = channelServoPwm(control, surfM2, invM2);
  motorPwm.motors.m3 = channelServoPwm(control, surfM3, invM3);
  motorPwm.motors.m4 = channelServoPwm(control, surfM4, invM4);

  // Manual fast-override: when the GUI is streaming raw motor/servo commands on
  // the setpoint channel, drive the four channels directly from them (bypassing
  // the controller mix) and command the propulsion ESC. Auto-expires on the
  // freshness timeout; on expiry we cut propulsion to idle immediately so the
  // motor never coasts on a stale command (the surfaces revert to the controller
  // output, which with a neutral setpoint damps the aircraft into a glide).
  uint16_t manM[4];
  uint16_t manServo;
  uint16_t propEsc;
  // The throttle this tick, for any channel mapped to SURFACE_PROPULSION.
  // Initialised to idle so that every path which does not explicitly set it --
  // including the stale-stream else branch below -- cuts the motor by default
  // rather than by remembering to.
  uint16_t propOut = propIdle;
  if (crtpCommanderManualMotorGet(manM, &manServo, M2T(manualOverrideTimeoutMs))) {
    motorPwm.motors.m1 = manM[0];
    motorPwm.motors.m2 = manM[1];
    motorPwm.motors.m3 = manM[2];
    motorPwm.motors.m4 = manM[3];
    propOut = manServo;
    manualOverrideActive = 1;
#ifdef CONFIG_DECK_SERVO
    servoSetAngleFast(manServo);
#endif
  } else if (crtpCommanderPropulsionGet(&propEsc, M2T(propulsionTimeoutMs))) {
    // Normal flight with a streamed throttle: drive the propulsion ESC from the
    // fire-and-forget meta-command at the full loop rate, and leave m1-m4 as the
    // controller mixed them. This is the fast route the surfaces always had and
    // the ESC did not -- the old path was a servo.servoAngle param write, which
    // is acked per update and put the motor behind the stick.
    //
    // Checked AFTER manual override on purpose: override is the more invasive
    // mode and owns every output while it is live, so a throttle stream left
    // running cannot contend with it for the ESC.
    propOut = propEsc;
    propulsionStreamActive = 1;
#ifdef CONFIG_DECK_SERVO
    servoSetAngleFast(propEsc);
#endif
  } else {
    // Cut propulsion only on the fresh->stale TRANSITION of whichever stream was
    // driving it. A host that never streams at all (throttle still on the
    // servo.servoAngle param path) leaves both latches clear, so this branch
    // does nothing and the param writes are not fought every tick.
    if (manualOverrideActive || propulsionStreamActive) {
#ifdef CONFIG_DECK_SERVO
      servoFailsafeIdle();  // stream went stale: cut propulsion immediately
#endif
    }
    manualOverrideActive = 0;
    propulsionStreamActive = 0;
  }

  // Route the throttle onto whichever M* JST the pilot assigned to it. Done
  // AFTER the override/stream branch on purpose: manual override writes raw
  // values into all four channels, and on a propulsion channel those raw values
  // are a surface command being applied to an ESC. Writing here means the
  // throttle channel always carries throttle, in every mode, and the only way
  // to command it is the throttle command.
  //
  // Not guarded by CONFIG_DECK_SERVO -- that is the point of the feature. An
  // M* connector needs no servo deck, so this path has to keep working with the
  // deck compiled out. With the deck present both outputs are driven and either
  // can be used; the one that is not wired is simply ignored.
  if (surfM1 == SURFACE_PROPULSION) { motorPwm.motors.m1 = propOut; }
  if (surfM2 == SURFACE_PROPULSION) { motorPwm.motors.m2 = propOut; }
  if (surfM3 == SURFACE_PROPULSION) { motorPwm.motors.m3 = propOut; }
  if (surfM4 == SURFACE_PROPULSION) { motorPwm.motors.m4 = propOut; }

  setMotorRatios(&motorPwm);
  if (testVar%1000 == 0) {
    //DEBUG_PRINT("Motor4 PWM: %.5d\n", motorPwm.motors.m4);
  }
}

void rateSupervisorTask(void *pvParameters) {
  while (1) {
    // Wait for the semaphore to be given by the stabilizerTask
    if (xSemaphoreTake(xRateSupervisorSemaphore, M2T(2000)) == pdTRUE) {
      // Validate the rate
      if (!rateSupervisorValidate(&rateSupervisorContext, xTaskGetTickCount())) {
        if (!rateWarningDisplayed) {
          DEBUG_PRINT("WARNING: stabilizer loop rate is off (%lu)\n", rateSupervisorLatestCount(&rateSupervisorContext));
          rateWarningDisplayed = true;
        }
      }
    } else {
      // Don't assert if sensors are suspended
      if (isSensorsSuspended() == false) {
        // Handle the case where the semaphore was not given within the timeout
        DEBUG_PRINT("ERROR: stabilizerTask is blocking\n");
        ASSERT(false); // For safety, assert if the stabilizer task is blocking to ensure motor shutdown
      }
    }
  }
}

/* The stabilizer loop runs at 1kHz. It is the
 * responsibility of the different functions to run slower by skipping call
 * (ie. returning without modifying the output structure).
 */
static void stabilizerTask(void* param)
{ testVar = 1;
  stabilizerStep_t stabilizerStep;
  uint32_t lastWakeTime;
  vTaskSetApplicationTaskTag(0, (void*)TASK_STABILIZER_ID_NBR);

  //Wait for the system to be fully started to start stabilization loop
  systemWaitStart();

  DEBUG_PRINT("Wait for sensor calibration...\n");

  // Wait for sensors to be calibrated
  lastWakeTime = xTaskGetTickCount();
  while(!sensorsAreCalibrated()) {
    vTaskDelayUntil(&lastWakeTime, F2T(RATE_MAIN_LOOP));
  }
  // Initialize stabilizerStep to something else than 0
  stabilizerStep = 1;

  systemWaitStart();
  DEBUG_PRINT("Starting stabilizer loop\n");
  rateSupervisorInit(&rateSupervisorContext, xTaskGetTickCount(), M2T(1000), 997, 1003, 1);
  xRateSupervisorSemaphore = xSemaphoreCreateBinary();
  STATIC_MEM_TASK_CREATE(rateSupervisorTask, rateSupervisorTask, RATE_SUPERVISOR_TASK_NAME, NULL, RATE_SUPERVISOR_TASK_PRI);

  while(1) {
    
    // The sensor should unlock at 1kHz
    sensorsWaitDataReady();

    // update sensorData struct (for logging variables)
    sensorsAcquire(&sensorData);

    if (healthShallWeRunTest()) {
      healthRunTests(&sensorData);
    } else {
      updateStateEstimatorAndControllerTypes();

      stateEstimator(&state, stabilizerStep);

      const bool areMotorsAllowedToRun = supervisorAreMotorsAllowedToRun();

      // Critical for safety, be careful if you modify this code!
      crtpCommanderBlock(! areMotorsAllowedToRun);

      if (crtpCommanderHighLevelGetSetpoint(&tempSetpoint, &state, stabilizerStep)) {
        commanderSetSetpoint(&tempSetpoint, COMMANDER_PRIORITY_HIGHLEVEL);
      }
      commanderGetSetpoint(&setpoint, &state);


      // Critical for safety, be careful if you modify this code!
      // Let the supervisor update it's view of the current situation
      supervisorUpdate(&sensorData, &setpoint, stabilizerStep);

      // Let the collision avoidance module modify the setpoint, if needed
      collisionAvoidanceUpdateSetpoint(&setpoint, &sensorData, &state, stabilizerStep);

      if (testVar%1000 == 0) {
        //DEBUG_PRINT("Setpoint Pitch Rate: %.5f\n", (double)setpoint.attitudeRate.pitch);
      }

      // Critical for safety, be careful if you modify this code!
      // Let the supervisor modify the setpoint to handle exceptional conditions
      //supervisorOverrideSetpoint(&setpoint);

      // Critical for safety, be careful if you modify this code!
      // Radio-link failsafe. Without a live link to the dongle the propulsion
      // motor must not run, and the aircraft should hold a steady neutral glide
      // instead of continuing the last pilot command. crtpIsConnected() goes
      // false ~1 s after radio packets stop (dongle off, out of range, or never
      // linked), so this also keeps the motor from spinning before a link is up.
      if (!crtpIsConnected()) {
        // Zero-rate stabilized setpoint: cancel all pilot rate/attitude/position
        // commands and cut thrust. In velocity (rate) mode the rate controller
        // drives the body rates to zero, so the control surfaces damp out
        // rotation and the glider settles into a steady glide rather than
        // holding the last stick input.
        setpoint.mode.x = modeDisable;
        setpoint.mode.y = modeDisable;
        setpoint.mode.z = modeDisable;
        setpoint.mode.quat = modeDisable;
        setpoint.mode.roll = modeVelocity;
        setpoint.mode.pitch = modeVelocity;
        setpoint.mode.yaw = modeVelocity;
        setpoint.attitude.roll = 0.0f;
        setpoint.attitude.pitch = 0.0f;
        setpoint.attitudeRate.roll = 0.0f;
        setpoint.attitudeRate.pitch = 0.0f;
        setpoint.attitudeRate.yaw = 0.0f;
        setpoint.thrust = 0.0f;
#ifdef CONFIG_DECK_SERVO
        // The propulsion ESC lives on the servo channel (servo.servoAngle),
        // outside the control-surface path, so cutting setpoint.thrust does not
        // stop it -- force it to idle directly.
        servoFailsafeIdle();
#endif
      }

      controller(&control, &setpoint, &sensorData, &state, stabilizerStep);

      if (testVar%1000 == 0) {
        testVar = 1;
        //DEBUG_PRINT("Setpoint Pitch Rate: %.5f\n", (double)setpoint.attitudeRate.pitch);
        //DEBUG_PRINT("State Pitch Rate: %.5f\n", (double)sensorData.gyro.y);
        //DEBUG_PRINT("Control Pitch(M4) : %.5d\n", control.pitch);
      }
      else{
        testVar++;
      }
      // Critical for safety, be careful if you modify this code!
      // The supervisor will already set thrust to 0 in the setpoint if needed, but to be extra sure prevent motors from running.
      if (true){//areMotorsAllowedToRun) {
        controlMotors(&control,testVar);
      } else {
        motorsStop();
      }

      // Compute compressed log formats
      compressState();
      compressSetpoint();

#ifdef CONFIG_DECK_USD
      // Log data to uSD card if configured
      if (usddeckLoggingEnabled()
          && usddeckLoggingMode() == usddeckLoggingMode_SynchronousStabilizer
          && RATE_DO_EXECUTE(usddeckFrequency(), stabilizerStep)) {
        usddeckTriggerLogging();
      }
#endif
      calcSensorToOutputLatency(&sensorData);
      stabilizerStep++;
      STATS_CNT_RATE_EVENT(&stabilizerRate);
    }

    xSemaphoreGive(xRateSupervisorSemaphore);

#ifdef CONFIG_MOTORS_ESC_PROTOCOL_DSHOT
    motorsBurstDshot();
#endif
  }
}

/**
 * Parameters to set the estimator and controller type
 * for the stabilizer module
 */
PARAM_GROUP_START(stabilizer)
/**
 * @brief Estimator type Auto select(0), complementary(1), extended kalman(2), **unscented kalman(3)  (Default: 0)
 *
 * ** Experimental, needs to be enabled in kbuild
 */
PARAM_ADD_CORE(PARAM_UINT8, estimator, &estimatorType)
/**
 * @brief Controller type Auto select(0), PID(1), Mellinger(2), INDI(3), Brescianini(4), Lee(5) (Default: 0)
 */
PARAM_ADD_CORE(PARAM_UINT8, controller, &controllerType)

/**
 *  @brief Roll (aileron) servo trim: center M1/M4 actuate around (Default: 32767)
 */
PARAM_ADD_CORE(PARAM_UINT16 | PARAM_PERSISTENT, trimRoll, &trimRoll)
/**
 *  @brief Pitch (elevator) servo trim: center M2 actuates around (Default: 32767)
 */
PARAM_ADD_CORE(PARAM_UINT16 | PARAM_PERSISTENT, trimPitch, &trimPitch)
/**
 *  @brief Yaw (rudder) servo trim: center M3 actuates around (Default: 32767)
 */
PARAM_ADD_CORE(PARAM_UINT16 | PARAM_PERSISTENT, trimYaw, &trimYaw)

PARAM_GROUP_STOP(stabilizer)

PARAM_GROUP_START(fwServo)
/**
 * @brief Fixed-wing roll servo direction (+1 normal, -1 reversed)
 */
PARAM_ADD(PARAM_INT8 | PARAM_PERSISTENT, rollSign, &servoRollSign)
/**
 * @brief Fixed-wing pitch servo direction (+1 normal, -1 reversed)
 */
PARAM_ADD(PARAM_INT8 | PARAM_PERSISTENT, pitchSign, &servoPitchSign)
/**
 * @brief Fixed-wing yaw servo direction (+1 normal, -1 reversed)
 */
PARAM_ADD(PARAM_INT8 | PARAM_PERSISTENT, yawSign, &servoYawSign)
PARAM_GROUP_STOP(fwServo)

/**
 * Fixed-wing servo mixer map: assign each motor channel (M1-M4) to a control
 * surface and optionally reverse its direction. Surface codes:
 *   0 = unused, 1 = roll/aileron, 2 = pitch/elevator, 3 = yaw/rudder,
 *   4 = propulsion throttle (standard PWM, 1.0-2.0 ms at 50 Hz on the M* JST).
 *
 * Assigning 4 moves the throttle onto that JST connector. It is a live param,
 * so the throttle can be relocated between connectors without a reflash -- and
 * more than one channel may carry it if two ESCs need the same signal.
 */
PARAM_GROUP_START(fwSurfMap)
/**
 * @brief M1 assignment (0=unused,1=aileron,2=elevator,3=rudder,4=throttle) (Default: 1)
 */
PARAM_ADD(PARAM_UINT8 | PARAM_PERSISTENT, m1Surf, &surfM1)
/**
 * @brief M2 assignment (0=unused,1=aileron,2=elevator,3=rudder,4=throttle) (Default: 2)
 */
PARAM_ADD(PARAM_UINT8 | PARAM_PERSISTENT, m2Surf, &surfM2)
/**
 * @brief M3 assignment (0=unused,1=aileron,2=elevator,3=rudder,4=throttle) (Default: 3)
 */
PARAM_ADD(PARAM_UINT8 | PARAM_PERSISTENT, m3Surf, &surfM3)
/**
 * @brief M4 assignment (0=unused,1=aileron,2=elevator,3=rudder,4=throttle) (Default: 1)
 */
PARAM_ADD(PARAM_UINT8 | PARAM_PERSISTENT, m4Surf, &surfM4)
/**
 * @brief Invert M1 command direction (0=normal, 1=reversed) (Default: 0)
 */
PARAM_ADD(PARAM_UINT8 | PARAM_PERSISTENT, m1Inv, &invM1)
/**
 * @brief Invert M2 command direction (0=normal, 1=reversed) (Default: 0)
 */
PARAM_ADD(PARAM_UINT8 | PARAM_PERSISTENT, m2Inv, &invM2)
/**
 * @brief Invert M3 command direction (0=normal, 1=reversed) (Default: 1)
 */
PARAM_ADD(PARAM_UINT8 | PARAM_PERSISTENT, m3Inv, &invM3)
/**
 * @brief Invert M4 command direction (0=normal, 1=reversed) (Default: 1)
 */
PARAM_ADD(PARAM_UINT8 | PARAM_PERSISTENT, m4Inv, &invM4)
PARAM_GROUP_STOP(fwSurfMap)

static void actuatorLpfUpdateConfig(void)
{
  // Re-init on next use (safe even if called before filters are first used)
  actuatorLpfInitialized = false;
  actuatorLpfNeedsReset = true;
}

static void actuatorLpfParamCallback(void)
{
  actuatorLpfUpdateConfig();
}


PARAM_GROUP_START(fwActLpf)
/**
 * @brief Enable low-pass filtering on actuator outputs (0=off, 1=on)
 */
PARAM_ADD_WITH_CALLBACK(PARAM_UINT8 | PARAM_PERSISTENT, enable, &actuatorLpfEnable, &actuatorLpfParamCallback)
/**
 * @brief Output LPF cutoff frequency in Hz (applied at 1kHz loop rate)
 */
PARAM_ADD_WITH_CALLBACK(PARAM_FLOAT | PARAM_PERSISTENT, cutoffHz, &actuatorLpfCutoffHz, &actuatorLpfParamCallback)
PARAM_GROUP_STOP(fwActLpf)

/**
 * Manual fast-override: direct raw motor/servo control streamed on the setpoint
 * channel (commander-fast path). See manualMotorType in crtp_commander_generic.c.
 */
PARAM_GROUP_START(fwManual)
/**
 * @brief Freshness timeout for streamed manual commands [ms]. If no manual packet
 * arrives within this window the stabilizer reverts to the controller and cuts
 * propulsion. (Default: 500)
 */
PARAM_ADD(PARAM_UINT16 | PARAM_PERSISTENT, timeoutMs, &manualOverrideTimeoutMs)
PARAM_GROUP_STOP(fwManual)

/**
 * Streamed fixed-wing propulsion throttle for normal flight. See
 * propulsionSetDecoder in crtp_commander.c.
 */
PARAM_GROUP_START(fwProp)
/**
 * @brief Freshness timeout for streamed propulsion commands [ms]. If no
 * propulsion packet arrives within this window the stabilizer cuts the ESC to
 * idle -- but only if it was being driven by the stream in the first place, so
 * the servo.servoAngle param fallback is unaffected. (Default: 250)
 */
PARAM_ADD(PARAM_UINT16 | PARAM_PERSISTENT, timeoutMs, &propulsionTimeoutMs)
/**
 * @brief Throttle held by an fwSurfMap channel set to 4 when nothing is
 * streaming -- at boot and the moment a stream goes stale. 0 = minimum pulse
 * (1.000 ms), which a standard-PWM ESC reads as closed throttle. Raise only if
 * your ESC needs a higher value to recognise idle. (Default: 0)
 */
PARAM_ADD(PARAM_UINT16 | PARAM_PERSISTENT, idle, &propIdle)
PARAM_GROUP_STOP(fwProp)


/**
 * Log group for the current controller target
 *
 * Note: all members may not be updated depending on how the system is used
 */
LOG_GROUP_START(ctrltarget)

/**
 * @brief Desired position X [m]
 */
LOG_ADD_CORE(LOG_FLOAT, x, &setpoint.position.x)

/**
 * @brief Desired position Y [m]
 */
LOG_ADD_CORE(LOG_FLOAT, y, &setpoint.position.y)

/**
 * @brief Desired position X [m]
 */
LOG_ADD_CORE(LOG_FLOAT, z, &setpoint.position.z)

/**
 * @brief Desired velocity X [m/s]
 */
LOG_ADD_CORE(LOG_FLOAT, vx, &setpoint.velocity.x)

/**
 * @brief Desired velocity Y [m/s]
 */
LOG_ADD_CORE(LOG_FLOAT, vy, &setpoint.velocity.y)

/**
 * @brief Desired velocity Z [m/s]
 */
LOG_ADD_CORE(LOG_FLOAT, vz, &setpoint.velocity.z)

/**
 * @brief Desired acceleration X [m/s^2]
 */
LOG_ADD_CORE(LOG_FLOAT, ax, &setpoint.acceleration.x)

/**
 * @brief Desired acceleration Y [m/s^2]
 */
LOG_ADD_CORE(LOG_FLOAT, ay, &setpoint.acceleration.y)

/**
 * @brief Desired acceleration Z [m/s^2]
 */
LOG_ADD_CORE(LOG_FLOAT, az, &setpoint.acceleration.z)

/**
 * @brief Desired attitude, roll [deg]
 */
LOG_ADD_CORE(LOG_FLOAT, roll, &setpoint.attitude.roll)

/**
 * @brief Desired attitude, pitch [deg]
 */
LOG_ADD_CORE(LOG_FLOAT, pitch, &setpoint.attitude.pitch)

/**
 * @brief Desired attitude rate, yaw rate [deg/s]
 */
LOG_ADD_CORE(LOG_FLOAT, yaw, &setpoint.attitudeRate.yaw)
LOG_GROUP_STOP(ctrltarget)

/**
 * Log group for the current controller target, compressed format.
 * This flavour of the controller target logs are defined with types
 * that use less space and makes it possible to add more logs to a
 * log configuration.
 *
 * Note: all members may not be updated depending on how the system is used
 */

LOG_GROUP_START(ctrltargetZ)
/**
 * @brief Desired position X [mm]
 */
LOG_ADD(LOG_INT16, x, &setpointCompressed.x)

/**
 * @brief Desired position Y [mm]
 */
LOG_ADD(LOG_INT16, y, &setpointCompressed.y)

/**
 * @brief Desired position Z [mm]
 */
LOG_ADD(LOG_INT16, z, &setpointCompressed.z)

/**
 * @brief Desired velocity X [mm/s]
 */
LOG_ADD(LOG_INT16, vx, &setpointCompressed.vx)

/**
 * @brief Desired velocity Y [mm/s]
 */
LOG_ADD(LOG_INT16, vy, &setpointCompressed.vy)

/**
 * @brief Desired velocity Z [mm/s]
 */
LOG_ADD(LOG_INT16, vz, &setpointCompressed.vz)

/**
 * @brief Desired acceleration X [mm/s^2]
 */
LOG_ADD(LOG_INT16, ax, &setpointCompressed.ax)

/**
 * @brief Desired acceleration Y [mm/s^2]
 */
LOG_ADD(LOG_INT16, ay, &setpointCompressed.ay)

/**
 * @brief Desired acceleration Z [mm/s^2]
 */
LOG_ADD(LOG_INT16, az, &setpointCompressed.az)
LOG_GROUP_STOP(ctrltargetZ)

/**
 * Logs to set the estimator and controller type
 * for the stabilizer module
 */
LOG_GROUP_START(stabilizer)
/**
 * @brief Estimated roll
 *   Note: Same as stateEstimate.roll
 */
LOG_ADD(LOG_FLOAT, roll, &state.attitude.roll)
/**
 * @brief Estimated pitch
 *   Note: Same as stateEstimate.pitch
 */
LOG_ADD(LOG_FLOAT, pitch, &state.attitude.pitch)
/**
 * @brief Estimated yaw
 *   Note: same as stateEstimate.yaw
 */
LOG_ADD(LOG_FLOAT, yaw, &state.attitude.yaw)
/**
 * @brief Current thrust
 */
LOG_ADD(LOG_FLOAT, thrust, &control.thrust)
/**
 * @brief Rate of stabilizer loop
 */
STATS_CNT_RATE_LOG_ADD(rtStab, &stabilizerRate)
/**
 * @brief Latency from sampling of sensor to motor output
 *    Note: Used for debugging but could also be used as a system test
 */
LOG_ADD(LOG_UINT32, intToOut, &inToOutLatency)
/**
 * @brief 1 while a fresh streamed manual override command is driving the outputs
 */
LOG_ADD(LOG_UINT8, manualOvr, &manualOverrideActive)
/**
 * @brief 1 while a fresh streamed propulsion command is driving the ESC
 *
 * Log this next to servo.angle to tell the two throttle routes apart in the
 * flight data: 1 means the fast streamed path, 0 with a moving servo.angle
 * means the servo.servoAngle param fallback.
 */
LOG_ADD(LOG_UINT8, propStream, &propulsionStreamActive)
LOG_GROUP_STOP(stabilizer)

/**
 * Log group for accelerometer sensor measurement, based on body frame.
 * Compensated for a miss-alignment by gravity at startup.
 *
 * For data on measurement noise please see information from the sensor
 * manufacturer. To see what accelerometer sensor is in your Crazyflie or Bolt
 * please check documentation on the Bitcraze webpage or check the parameter
 * group `imu_sensors`.
 */
LOG_GROUP_START(acc)

/**
 * @brief Acceleration in X [Gs]
 */
LOG_ADD_CORE(LOG_FLOAT, x, &sensorData.acc.x)

/**
 * @brief Acceleration in Y [Gs]
 */
LOG_ADD_CORE(LOG_FLOAT, y, &sensorData.acc.y)

/**
 * @brief Acceleration in Z [Gs]
 */
LOG_ADD_CORE(LOG_FLOAT, z, &sensorData.acc.z)
LOG_GROUP_STOP(acc)

#ifdef LOG_SEC_IMU
LOG_GROUP_START(accSec)
LOG_ADD(LOG_FLOAT, x, &sensorData.accSec.x)
LOG_ADD(LOG_FLOAT, y, &sensorData.accSec.y)
LOG_ADD(LOG_FLOAT, z, &sensorData.accSec.z)
LOG_GROUP_STOP(accSec)
#endif

/**
 * Log group for the barometer.
 *
 * For data on measurement noise please see information from the sensor
 * manufacturer. To see what barometer sensor is in your Crazyflie or Bolt
 * please check documentation on the Bitcraze webpage or check the parameter
 * group `imu_sensors`.
 */
LOG_GROUP_START(baro)

/**
 * @brief Altitude above Sea Level [m]
 */
LOG_ADD_CORE(LOG_FLOAT, asl, &sensorData.baro.asl)

/**
 * @brief Temperature [degrees Celsius]
 */
LOG_ADD(LOG_FLOAT, temp, &sensorData.baro.temperature)

/**
 * @brief Air preassure [mbar]
 */
LOG_ADD_CORE(LOG_FLOAT, pressure, &sensorData.baro.pressure)
LOG_GROUP_STOP(baro)

/**
 * Log group for gyroscopes.
 *
 * For data on measurement noise please see information from the sensor
 * manufacturer. To see what gyroscope sensor is in your Crazyflie or Bolt
 * please check documentation on the Bitcraze webpage or check the parameter
 * group `imu_sensors`.
 */
LOG_GROUP_START(gyro)

/**
 * @brief Angular velocity (rotation) around the X-axis, after filtering [deg/s]
 */
LOG_ADD_CORE(LOG_FLOAT, x, &sensorData.gyro.x)

/**
 * @brief Angular velocity (rotation) around the Y-axis, after filtering [deg/s]
 */
LOG_ADD_CORE(LOG_FLOAT, y, &sensorData.gyro.y)

/**
 * @brief Angular velocity (rotation) around the Z-axis, after filtering [deg/s]
 */
LOG_ADD_CORE(LOG_FLOAT, z, &sensorData.gyro.z)
LOG_GROUP_STOP(gyro)

#ifdef LOG_SEC_IMU
LOG_GROUP_START(gyroSec)
LOG_ADD(LOG_FLOAT, x, &sensorData.gyroSec.x)
LOG_ADD(LOG_FLOAT, y, &sensorData.gyroSec.y)
LOG_ADD(LOG_FLOAT, z, &sensorData.gyroSec.z)
LOG_GROUP_STOP(gyroSec)
#endif

/**
 * Log group for magnetometer.
 *
 * Currently only present on Crazyflie 2.0
 */
LOG_GROUP_START(mag)
/**
 * @brief Magnetometer X axis, after filtering [gauss]
 */
LOG_ADD_CORE(LOG_FLOAT, x, &sensorData.mag.x)
/**
 * @brief Magnetometer Y axis, after filtering [gauss]
 */
LOG_ADD_CORE(LOG_FLOAT, y, &sensorData.mag.y)
/**
 * @brief Magnetometer Z axis, after filtering [gauss]
 */
LOG_ADD_CORE(LOG_FLOAT, z, &sensorData.mag.z)
LOG_GROUP_STOP(mag)

LOG_GROUP_START(controller)
LOG_ADD(LOG_INT16, ctr_yaw, &control.yaw)
LOG_GROUP_STOP(controller)

/**
 * Log group for the state estimator, the currently estimated state of the platform.
 *
 * Note: all values may not be updated depending on which estimator that is used.
 */
LOG_GROUP_START(stateEstimate)

/**
 * @brief The estimated position of the platform in the global reference frame, X [m]
 */
LOG_ADD_CORE(LOG_FLOAT, x, &state.position.x)

/**
 * @brief The estimated position of the platform in the global reference frame, Y [m]
 */
LOG_ADD_CORE(LOG_FLOAT, y, &state.position.y)

/**
 * @brief The estimated position of the platform in the global reference frame, Z [m]
 */
LOG_ADD_CORE(LOG_FLOAT, z, &state.position.z)

/**
 * @brief The velocity of the Crazyflie in the global reference frame, X [m/s]
 */
LOG_ADD_CORE(LOG_FLOAT, vx, &state.velocity.x)

/**
 * @brief The velocity of the Crazyflie in the global reference frame, Y [m/s]
 */
LOG_ADD_CORE(LOG_FLOAT, vy, &state.velocity.y)

/**
 * @brief The velocity of the Crazyflie in the global reference frame, Z [m/s]
 */
LOG_ADD_CORE(LOG_FLOAT, vz, &state.velocity.z)

/**
 * @brief The acceleration of the Crazyflie in the global reference frame, X [Gs]
 */
LOG_ADD_CORE(LOG_FLOAT, ax, &state.acc.x)

/**
 * @brief The acceleration of the Crazyflie in the global reference frame, Y [Gs]
 */
LOG_ADD_CORE(LOG_FLOAT, ay, &state.acc.y)

/**
 * @brief The acceleration of the Crazyflie in the global reference frame, without considering gravity, Z [Gs]
 */
LOG_ADD_CORE(LOG_FLOAT, az, &state.acc.z)

/**
 * @brief Attitude, roll angle [deg]
 */
LOG_ADD_CORE(LOG_FLOAT, roll, &state.attitude.roll)

/**
 * @brief Attitude, pitch angle (legacy CF2 body coordinate system, where pitch is inverted) [deg]
 */
LOG_ADD_CORE(LOG_FLOAT, pitch, &state.attitude.pitch)

/**
 * @brief Attitude, yaw angle [deg]
 */
LOG_ADD_CORE(LOG_FLOAT, yaw, &state.attitude.yaw)

/**
 * @brief Attitude as a quaternion, x
 */
LOG_ADD_CORE(LOG_FLOAT, qx, &state.attitudeQuaternion.x)

/**
 * @brief Attitude as a quaternion, y
 */
LOG_ADD_CORE(LOG_FLOAT, qy, &state.attitudeQuaternion.y)

/**
 * @brief Attitude as a quaternion, z
 */
LOG_ADD_CORE(LOG_FLOAT, qz, &state.attitudeQuaternion.z)

/**
 * @brief Attitude as a quaternion, w
 */
LOG_ADD_CORE(LOG_FLOAT, qw, &state.attitudeQuaternion.w)
LOG_GROUP_STOP(stateEstimate)

/**
 * Log group for the state estimator, compressed format. This flavour of the
 * estimator logs are defined with types that use less space and makes it possible to
 * add more logs to a log configuration.
 *
 * Note: all values may not be updated depending on which estimator that is used.
 */
LOG_GROUP_START(stateEstimateZ)

/**
 * @brief The position of the Crazyflie in the global reference frame, X [mm]
 */
LOG_ADD(LOG_INT16, x, &stateCompressed.x)

/**
 * @brief The position of the Crazyflie in the global reference frame, Y [mm]
 */
LOG_ADD(LOG_INT16, y, &stateCompressed.y)

/**
 * @brief The position of the Crazyflie in the global reference frame, Z [mm]
 */
LOG_ADD(LOG_INT16, z, &stateCompressed.z)

/**
 * @brief The velocity of the Crazyflie in the global reference frame, X [mm/s]
 */
LOG_ADD(LOG_INT16, vx, &stateCompressed.vx)

/**
 * @brief The velocity of the Crazyflie in the global reference frame, Y [mm/s]
 */
LOG_ADD(LOG_INT16, vy, &stateCompressed.vy)

/**
 * @brief The velocity of the Crazyflie in the global reference frame, Z [mm/s]
 */
LOG_ADD(LOG_INT16, vz, &stateCompressed.vz)

/**
 * @brief The acceleration of the Crazyflie in the global reference frame, X [mm/s]
 */
LOG_ADD(LOG_INT16, ax, &stateCompressed.ax)

/**
 * @brief The acceleration of the Crazyflie in the global reference frame, Y [mm/s]
 */
LOG_ADD(LOG_INT16, ay, &stateCompressed.ay)

/**
 * @brief The acceleration of the Crazyflie in the global reference frame, including gravity, Z [mm/s]
 */
LOG_ADD(LOG_INT16, az, &stateCompressed.az)

/**
 * @brief Attitude as a compressed quaternion, see see quatcompress.h for details
 */
LOG_ADD(LOG_UINT32, quat, &stateCompressed.quat)

/**
 * @brief Roll rate (angular velocity) [milliradians / sec]
 */
LOG_ADD(LOG_INT16, rateRoll, &stateCompressed.rateRoll)

/**
 * @brief Pitch rate (angular velocity) [milliradians / sec]
 */
LOG_ADD(LOG_INT16, ratePitch, &stateCompressed.ratePitch)

/**
 * @brief Yaw rate (angular velocity) [milliradians / sec]
 */
LOG_ADD(LOG_INT16, rateYaw, &stateCompressed.rateYaw)
LOG_GROUP_STOP(stateEstimateZ)


LOG_GROUP_START(motor)

/**
 * @brief Requested motor power for m1, including battery compensation. Same scale as the motor PWM but uncapped
 * and may have values outside the [0 - UINT16_MAX] range.
 */
LOG_ADD(LOG_INT32, m1req, &motorThrustBatCompUncapped.motors.m1)

/**
 * @brief Requested motor power for m1, including battery compensation. Same scale as the motor PWM but uncapped
 * and may have values outside the [0 - UINT16_MAX] range.
 */
LOG_ADD(LOG_INT32, m2req, &motorThrustBatCompUncapped.motors.m2)

/**
 * @brief Requested motor power for m1, including battery compensation. Same scale as the motor PWM but uncapped
 * and may have values outside the [0 - UINT16_MAX] range.
 */
LOG_ADD(LOG_INT32, m3req, &motorThrustBatCompUncapped.motors.m3)

/**
 * @brief Requested motor power for m1, including battery compensation. Same scale as the motor PWM but uncapped
 * and may have values outside the [0 - UINT16_MAX] range.
 */
LOG_ADD(LOG_INT32, m4req, &motorThrustBatCompUncapped.motors.m4)
LOG_GROUP_STOP(motor)
