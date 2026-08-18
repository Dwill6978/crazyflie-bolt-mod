/**
 *    ||          ____  _ __  ______
 * +------+      / __ )(_) /_/ ____/_________ _____  ___
 * | 0xBC |     / __  / / __/ /    / ___/ __ `/_  / / _	\
 * +------+    / /_/ / / /_/ /___ / /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\____//_/   \__,_/ /___/\___/
 *
 * Crazyflie control firmware
 *
 * Copyright (C) 2011-2012 Bitcraze AB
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
 */

#ifndef CRTP_COMMANDER_H_
#define CRTP_COMMANDER_H_

#include <stdint.h>
#include <stdbool.h>
#include "stabilizer_types.h"
#include "crtp.h"

void crtpCommanderInit(void);
void crtpCommanderRpytDecodeSetpoint(setpoint_t *setpoint, CRTPPacket *pk);
void crtpCommanderGenericDecodeSetpoint(setpoint_t *setpoint, CRTPPacket *pk);

/**
 * @brief Fetch the latest streamed manual motor/servo override command.
 *
 * Part of the "commander-fast" manual override: raw M1-M4 + propulsion values
 * are streamed on the setpoint channel (see manualMotorType in
 * crtp_commander_generic.c). The stabilizer polls this each control-loop tick.
 *
 * @param motorsOut   filled with the four channel PWM values (0..UINT16_MAX)
 * @param servoOut    filled with the propulsion ESC PWM value (0..UINT16_MAX)
 * @param timeoutTicks freshness window; a command older than this is ignored
 * @return true if a fresh command is available (outputs valid), false otherwise
 */
bool crtpCommanderManualMotorGet(uint16_t motorsOut[4], uint16_t *servoOut, uint32_t timeoutTicks);

float getCPPMRollScale();
float getCPPMRollRateScale();
float getCPPMPitchScale();
float getCPPMPitchRateScale();
float getCPPMYawRateScale();

#endif /* CRTP_COMMANDER_H_ */
