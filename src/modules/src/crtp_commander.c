/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie Firmware
 *
 * Copyright (C) 2011-2017 Bitcraze AB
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
#include <stdbool.h>
#include <stddef.h>

#include "crtp_commander.h"

#include "cfassert.h"
#include "commander.h"
#include "crtp.h"

#include "FreeRTOS.h"
#include "task.h"


static bool isInit;

static void commanderCrtpCB(CRTPPacket* pk);

void crtpCommanderInit(void)
{
  if(isInit) {
    return;
  }

  crtpInit();
  crtpRegisterPortCB(CRTP_PORT_SETPOINT, commanderCrtpCB);
  crtpRegisterPortCB(CRTP_PORT_SETPOINT_GENERIC, commanderCrtpCB);
  isInit = true;
}

enum crtpSetpointGenericChannel {
  SET_SETPOINT_CHANNEL = 0,
  META_COMMAND_CHANNEL = 1,
};

/* Channel 1 of the generic commander port is used for "meta-commands"
 * that alter the behavior of the commander itself, e.g. mode switching.
 * Although we use the generic commander port due to increasing pressure on the
 * 4-bit space of ports numbers, meta-commands that are unrelated to
 * streaming generic setpoint control modes are permitted.
 *
 * The packet format for meta-commands is:
 * +------+==========================+
 * | TYPE |     DATA                 |
 * +------+==========================+
 *
 * TYPE is an 8-bit value. The remainder of the data depends on the command.
 * The maximum data size is 29 bytes.
 */

/* To add a new packet:
 *   1 - Add a new type in the metaCommand_e enum.
 *   2 - Implement a decoder function with good documentation about the data
 *       structure and the intent of the packet.
 *   3 - Add the decoder function to the metaCommandDecoders array.
 *   4 - Create a new params group for your handler if necessary
 *   5 - Pull-request your change :-)
 */

/* ---===== 1 - metaCommand_e enum =====--- */
enum metaCommand_e {
  metaNotifySetpointsStop = 0,
  metaPropulsionSet       = 1,
  nMetaCommands,
};

typedef void (*metaCommandDecoder_t)(const void *data, size_t datalen);

/* ---===== 2 - Decoding functions =====--- */

/* notifySetpointsStop meta-command. See commander.h function
 * commanderNotifySetpointsStop() for description and motivation.
 */
struct notifySetpointsStopPacket {
  uint32_t remainValidMillisecs;
} __attribute__((packed));
void notifySetpointsStopDecoder(const void *data, size_t datalen)
{
  ASSERT(datalen == sizeof(struct notifySetpointsStopPacket));
  // Note: The remainValidMillisecs argument is an artifact of the old
  // pull-based high-level commander architecture, and is no longer needed.
  commanderRelaxPriority();
}

/* propulsionSet meta-command: fixed-wing propulsion (ESC) throttle, streamed.
 *
 * WHY THIS IS A META-COMMAND AND NOT A GENERIC SETPOINT TYPE
 *
 * On this airframe M1-M4 are control surfaces and propulsion is a separate ESC
 * on the servo deck, so throttle is not part of the attitude setpoint at all.
 * Before this existed, normal (non-override) flight drove the ESC by writing the
 * servo.servoAngle PARAM, which is request/response -- every update is acked one
 * at a time, so the host had to coalesce and slew-limit throttle moves and the
 * motor still ran behind the stick.
 *
 * The obvious fix was a new type on the generic SETPOINT channel next to
 * manualMotorType. That is a trap: crtpCommanderGenericDecodeSetpoint() does
 * memset(setpoint, 0, ...) before dispatching, and the caller then pushes the
 * result with commanderSetSetpoint(). A throttle packet on that channel would
 * therefore REPLACE the rate setpoint with an all-zero one. Interleaved with the
 * ground station's ~100 Hz RPYT rate stream, every other command the controller
 * saw would be a zero -- halving the effective commanded rate and injecting a
 * square-wave disturbance at half the stream rate. Correct for manual override,
 * where the controller output is discarded anyway; wrong for normal flight.
 *
 * Channel 1 is explicitly documented above as the home for commands that are
 * "unrelated to streaming generic setpoint control modes". It does not touch the
 * setpoint and does not call commanderSetSetpoint, so throttle and attitude stay
 * independent -- which is what they physically are on a fixed wing.
 *
 * Deliberately NOT a keepalive: a propulsion packet does not refresh the
 * commander priority, so a throttle stream on its own can never hold the
 * aircraft "alive". The RPYT setpoint stream remains the only keepalive, and
 * this cache carries its own freshness timeout (see crtpCommanderPropulsionGet).
 *
 * esc is 0..UINT16_MAX, the same scale as servo.servoAngle and motorPowerSet.*.
 */
struct propulsionSetPacket {
  uint16_t esc;
} __attribute__((packed));

static struct {
  uint16_t esc;
  uint32_t lastUpdateTick;
  bool everReceived;
} propulsionStream;

void propulsionSetDecoder(const void *data, size_t datalen)
{
  const struct propulsionSetPacket *values = data;

  ASSERT(datalen == sizeof(struct propulsionSetPacket));

  propulsionStream.esc = values->esc;
  propulsionStream.lastUpdateTick = xTaskGetTickCount();
  propulsionStream.everReceived = true;
}

/* Fetch the most recent streamed propulsion command if it is still fresh.
 *
 * Returns false when no propulsion packet has EVER arrived, which is what keeps
 * the servo.servoAngle param path working untouched as a fallback: a host that
 * never streams must not be driven to idle by the stabilizer on every tick, or
 * it would fight its own param writes. The stabilizer therefore only cuts
 * propulsion on the fresh->stale TRANSITION, not on permanent absence.
 */
bool crtpCommanderPropulsionGet(uint16_t *escOut, uint32_t timeoutTicks)
{
  if (!propulsionStream.everReceived) {
    return false;
  }
  const uint32_t age = xTaskGetTickCount() - propulsionStream.lastUpdateTick;
  if (age > timeoutTicks) {
    return false;
  }
  *escOut = propulsionStream.esc;
  return true;
}

 /* ---===== packetDecoders array =====--- */
const static metaCommandDecoder_t metaCommandDecoders[] = {
  [metaNotifySetpointsStop] = notifySetpointsStopDecoder,
  [metaPropulsionSet]       = propulsionSetDecoder,
};

/* Decoder switch */
static void commanderCrtpCB(CRTPPacket* pk)
{
  static setpoint_t setpoint;

  if(pk->port == CRTP_PORT_SETPOINT && pk->channel == 0) {
    crtpCommanderRpytDecodeSetpoint(&setpoint, pk);
    commanderSetSetpoint(&setpoint, COMMANDER_PRIORITY_CRTP);
  } else if (pk->port == CRTP_PORT_SETPOINT_GENERIC) {
    switch (pk->channel) {
    case SET_SETPOINT_CHANNEL:
      crtpCommanderGenericDecodeSetpoint(&setpoint, pk);
      commanderSetSetpoint(&setpoint, COMMANDER_PRIORITY_CRTP);
      break;
    case META_COMMAND_CHANNEL: {
        uint8_t metaCmd = pk->data[0];
        if (metaCmd < nMetaCommands && (metaCommandDecoders[metaCmd] != NULL)) {
          metaCommandDecoders[metaCmd](pk->data + 1, pk->size - 1);
        }
      }
      break;
    default:
      /* Do nothing */
      break;
    }
  }
}
