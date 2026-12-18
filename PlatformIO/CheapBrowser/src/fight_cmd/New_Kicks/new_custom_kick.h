// ============================================================================
// new_custom_kick.h   ->  place at  src/fight_cmd/New_Kicks/new_custom_kick.h
//
// The glue between the three parts:
//
//   web page (html_kick_server.h)  --stores-->  customKickStore  (RAM)
//        |                                            ^
//        | /kick/run?leg=0|3                          | Snapshot()
//        v                                            |
//   cmdQueue --> motorTask --> cmd_CustomKick --> RunCustomKick()
//
//   RunCustomKick():  support move (existing)  ->  your curve  ->  Return move (existing)
//
// ---------------------------------------------------------------------------
// WHAT TO CHANGE IN THE EXISTING FILES (4 small edits)
// ---------------------------------------------------------------------------
// 1) src/fight_cmd/AngelMovement.h
//      after   #include "IK/Kick2Movement.h"
//      add     #include "IK/CustomKickMovement.h"
//
//      at the very end (after new_kick_left_right.h)
//      add     #include "New_Kicks/new_custom_kick.h"
//
// 2) src/main.cpp   (must come AFTER fight_cmd/AngelMovement.h, BEFORE server/server.h)
//      add     #include "server/html_kick_server.h"
//      directly above   #include "server/server.h"
//
// 3) src/server/server.h   in setupWiFi(), right before   server.begin();
//      add     setupKickRoutes();
//
// 4) src/server/html_fight_server.h   one more button in the grid, e.g. after "Stand Up":
//      html += "  <button onclick=\"window.location.href='/kick'\">Kick Editor</button>";
//
// Required order of definitions (already true in main.cpp):
//   config.h -> SerialLog.h -> servo.h -> kinematics.h -> ... -> cmd_strc.h
//   -> AngelMovement.h (-> CustomKickMovement.h -> new_custom_kick.h) -> server/*.h
// ============================================================================
#ifndef NEW_CUSTOM_KICK_H
#define NEW_CUSTOM_KICK_H

CustomKickStore customKickStore;              // the data set, lives in RAM (lost on reboot)
volatile bool   customKickBusy = false;       // true from /kick/run until the kick is finished

// clears the busy flag on EVERY return path of RunCustomKick()
struct CustomKickBusyGuard {
  ~CustomKickBusyGuard() { customKickBusy = false; }
};

//---------------------------------------------
// Drive only the kick leg (3 servos instead of all 12 -> shorter I2C time per step)
static void CustomKick_ApplyLeg(RobotState* state, int leg)
{
  moveLegWithOffset(leg,
                    state->legs[leg].jointAngles[0],
                    state->legs[leg].jointAngles[1],
                    state->legs[leg].jointAngles[2]);
}

// Solve + apply one foot position. Returns false (and moves nothing) if the
// position is not reachable or would hit the servo limit.
static bool CustomKick_SetFoot(const CustomKick& kick, RobotState* state, int leg, const glm::vec3& bodyPos)
{
  glm::vec3 angles;
  if (kick.SolveLeg(leg, bodyPos, angles) != CustomKick::SOLVE_OK) return false;
  state->legs[leg].jointAngles = angles;
  state->legs[leg].footPos = bodyPos;          // keep footPos valid for the gaits that start from it
  CustomKick_ApplyLeg(state, leg);
  return true;
}

// Straight line from -> to in 'ms' milliseconds (time based, so the duration
// stays correct no matter how long the I2C writes take).
static void CustomKick_MoveLinear(const CustomKick& kick, RobotState* state, int leg,
                                  const glm::vec3& from, const glm::vec3& to, int ms)
{
  if (ms <= 0) { CustomKick_SetFoot(kick, state, leg, to); return; }

  const uint32_t dur = (uint32_t)ms;
  const uint32_t t0 = millis();
  int refused = 0;
  while (true) {
    uint32_t el = millis() - t0;
    float r = (el >= dur) ? 1.0f : (float)el / (float)dur;
    if (!CustomKick_SetFoot(kick, state, leg, from + (to - from) * r)) refused++;
    if (el >= dur) break;
    delay(10);
  }
  if (refused) logPrintln("CustomKick: blend point not reachable, skipped");
}

//---------------------------------------------
void RunCustomKick(RobotState *state, int leg)
{
  CustomKickBusyGuard guard;

  if (leg != 0 && leg != 3) {
    logPrintln("CustomKick: only leg 0 or 3 can kick");
    return;
  }

  // consistent copy: the web page may store a new curve while we are running
  CustomKick kick = customKickStore.Snapshot();

  // refuse BEFORE the robot moves anything
  char msg[96];
  if (!kick.Validate(leg, msg, sizeof(msg))) {
    logPrintln(String("CustomKick aborted: ") + msg);
    return;
  }

  // 1) support move: shift the weight, lift the kick leg (existing code)
  logPrintln("CustomKick: support");
  if (leg == 0) Move_NEW_FightPositionKick_LEG0(state);
  else          Move_NEW_FightPositionKick_LEG3(state);

  // the pose where the existing Return_* function expects to start
  const glm::vec3 supportEnd = state->legs[leg].footPos;

  // 2) blend from the support pose to the first keyframe (no jump)
  CustomKick_MoveLinear(kick, state, leg, supportEnd, kick.BodyPosAt(leg, 0.0f), kick.leadMs);

  // 3) the kick itself: phase 0 -> 1 over durationMs, linear between keyframes
  logPrintln("CustomKick: kick");
  {
    const uint32_t dur = (uint32_t)kick.durationMs;
    const uint32_t t0 = millis();
    int refused = 0;
    while (true) {
      uint32_t el = millis() - t0;
      float phase = (el >= dur) ? 1.0f : (float)el / (float)dur;
      if (!CustomKick_SetFoot(kick, state, leg, kick.BodyPosAt(leg, phase))) refused++;
      if (el >= dur) break;
      delay(10);
    }
    if (refused) logPrintln("CustomKick: curve point not reachable, skipped");
  }
  delay(kick.holdMs);

  // 4) blend back to the support pose so Return_* does not have to snap the leg
  CustomKick_MoveLinear(kick, state, leg, state->legs[leg].footPos, supportEnd, kick.leadMs);

  // 5) return move (existing code)
  logPrintln("CustomKick: return");
  if (leg == 0) Return_NEW_FightPositionKick_LEG0(state);
  else          Return_NEW_FightPositionKick_LEG3(state);
  logPrintln("CustomKick: done");
}

// MotionCmd wrapper:  MotionCmd c = {cmd_CustomKick, leg};   (leg = 0 or 3)
void cmd_CustomKick(RobotState* s, int leg, int) { RunCustomKick(s, leg); }

#endif
