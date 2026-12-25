// ============================================================================
// A freely editable kick, described by three curves (x, y, z) of the foot tip.
// Each curve has 11 keyframes at phase 0, 10, 20 ... 100 %.  Between two
// keyframes the position is interpolated linearly (straight line).
//
// Coordinate system of the keyframes (origin = the leg's normal standing point
// on the floor, i.e. FB_vec[leg] from KickGait::SetFootBaseDefault()):
//   x : -60 ... +155 mm  forward (+) / backward (-)
//   y : -60 ... +155 mm  OUTWARD (+) / inward (-)  (mirrored for the right
//                        side, so one curve gives a mirrored kick on leg 3)
//   z :   0 ... 120 mm   height above the floor (0 = floor)
//
// This file only does maths (no servo access, no delays), so it can be
// unit-tested on a PC.  Execution lives in new_custom_kick.h.
// Uses: RobotState / SetFootPosIKBodyCoordinateToRobotState (kinematics.h) and
//       OffsetAngles (config.h) -> include it after config.h.
// ============================================================================
#ifndef CUSTOM_KICK_MOVEMENT_H
#define CUSTOM_KICK_MOVEMENT_H

#include "../movement/kinematics.h"
#include <cmath>
#include <cstdio>
#include <cstddef>

// ---- limits (also enforced on the server side) -----------------------------
const float CK_XY_MIN      = -60;      // x, y in [-60, +155] mm
const float CK_XY_MAX      = 155.0f;
const float CK_Z_MIN       = 0.0f;     // z = 0 is the floor
const float CK_Z_MAX       = 120.0f;   // z = 120 mm above the floor
const float CK_SERVO_LIMIT = 110.0f;   // same limit as constrain() in moveServo()
const int   CK_DUR_MIN_MS  = 200;
const int   CK_DUR_MAX_MS  = 3000;

// Validate() checks the curve at points that are at most this far apart (mm of foot travel).
const float CK_VALIDATE_STEP_MM     = 5.0f;
const int   CK_VALIDATE_MIN_PER_SEG = 5;      // never coarser than 2 % of the phase
const int   CK_VALIDATE_MAX_PER_SEG = 200;    // keeps absurd input (1e30 ...) from running for ages

// own helpers: no dependency on Arduino macros (min/max/constrain)
static inline float ckClamp(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline bool  ckFinite(float v) { return (v == v) && (v - v == 0.0f); }   // false for NaN / inf

//---------------------------------------------
class CustomKick {
  public:
    enum { POINTS = 11 };                                     // phase 0, 10, ... 100 %
    enum SolveResult { SOLVE_OK = 0, SOLVE_UNREACHABLE, SOLVE_LIMIT };

    float x[POINTS];            // keyframes, mm
    float y[POINTS];
    float z[POINTS];
    int   durationMs;           // time for the whole curve (phase 0 -> 100 %)
    int   leadMs;               // blend time: support pose -> curve start, curve end -> support pose
    int   holdMs;               // pause at the end of the curve
    bool  mirrorRightSide;      // true: +y means "outward" on both sides
    glm::vec3 FB_vec[4];        // standing foot points (body coordinates), z = floor

    CustomKick();
    void SetFootBaseDefault(void);
    void SetDefault(void);                 // example kick
    void Sanitize(void);                   // clamp everything into the allowed ranges
    glm::vec3 Sample(float phase) const;                           // keyframe coordinates at phase 0..1
    glm::vec3 ToBody(int leg, const glm::vec3& local) const;       // keyframe coords -> body coordinates
    glm::vec3 BodyPosAt(int leg, float phase) const;               // Sample + ToBody
    SolveResult SolveLeg(int leg, const glm::vec3& bodyPos, glm::vec3& anglesOut, int* limitJoint = 0) const;
    bool Validate(int leg, char* msg, size_t msgLen) const;        // checks the whole curve
};
//---------------------------------------------

inline CustomKick::CustomKick()
{
  durationMs = 800;
  leadMs = 250;
  holdMs = 150;
  mirrorRightSide = true;
  SetFootBaseDefault();
  SetDefault();
}

inline void CustomKick::SetFootBaseDefault(void)
{
  // identical to KickGait::SetFootBaseDefault()
  float height = 80;      // body height
  float dx_init = 10;
  float dy_init = 60;
  float base_x = 50;
  float base_y = 50;

  FB_vec[0] = glm::vec3( base_x + dx_init,  base_y + dy_init, -height);
  FB_vec[1] = glm::vec3(-base_x - dx_init,  base_y + dy_init, -height);
  FB_vec[2] = glm::vec3(-base_x - dx_init, -base_y - dy_init, -height);
  FB_vec[3] = glm::vec3( base_x + dx_init, -base_y - dy_init, -height);
}

inline void CustomKick::SetDefault(void)
{
  // Example: wind up (back + up), strike forward, return.
  // Starts at the pose the support move ends in: x=-20, y=0, z=25.
  // z stays <= 60: above that the leg runs into the servo limit for most x
  // (Validate() tells you which phase is the problem).
  //                         0%   10%   20%   30%   40%   50%   60%   70%   80%   90%  100%
  const float dx[POINTS] = {-20,  -35,  -45,    0,   50,  125,  155,  125,   75,   30,  -20};
  const float dy[POINTS] = {  0,    0,    0,    0,  -25,  -30,  -35,  -35,  -20,    0,    0};
  const float dz[POINTS] = { 25,   45,   60,   60,   80,   80,   80,   80,   80,   80,   60};
  for (int i = 0; i < POINTS; i++) { x[i] = dx[i]; y[i] = dy[i]; z[i] = dz[i]; }
}

inline void CustomKick::Sanitize(void)
{
  for (int i = 0; i < POINTS; i++) {
    x[i] = ckFinite(x[i]) ? ckClamp(x[i], CK_XY_MIN, CK_XY_MAX) : 0.0f;
    y[i] = ckFinite(y[i]) ? ckClamp(y[i], CK_XY_MIN, CK_XY_MAX) : 0.0f;
    z[i] = ckFinite(z[i]) ? ckClamp(z[i], CK_Z_MIN, CK_Z_MAX)        : CK_Z_MIN;
  }
  if (durationMs < CK_DUR_MIN_MS) durationMs = CK_DUR_MIN_MS;
  if (durationMs > CK_DUR_MAX_MS) durationMs = CK_DUR_MAX_MS;
}

inline glm::vec3 CustomKick::Sample(float phase) const
{
  // Protection against NaN and negative Numbers.
  if (!(phase > 0.0f)) phase = 0.0f;

  // linear interpolation between the two neighbouring keyframes
  float p = ckClamp(phase, 0.0f, 1.0f) * (POINTS - 1);      // 0 ... 10
  int i = (int)p;
  if (i > POINTS - 2) i = POINTS - 2;                        // phase 1.0 -> last segment, f = 1
  float f = p - (float)i;
  return glm::vec3(x[i] + (x[i + 1] - x[i]) * f,
                   y[i] + (y[i + 1] - y[i]) * f,
                   z[i] + (z[i + 1] - z[i]) * f);
}

inline glm::vec3 CustomKick::ToBody(int leg, const glm::vec3& local) const
{
  float side = 1.0f;
  if (mirrorRightSide && FB_vec[leg].y < 0.0f) side = -1.0f;   // right side: outward = -y
  glm::vec3 b = FB_vec[leg];                                    // floor point below the standing foot
  b.x += local.x;
  b.y += side * local.y;
  b.z += local.z;                                               // FB z = -height -> + z = above the floor
  return b;
}

inline glm::vec3 CustomKick::BodyPosAt(int leg, float phase) const
{
  return ToBody(leg, Sample(phase));
}

inline CustomKick::SolveResult CustomKick::SolveLeg(int leg, const glm::vec3& bodyPos,
                                                    glm::vec3& anglesOut, int* limitJoint) const
{
  // Same IK as every other gait, but never writes into the real RobotState
  // and refuses NaN / out-of-range results instead of sending them to the servos.
  if (leg < 0 || leg > 3) return SOLVE_UNREACHABLE;

  RobotState tmp;
  for (int l = 0; l < 4; l++) {
    tmp.legs[l].footPos = glm::vec3(0.0f);
    tmp.legs[l].jointAngles = glm::vec3(0.0f);
  }
  SetFootPosIKBodyCoordinateToRobotState(leg, bodyPos, &tmp);
  glm::vec3 a = tmp.legs[leg].jointAngles;

  if (!ckFinite(a.x) || !ckFinite(a.y) || !ckFinite(a.z)) return SOLVE_UNREACHABLE;

  // servo angles exactly as moveLegWithOffset() computes them
  float s[3];
  s[0] =  a.x + OffsetAngles[leg][0];
  s[1] = -a.y + OffsetAngles[leg][1];
  s[2] =  a.z + OffsetAngles[leg][2] - 90.0f;
  for (int j = 0; j < 3; j++) {
    if (std::fabs(s[j]) > CK_SERVO_LIMIT) {
      if (limitJoint) *limitJoint = j;
      return SOLVE_LIMIT;
    }
  }
  anglesOut = a;
  return SOLVE_OK;
}

inline bool CustomKick::Validate(int leg, char* msg, size_t msgLen) const
{
  // The foot moves on straight lines between the keyframes, so the check is spaced by FOOT TRAVEL
  // (CK_VALIDATE_STEP_MM), not by phase. A fixed phase step turns into a very long step on long
  // segments (up to ~65 mm per 2 % with the +-155 mm limits) and can jump over a short unreachable
  // stretch. A stretch shorter than the step can still slip through; at run time
  // CustomKick_SetFoot() skips such a point, which is harmless.
  if (leg < 0 || leg > 3) {
    snprintf(msg, msgLen, "invalid leg %d", leg);
    return false;
  }

  const int segments = POINTS - 1;
  for (int seg = 0; seg < segments; seg++) {
    float dx = x[seg + 1] - x[seg];
    float dy = y[seg + 1] - y[seg];
    float dz = z[seg + 1] - z[seg];
    float steps = std::ceil(std::sqrt(dx * dx + dy * dy + dz * dz) / CK_VALIDATE_STEP_MM);
    // written so that NaN / inf / huge values cannot overflow the int conversion below
    if (!(steps >= (float)CK_VALIDATE_MIN_PER_SEG)) steps = (float)CK_VALIDATE_MIN_PER_SEG;
    if (steps > (float)CK_VALIDATE_MAX_PER_SEG)     steps = (float)CK_VALIDATE_MAX_PER_SEG;
    const int n = (int)steps;

    for (int j = (seg == 0 ? 0 : 1); j <= n; j++) {     // j = 0 of a segment is the end point of the previous one
      float t = (float)j / (float)n;
      glm::vec3 local(x[seg] + dx * t, y[seg] + dy * t, z[seg] + dz * t);
      glm::vec3 ang;
      int joint = 0;
      SolveResult r = SolveLeg(leg, ToBody(leg, local), ang, &joint);
      int percent = (int)(((float)seg + t) * (100.0f / (float)segments) + 0.5f);
      if (r == SOLVE_UNREACHABLE) {
        snprintf(msg, msgLen, "Phase %d%%: not reachable (x=%.0f y=%.0f z=%.0f)",
                 percent, local.x, local.y, local.z);
        return false;
      }
      if (r == SOLVE_LIMIT) {
        snprintf(msg, msgLen, "Phase %d%%: servo limit, joint %d (x=%.0f y=%.0f z=%.0f)",
                 percent, joint + 1, local.x, local.y, local.z);
        return false;
      }
    }
  }
  return true;
}

//---------------------------------------------
// Thread-safe container: the web handler (loop(), core 1) writes, the
// motor task (core 0) reads a consistent snapshot when a kick starts.
//---------------------------------------------
static portMUX_TYPE customKickMux = portMUX_INITIALIZER_UNLOCKED;

class CustomKickStore {
  public:
    void Store(const CustomKick& k) {
      portENTER_CRITICAL(&customKickMux);
      data_ = k;
      portEXIT_CRITICAL(&customKickMux);
    }
    CustomKick Snapshot() {
      CustomKick c;
      portENTER_CRITICAL(&customKickMux);
      c = data_;
      portEXIT_CRITICAL(&customKickMux);
      return c;
    }
  private:
    CustomKick data_;
};

#endif
