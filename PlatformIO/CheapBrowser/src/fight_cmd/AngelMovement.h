void AngleMove(float Angles[4][3]) {
  char buf[64];
  logPrintln("");
  for (int leg = 0; leg < 4; leg++) {
    float x = Angles[leg][0];
    float y = Angles[leg][1];
    float z = Angles[leg][2];
    moveLegWithOffset(leg, x, y, z);
    sprintf(buf, "Leg %d angles (%.1f, %.1f, %.1f)", leg, x, y, z);
    logPrintln(buf);
  }
}

void LegMove(float Angles[4][3], int leg) {
  char buf[64];
  float x = Angles[leg][0];
  float y = Angles[leg][1];
  float z = Angles[leg][2];
  moveLegWithOffset(leg, x, y, z);
  sprintf(buf, "Leg %d angles (%.1f, %.1f, %.1f)", leg, x, y, z);
  logPrintln(buf);
}

#include "Old_Kicks/SupportLeftLeg.h"
#include "Old_Kicks/SupportRightLeg.h"


#include "IK/KickMovement.h"
#include "IK/Kick2Movement.h"
#include "IK/CustomKickMovement.h"

#include "New_Kicks/NEW_Support_Leg0.h"
#include "New_Kicks/NEW_Support_Leg3.h"

//---------------------------------------------
// Importing Fight Commands
//---------------------------------------------
#include "Old_Kicks/kick_left_right.h"
//---------------------------------------------
#include "Old_Kicks/kick_right_left.h"
//---------------------------------------------
#include "Old_Kicks/kick_front_left.h"
//---------------------------------------------
#include "Old_Kicks/kick_front_right.h"
//---------------------------------------------
//---------------------------------------------
#include "New_Kicks/new_kick_front_left.h"
//---------------------------------------------
#include "New_Kicks/new_kick_front_right.h"
//---------------------------------------------
#include "New_Kicks/new_kick_right_left.h"
//---------------------------------------------
#include "New_Kicks/new_kick_left_right.h"
//---------------------------------------------

//Custom Kick
#include "New_Kicks/new_custom_kick.h"
