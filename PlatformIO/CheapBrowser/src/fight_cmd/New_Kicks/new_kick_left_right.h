void NEW_Kick_Left_Right(RobotState *state) {

  float Angles[4][3];

  for (int leg = 0; leg < 4; leg++) {
    for (int j = 0; j < 3; j++) {
      Angles[leg][j] = state->legs[leg].jointAngles[j];
    }
  }

  Move_NEW_FightPositionKick_LEG0(state);

  // Beginn Attack
  Angles[0][0] = 70.0;
  Angles[0][2] =  0.0;
 
  LegMove(Angles, 0);
  delay(500);


  Angles[0][0] = -70.0;
 
  LegMove(Angles, 0);
  delay(500);

  // Return to Normal
  Return_NEW_FightPositionKick_LEG0(state);
}

void cmd_NEW_Kick_Left_Right(RobotState* s, int, int)    { NEW_Kick_Left_Right(s); }
