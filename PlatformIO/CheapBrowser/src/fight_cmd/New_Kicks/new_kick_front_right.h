void NEW_Kick_Front_Right(RobotState *state) {

  float Angles[4][3];

  for (int leg = 0; leg < 4; leg++) {
    for (int j = 0; j < 3; j++) {
      Angles[leg][j] = state->legs[leg].jointAngles[j];
    }
  }

  Move_NEW_FightPositionKick_LEG3(state);


  // Begin Attack Move

  Angles[3][0] =  70.0;
  Angles[3][1] = -70.0;
  Angles[3][2] = 140.0;
 
  LegMove(Angles, 3);
  delay(250);

  
  for (int i = 6; i > 3; i--) {
    Angles[3][1] = -10.0 * i;
    Angles[3][2] =  20.0 * i;
 
    LegMove(Angles, 3);
    delay(100);
  }
 
  Angles[3][1] = -30.0;
  Angles[3][2] =  50.0;
 
  LegMove(Angles, 3);
  delay(100);


  Angles[3][1] = -20.0;
  Angles[3][2] =   0.0;
 
  LegMove(Angles, 3);
  delay(100);


  Angles[3][1] = -10.0;
 
  LegMove(Angles, 3);
  delay(100);


  Angles[3][1] = 0.0;
 
  LegMove(Angles, 3);
  delay(500);

  // End Attack Move 
  // Return to Normal
  Return_NEW_FightPositionKick_LEG3(state);
}

void cmd_NEW_Kick_Front_Right(RobotState* s, int, int)    { NEW_Kick_Front_Right(s); }
