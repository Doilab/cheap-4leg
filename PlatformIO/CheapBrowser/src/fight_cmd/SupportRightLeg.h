void MoveLeg2ToSupportPosition(float Angles[4][3]) {
  float init = Angles[2][1];

  Angles[2][1] = -25;
  LegMove(Angles, 2);
  delay(500);
  
  Angles[2][0] =  100.0;
  LegMove(Angles, 2);
  delay(500);

  Angles[2][1] = init;
  LegMove(Angles, 2);
  delay(500);
}

void ReturnMoveLeg2ToSupportPosition(float Angles[4][3], float pos) {
  float init = Angles[2][1];

  Angles[2][1] = -25;
  LegMove(Angles, 2);
  delay(500);
  
  Angles[2][0] =  pos;
  LegMove(Angles, 2);
  delay(500);

  Angles[2][1] = init;
  LegMove(Angles, 2);
  delay(500);
}
void SetInitialFightPositionSupportRightLeg(float Angles[4][3]) {
  
  // Set Leg 3 in support Position
  // Using Leg 2 for stable Position
  float saveLeg2initpos = Angles[2][0];
  MoveLeg2ToSupportPosition(Angles);

  // Lift Tip 
  Angles[3][2] = 140; 
  LegMove(Angles, 3);
  delay(500);

  // Move Leg down
  Angles[3][1] = 90; 
  LegMove(Angles, 3);
  delay(500);
  
  // Position Tip 
  Angles[3][0] = 70.0;
  Angles[3][2] = 100; 
  LegMove(Angles, 3);
  delay(500);

  // Return Leg 0 To init Position
  ReturnMoveLeg2ToSupportPosition(Angles, saveLeg2initpos);
}

void ReturnToWalkingPositionSupportRightLeg(float Angles[4][3]) {
  // Leg 0 stable
  Angles[0][0] =  0.0;
  Angles[0][1] =  5.0;
  Angles[0][2] = 100.0;
 
  LegMove(Angles, 0);
  delay(250);

  // Return Leg 0 in normal Position
  // Using Leg 2 for stable Position
  float saveLeg2initpos = Angles[2][0];
  MoveLeg2ToSupportPosition(Angles);


  // Lift Tip 
  Angles[3][2] = 140; 
  LegMove(Angles, 3);
  delay(500);

  // Move Leg up
  Angles[3][1] = 5; 
  LegMove(Angles, 3);
  delay(500);

  // Normal position
  Angles[3][0] = -40.0;
  Angles[3][2] = 90.0;
 
  LegMove(Angles, 3);
  delay(500);

  // Return to Walk Position
  ReturnMoveLeg2ToSupportPosition(Angles, saveLeg2initpos);
 
}
