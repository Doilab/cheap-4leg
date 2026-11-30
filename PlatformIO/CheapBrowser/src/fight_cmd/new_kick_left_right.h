void NEW_Kick_Left_Right(RobotState *state) {

  float Angles[4][3];

  for (int leg = 0; leg < 4; leg++) {
    for (int j = 0; j < 3; j++) {
      Angles[leg][j] = state->legs[leg].jointAngles[j];
    }
  }

  logPrintln("Kick Start");
    KickGait ICrawl; // 間歇クロール歩容のクラスインスタンス
    ICrawl.SetFootBaseDefault(); // 歩容の基準姿勢
    ICrawl.Update(0, &robotState); // 歩行の基準姿勢
    delay(500);

    for (int t = 0; t < 25; t++) {
        float phase = (float)t / 25.0; // 0から1までの値を計算
        ICrawl.Update(phase, &robotState);
        SetAnglesFromState(robotState); // 最終的な姿勢をServoに反映
        delay(20); // 各ステップごとの待機時間（ミリ秒）
    }
    ICrawl.Update(1.0, &robotState);
    SetAnglesFromState(robotState);
    logPrintln("Kick End");

  // Beginn Attack
  Angles[0][0] = 70.0;
  Angles[0][2] =  0.0;
 
  LegMove(Angles, 0);
  delay(500);


  Angles[0][0] = -70.0;
 
  LegMove(Angles, 0);
  delay(500);

  // Return to Normal
  logPrintln("Kick Start");
  ICrawl.Update(1.0, &robotState);
  SetAnglesFromState(robotState);
  delay(2000);

  for (int t = 0; t < 25; t++) {
      float phase = (float)t / 25.0; // 0から1までの値を計算
      ICrawl.Update_Back(phase, &robotState);
      SetAnglesFromState(robotState); // 最終的な姿勢をServoに反映
      delay(20); // 各ステップごとの待機時間（ミリ秒）
  }
  ICrawl.Update(0, &robotState);
  SetAnglesFromState(robotState);
  logPrintln("Kick End");}

void cmd_NEW_Kick_Left_Right(RobotState* s, int, int)    { NEW_Kick_Left_Right(s); }
