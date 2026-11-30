
void Move_NEW_FightPositionKick_LEG3(RobotState *state) {
    // Setup
    logPrintln("Kick Start");
    Kick2Gait ICrawl;
    ICrawl.SetFootBaseDefault(); 

    ICrawl.Update(0, &robotState); // 歩行の基準姿勢
    delay(500);

    for (int t = 0; t < 100; t += 5) {
        float phase = (float)t / 100.0; // 0から1までの値を計算
        ICrawl.Update(phase, &robotState);
        SetAnglesFromState(robotState); // 最終的な姿勢をServoに反映
        delay(20); // 各ステップごとの待機時間（ミリ秒）
    }
    ICrawl.Update(1.0, &robotState);
    SetAnglesFromState(robotState);
    logPrintln("Kick End");

  }

void Return_NEW_FightPositionKick_LEG3(RobotState *state) {
    // Setup
    logPrintln("Kick Start");
    Kick2Gait ICrawl;
    ICrawl.SetFootBaseDefault(); 

    ICrawl.Update(1.0, &robotState);
    SetAnglesFromState(robotState);
    delay(500);

    for (int t = 0; t < 100; t += 5) {
        float phase = (float)t / 100.0; // 0から1までの値を計算
        ICrawl.Update_Back(phase, &robotState);
        SetAnglesFromState(robotState); // 最終的な姿勢をServoに反映
        delay(20); // 各ステップごとの待機時間（ミリ秒）
    }
    ICrawl.Update(0, &robotState);
    SetAnglesFromState(robotState);
    logPrintln("Kick End");
}
