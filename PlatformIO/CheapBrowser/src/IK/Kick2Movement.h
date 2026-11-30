//モーションを記述する
#ifndef KICK2_GAIT_H
#define KICK2_GAIT_H
//#include <math.h>
#include "../movement/kinematics.h"
#include <glm/gtc/matrix_transform.hpp>
#include <cmath>
//---------------------------------------------
class Kick2Gait {
  public:
    float stride = 40; // 歩幅
    float f_height = 25; // 遊脚高さ
    glm::vec3 FB_vec[4];//歩容軌道の中心点．FootBase
    Kick2Gait() {
      // コンストラクタで必要な初期化を行う
    };
    void SetFootBaseDefault(void);
    float Transition(float phase, float start, float length);
    glm::vec3 ICRectangleFootMotion(float phase, int Leg);
    void Update(float phase, RobotState *state_out);
    void Update_Back(float phase, RobotState *state_out);
};
//---------------------------------------------
float Kick2Gait::Transition(float phase, float start, float end) 
{
  float p = constrain(phase, start, end);
  return (p - start) / (end - start);
}

//---------------------------------------------
glm::vec3 Kick2Gait::ICRectangleFootMotion(float phase, int Leg )
{
  //float stride = 40;
  //float f_height = 25;
  float x = 0, y = 0, z = 0;


  // x
  if ((Leg == 0) || (Leg == 1)) { 
    x = -20; 
  }
  else { 
    x = 0;
  }

  if (Leg == 0) {
    x = 0 + 40 * Transition(phase, 0, 0.8);
  }
  if (Leg == 2) {
    x = -20 + 45 * Transition(phase, 0, 0.8);
  }


  // y 
  if (Leg == 0) {
    y = -25 * Transition(phase, 0, 0.8);
  }
  if ( Leg == 2){
    y = -20 * Transition(phase, 0, 0.8);
  }
  


  // z
  if (Leg == 3) { 
    z = 25 * Transition(phase, 0.8, 1); 
  }

  glm::vec3 pos_out(x, y, z);

  return pos_out;
}
//---------------------------------------------
void Kick2Gait::SetFootBaseDefault(void)
{
  //間歇クロール歩容のモーション生成の関数
  float height = 80;//胴体高さ
  float dx_init = 10;//初期着地点をx方向に広げる幅
  float dy_init = 60;//初期着地点をy方向に広げる幅
  float base_x = 50;//脚付け根x座標（Body座標）
  float base_y = 50;//脚付け根y座標（Body座標）
  float COG[]={0,0};//重心の水平方向補正

  FB_vec[0].x = base_x+dx_init+COG[0];
  FB_vec[0].y = base_y+dy_init+COG[1];
  FB_vec[0].z = -height; 
  FB_vec[1].x = -base_x-dx_init+COG[0];
  FB_vec[1].y = base_y+dy_init+COG[1];
  FB_vec[1].z = -height;
  FB_vec[2].x = -base_x-dx_init+COG[0];
  FB_vec[2].y = -base_y-dy_init+COG[1];
  FB_vec[2].z = -height;
  FB_vec[3].x = base_x+dx_init+COG[0];
  FB_vec[3].y = -base_y-dy_init+COG[1];
  FB_vec[3].z = -height;

}

//---------------------------------------------
void Kick2Gait::Update(float phase, RobotState *state_out)
{
  //間歇クロール歩容のモーション生成の関数
 
  //float x,y,z;
  glm::vec3 FPos;
  char log_buffer[100];
  for(int leg=0;leg<4;leg++)
  {
    float leg_phase = 0;
    // 左右半身で各脚の位相をずらす．
    if(leg == 1) leg_phase = constrain(phase, 0.0f, 1.0f);//左半身 
    if(leg == 0) leg_phase = constrain(phase, 0.0f, 1.0f);//左半身
    if(leg == 2) leg_phase = constrain(phase, 0.0f, 1.0f);//右半身
    if(leg == 3) leg_phase = constrain(phase, 0.0f, 1.0f);//右半身

    FPos = ICRectangleFootMotion(leg_phase, leg);

    glm::vec3 FPos2;
    FPos2 = FB_vec[leg] + FPos;//歩容軌道の中心点からの相対位置を足す．

    SetFootPosIKBodyCoordinateToRobotState(leg, FPos2, state_out);

    sprintf(log_buffer, "ICrawl Update: leg=%d, phase=%.2f, x=%.1f, y=%.1f, z=%.1f", leg, leg_phase, FPos2.x, FPos2.y, FPos2.z);
    logPrintln(log_buffer);
  }
}
//---------------------------------------------
//後退歩行のモーション生成
void Kick2Gait::Update_Back(float phase, RobotState *state_out)
{
  Update(1.0f - phase, state_out);
} 
#endif
