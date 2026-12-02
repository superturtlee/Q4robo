#include <servo_A15_ST_LC_arduino_lib_DR.h> // 包含舵机库头文件
A15_ST_LC se(0);  // 引入舵机库

void setup()
{
  Serial.begin(115200);  // 打开串口，设置波特率为115200 bps
  int idlist[12] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};   //定义id号列表
  float L[3] = {36.5, 100, 123};  //初始化尺寸参数
  float angle_0[12] = {150.1, 129, 138.1, 134.6, 137.8, 137.8, 135, 137.2, 127.4, 124.2, 128, 141}; //初始姿态角度
  int a = 110;
  int b = 110;  //初始化躯干尺寸参数
  float B = 2 * atan2(a,b);   //中间变量赋值
  float angle_i[12] = {0};    //用于记录舵机角度
  float theta_i[12] = {0};    //用于记录模型关节角度
  float P_i[12] = {0};    //用于记录足尖在躯干坐标系下的坐标
  float p_i[12] = {0};    //用于记录足尖在对应腿部坐标系下的坐标
  for(int j=0;j<12;j++)
  {
    angle_i[j] = se.get_state(j+1, 2, 0);   //获取当前姿态下各舵机角度
    delay(100);
  }
  //四足机器人第一条腿
  theta_i[0] = -(angle_i[0] - angle_0[0]) * PI / 180;
  theta_i[1] = -(angle_i[1] - angle_0[1]) * PI / 180;
  theta_i[2] = (angle_i[2] - angle_0[2]) * PI / 180;    //根据舵机角度和舵机安装方式求解模型关节角度，并转换为弧度制
  P_i[0] = -b / 2 - cos(B / 2 - theta_i[0]) * (L[0] + L[1] * cos(theta_i[1]) + L[2] * cos(theta_i[1] + theta_i[2]));
  P_i[1] = a / 2 + sin(B / 2 - theta_i[0]) * (L[0] + L[1] * cos(theta_i[1]) + L[2] * cos(theta_i[1] + theta_i[2]));
  P_i[2] = L[1] * sin(theta_i[1]) + L[2] * sin(theta_i[1] + theta_i[2]);        //求解足尖在躯干坐标系下的坐标
  p_i[0] = (L[0] + L[1] * cos(theta_i[1]) + L[2] * cos(theta_i[1] + theta_i[2])) * cos(theta_i[0]);
  p_i[1] = (L[0] + L[1] * cos(theta_i[1]) + L[2] * cos(theta_i[1] + theta_i[2])) * sin(theta_i[0]);
  p_i[2] = L[1] * sin(theta_i[1]) + L[2] * sin(theta_i[1] + theta_i[2]);      //求解足尖在对应腿部坐标系下的坐标
  //四足机器人第二条腿
  theta_i[3] = -(angle_i[3] - angle_0[3]) * PI / 180;
  theta_i[4] = (angle_i[4] - angle_0[4]) * PI / 180;
  theta_i[5] = -(angle_i[5] - angle_0[5]) * PI / 180;   //根据舵机角度和舵机安装方式求解模型关节角度，并转换为弧度制
  P_i[3] = b / 2 + cos(B / 2 + theta_i[3]) * (L[0] + L[1] * cos(theta_i[4]) + L[2] * cos(theta_i[4] + theta_i[5]));
  P_i[4] = a / 2 + sin(B / 2 + theta_i[3]) * (L[0] + L[1] * cos(theta_i[4]) + L[2] * cos(theta_i[4] + theta_i[5]));
  P_i[5] = L[1] * sin(theta_i[4]) + L[2] * sin(theta_i[4] + theta_i[5]);        //求解足尖在躯干坐标系下的坐标
  p_i[3] = (L[0] + L[1] * cos(theta_i[4]) + L[2] * cos(theta_i[4] + theta_i[5])) * cos(theta_i[3]);
  p_i[4] = (L[0] + L[1] * cos(theta_i[4]) + L[2] * cos(theta_i[4] + theta_i[5])) * sin(theta_i[3]);
  p_i[5] = L[1] * sin(theta_i[4]) + L[2] * sin(theta_i[4] + theta_i[5]);      //求解足尖在对应腿部坐标系下的坐标
  //四足机器人第三条腿
  theta_i[6] = -(angle_i[6] - angle_0[6]) * PI / 180;
  theta_i[7] = (angle_i[7] - angle_0[7]) * PI / 180;
  theta_i[8] = -(angle_i[8] - angle_0[8]) * PI / 180;   //根据舵机角度和舵机安装方式求解模型关节角度，并转换为弧度制
  P_i[6] = -b / 2 - cos(B / 2 + theta_i[6]) * (L[0] + L[1] * cos(theta_i[7]) + L[2] * cos(theta_i[7] + theta_i[8]));
  P_i[7] = -a / 2 - sin(B / 2 + theta_i[6]) * (L[0] + L[1] * cos(theta_i[7]) + L[2] * cos(theta_i[7] + theta_i[8]));
  P_i[8] = L[1] * sin(theta_i[7]) + L[2] * sin(theta_i[7] + theta_i[8]);        //求解足尖在躯干坐标系下的坐标
  p_i[6] = (L[0] + L[1] * cos(theta_i[7]) + L[2] * cos(theta_i[7] + theta_i[8])) * cos(theta_i[6]);
  p_i[7] = (L[0] + L[1] * cos(theta_i[7]) + L[2] * cos(theta_i[7] + theta_i[8])) * sin(theta_i[6]);
  p_i[8] = L[1] * sin(theta_i[7]) + L[2] * sin(theta_i[7] + theta_i[8]);      //求解足尖在对应腿部坐标系下的坐标
  //四足机器人第四条腿
  theta_i[9] = -(angle_i[9] - angle_0[9]) * PI / 180;
  theta_i[10] = -(angle_i[10] - angle_0[10]) * PI / 180;
  theta_i[11] = (angle_i[11] - angle_0[11]) * PI / 180;   //根据舵机角度和舵机安装方式求解模型关节角度，并转换为弧度制
  P_i[9] = b / 2 + cos(B / 2 - theta_i[9]) * (L[0] + L[1] * cos(theta_i[10]) + L[2] * cos(theta_i[10] + theta_i[11]));
  P_i[10] = -a / 2 - sin(B / 2 - theta_i[9]) * (L[0] + L[1] * cos(theta_i[10]) + L[2] * cos(theta_i[10] + theta_i[11]));
  P_i[11] = L[1] * sin(theta_i[10]) + L[2] * sin(theta_i[10] + theta_i[11]);        //求解足尖在躯干坐标系下的坐标
  p_i[9] = (L[0] + L[1] * cos(theta_i[10]) + L[2] * cos(theta_i[10] + theta_i[11])) * cos(theta_i[9]);
  p_i[10] = (L[0] + L[1] * cos(theta_i[10]) + L[2] * cos(theta_i[10] + theta_i[11])) * sin(theta_i[9]);
  p_i[11] = L[1] * sin(theta_i[10]) + L[2] * sin(theta_i[10] + theta_i[11]);      //求解足尖在对应腿部坐标系下的坐标

  Serial.println();
  for(int k=0;k<4;k++)
  {
    Serial.print("{第 ");
    Serial.print(k+1);
    Serial.print(" 条腿的足尖在躯干坐标系下的坐标[X, Y, Z]: [");
    delay(100);
    for (int i = 0;i<3;i++)
    {
      Serial.print(P_i[k*3+i]);     //串口打印足尖在躯干坐标系下的坐标值
      delay(100);
      if(i < 2)
      {
        Serial.print(",");
      }
    }
    Serial.print("]。"); 
    Serial.print("在腿部坐标系下的坐标[x, y, z]: ["); 
    for (int i = 0;i<3;i++)
    {
      Serial.print(p_i[k*3+i]);     //串口打印足尖在腿部坐标系下的坐标值
      delay(100);
      if(i < 2)
      {
        Serial.print(",");
      }
    }
    Serial.println("]");
    delay(100);
  }
}
 
void loop()//Arduino的循环语句
{
} 
