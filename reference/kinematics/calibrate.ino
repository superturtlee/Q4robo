#include <servo_A15_ST_LC_arduino_lib_DR.h> // 包含舵机库头文件
A15_ST_LC se(0);  // 引入舵机库

void setup()
{
  Serial.begin(115200);  // 打开串口，设置波特率为115200 bps
  int idlist[12] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12}; 
  float L[5] = {110, 110, 36.5, 100, 123};
  float angle_0[12] = {150.1, 129, 138.1, 134.6, 137.8, 137.8, 135, 137.2, 127.4, 124.2, 128, 141};
  
  for (int i = 0; i < 12; i++)
  {
    se.change_mode(idlist[i], 1);  //将各舵机设置成阻尼模式，方便调节姿态
    delay(100);
  }
  Serial.println("四足机器人各关节已设置为阻尼模式，请将四足机器人掰动至初始姿态：");
  delay(10000);
  Serial.println("正在读取各关节角度：");
  delay(1000);
  for (int i = 0; i < 12; i++)
  {
    float angle;
    angle = se.get_state(idlist[i], 2, 0);  //将各舵机设置成阻尼模式，方便调节姿态
    delay(200);
    Serial.print("第");
    Serial.print(idlist[i]);
    Serial.print("号舵机角度为：");
    Serial.println(angle);
    delay(100);
  }
  Serial.println("请手动将12个数值记录到全局变量“angle_0”中,并手动上传更新库函数文件");
  delay(1000);
  Serial.println("标定函数已退出");
}
 
void loop()//Arduino的循环语句
{
} 
