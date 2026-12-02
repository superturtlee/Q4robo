#include <servo_A15_ST_LC_arduino_lib_DR.h> // 包含舵机库头文件
A15_ST_LC se(0);  // 引入舵机库

int idlist[12] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};   //定义id号列表
float L[3] = {36.5, 100, 123};  //初始化尺寸参数
float angle_0[12] = {150.1, 129, 138.1, 134.6, 137.8, 137.8, 135, 137.2, 127.4, 124.2, 128, 141}; //初始姿态角度
int a = 110;
int b = 110;  //初始化躯干尺寸参数
float B = 2 * atan2(a,b);   //中间变量赋值
float angle_i[12] = {135};    //用于记录舵机角度
float theta_i[12] = {0};    //用于记录模型关节角度
float P_i[12] = {0};    //用于记录足尖在躯干坐标系下的坐标
float p_i[12] = {0};    //用于记录足尖在对应腿部坐标系下的坐标
float TOi0[4][4] = {{-cos(B / 2),-sin(B / 2),0, -b / 2},{sin(B / 2),-cos(B / 2),0, a / 2},{0,0,1,0},{0,0,0,1}};   //第一条腿变换矩阵
float TOi1[4][4] = {{cos(B / 2),-sin(B / 2),0, b / 2},{sin(B / 2),cos(B / 2),0, a / 2},{0,0,1,0},{0,0,0,1}};  //第二条腿变换矩阵
float TOi2[4][4] = {{-cos(B / 2),sin(B / 2),0, -b / 2},{-sin(B / 2),-cos(B / 2),0, -a / 2},{0,0,1,0},{0,0,0,1}};  //第三条腿变换矩阵
float TOi3[4][4] = {{cos(B / 2),sin(B / 2),0, b / 2},{-sin(B / 2),cos(B / 2),0, -a / 2},{0,0,1,0},{0,0,0,1}}; //第四条腿变换矩阵

void show_foot_tip_body()
{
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
    for (int i = 0;i<3;i++)
    {
      Serial.print(P_i[k*3+i]);     //串口打印足尖在躯干坐标系下的坐标值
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
      if(i < 2)
      {
        Serial.print(",");
      }
    }
    Serial.println("]");
  }
}

void leg_pose_leg(int n, float pi[3], int ud_temp, int step, int d_n)   //利用足尖的腿部坐标系坐标控制单腿运动
//输入项：
//    n:足尖对应的腿编号，有效值（1，2，3，4）。
//    pi:设定的足尖的腿部坐标系坐标。
//    ud_temp:0对应理论模型中的α形态（默认形态），其它对应β形态（可用于翻着爬行或其它需求）。
//    step：速度，1最快，数值越大速度越慢。
//    d_n:=0时立即执行。其它情况，只计算不执行。
{
  int k;    //k代表足尖由起始点到目标点的线段分成k份
  if(d_n != 0)
    k = 1;    //因为如果只计算，则不需要分段，所以k=1
  else    //将当前位置和目标位置之间的线段分成多段
  {
    float D = pow((pow(p_i[3*(n-1)]-pi[0],2) + pow(p_i[3*(n-1)+1]-pi[1],2) + pow(p_i[3*(n-1)+1]-pi[1],2)),0.5);   //计算线段总长
    int d = 150;    //每段长度，单位毫米
    k = int(D / d) + 1;   //代表线段分成k份，每份长度小于d,+1的作用是当间距很小的时候k=1而不是k=0
  }
  Serial.print("足尖轨迹划分为");
  Serial.print(k);
  Serial.println("段");
  for(int i=0;i<k;i++)
  {
    float xi = p_i[3*(n-1)] + (pi[0] - p_i[3*(n-1)]) * (i + 1) / k;
    float yi = p_i[3*(n-1)+1] + (pi[1] - p_i[3*(n-1)+1]) * (i + 1) / k;
    float zi = p_i[3*(n-1)+2] + (pi[2] - p_i[3*(n-1)+2]) * (i + 1) / k;
    theta_i[3*(n-1)] = atan2(yi, xi);    //求解关节一的角度
    float A = xi * cos(theta_i[3*(n-1)]) + yi * sin(theta_i[3*(n-1)]);
    float R1 = zi;
    float R2 = A - L[0];
    float R3 = (pow(R1,2) + pow(R2,2) + pow(L[1],2) - pow(L[2],2)) / (2 * L[1]);    //求解中间变量
    float t;
    if((R2 + R3 == 0)and(R1 != 0))
    {
      t = (R3 - R2) / (2 * R1);
    }
    else if((R2 + R3 != 0)and(R1 != 0))
    {
      if(pow(R1,2) + pow(R2,2) - pow(R3,2) < 0)
        Serial.println("目标位置超出工作空间！");
      else
      {
        if(ud_temp == 0)
          t = (R1 + pow((pow(R1,2) + pow(R2,2) - pow(R3,2)),0.5)) / (R2 + R3);
        else
          t = (R1 - pow((pow(R1,2) + pow(R2,2) - pow(R3,2)),0.5)) / (R2 + R3);
      }
    }
    else
    {
      if(ud_temp == 0)
        t = pow(((R2 - R3) / (R2 + R3)),0.5);
      else
        t = -pow(((R2 - R3) / (R2 + R3)),0.5);
    }
    theta_i[3*(n-1)+1] = 2 * atan(t);    //求解关节二的角度
    theta_i[3*(n-1)+2] = atan2((R1 - L[1] * sin(theta_i[3*(n-1)+1])), (R2 - L[1] * cos(theta_i[3*(n-1)+1]))) - theta_i[3*(n-1)+1];   //求解关节三的角度
    for(int i=0;i<3;i++)
    {
      theta_i[3*(n-1)+i] = theta_i[3*(n-1)+i] * 180 /PI;
    }
    if(n == 1)
    {
      angle_i[0] = angle_0[0] - theta_i[0];
      angle_i[1] = angle_0[1] - theta_i[1];
      angle_i[2] = angle_0[2] + theta_i[2];
    }
    else if(n == 2)
    {
      angle_i[3] = angle_0[3] - theta_i[3];
      angle_i[4] = angle_0[4] + theta_i[4];
      angle_i[5] = angle_0[5] - theta_i[5];
    }
    else if(n == 3)
    {
      angle_i[6] = angle_0[6] - theta_i[6];
      angle_i[7] = angle_0[7] + theta_i[7];
      angle_i[8] = angle_0[8] - theta_i[8];
    }
    else if(n == 4)
    {
      angle_i[9] = angle_0[9] - theta_i[9];
      angle_i[10] = angle_0[10] - theta_i[10];
      angle_i[11] = angle_0[11] + theta_i[11];    //根据模型关节角度和舵机安装方式求解舵机角度，单位度
    }
    else
      Serial.println("n输入有误！n:足尖对应的腿编号，有效值（1，2，3，4）");
  }
  if(d_n == 0)
  {
    int id[3] = {idlist[3*(n-1)], idlist[3*(n-1)+1], idlist[3*(n-1)+2]};
    float angle[3] = {angle_i[3*(n-1)], angle_i[3*(n-1)+1], angle_i[3*(n-1)+2]};
    se.set_angles(id,angle,step,3);    //控制四足机器人各关节运动到目标角度
    delay(10*step);   //确保舵机运动到位
  }
  for(int i=0;i<3;i++)
  {
    if(n == 1)
    {
      P_i[i] = TOi0[i][0] * pi[0] + TOi0[i][1] * pi[1] + TOi0[i][2] * pi[2] + TOi0[i][3];    //计算第一条腿的足尖在躯干坐标系中的坐标
    }
    else if(n == 2)
    {
      P_i[i+3] = TOi1[i][0] * pi[0] + TOi1[i][1] * pi[1] + TOi1[i][2] * pi[2] + TOi1[i][3];    //计算第二条腿的足尖在躯干坐标系中的坐标
    }
    else if(n == 3)
    {
      P_i[i+6] = TOi2[i][0] * pi[0] + TOi2[i][1] * pi[1] + TOi2[i][2] * pi[2] + TOi2[i][3];    //计算第三条腿的足尖在躯干坐标系中的坐标
    }
    else if(n == 4)
    {
      P_i[i+9] = TOi3[i][0] * pi[0] + TOi3[i][1] * pi[1] + TOi3[i][2] * pi[2] + TOi3[i][3];    //计算第四条腿的足尖在躯干坐标系中的坐标
    }
  }
}

void leg_pose_body(int n, float Pi[3], int ud_temp, int step, int d_n)    //利用足尖的躯干坐标系坐标控制单腿运动
//输入项：
//    n:足尖对应的腿编号，有效值（1，2，3，4）
//    Pi:设定的足尖的躯干坐标系坐标。
//    ud_temp:0对应理论模型中的α形态（默认形态），其它对应β形态（可用于翻着爬行或其它需求）。
//    step：速度，1最快，数值越大速度越慢
//    d_n:=0时立即执行。其它情况，只计算不执行
{
  float Xi = Pi[0];
  float Yi = Pi[1];
  float Zi = Pi[2];   //足尖在躯干坐标系下的坐标
  float xi,yi,zi;
  if(n == 1)
  {
    xi = -Xi * cos(B / 2) + Yi * sin(B / 2) - (b * cos(B / 2) + a * sin(B / 2)) / 2;
    yi = -Xi * cos(B / 2) - Yi * sin(B / 2) - (b * sin(B / 2) - a *cos(B / 2)) / 2;
    zi = Zi;
  }
  else if(n == 2)
  {
    xi = Xi * cos(B / 2) + Yi * sin(B / 2) - (b * cos(B / 2) + a * sin(B / 2)) / 2;
    yi = -Xi * cos(B / 2) + Yi * sin(B / 2) - (-b * sin(B / 2) + a *cos(B / 2)) / 2;
    zi = Zi;
  }
  else if(n == 3)
  {
    xi = -Xi * cos(B / 2) - Yi * sin(B / 2) - (b * cos(B / 2) + a * sin(B / 2)) / 2;
    yi = Xi * cos(B / 2) - Yi * sin(B / 2) - (-b * sin(B / 2) + a *cos(B / 2)) / 2;
    zi = Zi;
  }
  else if(n == 4)
  {
    xi = Xi * cos(B / 2) - Yi * sin(B / 2) - (b * cos(B / 2) + a * sin(B / 2)) / 2;
    yi = Xi * cos(B / 2) + Yi * sin(B / 2) - (b * sin(B / 2) - a *cos(B / 2)) / 2;
    zi = Zi;                                                            //求解足尖在腿部坐标系的坐标
  }
  else
    Serial.println("n输入有误！n:足尖对应的腿编号，有效值（1，2，3，4）");
  float xyz[3] = {xi, yi, zi};
  leg_pose_leg(n, xyz, ud_temp, step, d_n);   //调用“利用足尖的腿部坐标系坐标控制单腿运动”的函数，完成剩余计算
}

void move_body(float XYZ[3], int ud_temp, int step)
//    功能说明：
//        需要注意的是，平移是躯干初始姿态相对目标姿态的关系。因没有控制舵机的速度关系，所以运动过程不是严格的平移运动。
//    输入项：
//        XYZ:躯干沿着躯干坐标系各轴线方向平移的坐标；
//        ud_temp:0对应理论模型中的α形态（默认形态），其它对应β形态（可用于翻着爬行或其它需求）
//        step：速度，1最快，数值越大速度越慢
//例如躯干向前平移d距离，这个“向前”是我们以地面为参照物描述的。
//实现方法是所有足尖相对躯干“向后”平移d距离。根据这个规律得出足尖的目标坐标。
{
  for(int i=0;i<4;i++)
  {
    for(int j=0;j<3;j++)
    {
      P_i[3*i+j] = P_i[3*i+j] - XYZ[j];   //求解足尖各躯干坐标系下目标坐标
    }
    float Pi[3] = {P_i[3*i], P_i[3*i+1], P_i[3*i+2]};
    leg_pose_body(i+1,Pi,ud_temp,step,1);   //完成各腿的舵机目标角度的计算
  }
  se.set_angles(idlist, angle_i, step, 12);   //控制各条腿的舵机完成躯干平移动作
  delay(10*step);
  Serial.println("完成躯干平移动作");
}

void rotate_body(float XYZ[3], int ud_temp, int step)
//    功能说明：
//        案例1：如果设想的目标位置是需要先绕X轴转30°，再绕Z轴转-20°得到。XYZ=[30,0,-20]这样设置即可控制机器人直接运行到目标姿态；
//        案例2：如果设想的目标位置是需要先绕Z轴转-20°，再绕X轴转30°，则需要分两此调用此函数。
//        第一次：XYZ=[0,0,-20]，第二次：XYZ=[30,0,0].因为此函数是按照依次绕X、Y、Z轴旋转的顺序计算的。
//    输入项：
//        XYZ:躯干绕着躯干坐标系各轴线旋转的角度，逆时针为正，单位为度；
//        ud_temp:0对应理论模型中的α形态（默认形态），其它对应β形态（可用于翻着爬行或其它需求）
//        step：速度，1最快，数值越大速度越慢
{
  float rx = -XYZ[0] * PI / 180;
  float ry = -XYZ[1] * PI / 180;    //绕各轴旋转的角度（如果绕多轴旋转，按照X、Y、Z的顺序）
  float rz = -XYZ[2] * PI / 180;    //注意要转换成弧度制。因为XYZ描述的是躯干相对足尖（地面）运动，rx,ry,rz描述的是足尖相对躯干运动，两者等大反向，所以要添加负号
  for(int i=0;i<4;i++)
  {
    P_i[3*i] = P_i[3*i] * cos(ry)*cos(rz) - P_i[3*i+1] *cos(ry)*sin(rz) + P_i[3*i+2] * sin(ry);    //计算i+1号腿对应足尖的的X目标坐标
    P_i[3*i+1] = P_i[3*i] * (cos(rx)*sin(rz)+cos(rz)*sin(rx)*sin(ry)) + P_i[3*i+1] * (cos(rx)*cos(rz)-sin(rx)*sin(ry)*sin(rz)) - P_i[3*i+2] *cos(ry)*sin(rx);   //计算i+1号腿对应足尖的的Y目标坐标
    P_i[3*i+2] = P_i[3*i] * (sin(rx)*sin(rz)-cos(rx)*cos(rz)*sin(ry)) + P_i[3*i+1] * (cos(rz)*sin(rx)+cos(rx)*sin(ry)*sin(rz)) + P_i[3*i+2] *cos(rx)*cos(ry);   //计算i+1号腿对应足尖的的Z目标坐标
    float Pi[3] = {P_i[3*i], P_i[3*i+1], P_i[3*i+2]};
    leg_pose_body(i+1, Pi, ud_temp, step, 1);   //完成各腿的舵机目标角度的计算
    delay(100);
  }
  se.set_angles(idlist, angle_i, step, 12);   //控制各条腿的舵机完成躯干旋转动作
  delay(10*step);
  Serial.println("完成躯干旋转动作");
}

void intermittent_forward(int length, int height, int h, int w, int step, int n)
//输入项：
//    length：一个周期前进距离=迈腿距离=单次躯干平移距离*2；
//    height：迈腿高度
//    h:行走时躯干中心点高度（注意不是躯干最低点）
//    w：两侧足尖间距
//    step：运动速度相关参数，1最快，数值越大越慢
//    n：执行n次
{
  int x = w / 2;    //足尖距离原心横向距离
  int y = 150;    //足尖前后移动中间点，距离原点的纵向距离
  float k1 = pow((P_i[0] + x), 2) + pow((P_i[1] - (length / 2 + y)), 2) + pow((P_i[2] + h), 2);   //判断是否需要调整到“第一步”初始形态。
  float k2 = pow((P_i[0] - x), 2) + pow((P_i[1] - y), 2) + pow((P_i[2] + h), 2);                  //通过计算当前各足尖位置与目标足尖位置的平方和判断相差情况
  float k3 = pow((P_i[0] + x), 2) + pow((P_i[1] + (length / 2 + y)), 2) + pow((P_i[2] + h), 2);
  float k4 = pow((P_i[0] - x), 2) + pow((P_i[1] + y), 2) + pow((P_i[2] + h), 2);
  if((k1 + k2 + k3 + k4) > 10)    //数值设置越小，越容易触发运动到标准姿态再开始行走
  {
    float Pi1[3] = {-x, -length / 2 + y, -h};
    float Pi2[3] = {x, y, -h};
    float Pi3[3] = {-x, -length / 2 - y, -h};
    float Pi4[3] = {x, -y, -h};
    leg_pose_body(1, Pi1, 0, 100, 1);
    leg_pose_body(2, Pi2, 0, 100, 1);
    leg_pose_body(3, Pi3, 0, 100, 1);
    leg_pose_body(4, Pi4, 0, 100, 1);
    se.set_angles(idlist, angle_i, step, 12);   //所有关节同时运动到目标角度
    delay(200);
  }
  for(int i=0;i<n;i++)    //每一步，足尖轨迹都是一个平行于Y-O-Z平面的矩形
  {
    //完成第一步
    float Pi11[3] = {-x, -length / 2 - y, -h + height};
    float Pi12[3] = {-x, length / 2 - y, -h + height};
    float Pi13[3] = {-x, length / 2 - y, -h};
    leg_pose_body(3, Pi11, 0, step, 0);  //抬腿
    leg_pose_body(3, Pi12, 0, step, 0);  //向前迈腿
    leg_pose_body(3, Pi13, 0, step, 0);  //落腿
    //完成第二步
    float Pi21[3] = {-x, -length / 2 + y, -h + height};
    float Pi22[3] = {-x, length / 2 + y, -h + height};
    float Pi23[3] = {-x, length / 2 + y, -h};
    leg_pose_body(1, Pi21, 0, step, 0);  //抬腿
    leg_pose_body(1, Pi22, 0, step, 0);  //向前迈腿
    leg_pose_body(1, Pi23, 0, step, 0);  //落腿
    //完成第三步
    float XYZ3[3] = {0, length / 2, 0};
    move_body(XYZ3, 0, step * 3);   //因为躯干移动速度过快容易翻倒，所以step乘以一个系数，让此动作慢一些
    //完成第四步
    float Pi41[3] = {x, -length / 2 - y, -h + height};
    float Pi42[3] = {x, length / 2 - y, -h + height};
    float Pi43[3] = {x, length / 2 - y, -h};
    leg_pose_body(4, Pi41, 0, step, 0);  //抬腿
    leg_pose_body(4, Pi42, 0, step, 0);  //向前迈腿
    leg_pose_body(4, Pi43, 0, step, 0);  //落腿
    //完成第五步
    float Pi51[3] = {x, -length / 2 + y, -h + height};
    float Pi52[3] = {x, length / 2 + y, -h + height};
    float Pi53[3] = {x, length / 2 + y, -h};
    leg_pose_body(2, Pi51, 0, step, 0);  //抬腿
    leg_pose_body(2, Pi52, 0, step, 0);  //向前迈腿
    leg_pose_body(2, Pi53, 0, step, 0);  //落腿
    //完成第六步
    float XYZ6[3] = {0, length / 2, 0};
    move_body(XYZ6, 0, step * 3);   //因为躯干移动速度过快容易翻倒，所以step乘以一个系数，让此动作慢一些
  }
}

void trot_forward(int length, int height, int h, int w, int step, int n)
//输入项：
//    length：一个周期前进距离=迈腿距离*2；
//    height：迈腿高度
//    h:行走时躯干中心点高度（注意不是躯干最低点）
//    w：两侧足尖间距
//    step：运动速度相关参数，1最快，数值越大越慢
//    n：执行n次
{
  int x = w / 2;    //足尖距离原心横向距离
  int y = 120;    //足尖前后移动中间点，距离原点的纵向距离
  float k1 = pow((P_i[0] + x), 2) + pow((P_i[1] - (length / 2 + y)), 2) + pow((P_i[2] + h), 2);   //判断是否需要调整到“第一步”初始形态。
  float k2 = pow((P_i[0] - x), 2) + pow((P_i[1] - (-length / 2 + y)), 2) + pow((P_i[2] + h), 2);  //通过计算当前各足尖位置与目标足尖位置的平方和判断相差情况
  float k3 = pow((P_i[0] + x), 2) + pow((P_i[1] + (-length / 2 - y)), 2) + pow((P_i[2] + h), 2);
  float k4 = pow((P_i[0] - x), 2) + pow((P_i[1] + (length / 2 - y)), 2) + pow((P_i[2] + h), 2);
  if((k1 + k2 + k3 + k4) > 10)    //数值设置越小，越容易触发运动到标准姿态再开始行走
  {
    float Pi1[3] = {-x, length / 2 + y, -h};
    float Pi2[3] = {x, -length / 2 + y, -h};
    float Pi3[3] = {-x, -length / 2 - y, -h};
    float Pi4[3] = {x, length / 2 - y, -h};
    leg_pose_body(1, Pi1, 0, 100, 1);
    leg_pose_body(2, Pi2, 0, 100, 1);
    leg_pose_body(3, Pi3, 0, 100, 1);
    leg_pose_body(4, Pi4, 0, 100, 1);
    se.set_angles(idlist, angle_i, step, 12);   //所有关节同时运动到目标角度
    delay(200);
  }
  for(int i=0;i<n;i++)
  {
    //完成第一步
    float Pi12[3] = {x, -length / 2 + y, -h + height};
    float Pi13[3] = {-x, -length / 2 - y, -h + height};
    leg_pose_body(2, Pi12, 0, 100, 1);    //2腿抬起
    leg_pose_body(3, Pi13, 0, 100, 1);    //3腿抬起
    se.set_angles(idlist, angle_i, 1, 12);    //所有关节同时运动到目标角度
    delay(100);  //确保舵机运动到位
    float Pi21[3] = {-x, -length / 2 + y, -h};
    float Pi24[3] = {x, -length / 2 - y, -h};
    float Pi22[3] = {x, length / 2 + y, -h + height};
    float Pi23[3] = {-x, length / 2 - y, -h + height};
    leg_pose_body(1, Pi21, 0, 100, 1);    //1腿后蹬
    leg_pose_body(4, Pi24, 0, 100, 1);    //4腿后蹬
    leg_pose_body(2, Pi22, 0, 100, 1);    //2腿前伸
    leg_pose_body(3, Pi23, 0, 100, 1);    //3腿前伸
    se.set_angles(idlist, angle_i, step, 12);    //所有关节同时运动到目标角度
    delay(10*step);  //确保舵机运动到位
    float Pi32[3] = {x, length / 2 + y, -h};
    float Pi33[3] = {-x, length / 2 - y, -h};
    leg_pose_body(2, Pi32, 0, 100, 1);    //2腿落下
    leg_pose_body(3, Pi33, 0, 100, 1);    //3腿落下
    se.set_angles(idlist, angle_i, 5, 12);    //所有关节同时运动到目标角度
    delay(100);  //确保舵机运动到位
    //完成第二步
    float Pi41[3] = {-x, -length / 2 + y, -h + height};
    float Pi44[3] = {x, -length / 2 - y, -h + height};
    leg_pose_body(1, Pi41, 0, 100, 1);    //1腿抬起
    leg_pose_body(4, Pi44, 0, 100, 1);    //4腿抬起
    se.set_angles(idlist, angle_i, 1, 12);    //所有关节同时运动到目标角度
    delay(100);  //确保舵机运动到位
    float Pi52[3] = {x, -length / 2 + y, -h};
    float Pi53[3] = {-x, -length / 2 - y, -h};
    float Pi51[3] = {-x, length / 2 + y, -h + height};
    float Pi54[3] = {x, length / 2 - y, -h + height};
    leg_pose_body(2, Pi52, 0, 100, 1);    //2腿后蹬
    leg_pose_body(3, Pi53, 0, 100, 1);    //3腿后蹬
    leg_pose_body(1, Pi51, 0, 100, 1);    //1腿前伸
    leg_pose_body(4, Pi54, 0, 100, 1);    //4腿前伸
    se.set_angles(idlist, angle_i, step, 12);    //所有关节同时运动到目标角度
    delay(10*step);  //确保舵机运动到位
    float Pi61[3] = {-x, length / 2 + y, -h};
    float Pi64[3] = {x, length / 2 - y, -h};
    leg_pose_body(1, Pi61, 0, 100, 1);    //1腿落下
    leg_pose_body(4, Pi64, 0, 100, 1);    //4腿落下
    se.set_angles(idlist, angle_i, 5, 12);    //所有关节同时运动到目标角度
    delay(100);  //确保舵机运动到位
  }
}

void spin(float angle, int height, int h, int step, int n)
//输入项：
//    angle：一个周期旋转角度
//    height：迈腿高度
//    h:躯干中心点高度（注意不是躯干最低点）
//    step：运动速度相关参数，1最快，数值越大越慢
//    n：执行n次
{
  int x = 150;    //初始姿态足尖距离原点的横向距离
  int y = 150;    //初始姿态足尖距离原点的纵向距离
  float k1 = pow((P_i[0] + x), 2) + pow((P_i[1] - y), 2) + pow((P_i[2] + h), 2);  //判断是否需要调整到“第一步”初始形态。
  float k2 = pow((P_i[0] - x), 2) + pow((P_i[1] - y), 2) + pow((P_i[2] + h), 2);  //通过计算当前各足尖位置与目标足尖位置的平方和判断相差情况
  float k3 = pow((P_i[0] + x), 2) + pow((P_i[1] + y), 2) + pow((P_i[2] + h), 2);
  float k4 = pow((P_i[0] - x), 2) + pow((P_i[1] + y), 2) + pow((P_i[2] + h), 2);
  if((k1 + k2 + k3 + k4) > 10)    //数值设置越小，越容易触发运动到标准姿态再开始行走
  {
    float Pi1[3] = {-x, y, -h};
    float Pi2[3] = {x, y, -h};
    float Pi3[3] = {-x, -y, -h};
    float Pi4[3] = {x, -y, -h};
    leg_pose_body(1, Pi1, 0, 50, 1);
    leg_pose_body(2, Pi2, 0, 50, 1);
    leg_pose_body(3, Pi3, 0, 50, 1);
    leg_pose_body(4, Pi4, 0, 50, 1);
    se.set_angles(idlist, angle_i, step, 12);   //所有关节同时运动到目标角度
    delay(10*step);
  }
  float a = atan2(x,y);   //足尖与原点连线与Y轴的夹角，弧度制
  float R = pow((pow(x, 2) + pow(y, 2)), 0.5);    //足尖到原点的距离
  float x2 = R * sin(angle / 360 * PI + a);   //迈腿后足尖到Y轴的距离，注意是距离不是坐标！
  float y2 = R * cos(angle / 360 * PI + a);   //迈腿后足尖到X轴的距离，注意是距离不是坐标！
  for(int i=0;i<n;i++)
  {
    //完成第一步
    float Pi11[3] = {-x, y, -h + height};
    float Pi14[3] = {x, -y, -h + height};
    leg_pose_body(1, Pi11, 0, 100, 1);    //1腿抬起
    leg_pose_body(4, Pi14, 0, 100, 1);    //4腿抬起
    se.set_angles(idlist, angle_i, 1, 12);    //所有关节同时运动到目标角度
    delay(100);  //确保舵机运动到位
    float Pi22[3] = {x2, y2, -h};
    float Pi23[3] = {-x2, -y2, -h};
    float Pi21[3] = {-x2, y2, -h + height};
    float Pi24[3] = {x2, -y2, -h + height};
    leg_pose_body(2, Pi22, 0, 100, 1);    //2腿后蹬
    leg_pose_body(3, Pi23, 0, 100, 1);    //3腿后蹬
    leg_pose_body(1, Pi21, 0, 100, 1);    //1腿前伸
    leg_pose_body(4, Pi24, 0, 100, 1);    //4腿前伸
    se.set_angles(idlist, angle_i, step, 12);    //所有关节同时运动到目标角度
    delay(10*step);  //确保舵机运动到位
    float Pi31[3] = {-x2, y2, -h};
    float Pi34[3] = {x2, -y2, -h};
    leg_pose_body(1, Pi31, 0, 100, 1);    //1腿落下
    leg_pose_body(4, Pi34, 0, 100, 1);    //4腿落下
    se.set_angles(idlist, angle_i, 20, 12);    //所有关节同时运动到目标角度
    delay(200);  //确保舵机运动到位
    //完成第二步
    float Pi42[3] = {x2, y2, -h + height};
    float Pi43[3] = {-x2, -y2, -h + height};
    leg_pose_body(2, Pi42, 0, 100, 1);    //2腿抬起
    leg_pose_body(3, Pi43, 0, 100, 1);    //3腿抬起
    se.set_angles(idlist, angle_i, 1, 12);    //所有关节同时运动到目标角度
    delay(100);  //确保舵机运动到位
    float Pi51[3] = {-x, y, -h};
    float Pi54[3] = {x, -y, -h};
    float Pi52[3] = {x, y, -h + height};
    float Pi53[3] = {-x, -y, -h + height};
    leg_pose_body(1, Pi51, 0, 100, 1);    //1腿后蹬
    leg_pose_body(4, Pi54, 0, 100, 1);    //4腿后蹬
    leg_pose_body(2, Pi52, 0, 100, 1);    //2腿前伸
    leg_pose_body(3, Pi53, 0, 100, 1);    //3腿前伸
    se.set_angles(idlist, angle_i, step, 12);    //所有关节同时运动到目标角度
    delay(10*step);  //确保舵机运动到位
    float Pi62[3] = {x, y, -h};
    float Pi63[3] = {-x, -y, -h};
    leg_pose_body(2, Pi62, 0, 100, 1);    //2腿落下
    leg_pose_body(3, Pi63, 0, 100, 1);    //3腿落下
    se.set_angles(idlist, angle_i, 20, 12);    //所有关节同时运动到目标角度
    delay(200);  //确保舵机运动到位
  }
}

void setup()
{
  Serial.begin(115200);  // 打开串口，设置波特率为115200 bps
  spin(45, 20, 60, 10, 2);   //控制机器人以转弯步态运动
}

void loop()//Arduino的循环语句
{
}
