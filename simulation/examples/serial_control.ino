#include <servo_A15_ST_LC_arduino_lib_DR.h>
A15_ST_LC se(0);
int ids[12]={1,2,3,4,5,6,7,8,9,10,11,12};
float angle_0[12]={150.1,129,138.1,134.6,137.8,137.8,135,137.2,127.4,124.2,128,141};
float neutral[12];

void setup(){
  Serial.begin(115200);
  Serial.setTimeout(1000);
  for(int i=0;i<12;i++)neutral[i]=se.get_state(i+1,2,0);
  Serial.println("串口控制就绪：发送 home、read，或 servo ID 角度（例如 servo 1 160）");
}

void loop(){
  if(Serial.available()){
    String command=Serial.readStringUntil('\n');
    command.trim();
    if(command=="home"){
      se.set_angles(ids,neutral,80,12);
      Serial.println("OK home");
    }else if(command=="read"){
      for(int i=1;i<=12;i++){
        Serial.print("ID ");Serial.print(i);Serial.print(": ");
        Serial.println(se.get_state(i,2,0));
      }
    }else if(command.startsWith("servo ")){
      int separator=command.indexOf(' ');
      String args=command.substring(separator+1);
      int id=args.toInt();separator=args.indexOf(' ');
      if(id>=1&&id<=12&&separator>0){
        float angle=args.substring(separator+1).toFloat();
        se.set_angle(id,angle,50);Serial.println("OK servo");
      }else Serial.println("格式：servo ID 角度；ID 为 1–12");
    }else{
      Serial.print("未知命令：");Serial.println(command);
    }
  }
  delay(5);
}
