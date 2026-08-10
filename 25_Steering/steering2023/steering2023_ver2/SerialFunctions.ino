/*シリアル通信関係の関数まとめ*/

#include "property.h"
#include "pitch.h"


extern ServoSet rudder;
extern ServoSet elevator;
extern SO1602Class lcd;


//シリアル入力から数値を抜き出す関数
int pickup_int_from_Serial(){
  int val = 0;
  byte buf;
  
  while(Serial.available()) {
    
    buf = Serial.read();
    
    if(buf == '\r' || buf == '\n') return val;
      
    if('0' <= buf && buf <= '9'){
      buf &= 0b0001111;
      val = val * 10 + buf;
    }
  }
  
  return val;
}


//シリアル入力から舵角情報を更新する関数
void update_steer_info_from_Serial(){
  byte buf = 0;
  buf = Serial.read();

  switch(buf){
    case 'r': buf = Serial.read();
              if (buf == 'u') {
                update_steer_info(&rudder, UP, pickup_int_from_Serial());
              }
              else if (buf == 'n') {
                update_steer_info(&rudder, NEUTRAL, pickup_int_from_Serial());
              }
              else if (buf == 'd') {
                update_steer_info(&rudder, DOWN, pickup_int_from_Serial());
              }
              else Serial.println("\n[ERROR] could not find such command...");
              break;

    case 'e': buf = Serial.read();
              if (buf == 'u') {
                update_steer_info(&elevator, UP, pickup_int_from_Serial());
              }
              else if (buf == 'n') {
                update_steer_info(&elevator, NEUTRAL, pickup_int_from_Serial());
              }
              else if (buf == 'd') {
                update_steer_info(&elevator, DOWN, pickup_int_from_Serial());
              }
              else Serial.println("\n[ERROR] could not find such command...");
              break;

    default:  Serial.println("\n[ERROR] could not find such command...");
              break;
  }
}


//舵角情報を表示する関数
void print_steer_info(ServoSet* servo_p){

  switch(servo_p->name){
      case RUDDER:    Serial.println("\n[RUDDER]");
                      break;
      case ELEVATOR:  Serial.println("\n[ELEVATOR]");
                      break;
      default:        Serial.println("\n[ERROR] could not find such name...");
                      break;
  }

  Serial.print(" up_val      : "); Serial.println(servo_p->up_val);
  Serial.print(" neutral_val : "); Serial.println(servo_p->neutral_val);
  Serial.print(" down_val    : "); Serial.println(servo_p->down_val);
}
