/*操舵関係の関数まとめ*/

#include "property.h"
#include "pitch.h"


extern ServoSet rudder;
extern ServoSet elevator;
extern SO1602Class lcd;


//zから舵角情報を読み込む関数
void load_EEPROM(ServoSet* servo_p){
  int up_low = EEPROM.read(servo_p->eepromAddress_up_low);
  int up_high = EEPROM.read(servo_p->eepromAddress_up_high);
  int neutral_low = EEPROM.read(servo_p->eepromAddress_neutral_low);
  int neutral_high = EEPROM.read(servo_p->eepromAddress_neutral_high);
  int down_low = EEPROM.read(servo_p->eepromAddress_down_low);
  int down_high = EEPROM.read(servo_p->eepromAddress_down_high);

  servo_p->up_val = up_low + (up_high << 8);
  servo_p->neutral_val = neutral_low + (neutral_high << 8);
  servo_p->down_val = down_low + (down_high << 8);

  Serial.print(" load up_val : "); Serial.println(servo_p->up_val);
  Serial.print(" load neutral_val : "); Serial.println(servo_p->neutral_val);
  Serial.print(" load down_val : "); Serial.println(servo_p->down_val);
}


//EEPROMに舵角情報を書き込む関数
void store_EEPROM(ServoSet* servo_p){
  byte up_low = servo_p->up_val;
  byte up_high = servo_p->up_val >> 8;
  byte neutral_low = servo_p->neutral_val;
  byte neutral_high = servo_p->neutral_val >> 8;
  byte down_low = servo_p->down_val;
  byte down_high = servo_p->down_val >> 8;

  EEPROM.write(servo_p->eepromAddress_up_low, up_low);
  EEPROM.write(servo_p->eepromAddress_up_high, up_high);
  EEPROM.write(servo_p->eepromAddress_neutral_low, neutral_low);
  EEPROM.write(servo_p->eepromAddress_neutral_high, neutral_high);
  EEPROM.write(servo_p->eepromAddress_down_low, down_low);
  EEPROM.write(servo_p->eepromAddress_down_high, down_high);

  EEPROM.commit();
}


//舵角情報を更新する関数
void update_steer_info(ServoSet* servo_p, int which_und, int pulse_val){
  
  switch(servo_p->name){
    case RUDDER:    Serial.println("\nupdating RUDDER!!");
                    break;
    case ELEVATOR:  Serial.println("\nupdating ELEVATOR!!");
                    break;
    default:        Serial.println("\n[ERROR] could not find such steer...");
                    break;
  }
  
  switch(which_und){
    case UP:        if(pulse_val < servo_p->pulse_min_val) //入力値がサーボのパルス下限値より小さい場合、下限値を代入
                      servo_p->up_val = servo_p->pulse_min_val;
                    else if (pulse_val > servo_p->pulse_max_val) //入力値がサーボのパルス上限値より小さい場合、上限値を代入
                      servo_p->up_val = servo_p->pulse_max_val;
                    else 
                      servo_p->up_val = pulse_val;
                    break;
    case NEUTRAL:   if(pulse_val < servo_p->pulse_min_val) //入力値がサーボのパルス下限値より小さい場合、下限値を代入
                      servo_p->neutral_val = servo_p->pulse_min_val;
                    else if (pulse_val > servo_p->pulse_max_val) //入力値がサーボのパルス上限値より小さい場合、上限値を代入
                      servo_p->neutral_val = servo_p->pulse_max_val;
                    else 
                      servo_p->neutral_val = pulse_val;
                    break;
    case DOWN:      if(pulse_val < servo_p->pulse_min_val) //入力値がサーボのパルス下限値より小さい場合、下限値を代入
                      servo_p->down_val = servo_p->pulse_min_val;
                    else if (pulse_val > servo_p->pulse_max_val) //入力値がサーボのパルス上限値より小さい場合、上限値を代入
                      servo_p->down_val = servo_p->pulse_max_val;
                    else 
                      servo_p->down_val = pulse_val;
                    break;
    default:        Serial.println("[ERROR] could not find such input mode...");
                    break;
  }

  //アップデート後の操舵情報を表示
  print_steer_info(&rudder);
  print_steer_info(&elevator);

  //アップデート後の値をEEPROMに上書き
  store_EEPROM(servo_p);

  //シリアルモニタの使い方を表示
  Serial.println("\n[USAGE]");
  Serial.println(" push following command as,");
  Serial.println(" rudder   : UP/N/DOWN -> [ru/rn/rd]+(number)");
  Serial.println(" elevator : UP/N/DOWN -> [eu/en/ed]+(number)");
  Serial.println(" (Ex) => \"ru1000\" means \"RUDDER, UP, 1000Hz\"");
}


//尾翼を動かす関数
int move_steer(ServoSet* servo_p, int input_val){
  int input_nuetral_min_val = 0; //ジョイスティックのニュートラル時の入力値 - あそび の値
  int input_nuetral_max_val = 0; //ジョイスティックのニュートラル時の入力値 + あそび の値
  int pulse_val = 0; //サーボモーターに送信する信号のパルス幅

  input_nuetral_min_val = servo_p->input_neutral_val - servo_p->input_neutral_margin_val;
  input_nuetral_max_val = servo_p->input_neutral_val + servo_p->input_neutral_margin_val;
  
  if (input_val <= input_nuetral_min_val){
    pulse_val = map(input_val, servo_p->input_min_val, input_nuetral_min_val, servo_p->down_val, servo_p->neutral_val);
  }
  else if (input_val > input_nuetral_min_val && input_val < input_nuetral_max_val){
    pulse_val = servo_p->neutral_val;
  }
  else if (input_val >= input_nuetral_max_val){
    pulse_val = map(input_val, input_nuetral_max_val, servo_p->input_max_val, servo_p->neutral_val, servo_p->up_val);
  }
  //Serial.println(pulse_val);
  
  servo_p->handler.writeMicroseconds(pulse_val);

  return (pulse_val);
}
