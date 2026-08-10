//操舵関係の関数

#include "property.h"
#include "pitch.h"


extern ServoSet rudder;
extern ServoSet elevator;

static int sanitize_pulse_value(int pulse_val, int min_val, int max_val, int default_val) {
  if (pulse_val < min_val || pulse_val > max_val) return default_val;
  return pulse_val;
}

//EEPROMから舵角情報を読み込む関数
void load_EEPROM(ServoSet* servo_p){
  int up_low = EEPROM.read(servo_p->eepromAddress_up_low);
  int up_high = EEPROM.read(servo_p->eepromAddress_up_high);
  int neutral_low = EEPROM.read(servo_p->eepromAddress_neutral_low);
  int neutral_high = EEPROM.read(servo_p->eepromAddress_neutral_high);
  int down_low = EEPROM.read(servo_p->eepromAddress_down_low);
  int down_high = EEPROM.read(servo_p->eepromAddress_down_high);

  int up_raw = up_low + (up_high << 8);
  int neutral_raw = neutral_low + (neutral_high << 8);
  int down_raw = down_low + (down_high << 8);

  int neutral_default = (servo_p->pulse_min_val + servo_p->pulse_max_val) / 2;
  servo_p->up_val = sanitize_pulse_value(up_raw, servo_p->pulse_min_val, servo_p->pulse_max_val, servo_p->pulse_max_val);
  servo_p->neutral_val = sanitize_pulse_value(neutral_raw, servo_p->pulse_min_val, servo_p->pulse_max_val, neutral_default);
  servo_p->down_val = sanitize_pulse_value(down_raw, servo_p->pulse_min_val, servo_p->pulse_max_val, servo_p->pulse_min_val);

  if (servo_p->name == ELEVATOR) {
    int trim_up_low = EEPROM.read(servo_p->eepromAddress_trim_up_low);
    int trim_up_high = EEPROM.read(servo_p->eepromAddress_trim_up_high);
    int trim_down_low = EEPROM.read(servo_p->eepromAddress_trim_down_low);
    int trim_down_high = EEPROM.read(servo_p->eepromAddress_trim_down_high);
    int trim_up_raw = trim_up_low + (trim_up_high << 8);
    int trim_down_raw = trim_down_low + (trim_down_high << 8);
    servo_p->trim_up_val = sanitize_pulse_value(trim_up_raw, servo_p->pulse_min_val, servo_p->pulse_max_val, servo_p->neutral_val);
    servo_p->trim_down_val = sanitize_pulse_value(trim_down_raw, servo_p->pulse_min_val, servo_p->pulse_max_val, servo_p->neutral_val);
  }

  Serial.print(" load up_val : "); Serial.println(servo_p->pulse_min_val + servo_p->pulse_max_val - servo_p->up_val);
  Serial.print(" load neutral_val : "); Serial.println(servo_p->pulse_min_val + servo_p->pulse_max_val - servo_p->neutral_val);
  Serial.print(" load down_val : "); Serial.println(servo_p->pulse_min_val + servo_p->pulse_max_val - servo_p->down_val);
  if (servo_p->name == ELEVATOR) {
    Serial.print(" load trim_up_val : "); Serial.println(servo_p->pulse_min_val + servo_p->pulse_max_val - servo_p->trim_up_val);
    Serial.print(" load trim_down_val : "); Serial.println(servo_p->pulse_min_val + servo_p->pulse_max_val - servo_p->trim_down_val);
  }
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

  if (servo_p->name == ELEVATOR) {
    byte trim_up_low = servo_p->trim_up_val;
    byte trim_up_high = servo_p->trim_up_val >> 8;
    byte trim_down_low = servo_p->trim_down_val;
    byte trim_down_high = servo_p->trim_down_val >> 8;
    EEPROM.write(servo_p->eepromAddress_trim_up_low, trim_up_low);
    EEPROM.write(servo_p->eepromAddress_trim_up_high, trim_up_high);
    EEPROM.write(servo_p->eepromAddress_trim_down_low, trim_down_low);
    EEPROM.write(servo_p->eepromAddress_trim_down_high, trim_down_high);
  }

  EEPROM.commit();
}


//舵角情報を更新する関数
void update_steer_info(ServoSet* servo_p, int which_und, int pulse_val){

switch(servo_p->name){
 case RUDDER: Serial.println("\nupdating RUDDER!!");
              break;
 case ELEVATOR: Serial.println("\nupdating ELEVATOR!!");
              break;
 default:Serial.println("\n[ERROR] could not find such steer...");
              break;
 }

// 舵角情報の更新(安全化処理)
switch(which_und){
  case UP:
    servo_p->up_val = constrain(pulse_val, servo_p->pulse_min_val, servo_p->pulse_max_val);
    break;
  case NEUTRAL:
    servo_p->neutral_val = constrain(pulse_val, servo_p->pulse_min_val, servo_p->pulse_max_val);
    if (servo_p->name == ELEVATOR) servo_p->trim_mode = NEUTRAL; // トリム固定を解除
    break;
  case DOWN:
    servo_p->down_val = constrain(pulse_val, servo_p->pulse_min_val, servo_p->pulse_max_val);
    break;
  case TRIMUP:
    if (servo_p->name == ELEVATOR) {
      servo_p->trim_up_val = constrain(pulse_val, servo_p->pulse_min_val, servo_p->pulse_max_val);
      servo_p->trim_mode = TRIMUP; // トリムアップ固定
    }
    break;
  case TRIMDOWN:
    if (servo_p->name == ELEVATOR) {
      servo_p->trim_down_val = constrain(pulse_val, servo_p->pulse_min_val, servo_p->pulse_max_val);
      servo_p->trim_mode = TRIMDOWN; // トリムダウン固定
    }
    break;
  default:
    Serial.println("[ERROR] could not find such input mode...");
    break;
}

  //調整後の操舵情報を表示
  print_steer_info(&rudder);
  print_steer_info(&elevator);

  //調整後の値をEEPROMに上書き
  store_EEPROM(servo_p);
}


//尾翼を動かす関数(ラダー用)
int move_rudder(ServoSet* servo_p, int input_val){
  int input_neutral_min_val = 0; //ジョイスティックのニュートラル時の入力値 - 遊び の値
  int input_neutral_max_val = 0; //ジョイスティックのニュートラル時の入力値 + 遊び の値
  int pulse_val = 0; //サーボモーターに送信する信号のパルス値

  input_neutral_min_val = servo_p->input_neutral_val - servo_p->input_neutral_margin_val;
  input_neutral_max_val = servo_p->input_neutral_val + servo_p->input_neutral_margin_val;
  
  if (input_val <= input_neutral_min_val){
    pulse_val = map(input_val, servo_p->input_min_val, input_neutral_min_val, servo_p->down_val, servo_p->neutral_val);
  }
  else if (input_val > input_neutral_min_val && input_val < input_neutral_max_val){
    pulse_val = servo_p->neutral_val;
  }
  else if (input_val >= input_neutral_max_val){
    pulse_val = map(input_val, input_neutral_max_val, servo_p->input_max_val, servo_p->neutral_val, servo_p->up_val);
  }
  //Serial.println(input_val);
  
  servo_p->handler.writeMicroseconds(pulse_val);

  // ログ用グローバルにセット
  if (servo_p->name == RUDDER) {
    last_rudder_pulse = pulse_val;
    last_rudder_input = input_val;
  }

  return (pulse_val);
}


//エレベーターを動かす関数(トリム機構付き)
int move_elevator(ServoSet* servo_p, int input_val){
  //トリムスイッチの読み取り、ボタン優先、次にシリアルで固定した状態を使用
  bool trim_up_pressed   = (digitalRead(TRIM_UP_PIN) == LOW);
  bool trim_down_pressed = (digitalRead(TRIM_DOWN_PIN) == LOW);
  
  int neutral_val_used;
  if (trim_up_pressed && !trim_down_pressed) {
    neutral_val_used = servo_p->trim_up_val;          // ボタン優先
  } else if (!trim_up_pressed && trim_down_pressed) {
    neutral_val_used = servo_p->trim_down_val;        // ボタン優先
  } else if (servo_p->trim_mode == TRIMUP) {
    neutral_val_used = servo_p->trim_up_val;          // シリアルで固定中
  } else if (servo_p->trim_mode == TRIMDOWN) {
    neutral_val_used = servo_p->trim_down_val;        // シリアルで固定中
  } else {
    neutral_val_used = servo_p->neutral_val;          // 通常
  }

  int input_neutral_min_val = servo_p->input_neutral_val - servo_p->input_neutral_margin_val;
  int input_neutral_max_val = servo_p->input_neutral_val + servo_p->input_neutral_margin_val;
  int pulse_val = 0; //サーボモーターに送信する信号のパルス値

  if (input_val <= input_neutral_min_val){
    pulse_val = map(input_val, servo_p->input_min_val, input_neutral_min_val, servo_p->down_val, neutral_val_used);
  }
  else if (input_val > input_neutral_min_val && input_val < input_neutral_max_val){
    pulse_val = neutral_val_used;
  }
  else if (input_val >= input_neutral_max_val){
    pulse_val = map(input_val, input_neutral_max_val, servo_p->input_max_val, neutral_val_used, servo_p->up_val);
  }
  //Serial.println(pulse_val);
  
  servo_p->handler.writeMicroseconds(pulse_val);

  // ログ用グローバルにセット
  if (servo_p->name == ELEVATOR) {
    last_elevator_pulse = pulse_val;
    last_elevator_input = input_val;
  }

  return (pulse_val);
}
