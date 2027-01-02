//シリアル通信関係の関数

#include "property.h"
#include "pitch.h"


extern ServoSet rudder;
extern ServoSet elevator;

#define SERIAL_CMD_BUF_SIZE 32
#define SERIAL_IDLE_FINALIZE_MS 30

//シリアルで入力したパルス値を反転する関数
int invert_serial_pulse(ServoSet* servo_p, int pulse_val){
  return (servo_p->pulse_min_val + servo_p->pulse_max_val - pulse_val);
}

static bool parse_positive_int(const char* s, int start_idx, int* out_val){
  int val = 0;
  bool has_digit = false;

  for (int i = start_idx; s[i] != '\0'; i++) {
    if ('0' <= s[i] && s[i] <= '9') {
      has_digit = true;
      val = val * 10 + (s[i] - '0');
    }
    else {
      return false;
    }
  }

  if (!has_digit) return false;
  *out_val = val;
  return true;
}

static void apply_serial_command(const char* cmd){
  int pulse_val = 0;

  // スティックの測定中は、何が送られてきても中止だけする(舵角の設定などは実行しない)
  if (joystick_calibration_active()) {
    joystick_calibration_cancel("シリアルで入力があった");
    return;
  }

  // "jcal" : スティックの中立と両端を測って保存する
  // (打ち間違いや文字化けで始まらないように、ほかのコマンドより長くしてある)
  if (strcmp(cmd, "jcal") == 0) {
    joystick_calibration_start();
    return;
  }

  // "jreset" : 保存したスティックの値を消して、プログラムに書いてある値に戻す
  if (strcmp(cmd, "jreset") == 0) {
    joystick_calibration_reset();
    return;
  }

  // "st" : 舵角情報と近藤サーボとの通信状態を表示
  if (cmd[0] == 's' && cmd[1] == 't' && cmd[2] == '\0') {
    print_steer_info(&rudder);
    print_steer_info(&elevator);
    print_joystick_info();
    ics_print_status(&rudder);
    ics_print_status(&elevator);
    return;
  }

  // "ck" : 起動時チェックを最初からやり直す
  if (cmd[0] == 'c' && cmd[1] == 'k' && cmd[2] == '\0') {
    selfcheck_restart();
    return;
  }

  if (cmd[0] == 'r') {
    if (!parse_positive_int(cmd, 2, &pulse_val)) {
      Serial.println("\n[ERROR] invalid numeric value...");
      return;
    }

    if (cmd[1] == 'r' || cmd[1] == 'u') { // rr(right) または ru(up)
      update_steer_info(&rudder, UP, invert_serial_pulse(&rudder, pulse_val));
      return;
    }
    if (cmd[1] == 'n') {
      update_steer_info(&rudder, NEUTRAL, invert_serial_pulse(&rudder, pulse_val));
      return;
    }
    if (cmd[1] == 'l' || cmd[1] == 'd') { // rl(left) または rd(down)
      update_steer_info(&rudder, DOWN, invert_serial_pulse(&rudder, pulse_val));
      return;
    }
  }

  if (cmd[0] == 'e') {
    if (cmd[1] == 't' && (cmd[2] == 'u' || cmd[2] == 'd')) {
      if (!parse_positive_int(cmd, 3, &pulse_val)) {
        Serial.println("\n[ERROR] invalid numeric value...");
        return;
      }

      if (cmd[2] == 'u') {
        update_steer_info(&elevator, TRIMUP, invert_serial_pulse(&elevator, pulse_val));
      }
      else {
        update_steer_info(&elevator, TRIMDOWN, invert_serial_pulse(&elevator, pulse_val));
      }
      return;
    }

    if (!parse_positive_int(cmd, 2, &pulse_val)) {
      Serial.println("\n[ERROR] invalid numeric value...");
      return;
    }

    if (cmd[1] == 'u') {
      // エレベーターは機構(あるいはジョイスティック)の向きの都合でUP/DOWNが逆転しているため入れ替える
      update_steer_info(&elevator, DOWN, invert_serial_pulse(&elevator, pulse_val));
      return;
    }
    if (cmd[1] == 'n') {
      update_steer_info(&elevator, NEUTRAL, invert_serial_pulse(&elevator, pulse_val));
      return;
    }
    if (cmd[1] == 'd') {
      // エレベーターは機構(あるいはジョイスティック)の向きの都合でUP/DOWNが逆転しているため入れ替える
      update_steer_info(&elevator, UP, invert_serial_pulse(&elevator, pulse_val));
      return;
    }
  }

  Serial.println("\n[ERROR] could not find such command...");
}


void update_steer_info_from_Serial(){
  static char cmd_buf[SERIAL_CMD_BUF_SIZE];
  static int cmd_idx = 0;
  static unsigned long last_rx_ms = 0;

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    last_rx_ms = millis();

    if (c == '\r') continue;

    if (c == '\n') {
      if (cmd_idx > 0) {
        cmd_buf[cmd_idx] = '\0';
        apply_serial_command(cmd_buf);
        cmd_idx = 0;
      }
      continue;
    }

    if (cmd_idx < SERIAL_CMD_BUF_SIZE - 1) {
      cmd_buf[cmd_idx++] = c;
    }
    else {
      cmd_idx = 0;
      Serial.println("\n[ERROR] command is too long...");
    }
  }

  if (cmd_idx > 0 && millis() - last_rx_ms >= SERIAL_IDLE_FINALIZE_MS) {
    cmd_buf[cmd_idx] = '\0';
    apply_serial_command(cmd_buf);
    cmd_idx = 0;
  }
}

//舵角情報を表示する関数
void print_steer_info(ServoSet* servo_p){

  switch(servo_p->name){
        case RUDDER:   
           Serial.println("\n[RUDDER]");
           Serial.print(" right_val   : "); Serial.println(invert_serial_pulse(servo_p, servo_p->up_val));
           Serial.print(" neutral_val : "); Serial.println(invert_serial_pulse(servo_p, servo_p->neutral_val));
           Serial.print(" left_val    : "); Serial.println(invert_serial_pulse(servo_p, servo_p->down_val));
           break;
      case ELEVATOR:  
         Serial.println("\n[ELEVATOR]");
         Serial.print(" up_val      : "); Serial.println(invert_serial_pulse(servo_p, servo_p->down_val));
         Serial.print(" neutral_val : "); Serial.println(invert_serial_pulse(servo_p, servo_p->neutral_val));
         Serial.print(" down_val    : "); Serial.println(invert_serial_pulse(servo_p, servo_p->up_val));
         Serial.print(" trim_up_val : "); Serial.println(invert_serial_pulse(servo_p, servo_p->trim_up_val));
         Serial.print(" trim_down_val    : "); Serial.println(invert_serial_pulse(servo_p, servo_p->trim_down_val));
         Serial.print(" trim_mode   : ");
         if (servo_p->trim_mode == TRIMUP)        Serial.println("TRIMUP (fixed)");
         else if (servo_p->trim_mode == TRIMDOWN) Serial.println("TRIMDOWN (fixed)");
         else                                     Serial.println("NEUTRAL (not fixed)");
        break;
      default:        Serial.println("\n[ERROR] could not find such name...");
                      break;
  }


}
