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


//==================================================================
// ジョイスティック読み取り(ノイズ除去 + 断線フェイルセーフ付き)
//   1. JOY_SAMPLES 回読んで、最大値と最小値を捨てて平均(スパイクノイズ除去)
//   2. 軽いなまし(1次IIRフィルタ)で細かいふらつきを抑える
//   3. 配線外れ・断線(0付近や4095付近への張り付き)を検出し暴走を防止
//==================================================================
int read_joystick(JoystickInput* joy){
  long sum = 0;
  int min_v = 4095;
  int max_v = 0;

  for (int i = 0; i < JOY_SAMPLES; i++) {
    int v = analogRead(joy->pin);
    sum += v;
    if (v < min_v) min_v = v;
    if (v > max_v) max_v = v;
  }
  int raw = (int)((sum - min_v - max_v) / (JOY_SAMPLES - 2));

#if JOY_FAILSAFE_ENABLE
  // 断線・短絡チェック (極端な0付近または4095付近の異常値が連続した場合)
  if (raw <= JOY_DISCONNECT_MIN || raw >= JOY_DISCONNECT_MAX) {
    if (joy->fail_count < 30000) joy->fail_count++;
    if (!joy->failsafe && joy->fail_count >= JOY_FAIL_COUNT) {
      joy->failsafe = true;
      Serial.print("\n[ALERT] Joystick pin ");
      Serial.print(joy->pin);
      Serial.println(" DISCONNECTED! Neutral Failsafe Activated!");
    }
  } else {
    if (joy->failsafe) {
      joy->failsafe = false;
      Serial.print("\n[INFO] Joystick pin ");
      Serial.print(joy->pin);
      Serial.println(" re-connected. Normal operation resumed.");
    }
    joy->fail_count = 0;
  }

  // フェイルセーフ発動中は中立値(2048)を仮想出力してフル舵角暴走を防止
  if (joy->failsafe) {
    return 2048;
  }
#endif

  // 初回はそのままの値から始める(起動直後にゆっくり動き出さないように)
  if (!joy->initialized) {
    joy->filtered = (long)raw << JOY_IIR_SHIFT;
    joy->initialized = true;
  }
  // filtered は 2^JOY_IIR_SHIFT 倍した値で持っている(整数で精度を落とさないため)
  joy->filtered += raw - (joy->filtered >> JOY_IIR_SHIFT);
  return (int)(joy->filtered >> JOY_IIR_SHIFT);
}


//==================================================================
// トリムスイッチ(チャタリング・ノイズ除去付き)
//   TRIM_DEBOUNCE_MS の間、同じ状態が続いたときだけ「押された/離された」と判定する
//   (DebouncedSwitch 構造体は property.h で定義)
//==================================================================
static DebouncedSwitch trim_up_sw   = {TRIM_UP_PIN,   false, false, 0};
static DebouncedSwitch trim_down_sw = {TRIM_DOWN_PIN, false, false, 0};

void trim_switch_setup(){
  pinMode(TRIM_UP_PIN, INPUT_PULLDOWN);   //離している時やケーブルが抜けた時は LOW(押されていない)になる
  pinMode(TRIM_DOWN_PIN, INPUT_PULLDOWN);
}

static bool read_switch_debounced(DebouncedSwitch* sw){
  bool raw = (digitalRead(sw->pin) == HIGH); //Trim_27 基板は押すと3.3VにつながるのでHIGH
  unsigned long now = millis();

  if (raw != sw->last_raw) {
    sw->last_raw = raw;
    sw->change_ms = now;
  }
  if (raw != sw->pressed && (now - sw->change_ms) >= TRIM_DEBOUNCE_MS) {
    sw->pressed = raw;
  }
  return sw->pressed;
}

//チャタリング除去済みの状態を返す(起動時チェック用。更新は move_elevator で行う)
bool trim_switch_pressed(int which){
  return (which == TRIMUP) ? trim_up_sw.pressed : trim_down_sw.pressed;
}


//ジョイスティック入力値 -> 近藤サーボ ICSポジション値 (3500~11500) への高精度ダイレクト変換
//  従来の整数マイクロ秒(us)に丸める処理をやめ、ICS値(1ステップ = 約0.033度単位)で直接補間。
//  これにより、サーボが5刻みでカクつくことなく、近藤サーボ本来の最高分解能(8000段階)で
//  指先のわずかな動きに合わせて極めて細かく滑らかに動きます。
static int input_to_ics_pos(ServoSet* servo_p, int input_val, int neutral_pulse){
  int input_neutral_min_val = servo_p->input_neutral_val - servo_p->input_neutral_margin_val;
  int input_neutral_max_val = servo_p->input_neutral_val + servo_p->input_neutral_margin_val;

  input_val = constrain(input_val, servo_p->input_min_val, servo_p->input_max_val);

  // 各設定舵角(us)をICSポジション値に換算
  long down_pos    = (long)servo_p->down_val * 5;
  long neutral_pos = (long)neutral_pulse * 5;
  long up_pos      = (long)servo_p->up_val * 5;

  long target_pos;

  if (input_val <= input_neutral_min_val){
    target_pos = map((long)input_val, (long)servo_p->input_min_val, (long)input_neutral_min_val, down_pos, neutral_pos);
  }
  else if (input_val < input_neutral_max_val){
    target_pos = neutral_pos;
  }
  else {
    target_pos = map((long)input_val, (long)input_neutral_max_val, (long)servo_p->input_max_val, neutral_pos, up_pos);
  }

  // サーボごとのリミットパルス範囲(ICS値換算)で保護
  long min_pos = (long)servo_p->pulse_min_val * 5;
  long max_pos = (long)servo_p->pulse_max_val * 5;
  return (int)constrain(target_pos, min_pos, max_pos);
}


//尾翼を動かす関数(ラダー用)
int move_rudder(ServoSet* servo_p, int input_val){
  int ics_pos = input_to_ics_pos(servo_p, input_val, servo_p->neutral_val);

  ics_drive_pos(servo_p, ics_pos); //近藤サーボへ最高分解能(1ステップ刻み)でICS送信

  int pulse_val = (int)(ics_pos / 5); //ログや後方互換用のパルス幅換算値[us]

  // ログ用グローバルにセット
  if (servo_p->name == RUDDER) {
    last_rudder_pulse = pulse_val;
    last_rudder_input = input_val;
  }

  return (pulse_val);
}


//エレベーターを動かす関数(トリム機構付き)
int move_elevator(ServoSet* servo_p, int input_val){
  //トリムスイッチの読み取り(チャタリング除去済み)、ボタン優先、次にシリアルで固定した状態を使用
  bool trim_up_pressed   = read_switch_debounced(&trim_up_sw);
  bool trim_down_pressed = read_switch_debounced(&trim_down_sw);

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

  int ics_pos = input_to_ics_pos(servo_p, input_val, neutral_val_used);

  ics_drive_pos(servo_p, ics_pos); //近藤サーボへ最高分解能(1ステップ刻み)でICS送信

  int pulse_val = (int)(ics_pos / 5); //ログや後方互換用のパルス幅換算値[us]

  // ログ用グローバルにセット
  if (servo_p->name == ELEVATOR) {
    last_elevator_pulse = pulse_val;
    last_elevator_input = input_val;
  }

  return (pulse_val);
}
