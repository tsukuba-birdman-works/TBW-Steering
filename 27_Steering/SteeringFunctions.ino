//操舵関係の関数

#include "property.h"
#include "pitch.h"


extern ServoSet rudder;
extern ServoSet elevator;

static int sanitize_pulse_value(int pulse_val, int min_val, int max_val, int default_val) {
  if (pulse_val < min_val || pulse_val > max_val) return default_val;
  return pulse_val;
}

//トリム位置を、ニュートラル位置と尾翼の角度(property.h の TAIL_DEG_*)から計算する関数
// 機首上げの向きは「eu で設定したエレベーター上の位置」がある側とする
// (eu は UP/DOWN を入れ替えて down_val に保存されるので、down_val の側が機首上げ)
void calc_trim_positions(ServoSet* servo_p){
  float nose_up_sign = (servo_p->down_val < servo_p->up_val) ? -1.0f : 1.0f;
  float us_per_tail_deg = SERVO_DEG_PER_TAIL_DEG * SERVO_US_PER_DEG;

  // 取付角はマイナスほど機首上げなので、(基準 - 目標) が機首上げ方向の角度になる
  int up_us   = (int)lroundf(nose_up_sign * (TAIL_DEG_NEUTRAL - (TAIL_DEG_NOSE_UP)) * us_per_tail_deg);
  int down_us = (int)lroundf(nose_up_sign * (TAIL_DEG_NEUTRAL - (TAIL_DEG_NOSE_DOWN)) * us_per_tail_deg);

  servo_p->trim_up_val   = constrain(servo_p->neutral_val + up_us,   servo_p->pulse_min_val, servo_p->pulse_max_val);
  servo_p->trim_down_val = constrain(servo_p->neutral_val + down_us, servo_p->pulse_min_val, servo_p->pulse_max_val);
}


//EEPROMから舵角情報を読み込む関数
// トリム位置は保存値を使わず、角度から計算する(以前の機体の値が残っていても影響しない)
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
    calc_trim_positions(servo_p);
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

  // 基準や舵角が変わったら、トリム位置も計算し直す(etu/etd で固定中は、試している値を残す)
  if (servo_p->name == ELEVATOR && servo_p->trim_mode == NEUTRAL) calc_trim_positions(servo_p);

  //調整後の操舵情報を表示
  print_steer_info(&rudder);
  print_steer_info(&elevator);

  //調整後の値をEEPROMに上書き
  store_EEPROM(servo_p);
}


//==================================================================
// ジョイスティック読み取り(ノイズ除去 + 断線フェイルセーフ)
//   1. JOY_SAMPLES 回読んで、最大値と最小値を捨てて平均(スパイクノイズ除去)
//   2. 軽いなまし(1次IIRフィルタ)で細かいふらつきを抑える
//   3. 配線外れ・断線(0付近や4095付近への張り付き)を検出し暴走を防止
//      (JOY_FAILSAFE_ENABLE が 1 のときだけ。今は 0 で切ってある。理由は property.h)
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

  // フェイルセーフ発動中は、そのスティックの中立値を返してフル舵角暴走を防止
  if (joy->failsafe) {
    joy->initialized = false; //つながり直したら、断線中の値を混ぜずにその時の値から始める
    return joy->neutral_val;
  }

  // 断線を疑っている間(JOY_FAIL_COUNT 回に達するまで)は、直前の舵の位置を保つ
  // 1つ前ではなく2つ前の値を使うのは、読んでいる途中で線が切れて、
  // 最後の値だけ中途半端にずれていることがあるため
  if (joy->fail_count > 0) {
    return joy->initialized ? joy->prev_out : joy->neutral_val;
  }
#endif

  // 初回はそのままの値から始める(起動直後にゆっくり動き出さないように)
  if (!joy->initialized) {
    joy->filtered = (long)raw << JOY_IIR_SHIFT;
    joy->last_out = raw;
    joy->initialized = true;
  }
  // filtered は 2^JOY_IIR_SHIFT 倍した値で持っている(整数で精度を落とさないため)
  joy->filtered += raw - (joy->filtered >> JOY_IIR_SHIFT);
  joy->prev_out = joy->last_out;
  joy->last_out = (int)(joy->filtered >> JOY_IIR_SHIFT);
  return joy->last_out;
}

//起動時に、最初の指令を送る前に1回呼ぶ
// 線が抜けていたら、ここでフェイルセーフに入れる(最初の指令がフル舵角にならないように)
// (JOY_FAILSAFE_ENABLE が 0 のときは、線が抜けていても分からない)
void joystick_setup(JoystickInput* joy, int neutral_val){
  joy->neutral_val = neutral_val;
  for (int i = 0; i < JOY_FAIL_COUNT; i++) {
    read_joystick(joy);
    if (joy->fail_count == 0) break; //正常な値が読めた
  }
  joy->initialized = false; //ここで読んだ値は混ぜず、最初の指令はその時の値から始める
}


//==================================================================
// トリムスイッチ(チャタリング・ノイズ除去付き)
//   TRIM_DEBOUNCE_MS の間、同じ状態が続いたときだけ「入った/切れた」と判定する
//   (DebouncedSwitch 構造体は property.h で定義)
//==================================================================
static bool read_switch_debounced(DebouncedSwitch* sw);

static DebouncedSwitch trim_up_sw   = {TRIM_UP_PIN,   false, false, 0};
static DebouncedSwitch trim_down_sw = {TRIM_DOWN_PIN, false, false, 0};

void trim_switch_setup(){
  pinMode(TRIM_UP_PIN, INPUT_PULLDOWN);   //切っている時やケーブルが抜けた時は LOW(切れている)になる
  pinMode(TRIM_DOWN_PIN, INPUT_PULLDOWN);

  //入れたまま起動した場合に、最初の指令からトリムが効くように、ここで状態を確定させる
  for (int i = 0; i < TRIM_DEBOUNCE_MS + 5; i++) {
    read_switch_debounced(&trim_up_sw);
    read_switch_debounced(&trim_down_sw);
    delay(1);
  }
}

static bool read_switch_debounced(DebouncedSwitch* sw){
  bool raw = (digitalRead(sw->pin) == HIGH); //Trim_27 基板は入れると3.3VにつながるのでHIGH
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
static int input_to_ics_pos(ServoSet* servo_p, int input_val, long neutral_pos){
  int input_neutral_min_val = servo_p->input_neutral_val - servo_p->input_neutral_margin_val;
  int input_neutral_max_val = servo_p->input_neutral_val + servo_p->input_neutral_margin_val;

  input_val = constrain(input_val, servo_p->input_min_val, servo_p->input_max_val);

  // 各設定舵角(us)をICSポジション値に換算(中立だけは、トリムを細かく動かすためICS値で受け取る)
  long down_pos    = (long)servo_p->down_val * 5;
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
  int ics_pos = input_to_ics_pos(servo_p, input_val, (long)servo_p->neutral_val * 5);

  ics_drive_pos(servo_p, ics_pos); //近藤サーボへ最高分解能(1ステップ刻み)でICS送信

  int pulse_val = (int)(ics_pos / 5); //ログや後方互換用のパルス幅換算値[us]

  // ログ用グローバルにセット
  if (servo_p->name == RUDDER) {
    last_rudder_pulse = pulse_val;
    last_rudder_input = input_val;
  }

  return (pulse_val);
}


//トリムによる中立位置のずれ(ICS値)を、TRIM_RAMP_MS かけて目標まで動かす関数
// 途中で目標が変わったら、その時点の位置から新しい目標へ動かし始める
// 起動して最初の1回だけは、すぐ目標の位置から始める(飛行中に再起動しても尾翼が動かないように)
static long ramp_trim_offset(long target){
  static float start_offset = 0.0f;       //動き始めの位置
  static float now_offset = 0.0f;         //今の位置
  static long last_target = 0;
  static unsigned long start_ms = 0;
  static bool first = true;
  unsigned long now = millis();

  if (first) {
    first = false;
    start_offset = now_offset = target;
    last_target = target;
    start_ms = now;
  }

  if (target != last_target) {
    start_offset = now_offset;
    last_target = target;
    start_ms = now;
  }

  unsigned long elapsed = now - start_ms;
  if (elapsed >= (unsigned long)TRIM_RAMP_MS) {
    now_offset = target;
  } else {
    now_offset = start_offset + (target - start_offset) * ((float)elapsed / TRIM_RAMP_MS);
  }
  return lroundf(now_offset);
}


//エレベーターを動かす関数(トリム機構付き)
int move_elevator(ServoSet* servo_p, int input_val){
  //トリムスイッチの読み取り(チャタリング除去済み)、スイッチ優先、次にシリアルで固定した状態を使用
  bool trim_up_pressed   = read_switch_debounced(&trim_up_sw);
  bool trim_down_pressed = read_switch_debounced(&trim_down_sw);

  int neutral_val_used;
  if (trim_up_pressed && !trim_down_pressed) {
    neutral_val_used = servo_p->trim_up_val;          // スイッチ優先
  } else if (!trim_up_pressed && trim_down_pressed) {
    neutral_val_used = servo_p->trim_down_val;        // スイッチ優先
  } else if (servo_p->trim_mode == TRIMUP) {
    neutral_val_used = servo_p->trim_up_val;          // シリアルで固定中
  } else if (servo_p->trim_mode == TRIMDOWN) {
    neutral_val_used = servo_p->trim_down_val;        // シリアルで固定中
  } else {
    neutral_val_used = servo_p->neutral_val;          // 通常
  }

  //基準からのずれだけをゆっくり変える(スティックの操作はそのまますぐ効く)
  long trim_offset = ramp_trim_offset((long)(neutral_val_used - servo_p->neutral_val) * 5);
  int ics_pos = input_to_ics_pos(servo_p, input_val, (long)servo_p->neutral_val * 5 + trim_offset);

  ics_drive_pos(servo_p, ics_pos); //近藤サーボへ最高分解能(1ステップ刻み)でICS送信

  int pulse_val = (int)(ics_pos / 5); //ログや後方互換用のパルス幅換算値[us]

  // ログ用グローバルにセット
  if (servo_p->name == ELEVATOR) {
    last_elevator_pulse = pulse_val;
    last_elevator_input = input_val;
  }

  return (pulse_val);
}
