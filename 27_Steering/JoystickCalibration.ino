/*
  JoystickCalibration.ino
  ジョイスティックの中立と両端の値を測って、自動で決めて保存する(シリアルコマンド "jcal")

  [流れ]
    1. 手を放す (JCAL_NEUTRAL_MS)     : 中立の値を測る
    2. 左右上下いっぱいに倒す (JCAL_SWEEP_MS) : 両端の値を測る
    3. 手を放す (最大 JCAL_RETURN_MS) : 1 と同じ中立に戻ったことを確かめて、保存する

  [安全のための約束]
    ・シリアルで "jcal" と送ったときだけ始まる。起動時に勝手に始まることはない
    ・測っている間は、舵を中立(トリムは効いたまま)で保つ。スティックを倒しても舵は動かない
    ・どの段階にも時間の上限があり、必ず操縦に戻る
    ・途中で何かシリアルで送るか、トリムスイッチを切り替えると、すぐ中止して操縦に戻る
      (パソコンが手元に無くても、トリムスイッチで戻せる)
    ・舵を止めるときと戻すときは、JCAL_BLEND_MS かけてなめらかに切り替える
    ・2軸とも正しく測れたときだけ保存する。1つでもおかしければ、元の値のまま何も変えない
*/

#include "property.h"

extern ServoSet rudder;
extern ServoSet elevator;
extern JoystickInput rudder_joy;
extern JoystickInput elevator_joy;

static void sc_say(const char* fmt, ...); //操縦を待たせない表示(SelfCheck.ino)

#define JCAL_IDLE     0
#define JCAL_NEUTRAL  1
#define JCAL_SWEEP    2
#define JCAL_RETURN   3

static ServoSet* const      jcal_servo[2] = {&rudder, &elevator};
static JoystickInput* const jcal_joy[2]   = {&rudder_joy, &elevator_joy};
static const char* const    jcal_name[2]  = {"ラダー", "エレベーター"};

static int jcal_phase = JCAL_IDLE;
static unsigned long jcal_phase_ms = 0;  //今の段階が始まった時刻
static JcalAxis jcal_axis[2];
static JcalRange jcal_default[2];        //プログラムに書いてある値("jreset" で戻すため)
static bool jcal_saved = false;          //保存した値を使っているか
static bool jcal_trim_up = false;        //測り始めた時のトリムスイッチ
static bool jcal_trim_down = false;
static int jcal_settled = 0;             //中立に戻っている連続回数
static float jcal_stick_weight = 1.0f;   //スティックの効き具合(1=いつもどおり / 0=舵は中立のまま)


//------------------------------------------------------------------
// 値の確認・反映・保存
//------------------------------------------------------------------
//使ってよい値か(測った直後と、EEPROMから読んだ時の両方で確かめる)
static bool jcal_range_ok(const JcalRange* r){
  return r->min_val >= 0 && r->max_val <= 4095
      && r->neutral_val >= JCAL_NEUTRAL_LOW && r->neutral_val <= JCAL_NEUTRAL_HIGH
      && r->neutral_val - r->min_val >= JCAL_MIN_TRAVEL
      && r->max_val - r->neutral_val >= JCAL_MIN_TRAVEL;
}

static void jcal_apply(int i, const JcalRange* r){
  jcal_servo[i]->input_min_val = r->min_val;
  jcal_servo[i]->input_neutral_val = r->neutral_val;
  jcal_servo[i]->input_max_val = r->max_val;
  jcal_joy[i]->neutral_val = r->neutral_val; //断線検知を有効にしたときに使う中立もそろえる
}

//EEPROMの並び: [目印][ラダー 小・中立・大][エレベーター 小・中立・大][確認用の合計] 各2バイト
static uint16_t jcal_read_word(int index){
  int a = JCAL_EEPROM_ADDRESS + index * 2;
  return (uint16_t)(EEPROM.read(a) | (EEPROM.read(a + 1) << 8));
}

static void jcal_write_word(int index, uint16_t v){
  int a = JCAL_EEPROM_ADDRESS + index * 2;
  EEPROM.write(a, v & 0xFF);
  EEPROM.write(a + 1, v >> 8);
}

static bool jcal_store(const JcalRange* r){
  uint16_t sum = JCAL_EEPROM_MARK;
  jcal_write_word(0, JCAL_EEPROM_MARK);
  for (int i = 0; i < 2; i++) {
    const int v[3] = {r[i].min_val, r[i].neutral_val, r[i].max_val};
    for (int k = 0; k < 3; k++) {
      jcal_write_word(1 + i * 3 + k, (uint16_t)v[k]);
      sum += (uint16_t)v[k];
    }
  }
  jcal_write_word(7, sum);
  return EEPROM.commit();
}

//起動時に、2つのサーボの input_* を入れたあとで1回呼ぶ
// 保存した値が無い・壊れているときは、プログラムに書いてある値のまま動く
void joystick_calibration_load(){
  JcalRange r[2];
  uint16_t sum = JCAL_EEPROM_MARK;
  for (int i = 0; i < 2; i++) {
    jcal_default[i].min_val = jcal_servo[i]->input_min_val;
    jcal_default[i].neutral_val = jcal_servo[i]->input_neutral_val;
    jcal_default[i].max_val = jcal_servo[i]->input_max_val;

    int v[3];
    for (int k = 0; k < 3; k++) {
      v[k] = jcal_read_word(1 + i * 3 + k);
      sum += (uint16_t)v[k];
    }
    r[i].min_val = v[0];
    r[i].neutral_val = v[1];
    r[i].max_val = v[2];
  }

  jcal_saved = jcal_read_word(0) == JCAL_EEPROM_MARK && jcal_read_word(7) == sum
            && jcal_range_ok(&r[0]) && jcal_range_ok(&r[1]);
  if (jcal_saved) {
    for (int i = 0; i < 2; i++) jcal_apply(i, &r[i]);
  }
  print_joystick_info();
}

void print_joystick_info(){
  Serial.print("\n[JOYSTICK] ");
  Serial.println(jcal_saved ? "saved values (jcal)" : "default values (27_Steering.ino)");
  for (int i = 0; i < 2; i++) {
    Serial.print(i == RUDDER ? " rudder   " : " elevator ");
    Serial.print("min / neutral / max : ");
    Serial.print(jcal_servo[i]->input_min_val); Serial.print(" / ");
    Serial.print(jcal_servo[i]->input_neutral_val); Serial.print(" / ");
    Serial.println(jcal_servo[i]->input_max_val);
  }
}


//------------------------------------------------------------------
// 開始・中止・リセット(シリアルコマンドから呼ぶ)
//------------------------------------------------------------------
bool joystick_calibration_active(){
  return jcal_phase != JCAL_IDLE;
}

static void jcal_enter(int phase){
  jcal_phase = phase;
  jcal_phase_ms = millis();
  jcal_settled = 0;
}

void joystick_calibration_start(){
  if (!selfcheck_auto_done()) { //チェックが、止めている間の中立を「スティックOK」と見誤らないように
    sc_say("[JCAL] 自動チェックが終わってから、もう一度送る");
    return;
  }
  for (int i = 0; i < 2; i++) {
    JcalAxis* a = &jcal_axis[i];
    a->sum = 0;
    a->count = 0;
    a->low = a->range.min_val = 4095;
    a->high = a->range.max_val = 0;
    a->prev1 = a->prev2 = -1;
  }
  jcal_trim_up = trim_switch_pressed(TRIMUP);
  jcal_trim_down = trim_switch_pressed(TRIMDOWN);
  jcal_enter(JCAL_NEUTRAL);
  sc_say("[JCAL] 測定開始。終わるまで舵は中立で止まる(最大約%d秒)",
         (JCAL_NEUTRAL_MS + JCAL_SWEEP_MS + JCAL_RETURN_MS + 999) / 1000);
  sc_say("[JCAL] 中止は、何か送るかトリムを切り替える");
  sc_say("[JCAL] 1/3 スティックから手を放す");
}

void joystick_calibration_cancel(const char* reason){
  if (!joystick_calibration_active()) return;
  jcal_enter(JCAL_IDLE);
  sc_say("[JCAL] 中止: %s", reason);
  sc_say("[JCAL] 値は変えていない。操縦に戻る");
}

void joystick_calibration_reset(){
  for (int i = 0; i < 2; i++) jcal_apply(i, &jcal_default[i]);
  jcal_saved = false;
  jcal_write_word(0, 0xFFFF); //目印を消す
  bool ok = EEPROM.commit();
  print_joystick_info();
  if (!ok) Serial.println("[ERROR] EEPROM write failed. saved values may come back after restart.");
}


//------------------------------------------------------------------
// 測定(操縦の1周期ごとに進む)
//------------------------------------------------------------------
static void jcal_measure_neutral(const int* input, unsigned long elapsed){
  if (elapsed >= JCAL_SETTLE_MS) { //手を放してから落ち着くまでは数えない
    for (int i = 0; i < 2; i++) {
      JcalAxis* a = &jcal_axis[i];
      a->sum += input[i];
      a->count++;
      if (input[i] < a->low)  a->low = input[i];
      if (input[i] > a->high) a->high = input[i];
    }
  }
  if (elapsed < JCAL_NEUTRAL_MS) return;

  for (int i = 0; i < 2; i++) {
    JcalAxis* a = &jcal_axis[i];
    if (a->count == 0 || a->high - a->low > JCAL_NEUTRAL_SPREAD) {
      sc_say("[JCAL] %s: 値がふらついている (%d~%d)", jcal_name[i], a->low, a->high);
      joystick_calibration_cancel("中立が測れない。手を放して測り直す");
      return;
    }
    a->range.neutral_val = (int)(a->sum / a->count);
    if (a->range.neutral_val < JCAL_NEUTRAL_LOW || a->range.neutral_val > JCAL_NEUTRAL_HIGH) {
      sc_say("[JCAL] %s: 中立が%d。ありえない値", jcal_name[i], a->range.neutral_val);
      joystick_calibration_cancel("スティックの位置か配線を確認");
      return;
    }
  }
  jcal_enter(JCAL_SWEEP);
  sc_say("[JCAL] 2/3 左右上下いっぱいに倒す。%d秒の間に2回ずつ", JCAL_SWEEP_MS / 1000);
}

static void jcal_measure_sweep(const int* input, unsigned long elapsed){
  for (int i = 0; i < 2; i++) {
    JcalAxis* a = &jcal_axis[i];
    if (a->prev2 >= 0) {
      //3回続けて届いた値だけを端とみなす(ノイズで1回だけ飛んだ値の影響を小さくするため)
      int reached_high = min(input[i], min(a->prev1, a->prev2));
      int reached_low  = max(input[i], max(a->prev1, a->prev2));
      if (reached_high > a->range.max_val) a->range.max_val = reached_high;
      if (reached_low  < a->range.min_val) a->range.min_val = reached_low;
    }
    a->prev2 = a->prev1;
    a->prev1 = input[i];
  }
  if (elapsed < JCAL_SWEEP_MS) return;

  for (int i = 0; i < 2; i++) {
    JcalRange* r = &jcal_axis[i].range;
    //いっぱいに倒せば必ず舵も端まで行くように、測った端より少し内側を端にする
    r->min_val += JCAL_END_INSET;
    r->max_val -= JCAL_END_INSET;
    if (!jcal_range_ok(r)) {
      sc_say("[JCAL] %s: 動いた範囲が小さい (%d / %d / %d)", jcal_name[i], r->min_val, r->neutral_val, r->max_val);
      joystick_calibration_cancel("いっぱいまで倒して測り直す");
      return;
    }
  }
  jcal_enter(JCAL_RETURN);
  sc_say("[JCAL] 3/3 スティックから手を放す");
}

static void jcal_finish(){
  JcalRange r[2] = {jcal_axis[0].range, jcal_axis[1].range};
  sc_say("[JCAL] 測定できた (小さい側の端 / 中立 / 大きい側の端)");
  for (int i = 0; i < 2; i++) {
    const ServoSet* s = jcal_servo[i];
    sc_say("[JCAL] %s: %d / %d / %d", jcal_name[i], r[i].min_val, r[i].neutral_val, r[i].max_val);
    sc_say("[JCAL]   前の値: %d / %d / %d", s->input_min_val, s->input_neutral_val, s->input_max_val);
    jcal_apply(i, &r[i]);
  }
  jcal_saved = jcal_store(r);
  if (jcal_saved) sc_say("[JCAL] 保存した。操縦に戻る");
  else            sc_say("[JCAL] 保存に失敗。再起動すると前の値に戻る。操縦に戻る");
  jcal_enter(JCAL_IDLE);
}

static void jcal_wait_return(const int* input, unsigned long elapsed){
  bool centered = true;
  for (int i = 0; i < 2; i++) {
    if (abs(input[i] - jcal_axis[i].range.neutral_val) > jcal_servo[i]->input_neutral_margin_val) centered = false;
  }
  jcal_settled = centered ? jcal_settled + 1 : 0;
  if (jcal_settled >= JCAL_RETURN_COUNT) {
    jcal_finish();
  } else if (elapsed >= JCAL_RETURN_MS) {
    for (int i = 0; i < 2; i++) {
      sc_say("[JCAL] %s: 今の値%d 最初の中立%d", jcal_name[i], input[i], jcal_axis[i].range.neutral_val);
    }
    joystick_calibration_cancel("最初に測った中立に戻らない");
  }
}

//操縦の1周期ごとに、スティックを読んだあと・サーボへ指令を送る前に呼ぶ
// 測っている間は、受け取った値を「中立」に置き換えて返す
void joystick_calibration_update(int* rudder_input, int* elevator_input){
  int* input[2] = {rudder_input, elevator_input};

  if (joystick_calibration_active()) {
    const int now_input[2] = {*rudder_input, *elevator_input};
    unsigned long elapsed = millis() - jcal_phase_ms;

    if (trim_switch_pressed(TRIMUP) != jcal_trim_up || trim_switch_pressed(TRIMDOWN) != jcal_trim_down) {
      joystick_calibration_cancel("トリムスイッチが切り替わった");
    } else if (rudder_joy.failsafe || elevator_joy.failsafe) {
      joystick_calibration_cancel("スティックが断線扱いになった");
    } else if (jcal_phase == JCAL_NEUTRAL) {
      jcal_measure_neutral(now_input, elapsed);
    } else if (jcal_phase == JCAL_SWEEP) {
      jcal_measure_sweep(now_input, elapsed);
    } else {
      jcal_wait_return(now_input, elapsed);
    }
  }

  //スティックの効き具合を、止めるときは0へ、戻すときは1へ少しずつ変える
  const float step = (float)CONTROL_PERIOD_MS / JCAL_BLEND_MS;
  if (joystick_calibration_active()) jcal_stick_weight = max(0.0f, jcal_stick_weight - step);
  else                               jcal_stick_weight = min(1.0f, jcal_stick_weight + step);
  if (jcal_stick_weight >= 1.0f) return; //いつもの操縦では、スティックの値をそのまま使う

  for (int i = 0; i < 2; i++) {
    //端の外の値は端とみなしてから混ぜる(舵の計算と同じ扱い)
    int v = constrain(*input[i], jcal_servo[i]->input_min_val, jcal_servo[i]->input_max_val);
    int neutral = jcal_servo[i]->input_neutral_val;
    *input[i] = neutral + (int)lroundf((v - neutral) * jcal_stick_weight);
  }
}
