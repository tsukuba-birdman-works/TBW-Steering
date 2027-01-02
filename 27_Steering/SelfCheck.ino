/*
  SelfCheck.ino
  電源を入れたあとに「ちゃんと動くか」を確かめて、結果をシリアルモニタに出す

  [いちばん大事な約束]
    このファイルからサーボへ指令を送らない。操縦も待たせない。
    飛行中に電源が一瞬切れて再起動しても、舵が勝手に動いたり操縦が止まったりしないように、
    いつもの操縦の結果(指令値・サーボの返事・スティックの値)を横から見て判定するだけにしている。

  [やること]
    1. 自動チェック : 操縦が始まってから約1.5秒間の様子で、部品ごとに OK / 注意 / NG を出す
    2. 動作チェック : 人がスティックを倒す・トリムスイッチを入れると、サーボがついてきたかを1つずつ確かめる
                      (何もしなければ「まだ」のまま待つだけ)
    シリアルで "ck" を送ると最初からやり直す

  [分からないこと]
    ・舵の向きが正しいか、舵面までつながっているか(サーボの軸の角度しか見ていない) -> 目で確かめる
    ・スティックやトリムの線が抜けているか(自動チェックでは分からないことがある) -> 動作チェックで分かる
*/

#include <stdarg.h>
#include "property.h"

extern ServoSet rudder;
extern ServoSet elevator;
extern JoystickInput rudder_joy;
extern JoystickInput elevator_joy;

//動作チェックの項目(ビット番号)
#define SC_RUDDER_LOW     0  //スティックの値が小さい側 = rl(左) の舵角
#define SC_RUDDER_HIGH    1  //スティックの値が大きい側 = rr(右) の舵角
#define SC_ELEVATOR_LOW   2  //スティックの値が小さい側 = eu(上) の舵角
#define SC_ELEVATOR_HIGH  3  //スティックの値が大きい側 = ed(下) の舵角
#define SC_TRIM_UP        4
#define SC_TRIM_DOWN      5
#define SC_MOVE_ITEMS     6

static const char* const sc_item_name[SC_MOVE_ITEMS] = {
  "ラダー 左", "ラダー 右", "エレベーター 上", "エレベーター 下", "トリム UP", "トリム DOWN"
};

static SelfCheckServo sc_servo[2];     //[RUDDER] と [ELEVATOR]
static unsigned long sc_start_ms = 0;
static bool sc_started = false;
static bool sc_auto_done = false;      //自動チェックの結果を出し終えたか
static int  sc_ng = 0;
static int  sc_caution = 0;
static uint8_t sc_done = 0;            //動作チェックで OK になった項目
static uint8_t sc_warned = 0;          //動作チェックで NG を表示済みの項目
static bool sc_trim_released[2];       //一度でも「切れている」状態を見たか(入ったままを OK にしないため)


//------------------------------------------------------------------
// 表示。操縦を待たせないように、いったんためて、送信バッファに空きがある時に1行ずつ出す
// (1行は 120 バイトまで。日本語は1文字3バイト)
//------------------------------------------------------------------
#define SC_LINE_BYTES  121
#define SC_LINE_COUNT  24
static char sc_lines[SC_LINE_COUNT][SC_LINE_BYTES];
static int sc_line_head = 0;
static int sc_line_num = 0;

static void sc_say(const char* fmt, ...){
  if (sc_line_num >= SC_LINE_COUNT) return; //あふれたら捨てる(操縦を優先)
  va_list args;
  va_start(args, fmt);
  vsnprintf(sc_lines[(sc_line_head + sc_line_num) % SC_LINE_COUNT], SC_LINE_BYTES, fmt, args);
  va_end(args);
  sc_line_num++;
}

static void sc_flush_one_line(){
  if (sc_line_num == 0) return;
  const char* line = sc_lines[sc_line_head];
  if (Serial.availableForWrite() < (int)strlen(line) + 2) return; //空きが無ければ次の周期に回す
  Serial.println(line);
  sc_line_head = (sc_line_head + 1) % SC_LINE_COUNT;
  sc_line_num--;
}

static void sc_ok(const char* name, const char* detail){
  sc_say(" [OK]   %s: %s", name, detail);
}
static void sc_caution_line(const char* name, const char* detail){
  sc_caution++;
  sc_say(" [注意] %s: %s", name, detail);
}
static void sc_ng_line(const char* name, const char* detail){
  sc_ng++;
  sc_say(" [NG]   %s: %s", name, detail);
}


//------------------------------------------------------------------
// 最初からやり直す(シリアルコマンド "ck")。操縦には影響しない
//------------------------------------------------------------------
void selfcheck_restart(){
  ServoSet* servos[2] = {&rudder, &elevator};
  for (int i = 0; i < 2; i++) {
    sc_servo[i].ok_at_start = servos[i]->ics.ok_count;
    sc_servo[i].err_at_start = servos[i]->ics.err_count;
    sc_servo[i].follow_count = 0;
    sc_servo[i].at_rest_ok = false;
    sc_servo[i].side = -1;
    sc_servo[i].side_count = 0;
    sc_servo[i].side_follow_count = 0;
    sc_servo[i].joy_warned = false;
    sc_trim_released[i] = false;
  }
  sc_start_ms = millis();
  sc_started = true;
  sc_auto_done = false;
  sc_ng = 0;
  sc_caution = 0;
  sc_done = 0;
  sc_warned = 0;
}


//自動チェックの結果を出し終えたか(スティックの測定を始めてよいかの判断に使う)
bool selfcheck_auto_done(){
  return sc_auto_done;
}


//サーボの返事が、いまの指令の位置とほぼ同じか
static bool sc_is_following(const ServoSet* s){
  if (s->ics.consecutive_err > 0 || s->ics.last_feedback_pos < 0) return false;
  return abs(s->ics.last_cmd_pos - s->ics.last_feedback_pos) <= SELFCHECK_POS_TOLERANCE;
}

//いまの指令が、設定されているニュートラルからどれだけ離れているか(ICS値)
static int sc_command_travel(const ServoSet* s){
  return abs(s->ics.last_cmd_pos - ics_us_to_pos(s->neutral_val, s->reverse));
}


//------------------------------------------------------------------
// 1. 自動チェック
//------------------------------------------------------------------
static void sc_report_servo(const ServoSet* s, const SelfCheckServo* c, const char* name){
#if ICS_READ_RESPONSE
  char d[100];
  unsigned long ok = s->ics.ok_count - c->ok_at_start;
  unsigned long err = s->ics.err_count - c->err_at_start;

  if (ok == 0) {
    sc_ng_line(name, "返事なし。電源・配線・ID・通信速度を確認");
  } else if (err * 10 > ok + err) {
    snprintf(d, sizeof(d), "通信エラーが多い (%lu/%lu回)。配線を確認", err, ok + err);
    sc_ng_line(name, d);
  } else if (!c->at_rest_ok) {
    snprintf(d, sizeof(d), "指令と位置が違う (指令%d 現在%d)", s->ics.last_cmd_pos, s->ics.last_feedback_pos);
    sc_caution_line(name, d);
  } else if (err > 0) {
    snprintf(d, sizeof(d), "通信エラーが少しある (%lu/%lu回)", err, ok + err);
    sc_caution_line(name, d);
  } else {
    snprintf(d, sizeof(d), "返事あり (%lu回, 位置%d)", ok, s->ics.last_feedback_pos);
    sc_ok(name, d);
  }
#else
  sc_caution_line(name, "返事を読まない設定なので判定できない");
#endif
}

static void sc_report_joystick(const ServoSet* s, JoystickInput* joy, SelfCheckServo* c, int input, const char* name){
  char d[100];
  if (joy->failsafe) {
    c->joy_warned = true;
    sc_ng_line(name, "断線扱い。線が抜けていないか確認");
  } else if (abs(input - s->input_neutral_val) > s->input_neutral_margin_val) {
    snprintf(d, sizeof(d), "中立からずれている (値%d, 中立%d±%d)", input, s->input_neutral_val, s->input_neutral_margin_val);
    sc_caution_line(name, d);
  } else {
    snprintf(d, sizeof(d), "中立 (値%d)", input);
    sc_ok(name, d);
  }
}

static void sc_report_auto(){
  sc_say(" ");
  sc_say("[CHECK] 自動チェック");
  sc_report_servo(&rudder,   &sc_servo[RUDDER],   "ラダーサーボ");
  sc_report_servo(&elevator, &sc_servo[ELEVATOR], "エレベーターサーボ");
  sc_report_joystick(&rudder,   &rudder_joy,   &sc_servo[RUDDER],   last_rudder_input,   "スティック(ラダー)");
  sc_report_joystick(&elevator, &elevator_joy, &sc_servo[ELEVATOR], last_elevator_input, "スティック(エレベーター)");

  bool up = trim_switch_pressed(TRIMUP);
  bool down = trim_switch_pressed(TRIMDOWN);
  if (up && down)      sc_ng_line("トリムスイッチ", "UPとDOWNが両方ONのまま。配線を確認");
  else if (up)         sc_caution_line("トリムスイッチ", "UPが入ったまま");
  else if (down)       sc_caution_line("トリムスイッチ", "DOWNが入ったまま");
  else                 sc_ok("トリムスイッチ", "両方切れている");

  if (logger_sd_ok())  sc_ok("SDカード", "書き込みできた");
  else                 sc_ng_line("SDカード", "使えない。ログは残らない(操縦はできる)");

  char t[32];
  switch (logger_rtc_state(t, sizeof(t))) {
    case RTC_STATE_OK:         sc_ok("時計", t); break;
    case RTC_STATE_RESET:      sc_caution_line("時計", "止まっていた。電池を確認し、時刻を合わせ直す"); break;
    case RTC_STATE_OLD:        sc_caution_line("時計", "書き込んだ日時より遅れている。時刻を合わせ直す"); break;
    default:                   sc_ng_line("時計", "見つからない。ログの時刻は残らない"); break;
  }

  sc_say("[CHECK] 自動チェック 終わり: NG %d件 / 注意 %d件", sc_ng, sc_caution);
#if ICS_READ_RESPONSE
  sc_say("[CHECK] 次は動作チェック。スティックを左右上下に倒して2秒ずつ止める");
  sc_say("[CHECK] トリムもUPとDOWNを1回ずつ入れて切る。舵の向きは目で確かめる");
#endif
}


//------------------------------------------------------------------
// 2. 動作チェック(人が動かしたときに、ついてきたかを見る)
//------------------------------------------------------------------
static void sc_mark_done(int item){
  if (sc_done & (1 << item)) return;
  sc_done |= (1 << item);

  int left = 0;
  for (int i = 0; i < SC_MOVE_ITEMS; i++) {
    if (!(sc_done & (1 << i))) left++;
  }
  sc_say(" [OK]   %s (残り%d)", sc_item_name[item], left);
  if (left == 0) {
    sc_say("[CHECK] 動作チェック 全部OK (自動チェック: NG %d件 / 注意 %d件)", sc_ng, sc_caution);
  }
}

static void sc_watch_servo(const ServoSet* s, SelfCheckServo* c, int input, int item_low){
  //中立から端までの半分より先に倒しているか
  int side = -1;
  if (input <= (s->input_min_val + s->input_neutral_val) / 2)      side = 0;
  else if (input >= (s->input_max_val + s->input_neutral_val) / 2) side = 1;

  if (side != c->side) {
    c->side = side;
    c->side_count = 0;
    c->side_follow_count = 0;
  }
  if (side < 0) return;

  int item = item_low + side;
  if (sc_done & (1 << item)) return;

  bool big_enough = sc_command_travel(s) >= SELFCHECK_MIN_TRAVEL;
  if (big_enough && sc_is_following(s)) {
    if (++c->side_follow_count >= SELFCHECK_FOLLOW_COUNT) {
      sc_mark_done(item);
      return;
    }
  } else if (s->ics.consecutive_err == 0) { //返事が1回抜けただけなら数え直さない
    c->side_follow_count = 0;
  }

  //倒したまま待ってもついてこなければ1回だけ知らせる(あとでついてくれば OK になる)
  if (c->side_count < SELFCHECK_HOLD_COUNT) {
    c->side_count++;
  } else if (!(sc_warned & (1 << item))) {
    sc_warned |= (1 << item);
    if (s->ics.consecutive_err > 0 || s->ics.last_feedback_pos < 0) {
      sc_say(" [NG]   %s: サーボの返事がない", sc_item_name[item]);
    } else if (!big_enough) {
      sc_say(" [注意] %s: 舵の動きが小さくて判定できない", sc_item_name[item]);
    } else {
      sc_say(" [NG]   %s: ついてこない (指令%d 現在%d)", sc_item_name[item], s->ics.last_cmd_pos, s->ics.last_feedback_pos);
    }
  }
}

static void sc_watch_joystick(const JoystickInput* joy, SelfCheckServo* c, const char* name){
  if (!joy->failsafe || c->joy_warned) return;
  c->joy_warned = true;
  sc_say(" [NG]   スティック(%s): 断線扱いになった。線か端の値を確認", name);
}

static void sc_watch_trim(){
  bool up = trim_switch_pressed(TRIMUP);
  bool down = trim_switch_pressed(TRIMDOWN);
  if (!up)   sc_trim_released[0] = true;
  if (!down) sc_trim_released[1] = true;
  if (up && !down && sc_trim_released[0]) sc_mark_done(SC_TRIM_UP);
  if (down && !up && sc_trim_released[1]) sc_mark_done(SC_TRIM_DOWN);
}


//------------------------------------------------------------------
// 操縦の1周期ごとに、サーボへ指令を送ったあとで呼ぶ
//------------------------------------------------------------------
void selfcheck_update(){
  if (!sc_started) selfcheck_restart();
  sc_flush_one_line();

  if (!sc_auto_done) {
    const ServoSet* servos[2] = {&rudder, &elevator};
    for (int i = 0; i < 2; i++) {
      if (sc_is_following(servos[i])) {
        if (++sc_servo[i].follow_count >= SELFCHECK_FOLLOW_COUNT) sc_servo[i].at_rest_ok = true;
      } else if (servos[i]->ics.consecutive_err == 0) { //返事が1回抜けただけなら数え直さない
        sc_servo[i].follow_count = 0;
      }
    }
    if (millis() - sc_start_ms < SELFCHECK_AUTO_MS) return;
    sc_auto_done = true;
    sc_report_auto();
    return;
  }

#if ICS_READ_RESPONSE
  if (sc_done == (1 << SC_MOVE_ITEMS) - 1) return; //全部確かめ終わったら何もしない
  sc_watch_servo(&rudder,   &sc_servo[RUDDER],   last_rudder_input,   SC_RUDDER_LOW);
  sc_watch_servo(&elevator, &sc_servo[ELEVATOR], last_elevator_input, SC_ELEVATOR_LOW);
  sc_watch_joystick(&rudder_joy,   &sc_servo[RUDDER],   "ラダー");
  sc_watch_joystick(&elevator_joy, &sc_servo[ELEVATOR], "エレベーター");
  sc_watch_trim();
#endif
}
