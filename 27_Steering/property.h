/*大域変数やマクロ定義*/

#ifndef _PROPERTY_
#define _PROPERTY_


//参照系
#include <Arduino.h>
#include <EEPROM.h>
#include <Wire.h>


//==================================================================
// ピン定義(ジョイスティック・スイッチ系)
//==================================================================
#define RUDDER_IN_PIN     A6 //ジョイスティック入力ピン(ラダー) ピン番号34!!
#define ELEVATOR_IN_PIN   A7 //ジョイスティック入力ピン(エレベーター) ピン番号35!!

//トリムスイッチピン定義(Trim_27 基板の J1 と Steering_27 基板の J4 を、1番どうし・4番どうしでつなぐ前提)
// ※ スイッチを入れると 3.3V(HIGH) になる。ケーブルの並びが逆だと正しく動かない
#define TRIM_UP_PIN       17 //トリムアップスイッチ  (J4の2番 = Trim_27 の UP 側)
#define TRIM_DOWN_PIN     16 //トリムダウンスイッチ(J4の3番 = Trim_27 の DOWN 側)

//ピン定義(SDカード系)
#define SD_CS_PIN      5 //SDカードのCSピン
#define SD_SCK_PIN    18 //SDカードのSCKピン
#define SD_MISO_PIN   19 //SDカードのMISOピン
#define SD_MOSI_PIN   23 //SDカードのMOSIピン


//==================================================================
// 近藤科学サーボ(ICS) + RS485 通信設定
//
//  [Steering_27 基板] ESP32 --UART(8E1)--> MAX3490
//      ==LANケーブル(ストレート結線)==>
//  [Servo_27 基板]    MAX3490 --> ICS信号線(SIG) --> 近藤サーボ(ラダー / エレベーター)
//
//  ※ MAX3490 は送信用と受信用の線が別々(全二重)で、送受信切替ピンが無い
//  ※ Servo_27 基板では送受信が1本のSIG線に合流するので、
//     自分が送った3バイトも必ず RX に戻ってくる(ics_read_reply で読み飛ばす)
//
//  ※ Serial2 の標準ピン(16/17)はトリムスイッチで使っているので、別ピンに割り当てている
//  ※ 配線を変えたらここだけ直せばよい
//==================================================================
#define ICS_SERIAL        Serial2 //ICS通信に使うUART
#define ICS_TX_PIN        25      //ESP32 TX -> MAX3490 DI
#define ICS_RX_PIN        26      //ESP32 RX <- MAX3490 RO
#define ICS_DIR_PIN       -1      //送受信切替ピン。-1=使わない
                                  //(Steering_27 基板の MAX3490 には切替ピンが無く、GPIO27 は未接続)
                                  //DE,/RE 端子のあるRS485モジュールで試すときだけ、つないだピン番号にする
#define ICS_BAUDRATE      115200  //ICSの通信速度。速度を上げるほどノイズに弱くなるので115200推奨
                                  //(サーボ側の設定もICS Managerで合わせること)

#define ICS_READ_RESPONSE        1    //1=サーボの返事を読んで通信チェックする / 0=送りっぱなし
                                      //(遠端側で返事を返せない配線なら0にする)
#define ICS_RESPONSE_TIMEOUT_US  3000 //返事を待つ最大時間[us]
#define ICS_DIR_SETUP_US         5    //DIRピンをHIGHにしてから送信開始までの待ち[us]
#define ICS_LOST_COUNT           20   //この回数連続で返事が無ければ「通信断」と判定(20回 = 約0.2秒)

//サーボID(ICS Managerで事前にサーボへ書き込んでおくこと)
// ラダー=1(00001b), エレベーター=6(00110b) としているのは、
// ノイズでIDのビットが化けても「もう片方のサーボ」に化けにくいように
// 2進数で3ビット以上違う番号を選んでいるため。
// ID 0 は新品サーボの初期IDなので、誤って新品をつないだ時の混乱を避けるため使わない。
#define RUDDER_ICS_ID     1
#define ELEVATOR_ICS_ID   6

//ICSポジション値の範囲(近藤サーボ共通: 3500~11500、中心7500)
#define ICS_POS_MIN       3500
#define ICS_POS_CENTER    7500
#define ICS_POS_MAX       11500


//==================================================================
// 制御・ノイズ対策の設定
//==================================================================
#define CONTROL_PERIOD_MS  10  //サーボへ指令を送る周期[ms] (100Hz)
                               //通信が1回化けても次の周期で最新値に上書きされる
#define JOY_SAMPLES        10  //ジョイスティックを1回読むときのサンプル数(最大・最小を捨てて平均)
#define JOY_IIR_SHIFT      1   //ジョイスティックのなまし強さ 0=なし / 1=弱い / 2=中 / 3=強い(遅れが増える)
#define TRIM_DEBOUNCE_MS   20  //トリムスイッチのチャタリング除去時間[ms]

// エレベータートリム(水平尾翼の取付角[度]。マイナスほど機首上げ)
//  基準は「en で合わせたニュートラル位置」。トリム位置は、基準との角度の差から毎回計算する
//  例: 機首上げ -1.5 - (-0.5) = 基準から -1.0度
#define TAIL_DEG_NOSE_UP    -1.5f  //トリムUPを入れたとき
#define TAIL_DEG_NEUTRAL    -0.5f  //基準(ニュートラル)
#define TAIL_DEG_NOSE_DOWN   0.5f  //トリムDOWNを入れたとき

// ★仮の値★ 尾翼を1度動かすのに、サーボを何度回すか(リンクの比率)
//  1.0 は「サーボ1度で尾翼1度」という仮定。リンクの設計値か実測値が分かったら、ここだけ直す
#define SERVO_DEG_PER_TAIL_DEG  1.0f

// トリムを切り替えたとき、新しい位置まで動かすのにかける時間[ms] (0=すぐ動かす)
//  ゆっくりになるのはトリムによる中立位置のずれだけで、スティックの操作は遅れない
#define TRIM_RAMP_MS  1000

// サーボ1度あたりのパルス幅換算値[us] (ICS値 8000段階 = 270度、ICS値 = us x 5)
#define SERVO_US_PER_DEG  ((ICS_POS_MAX - ICS_POS_MIN) / 270.0f / 5.0f)

// ジョイスティック断線・異常検出 (フェイルセーフ)
// 配線が外れてGND(0付近)またはVCC(4095付近)に張り付いた際、
// 暴走・フル舵角を防いで自動で中立位置(ニュートラル)を保持する安全機能
//
// ★今は切ってある★ スティックを端まで倒すと値が 0 や 4095 付近まで行く見込みで、断線と区別できないため
//  (有効のままだと、いっぱいに倒しただけで舵が中立に戻ってしまう)
//  切っている間は、線が切れると舵が勝手に大きく切れる可能性がある。コネクタの抜け止めをすること
//  有効に戻すのは、スティックの3.3V側とGND側に抵抗を足すなどして、
//  端まで倒した値が JOY_DISCONNECT_MIN より大きく JOY_DISCONNECT_MAX より小さいと実測で確かめてから
#define JOY_FAILSAFE_ENABLE 0   // 1=断線検知フェイルセーフ有効 / 0=無効
#define JOY_DISCONNECT_MIN  30  // これ以下の値が連続したら断線(GND外れ・短絡)と判定
#define JOY_DISCONNECT_MAX  4065// これ以上の値が連続したら断線(VCC短絡)と判定
#define JOY_FAIL_COUNT      15  // 連続何回異常値が出たらフェイルセーフ発動するか (15回 = 約0.15秒)


//==================================================================
// 起動時チェック(SelfCheck.ino)の設定
//   チェックは操縦を横から見ているだけで、サーボへ指令は送らない
//==================================================================
#define SELFCHECK_AUTO_MS        1500 //操縦が始まってから自動チェックの結果を出すまでの時間[ms]
#define SELFCHECK_POS_TOLERANCE  150  //指令と現在位置のずれをどこまで許すか(ICS値。150 = 約5度)
#define SELFCHECK_MIN_TRAVEL     300  //中立からこれ以上動く指令のときだけ「ついてきた」と判定する(ICS値。約10度)
#define SELFCHECK_FOLLOW_COUNT   5    //何周期続けて合っていれば OK とするか(5回 = 約0.05秒)
#define SELFCHECK_HOLD_COUNT     100  //倒したまま何周期待ってもついてこなければ NG とするか(100回 = 約1秒)

//==================================================================
// スティックの自動測定(JoystickCalibration.ino、シリアルコマンド "jcal")の設定
//   ★実機で試していない仮の値★
//==================================================================
#define JCAL_NEUTRAL_MS      2000 //手を放して中立を測る時間[ms]
#define JCAL_SETTLE_MS       500  //そのうち、落ち着くのを待って数えない最初の時間[ms]
#define JCAL_SWEEP_MS        8000 //左右上下いっぱいに倒す時間[ms]
#define JCAL_RETURN_MS       5000 //最後に中立へ戻るのを待つ最大時間[ms]
#define JCAL_RETURN_COUNT    50   //何周期続けて中立にあれば「戻った」とするか(50回 = 約0.5秒)
#define JCAL_BLEND_MS        500  //舵を中立で止めるとき・操縦に戻すときに、切り替えにかける時間[ms]
#define JCAL_NEUTRAL_SPREAD  100  //中立を測っている間のふらつきをどこまで許すか
#define JCAL_NEUTRAL_LOW     1000 //中立としてありえる値の範囲(外れたら保存しない)
#define JCAL_NEUTRAL_HIGH    3095
#define JCAL_MIN_TRAVEL      1200 //中立から端まで、これ以上動かなければ保存しない
                                  //(端が0や4095付近まで行く見込みで決めた。届かないスティックなら小さくする)
#define JCAL_END_INSET       20   //測った端より、これだけ内側を端とする

//保存場所(0~15番地は舵角で使っている。ここから16バイト = 16~31番地を使う)
#define JCAL_EEPROM_ADDRESS  16
#define JCAL_EEPROM_MARK     0x4A43 //保存済みの目印

//時計の状態
#define RTC_STATE_NONE   0 //見つからない
#define RTC_STATE_OK     1
#define RTC_STATE_RESET  2 //電源が失われていて、コンパイル時刻に直した
#define RTC_STATE_OLD    3 //コンパイル時刻より前になっている(ありえない時刻)


//==================================================================
// マクロ定義(隠語)
//==================================================================
#define RUDDER    0
#define ELEVATOR  1

#define UP        0
#define NEUTRAL   1
#define DOWN      2
#define TRIMUP    3
#define TRIMDOWN  4

#define LOCKED    0
#define EDITTING  1
#define UPDATED   2

#define NEGATIVE  0
#define ACTIVE    1


//==================================================================
// 構造体定義
//==================================================================

//ICS通信の状態(通信チェック・ログ用)
typedef struct {
  unsigned long tx_count;     //送信した回数
  unsigned long ok_count;     //正しい返事が返ってきた回数
  unsigned long err_count;    //返事が無かった / 化けていた回数
  int consecutive_err;        //連続エラー回数
  int last_cmd_pos;           //最後に送ったICSポジション値
  int last_feedback_pos;      //サーボから返ってきた現在位置(ICSポジション値, -1=不明)
  bool lost;                  //通信断と判定中か
} IcsStatus;

typedef struct {
  uint8_t ics_id;     //サーボのICS ID
  bool reverse;       //trueにするとサーボの回転方向を反転する
  IcsStatus ics;      //通信状態
  int name;           //識別名(隠語)
  int pulse_min_val;  //サーボの最小制御可能角度(パルス幅[us]換算で表記)
  int pulse_max_val;  //サーボの最大制御可能角度(パルス幅[us]換算で表記)
  int input_min_val;            //ジョイスティックの最小入力値
  int input_max_val;            //ジョイスティックの最大入力値
  int input_neutral_val;        //ジョイスティックのニュートラル時の入力値
  int input_neutral_margin_val; //ジョイスティックのニュートラル時の入力値のあそび
  int up_val;         //サーボのアップ時角度(パルス幅で表記)
  int neutral_val;    //サーボのニュートラル時角度(パルス幅で表記)
  int down_val;       //サーボのダウン時角度(パルス幅で表記)
  int trim_up_val;    //サーボのトリムアップ時角度(パルス幅で表記)
  int trim_down_val;  //サーボのトリムダウン時角度(パルス幅で表記)
  int trim_mode;      //トリム固定状態(NEUTRAL=通常 / TRIMUP=固定 / TRIMDOWN=固定)
  int eepromAddress_up_low;         //EEPROMアップ時角度格納アドレス(下位ビット)
  int eepromAddress_up_high;        //EEPROMアップ時角度格納アドレス(上位ビット)
  int eepromAddress_neutral_low;    //EEPROMニュートラル時角度格納アドレス(下位ビット)
  int eepromAddress_neutral_high;   //EEPROMニュートラル時角度格納アドレス(上位ビット)
  int eepromAddress_down_low;       //EEPROMダウン時角度格納アドレス(下位ビット)
  int eepromAddress_down_high;      //EEPROMダウン時角度格納アドレス(上位ビット)
  // 以下4つは予約(トリム位置は角度から計算するので、今は読み書きしない)
  int eepromAddress_trim_up_low;    //EEPROMトリムアップ時角度格納アドレス(下位ビット)
  int eepromAddress_trim_up_high;   //EEPROMトリムアップ時角度格納アドレス(上位ビット)
  int eepromAddress_trim_down_low;  //EEPROMトリムダウン時角度格納アドレス(下位ビット)
  int eepromAddress_trim_down_high; //EEPROMトリムダウン時角度格納アドレス(上位ビット)
} ServoSet;

//ジョイスティック読み取り用のフィルタ状態
typedef struct {
  int pin;          //入力ピン
  long filtered;    //なまし後の値(内部で使う)
  bool initialized; //初回読み取り済みか
  int fail_count;   //異常値(断線疑い)の連続回数
  bool failsafe;    //現在フェイルセーフ発動中か
  int neutral_val;  //中立の入力値(フェイルセーフ中はこの値を返す。setup でサーボの input_neutral_val を入れる)
  int last_out;     //最後に返した正常な値
  int prev_out;     //その1つ前に返した正常な値(断線を疑っている間はこの値を返す)
} JoystickInput;

//チャタリング除去付きスイッチの状態
// (Arduinoの自動プロトタイプ生成の都合で、構造体はすべてこのファイルに書く)
typedef struct {
  int pin;
  bool pressed;           //確定した状態(true=スイッチが入っている)
  bool last_raw;          //前回読んだ生の状態
  unsigned long change_ms;//生の状態が最後に変わった時刻
} DebouncedSwitch;

//起動時チェックの途中経過(サーボ1台ぶん)
typedef struct {
  unsigned long ok_at_start;  //チェックを始めた時の成功回数
  unsigned long err_at_start; //チェックを始めた時のエラー回数
  int follow_count;           //指令と現在位置が合っている連続回数
  bool at_rest_ok;            //自動チェック中に位置が合ったか
  int side;                   //スティックを倒している側(-1=中立付近 / 0=値が小さい側 / 1=大きい側)
  int side_count;             //その側に倒し続けている回数
  int side_follow_count;      //倒している間に位置が合っている連続回数
  bool joy_warned;            //スティックの断線扱いを表示済みか
} SelfCheckServo;

//スティックの中立と両端の値
typedef struct {
  int min_val;
  int neutral_val;
  int max_val;
} JcalRange;

//スティックの測定の途中経過(1軸ぶん)
typedef struct {
  JcalRange range;  //測った値
  long sum;         //中立の平均を出すための合計
  int count;
  int low;          //中立を測っている間の最小と最大(ふらつきの確認用)
  int high;
  int prev1;        //1つ前と2つ前の値(-1=まだ無い)
  int prev2;
} JcalAxis;

// ログ用グローバル（move_* で更新、ロガーが参照する）
extern volatile int last_rudder_pulse;
extern volatile int last_elevator_pulse;
extern volatile int last_rudder_input;
extern volatile int last_elevator_input;

//プロトタイプ宣言
// --- SteeringFunctions.ino ---
void load_EEPROM(ServoSet* servo_p);
void store_EEPROM(ServoSet* servo_p);
void calc_trim_positions(ServoSet* servo_p);
void update_steer_info(ServoSet* servo_p, int input_mode, int pulse_val);
int move_rudder(ServoSet* servo_p, int input_val);
int move_elevator(ServoSet* servo_p, int input_val);
int read_joystick(JoystickInput* joy);
void joystick_setup(JoystickInput* joy, int neutral_val);
void trim_switch_setup();
bool trim_switch_pressed(int which); //which = TRIMUP / TRIMDOWN

// --- SerialFunctions.ino ---
void update_steer_info_from_Serial();
void update_steer_info_from_CTL();
int pickup_int_from_Serial();
void print_steer_info(ServoSet* servo_p);

// --- IcsServo.ino (近藤サーボ + RS485) ---
void ics_begin();
int  ics_us_to_pos(int pulse_us, bool reverse);
bool ics_set_position(uint8_t id, int pos, int* feedback_pos);
void ics_drive_pos(ServoSet* servo_p, int pos);
void ics_drive(ServoSet* servo_p, int pulse_us);
void ics_print_status(ServoSet* servo_p);

// --- SelfCheck.ino (起動時チェック) ---
void selfcheck_update();
void selfcheck_restart();
bool selfcheck_auto_done();

// --- JoystickCalibration.ino (スティックの自動測定) ---
void joystick_calibration_load();
void joystick_calibration_start();
void joystick_calibration_cancel(const char* reason);
void joystick_calibration_reset();
bool joystick_calibration_active();
void joystick_calibration_update(int* rudder_input, int* elevator_input);
void print_joystick_info();

// --- Steering_SDLogger.ino ---
bool logger_sd_ok();
int  logger_rtc_state(char* text, int text_size);

void alert(float pitch, int sec, unsigned int sound_mode);



#endif
