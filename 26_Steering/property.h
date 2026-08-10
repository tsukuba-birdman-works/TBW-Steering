/*大域変数やマクロ定義*/

#ifndef _PROPERTY_
#define _PROPERTY_


//参照系
#include <ESP32Servo.h>
#include <EEPROM.h>
#include <Wire.h>


//ピン定義(ジョイスティック・サーボ系)
#define RUDDER_IN_PIN     A6 //ジョイスティック入力ピン(ラダー) ピン番号34!!
#define ELEVATOR_IN_PIN   A7 //ジョイスティック入力ピン(エレベーター) ピン番号35!!
#define RUDDER_OUT_PIN    25 //サーボ出力ピン(ラダー)
#define ELEVATOR_OUT_PIN  26//サーボ出力ピン(エレベーター)

//トリムスイッチピン定義
#define TRIM_UP_PIN       16 //トリムアップスイッチ
#define TRIM_DOWN_PIN     17 //トリムダウンスイッチ

//ピン定義(SDカード系)
#define SD_CS_PIN      5 //SDカードのCSピン
#define SD_SCK_PIN    18 //SDカードのSCKピン
#define SD_MISO_PIN   19 //SDカードのMISOピン
#define SD_MOSI_PIN   23 //SDカードのMOSIピン


//マクロ定義(隠語)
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


//構造体定義
typedef struct {
  Servo handler;      //制御対象
  int name;           //識別名(隠語)
  int pulse_min_val;  //サーボの最小制御可能角度(パルス幅で表記)
  int pulse_max_val;  //サーボの最大制御可能角度(パルス幅で表記)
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
  int eepromAddress_trim_up_low;    //EEPROMトリムアップ時角度格納アドレス(下位ビット)
  int eepromAddress_trim_up_high;   //EEPROMトリムアップ時角度格納アドレス(上位ビット)
  int eepromAddress_trim_down_low;  //EEPROMトリムダウン時角度格納アドレス(下位ビット)
  int eepromAddress_trim_down_high; //EEPROMトリムダウン時角度格納アドレス(上位ビット)
} ServoSet;

// ログ用グローバル（move_* で更新、ロガーが参照する）
extern volatile int last_rudder_pulse;
extern volatile int last_elevator_pulse;
extern volatile int last_rudder_input;
extern volatile int last_elevator_input;

//プロトタイプ宣言
void load_EEPROM(ServoSet* servo_p);
void store_EEPROM(ServoSet* servo_p);
void update_steer_info(ServoSet* servo_p, int input_mode, int pulse_val);
void update_steer_info_from_Serial();
void update_steer_info_from_CTL();
void alert(float pitch, int sec, unsigned int sound_mode);
int move_rudder(ServoSet* servo_p, int input_val);
int move_elevator(ServoSet* servo_p, int input_val);
int pickup_int_from_Serial();
void print_steer_info(ServoSet* servo_p);



#endif
