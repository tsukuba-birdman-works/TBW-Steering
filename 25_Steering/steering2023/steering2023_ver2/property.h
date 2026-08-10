/*大域変数やマクロ定義*/

#ifndef _PROPERTY_
#define _PROPERTY_


//参照系
#include <ESP32Servo.h>
#include <EEPROM.h>
#include <Wire.h>


//ピン定義(操舵系)
#define RUDDER_IN_PIN     A6 //ジョイスティック入力ピン(ラダー) ピン番号34!!
#define ELEVATOR_IN_PIN   A7 //ジョイスティック入力ピン(エレベーター) ピン番号35!!
#define RUDDER_OUT_PIN    25 //サーボ出力ピン(ラダー)
#define ELEVATOR_OUT_PIN  26//サーボ出力ピン(エレベーター)


//ピン定義(SDカード系)
#define SD_CS_PIN      5 //SDカードのCSピン
#define SD_SCK_PIN    18 //SDカードのSCKピン
#define SD_MISO_PIN   19 //SDカードのMISOピン
#define SD_MOSI_PIN   23 //SDカードのMOSIピン


//ピン定義(舵角チェック操作盤系)
#define CTL_LCD_SDA_PIN     21 //LCDのSDAピン
#define CTL_LCD_SCL_PIN     22 //LCDのSCLピン
#define CTL_ROLYCON1_PIN    17 //ロリコン1番ピン
#define CTL_ROLYCON2_PIN    27 //ロリコン2番ピン
#define CTL_TAILMODE_PIN    12 //ラダーかエレベータかを選ぶスイッチのピン
#define CTL_UNDMODE_U_PIN   13 //UPかNEUTRALかを選ぶスイッチのピン
#define CTL_UNDMODE_D_PIN   14 //NEUTRALかDOWNかを選ぶスイッチのピン
#define CTL_ACTIVEMODE_PIN  15 //ウォークマンのピン
#define CTL_UPDATE_PIN      16 //舵角値アップデート用のピン
#define CTL_ALERT_PIN        3 //圧電ブザー用のピン


//マクロ定義(隠語)
#define RUDDER    0
#define ELEVATOR  1

#define UP        0
#define NEUTRAL   1
#define DOWN      2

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
  int eepromAddress_up_low;         //EEPROMアップ時角度格納アドレス(下位ビット)
  int eepromAddress_up_high;        //EEPROMアップ時角度格納アドレス(上位ビット)
  int eepromAddress_neutral_low;    //EEPROMニュートラル時角度格納アドレス(下位ビット)
  int eepromAddress_neutral_high;   //EEPROMニュートラル時角度格納アドレス(上位ビット)
  int eepromAddress_down_low;       //EEPROMダウン時角度格納アドレス(下位ビット)
  int eepromAddress_down_high;      //EEPROMダウン時角度格納アドレス(上位ビット)
} ServoSet;


//クラス宣言
class SO1602Class { //LCD(SO1602)用のクラス
  private:
    //レジスターセレクト
    const uint8_t RS_CMD = 0b00000000;   //0x00
    const uint8_t RS_DATA = 0b01000000;  //0x40

    //コマンド
    const uint8_t DISPLAY_ON = 0b00001100;    //0x0C カーソルオフ&ブリンクオフ
    const uint8_t CLEAR_DISPLAY = 0b00000001; //0x01
    const uint8_t RETURN_HOME = 0b00000010;   //0x02
    const uint8_t RE_HIGH = 0b00101010;       //0x2A RE=1
    const uint8_t RE_LOW = 0b00101000;        //0x02 RE=0
    const uint8_t SD_HIGH = 0b01111001;       //0x79 SD=1
    const uint8_t SD_LOW = 0b01111000;        //0x78 SD=0
    const uint8_t SET_CONTRAST = 0b10000001;  //0x81
    const uint8_t EXTEND_DEFAULT = 0b00001000;//0x08
    const uint8_t EXTEND_BW_INV = 0b00001010; //0x0A
    
    void write_data(uint8_t);
    void write_command(uint8_t);
    void set_contrast(uint8_t);
  
  public:
    uint8_t addr = 0x3C; //スレーブアドレス(可変)
  
    void setup(uint8_t);
    void output(String, String);
};


//プロトタイプ宣言
void load_EEPROM(ServoSet* servo_p);
void store_EEPROM(ServoSet* servo_p);
void update_steer_info(ServoSet* servo_p, int input_mode, int pulse_val);
void update_steer_info_from_Serial();
void update_steer_info_from_CTL();
void alert(float pitch, int sec, unsigned int sound_mode);
int move_steer(ServoSet* servo_p, int input_val);
int pickup_int_from_Serial();
void print_steer_info(ServoSet* servo_p);
void display_steer_info(SO1602Class* lcd_p, int which_re, int which_und, int condition, int old_val, int new_val);


#endif
