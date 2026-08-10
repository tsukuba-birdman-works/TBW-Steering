/*メインプログラム*/

#include "property.h"
#include "pitch.h"


ServoSet rudder;
ServoSet elevator;
SO1602Class lcd;


void setup(){
  //通信系のセットアップ
  Serial.begin(115200);
  EEPROM.begin(1024);
  Wire.begin();

  //ピン出力のセットアップ
  pinMode(CTL_ROLYCON1_PIN, INPUT);
  pinMode(CTL_ROLYCON2_PIN, INPUT);
  pinMode(CTL_TAILMODE_PIN, INPUT);
  pinMode(CTL_UNDMODE_U_PIN, INPUT);
  pinMode(CTL_UNDMODE_D_PIN, INPUT);
  pinMode(CTL_ACTIVEMODE_PIN, INPUT);
  pinMode(CTL_UPDATE_PIN, INPUT);

  //ラダーのセットアップ
  Serial.println("\nrudder setup begin.");
  rudder.name = RUDDER;
  rudder.pulse_min_val = 750;             //サーボごとに変える!!
  rudder.pulse_max_val = 2250;            //サーボごとに変える!!
  rudder.input_min_val = 0;               //ジョイスティックごとに変える!!
  rudder.input_max_val = 4095;            //ジョイスティックごとに変える!!
  rudder.input_neutral_val = 1950;        //ジョイスティックごとに変える!!
  rudder.input_neutral_margin_val = 300;  //ジョイスティックごとに変える!!
  rudder.eepromAddress_up_low = 0;
  rudder.eepromAddress_up_high = 1;
  rudder.eepromAddress_neutral_low = 2;
  rudder.eepromAddress_neutral_high = 3;
  rudder.eepromAddress_down_low = 4;
  rudder.eepromAddress_down_high = 5;
  rudder.handler.setPeriodHertz(50);
  rudder.handler.attach(RUDDER_OUT_PIN, rudder.pulse_min_val, rudder.pulse_max_val);
  load_EEPROM(&rudder);
  Serial.println("rudder setup completed.");

  //エレベーターのセットアップ
  Serial.println("\nelevator setup begin.");
  elevator.name = ELEVATOR;
  elevator.pulse_min_val = 750;           //サーボごとに変える!!
  elevator.pulse_max_val = 2250;          //サーボごとに変える!!
  elevator.input_min_val = 0;             //ジョイスティックごとに変える!!
  elevator.input_max_val = 4095;          //ジョイスティックごとに変える!!
  elevator.input_neutral_val = 1940;      //ジョイスティックごとに変える!!
  elevator.input_neutral_margin_val = 300; //ジョイスティックごとに変える!!
  elevator.eepromAddress_up_low = 6;
  elevator.eepromAddress_up_high = 7;
  elevator.eepromAddress_neutral_low = 8;
  elevator.eepromAddress_neutral_high = 9;
  elevator.eepromAddress_down_low = 10;
  elevator.eepromAddress_down_high = 11;
  elevator.handler.setPeriodHertz(50);
  elevator.handler.attach(ELEVATOR_OUT_PIN, elevator.pulse_min_val, elevator.pulse_max_val);
  load_EEPROM(&elevator);
  Serial.println("elevator setup completed.");

  //ラダーとエレベーターをニュートラル位置に動かす
  move_steer(&rudder, rudder.input_neutral_val);
  move_steer(&elevator, elevator.input_neutral_val);

  //現在の操舵情報を表示
  print_steer_info(&rudder);
  print_steer_info(&elevator);

  //シリアルモニタの使い方を表示
  Serial.println("\n[USAGE]");
  Serial.println(" push following command as,");
  Serial.println(" rudder   : UP/N/DOWN -> [ru/rn/rd]+(number)");
  Serial.println(" elevator : UP/N/DOWN -> [eu/en/ed]+(number)");
  Serial.println(" (Ex) => \"ru1000\" means \"RUDDER, UP, 1000Hz\"");
}


void loop(){
  //シリアル入力が入ったら舵角チェックモードに移行
  if (Serial.available() > 0){
    delay(50);
    update_steer_info_from_Serial();
  }

 Serial.println(digitalRead(CTL_ACTIVEMODE_PIN));
  
//  //舵角チェック用基盤が繋がれたら舵角チェックモードに移行
 if (digitalRead(CTL_ACTIVEMODE_PIN)==ACTIVE && digitalRead(CTL_ACTIVEMODE_PIN)==ACTIVE){
    delay(50);
    update_steer_info_from_CTL();
  }

  lcd.setup(0x3C);

 Serial.println(analogRead(ELEVATOR_IN_PIN));
 Serial.println(analogRead(RUDDER_IN_PIN));
 Serial.println(analogRead(ELEVATOR_OUT_PIN));
 Serial.println(analogRead(RUDDER_OUT_PIN));

  move_steer(&rudder, analogRead(RUDDER_IN_PIN));     //ラダーを動かす
  move_steer(&elevator, analogRead(ELEVATOR_IN_PIN)); //エレベーターを動かす

  delay(10);
}
