#include <ESP32Servo.h>

Servo myServo1;  // 1つ目のサーボモーター制御用
Servo myServo2;  // 2つ目のサーボモーター制御用

// ピンの割り当て
const int joystickPin1 = A6; // 1つ目のジョイスティックのアナログピン
const int joystickPin2 = A7; // 2つ目のジョイスティックのアナログピン
const int servoPin1 = 25;     // 1つ目のサーボモーターのPWMピン
const int servoPin2 = 26;    // 2つ目のサーボモーターのPWMピン

void setup() {
  // デバッグ用シリアル通信の開始
  Serial.begin(115200);

  // サーボモーターをピンに割り当て (使用ピン, 最小パルス幅, 最大パルス幅)
  myServo1.attach(servoPin1, 500, 2500);
  myServo2.attach(servoPin2, 500, 2500);
}

void loop() {
  // 1. ジョイスティックの値を読み取る (12bit ADCの場合、0 〜 4095の範囲)
  int joyValue1 = analogRead(joystickPin1);
  int joyValue2 = analogRead(joystickPin2);

  // 2. 読み取った値(0〜4095)をサーボモーターのパルス幅(500〜2500μs)に変換する
  int pulseWidth1 = map(joyValue1, 0, 4095, 500, 2500);
  int pulseWidth2 = map(joyValue2, 0, 4095, 500, 2500);

  // 3. サーボモーターにパルス幅を指示して動かす
  myServo1.writeMicroseconds(pulseWidth1);
  myServo2.writeMicroseconds(pulseWidth2);

  // 4. シリアルモニタとシリアルプロッタの両方で見やすい形式で出力
  //    (変数名:値, 変数名:値 の形式にするとプロッタで自動的に凡例が付きます)
  Serial.print("Joy1:");
  Serial.print(joyValue1);
  Serial.print(",Pulse1:");
  Serial.print(pulseWidth1);
  Serial.print(",Joy2:");
  Serial.print(joyValue2);
  Serial.print(",Pulse2:");
  Serial.println(pulseWidth2);

  // 5. 動作を安定させるための短い待機時間
  delay(15);
}
