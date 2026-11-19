#include <ESP32Servo.h>

Servo myServo1;  // 1つ目のサーボモーター制御用
Servo myServo2;  // 2つ目のサーボモーター制御用


const int X_PIN = A6;  // X軸方向の入力をアナログピンA6に
const int Y_PIN = A7;  // Y軸方向の入力をアナログピンA7に
const int servoPin1 = 25;     // 1つ目のサーボモーターのPWMピン
const int servoPin2 = 26;    // 2つ目のサーボモーターのPWMピン

int X_POS;    // X軸方向の読み取り値の変数
int Y_POS;    // Y軸方向の読み取り値の変数

int X_SERVO;  // X方向のサーボパルス幅(想定)
int Y_SERVO;  // Y方向のサーボパルス幅(想定)

// 本番同様のパルス幅計算(ニュートラル領域と遊びを考慮)
int calcServoPulse(int input_val, int in_min, int in_max, int in_neutral, int in_margin, int out_down, int out_neutral, int out_up) {
  int in_neutral_min = in_neutral - in_margin;
  int in_neutral_max = in_neutral + in_margin;
  
  if (input_val <= in_neutral_min){
    return map(input_val, in_min, in_neutral_min, out_down, out_neutral);
  }
  else if (input_val > in_neutral_min && input_val < in_neutral_max){
    return out_neutral;
  }
  else if (input_val >= in_neutral_max){
    return map(input_val, in_neutral_max, in_max, out_neutral, out_up);
  }
  return out_neutral;
}

void setup(){
  pinMode(X_PIN, INPUT);
  pinMode(Y_PIN, INPUT);

  Serial.begin(115200);             // シリアル通信の開始

    // サーボモーターをピンに割り当て (使用ピン, 最小パルス幅, 最大パルス幅)
  myServo1.attach(servoPin1, 500, 2500);
  myServo2.attach(servoPin2, 500, 2500);
}

void loop(){
  X_POS = analogRead(X_PIN);     // X軸方向のアナログ値を読み取る
  Y_POS = analogRead(Y_PIN);     // Y軸方向のアナログ値を読み取る

  // 本番プログラム(ラダー: X軸想定)のニュートラル・遊び・舵角設定を反映
  // input: min=0, max=4095, neutral=1845, margin=100
  // pulse: down=750, neutral=1500(デフォルト), up=2250
  X_SERVO = calcServoPulse(X_POS, 0, 4095, 1660, 100, 830, 1500, 2220);

  // 本番プログラム(エレベーター: Y軸想定)のニュートラル・遊び・舵角設定を反映
  // input: min=0, max=4095, neutral=1780, margin=100
  // pulse: down=850, neutral=1550(デフォルト), up=2250
  Y_SERVO = calcServoPulse(Y_POS, 0, 4095, 1760, 100, 830, 1550, 2220);

  myServo1.writeMicroseconds(X_SERVO);
  myServo2.writeMicroseconds(Y_SERVO);

  // シリアルモニタとプロッタ両方で見やすい形式 (ラベル:値, ラベル:値) にします
  Serial.print("X_Raw:");
  Serial.print(X_POS);
  Serial.print(",");
  Serial.print("Y_Raw:");
  Serial.print(Y_POS);
  Serial.print(",");
  Serial.print("X_Servo:");
  Serial.print(X_SERVO);
  Serial.print(",");
  Serial.print("Y_Servo:");
  Serial.println(Y_SERVO);

  delay(15);
}