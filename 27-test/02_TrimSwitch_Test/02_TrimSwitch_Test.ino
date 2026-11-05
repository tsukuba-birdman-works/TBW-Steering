/*
  02_TrimSwitch_Test.ino
  トリムスイッチ単体テストプログラム
  
  [目的]
  - トリムUP(GPIO16) と トリムDOWN(GPIO17) のタクトスイッチ/トグルスイッチの動作確認。
  - チャタリングの発生状況や、正常にLOW(押下) / HIGH(解放) が判定できるか確認する。
  
  [ピン配置]
  - トリムUP   : GPIO 16 (内部プルアップ INPUT_PULLUP)
  - トリムDOWN : GPIO 17 (内部プルアップ INPUT_PULLUP)
  - スイッチの反対側端子 : GND (スイッチを押すとGNDに短絡してLOWになる)
  
  [シリアルモニタ]
  - 115200 bps
*/

#define TRIM_UP_PIN    16
#define TRIM_DOWN_PIN  17

#define DEBOUNCE_MS 20

struct SwitchTest {
  int pin;
  const char* name;
  bool pressed;
  bool last_raw;
  unsigned long change_ms;
  unsigned long count;
};

SwitchTest sw_up   = {TRIM_UP_PIN,   "TRIM UP  ", false, false, 0, 0};
SwitchTest sw_down = {TRIM_DOWN_PIN, "TRIM DOWN", false, false, 0, 0};

void updateSwitch(SwitchTest* sw) {
  bool raw = (digitalRead(sw->pin) == LOW);
  unsigned long now = millis();

  if (raw != sw->last_raw) {
    sw->last_raw = raw;
    sw->change_ms = now;
  }

  if (raw != sw->pressed && (now - sw->change_ms) >= DEBOUNCE_MS) {
    sw->pressed = raw;
    if (sw->pressed) {
      sw->count++;
      Serial.print("[PRESSED] ");
      Serial.print(sw->name);
      Serial.print(" (Total: ");
      Serial.print(sw->count);
      Serial.println(" times)");
    } else {
      Serial.print("[RELEASE] ");
      Serial.println(sw->name);
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(TRIM_UP_PIN, INPUT_PULLUP);
  pinMode(TRIM_DOWN_PIN, INPUT_PULLUP);
  delay(1000);

  Serial.println("\n===================================");
  Serial.println("  02. Trim Switch Test (ESP32)");
  Serial.println("===================================");
  Serial.println("トリムスイッチを押して、シリアル出力とカウントを確認してください。\n");
}

void loop() {
  updateSwitch(&sw_up);
  updateSwitch(&sw_down);
  delay(5);
}

