/*
  Steering_SDLogger.ino
  - SDカードに2つのサーボ入力（パルス幅）、ジョイスティックの出力（A0/A1）、
    RTCの時刻をCSV形式で保存します。
  - SDまたはRTCが使えない場合はフォールバックして元のプログラム動作を妨げません。
  - 起動時にシリアルモニタで状態を表示します。
  - 既存のファイルを上書きせず、新しいフォルダを作成してログを保存します。

  必要ライブラリ:
  - SD
  - SPI
  - RTClib (AdafruitのRTClibなど)

  注意: SDカードのCSピンは環境に応じて `chipSelect` を変更してください。
*/

#include <SPI.h>
#include <SD.h>
#include <Wire.h>
#include <RTClib.h>
#include "property.h"
#include "esp_log.h"

extern ServoSet rudder;
extern ServoSet elevator;

RTC_DS3231 rtc3231;
File logFile;
bool sdAvailable = false;
bool rtcAvailable = false;
bool sdHeaderWritten = false;     //ログの1行目を実際に書き込めたか(起動時チェック用)
int rtcState = RTC_STATE_NONE;    //時計の状態(起動時チェック用)
String folderName;
DateTime rtcBaseTime;
unsigned long rtcBaseMillis = 0;

// CSV ファイルのハンドル名
String createLogFolder();
String createLogFileName(const String &folder);
String getTimestampString();


void loggerSetup() {
  Serial.begin(115200);
  delay(50);
  Serial.println("--- Steering SD Logger 起動 ---");
  // I2C ドライバの大量エラーログを抑制
  esp_log_level_set("*", ESP_LOG_NONE);
  esp_log_level_set("i2c.master", ESP_LOG_NONE);
  esp_log_level_set("i2c", ESP_LOG_NONE);
  esp_log_level_set("Wire", ESP_LOG_NONE);
  esp_log_level_set("Wire1", ESP_LOG_NONE);
  // ロガーはメインの計算結果を参照するため個別の入力ピン設定は不要

  // SD 初期化
  Serial.print("SD 初期化: CS=");
  Serial.println(SD_CS_PIN);
  if (SD.begin(SD_CS_PIN)) {
    sdAvailable = true;
    Serial.println("SD 初期化に成功しました。");
  } else {
    sdAvailable = false;
    Serial.println("SD 初期化に失敗しました。SDなしで動作します。");
  }

  // RTC 初期化: DS3231 のみを使用
  if (rtc3231.begin()) {
    rtcAvailable = true;
    rtcState = RTC_STATE_OK;
    if (rtc3231.lostPower()) {
      Serial.println("RTC(DS3231) の電源が失われているようです。コンパイル時刻で補正します。");
      rtcState = RTC_STATE_RESET;
      rtc3231.adjust(DateTime(F(__DATE__), F(__TIME__)));
    } else {
      Serial.println("RTC(DS3231) 初期化に成功しました。");
    }
    rtcBaseTime = rtc3231.now();
    rtcBaseMillis = millis();
    if (rtcState == RTC_STATE_OK && rtcBaseTime.unixtime() < DateTime(F(__DATE__), F(__TIME__)).unixtime()) {
      rtcState = RTC_STATE_OLD;
    }
  } else {
    rtcAvailable = false;
    Serial.println("RTC が見つかりません。内部タイマで代用します。");
  }

  // SD が使えるならフォルダとファイルを作る
  if (sdAvailable) {
    folderName = createLogFolder();
    String filePath = createLogFileName(folderName);
    logFile = SD.open(filePath.c_str(), FILE_WRITE);
    if (logFile) {
      Serial.print("ログファイルを作成/オープンしました: ");
      Serial.println(filePath);
      // CSV ヘッダ
      //  servo*_us      : サーボへの指令(パルス幅[us]換算)
      //  joyX / joyY    : ジョイスティック入力(フィルタ後)
      //  servo*_fb_pos  : 近藤サーボが返してきた現在位置(ICS値 3500~11500, -1=返事なし)
      //  servo*_ics_err : ICS通信エラーの累計回数(増え方でノイズの多さが分かる)
      logFile.println("timestamp,servo1_us,servo2_us,joyX,joyY,servo1_fb_pos,servo2_fb_pos,servo1_ics_err,servo2_ics_err");
      logFile.flush();
      sdHeaderWritten = (logFile.size() > 0);
    } else {
      Serial.println("ログファイルのオープンに失敗しました。SDログは無効化します。");
      sdAvailable = false;
    }
  }

  Serial.print("セットアップ完了。SD:"); Serial.print(sdAvailable ? "OK" : "NO");
  Serial.print("  RTC:"); Serial.println(rtcAvailable ? "OK" : "NO");
}

//SDカードにログを書けているか(起動した時の結果)
bool logger_sd_ok() {
  return sdAvailable && sdHeaderWritten;
}

//時計の状態を返す。text には今の時刻を入れる
int logger_rtc_state(char* text, int text_size) {
  snprintf(text, text_size, "%s", getTimestampString().c_str());
  return rtcState;
}

void loggerLoop() {
  static unsigned long lastLogMs = 0;
  const unsigned long interval = 200;
  unsigned long nowMs = millis();
  if (nowMs - lastLogMs < interval) return;
  lastLogMs = nowMs;

  // メインループが計算した最新値を原子的にスナップショットしてログする
  int rudder_pulse;
  int elevator_pulse;
  int rudder_input;
  int elevator_input;

  noInterrupts();
  rudder_pulse = last_rudder_pulse;
  elevator_pulse = last_elevator_pulse;
  rudder_input = last_rudder_input;
  elevator_input = last_elevator_input;
  interrupts();

  String ts = getTimestampString();
  String line = ts + "," + String(rudder_pulse) + "," + String(elevator_pulse) + "," + String(rudder_input) + "," + String(elevator_input)
              + "," + String(rudder.ics.last_feedback_pos) + "," + String(elevator.ics.last_feedback_pos)
              + "," + String(rudder.ics.err_count) + "," + String(elevator.ics.err_count);

  // シリアルにはログ行を出力しない（起動ステータスのみ出力）。SD に書き込めるなら書き込む
  if (sdAvailable && logFile) {
    logFile.println(line);
    logFile.flush();
  }
}

// フォルダ名を作成（RTCが使える場合は日時、使えなければミリ秒）
String createLogFolder() {
  char buf[40];
  if (rtcAvailable) {
    sprintf(buf, "LOG_%04d%02d%02d_%02d%02d%02d", rtcBaseTime.year(), rtcBaseTime.month(), rtcBaseTime.day(), rtcBaseTime.hour(), rtcBaseTime.minute(), rtcBaseTime.second());
  } else {
    unsigned long ms = millis();
    sprintf(buf, "LOG_%lu", ms);
  }
  String name = String(buf);
  Serial.print("フォルダ名: "); Serial.println(name);
  if (!SD.exists(name.c_str())) {
    Serial.println("フォルダが存在しません。作成を試みます...");
    if (SD.mkdir(name.c_str())) {
      Serial.print("SD にフォルダ作成: "); Serial.println(name);
    } else {
      Serial.print("フォルダ作成失敗: "); Serial.println(name);
      Serial.println("原因の可能性: SDカード容量満杯 / SDカード不良 / 権限不足");
      Serial.println("ルート直下のログファイルに切り替えます。");
      return String("");
    }
  } else {
    Serial.print("フォルダは既に存在します: "); Serial.println(name);
  }
  return name;
}

// フォルダ内で未使用のファイル名を作る: /FOLDER/logNNN.csv
String createLogFileName(const String &folder) {
  char path[80];
  for (int i = 0; i < 1000; i++) {
    sprintf(path, "%s/log%03d.csv", folder.c_str(), i);
    if (!SD.exists(path)) {
      return String(path);
    }
  }
  // もし全て埋まっていたら最終ファイル名
  sprintf(path, "%s/log999.csv", folder.c_str());
  return String(path);
}

// タイムスタンプ文字列を返す。RTCが無い場合はミリ秒で代用
String getTimestampString() {
  char buf[32];
  if (rtcAvailable) {
    unsigned long elapsedSeconds = (millis() - rtcBaseMillis) / 1000UL;
    DateTime now(rtcBaseTime.unixtime() + elapsedSeconds);
    sprintf(buf, "%04d-%02d-%02d %02d:%02d:%02d", now.year(), now.month(), now.day(), now.hour(), now.minute(), now.second());
  } else {
    unsigned long ms = millis();
    sprintf(buf, "%lu", ms);
  }
  return String(buf);
}
