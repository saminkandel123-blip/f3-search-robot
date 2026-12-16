#include "Arduino.h"
#include "avr/io.h"
//==================================================================
//  探索ロボットの製作【使用ユニット】センサユニットＡ／Ｂ／Ｃ
//  超音波センサを使用した距離計測
//  Arduino UNO（ＡＶＲマイコン）プログラム　★AVRコマンドで記述
//  2025.7.3  Rev.1.1  H.Sasaki 
//  【F3班 2026.12.16】診断用: 後ろの距離センサ（Trig A5 / Echo D11）。check2b（配布 sketch1 のピン変更版）をもとに、
//  Echo を待つ2か所の while に上限をつけただけ（【F3班 診断】の行）。止まる代わりに次を表示して続ける。
//    NO_START : Trig を出しても Echo が HIGH にならない（30ms 待った）
//    STUCK_HI : Echo が HIGH のまま戻らない（60ms 待った）
//  【F3班 2026.12.15】部品チェック2b: 後ろの距離センサ。配布の sketch1 をもとに、
//  ピンだけ F3班の後ろ（Trig A5 = D19、Cポートの5番 / Echo D11）に合わせた。【F3班】の行だけ変更
//==================================================================
#define  Trig_pin  19  //測距離センサのトリガーピン番号（A5）【F3班: sketch1 は 12】
#define  Echo_pin  11  //測距離センサのエコーピン番号【F3班: sketch1 は 13】

long int L1_val=0;
unsigned long time_high =0;
unsigned long time_low =0;

int WAIT_BUZZER = 500;
//==================================================================
void setup() {

  Serial.begin(9600);  //シリアルモニタ開始（速度9600bps）
//  IDEメニューの「ツール」→「シリアルモニタ」でモニタ開始

  DDRC = DDRC | B00100000;  //初期設定（Ａ５を出力ポート設定）【F3班: sketch1 は DDRB（Ｄ１２）】

// 注意！　同一チャネルに属する他のポートがある場合は同時にセットする
// 参考：上記をArduinoの言語で記述する場合と比べ，行数削減＆実行速度ＵＰにつながる
}
//=================================================================
void loop() {       //メインループ関数

// 距離計測 ///
    PORTC &=~_BV(5);      //Trigピン（A5）を2uS間Lowレベル設定【F3班: sketch1 は PORTB の4番（12pin）】
    delayMicroseconds(2);
    PORTC |= _BV(5);      //Trigピンを10uS間Highレベル設定【F3班】
    delayMicroseconds(10); 
    PORTC &=~_BV(5);      //【F3班】

//Echo_pinがHighレベルになり計測開始，Lowに戻るまでの時間計測を行う。
  unsigned long t0 = micros();                                   //【F3班 診断】待ち始めの時刻
  while (digitalRead(11) == LOW) {                                //EchoピンがLOWの間は空実行（そのまま何もしない）
    if (micros() - t0 > 30000UL) {                                //【F3班 診断】30ms たっても HIGH にならない
      Serial.print("\n""L_Sensor L1=""\t"); Serial.println("NO_START");  //【F3班 診断】
      delay(5); return;                                           //【F3班 診断】次の測定へ
    }
  }
          time_high = micros();               //EchoピンがHIGH状態の時間取得
  while (digitalRead(11)==HIGH){                                 //【F3班: sketch1 は 13】
    if (micros() - time_high > 60000UL) {                         //【F3班 診断】60ms たっても LOW に戻らない
      Serial.print("\n""L_Sensor L1=""\t"); Serial.println("STUCK_HI");  //【F3班 診断】
      delay(5); return;                                           //【F3班 診断】次の測定へ
    }
  }
          time_low =micros();                //EchoピンがLOW状態の時間取得
  
  L1_val = (time_low-time_high) / 58.5; //物体との距離を求める
     
    Serial.print("\n""L_Sensor L1=""\t");  // シリアルモニタへ表示
    Serial.println(L1_val);    // シリアルモニタへ表示
     //注意！　シリアルモニタ表示は本番走行時には全てコメントとすること

 delay(5);
 //2025年度以降購入のセンサで、大きな値(距離)が入力された際に、このdelayがないと測距が途中で止まることがある。
}
