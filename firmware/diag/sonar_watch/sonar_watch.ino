#include "Arduino.h"
#include "avr/io.h"
//==================================================================
//  探索ロボットの製作【使用ユニット】センサユニットＡ／Ｂ／Ｃ
//  超音波センサを使用した距離計測
//  Arduino UNO（ＡＶＲマイコン）プログラム　★AVRコマンドで記述
//  2025.7.3  Rev.1.1  H.Sasaki 
//  【F3班 2026.12.16】診断用: 前の距離センサの表示が途中で止まる原因を見る。配布の sketch1 をもとに、
//  Echo を待つ2か所の while に上限をつけただけ（【F3班】の行）。止まる代わりに次を表示して続ける。
//    NO_START : Trig を出しても Echo が HIGH にならない（30ms 待った）
//    STUCK_HI : Echo が HIGH のまま戻らない（60ms 待った）
//==================================================================
#define  Trig_pin  12  //測距離センサのトリガーピン番号
#define  Echo_pin  13  //測距離センサのエコーピン番号

long int L1_val=0;
unsigned long time_high =0;
unsigned long time_low =0;

int WAIT_BUZZER = 500;
//==================================================================
void setup() {

  Serial.begin(9600);  //シリアルモニタ開始（速度9600bps）
//  IDEメニューの「ツール」→「シリアルモニタ」でモニタ開始

  DDRB = DDRB | B00010000;  //初期設定（Ｄ１２を出力ポート設定）

// 注意！　同一チャネルに属する他のポートがある場合は同時にセットする
// 参考：上記をArduinoの言語で記述する場合と比べ，行数削減＆実行速度ＵＰにつながる
}
//=================================================================
void loop() {       //メインループ関数

// 距離計測 ///
    PORTB &=~_BV(4);      //Trigピン（12pin）を2uS間Lowレベル設定
    delayMicroseconds(2);
    PORTB |= _BV(4);      //Trigピンを10uS間Highレベル設定
    delayMicroseconds(10); 
    PORTB &=~_BV(4);

//Echo_pinがHighレベルになり計測開始，Lowに戻るまでの時間計測を行う。
  unsigned long t0 = micros();                                   //【F3班】待ち始めの時刻
  while (digitalRead(13) == LOW) {                                //EchoピンがLOWの間は空実行（そのまま何もしない）
    if (micros() - t0 > 30000UL) {                                //【F3班】30ms たっても HIGH にならない
      Serial.print("\n""L_Sensor L1=""\t"); Serial.println("NO_START");  //【F3班】
      delay(5); return;                                           //【F3班】次の測定へ
    }
  }
          time_high = micros();               //EchoピンがHIGH状態の時間取得
  while (digitalRead(13)==HIGH){
    if (micros() - time_high > 60000UL) {                         //【F3班】60ms たっても LOW に戻らない
      Serial.print("\n""L_Sensor L1=""\t"); Serial.println("STUCK_HI");  //【F3班】
      delay(5); return;                                           //【F3班】次の測定へ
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
