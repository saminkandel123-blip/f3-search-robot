// 診断用2: Trig を1本ずつ出し、D13 と D11 がいつ High になり、いつ Low に戻るかを見る
void setup() {
  Serial.begin(9600);
  pinMode(12, OUTPUT); digitalWrite(12, LOW);
  pinMode(19, OUTPUT); digitalWrite(19, LOW);
  pinMode(13, INPUT); pinMode(11, INPUT);
  delay(500);
}
void fire(int trig) {
  long up13=-1, dn13=-1, up11=-1, dn11=-1;
  int s13=digitalRead(13), s11=digitalRead(11);
  Serial.print("trig D"); Serial.print(trig); Serial.print(" before: D13="); Serial.print(s13); Serial.print(" D11="); Serial.print(s11);
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long t0 = micros();
  int p13=s13, p11=s11;
  while (micros()-t0 < 250000UL) {
    int a=digitalRead(13), b=digitalRead(11); long t=micros()-t0;
    if (a!=p13) { if (a) {if(up13<0) up13=t;} else {if(dn13<0) dn13=t;} p13=a; }
    if (b!=p11) { if (b) {if(up11<0) up11=t;} else {if(dn11<0) dn11=t;} p11=b; }
  }
  Serial.print(" | D13 up="); Serial.print(up13); Serial.print(" down="); Serial.print(dn13);
  Serial.print(" | D11 up="); Serial.print(up11); Serial.print(" down="); Serial.println(dn11);
}
void loop() {
  fire(12); delay(300);
  fire(19); delay(300);
}
