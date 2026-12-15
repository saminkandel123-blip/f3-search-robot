// 診断用3: Trig を一切出さずに 1 秒間、D11 と D13 の High パルスを数える
void setup() {
  Serial.begin(9600);
  pinMode(12, OUTPUT); digitalWrite(12, LOW);
  pinMode(19, OUTPUT); digitalWrite(19, LOW);
  pinMode(13, INPUT); pinMode(11, INPUT);
}
void loop() {
  unsigned long t0=micros(), r11=0, r13=0, h11=0, h13=0, last=t0;
  int p11=digitalRead(11), p13=digitalRead(13);
  while (micros()-t0 < 1000000UL) {
    unsigned long t=micros(); int a=digitalRead(11), b=digitalRead(13);
    if (a && !p11) r11++; if (b && !p13) r13++;
    if (a) h11 += t-last; if (b) h13 += t-last;
    last=t; p11=a; p13=b;
  }
  Serial.print("no trig 1s: D11 rises="); Serial.print(r11); Serial.print(" highTime_us="); Serial.print(h11);
  Serial.print(" | D13 rises="); Serial.print(r13); Serial.print(" highTime_us="); Serial.println(h13);
}
