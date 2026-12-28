// Data logger: two NTC thermistors (A0 hot side, A1 cold side) and Peltier voltage (A2)
// CSV columns: t_s, ADC counts N0..N2, NTC resistances R0/R1, temperatures T0/T1 [°C], Vpeltier [V]

const uint8_t PIN_NTC_HOT  = A0;
const uint8_t PIN_NTC_COLD = A1;
const uint8_t PIN_PELTIER  = A2;   // max 5 V on the pin!

const float VCC = 5.0;             // measure it with a multimeter
const float RL  = 12100.0;
const float ADC_MAX = 1023.0;

const double SH_A = 7.63e-4;
const double SH_B = 2.088e-4;
const double SH_C = 1.23e-7;

const unsigned long TS_MS = 10;  // sampling period
const uint8_t N_AVG = 16;

unsigned long tNext;

float readAvg(uint8_t pin) {
  unsigned long s = 0;
  for (uint8_t i = 0; i < N_AVG; i++) s += analogRead(pin);
  return (float)s / N_AVG;
}

double ntcTempC(double R) {
  double l = log(R);
  return 1.0 / (SH_A + SH_B * l + SH_C * l * l * l) - 273.15;
}

void setup() {
  Serial.begin(115200);
  Serial.println(F("t_s,N0,N1,N2,R0,R1,T0,T1,Vpeltier"));
  tNext = millis();
}

void loop() {
  unsigned long now = millis();
  if ((long)(now - tNext) < 0) return;
  tNext += TS_MS;

  float t = now / 1000.0;

  float n0 = readAvg(PIN_NTC_HOT);
  float n1 = readAvg(PIN_NTC_COLD);
  float n2 = readAvg(PIN_PELTIER);

  float v0 = VCC * n0 / ADC_MAX, v1 = VCC * n1 / ADC_MAX;
  float R0 = RL * v0 / (VCC - v0);
  float R1 = RL * v1 / (VCC - v1);
  float T0 = ntcTempC(R0), T1 = ntcTempC(R1);
  float vp = VCC * n2 / ADC_MAX;

  Serial.print(t, 2);  Serial.print(',');
  Serial.print(n0, 2); Serial.print(',');
  Serial.print(n1, 2); Serial.print(',');
  Serial.print(n2, 2); Serial.print(',');
  Serial.print(R0, 1); Serial.print(',');
  Serial.print(R1, 1); Serial.print(',');
  Serial.print(T0, 3); Serial.print(',');
  Serial.print(T1, 3); Serial.print(',');
  Serial.println(vp, 4);
}