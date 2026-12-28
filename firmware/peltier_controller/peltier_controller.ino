// Modular PI + static / dynamic feedforward controller (2nd-order models, Vf_ref = 0 V)
// Edit ONLY the parameters in the TEST CONFIGURATION section before uploading to the Arduino Uno.

// ======================= TEST CONFIGURATION (EDIT HERE) =======================
// 0 = Single step (6 V -> 12 V at t = 250 s until the end of the test)
// 1 = "Standard" multi-step (6 -> 12 -> 8 -> 4 -> 10 V)
// 2 = Random multi-step (Vf in [4, 12] V, step duration in [20, 60] s)
// 3 = Random multi-ramp  (Vf in [4, 12] V, ramp duration in [20, 60] s)
const uint8_t INPUT_PROFILE = 1;

// 0 = PI only
// 1 = PI + static feedforward (mu = 0.004989)
// 2 = PI + dynamic feedforward M_d(z)
const uint8_t CONTROL_MODE = 2;

// Used only if CONTROL_MODE == 2:
// 0 = full M(z) (3rd-order direct form from MATLAB)
// 1 = M(z) split into 3 cascaded 1st-order stages (better for float32)
const uint8_t FF_DYN_MODE = 1;

// Fixed seed for the random inputs (INPUT_PROFILE 2 and 3)
const unsigned long SEED = 42;
// ===============================================================================

// Hardware pins and sensor constants
const uint8_t PIN_NTC_HOT  = A0;
const uint8_t PIN_NTC_COLD = A1;
const uint8_t PIN_PELTIER  = A2;
const uint8_t PIN_VE       = 9;      // heater MOSFET (0-6 V)
const uint8_t PIN_VF       = 10;     // fan MOSFET    (0-12 V)

const float  VCC  = 5.0f;
const float  RL   = 12100.0f;
const double SH_A = 7.63e-4;
const double SH_B = 2.088e-4;
const double SH_C = 1.23e-7;

// Timing and references (same values as matlab/main.m)
const unsigned long TS_MS = 200;     // sampling period: 0.2 s
const float TS_S          = 0.2f;
const float V_REF         = 0.16f;   // [V] Peltier voltage set-point
const float VF_REF        = 0.0f;    // [V] fan reference: fan off (dVf = Vf - VF_REF)
const float T0_MAX        = 85.0f;   // [°C] safety threshold on the hot side

// Disturbance profile parameters (same as the MATLAB code)
const float T_START = 250.0f;        // [s] settling time at 6 V before the disturbances start
const float VF_INIT = 6.0f;          // [V] initial fan voltage
const float VF_MIN  = 4.0f;          // [V] random minimum (above the fan start-up threshold)
const float VF_MAX  = 12.0f;         // [V] random maximum
const float DT_MIN  = 20.0f;         // [s] minimum random step/ramp duration
const float DT_MAX  = 60.0f;         // [s] maximum random step/ramp duration

// PI controller (pidtune on G21) and static feedforward (dcgain(-H21/G21))
const float KP    = 15.1455f;
const float KI    = 0.6203f;
const float MU_FF = 0.004989f;

// Dynamic FF M_d(z) = -0.029665 (z-1.0002)(z-0.9965)(z-0.6977) / [(z-0.993)(z-0.9972)(z-0.9374)]
// Option 0: full 3rd-order direct form B(z^-1) / A(z^-1)
const float FF_M_B[4] = { -0.02966448f,  0.07992532f, -0.07088713f,  0.02062629f };
const float FF_M_A[4] = {  1.00000000f, -2.92758528f,  2.85580273f, -0.92821623f };

// Option 1: 3 cascaded 1st-order stages (b0 + b1*z^-1) / (1 + a1*z^-1)
const float FF_B0[3] = {  1.00000000f, -0.02966448f,  1.00000000f };
const float FF_B1[3] = { -0.99646825f,  0.02967022f, -0.69764876f };
const float FF_A1[3] = { -0.99304032f, -0.99717999f, -0.93736500f };

// Controller and filter states
unsigned long t0_ms, tNext;
float integ_state = 0.0f;
float ff_m_x[3] = { 0.0f, 0.0f, 0.0f };
float ff_m_y[3] = { 0.0f, 0.0f, 0.0f };
float ff_x[3]   = { 0.0f, 0.0f, 0.0f };
float ff_y[3]   = { 0.0f, 0.0f, 0.0f };

// Random profile generator state (modes 2 and 3)
float t_seg_start  = T_START;
float t_seg_end    = T_START;
float vf_seg_start = VF_INIT;
float vf_seg_end   = VF_INIT;

double ntcTempC(float n) {
  n = constrain(n, 1.0f, 1022.0f);
  double v = VCC * n / 1023.0;
  double R = RL * v / (VCC - v);
  double l = log(R);
  return 1.0 / (SH_A + SH_B * l + SH_C * l * l * l) - 273.15;
}

float randomFloat(float minVal, float maxVal) {
  return minVal + (maxVal - minVal) * (random(0, 10001) / 10000.0f);
}

float fanProfile(float t) {
  if (INPUT_PROFILE == 0) {
    // 0: single step 6 -> 12 V after the initial transient
    return (t < T_START) ? VF_INIT : 12.0f;
  }

  if (INPUT_PROFILE == 1) {
    // 1: "standard" multi-step (6 -> 12 -> 8 -> 4 -> 10 V)
    if      (t >= 700.0f) return 10.0f;
    else if (t >= 550.0f) return 4.0f;
    else if (t >= 400.0f) return 8.0f;
    else if (t >= T_START) return 12.0f;
    return VF_INIT;
  }

  // 2 and 3: random profiles, holding VF_INIT until T_START
  if (t < T_START) return VF_INIT;

  while (t >= t_seg_end) {
    vf_seg_start = vf_seg_end;
    vf_seg_end   = randomFloat(VF_MIN, VF_MAX);
    t_seg_start  = t_seg_end;
    t_seg_end   += randomFloat(DT_MIN, DT_MAX);
  }

  if (INPUT_PROFILE == 2) {
    // 2: random multi-step
    return vf_seg_end;
  }

  // 3: random multi-ramp (linear interpolation between nodes)
  float alpha = (t - t_seg_start) / (t_seg_end - t_seg_start);
  return vf_seg_start + alpha * (vf_seg_end - vf_seg_start);
}

float computeFeedforward(float dVf) {
  if (CONTROL_MODE == 0) {
    return 0.0f;
  }
  if (CONTROL_MODE == 1) {
    return MU_FF * dVf;
  }

  // CONTROL_MODE == 2: dynamic FF
  if (FF_DYN_MODE == 0) {
    // Full 3rd-order direct form
    float y = FF_M_B[0] * dVf
            + FF_M_B[1] * ff_m_x[0] + FF_M_B[2] * ff_m_x[1] + FF_M_B[3] * ff_m_x[2]
            - FF_M_A[1] * ff_m_y[0] - FF_M_A[2] * ff_m_y[1] - FF_M_A[3] * ff_m_y[2];
    ff_m_x[2] = ff_m_x[1]; ff_m_x[1] = ff_m_x[0]; ff_m_x[0] = dVf;
    ff_m_y[2] = ff_m_y[1]; ff_m_y[1] = ff_m_y[0]; ff_m_y[0] = y;
    return y;
  }

  // FF_DYN_MODE == 1: 3 cascaded 1st-order stages
  float x = dVf;
  for (int i = 0; i < 3; i++) {
    float y = FF_B0[i] * x + FF_B1[i] * ff_x[i] - FF_A1[i] * ff_y[i];
    ff_x[i] = x;
    ff_y[i] = y;
    x = y;
  }
  return x;
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_VE, OUTPUT);
  pinMode(PIN_VF, OUTPUT);
  analogWrite(PIN_VE, 0);
  analogWrite(PIN_VF, 0);

  randomSeed(SEED);

  // CSV header first (no other output before it, so MATLAB readtable can read the log directly)
  Serial.println(F("t_s,T0,T1,Vpeltier,Ve,Vf,u_ff"));
  t0_ms = millis();
  tNext = t0_ms;
}

void loop() {
  unsigned long now = millis();
  if ((long)(now - tNext) < 0) return;
  tNext += TS_MS;

  float t = (now - t0_ms) / 1000.0f;

  // 1. Sensor readings
  float T0 = (float)ntcTempC(analogRead(PIN_NTC_HOT));
  float T1 = (float)ntcTempC(analogRead(PIN_NTC_COLD));
  float vp = VCC * analogRead(PIN_PELTIER) / 1023.0f;

  // 2. Fan disturbance profile and feedforward
  float Vf   = fanProfile(t);
  float dVf  = Vf - VF_REF;
  float u_ff = computeFeedforward(dVf);

  // 3. Discrete PI controller with [0, 6] V saturation and clamping anti-windup
  float err      = V_REF - vp;
  float I_cand   = integ_state + KI * TS_S * err;
  float ve_unsat = KP * err + I_cand + u_ff;
  float Ve       = constrain(ve_unsat, 0.0f, 6.0f);

  if ((ve_unsat >= 0.0f && ve_unsat <= 6.0f) ||
      (Ve >= 6.0f && err < 0.0f) ||
      (Ve <= 0.0f && err > 0.0f)) {
    integ_state = I_cand;
  }

  // 4. Thermal safety on the hot side
  if (T0 >= T0_MAX) {
    Ve        = 0.0f;
    Vf        = 12.0f;
    integ_state = 0.0f;
  }

  analogWrite(PIN_VE, (int)roundf(constrain(Ve / 6.0f,  0.0f, 1.0f) * 255.0f));
  analogWrite(PIN_VF, (int)roundf(constrain(Vf / 12.0f, 0.0f, 1.0f) * 255.0f));

  // 5. CSV output over Serial (including u_ff)
  Serial.print(t, 2);    Serial.print(',');
  Serial.print(T0, 3);   Serial.print(',');
  Serial.print(T1, 3);   Serial.print(',');
  Serial.print(vp, 4);   Serial.print(',');
  Serial.print(Ve, 3);   Serial.print(',');
  Serial.print(Vf, 2);   Serial.print(',');
  Serial.println(u_ff, 4);
}
