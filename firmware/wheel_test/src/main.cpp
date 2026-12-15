// Тестова прошивка плати робота (ESP32 DevKit V1 + 4 x TB6612 + TXS0108E + ACS712).
// Піни взято зі схеми ros2/main.kicad_sch (гілка test_no_grnd).
//
// Після ввімкнення (через 3 с) мотори крутяться по черзі по колу, доки не натиснеш s:
//   праворуч зверху (M4) → праворуч знизу (M3) → ліворуч зверху (M1) → ліворуч знизу (M2),
//   кожен: вперед 2 с, пауза, назад 2 с, пауза. «Зверху» = край плати біля TXS0108E (як у KiCad).
//
// Команди в Serial Monitor (115200, кінець рядка — будь-який):
//   c      — увімк/вимк циклічне крутіння по черзі
//   a      — автотест: кожен мотор по черзі вперед 1.5 с, пауза, назад 1.5 с; друк приростів енкодерів
//   1..4   — вибрати мотор        f / r — крутити вибраний вперед / назад     s — стоп усіх
//   + / -  — шпаруватість ±10 %   e — увімк/вимк безперервний друк енкодерів   z — обнулити лічильники
//   v      — напруга POWER+ і струм ACS712      h — довідка
// Безпека: STBY (GPIO2) = LOW, доки мотор не крутиться; s або будь-яка помилка → стоп.

#include <Arduino.h>

// ---------- піни (зі схеми) ----------
// Увага: мережі M2_* виведені на роз'єми J_M3_*, а M3_* — на J_M2_*.
struct Motor { const char *name; uint8_t in1, in2, encA, encB; };
static const Motor M[4] = {
  {"M1 ліворуч зверху (J_M1)", 19, 21,  4, 16},
  {"M2 ліворуч знизу (J_M3)",  22, 23, 17, 18},
  {"M3 праворуч знизу (J_M2)", 26, 25, 34, 35},   // 34/35 — лише вхід, рівень дає TXS0108E
  {"M4 праворуч зверху (J_M4)", 14, 27, 32, 33},
};
// Порядок циклу: праворуч зверху, праворуч знизу, ліворуч зверху, ліворуч знизу
static const int CYCLE_ORDER[4] = {3, 2, 0, 1};
static const bool CYCLE_ON_BOOT = true;
static const uint32_t RUN_MS = 2000, PAUSE_MS = 700;
static const uint8_t PIN_STBY = 2;     // STBY усіх TB6612 (після reset — pull-down)
static const uint8_t PIN_TXS_OE = 13;  // OE TXS0108E (R3 100k на GND)
static const uint8_t PIN_VBAT = 36;    // POWER+ через 30k/10k  -> x4
static const uint8_t PIN_ACS = 39;     // вихід ACS712 через 10k/10k -> x2

static const float ACS_MV_PER_A = 66.0f;   // у схемі символ ACS712_30A = 66 мВ/А; 05B = 185, 20A = 100 — звір з маркуванням чипа
static const uint32_t PWM_FREQ = 20000;    // TB6612 допускає до 100 кГц
static const uint8_t PWM_BITS = 8;

// ---------- ШІМ (сумісно з Arduino-ESP32 2.x і 3.x) ----------
static void pwmInit(uint8_t pin, uint8_t ch) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch; ledcAttach(pin, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(ch, PWM_FREQ, PWM_BITS); ledcAttachPin(pin, ch);
#endif
}
static void pwmWrite(uint8_t pin, uint8_t ch, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch; ledcWrite(pin, duty);
#else
  (void)pin; ledcWrite(ch, duty);
#endif
}

// dir: +1 вперед (IN1 = ШІМ, IN2 = 0), -1 назад (IN1 = 0, IN2 = ШІМ), 0 стоп (обидва 0 = вільний вибіг)
static void motorSet(int i, int dir, uint32_t duty) {
  pwmWrite(M[i].in1, 2 * i,     dir > 0 ? duty : 0);
  pwmWrite(M[i].in2, 2 * i + 1, dir < 0 ? duty : 0);
}
static void stopAll() {
  for (int i = 0; i < 4; i++) motorSet(i, 0, 0);
  digitalWrite(PIN_STBY, LOW);
}

// ---------- енкодери: квадратура x4 на перериваннях ----------
static volatile int32_t cnt[4];
static volatile uint8_t prevAB[4];
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static const int8_t QDEC[16] = {0, +1, -1, 0, -1, 0, 0, +1, +1, 0, 0, -1, 0, -1, +1, 0};

static void IRAM_ATTR encUpdate(int i) {
  uint8_t ab = (digitalRead(M[i].encA) << 1) | digitalRead(M[i].encB);
  portENTER_CRITICAL_ISR(&mux);
  cnt[i] += QDEC[(prevAB[i] << 2) | ab];
  prevAB[i] = ab;
  portEXIT_CRITICAL_ISR(&mux);
}
static void IRAM_ATTR isr0() { encUpdate(0); }
static void IRAM_ATTR isr1() { encUpdate(1); }
static void IRAM_ATTR isr2() { encUpdate(2); }
static void IRAM_ATTR isr3() { encUpdate(3); }
static void (*const ISR[4])() = {isr0, isr1, isr2, isr3};

static int32_t readCnt(int i) {
  portENTER_CRITICAL(&mux); int32_t c = cnt[i]; portEXIT_CRITICAL(&mux); return c;
}
static void zeroCnt() {
  portENTER_CRITICAL(&mux); for (int i = 0; i < 4; i++) cnt[i] = 0; portEXIT_CRITICAL(&mux);
}

// ---------- вимірювання ----------
static void printPower() {
  uint32_t vb = 0, va = 0;
  for (int k = 0; k < 16; k++) { vb += analogReadMilliVolts(PIN_VBAT); va += analogReadMilliVolts(PIN_ACS); }
  float vbat = vb / 16.0f * 4.0f / 1000.0f;           // дільник 30k/10k
  float vacs = va / 16.0f * 2.0f;                     // мВ на виході ACS712 (дільник 10k/10k)
  float amps = (vacs - 2500.0f) / ACS_MV_PER_A;       // нуль ACS712 = Vcc/2 (при Vcc = 5.0 В)
  Serial.printf("POWER+ = %.2f В   ACS out = %.0f мВ   струм ≈ %.2f А (порівняй з мультиметром)\n", vbat, vacs, amps);
}
static void printCounts() {
  Serial.printf("енкодери: M1 %ld  M2 %ld  M3 %ld  M4 %ld\n",
                (long)readCnt(0), (long)readCnt(1), (long)readCnt(2), (long)readCnt(3));
}

static int sel = 0;
static uint32_t duty = 77;       // ~30 % — безпечний старт
static bool stream = false;

static void runSelected(int dir) {
  digitalWrite(PIN_STBY, HIGH);
  for (int i = 0; i < 4; i++) motorSet(i, i == sel ? dir : 0, duty);
  Serial.printf("%s %s, ШІМ %lu%%\n", M[sel].name, dir > 0 ? "ВПЕРЕД" : "НАЗАД", (unsigned long)(duty * 100 / 255));
}

static void autoTest() {
  Serial.println("\n=== Автотест: кожен мотор по черзі ===");
  for (int i = 0; i < 4; i++) {
    for (int dir = 1; dir >= -1; dir -= 2) {
      int32_t c0 = readCnt(i);
      digitalWrite(PIN_STBY, HIGH);
      motorSet(i, dir, duty);
      delay(1500);
      stopAll();
      delay(500);
      int32_t d = readCnt(i) - c0;
      Serial.printf("%s %-6s: енкодер %+ld імп.  %s\n", M[i].name, dir > 0 ? "вперед" : "назад", (long)d,
                    d == 0 ? "<-- НЕМАЄ ІМПУЛЬСІВ" : (dir > 0) == (d > 0) ? "знак ок" : "<-- ЗНАК ПРОТИЛЕЖНИЙ");
    }
  }
  printPower();
  Serial.println("Запиши, яке фізичне колесо (FL/FR/RL/RR) крутилось для кожного M.\n");
}

// ---------- цикл «по черзі» без блокування (s зупиняє будь-коли) ----------
static bool cycling = false;
static int cycIdx = 0, cycPhase = 0;      // фази: 0 вперед, 1 пауза, 2 назад, 3 пауза
static uint32_t cycT0 = 0;
static int32_t cycCnt0 = 0;

static void cycleStart() { cycling = true; cycIdx = 0; cycPhase = -1; cycT0 = 0; Serial.println("Цикл по черзі: старт (s — стоп)"); }
static void cycleStop()  { cycling = false; stopAll(); }

static void cycleUpdate() {
  if (!cycling) return;
  static const uint32_t DUR[4] = {RUN_MS, PAUSE_MS, RUN_MS, PAUSE_MS};
  if (cycPhase >= 0 && millis() - cycT0 < DUR[cycPhase]) return;
  int m = CYCLE_ORDER[cycIdx];
  if (cycPhase == 0 || cycPhase == 2) {                       // кінець руху — звіт по енкодеру
    stopAll();
    int32_t d = readCnt(m) - cycCnt0;
    Serial.printf("   енкодер %+ld імп.%s\n", (long)d, d == 0 ? "  <-- НЕМАЄ ІМПУЛЬСІВ" : "");
  }
  cycPhase = (cycPhase + 1) % 4;
  if (cycPhase == 0 && cycT0 != 0) { cycIdx = (cycIdx + 1) % 4; m = CYCLE_ORDER[cycIdx]; }
  cycT0 = millis();
  if (cycPhase == 0 || cycPhase == 2) {
    int dir = cycPhase == 0 ? +1 : -1;
    cycCnt0 = readCnt(m);
    digitalWrite(PIN_STBY, HIGH);
    motorSet(m, dir, duty);
    Serial.printf("%s %s, ШІМ %lu%%\n", M[m].name, dir > 0 ? "ВПЕРЕД" : "НАЗАД", (unsigned long)(duty * 100 / 255));
  }
}

static void help() {
  Serial.println("c цикл по черзі | a автотест | 1..4 мотор | f вперед | r назад | s стоп | +/- ШІМ | e енкодери | z нуль | v живлення");
}

void setup() {
  pinMode(PIN_STBY, OUTPUT); digitalWrite(PIN_STBY, LOW);
  for (int i = 0; i < 4; i++) {
    pwmInit(M[i].in1, 2 * i); pwmInit(M[i].in2, 2 * i + 1);
    motorSet(i, 0, 0);
  }
  Serial.begin(115200);
  pinMode(PIN_TXS_OE, OUTPUT); digitalWrite(PIN_TXS_OE, HIGH);   // спершу ввімкнути TXS, потім переривання
  delay(10);
  for (int i = 0; i < 4; i++) {
    pinMode(M[i].encA, INPUT); pinMode(M[i].encB, INPUT);
    prevAB[i] = (digitalRead(M[i].encA) << 1) | digitalRead(M[i].encB);
    attachInterrupt(digitalPinToInterrupt(M[i].encA), ISR[i], CHANGE);
    attachInterrupt(digitalPinToInterrupt(M[i].encB), ISR[i], CHANGE);
  }
  analogSetAttenuation(ADC_11db);
  delay(300);
  Serial.println("\nТест плати робота. Мотори вимкнені (STBY = LOW).");
  help();
  printPower();
  if (CYCLE_ON_BOOT) {
    Serial.println("Через 3 с мотори почнуть крутитися по черзі. Колеса — над столом!");
    delay(3000);
    cycleStart();
  }
}

void loop() {
  static uint32_t tPrint = 0;
  if (Serial.available()) {
    char c = Serial.read();
    if (cycling && c != '+' && c != '-' && c != 'e' && c != 'v' && c > ' ') { cycleStop(); Serial.println("Цикл зупинено"); if (c == 'c' || c == 's') return; }
    switch (c) {
      case 'c': cycleStart(); break;
      case 'a': autoTest(); break;
      case '1': case '2': case '3': case '4': stopAll(); sel = c - '1'; Serial.printf("вибрано %s\n", M[sel].name); break;
      case 'f': runSelected(+1); break;
      case 'r': runSelected(-1); break;
      case 's': stopAll(); Serial.println("СТОП"); break;
      case '+': duty = min<uint32_t>(255, duty + 26); Serial.printf("ШІМ %lu%%\n", (unsigned long)(duty * 100 / 255)); break;
      case '-': duty = duty > 26 ? duty - 26 : 0;     Serial.printf("ШІМ %lu%%\n", (unsigned long)(duty * 100 / 255)); break;
      case 'e': stream = !stream; break;
      case 'z': zeroCnt(); printCounts(); break;
      case 'v': printPower(); break;
      case 'h': help(); break;
      default: break;
    }
  }
  cycleUpdate();
  if (stream && millis() - tPrint > 200) { tPrint = millis(); printCounts(); }
}
