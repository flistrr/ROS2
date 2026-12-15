// Найпростіша перевірка 4 моторів (ESP32 + 4 x TB6612), без енкодерів, з логом через Wi-Fi.
//
// Цикл моторів:
//   1) усі 4 вперед 5 с
//   2) усі 4 назад 5 с
//   3) передні (верхні) назад, задні (нижні) вперед 5 с
//   4) стоп 3 с, і знову з початку
// Між рухами — коротка зупинка, кожен старт — плавний розгін 0.4 с.
// «Верх» = край плати біля TXS0108E (як у KiCad), тобто перед робота.
// Лівий борт дзеркальний до правого, тому для M1 і M2 sign = -1.
//
// Wi-Fi: ESP32 підключається до мережі з wifi_secrets.h і показує живий лог на сторінці
//   http://<IP>/  або  http://robot.local/   (IP друкується в Serial і в лозі)
// Нічого не зберігається: після кожного ввімкнення чи перезапуску все починається з нуля,
// а сторінка сама помічає перезапуск і пише його причину червоним.
// Мотори крутяться незалежно від того, чи є Wi-Fi.

#include <Arduino.h>
#include <esp_system.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include "wifi_secrets.h"   // WIFI_SSID, WIFI_PASS (файл не в git; приклад — wifi_secrets.example.h)

// ---------- мотори ----------
struct Motor { const char *name; uint8_t in1, in2; int8_t sign; };
static const Motor M[4] = {
  {"M1 ліворуч зверху (J_M1)",  19, 21, -1},
  {"M2 ліворуч знизу (J_M3)",   22, 23, -1},
  {"M3 праворуч знизу (J_M2)",  26, 25, +1},
  {"M4 праворуч зверху (J_M4)", 14, 27, +1},
};
static const uint8_t PIN_STBY = 2;      // STBY усіх TB6612

static const uint8_t  DUTY = 255;       // швидкість 0..255 (255 = повна)
static const uint32_t MOVE_MS = 5000, STOP_MS = 3000, GAP_MS = 500, RAMP_MS = 400;

// ---------- лог у пам'яті (останні рядки) ----------
struct LogLine { uint32_t id, ms; char text[112]; };
static const int LOG_N = 150;
static LogLine logBuf[LOG_N];
static uint32_t logNextId = 1;
static SemaphoreHandle_t logLock;
static uint32_t bootId;                 // випадкове число при кожному старті — сторінка так бачить перезапуск
static const char *bootReason;

static void logf(const char *fmt, ...) {
  char text[112];
  va_list ap; va_start(ap, fmt); vsnprintf(text, sizeof text, fmt, ap); va_end(ap);
  uint32_t ms = millis();
  Serial.printf("[%7.1f] %s\n", ms / 1000.0, text);
  xSemaphoreTake(logLock, portMAX_DELAY);
  LogLine &l = logBuf[logNextId % LOG_N];
  l.id = logNextId++; l.ms = ms;
  strncpy(l.text, text, sizeof l.text);
  xSemaphoreGive(logLock);
}

// ---------- ШІМ (Arduino-ESP32 2.x і 3.x) ----------
static void pwmInit(uint8_t pin, uint8_t ch) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch; ledcAttach(pin, 20000, 8);
#else
  ledcSetup(ch, 20000, 8); ledcAttachPin(pin, ch);
#endif
}
static void pwmWrite(uint8_t pin, uint8_t ch, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch; ledcWrite(pin, duty);
#else
  (void)pin; ledcWrite(ch, duty);
#endif
}

// dir: +1 вперед, -1 назад, 0 стоп (з урахуванням sign мотора)
static void motorSet(int i, int dir, uint32_t duty) {
  int d = dir * M[i].sign;
  pwmWrite(M[i].in1, 2 * i,     d > 0 ? duty : 0);
  pwmWrite(M[i].in2, 2 * i + 1, d < 0 ? duty : 0);
}
static void stopAll() {
  for (int i = 0; i < 4; i++) motorSet(i, 0, 0);
  digitalWrite(PIN_STBY, LOW);
}

static void run(const char *title, const int dir[4], uint32_t ms) {
  logf("%s, %lu с", title, (unsigned long)(ms / 1000));
  digitalWrite(PIN_STBY, HIGH);
  for (int step = 1; step <= 20; step++) {
    for (int i = 0; i < 4; i++) motorSet(i, dir[i], DUTY * step / 20);
    delay(RAMP_MS / 20);
  }
  delay(ms - RAMP_MS);
  stopAll();
  delay(GAP_MS);
}

// Окрема задача: мотори крутяться, поки веб-сервер обслуговує сторінку
static void motorTask(void *) {
  //                                  M1 лів.верх  M2 лів.низ  M3 прав.низ  M4 прав.верх
  static const int ALL_FWD[4]     = { +1,          +1,         +1,          +1 };
  static const int ALL_BACK[4]    = { -1,          -1,         -1,          -1 };
  static const int FRONT_BACK[4]  = { -1,          +1,         +1,          -1 };
  logf("Через 2 с мотори почнуть крутитися. Колеса — над столом!");
  delay(2000);
  for (uint32_t cycle = 1;; cycle++) {
    logf("--- цикл %lu ---", (unsigned long)cycle);
    run("Усі вперед", ALL_FWD, MOVE_MS);
    run("Усі назад", ALL_BACK, MOVE_MS);
    run("Передні назад, задні вперед", FRONT_BACK, MOVE_MS);
    logf("Стоп, 3 с");
    delay(STOP_MS);
  }
}

static const char *resetReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "увімкнення живлення";
    case ESP_RST_BROWNOUT: return "BROWNOUT — просіла напруга (збільш обмеження струму блока живлення)";
    case ESP_RST_SW:       return "програмний (після прошивки)";
    case ESP_RST_PANIC:    return "помилка прошивки (panic)";
    case ESP_RST_INT_WDT: case ESP_RST_TASK_WDT: case ESP_RST_WDT: return "watchdog";
    case ESP_RST_EXT:      return "кнопка EN / зовнішній";
    default:               return "інше";
  }
}

// ---------- веб-сторінка ----------
static WebServer server(80);

static const char PAGE[] PROGMEM = R"HTML(<!doctype html><html lang="uk"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Робот: лог</title>
<style>body{font-family:system-ui,sans-serif;margin:0;background:#111;color:#ddd}
#st{position:sticky;top:0;padding:10px 14px;background:#222;font-size:15px}
.ok{color:#7c7}.bad{color:#f77}#log{font:13px/1.5 ui-monospace,Consolas,monospace;padding:10px 14px;white-space:pre-wrap}
.rb{color:#f77;font-weight:bold}</style></head><body>
<div id="st">Підключення…</div><div id="log"></div>
<script>
let boot=null,since=0,reason='';const L=document.getElementById('log'),S=document.getElementById('st');
function add(t,c){const d=document.createElement('div');d.textContent=t;if(c)d.className=c;L.appendChild(d);
 while(L.childNodes.length>3000)L.removeChild(L.firstChild);window.scrollTo(0,document.body.scrollHeight);}
async function poll(){
 try{const r=await fetch('/log?since='+since,{cache:'no-store'});const j=await r.json();
  if(boot!==j.boot){add((boot===null?'=== СТАРТ ESP32':'=== ПЕРЕЗАПУСК ESP32')+', причина: '+j.reason+' ===','rb');
   boot=j.boot;since=0;reason=j.reason;return setTimeout(poll,0);}
  for(const [id,ms,t] of j.lines){add('['+(ms/1000).toFixed(1).padStart(7)+'] '+t);since=id;}
  S.innerHTML='<span class="ok">● онлайн</span> · аптайм '+Math.round(j.up/1000)+' с · Wi-Fi '+j.rssi+' dBm · причина старту: '+reason;
 }catch(e){S.innerHTML='<span class="bad">● немає зв\'язку</span> — ESP32 вимкнений або перезапускається';}
 setTimeout(poll,500);}
poll();
</script></body></html>)HTML";

static void jsonEsc(String &out, const char *s) {
  for (; *s; s++) {
    if (*s == '"' || *s == '\\') { out += '\\'; out += *s; }
    else if ((uint8_t)*s < 0x20) out += ' ';
    else out += *s;
  }
}

static void handleLog() {
  uint32_t since = server.hasArg("since") ? strtoul(server.arg("since").c_str(), nullptr, 10) : 0;
  String js; js.reserve(8192);
  char head[96];
  snprintf(head, sizeof head, "{\"boot\":\"%08lx\",\"up\":%lu,\"rssi\":%d,\"reason\":\"",
           (unsigned long)bootId, (unsigned long)millis(), (int)WiFi.RSSI());
  js += head; jsonEsc(js, bootReason); js += "\",\"lines\":[";
  xSemaphoreTake(logLock, portMAX_DELAY);
  uint32_t from = logNextId > LOG_N ? logNextId - LOG_N : 1;
  if (since + 1 > from) from = since + 1;
  bool first = true;
  for (uint32_t id = from; id < logNextId; id++) {
    const LogLine &l = logBuf[id % LOG_N];
    char pre[32]; snprintf(pre, sizeof pre, "%s[%lu,%lu,\"", first ? "" : ",", (unsigned long)l.id, (unsigned long)l.ms);
    js += pre; jsonEsc(js, l.text); js += "\"]"; first = false;
  }
  xSemaphoreGive(logLock);
  js += "]}";
  server.send(200, "application/json; charset=utf-8", js);
}

// ---------- Wi-Fi ----------
static volatile bool gotIp = false;
static bool mdnsStarted = false;

static void onWiFi(WiFiEvent_t e, WiFiEventInfo_t info) {
  switch (e) {
    case ARDUINO_EVENT_WIFI_STA_CONNECTED:    logf("Wi-Fi: підключено до %s", WIFI_SSID); break;
    case ARDUINO_EVENT_WIFI_STA_GOT_IP:       gotIp = true;
      logf("Wi-Fi: IP %s  →  відкрий http://%s/  або  http://robot.local/",
           WiFi.localIP().toString().c_str(), WiFi.localIP().toString().c_str()); break;
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED: gotIp = false;
      logf("Wi-Fi: відключено (код %d), перепідключаюсь…", (int)info.wifi_sta_disconnected.reason); break;
    default: break;
  }
}

void setup() {
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);
  for (int i = 0; i < 4; i++) { pwmInit(M[i].in1, 2 * i); pwmInit(M[i].in2, 2 * i + 1); }
  stopAll();

  Serial.begin(115200);
  logLock = xSemaphoreCreateMutex();
  bootId = esp_random();
  bootReason = resetReason();
  delay(200);
  logf("Старт ESP32. Причина: %s", bootReason);

  WiFi.onEvent(onWiFi);
  WiFi.mode(WIFI_STA);
  WiFi.setHostname("robot");
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  logf("Wi-Fi: підключаюсь до %s…", WIFI_SSID);

  server.on("/", [] { server.send_P(200, "text/html; charset=utf-8", PAGE); });
  server.on("/log", handleLog);
  server.begin();

  xTaskCreatePinnedToCore(motorTask, "motors", 4096, nullptr, 1, nullptr, 1);
}

void loop() {
  server.handleClient();
  if (gotIp && !mdnsStarted) {
    mdnsStarted = MDNS.begin("robot");
    if (mdnsStarted) MDNS.addService("http", "tcp", 80);
  }
  delay(2);
}
