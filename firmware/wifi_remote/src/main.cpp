// Пульт керування роботом через Wi-Fi + усі дані з датчиків плати.
// ESP32 DevKit V1 + 4 x TB6612 + TXS0108E (енкодери) + ACS712 + дільник напруги.
//
// Відкрий у браузері  http://robot.local/  або  http://<IP>/  (IP — у Serial і в роутері).
// Якщо мережа з wifi_secrets.h не знайдена за 12 с — ESP32 сам роздає точку доступу
//   «kleban_ros», пароль «12345678», сторінка: http://192.168.4.1/
//
// Керування: джойстик (рух вперед/назад/боком/навскіс), кнопки ⟲ ⟳ (поворот на місці),
//   клавіатура W A S D — рух, Q E — поворот, пробіл — СТОП; повзунок — швидкість.
// Безпека: сторінка шле команду кожні 100 мс; якщо 0.5 с команди немає (закрив вкладку,
//   зник Wi-Fi) — мотори зупиняються самі.
// Нічого не зберігається: після кожного старту все з нуля, сторінка показує перезапуск і причину.
//
// Колеса: «верх» плати (край біля TXS0108E) = перед робота.
//   M1 — лівий передній, M2 — лівий задній, M3 — правий задній, M4 — правий передній.
//   Лівий борт дзеркальний, тому для M1, M2 sign = -1 (перевірено прошивкою motors_simple).

#include <Arduino.h>
#include <esp_system.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <driver/pcnt.h>
#include "wifi_secrets.h"   // WIFI_SSID, WIFI_PASS (не в git; приклад — wifi_secrets.example.h)

// ===================== налаштування =====================
struct Motor { const char *name; uint8_t in1, in2, encA, encB; int8_t sign; };
static const Motor M[4] = {
  {"M1 лівий передній",  19, 21,  4, 16, -1},
  {"M2 лівий задній",    22, 23, 17, 18, -1},
  {"M3 правий задній",   26, 25, 34, 35, +1},
  {"M4 правий передній", 14, 27, 32, 33, +1},
};
static const uint8_t PIN_STBY = 2;      // STBY усіх TB6612
static const uint8_t PIN_TXS_OE = 13;   // OE TXS0108E — без нього енкодери не працюють
static const uint8_t PIN_VBAT = 36;     // POWER+ через 30k/10k -> x4
static const uint8_t PIN_ACS = 39;      // вихід ACS712 через 10k/10k -> x2
static const float ACS_MV_PER_A = 66.0f; // ACS712-30A; 20A = 100, 05B = 185 — звір з чипом

// Якщо робот їде боком не в той бік — поміняй STRAFE_SIGN; якщо крутиться не в той бік — TURN_SIGN.
static const int8_t STRAFE_SIGN = +1;
static const int8_t TURN_SIGN = +1;
// Якщо при «вперед» лічильник енкодерів зменшується — поміняй на -1 (для всіх одразу).
static const int8_t ENC_FLIP = +1;

static const uint8_t  MIN_DUTY = 60;     // з цього ШІМ мотор починає крутитися (0..255)
static const float    ACCEL_S = 0.30f;   // розгін 0 -> 100 % за 0.3 с
static const float    DECEL_S = 0.10f;   // гальмування 100 -> 0 % за 0.1 с
static const uint32_t CMD_TIMEOUT_MS = 1000;   // стільки без команд — стоп (Wi-Fi інколи затримує пакети)
static const float    VBAT_LOW = 6.4f;   // 2S: попередження
static const float    VBAT_EMPTY = 6.0f;

// ===================== лог =====================
struct LogLine { uint32_t id, ms; char text[112]; };
static const int LOG_N = 150;
static LogLine logBuf[LOG_N];
static uint32_t logNextId = 1;
static SemaphoreHandle_t logLock;
static uint32_t bootId;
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

// ===================== ШІМ (Arduino-ESP32 2.x і 3.x) =====================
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

// cmd: -1..+1 «вперед для колеса», з урахуванням sign
static void motorOut(int i, float cmd) {
  float a = fabsf(cmd);
  uint32_t duty = a < 0.02f ? 0 : (uint32_t)(MIN_DUTY + (255 - MIN_DUTY) * fminf(a, 1.0f));
  float d = cmd * M[i].sign;
  pwmWrite(M[i].in1, 2 * i,     d > 0 ? duty : 0);
  pwmWrite(M[i].in2, 2 * i + 1, d < 0 ? duty : 0);
}

// ===================== енкодери (апаратний лічильник PCNT, квадратура x4) =====================
// PCNT рахує імпульси сам, без переривань: шум на лініях не «вішає» процесор.
static volatile int32_t encCount[4];
static int16_t encRaw[4];
static volatile bool encZeroReq = false;

static void encInit() {
  for (int i = 0; i < 4; i++) {
    pcnt_unit_t u = (pcnt_unit_t)i;
    pcnt_config_t c = {};
    c.unit = u;
    c.counter_h_lim = 32767; c.counter_l_lim = -32768;
    c.channel = PCNT_CHANNEL_0;                       // фронти A, напрям за B
    c.pulse_gpio_num = M[i].encA; c.ctrl_gpio_num = M[i].encB;
    c.pos_mode = PCNT_COUNT_DEC; c.neg_mode = PCNT_COUNT_INC;
    c.lctrl_mode = PCNT_MODE_REVERSE; c.hctrl_mode = PCNT_MODE_KEEP;
    pcnt_unit_config(&c);
    c.channel = PCNT_CHANNEL_1;                       // фронти B, напрям за A
    c.pulse_gpio_num = M[i].encB; c.ctrl_gpio_num = M[i].encA;
    c.pos_mode = PCNT_COUNT_INC; c.neg_mode = PCNT_COUNT_DEC;
    pcnt_unit_config(&c);
    pcnt_set_filter_value(u, 1023);                   // відкинути імпульси коротші ~12 мкс
    pcnt_filter_enable(u);
    pcnt_counter_pause(u); pcnt_counter_clear(u); pcnt_counter_resume(u);
    encRaw[i] = 0;
  }
}
// викликати часто (кожні 20 мс): переносить 16-бітний лічильник у 32-бітний
static void encPoll() {
  for (int i = 0; i < 4; i++) {
    int16_t now; pcnt_get_counter_value((pcnt_unit_t)i, &now);
    encCount[i] += (int16_t)(now - encRaw[i]);
    encRaw[i] = now;
  }
  if (encZeroReq) { for (int i = 0; i < 4; i++) encCount[i] = 0; encZeroReq = false; }
}
static int32_t encValue(int i) { return encCount[i] * M[i].sign * ENC_FLIP; }

// ===================== спільний стан =====================
static volatile float cmdVx, cmdVy, cmdW, cmdScale = 0.5f;   // від сторінки
static volatile int8_t cmdMotor = 0, cmdMotorDir = 0;        // тест одного колеса: 1..4, ±1
static volatile uint32_t lastCmdMs;
static float wheelOut[4];                // поточний вихід -1..1
static float encRate[4];                 // імпульсів/с
static float vbat, vbatMin = 99, amps, ampsPeak, mAh, acsZeroMv;
static bool cmdStale = true;

static float readMv(uint8_t pin, int n) {
  uint32_t s = 0;
  for (int k = 0; k < n; k++) s += analogReadMilliVolts(pin);
  return (float)s / n;
}

// 50 Гц: кінематика меканум, плавний розгін, watchdog, датчики
static void controlTask(void *) {
  TickType_t last = xTaskGetTickCount();
  int32_t encLast[4] = {0};
  uint32_t tick = 0;
  bool lowWarned = false;
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(20));
    const float dt = 0.02f;
    tick++;
    encPoll();

    bool stale = lastCmdMs == 0 || millis() - lastCmdMs > CMD_TIMEOUT_MS;
    if (stale && !cmdStale) logf("Немає команд %lu мс — СТОП", (unsigned long)CMD_TIMEOUT_MS);
    if (!stale && cmdStale) logf("Пульт підключено");
    cmdStale = stale;

    // Захист: після ввімкнення рух дозволено лише після першої команди «стоп» (усі нулі),
    // щоб робот не поїхав сам від сторінки, відкритої з натиснутою кнопкою.
    static bool armed = false;
    static int lastAct = -1;
    float cx = cmdVx, cy = cmdVy, cw = cmdW;
    int8_t mi = cmdMotor, md = cmdMotorDir;
    bool zeroCmd = fabsf(cx) < 0.01f && fabsf(cy) < 0.01f && fabsf(cw) < 0.01f && (mi == 0 || md == 0);
    if (!armed && !stale && zeroCmd) { armed = true; logf("Пульт готовий"); }
    bool go = !stale && armed;

    float t[4] = {0, 0, 0, 0};
    if (go && mi >= 1 && mi <= 4 && md) {
      t[mi - 1] = md;                               // тест одного колеса
    } else if (go) {
      float vx = cx, vy = cy * STRAFE_SIGN, w = cw * TURN_SIGN;
      // vx — вперед, vy — вліво, w — проти годинникової (вигляд зверху)
      t[0] = vx - vy - w;    // M1 лівий передній
      t[1] = vx + vy - w;    // M2 лівий задній
      t[2] = vx - vy + w;    // M3 правий задній
      t[3] = vx + vy + w;    // M4 правий передній
    }
    // лог лише коли змінюється дія
    int act = !go || zeroCmd ? 0 : (mi && md) ? 100 + mi * 2 + (md > 0) : 1 + (int)(cx * 3 + 3) * 7 + (int)(cw * 3 + 3);
    if (act != lastAct) {
      if (act == 0) { if (lastAct > 0) logf("Стоп"); }
      else if (act >= 100) logf("Тест колеса M%d %s", mi, md > 0 ? "вперед" : "назад");
      else logf("Рух: вперед %.2f, поворот %.2f", cx, cw);
      lastAct = act;
    }
    float mx = 1.0f;
    for (int i = 0; i < 4; i++) mx = fmaxf(mx, fabsf(t[i]));
    float sc = go ? cmdScale : 0;
    bool any = false;
    for (int i = 0; i < 4; i++) {
      float target = t[i] / mx * sc, cur = wheelOut[i];
      bool speedUp = fabsf(target) > fabsf(cur) && target * cur >= 0;
      float step = dt / (speedUp ? ACCEL_S : DECEL_S);
      if (target > cur) cur = fminf(cur + step, target); else cur = fmaxf(cur - step, target);
      wheelOut[i] = cur;
      if (fabsf(cur) >= 0.02f) any = true;
    }
    digitalWrite(PIN_STBY, any ? HIGH : LOW);
    for (int i = 0; i < 4; i++) motorOut(i, wheelOut[i]);

    if (tick % 5 == 0) {                         // 10 Гц: енкодери і датчики
      for (int i = 0; i < 4; i++) {
        int32_t c = encValue(i);
        encRate[i] = (c - encLast[i]) / 0.1f;
        encLast[i] = c;
      }
      float vb = readMv(PIN_VBAT, 8) * 4.0f / 1000.0f;
      float ia = (readMv(PIN_ACS, 8) * 2.0f - acsZeroMv) / ACS_MV_PER_A;
      vbat = vbat == 0 ? vb : vbat * 0.7f + vb * 0.3f;
      amps = amps * 0.5f + ia * 0.5f;
      if (millis() > 3000 && vbat < vbatMin) vbatMin = vbat;
      if (fabsf(amps) > fabsf(ampsPeak)) ampsPeak = amps;
      mAh += amps * 0.1f / 3.6f;
      if (vbat < VBAT_LOW && vbat > 3 && !lowWarned) { lowWarned = true; logf("Батарея низька: %.2f В", vbat); }
      if (vbat > VBAT_LOW + 0.2f) lowWarned = false;
    }
  }
}

static const char *resetReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "увімкнення живлення";
    case ESP_RST_BROWNOUT: return "BROWNOUT — просіла напруга";
    case ESP_RST_SW:       return "програмний (після прошивки)";
    case ESP_RST_PANIC:    return "помилка прошивки (panic)";
    case ESP_RST_INT_WDT: case ESP_RST_TASK_WDT: case ESP_RST_WDT: return "watchdog";
    case ESP_RST_EXT:      return "кнопка EN / зовнішній";
    default:               return "інше";
  }
}

// ===================== веб-сторінка =====================
static WebServer server(80);

static const char PAGE[] PROGMEM = R"HTML(<!doctype html><html lang="uk"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no"><title>Робот: пульт</title>
<style>
*{box-sizing:border-box}body{font-family:system-ui,sans-serif;margin:0;background:#111;color:#ddd;user-select:none;-webkit-user-select:none}
#st{position:sticky;top:0;z-index:2;padding:8px 12px;background:#222;font-size:14px}
.ok{color:#7c7}.bad{color:#f77}.warn{color:#fc6}
main{display:flex;flex-wrap:wrap;gap:12px;padding:12px}
.card{background:#1b1b1b;border:1px solid #333;border-radius:10px;padding:12px;flex:1 1 300px}
h3{margin:0 0 8px;font-size:15px;color:#aaa;font-weight:600}
#pad{display:grid;grid-template-columns:repeat(3,84px);grid-template-rows:repeat(2,84px);gap:10px;justify-content:center;margin:10px 0}
#pad button{font-size:34px;padding:0}
.row{display:flex;gap:8px;justify-content:center;margin:8px 0}
button{font-size:22px;padding:12px 18px;border-radius:8px;border:1px solid #555;background:#2a2a2a;color:#eee;touch-action:none}
button.on{background:#4a7}
#stop{background:#a22;font-size:20px;width:100%;padding:14px;margin-top:6px}
input[type=range]{width:100%}
.big{font-size:26px;font-weight:600}.kv{display:grid;grid-template-columns:auto 1fr;gap:4px 12px;font-size:15px}
#robot{display:grid;grid-template-columns:1fr 1fr;gap:8px;font:13px ui-monospace,Consolas,monospace}
.wh{background:#222;border-radius:8px;padding:8px}.bar{height:8px;background:#333;border-radius:4px;position:relative;margin:4px 0}
.bar i{position:absolute;top:0;bottom:0;background:#4a7;border-radius:4px}
#log{font:12px/1.5 ui-monospace,Consolas,monospace;white-space:pre-wrap;max-height:260px;overflow:auto;user-select:text}
.rb{color:#f77;font-weight:bold}small{color:#888}
</style></head><body>
<div id="st">Підключення…</div>
<main>
<div class="card"><h3>Керування</h3>
 <div id="pad"><span></span><button id="bf">▲</button><span></span>
  <button id="bl">⟲</button><button id="bb">▼</button><button id="br">⟳</button></div>
 <div>Швидкість: <b id="spv">70</b> %<input id="sp" type="range" min="30" max="100" step="5" value="70"></div>
 <button id="stop">СТОП (пробіл)</button>
 <small>Тримай кнопку — їде, відпустив — стоп. Клавіатура: W/↑ вперед, S/↓ назад, A/← поворот вліво, D/→ поворот вправо.</small>
</div>
<div class="card"><h3>Живлення</h3><div class="kv">
 <span>Батарея</span><span class="big" id="vb">–</span>
 <span>Мінімум</span><span id="vmin">–</span>
 <span>Струм</span><span class="big" id="ia">–</span>
 <span>Пік струму</span><span id="ipk">–</span>
 <span>Витрачено</span><span id="mah">–</span>
 <span>Нуль ACS712</span><span id="az">–</span>
</div></div>
<div class="card"><h3>Колеса (вигляд зверху, перед — угорі)</h3><div id="robot"></div>
 <small>Тест одного колеса: тримай ▲ / ▼ під назвою колеса.</small>
 <div class="row"><button id="zero" style="font-size:15px">Обнулити енкодери</button></div>
 <small>ШІМ — що подається на мотор; імп — лічильник енкодера; імп/с — швидкість.<br>При «вперед» усі імп/с мають бути додатні.</small>
</div>
<div class="card" style="flex-basis:100%"><h3>Лог</h3><div id="log"></div></div>
</main>
<script>
const $=id=>document.getElementById(id);
let vx=0,vy=0,w=0,mi=0,md=0,keys={},btn={x:0,w:0,m:0,d:0},boot=null,since=0,reason='',busy=false,zeroReq=false;
const NAMES=['M1 лів. перед','M4 прав. перед','M2 лів. зад','M3 прав. зад'],ORD=[0,3,1,2];
$('robot').innerHTML=ORD.map(i=>`<div class="wh"><b>${NAMES[ORD.indexOf(i)]}</b><div class="bar"><i id="b${i}"></i></div>ШІМ <span id="d${i}">0</span>%<br>імп <span id="c${i}">0</span><br>імп/с <span id="r${i}">0</span>
 <div class="row" style="margin:6px 0 0"><button class="wt" id="t${i}f" style="font-size:16px;padding:6px 14px">▲</button><button class="wt" id="t${i}b" style="font-size:16px;padding:6px 14px">▼</button></div></div>`).join('');
function addLog(t,c){const L=$('log'),d=document.createElement('div');d.textContent=t;if(c)d.className=c;L.appendChild(d);
 while(L.childNodes.length>1000)L.removeChild(L.firstChild);L.scrollTop=L.scrollHeight;}
// кнопки: тримаєш — їде (тільки вперед/назад/поворот, без руху боком)
function hold(id,x,w,m=0,d=0){const b=$(id);
 b.addEventListener('pointerdown',e=>{try{b.setPointerCapture(e.pointerId);}catch(_){}btn={x,w,m,d};b.classList.add('on');tick(true);});
 const up=()=>{btn={x:0,w:0,m:0,d:0};b.classList.remove('on');tick(true);};
 b.addEventListener('pointerup',up);b.addEventListener('pointercancel',up);b.addEventListener('lostpointercapture',up);}
hold('bf',1,0);hold('bb',-1,0);hold('bl',0,1);hold('br',0,-1);
for(let i=0;i<4;i++){hold('t'+i+'f',0,0,i+1,1);hold('t'+i+'b',0,0,i+1,-1);}
function stopAll(){keys={};btn={x:0,w:0,m:0,d:0};document.querySelectorAll('#pad button,.wt').forEach(b=>b.classList.remove('on'));tick(true);}
$('stop').onclick=stopAll;$('zero').onclick=()=>zeroReq=true;
$('sp').oninput=()=>$('spv').textContent=$('sp').value;
addEventListener('keydown',e=>{if(e.code=='Space'){stopAll();e.preventDefault();return;}keys[e.code]=1;});
addEventListener('keyup',e=>{delete keys[e.code];});
addEventListener('blur',stopAll);document.addEventListener('visibilitychange',stopAll);
function compute(){
 const kx=(keys.KeyW||keys.ArrowUp?1:0)-(keys.KeyS||keys.ArrowDown?1:0);
 const kw=(keys.KeyA||keys.ArrowLeft?1:0)-(keys.KeyD||keys.ArrowRight?1:0);
 vx=kx||btn.x; w=kx?0:(kw||btn.w); if(vx)w=0; vy=0; mi=btn.m; md=btn.d; if(vx||w){mi=0;md=0;}}   // одна дія за раз
const f=v=>v.toFixed(2);
async function tick(now){
 if(busy&&!now)return;busy=true;compute();
 let q=`/api?vx=${f(vx)}&vy=${f(vy)}&w=${f(w)}&m=${mi}&md=${md}&s=${$('sp').value/100}&since=${since}`;if(zeroReq){q+='&zero=1';zeroReq=false;}
 const ac=new AbortController(),to=setTimeout(()=>ac.abort(),600);   // завислий запит не блокує наступні
 try{const r=await fetch(q,{cache:'no-store',signal:ac.signal});const j=await r.json();clearTimeout(to);
  if(boot!==j.boot){addLog((boot===null?'=== СТАРТ ESP32':'=== ПЕРЕЗАПУСК ESP32')+', причина: '+j.reason+' ===','rb');boot=j.boot;since=0;reason=j.reason;busy=false;return;}
  for(const [id,ms,t] of j.lines){if(id<=since)continue;addLog('['+(ms/1000).toFixed(1).padStart(7)+'] '+t);since=id;}
  const vc=j.vb<6.0?'bad':j.vb<6.4?'warn':'ok';
  $('vb').innerHTML=`<span class="${vc}">${j.vb.toFixed(2)} В</span> <small>≈${Math.max(0,Math.min(100,(j.vb-6.0)/2.4*100)).toFixed(0)} %</small>`;
  $('vmin').textContent=j.vmin>50?'–':j.vmin.toFixed(2)+' В';
  $('ia').textContent=j.ia.toFixed(2)+' А';$('ipk').textContent=j.ipk.toFixed(2)+' А';
  $('mah').textContent=j.mah.toFixed(0)+' мА·год';$('az').textContent=j.az.toFixed(0)+' мВ';
  for(let i=0;i<4;i++){const d=j.d[i];$('d'+i).textContent=d;$('c'+i).textContent=j.c[i];$('r'+i).textContent=j.r[i];
   const b=$('b'+i);b.style.left=(d<0?50+d/2:50)+'%';b.style.width=Math.abs(d)/2+'%';b.style.background=d<0?'#c74':'#4a7';}
  $('st').innerHTML=`<span class="ok">● онлайн</span> · ${j.ip} · аптайм ${Math.round(j.up/1000)} с · Wi-Fi ${j.rssi} dBm · старт: ${reason}`;
 }catch(e){$('st').innerHTML='<span class="bad">● немає зв\'язку</span> — ESP32 вимкнений або перезапускається';}
 busy=false;}
setInterval(()=>tick(false),100);
</script></body></html>)HTML";

static void jsonEsc(String &out, const char *s) {
  for (; *s; s++) {
    if (*s == '"' || *s == '\\') { out += '\\'; out += *s; }
    else if ((uint8_t)*s < 0x20) out += ' ';
    else out += *s;
  }
}
static float argF(const char *n, float lo, float hi) {
  float v = server.arg(n).toFloat();
  return v < lo ? lo : v > hi ? hi : v;
}

static bool apMode = false;

static void handleApi() {
  if (server.hasArg("vx")) {
    cmdVx = argF("vx", -1, 1); cmdVy = argF("vy", -1, 1); cmdW = argF("w", -1, 1);
    cmdScale = argF("s", 0, 1);
    cmdMotor = server.hasArg("m") ? (int8_t)server.arg("m").toInt() : 0;
    cmdMotorDir = server.hasArg("md") ? (int8_t)server.arg("md").toInt() : 0;
    lastCmdMs = millis();
  }
  if (server.hasArg("zero")) {
    encZeroReq = true;
    logf("Енкодери обнулено");
  }
  uint32_t since = server.hasArg("since") ? strtoul(server.arg("since").c_str(), nullptr, 10) : 0;

  String js; js.reserve(8192);
  char buf[160];
  String ip = apMode ? WiFi.softAPIP().toString() : WiFi.localIP().toString();
  snprintf(buf, sizeof buf, "{\"boot\":\"%08lx\",\"up\":%lu,\"rssi\":%d,\"ip\":\"%s\",\"reason\":\"",
           (unsigned long)bootId, (unsigned long)millis(), apMode ? 0 : (int)WiFi.RSSI(), ip.c_str());
  js += buf; jsonEsc(js, bootReason);
  snprintf(buf, sizeof buf, "\",\"vb\":%.3f,\"vmin\":%.3f,\"ia\":%.3f,\"ipk\":%.3f,\"mah\":%.1f,\"az\":%.0f",
           vbat, vbatMin, amps, ampsPeak, mAh, acsZeroMv);
  js += buf;
  js += ",\"d\":[";
  for (int i = 0; i < 4; i++) { js += i ? "," : ""; js += (int)lroundf(wheelOut[i] * 100); }
  js += "],\"c\":[";
  for (int i = 0; i < 4; i++) { js += i ? "," : ""; js += encValue(i); }
  js += "],\"r\":[";
  for (int i = 0; i < 4; i++) { js += i ? "," : ""; js += (int)lroundf(encRate[i]); }
  js += "],\"lines\":[";
  xSemaphoreTake(logLock, portMAX_DELAY);
  uint32_t from = logNextId > LOG_N ? logNextId - LOG_N : 1;
  if (since + 1 > from) from = since + 1;
  bool first = true;
  for (uint32_t id = from; id < logNextId; id++) {
    const LogLine &l = logBuf[id % LOG_N];
    snprintf(buf, sizeof buf, "%s[%lu,%lu,\"", first ? "" : ",", (unsigned long)l.id, (unsigned long)l.ms);
    js += buf; jsonEsc(js, l.text); js += "\"]"; first = false;
  }
  xSemaphoreGive(logLock);
  js += "]}";
  server.send(200, "application/json; charset=utf-8", js);
}

// ===================== Wi-Fi =====================
static volatile bool gotIp = false;
static volatile bool everConnected = false;   // хоч раз підключались до мережі після старту
static bool mdnsStarted = false;
static uint32_t wifiStartMs;

static void onWiFi(WiFiEvent_t e, WiFiEventInfo_t info) {
  switch (e) {
    case ARDUINO_EVENT_WIFI_STA_GOT_IP: gotIp = true; everConnected = true;
      logf("Wi-Fi %s: IP %s, сигнал %d dBm", WIFI_SSID, WiFi.localIP().toString().c_str(), (int)WiFi.RSSI()); break;
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
      if (gotIp) logf("Wi-Fi: відключено (код %d), перепідключаюсь…", (int)info.wifi_sta_disconnected.reason);
      gotIp = false; break;
    default: break;
  }
}

void setup() {
  pinMode(PIN_STBY, OUTPUT); digitalWrite(PIN_STBY, LOW);   // мотори вимкнені
  for (int i = 0; i < 4; i++) { pwmInit(M[i].in1, 2 * i); pwmInit(M[i].in2, 2 * i + 1); motorOut(i, 0); }

  Serial.begin(115200);
  logLock = xSemaphoreCreateMutex();
  bootId = esp_random();
  bootReason = resetReason();
  delay(200);
  logf("Старт ESP32. Причина: %s", bootReason);

  pinMode(PIN_TXS_OE, OUTPUT); digitalWrite(PIN_TXS_OE, HIGH);   // TXS0108E — лінії енкодерів
  delay(5);
  encInit();
  logf("Енкодери: лічильник PCNT увімкнено");

  analogSetPinAttenuation(PIN_VBAT, ADC_11db);
  analogSetPinAttenuation(PIN_ACS, ADC_11db);
  acsZeroMv = readMv(PIN_ACS, 200) * 2.0f;                      // мотори стоять — це нуль струму
  logf("Нуль ACS712: %.0f мВ (очікується ≈2500)", acsZeroMv);
  if (acsZeroMv < 2000 || acsZeroMv > 3000) logf("Нуль ACS712 не 2500 мВ — перевір 5 В на ACS712 (Vcc/2 = нуль)");
  if (acsZeroMv < 500 || acsZeroMv > 4500) acsZeroMv = 2500;   // зовсім неправдоподібно — беремо типовий
  vbat = readMv(PIN_VBAT, 32) * 4.0f / 1000.0f;
  logf("Батарея: %.2f В", vbat);

  WiFi.onEvent(onWiFi);
  WiFi.mode(WIFI_STA);
  WiFi.setHostname("robot");
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  wifiStartMs = millis();
  logf("Wi-Fi: підключаюсь до %s…", WIFI_SSID);

  server.on("/", [] { server.send_P(200, "text/html; charset=utf-8", PAGE); });
  server.on("/api", handleApi);
  server.begin();

  xTaskCreatePinnedToCore(controlTask, "control", 4096, nullptr, 2, nullptr, 1);
}

void loop() {
  server.handleClient();
  if (!everConnected && !apMode && millis() - wifiStartMs > 12000) {   // мережі не було з самого старту — своя точка доступу
    WiFi.setAutoReconnect(false);
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAP("kleban_ros", "12345678");
    apMode = true;
    logf("Немає %s. Своя мережа kleban_ros, http://192.168.4.1/", WIFI_SSID);
  }
  static uint32_t rssiMs = 0;                                      // раз на 10 с — якість Wi-Fi у лог
  if (gotIp && millis() - rssiMs > 10000) { rssiMs = millis(); logf("Wi-Fi сигнал %d dBm", (int)WiFi.RSSI()); }
  if ((gotIp || apMode) && !mdnsStarted) {
    mdnsStarted = MDNS.begin("robot");
    if (mdnsStarted) MDNS.addService("http", "tcp", 80);
  }
  delay(2);
}
