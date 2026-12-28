/*
  Spider robot - phone direction control
  ESP32 Dev Module + PCA9685, 8 servos. No extra libraries needed.
  Walking steps and servo calibration come from spider_phone_full.ino.

  Wiring: SDA=GPIO21, SCL=GPIO22, VCC=3V3, GND=GND, V+ = separate 5-6V supply
  Phone:  join WiFi "SpiderBot", then open http://192.168.4.1

  Servos stay OFF at power-up until you press Stand.
*/
#include <Wire.h>
#include <WiFi.h>
#include <esp_http_server.h>

#ifndef DRY_RUN
#define DRY_RUN 0          // 1 = never drive servos, print poses, take commands from Serial
#endif

// ---------- Settings ----------
const char *WIFI_NAME = "SpiderBot";
const char *WIFI_PASS = "12345678";      // at least 8 characters
const int SDA_PIN = 21, SCL_PIN = 22;
const uint8_t PCA = 0x40;

//                     FR RR FL RL hips   FR RR FL RL knees
const int CHANNEL_COUNT = 8;           // channels 0-3 hips, 4-7 knees
const bool REVERSED[8] = {0, 0, 1, 1,     0, 0, 1, 1};
const int  TRIM[8]     = {0, 0, 0, 0,     0, 0, 0, 0};   // small corrections, degrees

const int MIN_ANGLE = 5, MAX_ANGLE = 175;
const int MIN_PULSE = 120, MAX_PULSE = 500;   // same calibration as the original
const uint8_t PRESCALE = 131;                 // what the original's settings produce
const int MOVE_STEP = 4;                      // degrees per tick; lower = slower
const uint32_t TICK_MS = 18;
const uint32_t START_GAP_MS = 200;            // servos switch on one by one
const uint32_t PHONE_TIMEOUT_MS = 700;        // stop if the phone goes quiet

// ---------- Poses: hips FR RR FL RL, knees FR RR FL RL ----------
struct Pose { uint8_t a[8]; };

const Pose STAND_POSE = {{90, 90, 90, 90, 90, 90, 90, 90}};
const Pose SLEEP_POSE = {{90, 90, 90, 90, 165, 165, 165, 165}};

const Pose FORWARD[] = {
  {{ 90,  90,  90,  90, 125,  90,  90, 125}},
  {{110,  70,  70, 110, 125,  90,  90, 125}},
  {{110,  70,  70, 110,  90,  90,  90,  90}},
  {{110,  70,  70, 110,  90, 125, 125,  90}},
  {{ 70, 110, 110,  70,  90, 125, 125,  90}},
  {{ 70, 110, 110,  70,  90,  90,  90,  90}}};
const Pose BACKWARD[] = {
  {{ 90,  90,  90,  90, 125,  90,  90, 125}},
  {{ 70, 110, 110,  70, 125,  90,  90, 125}},
  {{ 70, 110, 110,  70,  90,  90,  90,  90}},
  {{ 70, 110, 110,  70,  90, 125, 125,  90}},
  {{110,  70,  70, 110,  90, 125, 125,  90}},
  {{110,  70,  70, 110,  90,  90,  90,  90}}};
const Pose LEFT[] = {
  {{ 90,  90,  90,  90, 125,  90,  90, 125}},
  {{110,  70, 110,  70, 125,  90,  90, 125}},
  {{110,  70, 110,  70,  90,  90,  90,  90}},
  {{110,  70, 110,  70,  90, 125, 125,  90}},
  {{ 70, 110,  70, 110,  90, 125, 125,  90}},
  {{ 70, 110,  70, 110,  90,  90,  90,  90}}};
const Pose RIGHT[] = {
  {{ 90,  90,  90,  90, 125,  90,  90, 125}},
  {{ 70, 110,  70, 110, 125,  90,  90, 125}},
  {{ 70, 110,  70, 110,  90,  90,  90,  90}},
  {{ 70, 110,  70, 110,  90, 125, 125,  90}},
  {{110,  70, 110,  70,  90, 125, 125,  90}},
  {{110,  70, 110,  70,  90,  90,  90,  90}}};
const Pose HELLO[] = {
  {{ 90, 90, 90, 90, 154, 154, 154, 154}},
  {{ 90, 90, 90, 90, 175, 154, 154, 154}},
  {{ 55, 90, 90, 90, 175, 154, 154, 154}}, {{125, 90, 90, 90, 175, 154, 154, 154}},
  {{ 55, 90, 90, 90, 175, 154, 154, 154}}, {{125, 90, 90, 90, 175, 154, 154, 154}},
  {{ 55, 90, 90, 90, 175, 154, 154, 154}}, {{125, 90, 90, 90, 175, 154, 154, 154}},
  {{ 90, 90, 90, 90,  90,  90,  90,  90}}};
const int GAIT_LEN = 6, HELLO_LEN = sizeof(HELLO) / sizeof(HELLO[0]);

// ---------- State ----------
enum Mode { M_OFF, M_STARTING, M_STAND, M_SLEEP, M_WALK, M_HELLO };
const char *const MODE_NAME[] = {"off", "starting", "standing", "sleeping", "walking", "hello"};

volatile Mode mode = M_OFF;
volatile bool driverOk = false;
// Written by the web server task, read by loop()
volatile char drive = 's';            // f b l r, or s = stop
volatile uint32_t lastDrive = 0;
volatile char action = 0;             // u=stand z=sleep h=hello
volatile bool relaxRequest = false;

int cur[8], target[8];
const Pose *seq = nullptr;
int seqLen = 0, seqPos = 0;
char walkDir = 's';
int startIdx = 0;
uint32_t startAt = 0;

// ---------- PCA9685 ----------
bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(PCA);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

int readReg(uint8_t reg) {
  Wire.beginTransmission(PCA);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((int)PCA, 1) != 1) return -1;
  return Wire.read();
}

bool allOff() { return writeReg(0xFD, 0x10); }

bool initDriver() {
  bool ok = allOff();
  ok &= writeReg(0x00, 0x10);
  ok &= writeReg(0xFE, PRESCALE);
  ok &= writeReg(0x01, 0x04);
  ok &= writeReg(0x00, 0x20);
  delay(5);
  return ok && readReg(0x00) == 0x20 && readReg(0xFE) == PRESCALE;
}

void writeServo(int ch) {
  int angle = constrain(cur[ch] + TRIM[ch], MIN_ANGLE, MAX_ANGLE);
  if (REVERSED[ch]) angle = 180 - angle;
  uint16_t off = map(angle, 0, 180, MIN_PULSE, MAX_PULSE);
#if !DRY_RUN
  Wire.beginTransmission(PCA);
  Wire.write(0x06 + 4 * ch);
  Wire.write(0);
  Wire.write(0);
  Wire.write(off & 0xFF);
  Wire.write(off >> 8);
  Wire.endTransmission();
#else
  (void)off;
#endif
}

// ---------- Motion (never blocks, so Stop and Relax always respond) ----------
void setTarget(const Pose &p) {
  for (int i = 0; i < CHANNEL_COUNT; i++) target[i] = p.a[i];
#if DRY_RUN
  Serial.printf("%lu %s ->", millis(), MODE_NAME[mode]);
  for (int i = 0; i < CHANNEL_COUNT; i++) Serial.printf(" %d", target[i]);
  Serial.println();
#endif
}

void playSequence(const Pose *s, int len) {
  seq = s;
  seqLen = len;
  seqPos = 0;
  setTarget(seq[0]);
}

void goTo(Mode m, const Pose &p) {
  mode = m;
  seq = nullptr;
  setTarget(p);
}

void relax() {
  mode = M_OFF;
  seq = nullptr;
  drive = 's';
  action = 0;
  if (!allOff()) driverOk = false;
#if DRY_RUN
  Serial.printf("%lu off\n", millis());
#endif
}

void beginStart() {
  if (!driverOk) return;
  mode = M_STARTING;
  startIdx = 0;
  startAt = millis();
}

bool stepServos() {                    // returns true when the target is reached
  bool done = true;
  for (int i = 0; i < CHANNEL_COUNT; i++) {
    if (cur[i] == target[i]) continue;
    int d = constrain(target[i] - cur[i], -MOVE_STEP, MOVE_STEP);
    cur[i] += d;
    writeServo(i);
    if (cur[i] != target[i]) done = false;
  }
  return done;
}

void tick() {
  // Phone gone or button released
  uint32_t seen = lastDrive;
  if (drive != 's' && millis() - seen > PHONE_TIMEOUT_MS) drive = 's';
  char d = drive;
  char act = action;
  action = 0;

  if (mode == M_OFF) {
    if (act == 'u') beginStart();
    return;
  }
  if (mode == M_STARTING) {
    if (millis() - startAt < START_GAP_MS) return;
    startAt = millis();
    cur[startIdx] = target[startIdx] = 90;
    writeServo(startIdx);
    if (++startIdx == CHANNEL_COUNT) goTo(M_STAND, STAND_POSE);
    return;
  }

  if (act == 'u') goTo(M_STAND, STAND_POSE);
  else if (act == 'z') goTo(M_SLEEP, SLEEP_POSE);
  else if (act == 'h') { mode = M_HELLO; playSequence(HELLO, HELLO_LEN); }
  else if (d != 's' && (mode != M_WALK || d != walkDir)) {
    mode = M_WALK;
    walkDir = d;
    playSequence(d == 'f' ? FORWARD : d == 'b' ? BACKWARD : d == 'l' ? LEFT : RIGHT, GAIT_LEN);
  }
  else if (d == 's' && mode == M_WALK) goTo(M_STAND, STAND_POSE);

  if (stepServos() && seq) {
    if (++seqPos < seqLen) setTarget(seq[seqPos]);
    else if (mode == M_WALK) { seqPos = 0; setTarget(seq[0]); }
    else goTo(M_STAND, STAND_POSE);
  }
}

// If the servo board stops answering or resets, stop and require Stand again.
void checkDriver() {
  static uint32_t last = 0;
  static int bad = 0;
  if (millis() - last < 500) return;
  last = millis();
  if (!driverOk) {
    driverOk = initDriver();
    bad = 0;
    return;
  }
  if (readReg(0x00) == 0x20 && readReg(0xFE) == PRESCALE) { bad = 0; return; }
  if (++bad >= 2) {
    Serial.println("PCA9685 lost or reset - stopped. Check wiring and power.");
    relax();
    driverOk = false;
  }
}

// ---------- Phone page ----------
const char PAGE[] = R"HTML(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>SpiderBot</title><style>
*{box-sizing:border-box}
body{margin:0;padding:16px;background:#14213d;color:#fff;font-family:sans-serif;text-align:center;touch-action:none;user-select:none;-webkit-user-select:none;-webkit-touch-callout:none}
#s{font-size:18px;min-height:48px;display:flex;align-items:center;justify-content:center}
.g{display:grid;grid-template-columns:repeat(3,1fr);gap:10px;max-width:380px;margin:0 auto 20px}
.h{grid-template-columns:repeat(3,1fr)}
button{border:0;border-radius:14px;background:#fca311;color:#14213d;font-size:16px;font-weight:bold;height:56px;touch-action:none}
.d button{height:92px;font-size:30px}.d small{display:block;font-size:13px}
button.on{background:#fff}#x{background:#e5383b;color:#fff;grid-column:1/4}
</style></head><body><div id="s">Connecting...</div>
<div class="g d"><span></span><button data-d="f">&#9650;<small>Forward</small></button><span></span>
<button data-d="l">&#9664;<small>Left</small></button><span></span><button data-d="r">&#9654;<small>Right</small></button>
<span></span><button data-d="b">&#9660;<small>Back</small></button><span></span></div>
<div class="g h"><button data-a="u">Stand</button><button data-a="z">Sleep</button><button data-a="h">Hello</button>
<button data-a="x" id="x">RELAX (servos off)</button></div>
<script>
const S=document.getElementById('s');let want='s',sent='s',q=[],busy=false,last=0,held=null;
const T={off:'Servos off - press Stand first',starting:'Starting legs...',standing:'Ready - hold an arrow to walk',sleeping:'Sleeping',walking:'Walking',hello:'Hello!'};
async function pump(){
 if(busy)return;
 let m;
 if(q.length)m=q.shift();else if(want!==sent||(want!=='s'&&Date.now()-last>150))m=want;
 else if(Date.now()-last>1000)m='n';else return;
 busy=true;last=Date.now();
 const c=new AbortController(),t=setTimeout(()=>c.abort(),1000);
 try{const r=await fetch('/c?m='+m,{signal:c.signal,cache:'no-store'});const j=(await r.text()).split(',');
  if('fblrs'.includes(m))sent=m;
  S.textContent=j[1]==='1'?T[j[0]]:'Servo board not found - check wiring and power';
 }catch(e){if(m==='x')q.unshift('x');S.textContent='No connection - join the SpiderBot WiFi';}
 clearTimeout(t);busy=false;if(q.length||want!==sent)setTimeout(pump,20);
}
setInterval(pump,50);
function stop(){if(held)held.classList.remove('on');held=null;want='s';pump();}
document.querySelectorAll('[data-d]').forEach(b=>{
 b.onpointerdown=e=>{e.preventDefault();b.setPointerCapture(e.pointerId);if(held)held.classList.remove('on');held=b;b.classList.add('on');want=b.dataset.d;pump();};
 b.onpointerup=b.onpointercancel=b.onlostpointercapture=()=>{if(held===b)stop();};
});
document.querySelectorAll('[data-a]').forEach(b=>{
 b.onpointerdown=e=>{e.preventDefault();stop();b.classList.add('on');if(b.dataset.a==='x')q=['x'];else q.push(b.dataset.a);pump();};
 b.onpointerup=b.onpointercancel=b.onpointerleave=()=>b.classList.remove('on');
});
document.oncontextmenu=e=>e.preventDefault();
document.onvisibilitychange=()=>{if(document.hidden)stop();};
</script></body></html>)HTML";

bool command(char m) {
  switch (m) {
    case 'f': case 'b': case 'l': case 'r':
      lastDrive = millis();
      drive = (mode == M_OFF || mode == M_STARTING) ? 's' : m;
      return true;
    case 's': drive = 's'; return true;
    case 'u': case 'z': case 'h': drive = 's'; action = m; return true;
    case 'x': relaxRequest = true; return true;
    case 'n': return true;             // status only
  }
  return false;
}

esp_err_t pageHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, PAGE, HTTPD_RESP_USE_STRLEN);
}

esp_err_t commandHandler(httpd_req_t *req) {
  char query[16] = "", m[4] = "";
  httpd_req_get_url_query_str(req, query, sizeof(query));
  httpd_query_key_value(query, "m", m, sizeof(m));
  if (!command(m[0])) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad command");
  char out[24];
  snprintf(out, sizeof(out), "%s,%d", MODE_NAME[mode], driverOk ? 1 : 0);
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, out, HTTPD_RESP_USE_STRLEN);
}

bool startServer() {
  httpd_handle_t server = nullptr;
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.lru_purge_enable = true;
  if (httpd_start(&server, &cfg) != ESP_OK) return false;
  httpd_uri_t page = {};
  page.uri = "/";
  page.method = HTTP_GET;
  page.handler = pageHandler;
  httpd_uri_t cmd = {};
  cmd.uri = "/c";
  cmd.method = HTTP_GET;
  cmd.handler = commandHandler;
  return httpd_register_uri_handler(server, &page) == ESP_OK &&
         httpd_register_uri_handler(server, &cmd) == ESP_OK;
}

void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN, 100000);
  Wire.setTimeOut(20);
  driverOk = initDriver();             // also switches every output off
  for (int i = 0; i < CHANNEL_COUNT; i++) cur[i] = target[i] = 90;

  Serial.printf("\nSpider phone drive%s\n", DRY_RUN ? " (DRY RUN)" : "");
  Serial.println(driverOk ? "PCA9685 OK, servos off" : "PCA9685 NOT FOUND - check wiring");
  bool wifi = WiFi.softAP(WIFI_NAME, WIFI_PASS);
  WiFi.setSleep(false);
  bool web = startServer();
  Serial.printf("WiFi %s: %s, web page: %s\n", WIFI_NAME, wifi ? "OK" : "FAILED", web ? "OK" : "FAILED");
  Serial.print("Open http://");
  Serial.println(WiFi.softAPIP());
}

void loop() {
  static uint32_t lastTick = 0;
#if DRY_RUN
  while (Serial.available()) command(Serial.read());
#endif
  if (relaxRequest) { relaxRequest = false; relax(); }
  if (millis() - lastTick >= TICK_MS) {
    lastTick = millis();
    tick();
  }
  checkDriver();
  delay(1);
}
