#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <DNSServer.h>
#include <EEPROM.h>
#include <LittleFS.h>
#include <PubSubClient.h>
#include <IRremoteESP8266.h>
#include <IRsend.h>
#include <IRrecv.h>
#include <user_interface.h>
#include <time.h>

#define IR_SEND_PIN   5
#define IR_RECV_PIN   4
#define IR_FREQ       38

#define AP_SSID       "ESP8266"
#define AP_PASS       "12312312"
#define AP_CHAN       1
#define AP_MAX        4
#define AP_HOLD_MS    180000UL

#define MQTT_PORT     1883
#define MQTT_HOST_DEF "broker.emqx.io"
#define MQTT_BUF      1400
#define UTC_OFFSET    28800UL

#define SLOT_COUNT    8
#define CATCH_UP_SEC  600
#define MAX_CMD       8
#define MAX_SEG       600
#define RAW_COUNT     6
#define RAW_MAX_SEG   16000
#define PLAY_BUF_SEG  1200
#define REC_QN        512
#define REC_WBATCH    320
#define REC_GAP_FLUSH_US 10000UL
#define RAW_SEG_PER_KEY 280
#define RAW_TMP_FILE  "/rawtmp.bin"
#define RAW_IDX_FILE  "/rawidx.bin"
#define RAW_IDLE_MS   12000
#define RAW_MAX_SEC   120
#define RAW_HDR_LEN   12
#define LOG_N         16

#define EE_SIZE   256
#define EE_MAGIC  0x5A
#define EE_SSID   4
#define EE_PASS   36
#define EE_PAIR   100
#define EE_HOST   108
#define SSID_LEN  32
#define PASS_LEN  64
#define HOST_LEN  64

struct Slot { uint8_t kind; uint8_t arg; uint8_t enable; uint8_t hour; uint8_t minute; };
Slot slots[SLOT_COUNT];
uint32_t firedDay[SLOT_COUNT] = {0};

#define GREE_AUTO 0
#define GREE_COOL 1
#define GREE_DRY  2
#define GREE_FAN  3
#define GREE_HEAT 4
#define AC_ARG_OFF 0x00
#define AC_ARG_ON(mode, temp) (uint8_t)(0x80 | (((mode) & 7) << 4) | ((uint8_t)((temp) - 16) & 0x0F))

struct CustomCmd { bool used; char name[48]; uint16_t segCount; uint16_t segs[MAX_SEG]; };
CustomCmd cmds[MAX_CMD];
uint8_t   customCount = 0;
CustomCmd pending;

struct RawScene { bool used; char name[32]; uint16_t durSec; uint32_t totalSeg; };
RawScene raws[RAW_COUNT];
uint8_t  rawCount = 0;

struct LogItem { uint8_t used; char hhmm[6]; char msg[42]; };
LogItem logs[LOG_N];
uint8_t logHead = 0;

ESP8266WebServer server(80);
DNSServer  dns;
WiFiClient ethClient;
PubSubClient mqtt(ethClient);
IRsend irsend(IR_SEND_PIN);
IRrecv irrecv(IR_RECV_PIN, 2048, 60);
decode_results results;

String cfgSsid = "";
String cfgPass = "";
char   pairCode[8] = {0};
char   mqttHost[HOST_LEN + 1] = {0};

char tCmd[48], tState[48], tAck[48], tList[48], tLog[48], tLearn[48], tProg[48];

bool     apOn = true;
uint32_t apHoldAt = 0;
bool     closing = false;

bool     scanning  = false;
uint8_t  scanTry   = 0;
uint8_t  connState = 0;
uint32_t connT0    = 0;
String   connSsid  = "", connPass = "";
uint32_t nextStaTry = 0;
uint32_t apOffSince = 0;
bool     wasOnline = false;
uint32_t lastWifiTry = 0;
uint32_t lastMqttTry = 0;
uint32_t mqttRetryGap = 5000;

uint32_t baseLocal = 0;
uint32_t baseMs = 0;
bool     timeOk = false;
uint32_t lastNtpTry = 0;

uint8_t acOn = 0, acMode = GREE_COOL, acTemp = 26, acFan = 0;

bool     learning = false;
uint8_t  learnState = 0;
uint32_t learnStartMs = 0;

File     rawFile;
uint32_t rawTotalSeg = 0;
uint8_t  rawState = 0;
uint32_t rawEndMs = 0;
uint32_t rawLastEdgeMs = 0;
uint16_t rawDurSec = 60;
volatile uint32_t recQ[REC_QN];
volatile uint8_t  recHead = 0, recTail = 0;
volatile uint32_t recLastUs = 0;
volatile bool     recArmed = false;
volatile uint32_t recDrop = 0;
uint32_t recBuf[REC_WBATCH];
uint8_t  recBufN = 0;
uint32_t recLastFlushMs = 0;
bool     recIsrOn = false;

#define NET_MAX 14
String  netName[NET_MAX];
int32_t netRssi[NET_MAX];
bool    netOpen[NET_MAX];
uint8_t netCount = 0;

static bool isUtf8Lead(uint8_t c) { return (c & 0xC0) != 0x80; }
static size_t utf8CharLen(uint8_t lead) {
  if ((lead & 0xE0) == 0xC0) return 2;
  if ((lead & 0xF0) == 0xE0) return 3;
  if ((lead & 0xF8) == 0xF0) return 4;
  return 1;
}
void fixUtf8Tail(char *s) {
  size_t len = strlen(s);
  while (len > 0) {
    size_t p = len - 1;
    while (p > 0 && !isUtf8Lead((uint8_t)s[p])) p--;
    if (p + utf8CharLen((uint8_t)s[p]) == len) break;
    s[p] = 0;
    len = p;
  }
}
String utf8Truncate(const String &s, size_t maxBytes) {
  String out;
  size_t i = 0;
  while (i < s.length()) {
    uint8_t c = (uint8_t)s[i];
    size_t clen = utf8CharLen(c);
    if (i + clen > maxBytes) break;
    out += s.substring(i, i + clen);
    i += clen;
  }
  return out;
}

String safeName(String s, size_t maxBytes) {
  s.trim();
  String o;
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == ';' || c == '|' || c == '\r' || c == '\n' || c == '=') c = ' ';
    o += c;
  }
  o.trim();
  return utf8Truncate(o, maxBytes);
}
void jsonEsc(String &out, const String &in) {
  for (size_t i = 0; i < in.length(); i++) {
    char c = in[i];
    if (c == '"' || c == '\\') { out += '\\'; out += c; }
    else if ((uint8_t)c >= 0x20) out += c;
  }
}

uint32_t nowLocal() { return timeOk ? baseLocal + (millis() - baseMs) / 1000UL : 0; }
void setTimeLocal(uint32_t localEpoch) { baseLocal = localEpoch; baseMs = millis(); timeOk = true; }
uint32_t bootLocal() { return timeOk ? nowLocal() - millis() / 1000UL : 0; }

void hhmmss(uint32_t t, char *out, size_t n) {
  if (!t) { snprintf(out, n, "--:--:--"); return; }
  uint32_t s = t % 86400UL;
  snprintf(out, n, "%02u:%02u:%02u", (unsigned)(s / 3600), (unsigned)((s / 60) % 60), (unsigned)(s % 60));
}

void logEv(const String &m) {
  static char lastMsg[44] = {0};
  static uint32_t lastMs = 0;
  static bool hasLast = false;
  String c = m;
  c.replace(";", ",");
  char buf[44];
  memset(buf, 0, sizeof(buf));
  strncpy(buf, c.c_str(), sizeof(buf) - 1);
  fixUtf8Tail(buf);

  if (hasLast && strcmp(lastMsg, buf) == 0 && millis() - lastMs < 2000) return;
  strncpy(lastMsg, buf, sizeof(lastMsg) - 1);
  hasLast = true;
  lastMs = millis();

  LogItem &L = logs[logHead];
  L.used = 1;
  uint32_t t = nowLocal();
  if (t) { uint32_t s = t % 86400UL; snprintf(L.hhmm, sizeof(L.hhmm), "%02u:%02u", (unsigned)(s / 3600), (unsigned)((s / 60) % 60)); }
  else   snprintf(L.hhmm, sizeof(L.hhmm), "--:--");
  memcpy(L.msg, buf, sizeof(L.msg));
  fixUtf8Tail(L.msg);
  logHead = (uint8_t)((logHead + 1) % LOG_N);
  Serial.print("[");
  Serial.print(L.hhmm);
  Serial.print("] ");
  Serial.println(L.msg);
}

void cfgLoad() {
  EEPROM.begin(EE_SIZE);
  if (EEPROM.read(0) == EE_MAGIC) {
    char s[SSID_LEN + 1], p[PASS_LEN + 1];
    for (uint8_t i = 0; i < SSID_LEN; i++) s[i] = (char)EEPROM.read(EE_SSID + i);
    s[SSID_LEN] = 0;
    for (uint8_t i = 0; i < PASS_LEN; i++) p[i] = (char)EEPROM.read(EE_PASS + i);
    p[PASS_LEN] = 0;
    cfgSsid = String(s);
    cfgPass = String(p);
    for (uint8_t i = 0; i < 6; i++) pairCode[i] = (char)EEPROM.read(EE_PAIR + i);
    pairCode[6] = 0;
    for (uint8_t i = 0; i < HOST_LEN; i++) mqttHost[i] = (char)EEPROM.read(EE_HOST + i);
    mqttHost[HOST_LEN] = 0;
  }
  EEPROM.end();
  for (uint8_t i = 0; i < 6; i++) if (pairCode[i] < '0' || pairCode[i] > '9') pairCode[i] = 0;

  bool hostOk = (strlen(mqttHost) >= 7);
  bool hasDot = false;
  for (uint8_t i = 0; mqttHost[i]; i++) {
    char c = mqttHost[i];
    if (c == '.') hasDot = true;
    if (c < 0x21 || c > 0x7E) { hostOk = false; break; }
  }
  if (!hostOk || !hasDot) {
    strncpy(mqttHost, MQTT_HOST_DEF, HOST_LEN);
    mqttHost[HOST_LEN] = 0;
    cfgSaveHost(String(mqttHost));
  }

  bool ssidOk = (cfgSsid.length() > 0 && cfgSsid.length() <= 32);
  for (uint8_t i = 0; ssidOk && i < cfgSsid.length(); i++) {
    char c = cfgSsid[i];
    if (c < 0x20 || c == 0x7F) { ssidOk = false; }
  }
  if (!ssidOk) { cfgSsid = ""; cfgPass = ""; }
}

void genPair() {
  uint32_t seed = ESP.getChipId() * 2654435761UL + micros() + analogRead(A0);
  randomSeed(seed);
  for (uint8_t i = 0; i < 6; i++) pairCode[i] = (char)('0' + random(0, 10));
  pairCode[6] = 0;
}

void cfgSaveWifi(const String &s, const String &p) {
  EEPROM.begin(EE_SIZE);
  EEPROM.write(0, EE_MAGIC);
  for (uint8_t i = 0; i < SSID_LEN; i++) EEPROM.write(EE_SSID + i, (i < s.length()) ? s[i] : 0);
  for (uint8_t i = 0; i < PASS_LEN; i++) EEPROM.write(EE_PASS + i, (i < p.length()) ? p[i] : 0);
  EEPROM.commit();
  EEPROM.end();
  Serial.println("路由器WIFI已保存");
}

void cfgSavePair() {
  EEPROM.begin(EE_SIZE);
  EEPROM.write(0, EE_MAGIC);
  for (uint8_t i = 0; i < 7; i++) EEPROM.write(EE_PAIR + i, (uint8_t)pairCode[i]);
  EEPROM.commit();
  EEPROM.end();
}

void cfgSaveHost(const String &h) {
  EEPROM.begin(EE_SIZE);
  EEPROM.write(0, EE_MAGIC);
  for (uint8_t i = 0; i < HOST_LEN; i++) EEPROM.write(EE_HOST + i, (i < h.length()) ? h[i] : 0);
  EEPROM.commit();
  EEPROM.end();
}

#define SLOT_FILE "/slots.bin"
void saveSlots() {
  File f = LittleFS.open(SLOT_FILE, "w");
  if (f) {
    f.write((uint8_t *)"SLT2", 4);
    uint8_t buf[6 * SLOT_COUNT];
    for (uint8_t i = 0; i < SLOT_COUNT; i++) {
      uint8_t *p = buf + i * 6;
      p[0] = slots[i].kind; p[1] = slots[i].arg; p[2] = slots[i].enable;
      p[3] = slots[i].hour; p[4] = slots[i].minute;
      p[5] = p[0] ^ p[1] ^ p[2] ^ p[3] ^ p[4];
    }
    f.write(buf, sizeof(buf));
    f.close();
  }
}

void loadSlots() {
  for (uint8_t i = 0; i < SLOT_COUNT; i++) {
    slots[i].kind = 0; slots[i].arg = AC_ARG_ON(GREE_COOL, 26);
    slots[i].enable = 0; slots[i].hour = 0; slots[i].minute = 0;
  }
  if (!LittleFS.exists(SLOT_FILE)) return;
  File f = LittleFS.open(SLOT_FILE, "r");
  if (!f) return;
  char mg[4];
  if (f.read((uint8_t *)mg, 4) == 4 && mg[0] == 'S' && mg[1] == 'L' && mg[2] == 'T' && mg[3] == '2') {
    uint8_t buf[6 * SLOT_COUNT];
    if (f.read(buf, sizeof(buf)) == sizeof(buf)) {
      for (uint8_t i = 0; i < SLOT_COUNT; i++) {
        uint8_t *p = buf + i * 6;
        bool good = ((uint8_t)(p[0] ^ p[1] ^ p[2] ^ p[3] ^ p[4]) == p[5] && p[3] < 24 && p[4] < 60 && p[0] <= 2);
        if (good) {
          slots[i].kind = p[0]; slots[i].arg = p[1];
          slots[i].enable = p[2] ? 1 : 0; slots[i].hour = p[3]; slots[i].minute = p[4];
        }
      }
    }
  }
  f.close();
}

void saveCmds() {
  File f = LittleFS.open("/cmds.bin", "w");
  if (!f) { Serial.println("[存储] 自定义指令写入失败"); return; }
  uint8_t n = customCount;
  f.write(&n, 1);
  for (uint8_t i = 0; i < n; i++) {
    uint8_t nl = strlen(cmds[i].name);
    f.write(&nl, 1);
    f.write((const uint8_t *)cmds[i].name, nl);
    f.write((const uint8_t *)&cmds[i].segCount, 2);
    f.write((const uint8_t *)cmds[i].segs, cmds[i].segCount * 2);
  }
  f.close();
}

void loadCmds() {
  customCount = 0;
  for (uint8_t i = 0; i < MAX_CMD; i++) { cmds[i].used = false; cmds[i].name[0] = 0; cmds[i].segCount = 0; }
  if (!LittleFS.exists("/cmds.bin")) return;
  File f = LittleFS.open("/cmds.bin", "r");
  if (!f) return;
  uint8_t n = 0;
  if (f.read(&n, 1) != 1 || n > MAX_CMD) { f.close(); return; }
  for (uint8_t i = 0; i < n; i++) {
    uint8_t nl = 0;
    if (f.read(&nl, 1) != 1 || nl > 47) break;
    if (f.read((uint8_t *)cmds[i].name, nl) != nl) break;
    cmds[i].name[nl] = 0;
    fixUtf8Tail(cmds[i].name);
    uint16_t cnt = 0;
    if (f.read((uint8_t *)&cnt, 2) != 2) break;
    if (cnt > MAX_SEG) cnt = MAX_SEG;
    if (f.read((uint8_t *)cmds[i].segs, cnt * 2) != cnt * 2) break;
    cmds[i].segCount = cnt;
    cmds[i].used = (cnt >= 8);
    if (cmds[i].used) customCount = i + 1;
  }
  f.close();
  Serial.print("[存储] 已读取自定义指令 ");
  Serial.print(customCount);
  Serial.println(" 条");
}

void rawDataName(uint8_t i, char *out, size_t n) { snprintf(out, n, "/raw%u.bin", (unsigned)i); }

void saveRawIdx() {
  File f = LittleFS.open(RAW_IDX_FILE, "w");
  if (!f) { Serial.println("[存储] 整段录制索引写入失败"); return; }
  f.write((uint8_t *)"RIX2", 4);
  uint8_t n = rawCount;
  f.write(&n, 1);
  for (uint8_t i = 0; i < n; i++) {
    uint8_t nl = strlen(raws[i].name);
    f.write(&nl, 1);
    f.write((const uint8_t *)raws[i].name, nl);
    f.write((const uint8_t *)&raws[i].durSec, 2);
    f.write((const uint8_t *)&raws[i].totalSeg, 4);
  }
  f.close();
}

void loadRaws() {
  rawCount = 0;
  for (uint8_t i = 0; i < RAW_COUNT; i++) { raws[i].used = false; raws[i].name[0] = 0; raws[i].durSec = 0; raws[i].totalSeg = 0; }
  if (!LittleFS.exists(RAW_IDX_FILE)) return;
  File f = LittleFS.open(RAW_IDX_FILE, "r");
  if (!f) return;
  char mg[4];
  if (f.read((uint8_t *)mg, 4) != 4 || mg[0] != 'R' || mg[1] != 'I' || mg[2] != 'X' || mg[3] != '2') { f.close(); return; }
  uint8_t n = 0;
  if (f.read(&n, 1) != 1 || n > RAW_COUNT) { f.close(); return; }
  for (uint8_t i = 0; i < n; i++) {
    uint8_t nl = 0;
    char df[16];
    if (f.read(&nl, 1) != 1 || nl >= sizeof(raws[i].name)) break;
    if (nl > 0 && f.read((uint8_t *)raws[i].name, nl) != (int)nl) break;
    raws[i].name[nl] = 0;
    fixUtf8Tail(raws[i].name);
    uint16_t ds = 0;
    uint32_t ts = 0;
    if (f.read((uint8_t *)&ds, 2) != 2) break;
    if (f.read((uint8_t *)&ts, 4) != 4) break;
    raws[i].durSec = ds; raws[i].totalSeg = ts;
    rawDataName(i, df, sizeof(df));
    bool okFmt = false;
    if (LittleFS.exists(df)) {
      File dfh = LittleFS.open(df, "r");
      if (dfh) {
        char m2[4];
        okFmt = (dfh.read((uint8_t *)m2, 4) == 4 && m2[0] == 'R' && m2[1] == 'A' && m2[2] == 'W' && m2[3] == '4');
        dfh.close();
      }
    }
    raws[i].used = (ts >= 40 && okFmt);
    if (raws[i].used) rawCount = i + 1;
  }
  f.close();
  Serial.print("[存储] 已读取整段录制 ");
  Serial.print(rawCount);
  Serial.println(" 段");
}

#define REC_GPIO_IN (*(volatile uint32_t *)0x60000318UL)

void IRAM_ATTR recEdgeISR() {
  uint32_t now = micros();
  uint32_t d = now - recLastUs;
  recLastUs = now;
  bool low = (((REC_GPIO_IN >> IR_RECV_PIN) & 1u) == 0);
  if (!recArmed) { if (low) recArmed = true; return; }
  if (d < 100) return;
  uint8_t nh = (uint8_t)((recHead + 1) & (REC_QN - 1));
  if (nh == recTail) { recDrop++; return; }
  recQ[recHead] = d;
  recHead = nh;
}

void recFlush() {
  if (recBufN > 0 && rawFile) rawFile.write((const uint8_t *)recBuf, recBufN * 4);
  recBufN = 0;
  recLastFlushMs = millis();
}

void rawWriteHeader() {
  if (!rawFile) return;
  uint8_t hdr[RAW_HDR_LEN];
  memset(hdr, 0, sizeof(hdr));
  memcpy(hdr, "RAW4", 4);
  memcpy(hdr + 4, &rawTotalSeg, 4);
  memcpy(hdr + 8, &rawDurSec, 2);
  rawFile.seek(0, SeekSet);
  rawFile.write(hdr, sizeof(hdr));
}

void stopLearn();

void rawStart(uint16_t sec) {
  if (rawState == 1) return;
  if (learning) stopLearn();
  if (sec < 5) sec = 5;
  if (sec > RAW_MAX_SEC) sec = RAW_MAX_SEC;
  rawDurSec = sec;
  rawTotalSeg = 0; recBufN = 0;
  recHead = recTail = 0;
  recArmed = false; recDrop = 0;

  if (LittleFS.exists(RAW_TMP_FILE)) LittleFS.remove(RAW_TMP_FILE);
  rawFile = LittleFS.open(RAW_TMP_FILE, "w");
  if (!rawFile) { Serial.println("[RAW] 临时文件打不开"); logEv("整段录制失败 存储打不开"); return; }
  rawWriteHeader();

  irrecv.disableIRIn();
  recLastUs = micros();
  attachInterrupt(IR_RECV_PIN, recEdgeISR, CHANGE);
  recIsrOn = true;

  rawState = 1;
  rawEndMs = millis() + (uint32_t)sec * 1000UL;
  rawLastEdgeMs = millis();
  recLastFlushMs = millis();
  Serial.print("[RAW] 开始整段录制，窗口 ");
  Serial.print(sec);
  Serial.println(" 秒，请按遥控器");
  logEv("开始整段录制 窗口" + String(sec) + "秒");
  String s = "raw=1;seg=0;tm=" + String(sec);
  mqttPublish(tProg, s, false);
}

void rawStop() {
  if (rawState != 1) return;
  if (recIsrOn) { detachInterrupt(IR_RECV_PIN); recIsrOn = false; }
  recFlush();
  if (rawFile) { rawWriteHeader(); rawFile.close(); }
  rawState = (rawTotalSeg >= 40) ? 2 : 0;
  Serial.print("[RAW] 录制结束，共 ");
  Serial.print(rawTotalSeg);
  Serial.print(" 段，丢了 ");
  Serial.print(recDrop);
  Serial.println(" 段");
  if (rawState == 2) logEv("整段录制完成 " + String(rawTotalSeg) + "段");
  else logEv("整段录制没收到信号");
  String s = "raw=" + String(rawState == 2 ? 2 : 0) + ";seg=" + String(rawTotalSeg);
  mqttPublish(tProg, s, false);
}

void rawLoop() {
  if (rawState != 1) return;
  while (recTail != recHead) {
    uint32_t us = recQ[recTail];
    recTail = (uint8_t)((recTail + 1) & (REC_QN - 1));
    if (rawTotalSeg >= RAW_MAX_SEG) { logEv("整段录制装满上限 自动结束"); rawStop(); return; }
    recBuf[recBufN++] = us;
    rawTotalSeg++;
    rawLastEdgeMs = millis();
    if (us > REC_GAP_FLUSH_US) recFlush();
    else if (recBufN >= REC_WBATCH) recFlush();
  }
  if (recBufN > 0 && (millis() - recLastFlushMs) > 300) recFlush();
  if (millis() >= rawEndMs) { rawStop(); return; }
  if (rawTotalSeg >= 40 && (millis() - rawLastEdgeMs) > RAW_IDLE_MS) { logEv("松手了 自动结束整段录制"); rawStop(); }
}

bool playRawScene(uint8_t i) {
  if (i >= rawCount || !raws[i].used) return false;
  char df[16];
  rawDataName(i, df, sizeof(df));
  File f = LittleFS.open(df, "r");
  if (!f) return false;
  uint8_t hdr[RAW_HDR_LEN];
  if (f.read(hdr, sizeof(hdr)) != (int)sizeof(hdr)) { f.close(); return false; }
  uint32_t n = 0;
  memcpy(&n, hdr + 4, 4);
  if (n == 0) { f.close(); return false; }

  uint32_t *buf = (uint32_t *)malloc(PLAY_BUF_SEG * 4);
  if (!buf) { f.close(); return false; }

  irsend.enableIROut(IR_FREQ);
  uint32_t sent = 0;
  while (sent < n) {
    uint16_t want = (n - sent > PLAY_BUF_SEG) ? (uint16_t)PLAY_BUF_SEG : (uint16_t)(n - sent);
    size_t got = f.read((uint8_t *)buf, (size_t)want * 4) / 4;
    if (got == 0) break;
    for (uint16_t k = 0; k < got; k++) {
      uint32_t us = buf[k];
      if (((sent + k) & 1) == 0) irsend.mark((uint16_t)(us > 65535UL ? 65535UL : us));
      else                        irsend.space(us);
    }
    sent += got;
  }
  irsend.space(0);
  free(buf);
  f.close();
  return true;
}

const char *greeModeName(uint8_t m) {
  switch (m) {
    case GREE_COOL: return "制冷";
    case GREE_HEAT: return "制热";
    case GREE_DRY:  return "除湿";
    case GREE_FAN:  return "送风";
    default:        return "自动";
  }
}

void greeBuild(uint8_t mode, bool power, uint8_t tempC, uint8_t fan, uint8_t *b) {
  if (tempC < 16) tempC = 16;
  if (tempC > 30) tempC = 30;
  b[0] = (uint8_t)((mode & 0x07) | (power ? 0x08 : 0x00) | ((fan & 0x03) << 4) | 0x40);
  b[1] = (uint8_t)((tempC - 16) & 0x0F);
  b[2] = 0x30; b[3] = 0x50; b[4] = 0x11; b[5] = 0x20; b[6] = 0x00;
  uint8_t sum = 0x0A;
  for (uint8_t i = 0; i < 4; i++) sum += b[i] & 0x0F;
  for (uint8_t i = 4; i < 7; i++) sum += b[i] >> 4;
  b[7] = (uint8_t)((sum & 0x0F) << 4);
}

void greeSendBytes(const uint8_t *b, uint8_t n) {
  for (uint8_t i = 0; i < n; i++)
    for (uint8_t k = 0; k < 8; k++) {
      irsend.mark(620);
      irsend.space(((b[i] >> k) & 1) ? 1600 : 540);
    }
}

void greeSend(uint8_t mode, bool power, uint8_t tempC, uint8_t fan) {
  uint8_t b[8];
  greeBuild(mode, power, tempC, fan, b);
  irsend.enableIROut(IR_FREQ);
  for (uint8_t pass = 0; pass < 2; pass++) {
    irsend.mark(9000); irsend.space(4500);
    greeSendBytes(b, 4);
    irsend.mark(620); irsend.space(540);
    irsend.mark(620); irsend.space(1600);
    irsend.mark(620); irsend.space(540);
    irsend.mark(620); irsend.space(19980);
    greeSendBytes(b + 4, 4);
    irsend.mark(620); irsend.space(pass == 0 ? 39960 : 19980);
  }
  irsend.space(0);
}

void greeRun(uint8_t mode, uint8_t tempC, uint8_t fan, bool power) {
  greeSend(mode, power, tempC, fan);
  Serial.print("[格力] ");
  if (power) {
    Serial.print(greeModeName(mode)); Serial.print(" ");
    Serial.print(tempC); Serial.println("度");
  } else Serial.println("关机");
}

void sendRawCode(const uint16_t *buf, uint16_t len, uint8_t times) {
  for (uint8_t rep = 0; rep < times; rep++) {
    irsend.sendRaw(buf, len, IR_FREQ);
    if (rep + 1 < times) delay(600);
  }
}

bool execKindArg(uint8_t k, uint8_t g) {
  if (learning) { learning = false; learnState = 0; irrecv.disableIRIn(); }
  if (rawState == 1) { irrecv.disableIRIn(); rawState = 0; logEv("整段录制被发射打断"); }
  if (k == 0) {
    bool power = (g & 0x80) != 0;
    uint8_t mode = (g >> 4) & 0x07;
    uint8_t temp = 16 + (g & 0x0F);
    greeRun(mode, temp, 0, power);
    return true;
  }
  if (k == 1) {
    if (g < customCount && cmds[g].segCount >= 8) { sendRawCode(cmds[g].segs, cmds[g].segCount, 1); return true; }
    return false;
  }
  if (k == 2) return playRawScene(g);
  return false;
}

String kindArgName(uint8_t k, uint8_t g) {
  if (k == 0) {
    if (!(g & 0x80)) return "关空调";
    char b[32];
    snprintf(b, sizeof(b), "%s%u度", greeModeName((g >> 4) & 7), (unsigned)(16 + (g & 0x0F)));
    return String(b);
  }
  if (k == 1) {
    if (g < customCount && cmds[g].used) return cmds[g].name;
    return "指令" + String(g + 1);
  }
  if (g < rawCount && raws[g].used) return raws[g].name;
  return "整段" + String(g + 1);
}

void startLearn() {
  if (rawState == 1) rawStop();
  pending.segCount = 0;
  learnStartMs = millis();
  learnState = 1;
  learning = true;
  irrecv.enableIRIn();
  Serial.println("[学习] 等待红外信号，请对着 D2 接收头按遥控器");
}

void stopLearn() {
  learning = false;
  learnState = 0;
  irrecv.disableIRIn();
}

void learnLoop() {
  if (!learning || learnState != 1) return;
  if (irrecv.decode(&results)) {
    uint16_t rawLen = results.rawlen;
    bool bad = results.overflow || rawLen <= 1;
    if (!bad) {
      uint16_t cnt = 0;
      for (uint16_t i = 1; i < rawLen && cnt < MAX_SEG; i++) {
        uint32_t us = (uint32_t)results.rawbuf[i] * 2UL;
        pending.segs[cnt++] = (uint16_t)(us > 65535UL ? 65535 : us);
      }
      pending.segCount = cnt;
      if (cnt >= 40 && cnt < MAX_SEG) {
        learnState = 2;
        learning = false;
        irrecv.disableIRIn();
        Serial.print("[学习] 捕获成功，段数=");
        Serial.println(cnt);
        logEv("学习捕获 " + String(cnt) + "段");
        String s = "st=2;n=" + String(cnt);
        mqttPublish(tLearn, s, false);
        return;
      }
      if (cnt >= MAX_SEG) Serial.println("[学习] 段数到上限，按一下就好");
      else { Serial.print("[学习] 只抓到 "); Serial.print(cnt); Serial.println(" 段，残帧，请重按"); }
    } else Serial.println("[学习] 缓冲溢出，按一下就好");
    irrecv.resume();
  }
  if (millis() - learnStartMs > 60000UL) {
    stopLearn();
    Serial.println("[学习] 等待超时");
    logEv("学习超时没收到信号");
    mqttPublish(tLearn, "st=0;msg=超时", false);
  }
}

String topicPri;

void buildTopics() {
  char id[12];
  snprintf(id, sizeof(id), "%06X", ESP.getChipId());
  topicPri = String("esp8266_2/") + id;
  snprintf(tCmd,   sizeof(tCmd),   "%s/cmd",   topicPri.c_str());
  snprintf(tState, sizeof(tState), "%s/state", topicPri.c_str());
  snprintf(tAck,   sizeof(tAck),   "%s/ack",   topicPri.c_str());
  snprintf(tList,  sizeof(tList),  "%s/list",  topicPri.c_str());
  snprintf(tLog,   sizeof(tLog),   "%s/log",   topicPri.c_str());
  snprintf(tLearn, sizeof(tLearn), "%s/learn", topicPri.c_str());
  snprintf(tProg,  sizeof(tProg),  "%s/prog",  topicPri.c_str());
}

bool mqttPublish(const char *topic, const String &payload, bool retain) {
  if (!mqtt.connected()) return false;
  if (payload.length() + 4 >= MQTT_BUF) return false;
  return mqtt.publish(topic, payload.c_str(), retain);
}

void pubState() {
  char tm[10], bt[10];
  hhmmss(nowLocal(), tm, sizeof(tm));
  hhmmss(bootLocal(), bt, sizeof(bt));
  uint32_t usedKeys = 0;
  for (uint8_t i = 0; i < rawCount; i++) usedKeys += raws[i].totalSeg / RAW_SEG_PER_KEY;
  uint16_t maxKeys = (uint32_t)(RAW_COUNT * RAW_MAX_SEG) / RAW_SEG_PER_KEY;

  String s;
  s.reserve(360);
  s  = "online=1";
  s += ";tm=" + String(tm);
  s += ";bt=" + String(bt);
  s += ";up=" + String(millis() / 1000);
  s += ";ssid=" + WiFi.SSID();
  s += ";ip=" + WiFi.localIP().toString();
  s += ";rssi=" + String(WiFi.RSSI());
  s += ";ap=" + String(apOn ? 1 : 0);
  s += ";term=" + String(WiFi.softAPgetStationNum());
  s += ";ac=" + String(acOn) + "," + String(acMode) + "," + String(acTemp) + "," + String(acFan);
  s += ";cmd=" + String(customCount) + "/" + String(MAX_CMD);
  s += ";raw=" + String(rawCount) + "/" + String(RAW_COUNT);
  s += ";key=" + String(usedKeys) + "/" + String(maxKeys);
  s += ";lr=" + String(learnState);
  s += ";rc=" + String(rawState);
  s += ";tp=" + topicPri;
  s += ";pk=" + String(pairCode);
  s += ";host=" + String(mqttHost);
  mqttPublish(tState, s, true);
}

void pubList() {
  String s;
  s.reserve(900);
  s  = "cmd=" + String(customCount);
  for (uint8_t i = 0; i < customCount; i++) {
    s += ";c" + String(i) + "=" + String(cmds[i].name) + "|" + String(cmds[i].segCount);
  }
  s += ";raw=" + String(rawCount);
  for (uint8_t i = 0; i < rawCount; i++) {
    s += ";r" + String(i) + "=" + String(raws[i].name) + "|" + String(raws[i].durSec) + "|" + String(raws[i].totalSeg);
  }
  s += ";tim=" + String(SLOT_COUNT);
  for (uint8_t i = 0; i < SLOT_COUNT; i++) {
    s += ";t" + String(i) + "=" + String(slots[i].enable) + "|" + String(slots[i].hour) + "|" +
         String(slots[i].minute) + "|" + String(slots[i].kind) + "|" + String(slots[i].arg) + "|" +
         kindArgName(slots[i].kind, slots[i].arg);
  }
  s += ";ac=" + String(acOn) + "," + String(acMode) + "," + String(acTemp) + "," + String(acFan);
  mqttPublish(tList, s, true);
}

void pubLogList() {
  String s;
  s.reserve(700);
  s = "n=" + String(LOG_N);
  for (uint8_t k = 0; k < LOG_N; k++) {
    uint8_t idx = (uint8_t)((logHead + LOG_N - 1 - k) % LOG_N);
    if (!logs[idx].used) continue;
    s += ";l" + String(k) + "=" + String(logs[idx].hhmm) + " " + String(logs[idx].msg);
  }
  mqttPublish(tLog, s, false);
}

void ackOk(const String &msg) { mqttPublish(tAck, "ok=1;msg=" + msg, false); }
void ackErr(const String &msg) { mqttPublish(tAck, "ok=0;msg=" + msg, false); }

String argOf(const String &s, const char *key, const String &def = String()) {
  size_t klen = strlen(key);
  size_t start = 0;
  while (start <= s.length()) {
    int end = s.indexOf(';', start);
    if (end < 0) end = (int)s.length();
    int eq = s.indexOf('=', start);
    if (eq > (int)start && eq < end) {
      if ((size_t)(eq - start) == klen && s.substring(start, eq) == String(key)) return s.substring(eq + 1, end);
    }
    start = (size_t)end + 1;
  }
  return def;
}

void handleCommand(const String &p) {
  String k = argOf(p, "k");
  if (k != String(pairCode)) {
    ackErr("配对码不对");
    logEv("拒绝一条口令错误的指令");
    return;
  }
  String a = argOf(p, "a");

  if (a == "ac") {
    uint8_t on = argOf(p, "on", "1").toInt() ? 1 : 0;
    uint8_t m  = constrain(argOf(p, "m", "1").toInt(), 0, 4);
    uint8_t t  = constrain(argOf(p, "t", "26").toInt(), 16, 30);
    uint8_t f  = constrain(argOf(p, "f", "0").toInt(), 0, 3);
    if (learning) stopLearn();
    acOn = on; acMode = m; acTemp = t; acFan = f;
    greeRun(m, t, f, on);
    if (on) {
      char b[40];
      snprintf(b, sizeof(b), "已开机 %s%u度 风速%u", greeModeName(m), (unsigned)t, (unsigned)f);
      ackOk(String(b));
      logEv(String(b));
    } else {
      ackOk("已关机");
      logEv("手动关空调");
    }
    pubState();
    return;
  }

  if (a == "learn") {
    startLearn();
    mqttPublish(tLearn, "st=1", false);
    ackOk("请对着接收头按遥控器");
    logEv("进入红外学习");
    pubState();
    return;
  }
  if (a == "learnsave") {
    if (learnState != 2) { ackErr("还没抓到信号"); return; }
    if (customCount >= MAX_CMD) { ackErr("学习指令已满8条"); return; }
    String nm = safeName(argOf(p, "n"), 45);
    if (!nm.length()) nm = "指令" + String(customCount + 1);
    CustomCmd &c = cmds[customCount];
    c.used = true;
    c.segCount = pending.segCount;
    memcpy(c.segs, pending.segs, pending.segCount * 2);
    memset(c.name, 0, sizeof(c.name));
    memcpy(c.name, nm.c_str(), nm.length());
    customCount++;
    saveCmds();
    learnState = 0;
    pending.segCount = 0;
    ackOk("已保存 " + nm);
    logEv("学习保存 " + nm);
    pubList(); pubState();
    return;
  }
  if (a == "learncancel") {
    stopLearn();
    pending.segCount = 0;
    mqttPublish(tLearn, "st=0;msg=已取消", false);
    ackOk("已取消");
    pubState();
    return;
  }

  if (a == "rawstart") {
    uint16_t sec = (uint16_t)constrain(argOf(p, "sec", "60").toInt(), 5, RAW_MAX_SEC);
    rawStart(sec);
    ackOk("开始录制 " + String(sec) + "秒");
    pubState();
    return;
  }
  if (a == "rawstop") { rawStop(); ackOk("录制已停止"); pubState(); return; }
  if (a == "rawsave") {
    if (rawState != 2) { ackErr("没有待保存的录制"); return; }
    if (rawCount >= RAW_COUNT) { ackErr("整段录制已满6段"); return; }
    String nm = safeName(argOf(p, "n"), 29);
    if (!nm.length()) nm = "整段" + String(rawCount + 1);
    char df[16];
    rawDataName(rawCount, df, sizeof(df));
    if (LittleFS.exists(df)) LittleFS.remove(df);
    LittleFS.rename(RAW_TMP_FILE, df);
    raws[rawCount].used = true;
    raws[rawCount].durSec = rawDurSec;
    raws[rawCount].totalSeg = rawTotalSeg;
    memset(raws[rawCount].name, 0, sizeof(raws[rawCount].name));
    memcpy(raws[rawCount].name, nm.c_str(), nm.length());
    rawCount++;
    rawState = 0;
    saveRawIdx();
    ackOk("已保存 " + nm);
    logEv("整段录制保存 " + nm);
    pubList(); pubState();
    return;
  }
  if (a == "rawcancel") {
    if (rawState == 1) rawStop();
    if (LittleFS.exists(RAW_TMP_FILE)) LittleFS.remove(RAW_TMP_FILE);
    rawState = 0;
    ackOk("已丢弃");
    pubState();
    return;
  }
  if (a == "rawplay") {
    int i = argOf(p, "i", "-1").toInt();
    if (i < 0 || i >= rawCount) { ackErr("序号不对"); return; }
    if (learning) stopLearn();
    if (rawState == 1) rawStop();
    ackOk("正在重放");
    logEv("重放整段 " + String(raws[i].name));
    playRawScene((uint8_t)i);
    return;
  }
  if (a == "rawdel") {
    int i = argOf(p, "i", "-1").toInt();
    if (i < 0 || i >= rawCount) { ackErr("序号不对"); return; }
    char df[16], nf[16];
    for (uint8_t k2 = i; k2 + 1 < rawCount; k2++) {
      raws[k2] = raws[k2 + 1];
      rawDataName(k2, df, sizeof(df));
      rawDataName(k2 + 1, nf, sizeof(nf));
      if (LittleFS.exists(df)) LittleFS.remove(df);
      if (LittleFS.exists(nf)) LittleFS.rename(nf, df);
    }
    rawDataName(rawCount - 1, df, sizeof(df));
    if (LittleFS.exists(df)) LittleFS.remove(df);
    rawCount--;
    memset(&raws[rawCount], 0, sizeof(RawScene));
    saveRawIdx();
    ackOk("已删除");
    logEv("删除整段 第" + String(i + 1) + "段");
    pubList(); pubState();
    return;
  }
  if (a == "rawren") {
    int i = argOf(p, "i", "-1").toInt();
    if (i < 0 || i >= rawCount) { ackErr("序号不对"); return; }
    String nm = safeName(argOf(p, "n"), 29);
    if (!nm.length()) { ackErr("名字是空的"); return; }
    memset(raws[i].name, 0, sizeof(raws[i].name));
    memcpy(raws[i].name, nm.c_str(), nm.length());
    saveRawIdx();
    ackOk("已改名");
    pubList();
    return;
  }

  if (a == "cmdplay") {
    int i = argOf(p, "i", "-1").toInt();
    if (i < 0 || i >= customCount) { ackErr("序号不对"); return; }
    if (learning) stopLearn();
    ackOk("已发射 " + String(cmds[i].name));
    logEv("发射 " + String(cmds[i].name));
    sendRawCode(cmds[i].segs, cmds[i].segCount, 1);
    return;
  }
  if (a == "cmddel") {
    int i = argOf(p, "i", "-1").toInt();
    if (i < 0 || i >= customCount) { ackErr("序号不对"); return; }
    for (uint8_t k2 = i; k2 + 1 < customCount; k2++) cmds[k2] = cmds[k2 + 1];
    customCount--;
    memset(&cmds[customCount], 0, sizeof(CustomCmd));
    saveCmds();
    ackOk("已删除");
    logEv("删除学习指令 第" + String(i + 1) + "条");
    pubList(); pubState();
    return;
  }
  if (a == "cmdren") {
    int i = argOf(p, "i", "-1").toInt();
    if (i < 0 || i >= customCount) { ackErr("序号不对"); return; }
    String nm = safeName(argOf(p, "n"), 45);
    if (!nm.length()) { ackErr("名字是空的"); return; }
    memset(cmds[i].name, 0, sizeof(cmds[i].name));
    memcpy(cmds[i].name, nm.c_str(), nm.length());
    saveCmds();
    ackOk("已改名");
    pubList();
    return;
  }

  if (a == "timer") {
    int i = argOf(p, "i", "-1").toInt();
    if (i < 0 || i >= SLOT_COUNT) { ackErr("定时序号不对"); return; }
    slots[i].enable = argOf(p, "en", "0").toInt() ? 1 : 0;
    slots[i].hour = (uint8_t)constrain(argOf(p, "h", "0").toInt(), 0, 23);
    slots[i].minute = (uint8_t)constrain(argOf(p, "mi", "0").toInt(), 0, 59);
    uint8_t kind = (uint8_t)constrain(argOf(p, "kind", "0").toInt(), 0, 2);
    if (kind == 0) {
      uint8_t on = argOf(p, "on", "1").toInt() ? 1 : 0;
      slots[i].kind = 0;
      if (on) {
        uint8_t m = (uint8_t)constrain(argOf(p, "m", "1").toInt(), 0, 4);
        uint8_t t = (uint8_t)constrain(argOf(p, "t", "26").toInt(), 16, 30);
        slots[i].arg = AC_ARG_ON(m, t);
      } else {
        slots[i].arg = AC_ARG_OFF;
      }
    } else {
      slots[i].kind = kind;
      slots[i].arg = (uint8_t)argOf(p, "idx", "0").toInt();
    }
    firedDay[i] = 0;
    saveSlots();
    char b[48];
    snprintf(b, sizeof(b), "第%u条 %02u:%02u %s", (unsigned)(i + 1), (unsigned)slots[i].hour, (unsigned)slots[i].minute,
             slots[i].enable ? "已启用" : "已关闭");
    ackOk(String(b));
    logEv(String(b) + " " + kindArgName(slots[i].kind, slots[i].arg));
    pubList();
    return;
  }

  if (a == "settime") {
    uint32_t ts = strtoul(argOf(p, "ts", "0").c_str(), NULL, 10);
    if (ts < 1700000000UL) { ackErr("时间不对"); return; }
    setTimeLocal(ts);
    ackOk("对时完成");
    logEv("电脑下发对时");
    pubState();
    return;
  }
  if (a == "apoff") { stopAP(); ackOk("热点已关 按RESET可再开"); logEv("关闭热点省电"); pubState(); return; }
  if (a == "apon")  { startAP(); apHoldAt = 0; ackOk("热点已开"); logEv("打开热点"); pubState(); return; }
  if (a == "status") { pubState(); pubList(); ackOk("已刷新"); return; }
  if (a == "log") { pubLogList(); ackOk("日志已发"); return; }
  if (a == "reboot") { ackOk("设备重启中"); delay(300); ESP.restart(); return; }

  ackErr("不认识的指令");
}

void mqttCallback(char *topic, byte *payload, unsigned int len) {
  String s;
  s.reserve(len + 1);
  for (unsigned int i = 0; i < len; i++) s += (char)payload[i];
  handleCommand(s);
}

void mqttConnect() {
  char cid[32];
  snprintf(cid, sizeof(cid), "esp8266_2_%06X", ESP.getChipId());
  Serial.print("[MQTT] 连接 ");
  Serial.print(mqttHost);
  Serial.print(" ... ");
  bool ok = mqtt.connect(cid, NULL, NULL, tState, 1, true, "online=0");
  if (ok) {
    Serial.println("成功");
    mqtt.subscribe(tCmd, 1);
    logEv("已连上服务器");
    pubState();
    pubList();
  } else {
    Serial.print("失败 rc=");
    Serial.print(mqtt.state());
    Serial.print("  WIFI=");
    Serial.print(WiFi.status());
    Serial.print(" 内存=");
    Serial.println(ESP.getFreeHeap());
    mqttRetryGap = (mqtt.state() == 4 || mqtt.state() == 5) ? 60000UL : 15000UL;
  }
}

void scanBegin() {
  if (scanning) return;
  scanning = true;
  scanTry++;
  if (WiFi.status() != WL_CONNECTED && WiFi.getMode() != WIFI_AP_STA) WiFi.mode(WIFI_AP_STA);
  WiFi.scanDelete();
  WiFi.scanNetworks(true, false);
  Serial.println("开始后台扫描附近WIFI...");
}

void scanCollect(int n) {
  netCount = 0;
  for (int i = 0; i < n; i++) {
    String s = WiFi.SSID(i);
    if (s.length() == 0) continue;
    int32_t r = WiFi.RSSI(i);
    bool open = (WiFi.encryptionType(i) == ENC_TYPE_NONE);
    int8_t dup = -1;
    for (uint8_t k = 0; k < netCount; k++) if (netName[k] == s) { dup = k; break; }
    if (dup >= 0) { if (r > netRssi[dup]) { netRssi[dup] = r; netOpen[dup] = open; } continue; }
    if (netCount >= NET_MAX) continue;
    netName[netCount] = s;
    netRssi[netCount] = r;
    netOpen[netCount] = open;
    netCount++;
  }
  WiFi.scanDelete();
  for (uint8_t a = 1; a < netCount; a++) {
    String tn = netName[a]; int32_t tr = netRssi[a]; bool to = netOpen[a];
    int8_t b = a - 1;
    while (b >= 0 && netRssi[b] < tr) {
      netName[b + 1] = netName[b]; netRssi[b + 1] = netRssi[b]; netOpen[b + 1] = netOpen[b]; b--;
    }
    netName[b + 1] = tn; netRssi[b + 1] = tr; netOpen[b + 1] = to;
  }
  Serial.print("扫描完成，找到WIFI ");
  Serial.print(netCount);
  Serial.println(" 个");
}

void scanLoop() {
  static uint32_t retryAt = 0;
  if (!scanning) {
    if (retryAt && millis() > retryAt) {
      retryAt = 0;
      if (netCount == 0 && scanTry < 3) scanBegin();
    }
    return;
  }
  int n = WiFi.scanComplete();
  if (n == WIFI_SCAN_RUNNING) return;
  if (n < 0) {
    scanning = false;
    if (scanTry < 3) retryAt = millis() + 4000UL;
    else { scanTry = 0; if (WiFi.status() != WL_CONNECTED && connState != 1) WiFi.mode(WIFI_AP); }
    Serial.println("扫描失败");
    return;
  }
  scanCollect(n);
  scanning = false;
  scanTry = 0;
  if (WiFi.status() != WL_CONNECTED && connState != 1) {
    if (cfgSsid.length() && WiFi.softAPgetStationNum() == 0) {
      WiFi.mode(WIFI_AP_STA);
      WiFi.begin(cfgSsid.c_str(), cfgPass.c_str());
      lastWifiTry = millis();
      nextStaTry  = millis() + 30000UL;
    } else {

      WiFi.mode(WIFI_AP);
    }
  }
}

void startAP() {
  WiFi.mode((WiFi.status() == WL_CONNECTED) ? WIFI_AP_STA : WIFI_AP);
  bool ok = WiFi.softAP(AP_SSID, AP_PASS, AP_CHAN, 0, AP_MAX);
  apOn = ok;
  if (!apOn) Serial.println("[警告] 热点启动失败");
  dns.start(53, "*", IPAddress(192, 168, 4, 1));
  Serial.print("热点已开启：");
  Serial.print(AP_SSID);
  Serial.print("  密码：");
  Serial.println(AP_PASS);
  Serial.println("手机连上后打开 http://192.168.4.1");
}

void stopAP() {
  dns.stop();
  WiFi.softAPdisconnect(true);
  apOn = false;
}

const char page[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP8266 空调控制器</title>
<link rel="icon" href="data:,">
<style>
*{box-sizing:border-box}
body{margin:0;padding:12px;background:#eef3f9;color:#222;font-family:"Microsoft YaHei",Arial,sans-serif;-webkit-text-size-adjust:100%}
.card{max-width:470px;margin:0 auto;padding:16px;background:#fff;border-radius:12px;box-shadow:0 2px 8px rgba(0,0,0,.08)}
h1{font-size:19px;margin:0 0 10px}
.box{background:#f6f9ff;border:1px solid #dce8fb;border-radius:8px;padding:10px;font-size:13px;line-height:2;margin-bottom:14px;word-break:break-all}
.box b{color:#1a5fd0}
.lab{display:block;font-size:14px;font-weight:bold;margin:0 0 6px}
select,input{width:100%;padding:10px;font-size:15px;border:1px solid #cfd8e3;border-radius:8px;background:#fff;font-family:inherit}
select:focus,input:focus{outline:none;border-color:#2e7dff}
.f{margin:0 0 14px}
.row{display:flex;align-items:center;gap:8px;margin-top:8px}
.mini{font-size:13px;padding:6px 12px;border:0;border-radius:6px;background:#eaf3ff;color:#2e7dff;font-family:inherit}
.btn{width:100%;padding:12px;font-size:16px;color:#fff;background:#2e7dff;border:0;border-radius:8px;font-family:inherit}
.btn:disabled{background:#9dbdf0}
.msg{font-size:13px;margin-top:10px;min-height:18px;color:#666}
.err{color:#c0392b}.ok{color:#188038}
hr{border:0;border-top:1px dashed #dfe8f5;margin:16px 0}
</style>
</head>
<body>
<div class="card">
<h1>ESP8266 空调控制器</h1>

<div class="box">
主题ID：<b id="tp">-</b><br>
配对码：<b id="pk">-</b><br>
服务器：<span id="hs">-</span><br>
状态：<span id="onl">读取中…</span>
</div>

<div class="f">
<label class="lab" for="ssid">选择SSID（WIFI名）</label>
<select id="ssid"><option value="">读取中…</option></select>
<div class="row"><button class="mini" id="rb" onclick="doScan(1)">重新扫描</button><span style="font-size:12px;color:#888" id="tip"></span></div>
</div>

<div class="f">
<label class="lab" for="pw">输入密码</label>
<input id="pw" type="password" placeholder="路由器WIFI密码（开放网络留空）" autocomplete="off">
</div>

<button class="btn" id="cb" onclick="doConn()">连接</button>
<div class="msg" id="msg"></div>

<hr>
<div class="f">
<label class="lab" for="hs2">服务器地址（不懂就别改）</label>
<input id="hs2" placeholder="broker.emqx.io">
</div>
<button class="mini" onclick="doHost()">保存服务器地址</button>
</div>

<script>
var S=document.getElementById('ssid'),M=document.getElementById('msg'),T=document.getElementById('tip');
var busy=0;
function say(t,c){M.textContent=t;M.className='msg'+(c?' '+c:'');}
function fill(list){
  S.innerHTML='';
  if(!list||!list.length){S.innerHTML='<option value="">没扫到WIFI，点重新扫描</option>';T.textContent='';return;}
  for(var i=0;i<list.length;i++){
    var o=document.createElement('option');
    o.value=list[i].s;
    o.textContent=(list[i].s||'隐藏网络')+'　'+list[i].r+' dBm'+(list[i].e?'　🔒':'　开放');
    S.appendChild(o);
  }
  T.textContent='共 '+list.length+' 个';
}
function doScan(r){
  var b=document.getElementById('rb');b.disabled=true;T.textContent='扫描中…';
  fetch('/scan'+(r?'?r=1':'')).then(function(x){return x.json();}).then(function(d){
    if(d.scan===1){setTimeout(function(){doScan(0);},600);return;}
    fill(d.list);b.disabled=false;
  }).catch(function(){T.textContent='扫描失败';b.disabled=false;});
}
function waitConn(){
  fetch('/st').then(function(x){return x.json();}).then(function(d){
    if(d.cs===1){setTimeout(waitConn,700);return;}
    busy=0;
    var b=document.getElementById('cb');
    if(d.cs===2){say('连接成功，设备地址 '+d.ip,'ok');b.textContent='已连接';}
    else{say('连接失败：密码不对或信号太弱','err');b.disabled=false;b.textContent='连接';}
  }).catch(function(){busy=0;var b=document.getElementById('cb');
    b.disabled=false;b.textContent='连接';say('连接中断，热点可能已关闭','err');});
}
function doConn(){
  var s=S.value,p=document.getElementById('pw').value;
  if(!s){say('请先选择要连接的WIFI','err');return;}
  var b=document.getElementById('cb');b.disabled=true;b.textContent='正在连接…';
  say('正在连接 '+s+'，最长约 15 秒…');
  busy=1;
  fetch('/connect',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},
    body:'ssid='+encodeURIComponent(s)+'&pass='+encodeURIComponent(p)})
    .then(function(x){return x.json();}).then(function(d){
      if(d.ok===2){waitConn();}
      else{busy=0;say(d.msg||'连接失败','err');b.disabled=false;b.textContent='连接';}
    }).catch(function(){busy=0;say('请求失败，再点一次','err');b.disabled=false;b.textContent='连接';});
}
function doHost(){
  var h=document.getElementById('hs2').value.trim();
  if(!h){say('服务器地址不能空','err');return;}
  fetch('/sethost',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},
    body:'h='+encodeURIComponent(h)}).then(function(x){return x.text();})
    .then(function(t){say(t==='OK'?'服务器地址已保存，设备正在重连':'保存失败',t==='OK'?'ok':'err');});
}
function stat(){
  if(busy)return;
  fetch('/st').then(function(x){return x.json();}).then(function(d){
    document.getElementById('tp').textContent=d.tp;
    document.getElementById('pk').textContent=d.pk;
    document.getElementById('hs').textContent=d.host;
    document.getElementById('onl').textContent=d.mqtt?('服务器在线'+(d.ip?('　本机 '+d.ip):'')):'服务器未连上（等网络）';
    if(!document.getElementById('hs2').value)document.getElementById('hs2').value=d.host;
  }).catch(function(){});
}
setTimeout(function(){doScan(0);},700);stat();setInterval(stat,4000);
</script>
</body>
</html>
)HTML";

void handlePage() { server.send_P(200, "text/html; charset=utf-8", page); }

void handleScan() {
  if (server.hasArg("r")) scanBegin();
  if (scanning) { server.send(200, "application/json; charset=utf-8", "{\"scan\":1}"); return; }
  String out = "{\"scan\":0,\"list\":[";
  out.reserve(80 + netCount * 48);
  for (uint8_t i = 0; i < netCount; i++) {
    if (i) out += ',';
    out += "{\"s\":\"";
    jsonEsc(out, netName[i]);
    out += "\",\"r\":";
    out += String(netRssi[i]);
    out += ",\"e\":";
    out += (netOpen[i] ? '0' : '1');
    out += "}";
  }
  out += "]}";
  server.send(200, "application/json; charset=utf-8", out);
}

void handleConnect() {
  String s = server.arg("ssid");
  String p = server.arg("pass");
  s.trim();
  if (s.length() == 0) { server.send(200, "application/json; charset=utf-8", "{\"ok\":0,\"msg\":\"没选WIFI\"}"); return; }
  if (connState == 1) { server.send(200, "application/json; charset=utf-8", "{\"ok\":2}"); return; }
  connSsid = s;
  connPass = p;
  connState = 1;
  connT0 = millis();
  Serial.print("正在连接路由器：");
  Serial.println(s);
  WiFi.mode(WIFI_AP_STA);
  WiFi.begin(connSsid.c_str(), connPass.c_str());
  server.send(200, "application/json; charset=utf-8", "{\"ok\":2}");
}

void connLoop() {
  if (connState != 1) return;
  if (WiFi.status() == WL_CONNECTED) {
    cfgSsid = connSsid;
    cfgPass = connPass;
    cfgSaveWifi(cfgSsid, cfgPass);
    apHoldAt = millis() + AP_HOLD_MS;
    connState = 2;
    logEv("配网成功 " + cfgSsid);
    Serial.print("已连上路由器，地址 ");
    Serial.println(WiFi.localIP());
    return;
  }
  if (millis() - connT0 > 15000UL) {
    WiFi.disconnect();
    WiFi.mode(WIFI_AP);
    connState = 3;
    connPass = "";
    nextStaTry = millis() + 60000UL;
    Serial.println("连接失败：密码不对或信号太弱");
    logEv("配网失败 " + connSsid);
  }
}

void handleSetHost() {
  String h = server.arg("h");
  h.trim();
  if (h.length() < 3) { server.send(200, "text/plain", "ERR"); return; }
  strncpy(mqttHost, h.c_str(), HOST_LEN);
  mqttHost[HOST_LEN] = 0;
  cfgSaveHost(h);
  mqtt.setServer(mqttHost, MQTT_PORT);
  if (mqtt.connected()) mqtt.disconnect();
  server.send(200, "text/plain", "OK");
  logEv("服务器地址改为 " + h);
}

void handleSt() {
  String out = "{";
  out += "\"tp\":\"" + topicPri + "\",";
  out += "\"pk\":\"" + String(pairCode) + "\",";
  out += "\"host\":\"" + String(mqttHost) + "\",";
  out += "\"mqtt\":" + String(mqtt.connected() ? 1 : 0) + ",";
  out += "\"cs\":" + String(connState) + ",";
  out += "\"ip\":\"" + (WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : String("")) + "\",";
  out += "\"ssid\":\"" + (WiFi.status() == WL_CONNECTED ? WiFi.SSID() : String("")) + "\",";
  out += "\"ap\":" + String(apOn ? 1 : 0);
  out += "}";
  server.send(200, "application/json; charset=utf-8", out);
}

void probeRedirect() {
  if (WiFi.status() == WL_CONNECTED) { server.send(204, "text/plain", ""); return; }
  server.sendHeader("Location", "http://192.168.4.1/", true);
  server.send(302, "text/plain", "");
}
void handleProbe204() { probeRedirect(); }
void handleProbeOk()  { probeRedirect(); }
void handleNotFound() {
  if (server.uri() == "/favicon.ico") { server.send(204, "text/plain", ""); return; }
  server.sendHeader("Location", "http://192.168.4.1/", true);
  server.send(302, "text/plain", "");
}

void checkSchedule() {
  if (!timeOk) return;
  uint32_t t = nowLocal();
  uint32_t day = t / 86400UL;
  for (uint8_t i = 0; i < SLOT_COUNT; i++) {
    if (!slots[i].enable) continue;
    if (firedDay[i] == day) continue;
    uint32_t target = day * 86400UL + (uint32_t)slots[i].hour * 3600UL + (uint32_t)slots[i].minute * 60UL;
    if (t < target) continue;
    if (t - target > CATCH_UP_SEC) continue;
    firedDay[i] = day;
    bool ok = execKindArg(slots[i].kind, slots[i].arg);
    char b[64];
    snprintf(b, sizeof(b), "定时%u %02u:%02u %s%s", (unsigned)(i + 1), (unsigned)slots[i].hour,
             (unsigned)slots[i].minute, ok ? "已执行 " : "动作无效 ", kindArgName(slots[i].kind, slots[i].arg).c_str());
    logEv(String(b));
    ackOk(String(b));
    pubState();
  }
}

void wifiLoop() {
  if (!cfgSsid.length()) return;
  if (WiFi.status() == WL_CONNECTED) {
    if (!wasOnline) {
      wasOnline = true;
      if (!apOn && apHoldAt == 0) {           }
      if (apOn) apHoldAt = millis() + AP_HOLD_MS;
      logEv("已连上路由器 " + WiFi.SSID());
      configTime(8 * 3600, 0, "ntp.aliyun.com", "cn.pool.ntp.org", "ntp.tencent.com");
      lastNtpTry = 0;
      mqtt.setServer(mqttHost, MQTT_PORT);
      lastMqttTry = 0;
    }
    return;
  }
  if (wasOnline) { wasOnline = false; logEv("路由器断开 正在重连"); }

  if (connState == 1) return;
  if (WiFi.softAPgetStationNum() > 0) return;
  if (scanning) return;
  if ((int32_t)(millis() - nextStaTry) < 0) return;
  if (lastWifiTry == 0 || millis() - lastWifiTry > 15000UL) {
    lastWifiTry = millis();
    nextStaTry = millis() + 30000UL;
    WiFi.mode(WIFI_AP_STA);
    WiFi.begin(cfgSsid.c_str(), cfgPass.c_str());
  }
}

void mqttLoop() {
  if (WiFi.status() != WL_CONNECTED) { if (mqtt.connected()) mqtt.disconnect(); return; }
  if (mqtt.connected()) {
    mqtt.loop();
    static uint32_t lastPub = 0;
    if (millis() - lastPub > 20000UL) { lastPub = millis(); pubState(); }
    return;
  }
  if (millis() - lastMqttTry > mqttRetryGap) { lastMqttTry = millis(); mqttConnect(); }
}

void timeLoop() {
  if (timeOk) return;
  if (WiFi.status() != WL_CONNECTED) return;
  if (millis() - lastNtpTry < 3000UL) return;
  lastNtpTry = millis();
  time_t t = time(nullptr);
  if (t > 1700000000) {
    setTimeLocal((uint32_t)t + UTC_OFFSET);
    Serial.print("[对时] 网络时间已同步 ");
    char b[10];
    hhmmss(nowLocal(), b, sizeof(b));
    Serial.println(b);
    logEv("网络对时完成");
    pubState();
  }
}

void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println();
  Serial.println("ESP8266 空调控制器 v10 启动...");

  struct RtcBoot { uint32_t magic; uint32_t cnt; };
  RtcBoot rb;
  ESP.rtcUserMemoryRead(0, (uint32_t *)&rb, sizeof(rb));
  if (rb.magic != 0x5A5A5A5A) { rb.magic = 0x5A5A5A5A; rb.cnt = 0; }
  rb.cnt++;
  ESP.rtcUserMemoryWrite(0, (uint32_t *)&rb, sizeof(rb));
  Serial.print("[启动] 这是第 ");
  Serial.print(rb.cnt);
  Serial.print(" 次运行（断电才归零），可用内存 ");
  Serial.print(ESP.getFreeHeap());
  Serial.println(" 字节");

  system_update_cpu_freq(160);
  WiFi.persistent(false);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.setAutoReconnect(false);
  WiFi.hostname("esp8266");
  WiFi.disconnect(true, true);

  cfgLoad();
  bool freshPair = (strlen(pairCode) != 6);
  if (freshPair) genPair();

  if (!LittleFS.begin()) Serial.println("[警告] 文件系统挂载失败，学习/录制保存不了（Flash 选 4MB）");
  loadCmds();
  loadRaws();
  loadSlots();

  irsend.begin();
  irrecv.disableIRIn();

  buildTopics();
  if (freshPair) cfgSavePair();

  startAP();

  if (cfgSsid.length()) {
    Serial.print("连路由器：");
    Serial.println(cfgSsid);

    nextStaTry = millis() + 8000UL;
    lastWifiTry = 0;
    apHoldAt = millis() + AP_HOLD_MS;
  } else {
    Serial.println("还没配网，热点一直开着等手机连");
    apHoldAt = 0;
  }

  mqtt.setServer(mqttHost, MQTT_PORT);
  mqtt.setCallback(mqttCallback);
  mqtt.setBufferSize(MQTT_BUF);
  mqtt.setKeepAlive(30);
  mqtt.setSocketTimeout(5);

  server.on("/", handlePage);
  server.on("/scan", handleScan);
  server.on("/connect", handleConnect);
  server.on("/sethost", handleSetHost);
  server.on("/st", handleSt);
  server.on("/generate_204", handleProbe204);
  server.on("/gen_204", handleProbe204);
  server.on("/hotspot-detect.html", handleProbeOk);
  server.on("/library/test/success.html", handleProbeOk);
  server.onNotFound(handleNotFound);
  server.begin();

  logEv("设备上电启动");

  Serial.println("--------------------------------");
  Serial.print("主题ID ：");
  Serial.println(topicPri);
  Serial.print("配对码 ：");
  Serial.println(pairCode);
  Serial.print("服务器 ：");
  Serial.println(mqttHost);
  Serial.println("--------------------------------");
}

void loop() {
  dns.processNextRequest();
  server.handleClient();
  scanLoop();
  connLoop();
  wifiLoop();
  mqttLoop();
  timeLoop();
  learnLoop();
  rawLoop();
  checkSchedule();

  if (apOn && apHoldAt && (int32_t)(millis() - apHoldAt) >= 0 && WiFi.status() == WL_CONNECTED) {
    stopAP();
    WiFi.mode(WIFI_STA);
    apHoldAt = 0;
    apOffSince = millis();
    logEv("热点已自动关闭");
    Serial.println("热点已关闭（按 RESET 可重新打开）");
  }

  if (WiFi.status() == WL_CONNECTED) {
    apOffSince = 0;
  } else if (!apOn && apOffSince && millis() - apOffSince > 180000UL) {
    startAP();
    apOffSince = 0;
    logEv("掉线太久 重新开热点等配网");
    Serial.println("掉线太久，热点已重新打开");
  }

  static uint32_t lastProg = 0;
  if (rawState == 1 && millis() - lastProg > 2000UL) {
    lastProg = millis();
    String s = "raw=1;seg=" + String(rawTotalSeg) + ";tm=" + String((rawEndMs > millis()) ? (rawEndMs - millis()) / 1000 : 0);
    mqttPublish(tProg, s, false);
  }

  delay(1);
}
