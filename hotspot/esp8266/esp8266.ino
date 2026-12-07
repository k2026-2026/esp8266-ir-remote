#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <DNSServer.h>
#include <EEPROM.h>
#include <LittleFS.h>
#include <IRremoteESP8266.h>
#include <IRsend.h>
#include <IRrecv.h>
#include <user_interface.h>

#define AP_SSID       "ESP8266"
#define AP_SSID_FILE  "/apssid.bin"
#define AP_SSID_MAX   32
#define AP_PASSWORD   "12312312"
#define AP_PW_FILE    "/appw.bin"
#define AP_PW_MIN     8
#define AP_PW_MAX     63
#define AP_BACK_MS    120000UL
#define IR_SEND_PIN   5
#define IR_RECV_PIN   4
#define IR_FREQ       38
#define UTC_OFFSET_SEC 28800

#define SLOT_COUNT 8
#define CATCH_UP_SEC 600
struct Slot {
  uint8_t kind;
  uint8_t arg;
  uint8_t enable;
  uint8_t hour;
  uint8_t minute;
};
Slot slots[SLOT_COUNT];
#define GREE_AUTO 0
#define GREE_COOL 1
#define GREE_DRY  2
#define GREE_FAN  3
#define GREE_HEAT 4
#define AC_ARG_OFF 0x00
#define AC_ARG_ON(mode, temp) (uint8_t)(0x80 | (((mode) & 7) << 4) | ((uint8_t)((temp) - 16) & 0x0F))
bool playRawScene(uint8_t i);

#define MAX_CMD 8
#define MAX_SEG 600
struct CustomCmd {
  bool     used;
  char     name[48];
  uint16_t segCount;
  uint16_t segs[MAX_SEG];
};
CustomCmd cmds[MAX_CMD];
uint8_t   customCount = 0;
CustomCmd pending;

#define RAW_COUNT      6
#define RAW_MAX_SEG    16000
#define PLAY_BUF_SEG   1200
#define REC_QN         512
#define REC_WBATCH     320
#define REC_GAP_FLUSH_US 10000UL
#define RAW_SEG_PER_KEY 280
#define RAW_TMP_FILE   "/rawtmp.bin"
#define RAW_IDLE_MS    12000
#define RAW_MAX_SEC    120
#define RAW_HDR_LEN    12

struct RawScene {
  bool     used;
  char     name[32];
  uint16_t durSec;
  uint32_t totalSeg;
};
RawScene raws[RAW_COUNT];
uint8_t  rawCount = 0;

File     rawFile;
uint32_t rawTotalSeg = 0;
uint32_t rawPendN = 0;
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

IRsend irsend(IR_SEND_PIN);

IRrecv irrecv(IR_RECV_PIN, 2048, 60);
decode_results results;
ESP8266WebServer server(80);
DNSServer dnsServer;

uint32_t syncEpoch = 0;
uint32_t syncMillis = 0;
uint32_t firedDay[SLOT_COUNT] = {0};
char     lastResult[SLOT_COUNT][40] = {""};
bool     eepromOk = true;

char     apPass[AP_PW_MAX + 1] = AP_PASSWORD;
char     apPassBak[AP_PW_MAX + 1] = AP_PASSWORD;
bool     apPwPending = false;
uint32_t apPwDeadline = 0;

char     apSsid[AP_SSID_MAX + 1] = AP_SSID;
char     apSsidBak[AP_SSID_MAX + 1] = AP_SSID;
bool     apSsidPending = false;
uint32_t apSsidDeadline = 0;

bool     learning = false;
uint8_t  learnState = 0;
uint32_t learnStartMs = 0;

uint32_t nowUtc()   { return syncEpoch + (millis() - syncMillis) / 1000UL; }
uint32_t nowLocal() { return nowUtc() + UTC_OFFSET_SEC; }

uint32_t bootEpoch = 0;
bool     bootKnown = false;

void civilFromDays(int32_t z, int &y, int &mo, int &d) {
  z += 719468;
  int32_t era = (z >= 0 ? z : z - 146096) / 146097;
  uint32_t doe = (uint32_t)(z - era * 146097);
  uint32_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  uint32_t yy  = yoe + (uint32_t)era * 400;
  uint32_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  uint32_t mp  = (5 * doy + 2) / 153;
  uint32_t dd  = doy - (153 * mp + 2) / 5 + 1;
  uint32_t mm  = (mp < 10 ? mp + 3 : mp - 9);
  y  = (int)(yy + (mm <= 2));
  mo = (int)mm;
  d  = (int)dd;
}

void epochToStr(uint32_t ep, char *out, size_t n) {
  uint32_t days = ep / 86400UL;
  uint32_t secs = ep % 86400UL;
  int y, mo, d;
  civilFromDays((int32_t)days, y, mo, d);
  snprintf(out, n, "%04d-%02d-%02d %02u:%02u:%02u", y, mo, d,
           (unsigned)(secs / 3600), (unsigned)((secs / 60) % 60), (unsigned)(secs % 60));
}

void fmtUptime(uint32_t sec, char *out, size_t n) {
  uint32_t dd = sec / 86400UL;
  uint32_t hh = (sec % 86400UL) / 3600UL;
  uint32_t mm = (sec % 3600UL) / 60UL;
  uint32_t ss = sec % 60UL;
  if (dd > 0)      snprintf(out, n, "%lu天%lu小时%lu分", (unsigned long)dd, (unsigned long)hh, (unsigned long)mm);
  else if (hh > 0) snprintf(out, n, "%lu小时%lu分", (unsigned long)hh, (unsigned long)mm);
  else if (mm > 0) snprintf(out, n, "%lu分%lu秒", (unsigned long)mm, (unsigned long)ss);
  else             snprintf(out, n, "%lu秒", (unsigned long)ss);
}

#define LOG_N 16
char    evLog[LOG_N][76];
uint8_t evCount = 0;
uint8_t evNext  = 0;

void logEv(const String &msg) {
  char tbuf[20];
  if (syncEpoch) {
    char ts[24];
    uint32_t t = nowLocal();
    epochToStr(t, ts, sizeof(ts));
    sprintf(tbuf, "%s ", &ts[11]);
  } else {
    sprintf(tbuf, "--:--:-- ");
  }
  snprintf(evLog[evNext], sizeof(evLog[evNext]), "%s%s", tbuf, msg.c_str());
  evNext = (evNext + 1) % LOG_N;
  if (evCount < LOG_N) evCount++;
}

String kindArgName(uint8_t k, uint8_t g) {
  if (k == 0) {
    if (!(g & 0x80)) return String("空调-关机");
    uint8_t mode = (g >> 4) & 0x07;
    uint8_t temp = 16 + (g & 0x0F);
    return String("空调-") + greeModeName(mode) + String(temp) + "度";
  }
  if (k == 1) return (g < customCount) ? String(cmds[g].name) : String("指令已删除");
  if (k == 2) return (g < rawCount) ? (String("整段-") + raws[g].name) : String("录制已删除");
  return String("未知动作");
}

String slotName(uint8_t i) { return kindArgName(slots[i].kind, slots[i].arg); }

#define SLOT_FILE "/slots.bin"

void saveSlots();

void legacyActionToKindArg(uint8_t a, uint8_t *k, uint8_t *g) {
  switch (a) {
    case 0:  *k = 0; *g = AC_ARG_ON(GREE_COOL, 26); break;
    case 1:  *k = 0; *g = AC_ARG_ON(GREE_COOL, 23); break;
    case 2:  *k = 0; *g = AC_ARG_ON(GREE_COOL, 16); break;
    case 3:  *k = 0; *g = AC_ARG_OFF;               break;
    default: *k = 1; *g = (uint8_t)(a - 4);         break;
  }
}

void loadSlots() {
  EEPROM.begin(64);
  bool got = false;

  if (LittleFS.exists(SLOT_FILE)) {
    File f = LittleFS.open(SLOT_FILE, "r");
    if (f) {
      char mg[4];
      if (f.read((uint8_t *)mg, 4) == 4 && mg[0] == 'S' && mg[1] == 'L' && mg[2] == 'T') {
        if (mg[3] == '2') {
          uint8_t buf[6 * SLOT_COUNT];
          if (f.read(buf, sizeof(buf)) == sizeof(buf)) {
            got = true;
            for (uint8_t i = 0; i < SLOT_COUNT; i++) {
              uint8_t *p = buf + i * 6;
              bool good = ((uint8_t)(p[0] ^ p[1] ^ p[2] ^ p[3] ^ p[4]) == p[5] &&
                           p[3] < 24 && p[4] < 60 && p[0] <= 2);
              slots[i].kind   = good ? p[0] : 0;
              slots[i].arg    = good ? p[1] : AC_ARG_ON(GREE_COOL, 26);
              slots[i].enable = (good && p[2]) ? 1 : 0;
              slots[i].hour   = good ? p[3] : 0;
              slots[i].minute = good ? p[4] : 0;
            }
          }
        } else if (mg[3] == '1') {
          uint8_t buf[5 * SLOT_COUNT];
          if (f.read(buf, sizeof(buf)) == sizeof(buf)) {
            got = true;
            for (uint8_t i = 0; i < SLOT_COUNT; i++) {
              uint8_t *p = buf + i * 5;
              bool good = ((uint8_t)(p[0] ^ p[1] ^ p[2] ^ p[3]) == p[4] && p[2] < 24 && p[3] < 60);
              if (good) legacyActionToKindArg(p[0], &slots[i].kind, &slots[i].arg);
              else { slots[i].kind = 0; slots[i].arg = AC_ARG_ON(GREE_COOL, 26); }
              slots[i].enable = (good && p[1]) ? 1 : 0;
              slots[i].hour   = good ? p[2] : 0;
              slots[i].minute = good ? p[3] : 0;
            }
          }
        }
      }
      f.close();
    }
  }

  if (!got) {
    uint8_t flag = EEPROM.read(2);
    bool sigOk = (EEPROM.read(0) == 'A' && EEPROM.read(1) == 'C');
    for (uint8_t i = 0; i < SLOT_COUNT; i++) {
      if (sigOk && flag == 3) {
        slots[i].kind   = EEPROM.read(3 + i * 5);
        slots[i].arg    = EEPROM.read(4 + i * 5);
        slots[i].enable = EEPROM.read(5 + i * 5) ? 1 : 0;
        slots[i].hour   = EEPROM.read(6 + i * 5);
        slots[i].minute = EEPROM.read(7 + i * 5);
        if (slots[i].kind > 2) slots[i].kind = 0;
      } else if (sigOk && flag == 2) {
        uint8_t a = EEPROM.read(3 + i * 4);
        uint8_t e = EEPROM.read(4 + i * 4);
        uint8_t h = EEPROM.read(5 + i * 4);
        uint8_t m = EEPROM.read(6 + i * 4);
        legacyActionToKindArg(a, &slots[i].kind, &slots[i].arg);
        slots[i].enable = (e ? 1 : 0);
        slots[i].hour   = (h > 23) ? 0 : h;
        slots[i].minute = (m > 59) ? 0 : m;
      } else {
        slots[i].kind = 0; slots[i].arg = AC_ARG_ON(GREE_COOL, 26);
        slots[i].enable = 0; slots[i].hour = 0; slots[i].minute = 0;
      }
    }
    saveSlots();
  }
}

void saveSlots() {
  bool fsOk = false;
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
    fsOk = true;
  }

  EEPROM.write(0, 'A');
  EEPROM.write(1, 'C');
  EEPROM.write(2, 3);
  for (uint8_t i = 0; i < SLOT_COUNT; i++) {
    EEPROM.write(3 + i * 5, slots[i].kind);
    EEPROM.write(4 + i * 5, slots[i].arg);
    EEPROM.write(5 + i * 5, slots[i].enable);
    EEPROM.write(6 + i * 5, slots[i].hour);
    EEPROM.write(7 + i * 5, slots[i].minute);
  }
  bool eeOk = EEPROM.commit();
  eepromOk = fsOk;
  if (!fsOk) Serial.println("[警告] 定时设置写入文件失败");
  if (!eeOk) Serial.println("[提示] EEPROM 备份写入失败（不影响主存）");
}

void saveCmds() {
  File f = LittleFS.open("/cmds.bin", "w");
  if (!f) { Serial.println("[存储] 写入失败"); return; }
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
  Serial.println("[存储] 自定义指令已保存");
}

#define RAW_IDX_FILE "/rawidx.bin"

void rawDataName(uint8_t i, char *out, size_t n) { snprintf(out, n, "/raw%u.bin", (unsigned)i); }

void loadRaws() {
  rawCount = 0;
  for (uint8_t i = 0; i < RAW_COUNT; i++) {
    raws[i].used = false; raws[i].name[0] = 0;
    raws[i].durSec = 0; raws[i].totalSeg = 0;
  }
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
  Serial.print("[存储] 已读取整段录制条数：");
  Serial.println(rawCount);
}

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
  Serial.println("[存储] 整段录制索引已保存");
}

void stopLearn();

#define REC_GPIO_IN (*(volatile uint32_t *)0x60000318UL)

void IRAM_ATTR recEdgeISR() {
  uint32_t now = micros();
  uint32_t d = now - recLastUs;
  recLastUs = now;
  bool low = (((REC_GPIO_IN >> IR_RECV_PIN) & 1u) == 0);
  if (!recArmed) {
    if (low) recArmed = true;
    return;
  }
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

void rawStart(uint16_t sec) {
  if (rawState == 1) return;
  if (learning) stopLearn();
  if (sec < 5) sec = 5;
  if (sec > RAW_MAX_SEC) sec = RAW_MAX_SEC;
  rawDurSec = sec;
  rawPendN = 0; rawTotalSeg = 0; recBufN = 0;
  recHead = recTail = 0;
  recArmed = false; recDrop = 0;

  if (LittleFS.exists(RAW_TMP_FILE)) LittleFS.remove(RAW_TMP_FILE);
  rawFile = LittleFS.open(RAW_TMP_FILE, "w");
  if (!rawFile) {
    Serial.println("[RAW] 临时文件打不开，无法录制");
    logEv("整段录制失败：存储打不开");
    return;
  }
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
  Serial.println(" 秒 —— 从第一个键开始一直录，不用停");
  logEv("开始整段录制（窗口" + String(sec) + "秒）");
}

void rawStop() {
  if (rawState != 1) return;
  if (recIsrOn) { detachInterrupt(IR_RECV_PIN); recIsrOn = false; }
  recFlush();
  if (rawFile) { rawWriteHeader(); rawFile.close(); }
  rawState = (rawTotalSeg >= 40) ? 2 : 0;
  Serial.print("[RAW] 录制结束，共 ");
  Serial.print(rawTotalSeg);
  Serial.print(" 段（约 ");
  Serial.print((uint32_t)rawTotalSeg / RAW_SEG_PER_KEY);
  Serial.print(" 条按键），队列丢了 ");
  Serial.print(recDrop);
  Serial.println(" 段");
  if (rawState == 2) logEv("整段录制完成 " + String(rawTotalSeg) + "段");
  else               logEv("整段录制没收到信号");
}

void rawLoop() {
  if (rawState != 1) return;

  while (recTail != recHead) {
    uint32_t us = recQ[recTail];
    recTail = (uint8_t)((recTail + 1) & (REC_QN - 1));
    if (rawTotalSeg >= RAW_MAX_SEG) {
      Serial.println("[RAW] 已到上限，自动结束");
      logEv("整段录制装满上限，自动结束");
      rawStop();
      return;
    }
    recBuf[recBufN++] = us;
    rawTotalSeg++;
    rawPendN = rawTotalSeg;
    rawLastEdgeMs = millis();
    if (us > REC_GAP_FLUSH_US) recFlush();
    else if (recBufN >= REC_WBATCH) recFlush();
  }
  if (recBufN > 0 && (millis() - recLastFlushMs) > 300) recFlush();

  if (millis() >= rawEndMs) { rawStop(); return; }

  if (rawTotalSeg >= 40 && (millis() - rawLastEdgeMs) > RAW_IDLE_MS) {
    logEv("松手了，自动结束整段录制");
    rawStop();
  }
}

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

void loadCmds() {
  customCount = 0;
  for (uint8_t i = 0; i < MAX_CMD; i++) { cmds[i].used = false; cmds[i].name[0] = 0; cmds[i].segCount = 0; }
  if (!LittleFS.exists("/cmds.bin")) return;
  File f = LittleFS.open("/cmds.bin", "r");
  if (!f) return;
  uint8_t n = 0;
  if (f.read(&n, 1) != 1) { f.close(); return; }
  if (n > MAX_CMD) n = MAX_CMD;
  for (uint8_t i = 0; i < n; i++) {
    uint8_t nl = 0;
    if (f.read(&nl, 1) != 1) break;
    if (nl > 47) nl = 47;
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
  Serial.print("[存储] 已读取自定义指令条数：");
  Serial.println(customCount);
}

void sendRawCode(const uint16_t *buf, uint16_t len, uint8_t times) {
  for (uint8_t rep = 0; rep < times; rep++) {
    irsend.sendRaw(buf, len, IR_FREQ);
    if (rep + 1 < times) delay(600);
  }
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
  b[2] = 0x30;
  b[3] = 0x50;
  b[4] = 0x11;
  b[5] = 0x20;
  b[6] = 0x00;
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
    Serial.print(greeModeName(mode));
    Serial.print(" ");
    Serial.print(tempC);
    Serial.println("度");
  } else {
    Serial.println("关机");
  }
}

bool execKindArg(uint8_t k, uint8_t g) {
  if (learning) {
    learning = false; learnState = 0; irrecv.disableIRIn();
  }
  if (rawState == 1) {
    irrecv.disableIRIn();
    rawState = 0; rawPendN = 0;
    logEv("整段录制被发射打断");
  }
  if (k == 0) {
    bool power = (g & 0x80) != 0;
    uint8_t mode = (g >> 4) & 0x07;
    uint8_t temp = 16 + (g & 0x0F);
    greeRun(mode, temp, 0, power);
    return true;
  }
  if (k == 1) {
    if (g < customCount && cmds[g].segCount >= 8) {

      sendRawCode(cmds[g].segs, cmds[g].segCount, 1);
      return true;
    }
    return false;
  }
  if (k == 2) return playRawScene(g);
  return false;
}

bool execSlot(uint8_t i) {
  const Slot &s = slots[i];
  bool ok = execKindArg(s.kind, s.arg);
  if (ok) {
    Serial.print("[发射] ");
    Serial.println(slotName(i));
  }
  return ok;
}

void startLearn() {
  pending.segCount = 0;
  learnStartMs = millis();
  learnState = 1;
  learning = true;
  irrecv.enableIRIn();
  Serial.println("[学习] 开始等待红外信号，请按遥控器（接收头 D2）");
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
        logEv("学习捕获 " + String(cnt) + " 段");
        return;
      }
      if (cnt >= MAX_SEG) {
        Serial.println("[学习] 段数到上限，按太久了，请按一下就松手");
      } else {
        Serial.print("[学习] 只抓到 ");
        Serial.print(cnt);
        Serial.println(" 段，是残帧，丢掉继续等，请重按一下遥控器");
      }
    } else {
      Serial.println("[学习] 缓冲溢出，按太久了，请按一下就松手");
    }
    irrecv.resume();
  }

  if (millis() - learnStartMs > 60000UL) {
    stopLearn();
    Serial.println("[学习] 等待超时");
  }
}

const char indexHtml[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>空调控制器</title>
<style>
body{font-family:"Microsoft YaHei",Arial,sans-serif;background:#f0f4f8;margin:0;padding:16px;color:#222}
.card{background:#fff;max-width:480px;margin:0 auto;padding:20px 18px;border-radius:12px;box-shadow:0 2px 8px rgba(0,0,0,.08)}
h1{font-size:20px;margin:0 0 4px}
.sub{font-size:13px;color:#666;margin:0 0 14px}
.clock{font-size:15px;background:#eaf3ff;border:1px solid #cfe3ff;border-radius:8px;padding:10px 12px;margin-bottom:12px}
.clock .resync{float:right;font-size:13px;color:#2e7dff;text-decoration:none}
.drift{font-size:12px;color:#999;margin:-6px 0 10px;padding-left:2px}
.drift.ok{color:#2e7dff}
.drift.bad{color:#c0392b;font-weight:bold}
.uptime{font-size:12px;color:#555;margin:-4px 0 10px;padding-left:2px}
.msg{font-size:13px;color:#2e7dff;min-height:18px;margin:6px 0 0}
.logbox{margin-top:14px;border-top:1px dashed #dbe9ff;padding-top:10px}
.logtitle{font-size:13px;color:#555;margin-bottom:6px}
.logbox pre{background:#0f1420;color:#9fe6b0;font-size:11px;line-height:1.5;border-radius:6px;padding:8px;max-height:200px;overflow:auto;margin:0;white-space:pre-wrap}
.devbox{background:#f7fbff;border:1px solid #d9e9ff;border-radius:8px;padding:12px}
.devtitle{font-size:13px;color:#555;margin-bottom:8px}
.devs{min-height:34px;display:flex;align-items:center;flex-wrap:wrap}
.phone{display:inline-block;width:18px;height:30px;border:2px solid #2e7dff;border-radius:4px;position:relative;margin-right:8px;box-sizing:border-box}
.phone:before{content:"";position:absolute;left:50%;top:3px;transform:translateX(-50%);width:10px;height:16px;background:#dbe9ff;border-radius:2px}
.phone:after{content:"";position:absolute;left:50%;bottom:3px;transform:translateX(-50%);width:4px;height:4px;background:#2e7dff;border-radius:50%}
.phone.idle{border-color:#cfcfcf}
.phone.idle:before{background:#f2f2f2}
.phone.idle:after{background:#cfcfcf}
.devtext{font-size:14px;font-weight:bold;color:#2e7dff;margin-top:6px}
.devtext.idle{color:#999;font-weight:normal}
h2{font-size:16px;margin:16px 0 8px;padding-top:12px;border-top:1px solid #eee}
.ctrl{display:flex;flex-wrap:wrap;gap:8px}
.cbtn{flex:1 1 45%;padding:12px 0;font-size:15px;border:none;border-radius:8px;color:#fff;background:#2e7dff}
.cbtn.off{background:#e05a5a}
.cbtn.tmp{background:#ff9f2e}
.cbtn.ap{flex:1 1 100%;background:#607d8b}
#rows{border:1px solid #d8e0ea;border-radius:14px;padding:8px;background:#fbfcfe;margin-top:10px}
.slot{border:1px solid #e0e6ef;border-radius:10px;padding:4px 8px 2px;margin:8px 0;background:#fff}
.slot:first-child{margin-top:2px}
.slot:last-child{margin-bottom:2px}
.row{display:flex;align-items:center;gap:6px;padding:7px 0 2px}
.rstat{display:flex;align-items:center;gap:8px;padding:0 0 6px 2px;font-size:12px;color:#999}
.rstat .st.on{color:#2e7dff}
.rstat .st.off{color:#c0392b}
.rstat .runbtn{margin-left:auto;color:#2e7dff;font-size:12px;text-decoration:none;flex-shrink:0}
.act{flex:1 1 auto;min-width:0;font-size:14px;padding:6px 2px;border:1px solid #ccc;border-radius:6px;background:#fff}
.switch{position:relative;width:44px;height:24px;flex-shrink:0}
.switch input{display:none}
.slider{position:absolute;inset:0;background:#ccc;border-radius:12px;transition:.2s}
.slider:before{content:"";position:absolute;width:18px;height:18px;left:3px;top:3px;background:#fff;border-radius:50%;transition:.2s}
.switch input:checked+.slider{background:#2e7dff}
.switch input:checked+.slider:before{transform:translateX(20px)}
.time{width:90px;padding:6px;font-size:15px;border:1px solid #ccc;border-radius:6px;flex-shrink:0}
.savebtn{width:100%;padding:12px;font-size:16px;color:#fff;background:#2e7dff;border:none;border-radius:8px;margin-top:14px}
.cancelbtn{width:100%;padding:9px;font-size:14px;color:#666;background:#f2f2f2;border:none;border-radius:8px;margin-top:8px}
.msg{font-size:14px;margin-top:10px;color:#188038}
.note{font-size:12px;color:#888;margin-top:10px;line-height:1.6}
.cmdrow{display:flex;align-items:center;gap:8px;padding:8px 0;border-bottom:1px solid #eee}
.cmdname{flex:1 1 auto;font-size:14px;color:#333;word-break:break-all}
.minibtn{font-size:13px;padding:5px 10px;border:none;border-radius:6px;background:#eaf3ff;color:#2e7dff}
.minibtn.del{background:#fdeaea;color:#c33}
.minibtn.ren{background:#fff3e0;color:#e07b00}
.cap{font-size:13px;font-weight:normal;color:#777}
.capbar{background:#eef6ff;border:1px solid #cfe4ff;border-radius:8px;padding:10px 12px;margin:12px 0;font-size:14px;color:#23527c;line-height:1.7}
.learnbox{background:#fffaf0;border:1px solid #ffe0b2;border-radius:8px;padding:12px;margin-top:10px}
.learnstatus{font-size:14px;color:#d97706;margin-bottom:8px;line-height:1.5}
.nameinput{width:100%;box-sizing:border-box;padding:9px;font-size:15px;border:1px solid #ccc;border-radius:6px;margin-bottom:8px}
.acbox{background:#f7fbff;border:1px solid #d9e9ff;border-radius:8px;padding:12px}
.acrow{display:flex;align-items:center;gap:8px;margin-bottom:10px;flex-wrap:wrap}
.aclab{font-size:14px;color:#555;flex-shrink:0}
.acsel{padding:8px 6px;font-size:15px;border:1px solid #ccc;border-radius:6px;background:#fff}
.acrow2{display:flex;align-items:center;gap:6px;padding:0 0 6px 2px}
.mini{font-size:13px;padding:5px 4px;border:1px solid #ccc;border-radius:6px;background:#fff}
.mini.wide{flex:1 1 auto;min-width:0;max-width:100%}
.row{flex-wrap:wrap}
.actbox2{display:flex;align-items:center;gap:5px;flex:1 1 auto;min-width:0}
.seg{display:flex;gap:6px;padding:8px 0 4px}
.segbtn{flex:1 1 0;min-width:0;font-size:13px;padding:8px 2px;border:1px solid #cfd8e3;border-radius:8px;background:#f4f7fb;color:#555;white-space:nowrap;overflow:hidden;text-overflow:ellipsis;font-family:inherit}
.segbtn.on{background:#2e7dff;border-color:#2e7dff;color:#fff}
.idx{font-size:12px;color:#999;flex-shrink:0}
</style>
</head>
<body>
<div class="card">
<h1>空调控制器</h1>
<p class="sub" style="margin:0 0 4px;color:#2e7dff;font-weight:bold">该固件源码由B站UP科技楷进行免费开源</p>
<p class="sub" style="margin:0 0 10px;color:#666;word-break:break-all">开源地址 https://github.com/k2026-2026/esp8266-ir-remote</p>
<p class="sub">热点：<b id="apSsidSub">ESP8266</b> ｜ 密码：<b id="apPwSub">12312312</b> ｜ 地址：192.168.4.1</p>
<div class="clock">当前时间（已同步手机）：<b id="clock">同步中…</b> <a class="resync" href="javascript:syncTime()">重新对时</a></div>
<div class="drift" id="drift"></div>
<div class="uptime" id="uptime">已上电：读取中…</div>
<div class="capbar" id="capbar">记忆容量：读取中…</div>
<div class="uptime" id="wifi">当前终端：读取中…</div>

<div class="devbox">
<div class="devtitle">当前连接到热点的设备（不限一台，但建议只连 1 台）</div>
<div class="devs" id="devs"></div>
<div class="devtext idle" id="devtext">检测中…</div>
</div>

<h2>格力空调（任意温度 / 任意模式）</h2>
<div class="acbox">
<div class="acrow"><span class="aclab">温度</span><select id="acTemp" class="acsel"></select><span class="aclab">℃</span>
<span class="aclab">风速</span><select id="acFan" class="acsel">
<option value="0">自动</option><option value="1">低</option><option value="2">中</option><option value="3">高</option>
</select></div>
<div class="acrow"><span class="aclab">模式</span><select id="acMode" class="acsel">
<option value="1">制冷</option><option value="4">制热</option><option value="2">除湿</option><option value="3">送风</option><option value="0">自动</option>
</select></div>
<div class="ctrl">
<button class="cbtn" onclick="acSend(1)">开机 / 按这个设置发送</button>
<button class="cbtn off" onclick="acSend(0)">关闭空调</button>
</div>
<div class="msg" id="acmsg"></div>
</div>

<h2>热点设置（名字 / 密码）</h2>
<div class="acbox">
<div class="acrow"><span class="aclab">当前名字</span><b id="apSsidNow" style="font-size:15px;color:#2e7dff">读取中…</b></div>
<input class="nameinput" id="apSsidNew" maxlength="32" placeholder="新名字：中文最多 10 个字，英文 32 位以内">
<div class="ctrl">
<button class="cbtn" onclick="setApSsid()">保存新名字</button>
<button class="cbtn off" onclick="resetApSsid()">恢复默认名字</button>
</div>
<div class="msg" id="apSsidMsg"></div>
</div>
<div class="acbox" style="margin-top:10px">
<div class="acrow"><span class="aclab">当前密码</span><b id="apPwNow" style="font-size:15px;color:#2e7dff">读取中…</b></div>
<input class="nameinput" id="apPwNew" maxlength="63" placeholder="新密码：8～63 位，例如 myac2026">
<div class="ctrl">
<button class="cbtn" onclick="setApPw()">保存新密码</button>
<button class="cbtn off" onclick="resetApPw()">恢复默认密码</button>
</div>
<div class="msg" id="apPwMsg"></div>
</div>
<p class="note">改完立刻生效：设备会重启一次（约 3 秒），热点用新的名字/密码重新出现，手机要重新连接。<br>万一改错了连不上：改完 2 分钟内一台设备都没连上，会自动退回原来的名字和密码。</p>

<h2>省电</h2>
<div class="ctrl">
<button class="cbtn ap" onclick="apOff()">关闭热点（省电）</button>
</div>
<p class="note">关闭热点后 WiFi 彻底断开，定时照常运行；想重新开启热点，按设备上的 RESET 键复位即可。</p>

<h2>红外学习</h2>
<div id="cmdlist"></div>
<button class="savebtn" onclick="startLearn()">＋ 添加新的指令</button>
<div class="learnbox" id="learnbox" style="display:none">
  <div class="learnstatus" id="learnstatus"></div>
  <div id="namerow" style="display:none">
    <input class="nameinput" id="cmdname" placeholder="给这条指令起个名字，例如：美的空调调23度">
    <button class="savebtn" onclick="saveLearn()">保存这条指令</button>
  </div>
  <button class="cancelbtn" onclick="cancelLearn()">取消</button>
</div>
<p class="note">接收头接法：OUT → D2（GPIO4），VCC → 3V3，GND → GND。<br>学习时把遥控器对准接收头，按一下要学的那颗键。</p>

<h2>RAW录制/重放（录制/重放多个红外信号）</h2>
<div id="rawlist"></div>
<div class="learnbox">
  <div class="learnstatus">点下面“开始整段录制”，然后连续按遥控器：按了几下就录几条。按完点“完成”，不用干等。</div>
  <button class="savebtn" onclick="startRaw()">开始整段录制</button>
  <div class="learnstatus" id="rawstatus" style="display:none"></div>
  <button class="cancelbtn" id="rawstopbtn" style="display:none" onclick="stopRaw()">完成（就按这些）</button>
  <div id="rawsavebox" style="display:none">
    <input class="nameinput" id="rawname" placeholder="给这段起个名字，例如：一键制冷26度">
    <button class="savebtn" onclick="saveRaw()">保存这段</button>
    <button class="cancelbtn" onclick="cancelRaw()">不要了</button>
  </div>
</div>
<p class="note">RAW 录制和上面“红外学习”不是一回事：它把一段时间内按下的所有按键连成一条，点“重放”时按原来的顺序一次全发出去（每两条之间自动补 60ms 停顿）。<br>存好的每段都可点“改名”，只换名字、不动波形，定时下拉里显示的名字也会跟着变。<br>典型用法：先按“开机”、再按“26 度”、再按“风速自动”、再按“摆风”，这一组用一次重放就全发出了。<br>点“开始整段录制”后有 60 秒窗口，这段时间里按的都算；按完直接点“完成”，12 秒没动静也会自己结束。<br>最多存 6 段录制；每段最多装 24 条按键、8000 段波形（一般一个遥控器按键约 280 段，所以一段轻松装十几条）。</p>

<h2>定时设置（最多 8 条，到点自动执行）</h2>
<div id="rows"></div>
<button class="savebtn" onclick="save()">保存定时设置</button>
<div class="msg" id="msg"></div>
<p class="note">每条先点上面三个方块选类型：<b>格力空调</b>（可分开空调 / 关闭空调，开空调时再选模式和 16~30 度任一度，风速用自动风）、<b>RAW重放</b>（你在录制页存的整段）、<b>学习的信号</b>（你在学习页学过的单条）。选完下面就会出现对应的名字下拉，右边是执行时间，最下面是开关和“执行一次”。</p>
<div class="logbox">
<div class="logtitle">设备日志（排查用，最近 16 条；每次手动点击、保存、对时、到点发射都记时间） <a class="resync" href="javascript:loadLog()">刷新</a></div>
<pre id="logbox">加载中…</pre>
</div>
</div>
<script>
(function(){
  var s = document.getElementById('acTemp');
  for (var t = 16; t <= 30; t++) {
    var o = document.createElement('option');
    o.value = t; o.textContent = t;
    if (t === 26) o.selected = true;
    s.appendChild(o);
  }
})();
function acSend(p){
  var t = document.getElementById('acTemp').value;
  var m = document.getElementById('acMode').value;
  var f = document.getElementById('acFan').value;
  var box = document.getElementById('acmsg');
  box.textContent = '发送中…';
  fetch('/ac?p=' + p + '&m=' + m + '&t=' + t + '&f=' + f)
    .then(function(r){ return r.text(); })
    .then(function(x){ box.textContent = x; })
    .catch(function(){ box.textContent = '发送失败，再点一次'; });
}
var custom = [];
var SLOTS = 8;
var MODE_NAMES = ['自动','制冷','除湿','送风','制热'];
var actList = [];        // 定时可选动作：{k:0/1/2, v:值, n:名字}
function loadActList(){
  return fetch('/actlist').then(function(r){return r.text()}).then(function(t){
    actList = [];
    t.split('\n').forEach(function(line){
      if(!line) return;
      var p = line.split('|');
      if(p.length < 3) return;
      actList.push({k: parseInt(p[0]), v: p[1], n: p.slice(2).join('|')});
    });
    if(actList.length === 0) actList = [{k:0, v:'ac', n:'空调（选模式 + 温度）'}];
  });
}
function acArgOf(mode, temp){ return 128 + ((mode & 7) << 4) + (temp - 16); }
function acDecode(g){ return {on: (g & 128) !== 0, mode: (g >> 4) & 7, temp: 16 + (g & 15)}; }
function modeOpts(sel){
  var h = '';
  for(var m=0;m<5;m++) h += '<option value="'+m+'"'+(m===sel?' selected':'')+'>'+MODE_NAMES[m]+'</option>';
  h += '<option value="-1"'+(sel===-1?' selected':'')+'>关机</option>';
  return h;
}
function tempOpts(sel){
  var h = '';
  for(var t=16;t<=30;t++) h += '<option value="'+t+'"'+(t===sel?' selected':'')+'>'+t+' 度</option>';
  return h;
}
var rowKind = [];
function findAct(k, g){
  for(var j=0;j<actList.length;j++){ if(actList[j].k === k && parseInt(actList[j].v) === g) return true; }
  return false;
}
function build(rows){
  var cs = [], rs = [];
  for(var j=0;j<actList.length;j++){
    if(actList[j].k === 1) cs.push(actList[j]);
    if(actList[j].k === 2) rs.push(actList[j]);
  }
  var html = "";
  rowKind = [];
  for(var i=0;i<SLOTS;i++){
    var r = (rows && rows[i]) ? rows[i] : {k:'0', g:'154', e:'0', t:'07:00'};
    var kk = parseInt(r.k) || 0;
    var gg = parseInt(r.g) || 0;
    if(kk !== 0 && !findAct(kk, gg)){ kk = 0; gg = 154; }   // 引用的指令/录制被删了，退回空调
    rowKind[i] = kk;
    var acOn = (gg & 128) !== 0;
    var mode = (gg >> 4) & 7;
    var temp = 16 + (gg & 15);

    var h0 = '<div class="actbox2" id="ab0_'+i+'" style="display:'+(kk===0?'':'none')+'">'
      + '<select class="mini" id="pw'+i+'" onchange="onPw('+i+')">'
      + '<option value="1"'+(acOn?' selected':'')+'>开空调</option>'
      + '<option value="0"'+(acOn?'':' selected')+'>关闭空调</option>'
      + '</select>'
      + '<select class="mini" id="m'+i+'" style="display:'+(acOn?'':'none')+'">'+modeOpts(mode)+'</select>'
      + '<select class="mini" id="p'+i+'" style="display:'+(acOn?'':'none')+'">'+tempOpts(temp)+'</select>'
      + '</div>';

    var h2 = '<div class="actbox2" id="ab2_'+i+'" style="display:'+(kk===2?'':'none')+'">'
      + '<select class="mini wide" id="rw'+i+'">';
    if(rs.length === 0) h2 += '<option value="-1">还没录，去上面录一段</option>';
    for(var a=0;a<rs.length;a++){
      h2 += '<option value="'+rs[a].v+'"'+(parseInt(rs[a].v)===gg?' selected':'')+'>'+esc(rs[a].n)+'</option>';
    }
    h2 += '</select></div>';

    var h1 = '<div class="actbox2" id="ab1_'+i+'" style="display:'+(kk===1?'':'none')+'">'
      + '<select class="mini wide" id="cm'+i+'">';
    if(cs.length === 0) h1 += '<option value="-1">还没学，去上面学一条</option>';
    for(var b=0;b<cs.length;b++){
      h1 += '<option value="'+cs[b].v+'"'+(parseInt(cs[b].v)===gg?' selected':'')+'>'+esc(cs[b].n)+'</option>';
    }
    h1 += '</select></div>';

    var st = (r.d && r.d.length) ? r.d : (r.e==='1' ? '已启用' : '未启用');
    html += '<div class="slot">'
      + '<div class="seg">'
      + '<button class="segbtn'+(kk===0?' on':'')+'" id="sg0_'+i+'" onclick="setK('+i+',0)">格力空调</button>'
      + '<button class="segbtn'+(kk===2?' on':'')+'" id="sg2_'+i+'" onclick="setK('+i+',2)">RAW重放</button>'
      + '<button class="segbtn'+(kk===1?' on':'')+'" id="sg1_'+i+'" onclick="setK('+i+',1)">学习的信号</button>'
      + '</div>'
      + '<div class="row">' + h0 + h2 + h1
      + '<input type="time" class="time" id="t'+i+'" value="'+r.t+'">'
      + '</div>'
      + '<div class="rstat">'
      + '<span class="idx">第'+(i+1)+'条</span>'
      + '<label class="switch"><input type="checkbox" id="e'+i+'" '+(r.e==='1'?'checked':'')+'><span class="slider"></span></label>'
      + '<span class="st '+(r.e==='1'?'on':'off')+'" id="d'+i+'">'+esc(st)+'</span>'
      + '<a class="runbtn" href="javascript:runRow('+i+')">执行一次</a>'
      + '</div>'
      + '</div>';
  }
  document.getElementById('rows').innerHTML = html;
}
function setK(i, k){
  rowKind[i] = k;
  var s0 = document.getElementById('sg0_'+i), s1 = document.getElementById('sg1_'+i), s2 = document.getElementById('sg2_'+i);
  if(s0) s0.className = 'segbtn' + (k===0?' on':'');
  if(s1) s1.className = 'segbtn' + (k===1?' on':'');
  if(s2) s2.className = 'segbtn' + (k===2?' on':'');
  var b0 = document.getElementById('ab0_'+i), b1 = document.getElementById('ab1_'+i), b2 = document.getElementById('ab2_'+i);
  if(b0) b0.style.display = (k===0?'':'none');
  if(b1) b1.style.display = (k===1?'':'none');
  if(b2) b2.style.display = (k===2?'':'none');
}
function onPw(i){
  var on = document.getElementById('pw'+i).value === '1';
  var m = document.getElementById('m'+i), p = document.getElementById('p'+i);
  if(m) m.style.display = on ? '' : 'none';
  if(p) p.style.display = on ? '' : 'none';
}
function rowKG(i){
  var k = rowKind[i] || 0;
  if(k === 0){
    var on = document.getElementById('pw'+i).value === '1';
    if(!on) return {k:0, g:0};                        // 关闭空调
    var md = parseInt(document.getElementById('m'+i).value);
    var tp = parseInt(document.getElementById('p'+i).value);
    return {k:0, g:acArgOf(md, tp)};
  }
  if(k === 1){
    var c = document.getElementById('cm'+i).value;
    if(c === '-1' || c === '') return {k:0, g:154};
    return {k:1, g:parseInt(c)};
  }
  var rw = document.getElementById('rw'+i).value;
  if(rw === '-1' || rw === '') return {k:0, g:154};
  return {k:2, g:parseInt(rw)};
}
function runRow(i){
  var kg = rowKG(i);
  fetch('/runrow?i='+i+'&k='+kg.k+'&g='+kg.g).then(function(r){return r.text()}).then(function(t){
    var m = document.getElementById('msg');
    m.textContent = (t === 'OK') ? '已发射这条选中的动作' : '发射失败：这条的动作已失效，请重新选';
    setTimeout(function(){m.textContent=''}, 3000);
  });
}
function syncTime(){
  var tries = 0;
  function attempt(){
    fetch('/settime?ts='+Math.floor(Date.now()/1000)).then(function(r){return r.text()}).then(function(){
      lastSyncAt = Date.now();
    }).catch(function(){
      if(tries++ < 2) setTimeout(attempt, 1200);
    });
  }
  attempt();
}
var lastSyncAt = 0;
function tick(){
  fetch('/state').then(function(r){return r.text()}).then(function(s){
    var p = s.split('|');
    var sync = (p[0] === 'SYNC');
    document.getElementById('clock').textContent = sync ? p[1] : '未对时，正在自动对时…';

    var n = parseInt(p[2]) || 0;
    var hh = '';
    if(n === 0){ hh = '<span class="phone idle"></span>'; }
    else { for(var i=0;i<n;i++){ hh += '<span class="phone"></span>'; } }
    var dv = document.getElementById('devs');
    if(dv) dv.innerHTML = hh;
    var dt = document.getElementById('devtext');
    if(dt){
      if(n === 0){ dt.textContent = '暂无设备连接'; dt.className = 'devtext idle'; }
      else if(n === 1){ dt.textContent = '1 台设备已连接'; dt.className = 'devtext'; }
      else { dt.textContent = n + ' 台设备已连接（连多了会变卡）'; dt.className = 'devtext'; dt.style.color = '#c33'; }
    }
    var wf = document.getElementById('wifi');
    if(wf){
      if(n === 0){
        wf.textContent = '当前终端：0 台（还没有设备接入本热点）';
        wf.style.color = '#999';
      } else if(n === 1){
        wf.textContent = '当前终端：1 台（状态最佳）';
        wf.style.color = '';
      } else {
        wf.textContent = '当前终端：' + n + ' 台 —— 建议只连接 1 台，连多了页面会变卡（芯片内存有限）';
        wf.style.color = '#c33';
      }
    }
    var up = document.getElementById('uptime');
    if(up) up.textContent = '上电时间：' + (p[4]||'未对时') + ' ｜ 已上电 ' + (p[3]||'');

    var el = document.getElementById('drift');
    if(!el) return;
    if(!sync){
      el.textContent = '设备还没对上时间，正在自动重试（不用断电重启）';
      el.className = 'drift bad';
      if(Date.now() - lastSyncAt > 5000){ lastSyncAt = Date.now(); syncTime(); }
      return;
    }
    var q = p[1].split(':');
    var dev = (+q[0])*3600 + (+q[1])*60 + (+(q[2]||0));
    var d = new Date();
    var my = d.getHours()*3600 + d.getMinutes()*60 + d.getSeconds();
    var diff = dev - my;
    if(diff > 43200) diff -= 86400;
    if(diff < -43200) diff += 86400;
    if(Math.abs(diff) <= 60){
      el.textContent = '设备时钟与手机一致（误差 ' + Math.abs(diff) + ' 秒）';
      el.className = 'drift ok';
    } else {
      el.textContent = '设备时钟比手机' + (diff > 0 ? '快 ' : '慢 ') + Math.abs(diff) + ' 秒，定时会偏，点上面“重新对时”';
      el.className = 'drift bad';
    }
  });
}
function devs(){
  fetch('/status').then(function(r){return r.text()}).then(function(t){
    var n = parseInt(t) || 0;
    var h = '';
    if(n === 0){
      h = '<span class="phone idle"></span>';
    } else {
      for(var i=0;i<n;i++){ h += '<span class="phone"></span>'; }
    }
    document.getElementById('devs').innerHTML = h;
    var dt = document.getElementById('devtext');
    if(n === 0){ dt.textContent = '暂无设备连接'; dt.className = 'devtext idle'; }
    else if(n === 1){ dt.textContent = '1 台设备已连接'; dt.className = 'devtext'; }
    else { dt.textContent = n + ' 台设备已连接（连多了会变卡）'; dt.className = 'devtext'; }
  });
}
function esc(s){
  return String(s).replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;').replace(/"/g,'&quot;');
}
function renderCmds(){
  var h = '';
  if(custom.length === 0){
    h = '<div class="note" style="margin-top:0">还没学过红外编码，点下面按钮学一条</div>';
  }
  for(var i=0;i<custom.length;i++){
    h += '<div class="cmdrow"><span class="cmdname">'+(i+1)+'. '+esc(custom[i])+'</span>'
       + '<button class="minibtn" onclick="testCmd('+i+')">测试</button>'
       + '<button class="minibtn ren" onclick="renameCmd('+i+')">改名</button>'
       + '<button class="minibtn del" onclick="delCmd('+i+')">删除</button></div>';
  }
  document.getElementById('cmdlist').innerHTML = h;
}
var setRetry = 0;
function loadSet(){
  return fetch('/get').then(function(r){return r.text()}).then(function(s){
    var p = new URLSearchParams(s);
    var rows = [];
    for(var i=0;i<SLOTS;i++){
      rows.push({
        k: p.get('k'+i) || '0',
        g: p.get('g'+i) || '0',
        e: p.get('e'+i) || '0',
        t: p.get('t'+i) || '07:00',
        d: p.get('d'+i) || ''
      });
    }
    setRetry = 0;
    build(rows);
  }).catch(function(){
    build([]);       // 拿不到设备数据也要先把 8 行画出来，不能留一片空白
    var m = document.getElementById('msg');
    if(m) m.textContent = '没读到设备里的定时（设备忙），下面是临时显示，先别点保存';
    if(setRetry < 2){ setRetry++; setTimeout(loadSet, 2000); }   // 自动再试两次
  });
}
function refreshActions(){
  return fetch('/actions').then(function(r){return r.text()}).then(function(t){
    custom = t.split('\n').filter(function(x){return x.length>0});
    renderCmds();
    return loadActList();          // 自定义指令 / 整段录制都要进定时下拉，先拉清单再重建
  }).catch(function(){
  }).then(function(){
    loadSet();
    loadCap();
  });
}
function ctl(k, g){
  fetch('/ctl?k='+k+'&g='+g).then(function(r){return r.text()}).then(function(t){
    document.getElementById('msg').textContent = (t === 'OK' ? '已发射' : '发射失败');
    setTimeout(function(){document.getElementById('msg').textContent=''}, 2500);
  });
}
function testCmd(idx){
  ctl(1, idx);
}
function delCmd(idx){
  if(!confirm('删除这条红外学习？引用它的定时设置会被清空')) return;
  fetch('/del?i='+idx).then(function(r){return r.text()}).then(function(){
    refreshActions();
  });
}
function renameCmd(idx){
  var old = custom[idx] || '';
  var nm = prompt('给这条指令改个名字（不超过 15 个字）', old);
  if(nm === null) return;
  nm = nm.trim();
  if(nm.length === 0){ alert('名字不能为空'); return; }
  fetch('/rename?i='+idx+'&name='+encodeURIComponent(nm))
    .then(function(r){return r.text()})
    .then(function(t){
      if(t === 'OK'){
        custom[idx] = nm;
        renderCmds();
        var m = document.getElementById('msg');
        if(m){ m.textContent = '第 ' + (idx+1) + ' 条已改名为“' + nm + '”'; setTimeout(function(){m.textContent='';}, 4000); }
      } else if(t === 'ERR_EMPTY'){
        alert('名字不能为空');
      } else {
        alert('改名失败，请重试');
      }
      refreshActions();
    });
}
var learnTimer = null;

var rawTimer = null;      // 每秒一次：倒计时 + 查设备进度
var rawLeft = 0;
function startRaw(){
  document.getElementById('rawsavebox').style.display = 'none';
  document.getElementById('rawstatus').style.display = 'block';
  document.getElementById('rawstatus').textContent = '正在启动…';
  document.getElementById('rawstopbtn').style.display = 'inline-block';
  rawLeft = 60;
  fetch('/rawstart?s=60').then(function(){
    document.getElementById('rawstatus').textContent = '录制中…还剩 60 秒（按完就点“完成”）';
    if(rawTimer) clearInterval(rawTimer);
    rawTimer = setInterval(function(){
      if(rawLeft > 0) rawLeft--;
      pollRaw();
    }, 1000);
  });
}
function stopRaw(){
  document.getElementById('rawstatus').textContent = '正在结束…';
  fetch('/rawstop').then(function(){ setTimeout(pollRaw, 400); });
}
function pollRaw(){
  fetch('/rawpoll').then(function(r){return r.text()}).then(function(t){
    var st = document.getElementById('rawstatus');
    if(t.indexOf('REC:') === 0){
      var q = t.substr(4).split('|');
      st.style.display = 'block';
      st.textContent = '录制中…已录 ' + q[0] + ' 条 / ' + q[1] + ' 段，还剩 ' + rawLeft + ' 秒（按完就点“完成”）';
    } else if(t.indexOf('DONE:') === 0){
      var q2 = t.substr(5).split('|');
      rawDone(q2[0], q2[1]);
    } else {
      if(rawTimer){ clearInterval(rawTimer); rawTimer = null; }
      document.getElementById('rawstopbtn').style.display = 'none';
      st.style.display = 'block';
      st.textContent = '没收到红外信号：把遥控器对准接收头（D2），离近一点再重试';
      document.getElementById('rawsavebox').style.display = 'none';
    }
  });
}
function rawDone(frames, segs){
  if(rawTimer){ clearInterval(rawTimer); rawTimer = null; }
  document.getElementById('rawstopbtn').style.display = 'none';
  var st = document.getElementById('rawstatus');
  st.style.display = 'block';
  st.textContent = '录制完成：共 ' + frames + ' 条按键 / ' + segs + ' 段波形，起个名字保存吧';
  document.getElementById('rawsavebox').style.display = 'block';
}
function saveRaw(){
  var nm = document.getElementById('rawname').value.trim();
  fetch('/rawsave?name=' + encodeURIComponent(nm)).then(function(r){return r.text()}).then(function(t){
    if(t === 'OK'){
      document.getElementById('rawsavebox').style.display = 'none';
      document.getElementById('rawstatus').style.display = 'none';
      document.getElementById('rawname').value = '';
      var m = document.getElementById('msg');
      if(m){ m.textContent = '这段录制已保存'; setTimeout(function(){m.textContent='';}, 4000); }
      loadRaws();
      refreshRowActions();
    } else if(t === 'ERR_FULL'){
      alert('最多只能存 6 段，先删掉一段再录');
    } else {
      alert('保存失败：' + t);
    }
  });
}
function cancelRaw(){
  fetch('/rawcancel').then(function(){
    if(rawTimer){ clearInterval(rawTimer); rawTimer = null; }
    document.getElementById('rawsavebox').style.display = 'none';
    document.getElementById('rawstatus').style.display = 'none';
    document.getElementById('rawstopbtn').style.display = 'none';
  });
}
var rawNames = [];
function loadRaws(){
  fetch('/rawlist').then(function(r){return r.text()}).then(function(s){
    var lines = s.split('\n');
    var h = '', n = 0;
    rawNames = [];
    for(var i=0;i<lines.length;i++){
      if(!lines[i]) continue;
      var p = lines[i].split('|');
      rawNames[n] = p[0];
      h += '<div class="cmdrow"><span class="cmdname">'+(n+1)+'. '+esc(p[0])
         + ' <span class="st off">'+p[1]+' 秒 / '+p[2]+' 条 / '+p[3]+' 段</span></span>'
         + '<button class="minibtn" onclick="playRaw('+n+')">重放</button>'
         + '<button class="minibtn ren" onclick="renameRaw('+n+')">改名</button>'
         + '<button class="minibtn del" onclick="delRaw('+n+')">删除</button></div>';
      n++;
    }
    if(n === 0) h = '<div class="note" style="margin-top:0">还没有整段录制，点下面按钮录一段</div>';
    document.getElementById('rawlist').innerHTML = h;
    loadCap();
  });
}
function refreshRowActions(){
  loadActList().then(function(){ loadSet(); loadCap(); });
}
function loadCap(){
  fetch('/cap').then(function(r){return r.text()}).then(function(t){
    var p = t.split('|');
    var cm = parseInt(p[0]) || 0, cu = parseInt(p[1]) || 0;
    var rm = parseInt(p[2]) || 0, ru = parseInt(p[3]) || 0;

    var total = cm + rm;      // 总共能输入多少条按键
    var used  = cu + ru;      // 现在已用多少条
    var left  = total - used; // 还剩多少条

    var eb = document.getElementById('capbar');
    if(eb){
      eb.innerHTML = '按键记忆：总共能输入 <b>' + total + ' 条</b> ｜ 已用 <b>' + used
        + ' 条</b> ｜ 还剩 <b>' + left + ' 条</b>';
    }
  });
}
function playRaw(i){
  var m = document.getElementById('msg');
  if(m){ m.textContent = '正在重放整段，请等它发完（大约几秒）'; setTimeout(function(){m.textContent='';}, 8000); }
  fetch('/rawplay?i=' + i);
}
function renameRaw(i){
  var old = rawNames[i] || '';
  var nm = prompt('给这段录制改个名字（不超过 10 个字）', old);
  if(nm === null) return;
  nm = nm.trim();
  if(nm.length === 0){ alert('名字不能为空'); return; }
  fetch('/rawrename?i='+i+'&name='+encodeURIComponent(nm))
    .then(function(r){return r.text()})
    .then(function(t){
      if(t === 'OK'){
        var m = document.getElementById('msg');
        if(m){ m.textContent = '第 ' + (i+1) + ' 段已改名为“' + nm + '”'; setTimeout(function(){m.textContent='';}, 4000); }
        loadRaws();
        refreshRowActions();
      } else if(t === 'ERR_EMPTY'){
        alert('名字不能为空');
      } else {
        alert('改名失败，请重试');
      }
    });
}
function delRaw(i){
  if(!confirm('删除这段录制？')) return;
  fetch('/rawdel?i=' + i).then(function(){ loadRaws(); refreshRowActions(); });
}
function rawResume(){
  fetch('/rawpoll').then(function(r){return r.text()}).then(function(t){
    if(t.indexOf('DONE:') === 0){
      var q = t.substr(5).split('|');
      rawDone(q[0], q[1]);
      document.getElementById('rawstatus').textContent = '上次录完还没保存：共 ' + q[0] + ' 条 / ' + q[1] + ' 段，起个名字保存吧';
    }
  });
}
function startLearn(){
  document.getElementById('learnbox').style.display = 'block';
  document.getElementById('namerow').style.display = 'none';
  document.getElementById('learnstatus').textContent = '正在等待红外信号…把遥控器对准接收头（D2），按一下就松手（按住不放会抓成好几轮）';
  fetch('/learn');
  if(learnTimer) clearInterval(learnTimer);
  learnTimer = setInterval(pollLearn, 800);
}
function pollLearn(){
  fetch('/learnpoll').then(function(r){return r.text()}).then(function(t){
    if(t.indexOf('CAP:') === 0){
      clearInterval(learnTimer);
      var n = parseInt(t.substring(4)) || 0;
      var note = (n >= 200) ? '波形完整' : ((n >= 120) ? '偏短，可能是半帧，建议保存前重学一次' : '太短，肯定没抓全，请重学');
      document.getElementById('learnstatus').textContent = '已收到红外信号（'+n+' 段，'+note+'）。给它起个名字：';
      document.getElementById('namerow').style.display = 'block';
      document.getElementById('cmdname').focus();
    } else if(t === 'IDLE'){
      clearInterval(learnTimer);
      document.getElementById('learnstatus').textContent = '没有收到信号（已超时）。检查接收头是否接在 D2，然后重新点“添加新的指令”';
    }
  });
}
function saveLearn(){
  var nm = document.getElementById('cmdname').value;
  fetch('/learnsave?name='+encodeURIComponent(nm)).then(function(r){return r.text()}).then(function(t){
    if(t === 'FULL'){
      document.getElementById('learnstatus').textContent = '容量已满，先删掉不用的再录';
      return;
    }
    if(t === 'OK_RAW'){
      document.getElementById('learnbox').style.display = 'none';
      document.getElementById('cmdname').value = '';
      document.getElementById('msg').textContent = '单条学习已经满 8 条，这条自动存进“整段录制”里了，能重放（不能进定时）';
      setTimeout(function(){document.getElementById('msg').textContent='';}, 5000);
      loadRaws(); loadCap();
      return;
    }
    if(t !== 'OK'){
      document.getElementById('learnstatus').textContent = '保存失败，请重新学习一次';
      return;
    }
    document.getElementById('learnbox').style.display = 'none';
    document.getElementById('cmdname').value = '';
    document.getElementById('msg').textContent = '新指令已添加，定时下拉里也能选它了';
    setTimeout(function(){document.getElementById('msg').textContent=''}, 3000);
    refreshActions();
  });
}
function cancelLearn(){
  if(learnTimer) clearInterval(learnTimer);
  fetch('/learncancel');
  document.getElementById('learnbox').style.display = 'none';
}
function apOff(){
  if(!confirm('关闭热点后，下次需按设备 RESET 键才能重新开启。确定关闭？')) return;
  fetch('/apoff').then(function(){
    document.getElementById('msg').textContent = '热点已关闭！请按 RESET 键重新开启';
  });
}
function loadApCfg(){
  fetch('/apcfg').then(function(r){return r.text()}).then(function(t){
    var p = t.split('\n');
    var nm = p[0] || 'ESP8266';
    var pw = p[1] || '12312312';
    var a = document.getElementById('apSsidNow'); if(a) a.textContent = nm;
    var b = document.getElementById('apSsidSub'); if(b) b.textContent = nm;
    var c = document.getElementById('apPwNow'); if(c) c.textContent = pw;
    var d = document.getElementById('apPwSub'); if(d) d.textContent = pw;
  }).catch(function(){});
}
function setApSsid(){
  var el = document.getElementById('apSsidNew');
  var m  = document.getElementById('apSsidMsg');
  var v  = (el.value || '').replace(/^\s+|\s+$/g, '');
  if(!v){ m.textContent = '名字不能空着'; return; }
  var bl = 0;
  for(var i=0;i<v.length;i++){ bl += v.charCodeAt(i) > 127 ? 3 : 1; }
  if(bl > 32){ m.textContent = '名字太长：中文最多 10 个字，英文最多 32 位'; return; }
  if(!confirm('保存后设备会重启一次，热点改名叫「' + v + '」，手机要重新搜索连接。确定改吗？')) return;
  m.textContent = '正在保存…';
  fetch('/setapssid?nm=' + encodeURIComponent(v))
    .then(function(r){return r.text()})
    .then(function(t){
      if(t === 'OK'){
        document.getElementById('apSsidNow').textContent = v;
        document.getElementById('apSsidSub').textContent = v;
        el.value = '';
        m.textContent = '改好了！设备重启中（约 3 秒），热点会用新名字「' + v + '」重新出现，请重新连接';
      } else {
        m.textContent = t;
      }
    })
    .catch(function(){ m.textContent = '设备正在重启，请在 WiFi 列表里找「' + v + '」连接'; });
}
function resetApSsid(){
  var m = document.getElementById('apSsidMsg');
  if(!confirm('把热点名字恢复成出厂默认 ESP8266？设备会重启，手机要重新连。')) return;
  m.textContent = '正在恢复…';
  fetch('/resetapssid')
    .then(function(r){return r.text()})
    .then(function(t){
      if(t === 'OK'){
        document.getElementById('apSsidNow').textContent = 'ESP8266';
        document.getElementById('apSsidSub').textContent = 'ESP8266';
        document.getElementById('apSsidNew').value = '';
        m.textContent = '已恢复默认名字 ESP8266，设备重启中（约 3 秒），请重新连接';
      } else {
        m.textContent = t;
      }
    })
    .catch(function(){ m.textContent = '设备正在重启，请连回 ESP8266'; });
}
function setApPw(){
  var el = document.getElementById('apPwNew');
  var m  = document.getElementById('apPwMsg');
  var v  = (el.value || '').replace(/^\s+|\s+$/g, '');
  if(v.length < 8 || v.length > 63){ m.textContent = '新密码要 8～63 位'; return; }
  if(!confirm('保存后设备会重启一次，热点改用新密码「' + v + '」，手机要重新连接。确定改吗？')) return;
  m.textContent = '正在保存…';
  fetch('/setappw?pw=' + encodeURIComponent(v))
    .then(function(r){return r.text()})
    .then(function(t){
      if(t === 'OK'){
        document.getElementById('apPwNow').textContent = v;
        document.getElementById('apPwSub').textContent = v;
        el.value = '';
        m.textContent = '改好了！设备重启中（约 3 秒），热点会用新密码「' + v + '」重新出现，请重新连接';
      } else {
        m.textContent = t;
      }
    })
    .catch(function(){ m.textContent = '设备正在重启，请用新密码「' + v + '」重新连接'; });
}
function resetApPw(){
  var m = document.getElementById('apPwMsg');
  if(!confirm('把热点密码恢复成出厂默认 12312312？设备会重启，手机要用 12312312 重连。')) return;
  m.textContent = '正在恢复…';
  fetch('/resetappw')
    .then(function(r){return r.text()})
    .then(function(t){
      if(t === 'OK'){
        document.getElementById('apPwNow').textContent = '12312312';
        document.getElementById('apPwSub').textContent = '12312312';
        document.getElementById('apPwNew').value = '';
        m.textContent = '已恢复默认密码 12312312，设备重启中（约 3 秒），请用 12312312 重新连接';
      } else {
        m.textContent = t;
      }
    })
    .catch(function(){ m.textContent = '设备正在重启，请用 12312312 重新连接'; });
}
function save(){
  var q = '';
  for(var i=0;i<SLOTS;i++){
    var kg = rowKG(i);
    q += 'k'+i+'='+kg.k
       + '&g'+i+'='+kg.g
       + '&e'+i+'='+(document.getElementById('e'+i).checked?1:0)
       + '&t'+i+'='+encodeURIComponent(document.getElementById('t'+i).value)
       + '&';
  }
  var m = document.getElementById('msg');
  m.textContent = '正在保存…';
  fetch('/save?'+q).then(function(r){return r.text()}).then(function(s){
    var p = new URLSearchParams(s);
    if(p.get('fs') === '0'){        // 写flash失败：设置只在内存里，断电就丢
      m.textContent = '警告：设置没能写进flash，请再按一次保存';
      setTimeout(function(){m.textContent=''}, 4000);
      return;
    }
    var rows = [], sum = [];
    for(var i=0;i<SLOTS;i++){
      rows.push({k:p.get('k'+i)||'0', g:p.get('g'+i)||'0', e:p.get('e'+i)||'0', t:p.get('t'+i)||'--:--', d:''});
      if(rows[i].e === '1') sum.push('第'+(i+1)+'条 '+rows[i].t);
    }
    build(rows);                    // 用设备回传的值重建：页面显示的就是设备里真实存的
    m.textContent = sum.length
      ? ('设备已存：' + sum.join('，'))
      : '设备已存：没有任何一条打开开关，到点不会执行';
    setTimeout(refreshStats, 200);  // 补上每行的真实状态
    setTimeout(function(){m.textContent=''}, 4000);
  });
}
function refreshStats(){
  fetch('/get').then(function(r){return r.text()}).then(function(s){
    var p = new URLSearchParams(s);
    for(var i=0;i<SLOTS;i++){
      var el = document.getElementById('d'+i);
      if(!el) continue;
      var on = (p.get('e'+i) === '1');
      el.textContent = p.get('d'+i) || '';
      el.className = 'st ' + (on ? 'on' : 'off');
    }
  });
}
function loadUptime(){
  fetch('/uptime').then(function(r){return r.text()}).then(function(s){
    var p = new URLSearchParams(s);
    var el = document.getElementById('uptime');
    if(!el) return;
    el.textContent = '上电时间：' + (p.get('boot') || '未对时') + ' ｜ 已上电 ' + (p.get('up') || '');
  });
}
function loadLog(){
  fetch('/log').then(function(r){return r.text()}).then(function(t){
    var el = document.getElementById('logbox');
    if(!el) return;
    el.textContent = (t && t.length) ? t : '(暂无记录)';
    el.scrollTop = el.scrollHeight;
  });
}
window.onload = function(){
  syncTime();
  refreshActions().then(function(){ loadApCfg(); });
  loadRaws(); rawResume(); loadLog();
  tick();
  setInterval(tick,1000);          // 时钟+设备数+上电信息，一个请求全包了
  setInterval(refreshStats,10000); // 每行状态小字，10 秒刷一次够了
  setInterval(loadLog,15000);
};
</script>
</body>
</html>
)HTML";

void handleRoot() {
  server.send_P(200, "text/html; charset=utf-8", indexHtml);
}

void handleSetTime() {
  if (server.hasArg("ts")) {
    syncEpoch = server.arg("ts").toInt();
    syncMillis = millis();
    if (!bootKnown && syncEpoch > 1000000UL) {
      uint32_t up = syncMillis / 1000UL;
      bootEpoch = (syncEpoch > up) ? (syncEpoch - up) : syncEpoch;
      bootKnown = true;
      char b[24];
      epochToStr(bootEpoch + UTC_OFFSET_SEC, b, sizeof(b));
      logEv("首次对时，上电于 " + String(b));
    }
    Serial.println("[时间] 已同步手机时间");
    logEv("已同步手机时间");
  }
  server.send(200, "text/plain", "OK");
}

void handleUptime() {
  uint32_t up = (millis() - syncMillis) / 1000UL;
  if (syncEpoch) up = nowUtc() - bootEpoch;
  char run[32];
  fmtUptime(up, run, sizeof(run));
  String s = "up=" + String(run) + "&sec=" + String(up);
  if (bootKnown) {
    char b[24];
    epochToStr(bootEpoch + UTC_OFFSET_SEC, b, sizeof(b));
    s += "&boot=" + String(b);
  } else {
    s += "&boot=未对时";
  }
  server.send(200, "text/plain", s);
}

void handleLog() {
  String s = "";
  s.reserve(LOG_N * 80);
  uint8_t start = (evCount < LOG_N) ? 0 : evNext;
  for (uint8_t k = 0; k < evCount; k++) {
    s += evLog[(start + k) % LOG_N];
    s += "\n";
  }
  server.send(200, "text/plain", s);
}

void handleState() {
  char tb[10], run[32], boot[28], out[120];
  if (syncEpoch) {
    uint32_t t = nowLocal();
    sprintf(tb, "%02u:%02u:%02u", (unsigned)((t / 3600) % 24), (unsigned)((t / 60) % 60), (unsigned)(t % 60));
  } else {
    strcpy(tb, "--:--:--");
  }
  uint32_t up = syncEpoch ? (nowUtc() - bootEpoch) : millis() / 1000UL;
  fmtUptime(up, run, sizeof(run));
  if (bootKnown) epochToStr(bootEpoch + UTC_OFFSET_SEC, boot, sizeof(boot));
  else           strcpy(boot, "未对时");

  snprintf(out, sizeof(out), "%s|%s|%u|%s|%s",
           syncEpoch ? "SYNC" : "NOSYNC", tb,
           (unsigned)WiFi.softAPgetStationNum(), run, boot);
  server.send(200, "text/plain", out);
}

void handleGetTime() {
  if (syncEpoch == 0) { server.send(200, "text/plain", "--:--:--"); return; }
  uint32_t t = nowLocal();
  char buf[16];
  sprintf(buf, "%02u:%02u:%02u", (unsigned)((t / 3600) % 24), (unsigned)((t / 60) % 60), (unsigned)(t % 60));
  server.send(200, "text/plain", buf);
}

void handleNotFound() {
  server.sendHeader("Location", "http://192.168.4.1/", true);
  server.send(302, "text/plain", "redirect");
}

String slotStatus(uint8_t i) {
  if (!slots[i].enable) return String("未启用");
  if (syncEpoch == 0)   return String("已启用·设备时间未同步（打开本页面自动同步）");
  char b[128];
  uint32_t now = nowLocal();
  uint32_t day = now / 86400UL;
  uint32_t target = day * 86400UL + (uint32_t)slots[i].hour * 3600UL + (uint32_t)slots[i].minute * 60UL;
  if (firedDay[i] == day && target <= now) {
    sprintf(b, "今天已执行·下次明天%02u:%02u", (unsigned)slots[i].hour, (unsigned)slots[i].minute);
  } else if (target > now) {
    sprintf(b, "已启用·今天%02u:%02u执行", (unsigned)slots[i].hour, (unsigned)slots[i].minute);
  } else if (now - target <= CATCH_UP_SEC) {
    sprintf(b, "已到点·正在补执行");
  } else {
    sprintf(b, "已启用·今天%02u:%02u已过·明天执行", (unsigned)slots[i].hour, (unsigned)slots[i].minute);
  }
  String r = String(b);
  if (lastResult[i][0]) r += String(" · ") + lastResult[i];
  return r;
}

void handleGet() {
  String s = "";
  s.reserve(720);
  char tbuf[8];
  for (uint8_t i = 0; i < SLOT_COUNT; i++) {
    sprintf(tbuf, "%02u:%02u", (unsigned)slots[i].hour, (unsigned)slots[i].minute);
    s += "k" + String(i) + "=" + String(slots[i].kind);
    s += "&g" + String(i) + "=" + String(slots[i].arg);
    s += "&e" + String(i) + "=" + String(slots[i].enable ? 1 : 0);
    s += "&t" + String(i) + "=" + tbuf;
    s += "&d" + String(i) + "=" + slotStatus(i) + "&";
  }
  server.send(200, "text/plain", s);
}

void handleSave() {
  for (uint8_t i = 0; i < SLOT_COUNT; i++) {
    int k = server.arg("k" + String(i)).toInt();
    int g = server.arg("g" + String(i)).toInt();
    int e = server.arg("e" + String(i)).toInt();
    if (k < 0 || k > 2) k = 0;
    if (g < 0 || g > 255) g = AC_ARG_ON(GREE_COOL, 26);
    if (k == 1 && (uint8_t)g >= customCount) { k = 0; g = AC_ARG_ON(GREE_COOL, 26); }
    if (k == 2 && (uint8_t)g >= rawCount)     { k = 0; g = AC_ARG_ON(GREE_COOL, 26); }
    slots[i].kind = (uint8_t)k;
    slots[i].arg  = (uint8_t)g;
    slots[i].enable = e ? 1 : 0;

    String tv = server.arg("t" + String(i));
    int pos = tv.indexOf(':');
    int hh = 0, mm = 0;
    if (pos > 0) {
      hh = tv.substring(0, pos).toInt();
      mm = tv.substring(pos + 1).toInt();
    }
    slots[i].hour   = (hh >= 0 && hh <= 23) ? hh : 0;
    slots[i].minute = (mm >= 0 && mm <= 59) ? mm : 0;
  }
  saveSlots();
  for (uint8_t i = 0; i < SLOT_COUNT; i++) { firedDay[i] = 0; lastResult[i][0] = 0; }
  Serial.println("[设置] 定时设置已保存（今天已执行标记已清除）");
  {
    uint8_t on = 0;
    String dt = "";
    for (uint8_t i = 0; i < SLOT_COUNT; i++) {
      if (!slots[i].enable) continue;
      on++;
      if (on <= 3) {
        char tb[10];
        sprintf(tb, "%02u:%02u", (unsigned)slots[i].hour, (unsigned)slots[i].minute);
        if (on > 1) dt += "/";
        dt += tb;
      }
    }
    logEv("保存定时 启用" + String(on) + "条 " + dt + (eepromOk ? "" : " 存储失败"));
  }

  String s = "fs=" + String(eepromOk ? 1 : 0);
  char tbuf[8];
  for (uint8_t i = 0; i < SLOT_COUNT; i++) {
    sprintf(tbuf, "%02u:%02u", (unsigned)slots[i].hour, (unsigned)slots[i].minute);
    s += "&k" + String(i) + "=" + String(slots[i].kind);
    s += "&g" + String(i) + "=" + String(slots[i].arg);
    s += "&e" + String(i) + "=" + String(slots[i].enable ? 1 : 0);
    s += "&t" + String(i) + "=" + tbuf;
  }
  server.send(200, "text/plain", s);
}

void handleRunRow() {
  uint8_t i = server.arg("i").toInt();
  if (i >= SLOT_COUNT) { server.send(200, "text/plain", "ERR"); return; }
  int k = server.hasArg("k") ? server.arg("k").toInt() : (int)slots[i].kind;
  int g = server.hasArg("g") ? server.arg("g").toInt() : (int)slots[i].arg;
  if (k < 0 || k > 2 || g < 0 || g > 255) { server.send(200, "text/plain", "ERR"); return; }
  bool ok = execKindArg((uint8_t)k, (uint8_t)g);
  logEv(String("测试 第") + String(i + 1) + "条 " + kindArgName((uint8_t)k, (uint8_t)g) + (ok ? "" : " 失败"));
  server.send(200, "text/plain", ok ? "OK" : "ERR");
}

void handleCtl() {
  int k = server.arg("k").toInt();
  int g = server.arg("g").toInt();
  if (k < 0 || k > 2 || g < 0 || g > 255) { server.send(200, "text/plain", "ERR"); return; }
  bool ok = execKindArg((uint8_t)k, (uint8_t)g);
  logEv(String("测试 ") + kindArgName((uint8_t)k, (uint8_t)g) + (ok ? "" : " 失败"));
  server.send(200, "text/plain", ok ? "OK" : "ERR");
}

void handleAc() {
  if (learning) { learning = false; learnState = 0; irrecv.disableIRIn(); }
  if (rawState == 1) { irrecv.disableIRIn(); rawState = 0; rawPendN = 0; logEv("整段录制被手动发射打断"); }
  int p = server.hasArg("p") ? server.arg("p").toInt() : 1;
  int m = server.hasArg("m") ? server.arg("m").toInt() : 1;
  int t = server.hasArg("t") ? server.arg("t").toInt() : 26;
  int f = server.hasArg("f") ? server.arg("f").toInt() : 0;
  if (m < 0) m = 0;
  if (m > 4) m = 4;
  if (t < 16) t = 16;
  if (t > 30) t = 30;
  if (f < 0) f = 0;
  if (f > 3) f = 3;
  bool power = (p != 0);
  greeRun((uint8_t)m, (uint8_t)t, (uint8_t)f, power);
  String msg = power ? (String("已发送 ") + greeModeName((uint8_t)m) + " " + String(t) + " 度")
                     : String("已发送 关机");
  logEv(msg);
  server.send(200, "text/plain; charset=utf-8", msg);
}

void handleStatus() {
  server.send(200, "text/plain", String(WiFi.softAPgetStationNum()));
}

void handleApoff() {
  server.send(200, "text/plain", "OK");
  delay(500);
  Serial.println("[省电] 关闭热点");
  dnsServer.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  system_update_cpu_freq(80);
}

bool ssidValid(const char *p) {
  size_t n = strlen(p);
  if (n < 1 || n > AP_SSID_MAX) return false;
  for (size_t i = 0; i < n; i++) {
    if ((uint8_t)p[i] < 32 || (uint8_t)p[i] == 127) return false;
  }
  return true;
}

void loadApSsid() {
  apSsidPending = false;
  strcpy(apSsid, AP_SSID);
  strcpy(apSsidBak, AP_SSID);
  if (!LittleFS.exists(AP_SSID_FILE)) return;
  File f = LittleFS.open(AP_SSID_FILE, "r");
  if (!f) return;
  char buf[2 * (AP_SSID_MAX + 2)];
  size_t n = f.read((uint8_t *)buf, sizeof(buf) - 1);
  f.close();
  buf[n] = 0;

  char *sec = strchr(buf, '\n');
  if (sec) *sec++ = 0;
  size_t l = strlen(buf);
  while (l > 0 && (buf[l - 1] == '\r' || buf[l - 1] == ' ')) buf[--l] = 0;
  if (!ssidValid(buf)) return;
  strcpy(apSsid, buf);

  if (!sec) return;
  size_t l2 = strlen(sec);
  while (l2 > 0 && (sec[l2 - 1] == '\r' || sec[l2 - 1] == '\n' || sec[l2 - 1] == ' ')) sec[--l2] = 0;
  if (!ssidValid(sec)) return;
  strcpy(apSsidBak, sec);
  apSsidPending = true;
  apSsidDeadline = millis() + AP_BACK_MS;
}

bool saveApSsid(bool pending) {
  File f = LittleFS.open(AP_SSID_FILE, "w");
  if (!f) return false;
  f.print(apSsid);
  if (pending) { f.print("\n"); f.print(apSsidBak); }
  f.close();
  return true;
}

void handleApSsid() {
  server.send(200, "text/plain; charset=utf-8", apSsid);
}

void handleSetApSsid() {
  String nm = server.arg("nm");
  nm.trim();
  if (!ssidValid(nm.c_str())) {
    server.send(200, "text/plain; charset=utf-8", "名字要 1～32 字节（中文最多 10 个字）");
    return;
  }
  if (nm == String(apSsid)) {
    server.send(200, "text/plain; charset=utf-8", "新名字和现在的一样");
    return;
  }
  strcpy(apSsidBak, apSsid);
  strcpy(apSsid, nm.c_str());
  if (!saveApSsid(true)) {
    strcpy(apSsid, apSsidBak);
    server.send(200, "text/plain; charset=utf-8", "写 flash 失败，名字没改");
    return;
  }
  logEv("热点名称已修改，设备重启后用新名字连接");
  server.send(200, "text/plain; charset=utf-8", "OK");
  delay(600);
  ESP.restart();
}

void handleResetApSsid() {
  if (strcmp(apSsid, AP_SSID) == 0) {
    server.send(200, "text/plain; charset=utf-8", "已经是默认名字了");
    return;
  }
  strcpy(apSsidBak, apSsid);
  strcpy(apSsid, AP_SSID);
  if (!saveApSsid(false)) {
    strcpy(apSsid, apSsidBak);
    server.send(200, "text/plain; charset=utf-8", "写 flash 失败，名字没改");
    return;
  }
  logEv("热点名称已恢复默认 ESP8266，设备重启中");
  server.send(200, "text/plain; charset=utf-8", "OK");
  delay(600);
  ESP.restart();
}

bool pwValid(const char *p) {
  size_t n = strlen(p);
  if (n < AP_PW_MIN || n > AP_PW_MAX) return false;
  for (size_t i = 0; i < n; i++) {
    if (p[i] < 32 || p[i] > 126) return false;
  }
  return true;
}

void loadApPass() {
  apPwPending = false;
  strcpy(apPass, AP_PASSWORD);
  strcpy(apPassBak, AP_PASSWORD);
  if (!LittleFS.exists(AP_PW_FILE)) return;
  File f = LittleFS.open(AP_PW_FILE, "r");
  if (!f) return;
  char buf[2 * (AP_PW_MAX + 2)];
  size_t n = f.read((uint8_t *)buf, sizeof(buf) - 1);
  f.close();
  buf[n] = 0;

  char *sec = strchr(buf, '\n');
  if (sec) *sec++ = 0;
  size_t l = strlen(buf);
  while (l > 0 && (buf[l - 1] == '\r' || buf[l - 1] == ' ')) buf[--l] = 0;
  if (!pwValid(buf)) return;
  strcpy(apPass, buf);

  if (!sec) return;
  size_t l2 = strlen(sec);
  while (l2 > 0 && (sec[l2 - 1] == '\r' || sec[l2 - 1] == '\n' || sec[l2 - 1] == ' ')) sec[--l2] = 0;
  if (!pwValid(sec)) return;
  strcpy(apPassBak, sec);
  apPwPending = true;
  apPwDeadline = millis() + AP_BACK_MS;
}

bool saveApPass(bool pending) {
  File f = LittleFS.open(AP_PW_FILE, "w");
  if (!f) return false;
  f.print(apPass);
  if (pending) { f.print("\n"); f.print(apPassBak); }
  f.close();
  return true;
}

void apCfgTick() {
  if (!apPwPending && !apSsidPending) return;
  static uint32_t lastChk = 0;
  uint32_t nowMs = millis();
  if (nowMs - lastChk < 1000) return;
  lastChk = nowMs;
  if (WiFi.softAPgetStationNum() > 0) {
    if (apPwPending)   { apPwPending  = false; saveApPass(false); }
    if (apSsidPending) { apSsidPending = false; saveApSsid(false); }
    Serial.println("[热点] 新名字/新密码已确认可用");
    return;
  }
  bool pwDue = apPwPending   && (int32_t)(millis() - apPwDeadline)   >= 0;
  bool nmDue = apSsidPending && (int32_t)(millis() - apSsidDeadline) >= 0;
  if (!pwDue && !nmDue) return;
  apPwPending = false;
  apSsidPending = false;
  if (pwDue) { strcpy(apPass, apPassBak); saveApPass(false); }
  if (nmDue) { strcpy(apSsid, apSsidBak); saveApSsid(false); }
  logEv("2 分钟内没有设备连上，已退回原来的热点名字和密码");
  Serial.println("[热点] 2 分钟内没人连上，退回原来的名字/密码并重启");
  delay(300);
  ESP.restart();
}

void handleApPw() {
  server.send(200, "text/plain; charset=utf-8", apPass);
}

void handleApCfg() {
  String s = apSsid;
  s += "\n";
  s += apPass;
  server.send(200, "text/plain; charset=utf-8", s);
}

void handleSetApPw() {
  String pw = server.arg("pw");
  pw.trim();
  if (!pwValid(pw.c_str())) {
    server.send(200, "text/plain; charset=utf-8", "密码要 8～63 位字母/数字/英文符号");
    return;
  }
  if (pw == String(apPass)) {
    server.send(200, "text/plain; charset=utf-8", "新密码和现在的一样");
    return;
  }
  strcpy(apPassBak, apPass);
  strcpy(apPass, pw.c_str());
  if (!saveApPass(true)) {
    strcpy(apPass, apPassBak);
    server.send(200, "text/plain; charset=utf-8", "写 flash 失败，密码没改");
    return;
  }
  logEv("热点密码已修改，设备重启后用新密码连接");
  server.send(200, "text/plain; charset=utf-8", "OK");
  delay(600);
  ESP.restart();
}

void handleResetApPw() {
  if (strcmp(apPass, AP_PASSWORD) == 0) {
    server.send(200, "text/plain; charset=utf-8", "已经是默认密码了");
    return;
  }
  strcpy(apPassBak, apPass);
  strcpy(apPass, AP_PASSWORD);
  if (!saveApPass(false)) {
    strcpy(apPass, apPassBak);
    server.send(200, "text/plain; charset=utf-8", "写 flash 失败，密码没改");
    return;
  }
  logEv("热点密码已恢复默认 12312312，设备重启中");
  server.send(200, "text/plain; charset=utf-8", "OK");
  delay(600);
  ESP.restart();
}

void handleActList() {
  String s = "";
  s.reserve(600);
  s += "0|ac|空调（选模式 + 温度）\n";
  for (uint8_t i = 0; i < customCount; i++) {
    s += "1|" + String(i) + "|";
    s += (cmds[i].name[0] == 0) ? "未命名" : cmds[i].name;
    s += "\n";
  }
  for (uint8_t i = 0; i < rawCount; i++) {
    s += "2|" + String(i) + "|";
    s += raws[i].name;
    s += "\n";
  }
  server.send(200, "text/plain; charset=utf-8", s);
}

void handleActions() {
  String s = "";
  for (uint8_t i = 0; i < customCount; i++) {

    s += (cmds[i].name[0] == 0) ? "未命名" : cmds[i].name;
    s += "\n";
  }
  server.send(200, "text/plain", s);
}

void handleLearn() {
  startLearn();
  server.send(200, "text/plain", "OK");
}

void handleLearnPoll() {
  if (learnState == 2)      server.send(200, "text/plain", "CAP:" + String(pending.segCount));
  else if (learnState == 1) server.send(200, "text/plain", "WAIT");
  else                      server.send(200, "text/plain", "IDLE");
}

void handleLearnCancel() {
  stopLearn();
  server.send(200, "text/plain", "OK");
}

void handleLearnSave() {
  if (learnState != 2 || pending.segCount == 0) { server.send(200, "text/plain", "ERR"); return; }

  String nm = server.arg("name");
  nm.trim();

  if (customCount >= MAX_CMD) {
    if (rawCount >= RAW_COUNT) { server.send(200, "text/plain", "FULL"); return; }
    if (nm.length() == 0) nm = "指令" + String(rawCount + 1);
    nm = utf8Truncate(nm, 31);
    char df[16];
    rawDataName(rawCount, df, sizeof(df));
    if (LittleFS.exists(df)) LittleFS.remove(df);
    File f = LittleFS.open(df, "w");
    if (!f) { server.send(200, "text/plain", "ERR"); return; }
    uint8_t hdr[RAW_HDR_LEN];
    memset(hdr, 0, sizeof(hdr));
    memcpy(hdr, "RAW4", 4);
    uint32_t ts = pending.segCount;
    uint16_t ds = 1;
    memcpy(hdr + 4, &ts, 4);
    memcpy(hdr + 8, &ds, 2);
    f.write(hdr, sizeof(hdr));

    for (uint16_t k = 0; k < pending.segCount; k++) {
      uint32_t v = pending.segs[k];
      f.write((const uint8_t *)&v, 4);
    }
    f.close();

    RawScene &r = raws[rawCount];
    memset(r.name, 0, sizeof(r.name));
    memcpy(r.name, nm.c_str(), nm.length());
    r.durSec = 1;
    r.totalSeg = pending.segCount;
    r.used = true;
    rawCount++;
    saveRawIdx();

    learnState = 0;
    learning = false;
    Serial.print("[学习] 单条已满，转存到整段录制：");
    Serial.println(nm);
    logEv("单条已满，转存整段录制 " + nm);
    server.send(200, "text/plain", "OK_RAW");
    return;
  }

  if (nm.length() == 0) nm = "指令" + String(customCount + 1);
  nm = utf8Truncate(nm, 47);

  CustomCmd &c = cmds[customCount];
  memset(c.name, 0, sizeof(c.name));
  memcpy(c.name, nm.c_str(), nm.length());
  c.segCount = pending.segCount;
  memcpy(c.segs, pending.segs, pending.segCount * 2);
  c.used = true;
  customCount++;
  learnState = 0;
  learning = false;
  saveCmds();
  Serial.print("[学习] 已保存自定义指令：");
  Serial.println(nm);
  server.send(200, "text/plain", "OK");
}

void handleDel() {
  uint8_t idx = server.arg("i").toInt();
  if (idx >= customCount) { server.send(200, "text/plain", "ERR"); return; }
  for (uint8_t i = idx; i + 1 < customCount; i++) cmds[i] = cmds[i + 1];
  customCount--;
  memset(&cmds[customCount], 0, sizeof(CustomCmd));

  for (uint8_t s = 0; s < SLOT_COUNT; s++) {
    if (slots[s].kind != 1) continue;
    if (slots[s].arg == idx) { slots[s].kind = 0; slots[s].arg = AC_ARG_ON(GREE_COOL, 26); slots[s].enable = 0; }
    else if (slots[s].arg > idx) slots[s].arg--;
  }
  saveSlots();
  for (uint8_t s = 0; s < SLOT_COUNT; s++) firedDay[s] = 0;
  saveCmds();
  Serial.println("[学习] 已删除一条自定义指令");
  server.send(200, "text/plain", "OK");
}

void handleRename() {
  uint8_t idx = server.arg("i").toInt();
  if (idx >= customCount) { server.send(200, "text/plain", "ERR_IDX"); return; }
  String nm = server.arg("name");
  nm.trim();
  if (nm.length() == 0) { server.send(200, "text/plain", "ERR_EMPTY"); return; }
  nm = utf8Truncate(nm, 47);
  memset(cmds[idx].name, 0, sizeof(cmds[idx].name));
  memcpy(cmds[idx].name, nm.c_str(), nm.length());
  saveCmds();
  logEv("改名 第" + String(idx + 1) + "条 → " + nm);
  Serial.print("[学习] 改名：");
  Serial.println(nm);
  server.send(200, "text/plain", "OK");
}

void handleRawStart() {
  uint16_t sec = server.arg("s").toInt();
  if (sec == 0) sec = 60;
  rawStart(sec);
  server.send(200, "text/plain", "OK");
}

void handleRawStop() {
  if (rawState == 1) rawStop();
  server.send(200, "text/plain", "OK");
}

void handleRawPoll() {
  char b[40];
  if (rawState == 1)      snprintf(b, sizeof(b), "REC:%u|%u", (unsigned)(rawTotalSeg / RAW_SEG_PER_KEY), (unsigned)rawTotalSeg);
  else if (rawState == 2) snprintf(b, sizeof(b), "DONE:%u|%u", (unsigned)(rawTotalSeg / RAW_SEG_PER_KEY), (unsigned)rawTotalSeg);
  else                    strcpy(b, "IDLE");
  server.send(200, "text/plain", b);
}

void handleRawSave() {
  if (rawState != 2 || rawTotalSeg < 40) { server.send(200, "text/plain", "ERR_NONE"); return; }
  if (rawCount >= RAW_COUNT)             { server.send(200, "text/plain", "ERR_FULL"); return; }
  if (!LittleFS.exists(RAW_TMP_FILE))    { server.send(200, "text/plain", "ERR_NONE"); return; }

  String nm = server.arg("name");
  nm.trim();
  if (nm.length() == 0) nm = "整段" + String(rawCount + 1);
  nm = utf8Truncate(nm, 31);

  char df[16];
  rawDataName(rawCount, df, sizeof(df));
  if (LittleFS.exists(df)) LittleFS.remove(df);
  if (!LittleFS.rename(RAW_TMP_FILE, df)) {
    Serial.println("[RAW] 改名失败，保存不成功");
    server.send(200, "text/plain", "ERR_RENAME");
    return;
  }

  RawScene &r = raws[rawCount];
  memset(r.name, 0, sizeof(r.name));
  memcpy(r.name, nm.c_str(), nm.length());
  r.durSec = rawDurSec;
  r.totalSeg = rawTotalSeg;
  r.used = true;
  rawCount++;
  rawState = 0;

  saveRawIdx();
  logEv("保存整段录制 " + nm + "（" + String(r.totalSeg) + "段）");
  Serial.print("[RAW] 已保存：");
  Serial.println(nm);
  server.send(200, "text/plain", "OK");
}

void handleRawCancel() {
  if (rawState == 1) rawStop();
  rawState = 0;
  rawPendN = 0;
  rawTotalSeg = 0;
  if (LittleFS.exists(RAW_TMP_FILE)) LittleFS.remove(RAW_TMP_FILE);
  server.send(200, "text/plain", "OK");
}

void handleRawList() {
  String s = "";
  s.reserve(rawCount * 56 + 8);
  for (uint8_t i = 0; i < rawCount; i++) {
    s += raws[i].name;
    s += "|";
    s += String(raws[i].durSec);
    s += "|";
    s += String((uint32_t)raws[i].totalSeg / RAW_SEG_PER_KEY);
    s += "|";
    s += String(raws[i].totalSeg);
    s += "\n";
  }
  server.send(200, "text/plain", s);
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

  logEv("重放整段 " + String(raws[i].name));
  Serial.print("[RAW] 重放：");
  Serial.print(raws[i].name);
  Serial.print("，共 ");
  Serial.print(n);
  Serial.println(" 段");

  irsend.enableIROut(IR_FREQ);
  uint32_t sent = 0;
  while (sent < n) {
    uint16_t want = (n - sent > PLAY_BUF_SEG) ? (uint16_t)PLAY_BUF_SEG : (uint16_t)(n - sent);
    size_t got = f.read((uint8_t *)buf, (size_t)want * 4) / 4;
    if (got == 0) break;
    for (uint16_t k = 0; k < got; k++) {
      uint32_t us = buf[k];
      if (((sent + k) & 1) == 0) {
        irsend.mark((uint16_t)(us > 65535UL ? 65535UL : us));
      } else {
        irsend.space(us);
      }
    }
    sent += got;
  }
  irsend.space(0);
  free(buf);
  f.close();
  Serial.println("[RAW] 重放完成");
  return true;
}

void handleRawPlay() {
  uint8_t i = server.arg("i").toInt();
  if (i >= rawCount || !raws[i].used) { server.send(200, "text/plain", "ERR"); return; }
  if (learning) { learning = false; learnState = 0; irrecv.disableIRIn(); }
  if (rawState == 1) rawStop();
  server.send(200, "text/plain", "OK");
  playRawScene(i);
}

void handleRawDel() {
  uint8_t i = server.arg("i").toInt();
  if (i >= rawCount) { server.send(200, "text/plain", "ERR"); return; }

  char df[16], nf[16];
  for (uint8_t k = i; k + 1 < rawCount; k++) {
    raws[k] = raws[k + 1];
    rawDataName(k, df, sizeof(df));
    rawDataName(k + 1, nf, sizeof(nf));
    if (LittleFS.exists(df)) LittleFS.remove(df);
    if (LittleFS.exists(nf)) LittleFS.rename(nf, df);
  }
  rawDataName(rawCount - 1, df, sizeof(df));
  if (LittleFS.exists(df)) LittleFS.remove(df);
  rawCount--;
  memset(&raws[rawCount], 0, sizeof(RawScene));
  saveRawIdx();
  logEv("删除整段录制 第" + String(i + 1) + "条");
  server.send(200, "text/plain", "OK");
}

void handleRawRename() {
  uint8_t i = server.arg("i").toInt();
  if (i >= rawCount) { server.send(200, "text/plain", "ERR_IDX"); return; }
  String nm = server.arg("name");
  nm.trim();
  if (nm.length() == 0) { server.send(200, "text/plain", "ERR_EMPTY"); return; }
  nm = utf8Truncate(nm, 31);
  memset(raws[i].name, 0, sizeof(raws[i].name));
  memcpy(raws[i].name, nm.c_str(), nm.length());
  saveRawIdx();
  logEv("整段改名 第" + String(i + 1) + "段 → " + nm);
  Serial.print("[录制] 改名：");
  Serial.println(nm);
  server.send(200, "text/plain", "OK");
}

void handleCap() {
  uint32_t rawKeyN = 0;
  for (uint8_t i = 0; i < rawCount; i++) rawKeyN += (uint32_t)raws[i].totalSeg / RAW_SEG_PER_KEY;
  uint16_t rawKeyMax = (uint32_t)(RAW_COUNT * RAW_MAX_SEG) / RAW_SEG_PER_KEY;
  char b[56];
  snprintf(b, sizeof(b), "%u|%u|%u|%u|%u",
           (unsigned)MAX_CMD, (unsigned)customCount,
           (unsigned)rawKeyMax, (unsigned)rawKeyN,
           (unsigned)(RAW_MAX_SEG / RAW_SEG_PER_KEY));
  server.send(200, "text/plain", b);
}

void checkSchedule() {
  if (syncEpoch == 0) return;
  uint32_t t = nowLocal();
  uint32_t day = t / 86400UL;
  for (uint8_t i = 0; i < SLOT_COUNT; i++) {
    if (!slots[i].enable) continue;
    if (firedDay[i] == day) continue;
    uint32_t target = day * 86400UL + (uint32_t)slots[i].hour * 3600UL + (uint32_t)slots[i].minute * 60UL;
    if (t < target) continue;
    if (t - target > CATCH_UP_SEC) continue;

    firedDay[i] = day;
    bool ok = execSlot(i);
    uint32_t late = t - target;
    if (ok) {
      snprintf(lastResult[i], sizeof(lastResult[i]), "已发射 %02u:%02u", (unsigned)slots[i].hour, (unsigned)slots[i].minute);
      logEv("第" + String(i + 1) + "条 到点" + (late > 60 ? "(补执行) " : " ") + slotName(i));
    } else {
      snprintf(lastResult[i], sizeof(lastResult[i]), "到点但动作无效!");
      logEv("第" + String(i + 1) + "条 到点但动作无效，没发射");
    }
    Serial.print("[定时] 第");
    Serial.print(i + 1);
    Serial.print("条 ");
    Serial.print(ok ? "已发射 " : "动作无效 ");
    Serial.print(slotName(i));
    Serial.print(" 迟到");
    Serial.print(late);
    Serial.println("s");
  }
}

void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println();
  Serial.println("空调定时控制器启动...");

  if (LittleFS.begin()) {
    loadCmds();
    loadRaws();
    loadApPass();
    loadApSsid();
  } else {
    Serial.println("[警告] LittleFS 挂载失败，自定义指令断电会丢失（检查开发板是否选 4MB Flash）");
  }

  loadSlots();
  logEv("设备上电启动");
  if (apPwPending)   logEv(String("热点密码刚改成 ") + apPass + "，2 分钟内没设备连上会自动退回");
  if (apSsidPending) logEv(String("热点名字刚改成 ") + apSsid + "，2 分钟内没设备连上会自动退回");

  irsend.begin();
  irrecv.disableIRIn();

  bool apOK = WiFi.softAP(apSsid, apPass, 1, 0, 4);
  Serial.print("热点已开启：");
  Serial.println(apSsid);
  Serial.print("热点密码：");
  Serial.println(apPass);
  if (!apOK) Serial.println("[警告] 热点启动失败（密码需 8~63 位，名字 1~32 字节）");
  Serial.println("管理地址：http://192.168.4.1");
  Serial.print("自定义指令：");
  Serial.print(customCount);
  Serial.print(" 条；整段录制：");
  Serial.print(rawCount);
  Serial.println(" 段");

  dnsServer.start(53, "*", IPAddress(192, 168, 4, 1));

  server.on("/",           handleRoot);
  server.on("/settime",    handleSetTime);
  server.on("/gettime",    handleGetTime);
  server.on("/uptime",     handleUptime);
  server.on("/get",        handleGet);
  server.on("/save",       handleSave);
  server.on("/ctl",        handleCtl);
  server.on("/runrow",     handleRunRow);
  server.on("/actlist",    handleActList);
  server.on("/ac",         handleAc);
  server.on("/status",     handleStatus);
  server.on("/apoff",      handleApoff);
  server.on("/appw",       handleApPw);
  server.on("/apcfg",      handleApCfg);
  server.on("/setappw",    handleSetApPw);
  server.on("/resetappw",  handleResetApPw);
  server.on("/apssid",     handleApSsid);
  server.on("/setapssid",  handleSetApSsid);
  server.on("/resetapssid",handleResetApSsid);
  server.on("/actions",    handleActions);
  server.on("/learn",      handleLearn);
  server.on("/learnpoll",  handleLearnPoll);
  server.on("/learnsave",  handleLearnSave);
  server.on("/learncancel",handleLearnCancel);
  server.on("/del",        handleDel);
  server.on("/rename",     handleRename);
  server.on("/rawstart",   handleRawStart);
  server.on("/rawstop",    handleRawStop);
  server.on("/rawpoll",    handleRawPoll);
  server.on("/rawsave",    handleRawSave);
  server.on("/rawcancel",  handleRawCancel);
  server.on("/rawlist",    handleRawList);
  server.on("/rawplay",    handleRawPlay);
  server.on("/rawdel",     handleRawDel);
  server.on("/rawrename",  handleRawRename);
  server.on("/cap",        handleCap);
  server.on("/state",      handleState);
  server.on("/log",        handleLog);

  server.on("/generate_204", []() { server.send(204, "text/plain", ""); });
  server.on("/hotspot-detect.html", []() {
    server.send(200, "text/html", "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>");
  });
  server.onNotFound(handleNotFound);
  server.begin();
  Serial.println("网页服务已启动，等待手机连接...");
}

void loop() {
  dnsServer.processNextRequest();
  server.handleClient();
  learnLoop();
  rawLoop();
  checkSchedule();
  apCfgTick();
  delay(2);
}
