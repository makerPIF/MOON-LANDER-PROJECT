
/* ══════════════════════════════════════════════════════════════
   SRC LANDER PROJECT · 달 착륙선 하강 카메라 + 미션 관제소 · ESP32-CAM (AI-Thinker)
   PUMPKIN IDEA FACTORY MAKERSPACE · 생성 : 2026-11-30
   하강 영상 기록 + 실시간 스트림 + 텔레메트리 동기 저장
   ──────────────────────────────────────────────────────────────
   보드 설정 : AI Thinker ESP32-CAM · PSRAM Enabled · Partition "Huge APP"
   arduino-esp32 2.0.x / 3.0.x 모두 컴파일되도록 작성 · 추가 라이브러리 없음

   동작
     · 부팅 후 계속 촬영하며 PSRAM 링버퍼에 최근 PREROLL_MS 만큼 보관 (프리롤)
     · 나노가 "$EV,..,DESC" (줄 하강 시작) 또는 DEP 를 보내면 → 프리롤부터 microSD 에 기록 시작
     · "$EV,..,SAFE" 수신 후 POST_MS 더 찍고 기록 종료 (최대 MAX_REC_MS)
     · 각 프레임에 그 순간의 고도·하강속도·상태를 함께 기록 (index.csv)
     · 고도가 LAMP_CM 이하이면 플래시 LED(GPIO4)를 착륙등으로 켠다

   저장 구조  /ELEDA/F0001/video.mjpeg · index.csv · tel.csv
     영상 변환 : ffmpeg -f mjpeg -framerate 12 -i video.mjpeg out.mp4

   핀
     microSD 1-bit 모드 : GPIO14 CLK · GPIO15 CMD · GPIO2 D0
     나노 링크 RX       : GPIO3 (U0RXD)  ← 나노 D1(TX) 10k/20k 분압 (5 V → 3.3 V)
     디버그 출력        : GPIO1 (U0TXD)
     업로드할 때는 나노 링크선을 뽑는다.

   접속 : Wi-Fi "SRC-ELEDA"  →  http://192.168.4.1
          192.168.4.1        = 달 착륙 미션 관제소 (영상분석 · GNC · 코드 생성)
          192.168.4.1/basic  = 간단 화면 · /serial = 나노 시리얼 줄 (관제소 시리얼 창)
          관제소는 이 펌웨어 안에 들어 있어 인터넷 없이 카메라 Wi-Fi 만으로 동작한다.
   ══════════════════════════════════════════════════════════════ */
#include "esp_camera.h"
#include <WiFi.h>
#include "esp_wifi.h"
#include "esp_http_server.h"
#include "FS.h"
#include "SD_MMC.h"

// ── 사용자 설정 ─────────────────────────────────────────
const char *AP_SSID = "SRC-ELEDA";
const char *AP_PASS = "eleda2026";
const int   AP_CH   = 6;

const framesize_t REC_SIZE = FRAMESIZE_VGA;
const int   REC_QUAL   = 12;              // JPEG (낮을수록 고화질·큰 파일)
const int   REC_FPS    = 12;               // 목표 촬영 주기
const uint32_t PREROLL_MS = 2500;        // 기록 시작 이전 몇 ms 를 영상에 포함할지
const uint32_t POST_MS    = 4000;           // SAFE 이후 추가 기록
const uint32_t MAX_REC_MS = 300000;         // 안전 상한
const bool  CAM_VFLIP  = true;
const bool  CAM_HMIRROR= false;
const int   LAMP_CM    = 80;            // 이 고도 이하에서 착륙등 (0 = 사용 안 함)
const int   LAMP_DUTY  = 120;          // 0~255 (최대 약 200 mA 소모)

// ── AI-Thinker 핀맵 ─────────────────────────────────────
#define PWDN_GPIO_NUM 32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 0
#define SIOD_GPIO_NUM 26
#define SIOC_GPIO_NUM 27
#define Y9_GPIO_NUM 35
#define Y8_GPIO_NUM 34
#define Y7_GPIO_NUM 39
#define Y6_GPIO_NUM 36
#define Y5_GPIO_NUM 21
#define Y4_GPIO_NUM 19
#define Y3_GPIO_NUM 18
#define Y2_GPIO_NUM 5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM 23
#define PCLK_GPIO_NUM 22
#define LAMP_PIN 4
#define STATUS_LED 33          // 반전 논리

// ── 링버퍼 ──────────────────────────────────────────────
#define N_SLOT    40
#define SLOT_MAX  (56 * 1024)
enum { S_EMPTY = 0, S_READY, S_FILL, S_PEND };
struct Tel { char st[12]; float d; float v; uint16_t vbat; uint16_t vsrv; int16_t leg; };
struct Slot { uint8_t *buf; uint32_t len, t, seq; volatile uint8_t st; Tel tel; };
Slot slots[N_SLOT];
volatile int head = -1;
uint32_t seqNo = 0;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
QueueHandle_t frameQ, telQ;

// ── 공유 상태 ───────────────────────────────────────────
volatile bool recReq = false, recording = false, sdOK = false;
volatile uint32_t recStart = 0, stopAt = 0, framesRec = 0, dropped = 0, bytesRec = 0;
volatile uint32_t capFrames = 0, capIntervalMs = 0;
Tel tel = {"BOOT", -1, 0, 0, 0, -1};
volatile uint32_t lastTelMs = 0;
char flightDir[24] = "";
int  flightNo = 0;

uint8_t *liveBuf = nullptr; volatile uint32_t liveLen = 0, liveSeq = 0;
SemaphoreHandle_t liveMtx;
volatile int streamClients = 0;

httpd_handle_t webSrv = NULL, strmSrv = NULL;

// ── 램프 (2.x / 3.x 호환) ───────────────────────────────
static void lampInit() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(LAMP_PIN, 5000, 8);
#else
  ledcSetup(7, 5000, 8); ledcAttachPin(LAMP_PIN, 7);
#endif
}
static void lampSet(int d) {
  static int last = -1; d = constrain(d, 0, 255); if (d == last) return; last = d;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(LAMP_PIN, d);
#else
  ledcWrite(7, d);
#endif
}

// ══════════════════════════════════════════════════════════
// 촬영 태스크 : 항상 촬영해서 링버퍼에 넣고, 기록 중이면 큐로 넘긴다
// ══════════════════════════════════════════════════════════
void captureTask(void *) {
  TickType_t last = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / REC_FPS);
  uint32_t prevT = 0;
  for (;;) {
    vTaskDelayUntil(&last, period);
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) continue;
    uint32_t now = millis();
    if (prevT) capIntervalMs = now - prevT;
    prevT = now; capFrames = capFrames + 1;

    if (fb->len <= SLOT_MAX) {
      int idx = (head + 1) % N_SLOT;
      bool ok = false;
      portENTER_CRITICAL(&mux);
      if (slots[idx].st != S_PEND) { slots[idx].st = S_FILL; ok = true; }
      portEXIT_CRITICAL(&mux);
      if (ok) {
        memcpy(slots[idx].buf, fb->buf, fb->len);
        slots[idx].len = fb->len; slots[idx].t = now; slots[idx].seq = ++seqNo;
        slots[idx].tel = tel;
        bool queued = false;
        portENTER_CRITICAL(&mux);
        if (recording) { slots[idx].st = S_PEND; queued = true; } else slots[idx].st = S_READY;
        portEXIT_CRITICAL(&mux);
        if (queued && xQueueSend(frameQ, &idx, 0) != pdTRUE) {
          portENTER_CRITICAL(&mux); slots[idx].st = S_READY; portEXIT_CRITICAL(&mux);
          dropped = dropped + 1;
        }
        head = idx;
      } else dropped = dropped + 1;
    }
    if (streamClients > 0 && fb->len <= SLOT_MAX && xSemaphoreTake(liveMtx, 0) == pdTRUE) {
      memcpy(liveBuf, fb->buf, fb->len); liveLen = fb->len; liveSeq = liveSeq + 1;
      xSemaphoreGive(liveMtx);
    }
    esp_camera_fb_return(fb);
  }
}

// ══════════════════════════════════════════════════════════
// 기록 태스크 : SD 파일 쓰기는 이 태스크만 한다
// ══════════════════════════════════════════════════════════
File fVid, fIdx, fTel;
uint32_t vidOff = 0, fCount = 0;

void writeFrame(int idx) {
  Slot &s = slots[idx];
  size_t w = fVid.write(s.buf, s.len);
  char line[128];
  int n = snprintf(line, sizeof(line), "%lu,%lu,%lu,%lu,%s,%.1f,%.2f,%u,%u\n",
                   (unsigned long)fCount, (unsigned long)(s.t - recStart), (unsigned long)vidOff, (unsigned long)s.len,
                   s.tel.st, s.tel.d, s.tel.v, s.tel.vbat, s.tel.vsrv);
  fIdx.write((uint8_t *)line, n);
  vidOff += w; bytesRec = bytesRec + w; fCount++; framesRec = fCount;
  portENTER_CRITICAL(&mux); s.st = S_READY; portEXIT_CRITICAL(&mux);
  if ((fCount % 24) == 0) { fVid.flush(); fIdx.flush(); fTel.flush(); }
}

bool openFlight() {
  if (!SD_MMC.exists("/ELEDA")) SD_MMC.mkdir("/ELEDA");
  for (int i = 1; i < 10000; i++) {
    snprintf(flightDir, sizeof(flightDir), "/ELEDA/F%04d", i);
    if (!SD_MMC.exists(flightDir)) { flightNo = i; break; }
  }
  SD_MMC.mkdir(flightDir);
  char p[48];
  snprintf(p, sizeof(p), "%s/video.mjpeg", flightDir); fVid = SD_MMC.open(p, FILE_WRITE);
  snprintf(p, sizeof(p), "%s/index.csv", flightDir);   fIdx = SD_MMC.open(p, FILE_WRITE);
  snprintf(p, sizeof(p), "%s/tel.csv", flightDir);     fTel = SD_MMC.open(p, FILE_WRITE);
  if (!fVid || !fIdx || !fTel) return false;
  fIdx.print("frame,t_ms,offset,len,state,dist_cm,v_mps,vbat_mv,vservo_mv\n");
  fTel.print("esp_ms,line\n");
  vidOff = 0; fCount = 0;
  return true;
}

void writerTask(void *) {
  char tl[112];
  for (;;) {
    if (recReq && !recording && sdOK) {
      if (openFlight()) {
        recStart = millis() - PREROLL_MS; stopAt = 0; framesRec = 0; bytesRec = 0; dropped = 0;
        int list[N_SLOT]; int n = 0;
        uint32_t cut = millis() - PREROLL_MS;
        portENTER_CRITICAL(&mux);
        for (int i = 0; i < N_SLOT; i++)
          if (slots[i].st == S_READY && (int32_t)(slots[i].t - cut) >= 0) { slots[i].st = S_PEND; list[n++] = i; }
        recording = true;
        portEXIT_CRITICAL(&mux);
        for (int a = 1; a < n; a++) { int k = list[a], b = a - 1; while (b >= 0 && slots[list[b]].seq > slots[k].seq) { list[b + 1] = list[b]; b--; } list[b + 1] = k; }
        if (n) recStart = slots[list[0]].t;
        fTel.printf("%lu,$REC,START\n", (unsigned long)recStart);
        Serial.printf("[rec] start %s  preroll %d frames\n", flightDir, n);
        for (int i = 0; i < n; i++) writeFrame(list[i]);
      } else {
        Serial.println("[rec] SD 파일 열기 실패");
        recReq = false;
      }
    }

    int idx;
    if (xQueueReceive(frameQ, &idx, pdMS_TO_TICKS(20)) == pdTRUE && recording) writeFrame(idx);
    while (xQueueReceive(telQ, tl, 0) == pdTRUE) if (recording) fTel.print(tl);

    bool timeUp = recording && (millis() - recStart > MAX_REC_MS);
    bool post   = recording && stopAt && (int32_t)(millis() - stopAt) >= 0;
    if (recording && (!recReq || timeUp || post)) {
      portENTER_CRITICAL(&mux); recording = false; portEXIT_CRITICAL(&mux);
      while (xQueueReceive(frameQ, &idx, 0) == pdTRUE) writeFrame(idx);
      fVid.close(); fIdx.close(); fTel.close();
      recReq = false; stopAt = 0;
      Serial.printf("[rec] stop  %lu frames, %lu KB, dropped %lu\n",
                    (unsigned long)framesRec, (unsigned long)(bytesRec / 1024), (unsigned long)dropped);
    }
  }
}

// ══════════════════════════════════════════════════════════
// 나노 시리얼 줄 보관 (관제소의 시리얼 창으로 보낸다)
// ══════════════════════════════════════════════════════════
#define LOG_N 40
#define LOG_W 100
char logBuf[LOG_N][LOG_W];
volatile uint32_t logHead = 0;                   // 지금까지 받은 줄 수 = 마지막 줄 번호
portMUX_TYPE logMux = portMUX_INITIALIZER_UNLOCKED;
void pushLog(const char *s) {
  portENTER_CRITICAL(&logMux);
  uint32_t i = logHead % LOG_N;
  strncpy(logBuf[i], s, LOG_W - 1); logBuf[i][LOG_W - 1] = 0;
  logHead = logHead + 1;
  portEXIT_CRITICAL(&logMux);
}

// ══════════════════════════════════════════════════════════
// 나노 링크 파서
// ══════════════════════════════════════════════════════════
void handleLine(char *s) {
  if (s[0] != '$') return;
  char q[112];
  snprintf(q, sizeof(q), "%lu,%s\n", (unsigned long)millis(), s);
  xQueueSend(telQ, q, 0);
  lastTelMs = millis();

  if (!strncmp(s, "$T,", 3)) {           // $T,t,state,dist,v,vcc,vbat,vservo,leg
    char *tok[10]; int n = 0;
    for (char *p = strtok(s, ","); p && n < 10; p = strtok(nullptr, ",")) tok[n++] = p;
    if (n >= 8) {
      Tel t; strncpy(t.st, tok[2], sizeof(t.st) - 1); t.st[sizeof(t.st) - 1] = 0;
      t.d = atof(tok[3]); t.v = atof(tok[4]); t.vbat = atoi(tok[6]); t.vsrv = atoi(tok[7]);
      t.leg = n >= 9 ? atoi(tok[8]) : -1;            // 다리 각도
      tel = t;
    }
  } else if (!strncmp(s, "$EV,", 4)) {
    bool start = strstr(s, ",DESC") || strstr(s, ",REL") || strstr(s, ",DEP");   // DESC = 줄 하강 시작
    if (start && !recReq) { recReq = true; Serial.println("[link] 기록 시작"); }
    if (strstr(s, ",SAFE") && recording) stopAt = millis() + POST_MS;
  }
}

// ══════════════════════════════════════════════════════════
// 웹 서버
// ══════════════════════════════════════════════════════════
static void cors(httpd_req_t *r) { httpd_resp_set_hdr(r, "Access-Control-Allow-Origin", "*"); }

#define BOUNDARY "eledaframe"
static esp_err_t stream_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=" BOUNDARY);
  cors(req);
  uint8_t *buf = (uint8_t *)ps_malloc(SLOT_MAX);
  if (!buf) return ESP_FAIL;
  streamClients = streamClients + 1;
  uint32_t seen = 0; esp_err_t res = ESP_OK; char hdr[96];
  while (res == ESP_OK) {
    if (liveSeq == seen) { vTaskDelay(pdMS_TO_TICKS(15)); continue; }
    uint32_t len = 0;
    if (xSemaphoreTake(liveMtx, pdMS_TO_TICKS(100)) == pdTRUE) {
      len = liveLen; memcpy(buf, liveBuf, len); seen = liveSeq; xSemaphoreGive(liveMtx);
    }
    if (!len) continue;
    int h = snprintf(hdr, sizeof(hdr), "\r\n--" BOUNDARY "\r\nContent-Type: image/jpeg\r\nContent-Length: %lu\r\n\r\n", (unsigned long)len);
    res = httpd_resp_send_chunk(req, hdr, h);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char *)buf, len);
  }
  streamClients = streamClients - 1;
  free(buf);
  return res;
}

// /serial?since=N  →  "번호<TAB>줄" 여러 줄 (N 보다 새 줄만)
static esp_err_t serial_handler(httpd_req_t *req) {
  char q[32] = {0}, v[12] = {0}; uint32_t since = 0;
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK && httpd_query_key_value(q, "since", v, sizeof(v)) == ESP_OK) since = strtoul(v, NULL, 10);
  static char copy[LOG_N][LOG_W];
  static char out[LOG_N * (LOG_W + 12)];
  portENTER_CRITICAL(&logMux);
  uint32_t head = logHead;
  memcpy(copy, logBuf, sizeof(copy));
  portEXIT_CRITICAL(&logMux);
  uint32_t from = head > LOG_N ? head - LOG_N : 0;
  if (since > from) from = since;
  size_t n = 0;
  for (uint32_t s = from + 1; s <= head && n < sizeof(out) - LOG_W - 12; s++)
    n += snprintf(out + n, sizeof(out) - n, "%lu\t%s\n", (unsigned long)s, copy[(s - 1) % LOG_N]);
  cors(req); httpd_resp_set_type(req, "text/plain; charset=utf-8");
  return httpd_resp_send(req, out, n);
}

static esp_err_t status_handler(httpd_req_t *req) {
  char j[420];
  snprintf(j, sizeof(j),
    "{\"rec\":%d,\"sd\":%d,\"flight\":\"%s\",\"frames\":%lu,\"kb\":%lu,\"dropped\":%lu,"
    "\"fps\":%.1f,\"state\":\"%s\",\"dist\":%.1f,\"v\":%.2f,\"vbat\":%u,\"vservo\":%u,"
    "\"leg\":%d,\"link_age_ms\":%lu,\"sd_free_mb\":%lu,\"heap\":%u,\"psram\":%u}",
    recording ? 1 : 0, sdOK ? 1 : 0, flightDir, (unsigned long)framesRec, (unsigned long)(bytesRec / 1024),
    (unsigned long)dropped, capIntervalMs ? 1000.0 / capIntervalMs : 0.0, tel.st, tel.d, tel.v, tel.vbat, tel.vsrv, (int)tel.leg,
    (unsigned long)(millis() - lastTelMs),
    sdOK ? (unsigned long)((SD_MMC.totalBytes() - SD_MMC.usedBytes()) / 1048576ULL) : 0UL,
    (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getFreePsram());
  cors(req); httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, j, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t rec_handler(httpd_req_t *req) {
  char q[32] = {0}, v[4] = {0};
  httpd_req_get_url_query_str(req, q, sizeof(q));
  httpd_query_key_value(q, "on", v, sizeof(v));
  recReq = (v[0] == '1');
  cors(req); httpd_resp_set_type(req, "text/plain");
  return httpd_resp_send(req, recReq ? "rec on" : "rec off", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t files_handler(httpd_req_t *req) {
  cors(req); httpd_resp_set_type(req, "application/json");
  httpd_resp_send_chunk(req, "[", 1);
  if (sdOK) {
    File root = SD_MMC.open("/ELEDA");
    bool first = true;
    if (root) {
      File d = root.openNextFile();
      while (d) {
        if (d.isDirectory()) {
          char p[48], line[96]; const char *nm = d.name();
          const char *base = strrchr(nm, '/'); base = base ? base + 1 : nm;
          snprintf(p, sizeof(p), "/ELEDA/%s/video.mjpeg", base);
          File v = SD_MMC.open(p);
          snprintf(line, sizeof(line), "%s{\"f\":\"%s\",\"kb\":%lu}", first ? "" : ",", base, v ? (unsigned long)(v.size() / 1024) : 0UL);
          if (v) v.close();
          httpd_resp_send_chunk(req, line, strlen(line)); first = false;
        }
        d.close(); d = root.openNextFile();
      }
      root.close();
    }
  }
  httpd_resp_send_chunk(req, "]", 1);
  return httpd_resp_send_chunk(req, NULL, 0);
}

static esp_err_t dl_handler(httpd_req_t *req) {
  char q[96] = {0}, f[16] = {0}, n[16] = {0}, p[64];
  httpd_req_get_url_query_str(req, q, sizeof(q));
  httpd_query_key_value(q, "f", f, sizeof(f));
  httpd_query_key_value(q, "n", n, sizeof(n));
  cors(req);
  if (recording) { httpd_resp_set_status(req, "409 Conflict"); return httpd_resp_send(req, "recording", HTTPD_RESP_USE_STRLEN); }
  if (strstr(f, "..") || strstr(n, "..") || strchr(n, '/')) return httpd_resp_send_404(req);
  snprintf(p, sizeof(p), "/ELEDA/%s/%s", f, n);
  File file = SD_MMC.open(p);
  if (!file) return httpd_resp_send_404(req);
  httpd_resp_set_type(req, strstr(n, ".csv") ? "text/csv" : "application/octet-stream");
  char cd[64]; snprintf(cd, sizeof(cd), "attachment; filename=%s_%s", f, n);
  httpd_resp_set_hdr(req, "Content-Disposition", cd);
  static uint8_t chunk[4096];
  esp_err_t r = ESP_OK; size_t k;
  while ((k = file.read(chunk, sizeof(chunk))) > 0 && r == ESP_OK) r = httpd_resp_send_chunk(req, (const char *)chunk, k);
  file.close();
  if (r == ESP_OK) httpd_resp_send_chunk(req, NULL, 0);
  return r;
}

static esp_err_t preset_handler(httpd_req_t *req) {
  char q[32] = {0}, p[16] = {0};
  httpd_req_get_url_query_str(req, q, sizeof(q));
  httpd_query_key_value(q, "p", p, sizeof(p));
  sensor_t *s = esp_camera_sensor_get();
  if (!strcmp(p, "fast")) {             // 고속 낙하 — 셔터를 짧게 (모션블러 감소)
    s->set_exposure_ctrl(s, 0); s->set_aec_value(s, 120); s->set_gain_ctrl(s, 1); s->set_gainceiling(s, (gainceiling_t)4);
  } else if (!strcmp(p, "terrain")) {   // 지면 분석 — 노출 고정·흑백
    s->set_exposure_ctrl(s, 0); s->set_aec_value(s, 300); s->set_gain_ctrl(s, 0); s->set_agc_gain(s, 2); s->set_special_effect(s, 2);
  } else {                              // auto
    s->set_exposure_ctrl(s, 1); s->set_gain_ctrl(s, 1); s->set_special_effect(s, 0); s->set_gainceiling(s, (gainceiling_t)2);
  }
  cors(req); return httpd_resp_send(req, p, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t basic_handler(httpd_req_t *req) {
  static const char html[] =
    "<!DOCTYPE html><html><head><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'>"
    "<title>SRC E-LEDA CAM</title><style>body{background:#0b1118;color:#cfe0ef;font-family:sans-serif;margin:14px}"
    "img{width:100%;max-width:640px;border:1px solid #2b4257;background:#000}button,a.b{background:#16222f;color:#cfe0ef;"
    "border:1px solid #2b4257;padding:8px 12px;margin:3px;border-radius:6px;text-decoration:none;display:inline-block}"
    "#s{font-family:monospace;font-size:13px;white-space:pre;color:#8fd3a8}.r{background:#c0392b!important}</style></head><body>"
    "<h3>SRC E-LEDA 하강 카메라</h3><img id=v src='http://192.168.4.1:81/stream'><div>"
    "<button onclick=\"fetch('/rec?on=1')\" class=r>● 기록 시작</button><button onclick=\"fetch('/rec?on=0')\">■ 정지</button>"
    "<button onclick=\"fetch('/preset?p=auto')\">자동노출</button><button onclick=\"fetch('/preset?p=fast')\">고속셔터</button></div>"
    "<div id=s></div><h4>비행 기록</h4><div id=f></div><script>"
    "setInterval(()=>fetch('/status').then(r=>r.json()).then(j=>{s.textContent="
    "`REC ${j.rec?'●':'○'}  ${j.flight}  ${j.frames} fr  ${j.kb} KB  drop ${j.dropped}\\n`+"
    "`FPS ${j.fps}  상태 ${j.state}  고도 ${j.dist} cm  ${j.v} m/s\\nVBAT ${j.vbat} mV  SERVO ${j.vservo} mV  SD ${j.sd_free_mb} MB`}),700);"
    "function L(){fetch('/files').then(r=>r.json()).then(a=>{f.innerHTML=a.map(x=>`${x.f} (${x.kb} KB) `+"
    "['video.mjpeg','index.csv','tel.csv'].map(n=>`<a class=b href='/dl?f=${x.f}&n=${n}'>${n}</a>`).join('')).join('<br>')})}L();setInterval(L,5000)"
    "<" "/script></body></html>";
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
}

// ══════════════════════════════════════════════════════════
// GNC 관제소 (E-LEDA GCS) — 영상분석·타겟 중앙 오차·오차범위
// 브라우저에서 분석하므로 ESP32 부담은 화면 파일 전송뿐이다
// ══════════════════════════════════════════════════════════
static const char GCS_HTML[] PROGMEM = R"ELEDA_GCS(
<!DOCTYPE html>
<html lang="ko"><head><meta charset="UTF-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>SRC LANDER PROJECT 관제소</title><script>window.ELEDA_CFG={"p1":3,"p2":5,"p3":6,"p4":11,"trig":9,"echo":10,"land":20,"reset":50,"touch":10,"close":0,"open":180,"step":5,"maxCm":250,"showText":true,"ssid":"SRC-ELEDA","pass":"eleda2026","ch":6,"fsize":"VGA","fps":12,"lamp":true,"gcsOn":true,"fov":66,"rot":0,"pad":"red","padCm":30,"tol":10,"span":26,"sens":3,"mission":"m4","_stamp":"2026-11-30-1vmlffd"};</script></head><body><div id="app">
<style>
/* VOICE  : 초등학생 우주 관제실 — 큰 숫자, 짧은 문장, 판정은 색으로 한눈에
   IDEA   : 아폴로 달착륙선 계기판 + 착륙선 코드 공방이 한 책상 위에
   PICTURE: 하향 카메라 영상 위 위험지도·착지 발자국·유도 화살표, 옆에 고도 사다리
   COLOUR/TYPE: 달밤 흑청 바탕, 레골리스 회색 패널, MLI 금박(착륙선), 코발트(데이터), 판정 초록·주황·빨강 · 시스템 고딕
   LAYOUT : 3열 2행 한 화면 — 카메라 | GNC 계기판 | 미션  /  코드 생성기 | 시리얼 | 코드 */
#app{--bg:#090c13;--p:#121722;--p2:#1a2130;--p3:#222b3d;--line:#2c3750;--ink:#eef2f8;--ink2:#9fabc2;--gold:#d9a93a;--cob:#5b82ff;--ok:#3ad07f;--warn:#f2b23d;--bad:#ff5d5d;--hot:#ffe066}
#app,#app *{box-sizing:border-box;min-width:0}
#app [hidden]{display:none!important}
body{margin:0;background:#090c13;color:#eef2f8;font:14px/1.45 system-ui,-apple-system,"Apple SD Gothic Neo","Malgun Gothic","Noto Sans KR",sans-serif;overflow-x:clip}
#app .mono,#app .num{font-family:ui-monospace,"SF Mono",Consolas,"D2Coding",monospace;font-variant-numeric:tabular-nums}
#app select,#app input,#app button{font:14px system-ui,"Malgun Gothic",sans-serif;color:var(--ink);background:var(--p2);border:1px solid var(--line);border-radius:7px;min-height:36px;padding:4px 8px}
#app input[type=range]{padding:0;min-height:26px;accent-color:var(--cob);background:none;border:0}
#app input[type=checkbox]{min-height:0;width:18px;height:18px;accent-color:var(--cob)}
#app button{cursor:pointer;font-weight:600;touch-action:manipulation;user-select:none;-webkit-user-select:none}
#app button.pri{background:var(--cob);border-color:var(--cob);color:#fff}
#app button.go{background:var(--ok);border-color:var(--ok);color:#06210f}
#app button.stop{background:transparent;border-color:var(--bad);color:var(--bad)}
#app button.on{background:var(--gold);border-color:var(--gold);color:#1d1400}
#app :focus-visible{outline:2px solid var(--cob);outline-offset:1px}
#app header{display:flex;flex-wrap:wrap;gap:8px;align-items:center;padding:7px 12px;background:var(--p);border-bottom:1px solid var(--line);min-height:52px}
#app header .brand{font-weight:800;font-size:18px;white-space:nowrap}#app header .brand span{color:var(--gold)}
#app header .sub{color:var(--ink2);font-size:13px;margin-right:auto;white-space:nowrap}
#app .pill{border-radius:99px;padding:3px 10px;font-size:13px;border:1px solid var(--line);white-space:nowrap}
#app .pill.ok{border-color:var(--ok);color:var(--ok)}#app .pill.warn{border-color:var(--warn);color:var(--warn)}#app .pill.bad{border-color:var(--bad);color:var(--bad)}
#app .dash{display:grid;grid-template-columns:minmax(0,1.3fr) minmax(0,1.02fr) minmax(0,.92fr);grid-template-rows:minmax(0,1.22fr) minmax(0,.78fr);gap:8px;padding:8px;height:calc(100vh - 52px);min-height:640px}
#app .p{background:var(--p);border:1px solid var(--line);border-radius:10px;display:flex;flex-direction:column;min-height:0;overflow:hidden}
#app .p>h2{display:flex;align-items:center;gap:8px;margin:0;padding:7px 10px;font-size:15px;border-bottom:1px solid var(--line);background:var(--p2)}
#app .p>h2 .n{display:inline-grid;place-items:center;width:22px;height:22px;border-radius:6px;background:var(--gold);color:#1d1400;font-size:13px;flex:none}
#app .p>h2 .sp{margin-left:auto;display:flex;gap:6px;align-items:center}
#app .qb{min-height:26px!important;width:26px;padding:0!important;border-radius:50%!important;font-size:13px!important}
#app .help{display:none;background:#182240;border-left:3px solid var(--cob);padding:7px 10px;font-size:13px;color:#d4dcf0}
#app .help.show{display:block}
#app .body{flex:1;min-height:0;overflow:auto;padding:8px 10px}
#app .row{display:flex;flex-wrap:wrap;gap:6px;align-items:center}
#app .small{font-size:12.5px;color:var(--ink2)}
/* 카메라 */
#app .camBox{flex:1;min-height:0;position:relative;background:#000}
#app #view{position:absolute;inset:0;width:100%;height:100%;object-fit:contain;cursor:crosshair;touch-action:manipulation}
#app .ctl{padding:6px 8px;border-top:1px solid var(--line);display:flex;flex-wrap:wrap;gap:6px;align-items:center}
#app .pad{display:grid;grid-template-columns:repeat(3,34px);grid-template-rows:repeat(2,30px);gap:3px}
#app .pad button{min-height:0;padding:0;font-size:15px}
#app .pad .u{grid-column:2}#app .pad .l{grid-column:1;grid-row:2}#app .pad .d{grid-column:2;grid-row:2}#app .pad .r{grid-column:3;grid-row:2}
#app .hold{min-width:78px}
/* GNC */
#app .gnc{display:grid;grid-template-columns:118px minmax(0,1fr);gap:8px;height:100%}
#app .ladder{position:relative;min-height:260px;background:var(--p2);border-radius:8px}
#app .ladder svg{position:absolute;inset:0;width:100%;height:100%}
#app .cards{display:flex;flex-direction:column;gap:6px;min-height:0}
#app .card{background:var(--p2);border-radius:8px;padding:6px 9px}
#app .card h3{margin:0 0 3px;font-size:13px;color:var(--ink2);font-weight:700}
#app .card h3 b{color:#fff;background:var(--cob);border-radius:4px;padding:0 5px;margin-right:5px}
#app .big{font-size:22px;font-weight:800;line-height:1.1;white-space:nowrap}
#app .kv{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:4px}
#app .kv div span{display:block;font-size:12px;color:var(--ink2)}
#app .bar{height:8px;background:var(--p3);border-radius:4px;overflow:hidden;margin-top:3px}
#app .bar i{display:block;height:100%;border-radius:4px}
#app .gRow{display:grid;grid-template-columns:76px minmax(0,1fr);gap:8px;align-items:center}
#app .arrow{width:76px;height:76px}
#app .say{font-size:17px;font-weight:800;line-height:1.25}
#app .ok{color:var(--ok)}#app .warn{color:var(--warn)}#app .bad{color:var(--bad)}
/* 미션 */
#app .brief{font-size:13px;color:#d4dcf0;background:var(--p2);border-radius:8px;padding:7px 9px;margin:6px 0}
#app .chk{list-style:none;margin:6px 0;padding:0}
#app .chk li{display:grid;grid-template-columns:24px minmax(0,1fr) auto;gap:6px;align-items:center;padding:5px 0;border-bottom:1px dashed var(--line)}
#app .chk .ic{width:22px;height:22px;border-radius:50%;display:grid;place-items:center;font-size:12px;background:var(--p3)}
#app .chk .ic.ok{background:var(--ok);color:#06210f}#app .chk .ic.bad{background:var(--bad);color:#2a0606}#app .chk .ic.now{background:var(--gold);color:#1d1400}
#app .stars{color:var(--gold);letter-spacing:1px;white-space:nowrap}
#app .report{border:2px solid var(--gold);border-radius:10px;padding:8px 10px;margin:6px 0;background:#1d1a10}
#app .report h4{margin:0 0 4px;font-size:18px}
#app #evlog{font-size:12px;max-height:110px;overflow:auto;background:var(--p2);border-radius:6px;padding:4px 7px}
#app #evlog div{border-bottom:1px solid var(--line);padding:1px 0}
/* 코드 생성기 */
#app .gen{display:grid;grid-template-columns:minmax(0,1fr) 150px;gap:8px}
#app .sl{margin-bottom:6px}
#app .sl .hd{display:flex;justify-content:space-between;gap:6px;font-size:13px}
#app .sl .hd b{color:var(--gold);white-space:nowrap}
#app .sl code{font-size:11px;color:var(--ink2)}
#app details{background:var(--p2);border-radius:8px;padding:4px 8px;margin-top:6px}
#app summary{cursor:pointer;font-weight:700;font-size:13px;padding:3px 0}
#app .fg{display:grid;grid-template-columns:minmax(0,1fr) 118px;gap:4px 8px;align-items:center;padding:3px 0}
#app .fg label{font-size:13px}
#app .topv{background:var(--p2);border-radius:8px;padding:6px;text-align:center}
#app .topv svg{width:100%;height:auto}
#app .warnbox{font-size:12.5px;border-left:3px solid var(--warn);background:#2a2110;padding:5px 8px;border-radius:4px;margin-top:6px}
/* 시리얼·코드 */
#app #ser{font:12px/1.5 ui-monospace,Consolas,"D2Coding",monospace;white-space:pre-wrap;word-break:break-all;background:#05070c;border-radius:6px;padding:6px 8px;height:100%;overflow:auto;color:#cfe3d4}
#app #ser .t{color:#5f6f8a}#app #ser .e{color:var(--gold)}#app #ser .k{color:#8fb4ff}
#app .codeBody{flex:1;min-height:0;overflow:auto;background:#05070c;position:relative}
#app #code{margin:0;font:12px/1.55 ui-monospace,Consolas,"D2Coding",monospace;color:#d8def5;padding:6px 0;white-space:pre;min-width:max-content}
#app #code .ln{display:block;padding:0 10px 0 0}
#app #code .ln::before{content:attr(data-n);display:inline-block;width:38px;text-align:right;margin-right:10px;color:#4b5876}
#app #code .ln.hot{background:rgba(255,224,102,.22);box-shadow:inset 3px 0 var(--hot)}
#app #code .cm{color:#6f86a6}
#app .tabs2 button{min-height:30px;padding:2px 10px}
#app .tabs2 button.on{background:var(--cob);border-color:var(--cob);color:#fff}
/* 오프닝 */
#splash{position:fixed;inset:0;z-index:1000;display:grid;place-items:center;background:radial-gradient(ellipse at 50% 115%,#1b2c5c 0%,#070a12 62%);color:#fff;cursor:pointer;transition:opacity .6s}
#splash.out{opacity:0;pointer-events:none}
#splash .spx{text-align:center;padding:20px}
#splash svg{width:min(230px,48vw);height:auto;overflow:visible}
#splash .t{font:800 clamp(30px,7vw,64px)/1.05 system-ui,"Malgun Gothic",sans-serif;letter-spacing:.05em;margin:16px 0 8px;white-space:nowrap}
#splash .t span{display:inline-block;opacity:0;transform:translateY(14px);animation:spIn .45s forwards}
#splash .s1{margin:0;color:#a9b8d8;font:500 clamp(13px,2.4vw,16px) system-ui,"Malgun Gothic",sans-serif;opacity:0;animation:spFade .6s 1.6s forwards}
#splash .sk{position:absolute;bottom:18px;left:0;right:0;text-align:center;font:13px system-ui,"Malgun Gothic",sans-serif;color:#6f7f9f}
#splash .ld{animation:spDrop 1.5s cubic-bezier(.2,.7,.3,1) forwards}
#splash .rope{animation:spRope 1.5s cubic-bezier(.2,.7,.3,1) forwards;transform-origin:100px 0}
#splash .lu{animation:spOut .25s 1.25s forwards}
#splash .lg{opacity:0;animation:spFade .3s 1.35s forwards}
#splash .dust{opacity:0;animation:spDust .9s 1.45s forwards}
@keyframes spDrop{from{transform:translateY(-110px)}to{transform:none}}
@keyframes spRope{from{transform:scaleY(.08)}to{transform:none}}
@keyframes spIn{to{opacity:1;transform:none}}
@keyframes spFade{to{opacity:1}}
@keyframes spOut{to{opacity:0}}
@keyframes spDust{0%{opacity:.7;transform:scaleX(.4)}100%{opacity:0;transform:scaleX(1.6)}}
@media(prefers-reduced-motion:reduce){#splash *{animation:none!important;opacity:1!important;transform:none!important}#splash .lu,#splash .dust{display:none}}
@media(max-width:1150px){#app .dash{height:auto;grid-template-columns:minmax(0,1fr) minmax(0,1fr);grid-template-rows:none}#app .pCam{grid-column:1/-1}#app .camBox{height:min(70vw,520px);flex:none}#app .p{max-height:none}#app .pSer .body,#app .codeBody{height:360px;flex:none}#app .p.pGnc,#app .p.pMis,#app .p.pGen{min-height:420px}}
@media(max-width:720px){#app .dash{grid-template-columns:minmax(0,1fr)}#app .gen{grid-template-columns:minmax(0,1fr)}#app .gnc{grid-template-columns:96px minmax(0,1fr)}#app header .sub{display:none}}
</style>

<div id="splash" role="dialog" aria-label="SRC LANDER PROJECT 시작 화면">
 <div class="spx">
  <svg viewBox="0 0 200 200" aria-hidden="true">
   <g class="dust" style="transform-origin:100px 186px"><ellipse cx="100" cy="186" rx="60" ry="5" fill="#c9c4b8"></ellipse></g>
   <line x1="10" y1="188" x2="190" y2="188" stroke="#55627d" stroke-width="2"></line>
   <line class="rope" x1="100" y1="0" x2="100" y2="124" stroke="#e7ecf5" stroke-width="1.6"></line>
   <g class="ld">
    <g class="lu" stroke="#9fb0d0" stroke-width="5" stroke-linecap="round"><line x1="72" y1="140" x2="62" y2="112"></line><line x1="128" y1="140" x2="138" y2="112"></line></g>
    <g class="lg" stroke="#9fb0d0" stroke-width="5" stroke-linecap="round"><line x1="72" y1="148" x2="48" y2="182"></line><line x1="128" y1="148" x2="152" y2="182"></line><line x1="40" y1="184" x2="56" y2="184"></line><line x1="144" y1="184" x2="160" y2="184"></line></g>
    <path d="M80 124 H120 L132 136 V152 L120 164 H80 L68 152 V136 Z" fill="#c99a2e" stroke="#f1cf7a" stroke-width="2"></path>
    <rect x="86" y="134" width="12" height="9" fill="#e4b955" opacity=".7"></rect><rect x="102" y="146" width="14" height="8" fill="#a77d22"></rect>
   </g>
  </svg>
  <div class="t" id="spT"><span style="animation-delay: 0.45s;">S</span><span style="animation-delay: 0.495s;">R</span><span style="animation-delay: 0.54s;">C</span><span style="animation-delay: 0.585s;">&nbsp;</span><span style="animation-delay: 0.63s;">L</span><span style="animation-delay: 0.675s;">A</span><span style="animation-delay: 0.72s;">N</span><span style="animation-delay: 0.765s;">D</span><span style="animation-delay: 0.81s;">E</span><span style="animation-delay: 0.855s;">R</span><span style="animation-delay: 0.9s;">&nbsp;</span><span style="animation-delay: 0.945s;">P</span><span style="animation-delay: 0.99s;">R</span><span style="animation-delay: 1.035s;">O</span><span style="animation-delay: 1.08s;">J</span><span style="animation-delay: 1.125s;">E</span><span style="animation-delay: 1.17s;">C</span><span style="animation-delay: 1.215s;">T</span></div>
  <p class="s1">PUMPKIN IDEA FACTORY MAKERSPACE · 달 착륙 GNC 미션</p>
 </div>
 <div class="sk">화면을 누르면 바로 시작합니다</div>
</div>
<script>{const s=document.getElementById('splash'),t=document.getElementById('spT');if(t&&!t.children.length){const w=t.textContent;t.textContent='';[...w].forEach((c,i)=>{const e=document.createElement('span');e.textContent=c===' '?'\u00a0':c;e.style.animationDelay=(0.45+i*0.045)+'s';t.appendChild(e)})}
const end=()=>{if(!s||s.classList.contains('out'))return;s.classList.add('out');setTimeout(()=>s.remove(),700)};s.addEventListener('click',end);document.addEventListener('keydown',end,{once:true});setTimeout(end,matchMedia('(prefers-reduced-motion: reduce)').matches?1300:3300)}</script>

<header>
 <div class="brand">SRC <span>LANDER</span> PROJECT</div>
 <div class="sub">달 착륙 GNC 미션 관제소</div>
 <select id="src" aria-label="영상 입력"><option value="sim">시뮬레이션 (연습)</option><option value="live">실제 착륙선 (ESP32-CAM)</option></select>
 <input id="ip" class="mono" value="192.168.4.1" size="11" aria-label="카메라 주소">
 <button class="pri" id="go">연결 / 시작</button>
 <span class="pill" id="pLink">—</span><span class="pill" id="pRec">REC ○</span><span class="pill mono" id="pClock">T+ 00:00</span>
</header>

<main class="dash">
 <section class="p pCam">
  <h2><span class="n">1</span>하강 카메라 — 착륙선의 눈<span class="sp"><label class="small"><input type="checkbox" id="ovHaz" checked=""> 위험지도</label><label class="small"><input type="checkbox" id="ovFp" checked=""> 발자국</label><button class="qb" data-help="hCam">?</button></span></h2>
  <div class="help" id="hCam">실제 달착륙선도 내려오면서 카메라·레이더로 바닥을 봅니다. 큰 돌이나 구덩이 위에 내리면 넘어지기 때문이에요. <b style="color:#ff8a8a">빨간 칸</b> = 위험한 곳, <b style="color:#7ff0a8">초록 네모</b> = 안전하게 내릴 자리, 흰 네모 = 지금 이대로 내리면 다리가 닿을 자리(발자국). 화면에서 착륙 패드를 누르면 그 색을 타겟으로 기억해요.</div>
  <div class="camBox"><canvas id="view" width="640" height="480" aria-label="하향 카메라 영상"></canvas></div>
  <div class="ctl" id="simCtl">
   <div class="pad" aria-label="줄 잡은 사람 옆으로 이동"><button class="u" data-mv="0,-1" aria-label="앞">▲</button><button class="l" data-mv="-1,0" aria-label="왼쪽">◀</button><button class="d" data-mv="0,1" aria-label="뒤">▼</button><button class="r" data-mv="1,0" aria-label="오른쪽">▶</button></div>
   <button class="hold go" id="bDown">줄 내리기</button><button class="hold" id="bUp">올리기</button>
   <label class="small">속도 <input type="range" id="simV" min="0.05" max="0.5" step="0.01" value="0.2" style="width:80px"> <b class="num" id="simVv">0.20</b> m/s</label>
   <button id="bAuto">자동조종</button><button id="bWind">바람</button><button id="bNew">새 착륙지</button>
   <span class="small">키보드: 방향키 이동 · S 내리기 · W 올리기</span>
  </div>
  <div class="ctl" id="liveCtl" hidden="">
   <button data-cmd="rec?on=1">● 기록</button><button data-cmd="rec?on=0">■ 정지</button><button data-cmd="preset?p=auto">자동노출</button><button data-cmd="preset?p=fast">고속셔터</button>
   <span class="small" id="note"></span>
  </div>
 </section>

 <section class="p pGnc">
  <h2><span class="n">2</span>GNC 계기판<span class="sp"><button class="qb" data-help="hGnc">?</button></span></h2>
  <div class="help" id="hGnc"><b>N 항법</b> : 나는 어디에 있고 얼마나 빨리 내려가나? (초음파 = 고도계)<br><b>G 유도</b> : 어디로 가야 하나? (패드나 안전한 자리까지의 방향·거리)<br><b>C 제어</b> : 어떻게 움직이나? 진짜 달착륙선은 엔진 힘을 바꿔 속도를 줄이고 작은 분사기로 옆으로 움직여요. 우리 착륙선은 <b>줄 잡은 친구가 엔진</b>, 다리 서보가 착륙 장치예요. 왼쪽 사다리는 높이마다 지켜야 할 속도를 보여줘요.</div>
  <div class="body"><div class="gnc">
   <div class="ladder" id="ladFig"><svg id="ladder" role="img" aria-label="고도 사다리"></svg></div>
   <div class="cards">
    <div class="card"><h3><b>N</b>항법 — 지금 상태</h3>
     <div class="kv"><div><span>고도</span><div class="big num" id="nH">—</div></div><div><span>하강 속도</span><div class="big num" id="nV">—</div></div><div><span>착륙선</span><div class="big" id="nS" style="font-size:18px">—</div></div></div>
     <div class="bar"><i id="nVbar"></i></div><div class="small" id="nInfo">—</div></div>
    <div class="card"><h3><b>G</b>유도 — 어디로 가야 하나</h3>
     <div class="gRow"><svg class="arrow" id="gArrow" viewBox="-40 -40 80 80" aria-label="유도 화살표"></svg><div><div class="say" id="gSay">—</div><div class="small" id="gInfo">—</div></div></div></div>
    <div class="card"><h3><b>C</b>제어 — 줄 잡은 친구에게</h3><div class="say" id="cSay">—</div><div class="small" id="cInfo">—</div></div>
   </div>
  </div></div>
 </section>

 <section class="p pMis">
  <h2><span class="n">3</span>미션<span class="sp"><button class="qb" data-help="hMis">?</button></span></h2>
  <div class="help" id="hMis">실제 달 착륙도 단계가 있어요. <b>접근</b>(멀리서 내려오기) → <b>위험 탐지</b>(중국 창어 3호는 100 m 위에서 잠깐 멈춰 돌을 피할 자리를 골랐어요) → <b>다리 펴기</b> → <b>최종 강하</b>(아주 천천히) → <b>접지</b>(아폴로 11호의 "Contact light!"). 미션을 고르고 시작을 누른 뒤, 착륙선을 줄로 천천히 내려 보세요.</div>
  <div class="body">
   <div class="row"><select id="mis" aria-label="미션 선택" style="flex:1"></select><button class="go" id="mStart">미션 시작</button><button class="stop" id="mStop">중단</button></div>
   <div class="brief" id="mBrief"></div>
   <div id="mRep"></div>
   <ul class="chk" id="mChk"></ul>
   <div class="small" style="margin:4px 0 2px">사건 기록</div><div id="evlog" class="mono"></div>
  </div>
 </section>

 <section class="p pGen">
  <h2><span class="n">4</span>착륙선 코드 생성기<span class="sp"><button class="qb" data-help="hGen">?</button></span></h2>
  <div class="help" id="hGen">슬라이더를 움직이면 ⑥ 코드에서 바뀐 줄이 <b style="color:#ffe066">노랗게</b> 빛나요. 「다리 펴는 높이」를 바꾸면 ② 사다리의 다리 선도 같이 움직이고, 시뮬레이션 착륙선도 그 높이에서 다리를 펴요. 너무 낮게 정하면 다리가 다 펴지기 전에 바닥에 닿아요!</div>
  <div class="body">
   <div class="gen"><div id="genSl"></div><div class="topv"><svg id="topv" viewBox="-60 -60 120 120" aria-label="위에서 본 다리"></svg><div class="small" id="topInfo"></div></div></div>
   <div id="genWarn"></div>
   <details><summary>핀 연결 (Nano 서보쉴드)</summary><div id="genPins"></div></details>
   <details><summary>카메라 Wi-Fi · 관제소</summary><div id="genCam"></div></details>
   <details><summary>미션 · 영상분석 설정</summary><div id="genMis"></div></details>
  </div>
 </section>

 <section class="p pSer">
  <h2><span class="n">5</span>시리얼 모니터 — 착륙선이 하는 말<span class="sp"><label class="small"><input type="checkbox" id="serT"> $T 줄</label><button class="qb" data-help="hSer">?</button></span></h2>
  <div class="help" id="hSer">⑥ 의 Nano 코드가 실제로 내보내는 문장이에요. <b class="mono">$T</b> 는 관제소로 보내는 숫자 편지(시간, 상태, 고도, 속도…), <b class="mono" style="color:#d9a93a">$EV</b> 는 사건 알림(DESC 하강 시작, DEP 다리 전개, TD 착지). 시뮬레이션에서는 같은 코드를 흉내 내고, 실제 착륙선에 연결하면 진짜 문장이 와이파이로 들어와요.</div>
  <div class="body"><div id="ser"></div></div>
 </section>

 <section class="p pCode">
  <h2><span class="n">6</span>코드<span class="sp tabs2"><button id="tNano" class="on">Nano</button><button id="tCam">ESP32-CAM</button></span></h2>
  <div class="ctl" style="border-top:0;border-bottom:1px solid var(--line)"><span class="small mono" id="codeName"></span><span style="margin-left:auto" class="row"><span class="small" id="copyMsg"></span><button id="bSave">파일 저장</button><button class="pri" id="bCopy">코드 복사</button></span></div>
  <div class="small" id="codeHint" style="padding:5px 10px;border-bottom:1px solid var(--line)"></div>
  <div class="codeBody" id="codeBody"><pre id="code"></pre></div>
 </section>
</main>

<script type="text/plain" id="tplNano">
/* ══════════════════════════════════════════════════════════════
   SRC LANDER PROJECT · 달 착륙선 (줄 하강 미션) · Arduino Nano
   PUMPKIN IDEA FACTORY MAKERSPACE · 생성 %%DATE%%
   ──────────────────────────────────────────────────────────────
   이 코드가 하는 일
     1) 초음파(HC-SR04)로 바닥까지 거리(고도)를 잰다        ← 항법 N
     2) 줄에 매달려 내려오는 속도를 계산한다                ← 항법 N
     3) 고도가 LAND_DISTANCE_CM 이하가 되면 다리 4개를 편다  ← 제어 C
     4) 바닥에 닿아 멈추면 "착지(LANDED)" 를 알린다
     5) 다시 들어 올리면(RESET_DISTANCE_CM 초과) 다리를 접는다
   시리얼 출력 (115200)
     · $T,...  = 관제소로 가는 텔레메트리 (0.1초마다)
     · $EV,... = 사건 (DESC 하강 시작 · DEP 다리 전개 · LEGS_LOCKED · TD 착지 · SAFE · RESET)
     · 한글 줄 = 사람이 읽는 상태 (SHOW_TEXT 로 끄고 켬)
   배선 : 서보 D%%P1%% · D%%P2%% · D%%P3%% · D%%P4%%  /  TRIG D%%TRIG%%  /  ECHO D%%ECHO%%
          Nano D1(TX) → 10kΩ → ● → 20kΩ → GND,   ● → ESP32-CAM GPIO3(U0R)
   ※ 업로드할 때는 ESP32-CAM 으로 가는 선(D1)을 잠깐 뽑는다.
   ══════════════════════════════════════════════════════════════ */
#include <Servo.h>

// ── 핀 설정 ──────────────────────────────
const int TRIG_PIN    = %%TRIG%%;
const int ECHO_PIN    = %%ECHO%%;
const int SERVO_PIN_1 = %%P1%%;
const int SERVO_PIN_2 = %%P2%%;
const int SERVO_PIN_3 = %%P3%%;
const int SERVO_PIN_4 = %%P4%%;

// ── 파라미터 (코드 생성기에서 바꾼 값) ───
const float LAND_DISTANCE_CM  = %%LAND%%;   // 이 고도 이하 → 다리 전개
const float RESET_DISTANCE_CM = %%RESET%%;  // 이 고도 초과 → 다리 접기 (다시 들어 올렸을 때)
const float TOUCH_CM          = %%TOUCH%%;  // 이보다 가깝고 멈춰 있으면 착지
const int   ANGLE_CLOSE       = %%CLOSE%%;     // 접힘 각도
const int   ANGLE_OPEN        = %%OPEN%%;    // 전개 각도
const int   DEPLOY_STEP_MS    = %%STEP%%;     // 1° 움직일 때마다 기다리는 시간
// 예상 전개 시간: %%SPAN%%deg x %%STEP%%ms = %%DEPLOYMS%%ms

// ── 초음파 · 시리얼 ──────────────────────
const float MAX_DIST_CM = %%MAXCM%%;                           // 이 거리까지 측정
const unsigned long ECHO_TIMEOUT = MAX_DIST_CM * 58 + 500;    // µs (왕복 시간)
const unsigned long MEASURE_INTERVAL = 50;   // 초음파 측정 주기 (ms)
const unsigned long TEL_INTERVAL     = 100;  // $T 텔레메트리 주기 (ms)
const unsigned long TEXT_INTERVAL    = 500;  // 한글 상태 줄 주기 (ms)
const bool SHOW_TEXT = %%TEXT%%;              // 시리얼 모니터에 한글 상태 보이기

// ── 착륙선 상태 ──────────────────────────
enum State { READY, DESCENT, DEPLOYING, LEGS_DOWN, LANDED };
const char *STATE_NAME[] = {"READY", "DESCENT", "DEPLOYING", "LEGS_DOWN", "LANDED"};
State state = READY;

// ── 변수 ─────────────────────────────────
Servo leg1, leg2, leg3, leg4;
int legAngle = ANGLE_CLOSE;
bool servoOn = false, safeSent = false;
unsigned long lastMeasure = 0, lastTel = 0, lastText = 0, stateTime = 0, lastValidTime = 0;
float dist = -1;          // 고도 (cm)
float speedMps = 0;       // 하강 속도 (m/s, 내려가면 +)
int downCount = 0, stillCount = 0;
unsigned long okCount = 0, failCount = 0;

// ── 상태 바꾸기 · 사건 알리기 ────────────
void setState(State s) { state = s; stateTime = millis(); }

void ev(const char *name, long a) {
  Serial.print(F("$EV,")); Serial.print(millis()); Serial.print(','); Serial.print(name);
  if (a >= 0) { Serial.print(','); Serial.print(a); }
  Serial.println();
}
void ev(const char *name) { ev(name, -1); }

// ── 초기화 ───────────────────────────────
void setup() {
  Serial.begin(115200);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);
  attachLegs();                              // 다리를 접힘 각도로 하나씩 연결

  Serial.println(F("=== SRC LANDER PROJECT : 달 착륙선 ==="));
  Serial.print(F("다리 전개 ")); Serial.print(LAND_DISTANCE_CM, 0);
  Serial.print(F(" cm 이하 / 접기 ")); Serial.print(RESET_DISTANCE_CM, 0);
  Serial.print(F(" cm 초과 / 착지 ")); Serial.print(TOUCH_CM, 0); Serial.println(F(" cm 이하"));
  delay(300);
  sensorSelfTest();
  ev("BOOT");
  setState(READY);
}

// ── 메인 루프 ────────────────────────────
void loop() {
  if (millis() - lastMeasure >= MEASURE_INTERVAL) {
    lastMeasure = millis();
    if (measure()) decide();                 // 고도를 재고 → 할 일을 정한다
  }
  if (millis() - lastTel >= TEL_INTERVAL) sendTel();
  if (SHOW_TEXT && millis() - lastText >= TEXT_INTERVAL) printText();
}

// ── 판단 (상태 바꾸기) ───────────────────
void decide() {
  if (state == READY) {                      // 매달려 대기 → 내려가기 시작했나?
    if (speedMps > 0.04) { if (++downCount >= 3) { setState(DESCENT); ev("DESC", (long)dist); } }
    else downCount = 0;
  }
  if (state == READY || state == DESCENT) {  // 다리 펼 높이가 됐나?
    if (dist <= LAND_DISTANCE_CM) deployLegs();
  }
  else if (state == LEGS_DOWN) {             // 바닥에 닿아 멈췄나?
    if (dist <= TOUCH_CM && fabs(speedMps) < 0.03) {
      if (++stillCount >= 6) { setState(LANDED); ev("TD", (long)dist); }
    } else stillCount = 0;
    if (dist > RESET_DISTANCE_CM) resetLegs();
  }
  else if (state == LANDED) {
    if (!safeSent && millis() - stateTime > 3000) {   // 착지 3초 뒤 : 서보 신호 끊기 (떨림·전류 0)
      safeSent = true; ev("SAFE"); detachLegs();
    }
    if (dist > RESET_DISTANCE_CM) resetLegs();
  }
}

// ── 다리 동작 ────────────────────────────
void deployLegs() {
  ev("DEP", (long)dist);
  setState(DEPLOYING);
  if (!servoOn) attachLegs();
  sweepLegs(ANGLE_CLOSE, ANGLE_OPEN, DEPLOY_STEP_MS);
  setState(LEGS_DOWN);
  ev("LEGS_LOCKED", (long)dist);
  stillCount = 0;
  if (SHOW_TEXT) Serial.println(F(">>> 다리 전개 완료"));
}

void resetLegs() {
  ev("RESET", (long)dist);
  if (!servoOn) attachLegs();
  sweepLegs(legAngle, ANGLE_CLOSE, 2);
  setState(READY);
  safeSent = false; downCount = 0; stillCount = 0;
  if (SHOW_TEXT) Serial.println(F("<<< 다리 접음 - 다시 하강 준비"));
}

void attachLegs() {                          // 각도를 먼저 정하고 하나씩 연결 → 4개가 한꺼번에 튀지 않음
  Servo *legs[4] = {&leg1, &leg2, &leg3, &leg4};
  const int pins[4] = {SERVO_PIN_1, SERVO_PIN_2, SERVO_PIN_3, SERVO_PIN_4};
  for (int i = 0; i < 4; i++) { legs[i]->write(legAngle); legs[i]->attach(pins[i]); delay(150); }
  servoOn = true;
}

void detachLegs() {
  leg1.detach(); leg2.detach(); leg3.detach(); leg4.detach();
  servoOn = false;
}

void setAllLegs(int angle) {
  legAngle = angle;
  leg1.write(angle);
  leg2.write(angle);
  leg3.write(angle);
  leg4.write(angle);
}

void sweepLegs(int from, int to, int stepMs) {   // 다리를 1°씩 천천히 움직인다
  int step = (from < to) ? 1 : -1;
  for (int a = from; a != to + step; a += step) {
    setAllLegs(a);
    delay(stepMs);
    if (millis() - lastMeasure >= MEASURE_INTERVAL) { lastMeasure = millis(); measure(); }  // 움직이는 동안에도 고도 측정
    if (millis() - lastTel >= TEL_INTERVAL) sendTel();                                      // 관제소에 계속 보고
  }
}

// ── 항법 : 고도와 속도 ───────────────────
bool measure() {
  float d = getDistance();
  if (d < 0) { failCount++; return false; }
  okCount++;
  unsigned long now = millis();
  if (dist > 0 && lastValidTime > 0) {
    float dt = (now - lastValidTime) / 1000.0;
    if (dt > 0.01 && dt < 1.0) {
      float raw = (dist - d) / 100.0 / dt;          // 내려가면 + (m/s)
      speedMps = 0.7 * speedMps + 0.3 * raw;        // 흔들림을 줄이는 평균
    }
  }
  dist = d; lastValidTime = now;
  return true;
}

float getDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long t = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT);
  if (t == 0) return -1.0;
  float d = (t * 0.0343) / 2.0;
  if (d < 2 || d > MAX_DIST_CM) return -1.0;   // 사양 밖 값은 실패로 처리
  return d;
}

// ── 보고 (텔레메트리) ───────────────────
void sendTel() {   // $T,시간,상태,고도cm,속도m/s,Nano5V(mV),배터리(0),서보(0),다리각도
  lastTel = millis();
  Serial.print(F("$T,")); Serial.print(millis());
  Serial.print(','); Serial.print(STATE_NAME[state]);
  Serial.print(','); Serial.print(dist, 1);
  Serial.print(','); Serial.print(speedMps, 2);
  Serial.print(','); Serial.print(readVcc());
  Serial.print(F(",0,0,")); Serial.println(legAngle);
}

void printText() {
  lastText = millis();
  Serial.print(F("고도 "));
  if (dist < 0) Serial.print(F("---")); else Serial.print(dist, 1);
  Serial.print(F(" cm | 속도 ")); Serial.print(speedMps, 2);
  Serial.print(F(" m/s | ")); Serial.print(STATE_NAME[state]);
  Serial.print(F(" | 다리 ")); Serial.print(legAngle);
  Serial.print(F("도 | 측정 성공 ")); Serial.print(okCount);
  Serial.print(F(" / 실패 ")); Serial.println(failCount);
  okCount = 0; failCount = 0;
}

long readVcc() {                             // Nano 5V 레일 전압 (서보가 움직일 때 떨어지는지 확인)
  ADMUX = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
  delayMicroseconds(300);
  ADCSRA |= _BV(ADSC); while (bit_is_set(ADCSRA, ADSC));
  long r = ADC;
  return r ? 1125300L / r : 0;
}

// ── 부팅 시 초음파 자가진단 (10회 측정) ──
void sensorSelfTest() {
  Serial.println(F("[점검] 초음파 10회 측정..."));
  int ok = 0; float sum = 0, mn = 9999, mx = 0;
  for (int i = 0; i < 10; i++) {
    float d = getDistance();
    Serial.print(F("  ")); Serial.print(i + 1); Serial.print(F(": "));
    if (d < 0) Serial.println(F("무반향"));
    else {
      Serial.print(d, 1); Serial.println(F(" cm"));
      ok++; sum += d; if (d < mn) mn = d; if (d > mx) mx = d;
    }
    delay(60);
  }
  if (ok == 0) {
    Serial.println(F("[점검] 실패 - 한 번도 응답 없음"));
    Serial.println(F("  - VCC 5V, GND 연결 확인"));
    Serial.println(F("  - TRIG/ECHO 핀이 바뀌지 않았는지 확인"));
    Serial.println(F("  - 센서 앞 30cm~2m 에 평평한 물체를 두고 다시 리셋"));
  } else {
    Serial.print(F("[점검] 성공 ")); Serial.print(ok); Serial.print(F("/10  평균 "));
    Serial.print(sum / ok, 1); Serial.print(F(" cm  흔들림 "));
    Serial.print(mx - mn, 1); Serial.println(F(" cm"));
    if (ok < 8)      Serial.println(F("  ! 실패가 잦음 - 각도·거리·배선 접촉 확인"));
    if (mx - mn > 5) Serial.println(F("  ! 값이 흔들림 - 센서 고정, 서보 전원 노이즈 확인"));
    if (ok >= 8 && mx - mn <= 5) Serial.println(F("  센서 정상"));
  }
  Serial.println(F("------------------------------------"));
}
</script>
<script type="text/plain" id="tplCam">

/* ══════════════════════════════════════════════════════════════
   SRC LANDER PROJECT · 달 착륙선 하강 카메라 + 미션 관제소 · ESP32-CAM (AI-Thinker)
   PUMPKIN IDEA FACTORY MAKERSPACE · 생성 : %%DATE%%
   하강 영상 기록 + 실시간 스트림 + 텔레메트리 동기 저장
   ──────────────────────────────────────────────────────────────
   보드 설정 : AI Thinker ESP32-CAM · PSRAM Enabled · Partition "Huge APP"
   arduino-esp32 2.0.x / 3.0.x 모두 컴파일되도록 작성 · 추가 라이브러리 없음

   동작
     · 부팅 후 계속 촬영하며 PSRAM 링버퍼에 최근 PREROLL_MS 만큼 보관 (프리롤)
     · 나노가 %%TRIGDESC%% 를 보내면 → 프리롤부터 microSD 에 기록 시작
     · "$EV,..,SAFE" 수신 후 POST_MS 더 찍고 기록 종료 (최대 MAX_REC_MS)
     · 각 프레임에 그 순간의 고도·하강속도·상태를 함께 기록 (index.csv)
     · 고도가 LAMP_CM 이하이면 플래시 LED(GPIO4)를 착륙등으로 켠다

   저장 구조  /ELEDA/F0001/video.mjpeg · index.csv · tel.csv
     영상 변환 : ffmpeg -f mjpeg -framerate %%FPS%% -i video.mjpeg out.mp4

   핀
     microSD 1-bit 모드 : GPIO14 CLK · GPIO15 CMD · GPIO2 D0
     나노 링크 RX       : GPIO3 (U0RXD)  ← 나노 D1(TX) 10k/20k 분압 (5 V → 3.3 V)
     디버그 출력        : GPIO1 (U0TXD)
     업로드할 때는 나노 링크선을 뽑는다.

   접속 : Wi-Fi "%%SSID%%"  →  http://192.168.4.1
//@if GCS
          192.168.4.1        = 달 착륙 미션 관제소 (영상분석 · GNC · 코드 생성)
          192.168.4.1/basic  = 간단 화면 · /serial = 나노 시리얼 줄 (관제소 시리얼 창)
          관제소는 이 펌웨어 안에 들어 있어 인터넷 없이 카메라 Wi-Fi 만으로 동작한다.
//@endif
   ══════════════════════════════════════════════════════════════ */
#include "esp_camera.h"
#include <WiFi.h>
#include "esp_wifi.h"
#include "esp_http_server.h"
#include "FS.h"
#include "SD_MMC.h"

// ── 사용자 설정 ─────────────────────────────────────────
const char *AP_SSID = "%%SSID%%";
const char *AP_PASS = "%%PASS%%";
const int   AP_CH   = %%CH%%;

const framesize_t REC_SIZE = %%FSIZE%%;
const int   REC_QUAL   = %%QUAL%%;              // JPEG (낮을수록 고화질·큰 파일)
const int   REC_FPS    = %%FPS%%;               // 목표 촬영 주기
const uint32_t PREROLL_MS = %%PREROLL%%;        // 기록 시작 이전 몇 ms 를 영상에 포함할지
const uint32_t POST_MS    = %%POST%%;           // SAFE 이후 추가 기록
const uint32_t MAX_REC_MS = %%MAXREC%%;         // 안전 상한
const bool  CAM_VFLIP  = %%VFLIP%%;
const bool  CAM_HMIRROR= %%HMIRROR%%;
const int   LAMP_CM    = %%LAMPCM%%;            // 이 고도 이하에서 착륙등 (0 = 사용 안 함)
const int   LAMP_DUTY  = %%LAMPDUTY%%;          // 0~255 (최대 약 200 mA 소모)

// ── AI-Thinker 핀맵 ─────────────────────────────────────
#define PWDN_GPIO_NUM 32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 0
#define SIOD_GPIO_NUM 26
#define SIOC_GPIO_NUM 27
#define Y9_GPIO_NUM 35
#define Y8_GPIO_NUM 34
#define Y7_GPIO_NUM 39
#define Y6_GPIO_NUM 36
#define Y5_GPIO_NUM 21
#define Y4_GPIO_NUM 19
#define Y3_GPIO_NUM 18
#define Y2_GPIO_NUM 5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM 23
#define PCLK_GPIO_NUM 22
#define LAMP_PIN 4
#define STATUS_LED 33          // 반전 논리

// ── 링버퍼 ──────────────────────────────────────────────
#define N_SLOT    %%NSLOT%%
#define SLOT_MAX  (%%SLOTKB%% * 1024)
enum { S_EMPTY = 0, S_READY, S_FILL, S_PEND };
struct Tel { char st[12]; float d; float v; uint16_t vbat; uint16_t vsrv; int16_t leg; };
struct Slot { uint8_t *buf; uint32_t len, t, seq; volatile uint8_t st; Tel tel; };
Slot slots[N_SLOT];
volatile int head = -1;
uint32_t seqNo = 0;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
QueueHandle_t frameQ, telQ;

// ── 공유 상태 ───────────────────────────────────────────
volatile bool recReq = false, recording = false, sdOK = false;
volatile uint32_t recStart = 0, stopAt = 0, framesRec = 0, dropped = 0, bytesRec = 0;
volatile uint32_t capFrames = 0, capIntervalMs = 0;
Tel tel = {"BOOT", -1, 0, 0, 0, -1};
volatile uint32_t lastTelMs = 0;
char flightDir[24] = "";
int  flightNo = 0;

uint8_t *liveBuf = nullptr; volatile uint32_t liveLen = 0, liveSeq = 0;
SemaphoreHandle_t liveMtx;
volatile int streamClients = 0;

httpd_handle_t webSrv = NULL, strmSrv = NULL;

// ── 램프 (2.x / 3.x 호환) ───────────────────────────────
static void lampInit() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(LAMP_PIN, 5000, 8);
#else
  ledcSetup(7, 5000, 8); ledcAttachPin(LAMP_PIN, 7);
#endif
}
static void lampSet(int d) {
  static int last = -1; d = constrain(d, 0, 255); if (d == last) return; last = d;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(LAMP_PIN, d);
#else
  ledcWrite(7, d);
#endif
}

// ══════════════════════════════════════════════════════════
// 촬영 태스크 : 항상 촬영해서 링버퍼에 넣고, 기록 중이면 큐로 넘긴다
// ══════════════════════════════════════════════════════════
void captureTask(void *) {
  TickType_t last = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / REC_FPS);
  uint32_t prevT = 0;
  for (;;) {
    vTaskDelayUntil(&last, period);
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) continue;
    uint32_t now = millis();
    if (prevT) capIntervalMs = now - prevT;
    prevT = now; capFrames = capFrames + 1;

    if (fb->len <= SLOT_MAX) {
      int idx = (head + 1) % N_SLOT;
      bool ok = false;
      portENTER_CRITICAL(&mux);
      if (slots[idx].st != S_PEND) { slots[idx].st = S_FILL; ok = true; }
      portEXIT_CRITICAL(&mux);
      if (ok) {
        memcpy(slots[idx].buf, fb->buf, fb->len);
        slots[idx].len = fb->len; slots[idx].t = now; slots[idx].seq = ++seqNo;
        slots[idx].tel = tel;
        bool queued = false;
        portENTER_CRITICAL(&mux);
        if (recording) { slots[idx].st = S_PEND; queued = true; } else slots[idx].st = S_READY;
        portEXIT_CRITICAL(&mux);
        if (queued && xQueueSend(frameQ, &idx, 0) != pdTRUE) {
          portENTER_CRITICAL(&mux); slots[idx].st = S_READY; portEXIT_CRITICAL(&mux);
          dropped = dropped + 1;
        }
        head = idx;
      } else dropped = dropped + 1;
    }
    if (streamClients > 0 && fb->len <= SLOT_MAX && xSemaphoreTake(liveMtx, 0) == pdTRUE) {
      memcpy(liveBuf, fb->buf, fb->len); liveLen = fb->len; liveSeq = liveSeq + 1;
      xSemaphoreGive(liveMtx);
    }
    esp_camera_fb_return(fb);
  }
}

// ══════════════════════════════════════════════════════════
// 기록 태스크 : SD 파일 쓰기는 이 태스크만 한다
// ══════════════════════════════════════════════════════════
File fVid, fIdx, fTel;
uint32_t vidOff = 0, fCount = 0;

void writeFrame(int idx) {
  Slot &s = slots[idx];
  size_t w = fVid.write(s.buf, s.len);
  char line[128];
  int n = snprintf(line, sizeof(line), "%lu,%lu,%lu,%lu,%s,%.1f,%.2f,%u,%u\n",
                   (unsigned long)fCount, (unsigned long)(s.t - recStart), (unsigned long)vidOff, (unsigned long)s.len,
                   s.tel.st, s.tel.d, s.tel.v, s.tel.vbat, s.tel.vsrv);
  fIdx.write((uint8_t *)line, n);
  vidOff += w; bytesRec = bytesRec + w; fCount++; framesRec = fCount;
  portENTER_CRITICAL(&mux); s.st = S_READY; portEXIT_CRITICAL(&mux);
  if ((fCount % 24) == 0) { fVid.flush(); fIdx.flush(); fTel.flush(); }
}

bool openFlight() {
  if (!SD_MMC.exists("/ELEDA")) SD_MMC.mkdir("/ELEDA");
  for (int i = 1; i < 10000; i++) {
    snprintf(flightDir, sizeof(flightDir), "/ELEDA/F%04d", i);
    if (!SD_MMC.exists(flightDir)) { flightNo = i; break; }
  }
  SD_MMC.mkdir(flightDir);
  char p[48];
  snprintf(p, sizeof(p), "%s/video.mjpeg", flightDir); fVid = SD_MMC.open(p, FILE_WRITE);
  snprintf(p, sizeof(p), "%s/index.csv", flightDir);   fIdx = SD_MMC.open(p, FILE_WRITE);
  snprintf(p, sizeof(p), "%s/tel.csv", flightDir);     fTel = SD_MMC.open(p, FILE_WRITE);
  if (!fVid || !fIdx || !fTel) return false;
  fIdx.print("frame,t_ms,offset,len,state,dist_cm,v_mps,vbat_mv,vservo_mv\n");
  fTel.print("esp_ms,line\n");
  vidOff = 0; fCount = 0;
  return true;
}

void writerTask(void *) {
  char tl[112];
  for (;;) {
    if (recReq && !recording && sdOK) {
      if (openFlight()) {
        recStart = millis() - PREROLL_MS; stopAt = 0; framesRec = 0; bytesRec = 0; dropped = 0;
        int list[N_SLOT]; int n = 0;
        uint32_t cut = millis() - PREROLL_MS;
        portENTER_CRITICAL(&mux);
        for (int i = 0; i < N_SLOT; i++)
          if (slots[i].st == S_READY && (int32_t)(slots[i].t - cut) >= 0) { slots[i].st = S_PEND; list[n++] = i; }
        recording = true;
        portEXIT_CRITICAL(&mux);
        for (int a = 1; a < n; a++) { int k = list[a], b = a - 1; while (b >= 0 && slots[list[b]].seq > slots[k].seq) { list[b + 1] = list[b]; b--; } list[b + 1] = k; }
        if (n) recStart = slots[list[0]].t;
        fTel.printf("%lu,$REC,START\n", (unsigned long)recStart);
        Serial.printf("[rec] start %s  preroll %d frames\n", flightDir, n);
        for (int i = 0; i < n; i++) writeFrame(list[i]);
      } else {
        Serial.println("[rec] SD 파일 열기 실패");
        recReq = false;
      }
    }

    int idx;
    if (xQueueReceive(frameQ, &idx, pdMS_TO_TICKS(20)) == pdTRUE && recording) writeFrame(idx);
    while (xQueueReceive(telQ, tl, 0) == pdTRUE) if (recording) fTel.print(tl);

    bool timeUp = recording && (millis() - recStart > MAX_REC_MS);
    bool post   = recording && stopAt && (int32_t)(millis() - stopAt) >= 0;
    if (recording && (!recReq || timeUp || post)) {
      portENTER_CRITICAL(&mux); recording = false; portEXIT_CRITICAL(&mux);
      while (xQueueReceive(frameQ, &idx, 0) == pdTRUE) writeFrame(idx);
      fVid.close(); fIdx.close(); fTel.close();
      recReq = false; stopAt = 0;
      Serial.printf("[rec] stop  %lu frames, %lu KB, dropped %lu\n",
                    (unsigned long)framesRec, (unsigned long)(bytesRec / 1024), (unsigned long)dropped);
    }
  }
}

// ══════════════════════════════════════════════════════════
// 나노 시리얼 줄 보관 (관제소의 시리얼 창으로 보낸다)
// ══════════════════════════════════════════════════════════
#define LOG_N 40
#define LOG_W 100
char logBuf[LOG_N][LOG_W];
volatile uint32_t logHead = 0;                   // 지금까지 받은 줄 수 = 마지막 줄 번호
portMUX_TYPE logMux = portMUX_INITIALIZER_UNLOCKED;
void pushLog(const char *s) {
  portENTER_CRITICAL(&logMux);
  uint32_t i = logHead % LOG_N;
  strncpy(logBuf[i], s, LOG_W - 1); logBuf[i][LOG_W - 1] = 0;
  logHead = logHead + 1;
  portEXIT_CRITICAL(&logMux);
}

// ══════════════════════════════════════════════════════════
// 나노 링크 파서
// ══════════════════════════════════════════════════════════
void handleLine(char *s) {
  if (s[0] != '$') return;
  char q[112];
  snprintf(q, sizeof(q), "%lu,%s\n", (unsigned long)millis(), s);
  xQueueSend(telQ, q, 0);
  lastTelMs = millis();

  if (!strncmp(s, "$T,", 3)) {           // $T,t,state,dist,v,vcc,vbat,vservo,leg
    char *tok[10]; int n = 0;
    for (char *p = strtok(s, ","); p && n < 10; p = strtok(nullptr, ",")) tok[n++] = p;
    if (n >= 8) {
      Tel t; strncpy(t.st, tok[2], sizeof(t.st) - 1); t.st[sizeof(t.st) - 1] = 0;
      t.d = atof(tok[3]); t.v = atof(tok[4]); t.vbat = atoi(tok[6]); t.vsrv = atoi(tok[7]);
      t.leg = n >= 9 ? atoi(tok[8]) : -1;            // 다리 각도
      tel = t;
    }
  } else if (!strncmp(s, "$EV,", 4)) {
    bool start = strstr(s, ",DESC") || strstr(s, ",REL") || strstr(s, ",DEP");   // DESC = 줄 하강 시작
//@if ARMREC
    if (strstr(s, ",ARM")) start = true;   // 초음파 트리거 : ARM 순간부터 기록
//@endif
    if (start && !recReq) { recReq = true; Serial.println("[link] 기록 시작"); }
    if (strstr(s, ",SAFE") && recording) stopAt = millis() + POST_MS;
  }
}

// ══════════════════════════════════════════════════════════
// 웹 서버
// ══════════════════════════════════════════════════════════
static void cors(httpd_req_t *r) { httpd_resp_set_hdr(r, "Access-Control-Allow-Origin", "*"); }

#define BOUNDARY "eledaframe"
static esp_err_t stream_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=" BOUNDARY);
  cors(req);
  uint8_t *buf = (uint8_t *)ps_malloc(SLOT_MAX);
  if (!buf) return ESP_FAIL;
  streamClients = streamClients + 1;
  uint32_t seen = 0; esp_err_t res = ESP_OK; char hdr[96];
  while (res == ESP_OK) {
    if (liveSeq == seen) { vTaskDelay(pdMS_TO_TICKS(15)); continue; }
    uint32_t len = 0;
    if (xSemaphoreTake(liveMtx, pdMS_TO_TICKS(100)) == pdTRUE) {
      len = liveLen; memcpy(buf, liveBuf, len); seen = liveSeq; xSemaphoreGive(liveMtx);
    }
    if (!len) continue;
    int h = snprintf(hdr, sizeof(hdr), "\r\n--" BOUNDARY "\r\nContent-Type: image/jpeg\r\nContent-Length: %lu\r\n\r\n", (unsigned long)len);
    res = httpd_resp_send_chunk(req, hdr, h);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char *)buf, len);
  }
  streamClients = streamClients - 1;
  free(buf);
  return res;
}

// /serial?since=N  →  "번호<TAB>줄" 여러 줄 (N 보다 새 줄만)
static esp_err_t serial_handler(httpd_req_t *req) {
  char q[32] = {0}, v[12] = {0}; uint32_t since = 0;
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK && httpd_query_key_value(q, "since", v, sizeof(v)) == ESP_OK) since = strtoul(v, NULL, 10);
  static char copy[LOG_N][LOG_W];
  static char out[LOG_N * (LOG_W + 12)];
  portENTER_CRITICAL(&logMux);
  uint32_t head = logHead;
  memcpy(copy, logBuf, sizeof(copy));
  portEXIT_CRITICAL(&logMux);
  uint32_t from = head > LOG_N ? head - LOG_N : 0;
  if (since > from) from = since;
  size_t n = 0;
  for (uint32_t s = from + 1; s <= head && n < sizeof(out) - LOG_W - 12; s++)
    n += snprintf(out + n, sizeof(out) - n, "%lu\t%s\n", (unsigned long)s, copy[(s - 1) % LOG_N]);
  cors(req); httpd_resp_set_type(req, "text/plain; charset=utf-8");
  return httpd_resp_send(req, out, n);
}

static esp_err_t status_handler(httpd_req_t *req) {
  char j[420];
  snprintf(j, sizeof(j),
    "{\"rec\":%d,\"sd\":%d,\"flight\":\"%s\",\"frames\":%lu,\"kb\":%lu,\"dropped\":%lu,"
    "\"fps\":%.1f,\"state\":\"%s\",\"dist\":%.1f,\"v\":%.2f,\"vbat\":%u,\"vservo\":%u,"
    "\"leg\":%d,\"link_age_ms\":%lu,\"sd_free_mb\":%lu,\"heap\":%u,\"psram\":%u}",
    recording ? 1 : 0, sdOK ? 1 : 0, flightDir, (unsigned long)framesRec, (unsigned long)(bytesRec / 1024),
    (unsigned long)dropped, capIntervalMs ? 1000.0 / capIntervalMs : 0.0, tel.st, tel.d, tel.v, tel.vbat, tel.vsrv, (int)tel.leg,
    (unsigned long)(millis() - lastTelMs),
    sdOK ? (unsigned long)((SD_MMC.totalBytes() - SD_MMC.usedBytes()) / 1048576ULL) : 0UL,
    (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getFreePsram());
  cors(req); httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, j, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t rec_handler(httpd_req_t *req) {
  char q[32] = {0}, v[4] = {0};
  httpd_req_get_url_query_str(req, q, sizeof(q));
  httpd_query_key_value(q, "on", v, sizeof(v));
  recReq = (v[0] == '1');
  cors(req); httpd_resp_set_type(req, "text/plain");
  return httpd_resp_send(req, recReq ? "rec on" : "rec off", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t files_handler(httpd_req_t *req) {
  cors(req); httpd_resp_set_type(req, "application/json");
  httpd_resp_send_chunk(req, "[", 1);
  if (sdOK) {
    File root = SD_MMC.open("/ELEDA");
    bool first = true;
    if (root) {
      File d = root.openNextFile();
      while (d) {
        if (d.isDirectory()) {
          char p[48], line[96]; const char *nm = d.name();
          const char *base = strrchr(nm, '/'); base = base ? base + 1 : nm;
          snprintf(p, sizeof(p), "/ELEDA/%s/video.mjpeg", base);
          File v = SD_MMC.open(p);
          snprintf(line, sizeof(line), "%s{\"f\":\"%s\",\"kb\":%lu}", first ? "" : ",", base, v ? (unsigned long)(v.size() / 1024) : 0UL);
          if (v) v.close();
          httpd_resp_send_chunk(req, line, strlen(line)); first = false;
        }
        d.close(); d = root.openNextFile();
      }
      root.close();
    }
  }
  httpd_resp_send_chunk(req, "]", 1);
  return httpd_resp_send_chunk(req, NULL, 0);
}

static esp_err_t dl_handler(httpd_req_t *req) {
  char q[96] = {0}, f[16] = {0}, n[16] = {0}, p[64];
  httpd_req_get_url_query_str(req, q, sizeof(q));
  httpd_query_key_value(q, "f", f, sizeof(f));
  httpd_query_key_value(q, "n", n, sizeof(n));
  cors(req);
  if (recording) { httpd_resp_set_status(req, "409 Conflict"); return httpd_resp_send(req, "recording", HTTPD_RESP_USE_STRLEN); }
  if (strstr(f, "..") || strstr(n, "..") || strchr(n, '/')) return httpd_resp_send_404(req);
  snprintf(p, sizeof(p), "/ELEDA/%s/%s", f, n);
  File file = SD_MMC.open(p);
  if (!file) return httpd_resp_send_404(req);
  httpd_resp_set_type(req, strstr(n, ".csv") ? "text/csv" : "application/octet-stream");
  char cd[64]; snprintf(cd, sizeof(cd), "attachment; filename=%s_%s", f, n);
  httpd_resp_set_hdr(req, "Content-Disposition", cd);
  static uint8_t chunk[4096];
  esp_err_t r = ESP_OK; size_t k;
  while ((k = file.read(chunk, sizeof(chunk))) > 0 && r == ESP_OK) r = httpd_resp_send_chunk(req, (const char *)chunk, k);
  file.close();
  if (r == ESP_OK) httpd_resp_send_chunk(req, NULL, 0);
  return r;
}

static esp_err_t preset_handler(httpd_req_t *req) {
  char q[32] = {0}, p[16] = {0};
  httpd_req_get_url_query_str(req, q, sizeof(q));
  httpd_query_key_value(q, "p", p, sizeof(p));
  sensor_t *s = esp_camera_sensor_get();
  if (!strcmp(p, "fast")) {             // 고속 낙하 — 셔터를 짧게 (모션블러 감소)
    s->set_exposure_ctrl(s, 0); s->set_aec_value(s, 120); s->set_gain_ctrl(s, 1); s->set_gainceiling(s, (gainceiling_t)4);
  } else if (!strcmp(p, "terrain")) {   // 지면 분석 — 노출 고정·흑백
    s->set_exposure_ctrl(s, 0); s->set_aec_value(s, 300); s->set_gain_ctrl(s, 0); s->set_agc_gain(s, 2); s->set_special_effect(s, 2);
  } else {                              // auto
    s->set_exposure_ctrl(s, 1); s->set_gain_ctrl(s, 1); s->set_special_effect(s, 0); s->set_gainceiling(s, (gainceiling_t)2);
  }
  cors(req); return httpd_resp_send(req, p, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t basic_handler(httpd_req_t *req) {
  static const char html[] =
    "<!DOCTYPE html><html><head><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'>"
    "<title>SRC E-LEDA CAM</title><style>body{background:#0b1118;color:#cfe0ef;font-family:sans-serif;margin:14px}"
    "img{width:100%;max-width:640px;border:1px solid #2b4257;background:#000}button,a.b{background:#16222f;color:#cfe0ef;"
    "border:1px solid #2b4257;padding:8px 12px;margin:3px;border-radius:6px;text-decoration:none;display:inline-block}"
    "#s{font-family:monospace;font-size:13px;white-space:pre;color:#8fd3a8}.r{background:#c0392b!important}</style></head><body>"
    "<h3>SRC E-LEDA 하강 카메라</h3><img id=v src='http://192.168.4.1:81/stream'><div>"
    "<button onclick=\"fetch('/rec?on=1')\" class=r>● 기록 시작</button><button onclick=\"fetch('/rec?on=0')\">■ 정지</button>"
    "<button onclick=\"fetch('/preset?p=auto')\">자동노출</button><button onclick=\"fetch('/preset?p=fast')\">고속셔터</button></div>"
    "<div id=s></div><h4>비행 기록</h4><div id=f></div><script>"
    "setInterval(()=>fetch('/status').then(r=>r.json()).then(j=>{s.textContent="
    "`REC ${j.rec?'●':'○'}  ${j.flight}  ${j.frames} fr  ${j.kb} KB  drop ${j.dropped}\\n`+"
    "`FPS ${j.fps}  상태 ${j.state}  고도 ${j.dist} cm  ${j.v} m/s\\nVBAT ${j.vbat} mV  SERVO ${j.vservo} mV  SD ${j.sd_free_mb} MB`}),700);"
    "function L(){fetch('/files').then(r=>r.json()).then(a=>{f.innerHTML=a.map(x=>`${x.f} (${x.kb} KB) `+"
    "['video.mjpeg','index.csv','tel.csv'].map(n=>`<a class=b href='/dl?f=${x.f}&n=${n}'>${n}</a>`).join('')).join('<br>')})}L();setInterval(L,5000)"
    "<" "/script></body></html>";
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
}

//@if GCS
// ══════════════════════════════════════════════════════════
// GNC 관제소 (E-LEDA GCS) — 영상분석·타겟 중앙 오차·오차범위
// 브라우저에서 분석하므로 ESP32 부담은 화면 파일 전송뿐이다
// ══════════════════════════════════════════════════════════
static const char GCS_HTML[] PROGMEM = R"%%RD%%(
%%GCSHTML%%
)%%RD%%";

static esp_err_t gcs_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
  return httpd_resp_send(req, GCS_HTML, HTTPD_RESP_USE_STRLEN);
}
//@endif

void startServers() {
  httpd_config_t c = HTTPD_DEFAULT_CONFIG();
  c.server_port = 80; c.ctrl_port = 32768; c.max_uri_handlers = 12; c.stack_size = 6144; c.lru_purge_enable = true;
  httpd_uri_t u[] = {
//@if GCS
    {"/", HTTP_GET, gcs_handler, NULL}, {"/basic", HTTP_GET, basic_handler, NULL},
//@else
    {"/", HTTP_GET, basic_handler, NULL},
//@endif
    {"/status", HTTP_GET, status_handler, NULL}, {"/serial", HTTP_GET, serial_handler, NULL},
    {"/rec", HTTP_GET, rec_handler, NULL}, {"/files", HTTP_GET, files_handler, NULL},
    {"/dl", HTTP_GET, dl_handler, NULL}, {"/preset", HTTP_GET, preset_handler, NULL}};
  if (httpd_start(&webSrv, &c) == ESP_OK)
    for (auto &x : u) httpd_register_uri_handler(webSrv, &x);
  c.server_port = 81; c.ctrl_port = 32769;
  httpd_uri_t us = {"/stream", HTTP_GET, stream_handler, NULL};
  if (httpd_start(&strmSrv, &c) == ESP_OK) httpd_register_uri_handler(strmSrv, &us);
}

// ══════════════════════════════════════════════════════════
bool initSD() {
  for (int i = 0; i < 3; i++) {
    if (SD_MMC.begin("/sdcard", true)) {          // true = 1-bit 모드
      if (SD_MMC.cardType() != CARD_NONE) return true;
      SD_MMC.end();
    }
    delay(400);
  }
  return false;
}

void setup() {
  Serial.setRxBufferSize(1024);                   // begin() 보다 먼저
  Serial.begin(115200);                           // RX = GPIO3 ← 나노, TX = GPIO1 → 디버그
  pinMode(STATUS_LED, OUTPUT); digitalWrite(STATUS_LED, HIGH);

  camera_config_t cfg = {};
  cfg.ledc_channel = LEDC_CHANNEL_0; cfg.ledc_timer = LEDC_TIMER_0;
  cfg.pin_d0 = Y2_GPIO_NUM; cfg.pin_d1 = Y3_GPIO_NUM; cfg.pin_d2 = Y4_GPIO_NUM; cfg.pin_d3 = Y5_GPIO_NUM;
  cfg.pin_d4 = Y6_GPIO_NUM; cfg.pin_d5 = Y7_GPIO_NUM; cfg.pin_d6 = Y8_GPIO_NUM; cfg.pin_d7 = Y9_GPIO_NUM;
  cfg.pin_xclk = XCLK_GPIO_NUM; cfg.pin_pclk = PCLK_GPIO_NUM; cfg.pin_vsync = VSYNC_GPIO_NUM; cfg.pin_href = HREF_GPIO_NUM;
  cfg.pin_sccb_sda = SIOD_GPIO_NUM; cfg.pin_sccb_scl = SIOC_GPIO_NUM;
  cfg.pin_pwdn = PWDN_GPIO_NUM; cfg.pin_reset = RESET_GPIO_NUM;
  cfg.xclk_freq_hz = 20000000; cfg.pixel_format = PIXFORMAT_JPEG;
  cfg.frame_size = REC_SIZE; cfg.jpeg_quality = REC_QUAL; cfg.fb_count = 2;
  cfg.fb_location = CAMERA_FB_IN_PSRAM; cfg.grab_mode = CAMERA_GRAB_LATEST;
  if (esp_camera_init(&cfg) != ESP_OK) {
    Serial.println("[fail] camera");
    for (;;) { digitalWrite(STATUS_LED, !digitalRead(STATUS_LED)); delay(80); }
  }
  sensor_t *s = esp_camera_sensor_get();
  s->set_vflip(s, CAM_VFLIP); s->set_hmirror(s, CAM_HMIRROR);
  s->set_gainceiling(s, (gainceiling_t)2); s->set_lenc(s, 1);

  for (int i = 0; i < N_SLOT; i++) {
    slots[i].buf = (uint8_t *)ps_malloc(SLOT_MAX); slots[i].st = S_EMPTY;
    if (!slots[i].buf) { Serial.printf("[warn] PSRAM slot %d 부족\n", i); slots[i].st = S_PEND; }
  }
  liveBuf = (uint8_t *)ps_malloc(SLOT_MAX);
  liveMtx = xSemaphoreCreateMutex();
  frameQ = xQueueCreate(N_SLOT - 4, sizeof(int));
  telQ   = xQueueCreate(48, 112);

  delay(1500);                                    // 나노 부팅 동안 대기 후 SD 초기화
  sdOK = initSD();
  Serial.printf("SD : %s\n", sdOK ? "OK" : "없음 — 스트림만 동작");
  lampInit(); lampSet(0);

  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  WiFi.softAP(AP_SSID, AP_PASS, AP_CH, 0, 2);
  esp_wifi_set_ps(WIFI_PS_NONE);
  startServers();

  xTaskCreatePinnedToCore(captureTask, "cap", 4096, NULL, 5, NULL, 1);
  xTaskCreatePinnedToCore(writerTask,  "sd",  6144, NULL, 4, NULL, 0);
  Serial.println("SRC LANDER PROJECT CAM ready  http://192.168.4.1");
}

void loop() {
  static char buf[112]; static uint8_t n = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n') { buf[n] = 0; if (n > 2) { pushLog(buf); handleLine(buf); } n = 0; }
    else if (ch != '\r' && n < sizeof(buf) - 1) buf[n++] = ch;
  }
  bool low = LAMP_CM > 0 && tel.d > 0 && tel.d < LAMP_CM &&
             (!strcmp(tel.st, "DESCENT") || !strcmp(tel.st, "DEPLOYING") || !strcmp(tel.st, "LEGS_DOWN") || !strcmp(tel.st, "LANDED"));
  lampSet(low ? LAMP_DUTY : 0);
  digitalWrite(STATUS_LED, (millis() / (recording ? 120 : 1000)) % 2);
  delay(2);
}
</script>

<script>
{
const APP_HTML=document.getElementById('app').outerHTML;   // 펌웨어에 넣을 이 화면의 원본 (다른 코드보다 먼저)
const $=id=>document.getElementById(id);
const DEG=Math.PI/180,W=640,H=480,AW=160,AH=120;
const fx=(v,d=1)=>{if(!Number.isFinite(v))return '—';const t=v.toFixed(d);return /^-0(\.0+)?$/.test(t)?t.slice(1):t};
const esc=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const clamp=(v,a,b)=>Math.max(a,Math.min(b,v));
const today=()=>new Date().toISOString().slice(0,10);

// ═════════ 설정 ═════════
const DEF={p1:3,p2:5,p3:6,p4:11,trig:9,echo:10,land:20,reset:50,touch:10,close:0,open:180,step:5,maxCm:250,showText:true,
 ssid:'SRC-ELEDA',pass:'eleda2026',ch:6,fsize:'VGA',fps:12,lamp:true,gcsOn:true,
 fov:66,rot:0,pad:'red',padCm:30,tol:10,span:26,sens:3,mission:'m4'};
const KEY='srcLander1',EC=window.ELEDA_CFG||null;
let S=Object.assign({},DEF);
try{const st=JSON.parse(localStorage.getItem(KEY)||'null');if(EC){Object.assign(S,EC);if(st&&st._stamp===EC._stamp)Object.assign(S,st)}else if(st)Object.assign(S,st)}catch(e){if(EC)Object.assign(S,EC)}
if(EC)S._stamp=EC._stamp;
const save=()=>{try{localStorage.setItem(KEY,JSON.stringify(S))}catch(e){}};
const PADS={red:['빨강','#e8233f',{mode:'color',hue:350}],orange:['주황','#ff7a1a',{mode:'color',hue:25}],yellow:['노랑','#ffd23f',{mode:'color',hue:50}],green:['초록','#2fbf5a',{mode:'color',hue:135}],blue:['파랑','#2f6bff',{mode:'color',hue:222}],white:['흰색','#f4f4f4',{mode:'bright'}]};
const DPINS=[2,3,4,5,6,7,8,9,10,11,12,13];

// 슬라이더 (첨부 코드 생성기와 같은 4가지 + 줄 하강 미션용 2가지)
const GEN=[['land','LAND_DISTANCE_CM','다리 펴는 높이','cm',5,100,1],['reset','RESET_DISTANCE_CM','다리 접는 높이 (다시 올렸을 때)','cm',10,200,1],
 ['touch','TOUCH_CM','착지 판정 거리','cm',3,30,1],['close','ANGLE_CLOSE','접힘 각도','°',0,180,1],['open','ANGLE_OPEN','전개 각도','°',0,180,1],['step','DEPLOY_STEP_MS','전개 속도 (1°마다 기다림)','ms',1,40,1]];
const PINF=[['p1','SERVO_PIN_1','LEG1 서보'],['p2','SERVO_PIN_2','LEG2 서보'],['p3','SERVO_PIN_3','LEG3 서보'],['p4','SERVO_PIN_4','LEG4 서보'],['trig','TRIG_PIN','초음파 TRIG'],['echo','ECHO_PIN','초음파 ECHO']];
const CAMF=[['ssid','AP_SSID','Wi-Fi 이름','text'],['pass','AP_PASS','Wi-Fi 비밀번호 (8자 이상)','text'],['ch','AP_CH','Wi-Fi 채널','sel',[[1,'1'],[6,'6'],[11,'11']]],
 ['fsize','REC_SIZE','영상 크기','sel',[['QVGA','QVGA 320×240'],['VGA','VGA 640×480'],['SVGA','SVGA 800×600']]],['fps','REC_FPS','촬영 FPS','num',5,20],
 ['lamp','LAMP_CM','착륙등 (낮은 고도에서 LED)','chk'],['gcsOn','GCS_HTML','관제소를 카메라에 넣기','chk'],['showText','SHOW_TEXT','Nano 한글 상태 줄 (시리얼)','chk']];
const MISF=[['fov','','렌즈 수평 화각','sel',[[66,'기본 렌즈 66°'],[120,'광각 렌즈 120°']]],['rot','','화면 위쪽은 교실의','sel',[[0,'앞쪽 (칠판)'],[90,'오른쪽'],[180,'뒤쪽'],[270,'왼쪽']]],
 ['pad','','착륙 패드 색','sel',Object.entries(PADS).map(([k,v])=>[k,v[0]])],['padCm','','착륙 패드 지름','num',10,100,'cm'],['tol','','정밀 착륙 허용 반경','num',2,50,'cm'],
 ['span','','착륙선 다리 폭','num',10,60,'cm'],['sens','','위험 탐지 민감도','num',1,5,'1~5']];

function buildGen(){
 $('genSl').innerHTML=GEN.map(([k,c,l,u,a,b,st])=>`<div class="sl"><div class="hd"><label for="g-${k}">${l}</label><b class="num" id="v-${k}">${S[k]} ${u}</b></div><input type="range" id="g-${k}" min="${a}" max="${b}" step="${st}" value="${S[k]}" style="width:100%"><code>${c}</code></div>`).join('');
 $('genPins').innerHTML=PINF.map(([k,c,l])=>`<div class="fg"><label for="g-${k}">${l} <code class="small">${c}</code></label><select id="g-${k}">${DPINS.map(p=>`<option value="${p}"${+S[k]===p?' selected':''}>D${p}</option>`).join('')}</select></div>`).join('');
 const fld=([k,c,l,t,a,b,u])=>{let ctl;
  if(t==='text')ctl=`<input id="g-${k}" value="${esc(S[k])}" maxlength="31" spellcheck="false">`;
  else if(t==='sel')ctl=`<select id="g-${k}">${a.map(([v,n])=>`<option value="${v}"${String(S[k])===String(v)?' selected':''}>${esc(n)}</option>`).join('')}</select>`;
  else if(t==='chk')ctl=`<input type="checkbox" id="g-${k}"${S[k]?' checked':''} style="justify-self:end">`;
  else ctl=`<input type="number" id="g-${k}" value="${S[k]}" min="${a}" max="${b}" inputmode="decimal">`;
  return `<div class="fg"><label for="g-${k}">${l}${u?` <span class="small">(${u})</span>`:''}</label>${ctl}</div>`};
 $('genCam').innerHTML=CAMF.map(fld).join('');$('genMis').innerHTML=MISF.map(fld).join('');
}
const CONST_OF={};[...GEN,...PINF,...CAMF].forEach(f=>{if(f[1])CONST_OF[f[0]]=f[1]});
CONST_OF.fsize='REC_SIZE';CONST_OF.lamp='LAMP_CM';
const CAM_KEYS=new Set(['ssid','pass','ch','fsize','fps','lamp','gcsOn','fov','rot','pad','padCm','tol','span','sens']);
document.addEventListener('input',onGen);document.addEventListener('change',onGen);
function onGen(e){const el=e.target;if(!el.id||!el.id.startsWith('g-'))return;const k=el.id.slice(2);
 let v=el.type==='checkbox'?el.checked:el.value;
 if(el.type==='range'||el.type==='number'||(el.tagName==='SELECT'&&k!=='fsize'&&k!=='pad'))v=parseFloat(v);
 if(typeof v==='number'&&!Number.isFinite(v))return;
 if(S[k]===v)return;S[k]=v;save();
 const g=GEN.find(x=>x[0]===k);if(g)$('v-'+k).textContent=v+' '+g[3];
 if(k==='pad'){track=null}
 showCode(CAM_KEYS.has(k)?'cam':'nano',CONST_OF[k]);genChecks();drawTop();drawLadder();
}

// ═════════ 코드 생성 ═════════
function pp(tpl,fl,vars){const out=[],st=[];
 for(const line of tpl.replace(/^\n/,'').replace(/\n$/,'').split('\n')){const m=line.trim().match(/^\/\/@(if|else|endif)\s*(!?)(\w*)/);
  if(m){if(m[1]==='if')st.push(m[2]?!fl[m[3]]:!!fl[m[3]]);else if(m[1]==='else')st.push(!st.pop());else st.pop();continue}
  if(st.every(Boolean))out.push(line)}
 return out.join('\n').replace(/%%(\w+)%%/g,(_,k)=>k in vars?vars[k]:'/*?'+k+'*/')}
function nanoCode(){const span=Math.abs(S.open-S.close);
 return pp($('tplNano').textContent,{},{DATE:today(),P1:S.p1,P2:S.p2,P3:S.p3,P4:S.p4,TRIG:S.trig,ECHO:S.echo,LAND:(+S.land).toFixed(1),RESET:(+S.reset).toFixed(1),TOUCH:(+S.touch).toFixed(1),
  CLOSE:S.close,OPEN:S.open,STEP:S.step,SPAN:span,DEPLOYMS:span*S.step,MAXCM:(+S.maxCm).toFixed(1),TEXT:String(!!S.showText)})}
const FS={QVGA:['FRAMESIZE_QVGA',24],VGA:['FRAMESIZE_VGA',56],SVGA:['FRAMESIZE_SVGA',80]};
function stampOf(o){const js=JSON.stringify(o);let h=0;for(const c of js)h=(h*31+c.charCodeAt(0))|0;return today()+'-'+(h>>>0).toString(36)}
function selfHtml(){const cfg=Object.assign({},S);delete cfg._stamp;cfg._stamp=stampOf(cfg);
 return '<!DOCTYPE html>\n<html lang="ko"><head><meta charset="UTF-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>SRC LANDER PROJECT 관제소</title><script>window.ELEDA_CFG='+JSON.stringify(cfg).replace(/</g,'\\u003c')+';<'+'/script></head><body>'+APP_HTML+'</body></html>'}
function camCode(){const q=s=>String(s).replace(/[\\"]/g,''),fs=FS[S.fsize]||FS.VGA,pre=2500,n=Math.max(12,Math.ceil(pre/1000*S.fps)+10);
 return pp($('tplCam').textContent,{GCS:!!S.gcsOn,ARMREC:false},{DATE:today(),SSID:q(S.ssid),PASS:q(S.pass),CH:S.ch,FSIZE:fs[0],QUAL:12,FPS:Math.round(S.fps),PREROLL:pre,POST:4000,MAXREC:300000,
  VFLIP:'true',HMIRROR:'false',LAMPCM:S.lamp?80:0,LAMPDUTY:120,NSLOT:n,SLOTKB:fs[1],TRIGDESC:'"$EV,..,DESC" (줄 하강 시작) 또는 DEP',RD:'ELEDA'+'_GCS',GCSHTML:S.gcsOn?selfHtml():''})}
let codeTab='nano',codeText='',hotTimer=0;
function showCode(tab,hot){codeTab=tab||codeTab;$('tNano').classList.toggle('on',codeTab==='nano');$('tCam').classList.toggle('on',codeTab==='cam');
 codeText=codeTab==='nano'?nanoCode():camCode();
 let shown=codeText;
 if(codeTab==='cam'&&S.gcsOn){const RD='ELEDA'+'_GCS';shown=codeText.replace(new RegExp('(R"'+RD+'\\(\\n)[\\s\\S]*?(\\n\\)'+RD+'")'),(m,a,b)=>a+`… 관제소 화면 HTML ${fx(selfHtml().length/1024,0)} KB — 「코드 복사」 하면 이 자리에 함께 들어갑니다 …`+b)}
 const lines=shown.split('\n');
 $('code').innerHTML=lines.map((l,i)=>`<span class="ln${hot&&l.includes(hot)?' hot':''}" data-n="${i+1}">${/^\s*(\/\/|\/\*|\*)/.test(l)?`<span class="cm">${esc(l)}</span>`:esc(l)}</span>`).join('');
 $('codeName').textContent=codeTab==='nano'?'lander_nano/lander_nano.ino':'lander_cam/lander_cam.ino';
 $('codeHint').innerHTML=codeTab==='nano'?'보드 <b>Arduino Nano</b> · 프로세서 ATmega328P (안 되면 Old Bootloader) · 업로드 전 D1 링크선 분리 · 시리얼 115200':'보드 <b>AI Thinker ESP32-CAM</b> · PSRAM Enabled · Partition <b>Huge APP</b> · 업로드 후 Wi-Fi <b>'+esc(S.ssid)+'</b> → http://192.168.4.1';
 if(hot){const hs=[...$('code').querySelectorAll('.hot')],h=hs.find(e=>/\b(const|#define|struct)\b/.test(e.textContent))||hs[0];if(h){const b=$('codeBody');b.scrollTop=h.offsetTop-b.clientHeight/3}clearTimeout(hotTimer);hotTimer=setTimeout(()=>$('code').querySelectorAll('.hot').forEach(e=>e.classList.remove('hot')),1800)}
}
$('tNano').onclick=()=>showCode('nano');$('tCam').onclick=()=>showCode('cam');
const cmsg=m=>{$('copyMsg').textContent=m;setTimeout(()=>$('copyMsg').textContent='',3500)};
$('bCopy').onclick=()=>{const t=codeText;
 const fb=()=>{try{const ta=document.createElement('textarea');ta.value=t;ta.style.cssText='position:fixed;top:0;left:0;opacity:0';document.body.appendChild(ta);ta.select();const ok=document.execCommand('copy');ta.remove();cmsg(ok?'복사됨 ✓':'복사 실패 — 파일 저장을 쓰세요')}catch(e){cmsg('복사 실패')}};
 if(navigator.clipboard&&navigator.clipboard.writeText)navigator.clipboard.writeText(t).then(()=>cmsg('복사됨 ✓ — Arduino IDE 에 붙여넣기'),fb);else fb()};
$('bSave').onclick=()=>{try{const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([codeText],{type:'text/plain'}));a.download=codeTab==='nano'?'lander_nano.ino':'lander_cam.ino';document.body.appendChild(a);a.click();a.remove();cmsg('저장 시도 — 안 되면 「코드 복사」')}catch(e){cmsg('이 화면에서는 저장이 막혀 있어요')}};
function genChecks(){const w=[],span=Math.abs(S.open-S.close),ms=span*S.step;
 if(S.reset<=S.land+5)w.push('「다리 접는 높이」가 「다리 펴는 높이」보다 5 cm 이상 커야 해요. 아니면 다리가 폈다 접었다를 반복해요.');
 if(S.touch>=S.land)w.push('「착지 판정 거리」는 「다리 펴는 높이」보다 작아야 해요.');
 const vReach=S.land/100/(ms/1000+0.15);
 if(vReach<0.10)w.push(`다리가 다 펴지는 데 ${fx(ms/1000,2)}초 걸려요. ${S.land} cm 에서 펴기 시작하면 ${fx(vReach,2)} m/s 보다 빨리 내려올 때 다리가 늦어요 → 「다리 펴는 높이」를 올리거나 「전개 속도」 숫자를 줄이세요.`);
 if(S.open>=178||S.close<=2)w.push('0°·180° 끝까지 돌리면 서보가 끝에 걸려 "웅~" 떨릴 수 있어요. 5~175° 를 권장해요.');
 if(String(S.pass).length<8)w.push('Wi-Fi 비밀번호는 8자 이상이어야 카메라 Wi-Fi 가 켜져요.');
 $('genWarn').innerHTML=w.map(t=>`<div class="warnbox">${esc(t)}</div>`).join('');
 $('topInfo').innerHTML=`전개 ${span}° × ${S.step} ms<br><b class="num" style="font-size:16px">${fx(ms/1000,2)} s</b>`;
}
function drawTop(t){const f=t==null?1:t;const ang=S.close+(S.open-S.close)*f;const s=$('topv');
 const out=Math.abs(Math.sin(ang*DEG))*24+6;let g=`<circle r="17" fill="#c99a2e" stroke="#f1cf7a" stroke-width="2"/><text y="4" text-anchor="middle" font-size="9" fill="#1d1400" font-weight="700">TOP</text>`;
 [45,135,225,315].forEach((a,i)=>{const c=Math.cos(a*DEG),sn=Math.sin(a*DEG);g+=`<line x1="${c*17}" y1="${sn*17}" x2="${c*(17+out)}" y2="${sn*(17+out)}" stroke="#9fb0d0" stroke-width="4" stroke-linecap="round"/><text x="${c*54}" y="${sn*54+3}" text-anchor="middle" font-size="8" fill="#9fabc2">D${[S.p4,S.p1,S.p2,S.p3][i]}</text>`});
 s.innerHTML=g}
let topT=0;setInterval(()=>{topT=(topT+1)%40;const f=topT<20?topT/19:1-(topT-20)/19;drawTop(f)},90);

// ═════════ 상태 · 로그 ═════════
let src='sim',running=false,tel={st:'—',d:-1,v:0,leg:-1,age:Infinity,rec:0},lastSt='';
const evlog=t=>{const d=document.createElement('div');d.textContent=new Date().toTimeString().slice(0,8)+'  '+t;$('evlog').prepend(d);while($('evlog').childElementCount>60)$('evlog').lastChild.remove()};
const serLines=[];
function serPush(line){serLines.push(line);if(serLines.length>300)serLines.shift();serDirty=true}
let serDirty=false;
setInterval(()=>{if(!serDirty)return;serDirty=false;const showT=$('serT').checked;
 const L=serLines.filter(l=>showT||!l.startsWith('$T')).slice(-120);
 const el=$('ser'),atEnd=el.scrollTop+el.clientHeight>=el.scrollHeight-20;
 el.innerHTML=L.map(l=>l.startsWith('$T')?`<span class="t">${esc(l)}</span>`:l.startsWith('$EV')?`<span class="e">${esc(l)}</span>`:/^[>=<\[]/.test(l)?`<span class="k">${esc(l)}</span>`:esc(l)).join('\n');
 if(atEnd)el.scrollTop=el.scrollHeight},250);
$('serT').onchange=()=>serDirty=true;
document.querySelectorAll('[data-help]').forEach(b=>b.onclick=()=>$(b.dataset.help).classList.toggle('show'));

// ═════════ 시뮬레이션 (달 표면 + 줄 하강 + Nano 코드 흉내) ═════════
const WM=6,PXM=256,tex=document.createElement('canvas');tex.width=tex.height=WM*PXM;const tg=tex.getContext('2d');
const simCv=document.createElement('canvas');simCv.width=W;simCv.height=H;const sctx=simCv.getContext('2d');
let seed=1;const rnd=()=>(seed=(seed*16807)%2147483647)/2147483647;
const sim={x:0,y:0,h:2,vz:0,padX:0,padY:0,down:false,up:false,mx:0,my:0,auto:false,wind:false,t:0,contact:false,touchV:0};
function buildWorld(){seed=Math.floor(Math.random()*1e6)+7;
 const P=WM*PXM;tg.fillStyle='#8d8b86';tg.fillRect(0,0,P,P);
 for(let i=0;i<26000;i++){const x=rnd()*P,y=rnd()*P,r=1+rnd()*3,l=50+rnd()*14;tg.fillStyle=`hsl(40 3% ${l}%)`;tg.fillRect(x,y,r,r)}
 sim.padX=(rnd()-0.5)*1.4;sim.padY=(rnd()-0.5)*1.4;const pr=S.padCm/200;
 const far=(x,y,r)=>Math.hypot(x-sim.padX,y-sim.padY)>pr+r+0.12;
 for(let i=0;i<14;i++){const x=(rnd()-0.5)*5,y=(rnd()-0.5)*5,r=0.08+rnd()*0.28;if(!far(x,y,r))continue;const X=(x+WM/2)*PXM,Y=(y+WM/2)*PXM,R=r*PXM;
  const g=tg.createRadialGradient(X-R*0.2,Y-R*0.2,R*0.1,X,Y,R);g.addColorStop(0,'#5a5853');g.addColorStop(0.8,'#6f6d68');g.addColorStop(1,'#b9b6ae');tg.fillStyle=g;tg.beginPath();tg.arc(X,Y,R,0,7);tg.fill();
  tg.strokeStyle='#cbc8c0';tg.lineWidth=R*0.12;tg.beginPath();tg.arc(X,Y,R,0.7,3.9);tg.stroke()}
 for(let i=0;i<46;i++){const x=(rnd()-0.5)*5.4,y=(rnd()-0.5)*5.4,r=0.025+rnd()*0.07;if(!far(x,y,r))continue;const X=(x+WM/2)*PXM,Y=(y+WM/2)*PXM,R=r*PXM;
  tg.fillStyle='rgba(20,20,22,.55)';tg.beginPath();tg.ellipse(X+R*0.6,Y+R*0.5,R*1.15,R*0.8,0.5,0,7);tg.fill();
  tg.fillStyle='#3d3b38';tg.beginPath();for(let k=0;k<7;k++){const a=k/7*Math.PI*2,rr=R*(0.75+rnd()*0.35);tg.lineTo(X+Math.cos(a)*rr,Y+Math.sin(a)*rr)}tg.closePath();tg.fill();
  tg.fillStyle='#6d6a64';tg.beginPath();tg.arc(X-R*0.25,Y-R*0.25,R*0.35,0,7);tg.fill()}
 const X=(sim.padX+WM/2)*PXM,Y=(sim.padY+WM/2)*PXM,R=pr*PXM;tg.fillStyle=PADS[S.pad][1];tg.beginPath();tg.arc(X,Y,R,0,7);tg.fill();
 tg.strokeStyle='#ffffff';tg.lineWidth=R*0.09;tg.beginPath();tg.arc(X,Y,R*0.62,0,7);tg.stroke();
 const a=(rnd()*Math.PI*2),d=0.35+rnd()*0.4;sim.x=sim.padX+Math.cos(a)*d;sim.y=sim.padY+Math.sin(a)*d;sim.h=2.1;sim.vz=0;sim.contact=false;
 nanoReset();evlog('새 착륙지 — 패드에서 '+fx(d*100,0)+' cm 떨어진 곳 2.1 m 위');
}
// Nano 코드와 같은 규칙
const NS=['READY','DESCENT','DEPLOYING','LEGS_DOWN','LANDED'];
let nano={};
function nanoReset(){nano={st:'READY',dist:-1,v:0,leg:S.close,down:0,still:0,stT:0,safe:false,sweep:null,lastM:0,lastT:0,lastTx:0,ok:0,fail:0,lastValid:0};}
function nEv(n,a){serPush(`$EV,${Math.round(sim.t*1000)},${n}${a!=null?','+Math.round(a):''}`)}
function nSet(s){nano.st=s;nano.stT=sim.t}
function nanoTick(){const t=sim.t;
 // 다리 스윕 (실제 코드의 sweepLegs 와 같은 시간)
 if(nano.sweep){const sw=nano.sweep,ang=sw.from+Math.sign(sw.to-sw.from)*Math.min(Math.abs(sw.to-sw.from),Math.floor((t-sw.t0)*1000/sw.ms));nano.leg=ang;
  if(ang===sw.to){nano.sweep=null;if(sw.kind==='dep'){nSet('LEGS_DOWN');nEv('LEGS_LOCKED',nano.dist);nano.still=0;if(S.showText)serPush('>>> 다리 전개 완료')}else{nSet('READY');nano.safe=false;nano.down=0;nano.still=0;if(S.showText)serPush('<<< 다리 접음 - 다시 하강 준비')}}}
 if(t-nano.lastM>=0.05){nano.lastM=t;
  const trueCm=sim.h*100,ok=trueCm>=2&&trueCm<=S.maxCm&&Math.random()>0.03;
  if(!ok)nano.fail++;else{nano.ok++;const d=trueCm+(Math.random()-0.5)*0.8;
   if(nano.dist>0&&nano.lastValid>0){const dt=t-nano.lastValid;if(dt>0.01&&dt<1)nano.v=0.7*nano.v+0.3*((nano.dist-d)/100/dt)}
   nano.dist=d;nano.lastValid=t;
   if(!nano.sweep){
    if(nano.st==='READY'){if(nano.v>0.04){if(++nano.down>=3){nSet('DESCENT');nEv('DESC',nano.dist)}}else nano.down=0}
    if(nano.st==='READY'||nano.st==='DESCENT'){if(nano.dist<=S.land){nEv('DEP',nano.dist);nSet('DEPLOYING');nano.sweep={from:nano.leg,to:S.open,ms:S.step,t0:t,kind:'dep'}}}
    else if(nano.st==='LEGS_DOWN'){if(nano.dist<=S.touch&&Math.abs(nano.v)<0.03){if(++nano.still>=6){nSet('LANDED');nEv('TD',nano.dist)}}else nano.still=0;if(nano.dist>S.reset)nReset()}
    else if(nano.st==='LANDED'){if(!nano.safe&&t-nano.stT>3){nano.safe=true;nEv('SAFE')}if(nano.dist>S.reset)nReset()}
   }}}
 if(t-nano.lastT>=0.1){nano.lastT=t;serPush(`$T,${Math.round(t*1000)},${nano.st},${fx(nano.dist,1)},${fx(nano.v,2)},4980,0,0,${nano.leg}`)}
 if(S.showText&&t-nano.lastTx>=0.5){nano.lastTx=t;serPush(`고도 ${nano.dist<0?'---':fx(nano.dist,1)} cm | 속도 ${fx(nano.v,2)} m/s | ${nano.st} | 다리 ${nano.leg}도 | 측정 성공 ${nano.ok} / 실패 ${nano.fail}`);nano.ok=nano.fail=0}
}
function nReset(){nEv('RESET',nano.dist);nano.sweep={from:nano.leg,to:S.close,ms:2,t0:sim.t,kind:'reset'}}
let lastSimT=performance.now();
function simStep(now){let dt=Math.min(0.05,(now-lastSimT)/1000);lastSimT=now;
 while(dt>0){const h=Math.min(dt,0.01);dt-=h;sim.t+=h;
  let cmd=sim.down?parseFloat($('simV').value):sim.up?-0.25:0,mx=sim.mx,my=sim.my;
  if(sim.auto&&running)({cmd,mx,my}=autopilot());
  sim.vz+=(cmd-sim.vz)*Math.min(1,h*5);
  const legOpen=Math.abs(nano.leg-S.open)<3,gH=legOpen?0.08:0.045;
  sim.h-=sim.vz*h;
  if(sim.h<=gH){if(!sim.contact){sim.contact=true;sim.touchV=sim.vz;sim.touchLegs=legOpen;evlog(`바닥 닿음 — ${fx(sim.vz,2)} m/s${legOpen?'':' · 다리가 다 안 펴짐!'}`)}sim.h=gH;sim.vz=Math.min(0,sim.vz)}
  else if(sim.h>gH+0.01)sim.contact=false;
  if(sim.h>3)sim.h=3;
  if(!sim.contact){sim.x+=mx*0.12*h;sim.y+=my*0.12*h}
  nanoTick()}
}
function simFrame(){const sw=sim.wind?0.05:0.012,ox=sw*Math.sin(sim.t*1.7)+sw*0.4*Math.sin(sim.t*4.1),oy=sw*0.7*Math.cos(sim.t*1.3);
 const hf=Math.tan(S.fov/2*DEG),vw=2*sim.h*hf,vh=vw*H/W,cx=sim.x+(sim.contact?0:ox),cy=sim.y+(sim.contact?0:oy);
 sctx.fillStyle='#000';sctx.fillRect(0,0,W,H);
 sctx.drawImage(tex,(cx-vw/2+WM/2)*PXM,(cy-vh/2+WM/2)*PXM,vw*PXM,vh*PXM,0,0,W,H);
 tel={st:nano.st,d:nano.dist,v:nano.v,leg:nano.leg,age:0,rec:running?1:0};
 return simCv}
function drawLegsOverlay(){const f=(tel.leg-S.close)/((S.open-S.close)||1);if(!(f>0.25))return;const L=70*Math.min(1,f);ctx.save();ctx.fillStyle='rgba(60,66,80,.9)';ctx.strokeStyle='#9fb0d0';ctx.lineWidth=2;
 [[0,0,1,1],[W,0,-1,1],[0,H,1,-1],[W,H,-1,-1]].forEach(([x,y,sx,sy])=>{ctx.beginPath();ctx.moveTo(x,y);ctx.lineTo(x+sx*L,y+sy*L*0.35);ctx.lineTo(x+sx*L*0.35,y+sy*L);ctx.closePath();ctx.fill();ctx.stroke()});ctx.restore()}
// 입력
const hold=(el,on,off)=>{el.addEventListener('pointerdown',e=>{e.preventDefault();on();el.setPointerCapture&&el.setPointerCapture(e.pointerId)});['pointerup','pointercancel','pointerleave'].forEach(t=>el.addEventListener(t,off))};
hold($('bDown'),()=>{sim.down=true},()=>{sim.down=false});hold($('bUp'),()=>{sim.up=true},()=>{sim.up=false});
document.querySelectorAll('[data-mv]').forEach(b=>{const [x,y]=b.dataset.mv.split(',').map(Number);hold(b,()=>{sim.mx=x;sim.my=y},()=>{sim.mx=0;sim.my=0})});
$('simV').oninput=e=>$('simVv').textContent=(+e.target.value).toFixed(2);
$('bAuto').onclick=()=>{sim.auto=!sim.auto;$('bAuto').classList.toggle('on',sim.auto);evlog(sim.auto?'자동조종 켬 — 컴퓨터가 G 와 C 를 직접 따라 해요':'자동조종 끔')};
$('bWind').onclick=()=>{sim.wind=!sim.wind;$('bWind').classList.toggle('on',sim.wind)};
$('bNew').onclick=()=>{buildWorld();mReset()};
const KEYS={ArrowLeft:[-1,0],ArrowRight:[1,0],ArrowUp:[0,-1],ArrowDown:[0,1]};
document.addEventListener('keydown',e=>{if(e.target.tagName==='INPUT'||e.target.tagName==='SELECT'||src!=='sim')return;
 if(KEYS[e.key]){[sim.mx,sim.my]=KEYS[e.key];e.preventDefault()}else if(e.key==='s'||e.key==='S'){sim.down=true}else if(e.key==='w'||e.key==='W'){sim.up=true}});
document.addEventListener('keyup',e=>{if(KEYS[e.key]){sim.mx=0;sim.my=0}else if(/^[sS]$/.test(e.key))sim.down=false;else if(/^[wW]$/.test(e.key))sim.up=false});

// ═════════ 실제 착륙선 연결 ═════════
const img=new Image();let serSince=0;
function setSrc(v){src=v;$('src').value=v;$('simCtl').hidden=v!=='sim';$('liveCtl').hidden=v!=='live';$('ip').hidden=v!=='live'}
$('src').onchange=e=>{setSrc(e.target.value);running=false;img.removeAttribute('src');mReset()};
$('go').onclick=()=>{
 if(src==='live'){
  if(location.protocol==='https:')$('note').textContent='https 화면에서는 카메라 연결이 막혀요 → 카메라 Wi-Fi 접속 후 http://192.168.4.1 로 여세요.';
  img.crossOrigin='anonymous';img.onerror=()=>{$('note').textContent='카메라 영상에 연결할 수 없어요 — 카메라 Wi-Fi 에 접속했는지 확인'};img.onload=()=>{$('note').textContent=''};
  img.src=`http://${$('ip').value.trim()}:81/stream?t=${Date.now()}`;serSince=0;evlog('실제 착륙선 연결 시도');
 } else {if(!running)evlog('시뮬레이션 시작 — 「줄 내리기」 버튼을 누르고 있으면 내려가요')}
 running=true};
document.querySelectorAll('[data-cmd]').forEach(b=>b.onclick=()=>fetch(`http://${$('ip').value.trim()}/${b.dataset.cmd}`).then(r=>r.text()).then(t=>evlog('카메라: '+t)).catch(()=>evlog('명령 실패')));
setInterval(()=>{if(src!=='live'||!running)return;const ip=$('ip').value.trim();
 fetch(`http://${ip}/status`,{cache:'no-store'}).then(r=>r.json()).then(j=>{tel={st:j.state,d:j.dist,v:j.v,leg:j.leg!=null?j.leg:-1,age:j.link_age_ms,rec:j.rec,flight:j.flight}}).catch(()=>{tel.age=Infinity})},300);
setInterval(()=>{if(src!=='live'||!running)return;
 fetch(`http://${$('ip').value.trim()}/serial?since=${serSince}`,{cache:'no-store'}).then(r=>r.text()).then(t=>{t.split('\n').forEach(l=>{const i=l.indexOf('\t');if(i<1)return;const n=+l.slice(0,i);if(n>serSince){serSince=n;serPush(l.slice(i+1))}})}).catch(()=>{})},500);

// ═════════ 영상 분석 : 착륙 패드 + 위험 지형 ═════════
const cv=$('view'),ctx=cv.getContext('2d'),ac=document.createElement('canvas');ac.width=AW;ac.height=AH;const actx=ac.getContext('2d',{willReadFrequently:true});
const mask=new Uint8Array(AW*AH),lab=new Int32Array(AW*AH),stk=new Int32Array(AW*AH),L=new Float32Array(AW*AH),hz=new Uint8Array(AW*AH),II=new Float32Array((AW+1)*(AH+1));
let track=null;
function rgb2hsv(r,g,b){const mx=Math.max(r,g,b),mn=Math.min(r,g,b),d=mx-mn;let h=0;if(d){if(mx===r)h=((g-b)/d)%6;else if(mx===g)h=(b-r)/d+2;else h=(r-g)/d+4;h*=60;if(h<0)h+=360}return [h,mx?d/mx*100:0,mx/2.55]}
function analyze(hCm){
 const D=actx.getImageData(0,0,AW,AH).data,pd=PADS[S.pad][2];
 for(let i=0,p=0;i<AW*AH;i++,p+=4){const r=D[p],g=D[p+1],b=D[p+2];L[i]=0.3*r+0.59*g+0.11*b;const [h,s,v]=rgb2hsv(r,g,b);
  mask[i]=pd.mode==='color'?(Math.abs(((h-pd.hue+540)%360)-180)<=22&&s>=40&&v>=30):(v>=88&&s<18)}
 // 가장 그럴듯한 패드 덩어리
 lab.fill(0);let best=null,nl=0;const pref=track?[track.x/W*AW,track.y/H*AH]:null;
 for(let i=0;i<AW*AH;i++){if(!mask[i]||lab[i])continue;nl++;let sp=0,n=0,sx=0,sy=0,x0=AW,x1=0,y0=AH,y1=0;stk[sp++]=i;lab[i]=nl;
  while(sp){const k=stk[--sp],x=k%AW,y=(k/AW)|0;n++;sx+=x;sy+=y;if(x<x0)x0=x;if(x>x1)x1=x;if(y<y0)y0=y;if(y>y1)y1=y;
   for(const q of [x>0?k-1:-1,x<AW-1?k+1:-1,y>0?k-AW:-1,y<AH-1?k+AW:-1])if(q>=0&&mask[q]&&!lab[q]){lab[q]=nl;stk[sp++]=q}}
  if(n<8)continue;const cx=sx/n,cy=sy/n,fill=n/((x1-x0+1)*(y1-y0+1));let sc=n*(0.4+fill);if(pref)sc/=1+Math.hypot(cx-pref[0],cy-pref[1])/AW*5;
  if(!best||sc>best.sc)best={sc,n,cx,cy,x0,x1,y0,y1,label:nl}}
 let pad=null;
 if(best){const k=W/AW;pad={x:(best.cx+.5)*k,y:(best.cy+.5)*k,bx:best.x0*k,by:best.y0*k,bw:(best.x1-best.x0+1)*k,bh:(best.y1-best.y0+1)*k,d:2*Math.sqrt(best.n/Math.PI)*k,
  edge:best.x0<=1||best.y0<=1||best.x1>=AW-2||best.y1>=AH-2};
  if(!track)track={x:pad.x,y:pad.y};else{track.x=0.5*track.x+0.5*pad.x;track.y=0.5*track.y+0.5*pad.y}pad.x=track.x;pad.y=track.y}else track=null;
 // 위험 지형 : 주변보다 많이 어둡거나(돌·그림자) 밝기가 급하게 바뀌는 곳(돌 가장자리·구덩이 테두리)
 let m=0,m2=0,c=0;for(let i=0;i<AW*AH;i++){if(best&&lab[i]===best.label)continue;m+=L[i];m2+=L[i]*L[i];c++}
 m/=c||1;const sd=Math.sqrt(Math.max(1,m2/(c||1)-m*m)),k1=1.75-S.sens*0.17,k2=78-S.sens*9;
 const px0=best?best.x0-2:-9,px1=best?best.x1+2:-9,py0=best?best.y0-2:-9,py1=best?best.y1+2:-9;
 for(let y=0;y<AH;y++)for(let x=0;x<AW;x++){const i=y*AW+x;let v=0;
  if(!(x>=px0&&x<=px1&&y>=py0&&y<=py1)&&x>0&&y>0&&x<AW-1&&y<AH-1){const e=Math.abs(L[i+1]-L[i-1])+Math.abs(L[i+AW]-L[i-AW]);v=(L[i]<m-k1*sd||e>k2)?1:0}hz[i]=v}
 for(let y=0;y<AH;y++){let rs=0;for(let x=0;x<AW;x++){rs+=hz[y*AW+x];II[(y+1)*(AW+1)+x+1]=II[y*(AW+1)+x+1]+rs}}
 const frac=(x,y,s)=>{x=clamp(Math.round(x),0,AW-s);y=clamp(Math.round(y),0,AH-s);return (II[(y+s)*(AW+1)+x+s]-II[y*(AW+1)+x+s]-II[(y+s)*(AW+1)+x]+II[y*(AW+1)+x])/(s*s)};
 const cells=[];for(let gy=0;gy<6;gy++)for(let gx=0;gx<8;gx++)cells.push(frac(gx*20,gy*20,20));
 let fp=null,center=null,safe=null;
 if(hCm>0){const hf=Math.tan(S.fov/2*DEG);fp=Math.round(S.span/100/(2*hCm/100*hf)*AW);
  if(fp>=4&&fp<Math.min(AW,AH)-2){center=frac(AW/2-fp/2,AH/2-fp/2,fp);let bs=null;
   for(let y=0;y+fp<=AH;y+=3)for(let x=0;x+fp<=AW;x+=3){const f=frac(x,y,fp),dc=Math.hypot(x+fp/2-AW/2,y+fp/2-AH/2)/AW,sc=(f<0.05?0:f*3)+dc*0.6;if(!bs||sc<bs.sc)bs={sc,f,x:(x+fp/2)*W/AW,y:(y+fp/2)*H/AH}}
   safe=bs}else fp=null}
 return {pad,cells,fp:fp?fp*W/AW:null,center,safe};
}

// ═════════ GNC 계산 ═════════
const vLimit=hCm=>hCm>100?0.30:hCm>30?0.20:0.10;
let A={pad:null,cells:[],fp:null,center:null,safe:null},G={},lastH=NaN;
const DIRS=[['앞','뒤','오른쪽','왼쪽'],['오른쪽','왼쪽','뒤','앞'],['뒤','앞','왼쪽','오른쪽'],['왼쪽','오른쪽','앞','뒤']];
function words(u,v){const d=DIRS[{0:0,90:1,180:2,270:3}[S.rot]||0],p=[];
 const ro=w=>w+(w==='뒤'?'로':'으로');
 if(Math.abs(u)>=1)p.push(`${ro(u>0?d[2]:d[3])} ${fx(Math.abs(u),0)} cm`);if(Math.abs(v)>=1)p.push(`${ro(v>0?d[0]:d[1])} ${fx(Math.abs(v),0)} cm`);return p.join(', ')}
function gnc(){
 const hf=Math.tan(S.fov/2*DEG),vf=hf*H/W;
 let h=tel.d>0?tel.d:NaN,hSrc='초음파';
 if(!(h>0)&&A.pad&&!A.pad.edge){h=(S.padCm/100)/(A.pad.d/W*2*hf)*100;hSrc='영상(패드 크기)'}
 if(!(h>0)){h=lastH;hSrc='마지막 값'}else lastH=h;
 const g={h,hSrc,v:tel.v,vmax:vLimit(h)};
 const mis=MIS[S.mission];
 let goal=null,gType='';
 if(mis.goal==='safe'&&A.safe){goal=A.safe;gType='안전한 자리'}
 else if(mis.goal==='pad'&&A.pad){goal=A.pad;gType='착륙 패드'}
 else if(mis.goal==='pad'&&!A.pad&&A.safe&&mis.haz){goal=null}
 g.gType=gType;
 if(goal&&h>0){const dx=goal.x-W/2,dy=goal.y-H/2;
  g.u=h*Math.tan(Math.atan(dx/(W/2)*hf));g.vv=-h*Math.tan(Math.atan(dy/(H/2)*vf));g.err=Math.hypot(g.u,g.vv);g.ang=Math.atan2(dy,dx);g.ok=g.err<=S.tol;g.has=true}
 else g.has=false;
 g.haz=A.center;return g}

// ═════════ 미션 ═════════
const MIS={
 m1:{n:'미션 1 · 사뿐히 착륙',goal:null,haz:false,hover:false,prec:false,brief:'높이마다 정해진 속도보다 천천히 내려와서, 다리를 먼저 펴고, 아주 살짝(0.15 m/s 이하) 착지하세요. 사다리의 초록 구간 안에 머무르면 돼요.'},
 m2:{n:'미션 2 · 정밀 착륙',goal:'pad',haz:false,hover:false,prec:true,brief:'착륙 패드 한가운데에 내리세요! 화살표가 가리키는 쪽으로 줄을 옮기면서 내려요. 허용 반경 안에 들어오면 화살표가 초록색이 돼요. (아폴로 12호는 2년 전에 내린 서베이어 탐사선 옆 180 m 에 정확히 내렸어요.)'},
 m3:{n:'미션 3 · 위험 지형 피하기',goal:'safe',haz:true,hover:true,prec:false,brief:'바닥에 돌(검은 물체)을 흩어 두세요. 100 cm 근처에서 2초 멈춰 카메라가 위험지도를 만들게 한 뒤, 초록 네모(안전한 자리)로 옮겨 내리세요. (창어 3호는 100 m 위에서 멈춰 돌을 피할 자리를 골랐어요.)'},
 m4:{n:'미션 4 · 아폴로 종합 미션',goal:'pad',haz:true,hover:true,prec:true,brief:'모든 단계를 해내세요: 접근 → 100 cm 위험 탐지(2초 멈춤) → 다리 전개 → 최종 강하 → 패드 위 접지. 아폴로 11호 암스트롱은 돌밭을 피해 손으로 조종해 내렸어요.'}};
$('mis').innerHTML=Object.entries(MIS).map(([k,m])=>`<option value="${k}"${S.mission===k?' selected':''}>${m.n}</option>`).join('');
$('mis').onchange=e=>{S.mission=e.target.value;save();mReset()};
let M={};
function mReset(){M={active:false,t0:0,samp:0,okS:0,hoverT:0,hoverDone:false,hoverSafe:null,legsAlt:null,late:false,tdV:null,lastErr:null,lastHaz:null,vHist:[],result:null,prevSt:''};renderMission()}
$('mStart').onclick=()=>{if(!running)$('go').click();mReset();M.active=true;M.t0=performance.now();evlog('미션 시작 : '+MIS[S.mission].n);
 if(src==='live')fetch(`http://${$('ip').value.trim()}/rec?on=1`).catch(()=>{})};
$('mStop').onclick=()=>{if(M.active)evlog('미션 중단');M.active=false;renderMission()};
function mTick(g,dt){
 if(tel.st!==lastSt){if(lastSt&&lastSt!=='—')evlog(`착륙선 ${KS[lastSt]||lastSt} → ${KS[tel.st]||tel.st}`);
  if(tel.st==='DESCENT'&&!M.active&&running&&!M.result){M.active=true;M.t0=performance.now();evlog('하강 감지 — 미션 자동 시작')}
  if(M.active&&tel.st==='LEGS_DOWN'&&M.legsAlt==null)M.legsAlt=g.h;
  lastSt=tel.st}
 if(!M.active)return;const mis=MIS[S.mission],h=g.h;
 M.vHist.push(tel.v);if(M.vHist.length>8)M.vHist.shift();
 if(h>0&&h>S.touch+3&&/DESCENT|DEPLOYING|LEGS_DOWN|READY/.test(tel.st)&&h<220){M.samp++;if(tel.v<=g.vmax+0.02)M.okS++}
 if(mis.hover&&!M.hoverDone){if(h>=70&&h<=130&&Math.abs(tel.v)<0.03){M.hoverT+=dt;if(M.hoverT>=2){M.hoverDone=true;M.hoverSafe=A.safe?A.safe.f:null;evlog('위험 탐지 완료 — 착지점 확인!')}}else if(!(h>=70&&h<=130))M.hoverT=0}
 if(h>0&&h<=S.touch+1&&/READY|DESCENT|DEPLOYING/.test(tel.st)&&!M.late){M.late=true;evlog('경고: 다리가 다 펴지기 전에 바닥 가까이!')}
 if(h>0&&h<=S.touch+4&&M.tdV==null)M.tdV=Math.max(...M.vHist);
 if(h>=20){if(g.has&&mis.prec&&A.pad&&!A.pad.edge)M.lastErr=g.err;if(A.center!=null)M.lastHaz=A.center}
 if(tel.st==='LANDED'){M.active=false;finish()}
}
const star=n=>'★'.repeat(n)+'☆'.repeat(3-n);
function items(live){const mis=MIS[S.mission],it=[];const r=M.samp?M.okS/M.samp:NaN;
 it.push(['속도 지키기 (사다리 초록 구간)',Number.isFinite(r)?`${fx(r*100,0)} %`:'—',r>=0.8?3:r>=0.6?2:r>=0.4?1:0,Number.isFinite(r)]);
 if(mis.hover)it.push(['100 cm 에서 2초 멈춰 위험 탐지',M.hoverDone?'완료':`${fx(M.hoverT,1)} s`,M.hoverDone?3:0,M.hoverDone||!live]);
 it.push(['접지 전에 다리 펴기',M.late?'늦음!':M.legsAlt!=null?`${fx(M.legsAlt,0)} cm 에서 잠금`:'—',M.late?0:M.legsAlt!=null?(M.legsAlt>=S.touch+5?3:1):0,M.late||M.legsAlt!=null]);
 if(mis.prec)it.push(['패드 중심 맞추기',M.lastErr!=null?`${fx(M.lastErr,0)} cm`:'—',M.lastErr==null?0:M.lastErr<=S.tol?3:M.lastErr<=2*S.tol?2:M.lastErr<=3*S.tol?1:0,M.lastErr!=null&&!live]);
 if(mis.haz)it.push(['돌·구덩이 없는 곳에 착지',M.lastHaz!=null?`위험 ${fx(M.lastHaz*100,0)} %`:'—',M.lastHaz==null?0:M.lastHaz<0.06?3:M.lastHaz<0.15?2:M.lastHaz<0.3?1:0,M.lastHaz!=null&&!live]);
 it.push(['사뿐한 접지 (0.15 m/s 이하)',M.tdV!=null?`${fx(M.tdV,2)} m/s`:'—',M.tdV==null?0:M.tdV<=0.10?3:M.tdV<=0.15?2:M.tdV<=0.25?1:0,M.tdV!=null&&!live]);
 return it}
function finish(){const it=items(false),sum=it.reduce((a,x)=>a+x[2],0),ok=it.every(x=>x[2]>0);
 const sec=(performance.now()-M.t0)/1000;
 M.result={ok,sum,max:it.length*3,sec,it};evlog(ok?`착지 성공! ★ ${sum}/${it.length*3}`:'착지 — 다시 도전해 보세요');renderMission()}
const KS={READY:'대기',DESCENT:'하강 중',DEPLOYING:'다리 펴는 중',LEGS_DOWN:'다리 폄',LANDED:'착지!'};
function renderMission(){const mis=MIS[S.mission];$('mBrief').textContent=mis.brief;
 const it=items(!M.result);
 $('mChk').innerHTML=it.map(([n,v,s,done])=>`<li><span class="ic ${done?(s>0?'ok':'bad'):M.active?'now':''}">${done?(s>0?'✓':'✗'):'·'}</span><span>${n}<br><span class="small num">${v}</span></span><span class="stars">${done?star(s):''}</span></li>`).join('');
 const r=M.result;
 $('mRep').innerHTML=r?`<div class="report"><h4 class="${r.ok?'ok':'warn'}">${r.ok?'🌕 착륙 성공!':'착지했지만 아쉬워요'} <span class="stars">★ ${r.sum}/${r.max}</span></h4>
  <div class="small">${MIS[S.mission].n} · 비행 시간 ${fx(r.sec,1)} 초</div><button style="margin-top:6px" id="repCopy">보고서 복사</button></div>`:'';
 const rc=$('repCopy');if(rc)rc.onclick=()=>{const t=`[SRC LANDER PROJECT 미션 보고서]\n${MIS[S.mission].n} · ${new Date().toLocaleString()}\n결과: ${r.ok?'성공':'재도전'} ★${r.sum}/${r.max} · 비행 ${fx(r.sec,1)} s\n`+r.it.map(x=>`- ${x[0]}: ${x[1]} ${star(x[2])}`).join('\n');navigator.clipboard&&navigator.clipboard.writeText(t).then(()=>evlog('보고서 복사됨'),()=>{})}}

// ═════════ 자동조종 (G 를 C 로 바꾸는 컴퓨터) ═════════
function autopilot(){const g=G,mis=MIS[S.mission],h=g.h>0?g.h:sim.h*100;let cmd=Math.min(parseFloat($('simV').value),vLimit(h)*0.8),mx=0,my=0;
 if(mis.hover&&!M.hoverDone&&h<=115&&h>=75)cmd=0;
 if(g.has&&h>15){const k=0.06;mx=clamp(g.u*k,-1,1);my=clamp(-g.vv*k,-1,1);if(g.err>S.tol*1.5&&h<60)cmd=Math.min(cmd,0.02)}
 if(tel.st==='DEPLOYING')cmd=Math.min(cmd,0.04);
 if(tel.st==='LANDED')cmd=0;
 return {cmd,mx,my}}

// ═════════ 그리기 ═════════
function hud(){const c=ctx;c.save();
 if($('ovHaz').checked&&A.cells.length){A.cells.forEach((f,i)=>{if(f<0.08)return;const gx=i%8,gy=(i/8)|0;c.fillStyle=`rgba(255,60,60,${Math.min(0.45,f*1.3)})`;c.fillRect(gx*80,gy*80,80,80)})}
 const fpS=A.fp;
 if($('ovFp').checked&&fpS){c.lineWidth=2;c.setLineDash([6,5]);c.strokeStyle=A.center<0.06?'#fff':'#ff8a8a';c.strokeRect(W/2-fpS/2,H/2-fpS/2,fpS,fpS);c.setLineDash([]);
  if(A.safe&&MIS[S.mission].haz){c.strokeStyle='#3ad07f';c.lineWidth=3;c.strokeRect(A.safe.x-fpS/2,A.safe.y-fpS/2,fpS,fpS)}}
 if(A.pad){c.strokeStyle='#ff4fd8';c.lineWidth=2;c.strokeRect(A.pad.bx,A.pad.by,A.pad.bw,A.pad.bh)}
 // 십자선 + 허용원
 c.strokeStyle='rgba(255,255,255,.8)';c.lineWidth=2;c.beginPath();c.moveTo(W/2-24,H/2);c.lineTo(W/2-7,H/2);c.moveTo(W/2+7,H/2);c.lineTo(W/2+24,H/2);c.moveTo(W/2,H/2-24);c.lineTo(W/2,H/2-7);c.moveTo(W/2,H/2+7);c.lineTo(W/2,H/2+24);c.stroke();
 if(G.h>0&&MIS[S.mission].prec){const r=Math.tan(Math.atan(S.tol/G.h))/Math.tan(S.fov/2*DEG)*W/2;c.setLineDash([5,5]);c.strokeStyle=G.ok?'#3ad07f':'#f2b23d';c.beginPath();c.arc(W/2,H/2,clamp(r,3,W),0,7);c.stroke();c.setLineDash([])}
 if(G.has){const tgt=MIS[S.mission].goal==='safe'?A.safe:A.pad;if(tgt){c.strokeStyle=G.ok?'#3ad07f':'#f2b23d';c.lineWidth=4;c.beginPath();c.moveTo(W/2,H/2);c.lineTo(tgt.x,tgt.y);c.stroke()}}
 // 글자
 c.font='700 22px system-ui,"Malgun Gothic",sans-serif';const tx=(t,x,y,col)=>{const w=c.measureText(t).width,fh=parseInt(c.font.match(/(\d+)px/)[1]);c.fillStyle='rgba(0,0,0,.6)';c.fillRect(x-5,y-fh,w+10,fh+8);c.fillStyle=col||'#fff';c.fillText(t,x,y)};
 tx(`고도 ${fx(G.h,0)} cm   속도 ${fx(tel.v,2)} m/s`,10,30);
 tx(KS[tel.st]||tel.st||'—',10,64,tel.st==='LANDED'?'#3ad07f':'#ffd36b');
 if(tel.st==='LANDED'||(G.h>0&&G.h<=S.touch&&tel.st==='LEGS_DOWN')){c.font='900 40px system-ui,"Malgun Gothic",sans-serif';tx('CONTACT LIGHT',W/2-150,H-28,'#3ad07f')}
 if(!A.pad&&MIS[S.mission].goal==='pad'){c.font='600 20px system-ui,"Malgun Gothic",sans-serif';tx('패드가 안 보여요',W-180,30,'#ff8a8a')}
 c.restore()}
function drawLadder(){const s=$('ladder'),w=s.clientWidth,h=s.clientHeight;if(!w)return;
 const top=Math.max(220,Math.ceil((G.h>220?G.h:0)/20)*20),pt=14,pb=14,ih=h-pt-pb,Y=v=>pt+ih*(1-v/top),x0=34,x1=w-6;
 let g='';
 [[top,100,'#183424','≤0.30'],[100,30,'#2a3418','≤0.20'],[30,0,'#3a2a14','≤0.10']].forEach(([a,b,col,t])=>{g+=`<rect x="${x0}" y="${Y(a)}" width="${x1-x0}" height="${Y(b)-Y(a)}" fill="${col}"/><text x="${x1-3}" y="${Y(a)+11}" text-anchor="end" font-size="10" fill="#9fabc2">${t} m/s</text>`});
 if(MIS[S.mission].hover)g+=`<rect x="${x0}" y="${Y(130)}" width="${x1-x0}" height="${Y(70)-Y(130)}" fill="none" stroke="#5b82ff" stroke-dasharray="4 3"/><text x="${x0+3}" y="${Y(130)+11}" font-size="10" fill="#8fb4ff">멈춤 2초</text>`;
 for(let v=0;v<=top;v+=top>300?100:50)g+=`<text x="${x0-4}" y="${Y(v)+4}" text-anchor="end" font-size="10" fill="#9fabc2">${v}</text>`;
 const gate=(v,col,t)=>{g+=`<line x1="${x0}" x2="${x1}" y1="${Y(v)}" y2="${Y(v)}" stroke="${col}" stroke-width="2"/><text x="${x0+3}" y="${Y(v)-3}" font-size="10" font-weight="700" fill="${col}">${t}</text>`};
 gate(150,'#9fabc2','접근');gate(S.land,'#d9a93a',`다리 ${S.land}`);gate(S.touch,'#3ad07f','접지');
 if(G.h>0){const y=Y(Math.min(G.h,top)),bad=tel.v>G.vmax+0.02;g+=`<polygon points="${x0-30},${y-7} ${x0-14},${y} ${x0-30},${y+7}" fill="${bad?'#ff5d5d':'#d9a93a'}"/><line x1="${x0}" x2="${x1}" y1="${y}" y2="${y}" stroke="${bad?'#ff5d5d':'#fff'}" stroke-width="2"/>`}
 g+=`<text x="4" y="11" font-size="10" fill="#9fabc2">cm</text>`;s.innerHTML=g}
const ladRO=new ResizeObserver(drawLadder);ladRO.observe($('ladFig'));
function panels(){const g=G,h=g.h;
 $('nH').textContent=h>0?fx(h,0)+' cm':'—';$('nV').textContent=fx(tel.v,2);
 const over=tel.v>g.vmax+0.02;$('nV').className='big num '+(over?'bad':tel.v>g.vmax*0.8?'warn':'ok');
 $('nVbar').style.width=clamp(tel.v/(g.vmax*1.5)*100,0,100)+'%';$('nVbar').style.background=over?'var(--bad)':'var(--ok)';
 $('nS').textContent=KS[tel.st]||tel.st||'—';$('nS').className='big '+(tel.st==='LANDED'?'ok':'');
 $('nInfo').textContent=`허용 속도 ${fx(g.vmax,2)} m/s · 고도 출처 ${g.hSrc} · 다리 ${tel.leg>=0?tel.leg+'°':'—'}`;
 // G
 const ar=$('gArrow');
 if(g.has){const col=g.ok?'#3ad07f':'#f2b23d',L=g.ok?0:clamp(10+g.err*0.8,14,32);
  ar.innerHTML=g.ok?`<circle r="26" fill="none" stroke="${col}" stroke-width="5"/><path d="M-12 0 L-3 10 L14 -10" fill="none" stroke="${col}" stroke-width="6" stroke-linecap="round"/>`:`<g transform="rotate(${g.ang/DEG})"><line x1="-${L}" y1="0" x2="${L-6}" y2="0" stroke="${col}" stroke-width="8" stroke-linecap="round"/><polygon points="${L+6},0 ${L-12},-13 ${L-12},13" fill="${col}"/></g>`;
  $('gSay').innerHTML=g.ok?`<span class="ok">${g.gType} 정렬 ✓</span>`:`<span class="warn">${esc(words(g.u,g.vv))}</span>`;
  $('gInfo').textContent=`${g.gType}까지 ${fx(g.err,0)} cm (허용 ${S.tol} cm)`+(g.haz!=null?` · 발자국 아래 위험 ${fx(g.haz*100,0)} %`:'');
 } else {ar.innerHTML=`<circle r="26" fill="none" stroke="#4b5876" stroke-width="4" stroke-dasharray="6 6"/>`;const mis=MIS[S.mission];
  $('gSay').textContent=mis.goal?(mis.goal==='pad'?'패드를 찾는 중…':'위험지도를 만드는 중…'):'목표 위치 없음 (미션 1)';
  $('gInfo').textContent=g.haz!=null?`발자국 아래 위험 ${fx(g.haz*100,0)} %`:'카메라가 바닥을 보면 계산해요'}
 // C
 let say='',info='',cls='';const mis=MIS[S.mission];
 if(tel.st==='LANDED'){say='착지! 줄을 느슨하게 두세요';cls='ok';info='다시 하려면 착륙선을 50 cm 이상 들어 올리면 다리가 접혀요'}
 else if(!(h>0)){say='착륙선을 들어 올려 준비';info='초음파 범위 밖이거나 연결 대기 중'}
 else if(tel.v>g.vmax+0.02){say=`천천히! ${fx(tel.v,2)} → ${fx(g.vmax,2)} m/s 이하`;cls='bad'}
 else if(mis.hover&&M.active&&!M.hoverDone&&h<=135&&h>=65){say=`멈춰요! 위험 탐지 중 ${fx(Math.max(0,2-M.hoverT),1)} s`;cls='warn'}
 else if(tel.st==='DEPLOYING'){say='다리 펴는 중 — 아주 천천히';cls='warn'}
 else if(g.has&&!g.ok&&h>20){say=`줄을 ${words(g.u,g.vv)} 옮겨요`;cls='warn';info='옮긴 다음 계속 내려요'}
 else if(tel.st==='READY'&&Math.abs(tel.v)<0.03){say='천천히 내리기 시작';info=`이 높이 허용 ${fx(g.vmax,2)} m/s`}
 else {say='좋아요, 그대로 내려요';cls='ok';info=`허용 ${fx(g.vmax,2)} m/s`}
 $('cSay').textContent=say;$('cSay').className='say '+cls;$('cInfo').textContent=info;
 // 상단
 const pl=$('pLink');if(src==='live'){const ok=tel.age<1000;pl.textContent=ok?`링크 ${fx(tel.age,0)} ms`:'링크 끊김';pl.className='pill '+(ok?'ok':'bad')}else{pl.textContent=sim.auto?'시뮬레이션 · 자동조종':'시뮬레이션';pl.className='pill'}
 $('pRec').textContent=tel.rec?'REC ●':'REC ○';$('pRec').className='pill '+(tel.rec?'bad':'');
 const sec=M.active?(performance.now()-M.t0)/1000:M.result?M.result.sec:0;$('pClock').textContent=`T+ ${String(Math.floor(sec/60)).padStart(2,'0')}:${String(Math.floor(sec%60)).padStart(2,'0')}`;
}

// ═════════ 메인 루프 ═════════
let lastAn=0,lastPanel=0;
function frame(now){requestAnimationFrame(frame);
 if(src==='sim')simStep(now);
 let srcEl=null;
 if(src==='sim')srcEl=simFrame();else if(running&&img.complete&&img.naturalWidth)srcEl=img;
 if(srcEl){try{ctx.drawImage(srcEl,0,0,W,H)}catch(e){}
  if(now-lastAn>100){const dt=(now-lastAn)/1000;lastAn=now;
   try{actx.drawImage(srcEl,0,0,AW,AH);A=analyze(G.h>0?G.h:tel.d)}catch(e){$('note').textContent='영상 픽셀을 읽을 수 없어요 — 카메라에서 연 관제소(http://192.168.4.1)를 쓰세요'}
   G=gnc();mTick(G,Math.min(dt,0.3))}
  if(src==='sim')drawLegsOverlay();hud()}
 else{ctx.fillStyle='#000';ctx.fillRect(0,0,W,H);ctx.fillStyle='#9fabc2';ctx.font='600 18px system-ui,"Malgun Gothic",sans-serif';ctx.textAlign='center';ctx.fillText('「연결 / 시작」을 누르세요',W/2,H/2);ctx.textAlign='left'}
 if(now-lastPanel>150){lastPanel=now;panels();drawLadder();if(M.active)renderMission()}
}
// 화면 클릭 = 패드 색 잡기
cv.addEventListener('click',e=>{const r=cv.getBoundingClientRect(),sc=Math.min(r.width/W,r.height/H),ox=(r.width-W*sc)/2,oy=(r.height-H*sc)/2;
 const x=clamp(((e.clientX-r.left-ox)/sc)/W*AW|0,1,AW-2),y=clamp(((e.clientY-r.top-oy)/sc)/H*AH|0,1,AH-2);
 const p=actx.getImageData(x-1,y-1,3,3).data;let R=0,Gc=0,B=0;for(let i=0;i<p.length;i+=4){R+=p[i];Gc+=p[i+1];B+=p[i+2]}
 const [h,s,v]=rgb2hsv(R/9,Gc/9,B/9);let best='white',bd=1e9;
 if(s>30)for(const [k,pd] of Object.entries(PADS)){if(pd[2].mode!=='color')continue;const d=Math.abs(((h-pd[2].hue+540)%360)-180);if(d<bd){bd=d;best=k}}
 S.pad=best;save();track=null;const sel=$('g-pad');if(sel)sel.value=best;evlog(`착륙 패드 색 = ${PADS[best][0]} (H ${Math.round(h)}°)`);if(codeTab==='cam')showCode('cam')});

// ═════════ 시작 ═════════
buildGen();genChecks();drawTop();showCode('nano');
if(location.protocol==='http:'&&/^\d+\.\d+\.\d+\.\d+$/.test(location.hostname)){$('ip').value=location.hostname;setSrc('live');$('go').click()}else{setSrc('sim')}
buildWorld();mReset();running=src==='live'||running;
evlog(EC?'카메라에 저장된 설정으로 시작':'SRC LANDER PROJECT 관제소 준비 — 「연결 / 시작」 후 「줄 내리기」를 눌러 보세요');
requestAnimationFrame(frame);
}
</script></div></body></html>
)ELEDA_GCS";

static esp_err_t gcs_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
  return httpd_resp_send(req, GCS_HTML, HTTPD_RESP_USE_STRLEN);
}

void startServers() {
  httpd_config_t c = HTTPD_DEFAULT_CONFIG();
  c.server_port = 80; c.ctrl_port = 32768; c.max_uri_handlers = 12; c.stack_size = 6144; c.lru_purge_enable = true;
  httpd_uri_t u[] = {
    {"/", HTTP_GET, gcs_handler, NULL}, {"/basic", HTTP_GET, basic_handler, NULL},
    {"/status", HTTP_GET, status_handler, NULL}, {"/serial", HTTP_GET, serial_handler, NULL},
    {"/rec", HTTP_GET, rec_handler, NULL}, {"/files", HTTP_GET, files_handler, NULL},
    {"/dl", HTTP_GET, dl_handler, NULL}, {"/preset", HTTP_GET, preset_handler, NULL}};
  if (httpd_start(&webSrv, &c) == ESP_OK)
    for (auto &x : u) httpd_register_uri_handler(webSrv, &x);
  c.server_port = 81; c.ctrl_port = 32769;
  httpd_uri_t us = {"/stream", HTTP_GET, stream_handler, NULL};
  if (httpd_start(&strmSrv, &c) == ESP_OK) httpd_register_uri_handler(strmSrv, &us);
}

// ══════════════════════════════════════════════════════════
bool initSD() {
  for (int i = 0; i < 3; i++) {
    if (SD_MMC.begin("/sdcard", true)) {          // true = 1-bit 모드
      if (SD_MMC.cardType() != CARD_NONE) return true;
      SD_MMC.end();
    }
    delay(400);
  }
  return false;
}

void setup() {
  Serial.setRxBufferSize(1024);                   // begin() 보다 먼저
  Serial.begin(115200);                           // RX = GPIO3 ← 나노, TX = GPIO1 → 디버그
  pinMode(STATUS_LED, OUTPUT); digitalWrite(STATUS_LED, HIGH);

  camera_config_t cfg = {};
  cfg.ledc_channel = LEDC_CHANNEL_0; cfg.ledc_timer = LEDC_TIMER_0;
  cfg.pin_d0 = Y2_GPIO_NUM; cfg.pin_d1 = Y3_GPIO_NUM; cfg.pin_d2 = Y4_GPIO_NUM; cfg.pin_d3 = Y5_GPIO_NUM;
  cfg.pin_d4 = Y6_GPIO_NUM; cfg.pin_d5 = Y7_GPIO_NUM; cfg.pin_d6 = Y8_GPIO_NUM; cfg.pin_d7 = Y9_GPIO_NUM;
  cfg.pin_xclk = XCLK_GPIO_NUM; cfg.pin_pclk = PCLK_GPIO_NUM; cfg.pin_vsync = VSYNC_GPIO_NUM; cfg.pin_href = HREF_GPIO_NUM;
  cfg.pin_sccb_sda = SIOD_GPIO_NUM; cfg.pin_sccb_scl = SIOC_GPIO_NUM;
  cfg.pin_pwdn = PWDN_GPIO_NUM; cfg.pin_reset = RESET_GPIO_NUM;
  cfg.xclk_freq_hz = 20000000; cfg.pixel_format = PIXFORMAT_JPEG;
  cfg.frame_size = REC_SIZE; cfg.jpeg_quality = REC_QUAL; cfg.fb_count = 2;
  cfg.fb_location = CAMERA_FB_IN_PSRAM; cfg.grab_mode = CAMERA_GRAB_LATEST;
  if (esp_camera_init(&cfg) != ESP_OK) {
    Serial.println("[fail] camera");
    for (;;) { digitalWrite(STATUS_LED, !digitalRead(STATUS_LED)); delay(80); }
  }
  sensor_t *s = esp_camera_sensor_get();
  s->set_vflip(s, CAM_VFLIP); s->set_hmirror(s, CAM_HMIRROR);
  s->set_gainceiling(s, (gainceiling_t)2); s->set_lenc(s, 1);

  for (int i = 0; i < N_SLOT; i++) {
    slots[i].buf = (uint8_t *)ps_malloc(SLOT_MAX); slots[i].st = S_EMPTY;
    if (!slots[i].buf) { Serial.printf("[warn] PSRAM slot %d 부족\n", i); slots[i].st = S_PEND; }
  }
  liveBuf = (uint8_t *)ps_malloc(SLOT_MAX);
  liveMtx = xSemaphoreCreateMutex();
  frameQ = xQueueCreate(N_SLOT - 4, sizeof(int));
  telQ   = xQueueCreate(48, 112);

  delay(1500);                                    // 나노 부팅 동안 대기 후 SD 초기화
  sdOK = initSD();
  Serial.printf("SD : %s\n", sdOK ? "OK" : "없음 — 스트림만 동작");
  lampInit(); lampSet(0);

  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  WiFi.softAP(AP_SSID, AP_PASS, AP_CH, 0, 2);
  esp_wifi_set_ps(WIFI_PS_NONE);
  startServers();

  xTaskCreatePinnedToCore(captureTask, "cap", 4096, NULL, 5, NULL, 1);
  xTaskCreatePinnedToCore(writerTask,  "sd",  6144, NULL, 4, NULL, 0);
  Serial.println("SRC LANDER PROJECT CAM ready  http://192.168.4.1");
}

void loop() {
  static char buf[112]; static uint8_t n = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n') { buf[n] = 0; if (n > 2) { pushLog(buf); handleLine(buf); } n = 0; }
    else if (ch != '\r' && n < sizeof(buf) - 1) buf[n++] = ch;
  }
  bool low = LAMP_CM > 0 && tel.d > 0 && tel.d < LAMP_CM &&
             (!strcmp(tel.st, "DESCENT") || !strcmp(tel.st, "DEPLOYING") || !strcmp(tel.st, "LEGS_DOWN") || !strcmp(tel.st, "LANDED"));
  lampSet(low ? LAMP_DUTY : 0);
  digitalWrite(STATUS_LED, (millis() / (recording ? 120 : 1000)) % 2);
  delay(2);
}