#pragma once

#include <WiFi.h>
#include <HTTPClient.h>

#include "secrets.h"

const uint32_t REPORT_EVERY_MS = 1000;
const uint32_t HTTP_TIMEOUT_MS = 1500;
const uint32_t WIFI_RETRY_MS = 15000;

struct LinkSensor {
  bool present;
  bool fault;
  bool cmValid;
  float cm;
  const char* reason;
};

struct LinkSnap {
  uint8_t a;
  uint8_t b;
  bool gateOpen;
  uint8_t op;
  bool counterError;
  bool recovering;
  LinkSensor s[S_COUNT];
};

struct LinkCmd {
  uint16_t id;
  uint8_t gate;
  uint8_t action;
};

struct LinkResult {
  uint16_t id;
  bool ok;
  char reason[44];
};

const uint8_t LINK_QUEUE = 4;

portMUX_TYPE linkMux = portMUX_INITIALIZER_UNLOCKED;
LinkSnap linkSnap;
bool linkSnapReady = false;
LinkCmd linkCmds[LINK_QUEUE];
uint8_t linkCmdCount = 0;
LinkResult linkResults[LINK_QUEUE];
uint8_t linkResultCount = 0;

const char* const LINK_ID[S_COUNT] = {"ENTRY", "EXIT", "A_IN", "A_OUT", "B_IN", "B_OUT"};

void linkSnapshot() {
  LinkSnap t;

  t.a = blocks[0].count;
  t.b = blocks[1].count;
  t.gateOpen = (gate == GATE_OPEN || gate == GATE_WAIT_CROSSING);
  t.op = (uint8_t)gateOp;
  t.counterError = counterDataError;
  t.recovering = recovering;

  for (uint8_t i = 0; i < S_COUNT; i++) {
    const Sensor& s = sensors[i];
    t.s[i].present = s.present;
    t.s[i].fault = s.fault;
    t.s[i].cmValid = s.hasPrev && !s.fault;
    t.s[i].cm = s.cm;
    t.s[i].reason = s.fault ? reasonShort(s.reason) : "";
  }

  portENTER_CRITICAL(&linkMux);
  linkSnap = t;
  linkSnapReady = true;
  portEXIT_CRITICAL(&linkMux);
}

void linkPushResult(uint16_t id, const char* reason) {
  portENTER_CRITICAL(&linkMux);

  if (linkResultCount < LINK_QUEUE) {
    LinkResult& r = linkResults[linkResultCount++];
    r.id = id;
    r.ok = (reason == nullptr);
    strncpy(r.reason, reason ? reason : "", sizeof r.reason - 1);
    r.reason[sizeof r.reason - 1] = 0;
  }

  portEXIT_CRITICAL(&linkMux);
}

void linkPushCommand(uint16_t id, uint8_t g, uint8_t act) {
  portENTER_CRITICAL(&linkMux);

  if (linkCmdCount < LINK_QUEUE) {
    linkCmds[linkCmdCount].id = id;
    linkCmds[linkCmdCount].gate = g;
    linkCmds[linkCmdCount].action = act;
    linkCmdCount++;
  }

  portEXIT_CRITICAL(&linkMux);
}

void linkAppend(char* buf, size_t cap, size_t& n, const char* fmt, ...) {
  if (n >= cap) return;

  va_list ap;
  va_start(ap, fmt);
  int w = vsnprintf(buf + n, cap - n, fmt, ap);
  va_end(ap);

  if (w > 0) n += (size_t)w;
  if (n > cap) n = cap;
}

void linkParseReply(const char* resp) {
  linkEmergency = strstr(resp, "\"emergencyStop\":true") != nullptr;

  const char* p = strstr(resp, "\"commands\":[");
  if (!p) return;
  p += 12;

  while ((p = strstr(p, "\"id\":")) != nullptr) {
    const char* end = strchr(p, '}');
    if (!end) break;

    int id = atoi(p + 5);
    const char* g = strstr(p, "\"gate\":\"");
    const char* a = strstr(p, "\"action\":\"");

    if (g && a && g < end && a < end && id > 0) {
      uint8_t gateCode = strncmp(g + 8, "ENTRY", 5) == 0 ? 1 : (strncmp(g + 8, "EXIT", 4) == 0 ? 2 : (strncmp(g + 8, "A\"", 2) == 0 ? 3 : (strncmp(g + 8, "B\"", 2) == 0 ? 4 : 0)));
      uint8_t actCode = strncmp(a + 10, "OPEN", 4) == 0 ? 1 : (strncmp(a + 10, "CLOSE", 5) == 0 ? 2 : (strncmp(a + 10, "COUNT_UP", 8) == 0 ? 3 : (strncmp(a + 10, "COUNT_DOWN", 10) == 0 ? 4 : 0)));

      if (gateCode && actCode) {
        linkPushCommand((uint16_t)id, gateCode, actCode);
      }
    }

    p = end;
  }
}

bool linkSend() {
  static char buf[1536];

  LinkSnap t;
  LinkResult res[LINK_QUEUE];
  uint8_t nRes;
  bool ready;

  portENTER_CRITICAL(&linkMux);
  ready = linkSnapReady;
  t = linkSnap;
  nRes = linkResultCount;
  memcpy(res, linkResults, sizeof res);
  portEXIT_CRITICAL(&linkMux);

  if (!ready) return false;

  size_t n = 0;
  const size_t cap = sizeof buf;

  const char* opName = t.op == OP_ENTRY ? "\"ENTRY\"" : (t.op == OP_EXIT ? "\"EXIT\"" : "null");

  linkAppend(buf, cap, n, "{\"a\":%d,\"b\":%d,\"gate\":\"%s\",\"gateOp\":%s,\"counterError\":%s,\"recovering\":%s,\"sensors\":[",
             t.a, t.b, t.gateOpen ? "OPEN" : "CLOSED", opName,
             t.counterError ? "true" : "false", t.recovering ? "true" : "false");

  for (uint8_t i = 0; i < S_COUNT; i++) {
    linkAppend(buf, cap, n, "%s{\"id\":\"%s\",\"present\":%s,\"fault\":%s,\"reason\":\"%s\",\"cm\":",
               i ? "," : "", LINK_ID[i],
               t.s[i].present ? "true" : "false", t.s[i].fault ? "true" : "false", t.s[i].reason);

    if (t.s[i].cmValid) linkAppend(buf, cap, n, "%.1f}", t.s[i].cm);
    else linkAppend(buf, cap, n, "null}");
  }

  linkAppend(buf, cap, n, "],\"results\":[");

  for (uint8_t i = 0; i < nRes; i++) {
    linkAppend(buf, cap, n, "%s{\"id\":%u,\"ok\":%s,\"reason\":\"%s\"}",
               i ? "," : "", (unsigned)res[i].id, res[i].ok ? "true" : "false", res[i].reason);
  }

  linkAppend(buf, cap, n, "]}");

  if (n >= cap) return false;

  HTTPClient http;
  String url = String(SERVER_URL) + "/api/device/report";

  http.setTimeout(HTTP_TIMEOUT_MS);
  http.setConnectTimeout(HTTP_TIMEOUT_MS);

  if (!http.begin(url)) return false;

  http.addHeader("Content-Type", "application/json");
  http.addHeader("X-Device-Key", DEVICE_KEY);

  int code = http.POST((uint8_t*)buf, n);

  if (code == 200) {
    String body = http.getString();
    http.end();

    portENTER_CRITICAL(&linkMux);
    if (nRes >= linkResultCount) {
      linkResultCount = 0;
    } else {
      for (uint8_t i = nRes; i < linkResultCount; i++) linkResults[i - nRes] = linkResults[i];
      linkResultCount -= nRes;
    }
    portEXIT_CRITICAL(&linkMux);

    linkParseReply(body.c_str());
    return true;
  }

  Serial.printf("LINK: report failed, HTTP %d\n", code);
  http.end();
  return false;
}

void linkTask(void*) {
  uint32_t lastTry = 0;
  bool wasConnected = false;

  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {
      wasConnected = false;

      if (lastTry == 0 || millis() - lastTry >= WIFI_RETRY_MS) {
        lastTry = millis();
        Serial.print("LINK: connecting to WiFi, last status = ");
        Serial.println((int)WiFi.status());
        WiFi.disconnect(false, false);
        WiFi.begin(WIFI_SSID, WIFI_PASS);
      }

      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }

    if (!wasConnected) {
      wasConnected = true;
      Serial.print("LINK: WiFi connected, ESP32 IP = ");
      Serial.println(WiFi.localIP());
    }

    linkSend();
    vTaskDelay(pdMS_TO_TICKS(REPORT_EVERY_MS));
  }
}

const char* linkCount(const LinkCmd& c) {
  if (c.gate != 3 && c.gate != 4) return "Counter commands need Block A or B";
  if (c.action != 3 && c.action != 4) return "Unknown counter command";
  if (counterDataError) return "Counters are locked, set A=n and B=n from Serial";
  if (recovering) return "System is recovering";
  if (gate != GATE_READY) return "Gate is busy";

  uint8_t i = c.gate == 3 ? 0 : 1;

  if (c.action == 3) {
    if (blocks[i].count >= BLOCK_CAP) return "Block is already full";
    blocks[i].count++;
  } else {
    if (blocks[i].count == 0) return "Block is already 0";
    blocks[i].count--;
  }

  savedA = 255;
  savedB = 255;
  saveCounts();
  statusDirty = true;
  return nullptr;
}

const char* linkExec(const LinkCmd& c, uint32_t now) {
  if (c.gate >= 3 || c.action >= 3) return linkCount(c);

  const Sensor& ent = sensors[S_ENT];
  const Sensor& ext = sensors[S_EXT];

  if (c.action == 1) {
    if (linkEmergency) return "Emergency stop is active";
    if (recovering) return "System is recovering";
    if (ent.fault || ext.fault) return "A gate sensor has a fault";
    if (gate != GATE_READY) return "Gate is busy";

    openGate(c.gate == 1 ? OP_ENTRY : OP_EXIT, now);
    return nullptr;
  }

  if (gate != GATE_OPEN && gate != GATE_WAIT_CROSSING) return "Gate is already closed";
  if (ent.present || ext.present) return "A car is under the gate arm";

  closeGate(now, false);
  return nullptr;
}

void linkApply(uint32_t now) {
  linkSnapshot();

  LinkCmd c;
  bool have = false;

  portENTER_CRITICAL(&linkMux);
  if (linkCmdCount > 0) {
    c = linkCmds[0];

    for (uint8_t i = 1; i < linkCmdCount; i++) linkCmds[i - 1] = linkCmds[i];

    linkCmdCount--;
    have = true;
  }
  portEXIT_CRITICAL(&linkMux);

  if (have) {
    const char* why = linkExec(c, now);

    const char* gn = c.gate == 1 ? "ENTRY" : (c.gate == 2 ? "EXIT" : (c.gate == 3 ? "A" : "B"));
    const char* an = c.action == 1 ? "OPEN" : (c.action == 2 ? "CLOSE" : (c.action == 3 ? "COUNT_UP" : "COUNT_DOWN"));
    Serial.printf("LINK: command %u %s %s -> %s\n", (unsigned)c.id, gn, an, why ? why : "done");

    linkPushResult(c.id, why);
  }

  if (linkEmergency &&
      (gate == GATE_OPEN || gate == GATE_WAIT_CROSSING) &&
      !sensors[S_ENT].present && !sensors[S_EXT].present) {
    closeGate(now, false);
    Serial.println("LINK: emergency stop closed the gate");
  }
}

void linkBegin() {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);

  xTaskCreatePinnedToCore(linkTask, "link", 8192, nullptr, 1, nullptr, 0);
}
