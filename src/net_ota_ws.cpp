#include "net_ota_ws.h"

#include <Arduino.h>
#include <ArduinoOTA.h>
#include <LittleFS.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <WiFi.h>
#include <esp_ota_ops.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <stdio.h>
#include <string.h>

#include "cli_telemetry.h"
#include "config.h"
#include "fs_storage.h"
#include "motor_hw.h"
#include "pid_a.h"
#include "pid_b.h"
#include "pid_common.h"

#if __has_include("secrets.h")
#include "secrets.h"
#endif

#ifndef SOFTAP_SSID
#define SOFTAP_SSID "AgriAutobike-AP"
#endif
#ifndef SOFTAP_PASS
#define SOFTAP_PASS "agri2026"
#endif
#ifndef SOFTAP_CHANNEL
#define SOFTAP_CHANNEL 6
#endif
#ifndef SOFTAP_MAX_CONN
#define SOFTAP_MAX_CONN 2
#endif
#ifndef OTA_HOSTNAME
#define OTA_HOSTNAME "agri-autobike-s3"
#endif
#ifndef OTA_PASSWORD
#define OTA_PASSWORD "agri2026"
#endif

namespace {

constexpr uint16_t kHttpPort = 80;
constexpr uint16_t kWsPort = 81;
constexpr uint16_t kOtaPort = 3232;
constexpr size_t kWsBatchSize = 4;            // 4 samples @ 20 Hz = 5 Hz WS frames
constexpr uint32_t kWsBatchMaxWaitMs = 250;   // Flush partial batch after 250 ms

constexpr size_t kCmdLineMax = 96;
constexpr size_t kLogLineMax = 160;

struct CmdMsg {
  char text[kCmdLineMax];
};

struct LogMsg {
  char text[kLogLineMax];
};

WebServer httpServer(kHttpPort);
WebSocketsServer wsServer(kWsPort);

QueueHandle_t telemetryQueue = nullptr;
QueueHandle_t cmdQueue = nullptr;
QueueHandle_t logQueue = nullptr;
TaskHandle_t netTaskHandle = nullptr;

volatile uint32_t sampleSeqCounter = 0;
volatile uint8_t wsClientCount = 0;
volatile uint32_t lastWsActivityMs = 0;
volatile bool wsSupervisedRun = false;

// Minimal embedded Web UI (~3.5 KB in Flash) for phone/laptop control
const char kIndexHtml[] PROGMEM = R"rawliteral(<!doctype html>
<html lang="vi"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Agri Autobike S3</title>
<style>
body{font-family:system-ui,sans-serif;background:#111;color:#eee;margin:12px;max-width:680px}
.row{display:flex;gap:8px;flex-wrap:wrap;margin:8px 0}
button{padding:10px 14px;border:0;border-radius:6px;font-weight:600;cursor:pointer}
.run{background:#16a34a;color:#fff}.stop{background:#dc2626;color:#fff;font-size:1.1em}
.sec{background:#334155;color:#fff}
.card{background:#1e293b;padding:10px;border-radius:8px;margin:8px 0}
.grid{display:grid;grid-template-columns:repeat(2,1fr);gap:8px;font-family:monospace}
input{flex:1;padding:10px;border-radius:6px;border:1px solid #475569;background:#0f172a;color:#fff;font-family:monospace}
pre{background:#020617;padding:8px;border-radius:6px;height:180px;overflow:auto;font-size:12px;margin:0}
</style></head><body>
<h3>Agri Autobike ESP32-S3 <span id="st" style="color:#f59e0b">[CONNECTING]</span></h3>
<div class="row">
  <button class="stop" onclick="sendCmd('stop')">STOP</button>
  <button class="run" onclick="sendCmd('sp=115')">RUN 115</button>
  <button class="sec" onclick="sendCmd('sp=80')">RUN 80</button>
  <button class="sec" onclick="sendCmd('save')">SAVE CFG</button>
  <button class="sec" onclick="sendCmd('flush')">FLUSH CSV</button>
  <a href="/last_run.csv"><button class="sec" type="button">GET CSV</button></a>
  <a href="/config"><button class="sec" type="button">GET CFG</button></a>
</div>
<div class="card grid">
  <div>MODE: <b id="m">-</b></div><div>SYNC ERR: <b id="se">0</b></div>
  <div>RPM A: <b id="ra">0</b> (SP <span id="sa">0</span>)</div><div>RPM B: <b id="rb">0</b> (SP <span id="sb">0</span>)</div>
  <div>PWM A: <b id="pa">0</b> (I <span id="ia">0</span>)</div><div>PWM B: <b id="pb">0</b> (I <span id="ib">0</span>)</div>
  <div>CNT A: <b id="ca">0</b></div><div>CNT B: <b id="cb">0</b></div>
</div>
<form class="row" onsubmit="event.preventDefault();sendInput()">
  <input id="cmd" placeholder="Gõ lệnh CLI: sp=115, kp=0.7, trim=1.005, fs=0..." autocomplete="off">
  <button class="sec" type="submit">SEND</button>
</form>
<div class="card"><pre id="log"></pre></div>
<script>
let ws;const $=id=>document.getElementById(id);
function addLog(s){const el=$('log');el.textContent+=s+'\n';if(el.textContent.length>8000)el.textContent=el.textContent.slice(-6000);el.scrollTop=el.scrollHeight;}
function connect(){
  ws=new WebSocket('ws://'+location.hostname+':81/ws');
  ws.onopen=()=>{$('st').textContent='[ONLINE]';$('st').style.color='#22c55e';addLog('# Connected');};
  ws.onclose=()=>{$('st').textContent='[OFFLINE]';$('st').style.color='#ef4444';setTimeout(connect,1500);};
  ws.onmessage=e=>{
    try{const d=JSON.parse(e.data);
      if(d.t==='log'){addLog(d.m);return;}
      if(d.t==='batch'&&d.rows&&d.rows.length){
        const p=d.rows[d.rows.length-1].split(',');
        const modes=['STOP','OPEN','CAL','TEST','PID','OTA'];
        $('m').textContent=modes[+p[3]]||p[3];
        $('sa').textContent=p[4];$('sb').textContent=p[5];
        $('ra').textContent=p[6];$('rb').textContent=p[7];
        $('pa').textContent=p[8];$('pb').textContent=p[9];
        $('ia').textContent=p[10];$('ib').textContent=p[11];
        $('ca').textContent=p[12];$('cb').textContent=p[13];
        $('se').textContent=p[14];
      }
    }catch(_){}
  };
}
function sendCmd(c){if(ws&&ws.readyState===1){ws.send(c);addLog('> '+c);}}
function sendInput(){const v=$('cmd').value.trim();if(v){sendCmd(v);$('cmd').value='';}}
setInterval(()=>{if(ws&&ws.readyState===1)ws.send('ping');},800);
connect();
</script></body></html>)rawliteral";

void escapeJsonString(const char *src, String &dst) {
  dst.reserve(strlen(src) + 16);
  for (const char *p = src; *p != '\0'; ++p) {
    const char c = *p;
    if (c == '"' || c == '\\') {
      dst += '\\';
      dst += c;
    } else if (c == '\n' || c == '\r') {
      continue;
    } else if (static_cast<unsigned char>(c) >= 0x20) {
      dst += c;
    }
  }
}

void onWsEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length) {
  switch (type) {
    case WStype_CONNECTED: {
      wsClientCount = wsServer.connectedClients();
      lastWsActivityMs = millis();
      IPAddress ip = wsServer.remoteIP(num);
      dualPrintf("# [WS] Client #%u connected from %s (total=%u)\n",
                 num, ip.toString().c_str(), wsClientCount);
      break;
    }
    case WStype_DISCONNECTED: {
      wsClientCount = wsServer.connectedClients();
      dualPrintf("# [WS] Client #%u disconnected (total=%u)\n", num, wsClientCount);
      break;
    }
    case WStype_TEXT: {
      lastWsActivityMs = millis();
      if (length == 0) {
        return;
      }
      if (length == 4 && memcmp(payload, "ping", 4) == 0) {
        wsServer.sendTXT(num, "{\"t\":\"pong\"}");
        return;
      }
      if (cmdQueue != nullptr) {
        CmdMsg msg;
        const size_t n = (length < (kCmdLineMax - 1)) ? length : (kCmdLineMax - 1);
        memcpy(msg.text, payload, n);
        msg.text[n] = '\0';
        xQueueSend(cmdQueue, &msg, 0);
      }
      break;
    }
    case WStype_PING:
    case WStype_PONG: {
      lastWsActivityMs = millis();
      break;
    }
    default:
      break;
  }
}

void handleHttpRoot() {
  httpServer.send_P(200, "text/html", kIndexHtml);
}

void handleHttpGetConfig() {
  String out;
  serializeConfigJson(out);
  httpServer.send(200, "application/json", out);
}

void handleHttpPostConfig() {
  if (!httpServer.hasArg("plain")) {
    httpServer.send(400, "application/json", "{\"ok\":false,\"err\":\"Missing JSON body\"}");
    return;
  }
  const String body = httpServer.arg("plain");
  String err;
  const bool persist = (controlMode == MODE_STOP);
  if (!applyConfigJson(body, persist, &err)) {
    httpServer.send(400, "application/json", "{\"ok\":false,\"err\":\"" + err + "\"}");
    return;
  }
  if (!persist) {
    httpServer.send(200, "application/json",
                    "{\"ok\":true,\"persisted\":false,\"note\":\"Applied to RAM; stop motors to persist to LittleFS\"}");
    return;
  }
  httpServer.send(200, "application/json", "{\"ok\":true,\"persisted\":true}");
}

void handleHttpFlush() {
  String err;
  if (!flushFlightRingToFs(&err)) {
    httpServer.send(409, "application/json", "{\"ok\":false,\"err\":\"" + err + "\"}");
    return;
  }
  httpServer.send(200, "application/json", "{\"ok\":true}");
}

void handleHttpLastRunCsv() {
  const size_t ringN = getFlightRingCount();
  if (ringN > 0) {
    httpServer.setContentLength(CONTENT_LENGTH_UNKNOWN);
    httpServer.sendHeader("Content-Disposition", "attachment; filename=\"last_run.csv\"");
    httpServer.send(200, "text/csv", "");

    char line[192];
    formatCsvHeader(line, sizeof(line));
    httpServer.sendContent(line);

    String chunk;
    chunk.reserve(2048);
    TelemetrySample s;
    for (size_t i = 0; i < ringN; ++i) {
      if (getFlightSampleAt(i, s)) {
        const size_t len = formatCsvRow(s, line, sizeof(line));
        if (len > 0) {
          chunk.concat(line, len);
          if (chunk.length() >= 1536) {
            httpServer.sendContent(chunk);
            chunk = "";
            vTaskDelay(1);
          }
        }
      }
    }
    if (chunk.length() > 0) {
      httpServer.sendContent(chunk);
    }
    httpServer.sendContent("");
    return;
  }

  // Fallback: serve persisted /last_run.csv from LittleFS (only when stopped)
  if (isFsReady() && controlMode == MODE_STOP && LittleFS.exists("/last_run.csv")) {
    File f = LittleFS.open("/last_run.csv", "r");
    if (f) {
      httpServer.sendHeader("Content-Disposition", "attachment; filename=\"last_run.csv\"");
      httpServer.streamFile(f, "text/csv");
      f.close();
      return;
    }
  }
  httpServer.send(404, "text/plain", "No flight log available yet.");
}

void setupArduinoOta() {
  ArduinoOTA.setPort(kOtaPort);
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  if (strlen(OTA_PASSWORD) > 0) {
    ArduinoOTA.setPassword(OTA_PASSWORD);
  }

  ArduinoOTA.onStart([]() {
    // CRITICAL SAFETY INTERLOCK: halt motors & detach encoder ISRs before Flash erase/write
    otaInProgress = true;
    stopAllMotors(MODE_OTA);
    detachEncoderInterrupts();
    vTaskDelay(pdMS_TO_TICKS(60));
    dualPrintln("# [OTA] Start! Motors halted (PWM=0), encoders detached, writing Flash...");
  });

  ArduinoOTA.onEnd([]() {
    dualPrintln("\n# [OTA] Complete! Rebooting into new firmware...");
  });

  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    static uint32_t lastPrintMs = 0;
    const uint32_t now = millis();
    if ((now - lastPrintMs) >= 500 || progress == total) {
      lastPrintMs = now;
      const unsigned int pct = (total > 0) ? ((progress * 100U) / total) : 0U;
      dualPrintf("# [OTA] Progress: %u%%\n", pct);
    }
  });

  ArduinoOTA.onError([](ota_error_t error) {
    dualPrintf("# [OTA ERR] Code=%u -> keeping MODE_STOP and restoring encoder ISRs.\n",
               static_cast<unsigned int>(error));
    otaInProgress = false;
    stopAllMotors(MODE_STOP);
    initEncoderHardware();
  });

  ArduinoOTA.begin();
}

void netCore0Task(void * /*param*/) {
  // 1. Configure SoftAP with fixed IP 192.168.4.1 & brownout-safe Tx power
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  const IPAddress apIp(192, 168, 4, 1);
  const IPAddress apGw(192, 168, 4, 1);
  const IPAddress apSubnet(255, 255, 255, 0);
  WiFi.softAPConfig(apIp, apGw, apSubnet);
  const bool apOk = WiFi.softAP(SOFTAP_SSID, SOFTAP_PASS, SOFTAP_CHANNEL, 0, SOFTAP_MAX_CONN);
  WiFi.setTxPower(WIFI_POWER_15dBm);

  dualPrintf("# [WIFI] SoftAP %s | SSID='%s' | IP=%s | Ch=%d | TxPower=15dBm\n",
             apOk ? "READY" : "FAILED", SOFTAP_SSID,
             WiFi.softAPIP().toString().c_str(), SOFTAP_CHANNEL);

  // 2. Start ArduinoOTA (port 3232)
  setupArduinoOta();
  dualPrintf("# [OTA] ArduinoOTA listening on %s:%u (host=%s)\n",
             WiFi.softAPIP().toString().c_str(), kOtaPort, OTA_HOSTNAME);

  // 3. Start WebSocket server (port 81) + native RFC6455 heartbeat (works even on background browser tabs)
  wsServer.begin();
  wsServer.onEvent(onWsEvent);
  wsServer.enableHeartbeat(1000, 1500, 2);
  dualPrintf("# [WS] WebSocket listening on ws://%s:%u/ws\n",
             WiFi.softAPIP().toString().c_str(), kWsPort);

  // 4. Start HTTP server (port 80)
  httpServer.on("/", HTTP_GET, handleHttpRoot);
  httpServer.on("/config", HTTP_GET, handleHttpGetConfig);
  httpServer.on("/config", HTTP_POST, handleHttpPostConfig);
  httpServer.on("/last_run.csv", HTTP_GET, handleHttpLastRunCsv);
  httpServer.on("/flush", HTTP_POST, handleHttpFlush);
  httpServer.begin();
  dualPrintf("# [HTTP] Web UI & API ready at http://%s/\n",
             WiFi.softAPIP().toString().c_str());

  // Batch buffer for 4-5 Hz WebSocket streaming
  TelemetrySample batch[kWsBatchSize];
  size_t batchCount = 0;
  uint32_t batchFirstMs = 0;

  for (;;) {
    ArduinoOTA.handle();
    if (otaInProgress) {
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }

    wsServer.loop();
    httpServer.handleClient();

    // Drain telemetry queue -> PSRAM ring buffer + WS batch
    TelemetrySample s;
    while (telemetryQueue != nullptr && xQueueReceive(telemetryQueue, &s, 0) == pdTRUE) {
      pushFlightSample(s);
      if (wsClientCount > 0) {
        if (batchCount == 0) {
          batchFirstMs = millis();
        }
        batch[batchCount++] = s;
        if (batchCount >= kWsBatchSize) {
          String payload;
          payload.reserve(batchCount * 110 + 32);
          payload = "{\"t\":\"batch\",\"rows\":[";
          char row[192];
          for (size_t i = 0; i < batchCount; ++i) {
            size_t len = formatCsvRow(batch[i], row, sizeof(row));
            while (len > 0 && (row[len - 1] == '\n' || row[len - 1] == '\r')) {
              len--;
            }
            row[len] = '\0';
            if (i > 0) {
              payload += ',';
            }
            payload += '"';
            payload += row;
            payload += '"';
          }
          payload += "]}";
          wsServer.broadcastTXT(payload);
          batchCount = 0;
        }
      } else {
        batchCount = 0;
      }
    }

    // Flush partial batch if timeout reached
    if (batchCount > 0 && wsClientCount > 0 && (millis() - batchFirstMs) >= kWsBatchMaxWaitMs) {
      String payload;
      payload.reserve(batchCount * 110 + 32);
      payload = "{\"t\":\"batch\",\"rows\":[";
      char row[192];
      for (size_t i = 0; i < batchCount; ++i) {
        size_t len = formatCsvRow(batch[i], row, sizeof(row));
        while (len > 0 && (row[len - 1] == '\n' || row[len - 1] == '\r')) {
          len--;
        }
        row[len] = '\0';
        if (i > 0) {
          payload += ',';
        }
        payload += '"';
        payload += row;
        payload += '"';
      }
      payload += "]}";
      wsServer.broadcastTXT(payload);
      batchCount = 0;
    }

    // Forward queued log lines to WebSocket clients
    LogMsg lm;
    int logSent = 0;
    while (logQueue != nullptr && logSent < 4 && xQueueReceive(logQueue, &lm, 0) == pdTRUE) {
      if (wsClientCount > 0) {
        String esc;
        escapeJsonString(lm.text, esc);
        String payload = "{\"t\":\"log\",\"m\":\"" + esc + "\"}";
        wsServer.broadcastTXT(payload);
      }
      logSent++;
    }

    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

}  // namespace

void initNetOtaWs() {
  // Mark running OTA image valid so bootloader cancels rollback after clean boot
  esp_ota_mark_app_valid_cancel_rollback();

  telemetryQueue = xQueueCreate(64, sizeof(TelemetrySample));
  cmdQueue = xQueueCreate(16, sizeof(CmdMsg));
  logQueue = xQueueCreate(16, sizeof(LogMsg));

  xTaskCreatePinnedToCore(
      netCore0Task,
      "net_ota_ws",
      8192,
      nullptr,
      1,
      &netTaskHandle,
      0);  // Core 0: isolated from Core 1 real-time PID loop
}

void pushTelemetryFrameFromControlLoop() {
  if (telemetryQueue == nullptr || otaInProgress) {
    return;
  }
  TelemetrySample s;
  s.runId = currentFlightRunId();
  s.seq = ++sampleSeqCounter;
  s.tMs = millis();
  s.mode = static_cast<uint8_t>(controlMode);
  s.spA = static_cast<float>((controlMode == MODE_PID && motorA.activeInTest) ? motorA.setpointRpm : 0.0);
  s.spB = static_cast<float>((controlMode == MODE_PID && motorB.activeInTest) ? motorB.setpointRpm : 0.0);
  s.rpmA = static_cast<float>(motorA.rpmFilt);
  s.rpmB = static_cast<float>(motorB.rpmFilt);
  s.pwmA = static_cast<float>(motorA.pwmCommand);
  s.pwmB = static_cast<float>(motorB.pwmCommand);
  s.iA = static_cast<float>(motorA.pidITerm);
  s.iB = static_cast<float>(motorB.pidITerm);
  s.cntA = static_cast<int32_t>(motorA.lastEncoderCount);
  s.cntB = static_cast<int32_t>(motorB.lastEncoderCount);
  s.cntDiff = static_cast<float>(lastSyncErrCounts);
  s.ksyncOut = static_cast<float>(lastSyncCorrRpm);

  // Strictly non-blocking: drop frame if queue is full, never stall Core 1
  xQueueSend(telemetryQueue, &s, 0);
}

void pollNetCommands() {
  if (cmdQueue == nullptr || otaInProgress) {
    return;
  }
  CmdMsg msg;
  while (xQueueReceive(cmdQueue, &msg, 0) == pdTRUE) {
    const ControlMode before = controlMode;
    handleCommandLine(String(msg.text));
    if (controlMode == MODE_PID || controlMode == MODE_OPEN_LOOP || controlMode == MODE_SELF_TEST) {
      wsSupervisedRun = true;
      if (before == MODE_STOP) {
        startNewFlightRun();
      }
    } else if (controlMode == MODE_STOP) {
      wsSupervisedRun = false;
    }
  }
}

void checkWsFailsafe() {
  if (!wsFailsafeEnabled || !wsSupervisedRun || otaInProgress) {
    return;
  }
  const bool motorActive =
      (controlMode == MODE_PID || controlMode == MODE_OPEN_LOOP || controlMode == MODE_SELF_TEST);
  if (!motorActive) {
    wsSupervisedRun = false;
    return;
  }
  const uint32_t elapsed = millis() - lastWsActivityMs;
  if (wsClientCount == 0 || elapsed >= wsFailsafeTimeoutMs) {
    wsSupervisedRun = false;
    stopAllMotors(MODE_STOP);
    dualPrintf("# [FAILSAFE] WebSocket link lost (%lu ms, clients=%u) -> MODE_STOP!\n",
               static_cast<unsigned long>(elapsed), wsClientCount);
  }
}

void wsEnqueueLogLine(const char *msg) {
  if (logQueue == nullptr || msg == nullptr || wsClientCount == 0) {
    return;
  }
  // Skip high-frequency 500ms Serial heartbeat lines (WS already streams 20 Hz telemetry)
  if (strncmp(msg, "# ---", 5) == 0 || strncmp(msg, "#   SIDE ", 9) == 0) {
    return;
  }
  LogMsg lm;
  strncpy(lm.text, msg, kLogLineMax - 1);
  lm.text[kLogLineMax - 1] = '\0';
  xQueueSend(logQueue, &lm, 0);
}

void printNetStatus() {
  dualPrintf("# [NET] SoftAP='%s' IP=%s | Stations=%u | WS clients=%u (ws://%s:%u/ws)\n",
             SOFTAP_SSID, WiFi.softAPIP().toString().c_str(),
             static_cast<unsigned int>(WiFi.softAPgetStationNum()),
             wsClientCount, WiFi.softAPIP().toString().c_str(), kWsPort);
  dualPrintf("# [NET] OTA=%s:%u | WebUI=http://%s/ | Failsafe=%s (%lu ms, supervised=%d)\n",
             WiFi.softAPIP().toString().c_str(), kOtaPort,
             WiFi.softAPIP().toString().c_str(),
             wsFailsafeEnabled ? "ON" : "OFF",
             static_cast<unsigned long>(wsFailsafeTimeoutMs),
             wsSupervisedRun ? 1 : 0);
}
