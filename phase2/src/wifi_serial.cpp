#include "wifi_serial.h"

#include <ArduinoOTA.h>
#include <Update.h>
#include <WebServer.h>
#include <WiFi.h>
#include <cstring>

#include "hal_gripper.h"
#include "hal_ui.h"
#include "robot_settings.h"

wifi_serial::DualStream Console;

namespace wifi_serial {

namespace {

inline constexpr size_t kLogBufSize   = 4096;
inline constexpr size_t kTcpTxBufSize = 1024;
inline constexpr size_t kRxBufSize    = 256;

// Circular log history for Web Console polling (/log?seq=...)
char     gLogBuf[kLogBufSize] = {};
uint32_t gLogSeq              = 0;

// Non-blocking TX staging buffer for TCP socket (:23)
uint8_t gTcpTxBuf[kTcpTxBufSize] = {};
size_t  gTcpTxLen                = 0;

// Merged RX ring buffer from TCP :23 + Web /cmd
uint8_t gRxBuf[kRxBufSize] = {};
size_t  gRxHead            = 0;
size_t  gRxTail            = 0;

// Telnet IAC filter state (strips 0xFF <cmd> <opt> sequences from Telnet clients)
uint8_t gIacSkip = 0;

bool       gEnabled       = false;
bool       gOtaRebootPend = false;
uint32_t   gOtaRebootMs   = 0;
WiFiServer gTcpServer(cfg::WIFI_TCP_PORT);
WiFiClient gTcpClient;
WebServer  gWeb(cfg::WIFI_HTTP_PORT);
char       gIpBuf[20] = "0.0.0.0";

void (*gEstopCb)(const char* why) = nullptr;

// Minimal, fast, dark-theme mobile/desktop Web Serial Monitor
const char kIndexHtml[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Crusader-I Wireless Serial</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#0f1419;color:#e6edf3;font-family:ui-monospace,Consolas,monospace;display:flex;flex-direction:column;height:100vh}
header{padding:8px 12px;background:#161b22;border-bottom:1px solid #30363d;display:flex;flex-wrap:wrap;gap:6px;align-items:center}
h1{margin:0 8px 0 0;font-size:14px;color:#58a6ff}
.btn{border:1px solid #30363d;background:#21262d;color:#e6edf3;padding:6px 10px;border-radius:6px;font:inherit;font-size:12px;cursor:pointer}
.btn:hover{background:#30363d}
.btn:active{transform:translateY(1px)}
.stop{background:#b62324;border-color:#f85149;color:#fff;font-weight:bold}
.stop:hover{background:#d1242f}
.run{background:#238636;border-color:#2ea043;color:#fff}
.run:hover{background:#2ea043}
#st{margin-left:auto;font-size:12px;color:#8b949e}
#log{flex:1;overflow:auto;padding:10px 12px;margin:0;font-size:12.5px;line-height:1.38;white-space:pre-wrap;word-break:break-word}
footer{padding:8px 12px;background:#161b22;border-top:1px solid #30363d;display:flex;gap:8px}
#cmd{flex:1;background:#0d1117;color:#e6edf3;border:1px solid #30363d;border-radius:6px;padding:8px 10px;font:inherit;font-size:13px;outline:none}
#cmd:focus{border-color:#58a6ff}
</style>
</head>
<body>
<header>
  <h1>Crusader-I</h1>
  <button class="btn stop" onclick="estop()">E-STOP (s)</button>
  <button class="btn run" onclick="sendCmd('run1')">run1</button>
  <button class="btn run" onclick="sendCmd('run2')">run2</button>
  <button class="btn run" onclick="sendCmd('run3')">run3</button>
  <button class="btn" onclick="sendCmd('s1map')">s1map</button>
  <button class="btn" onclick="sendCmd('s2map')">s2map</button>
  <button class="btn" onclick="sendCmd('s3plan')">s3plan</button>
  <button class="btn" onclick="sendCmd('clues')">clues</button>
  <button class="btn" onclick="sendCmd('diag')">diag</button>
  <button class="btn" onclick="sendCmd('tof')">tof</button>
  <button class="btn" onclick="sendCmd('color')">color</button>
  <button class="btn" onclick="sendCmd('cal')">cal</button>
  <button class="btn" onclick="sendRaw('\n')">Stop Stream</button>
  <button class="btn" onclick="toggleAuto()" id="autoBtn">AutoScroll: ON</button>
  <button class="btn" onclick="clearLog()">Clear</button>
  <input id="otaFile" type="file" accept=".bin" style="display:none" onchange="uploadOta(this)">
  <button class="btn" onclick="document.getElementById('otaFile').click()">OTA Flash .bin</button>
  <span id="st">connecting...</span>
</header>
<pre id="log"></pre>
<footer>
  <input id="cmd" type="text" placeholder="Type CLI command (help, tof, run2, motor 60 60 800, s) and press Enter" autocomplete="off" autocapitalize="off" spellcheck="false">
  <button class="btn" onclick="submitInput()">Send</button>
</footer>
<script>
const logEl=document.getElementById('log');
const cmdEl=document.getElementById('cmd');
const stEl=document.getElementById('st');
const autoBtn=document.getElementById('autoBtn');
let seq=0, autoScroll=true, busy=false, hist=[], hIdx=0;
const MAX_CHARS=40000;

function appendText(t){
  if(!t)return;
  let txt=logEl.textContent+t;
  if(txt.length>MAX_CHARS) txt=txt.slice(txt.length-MAX_CHARS);
  logEl.textContent=txt;
  if(autoScroll) logEl.scrollTop=logEl.scrollHeight;
}
function clearLog(){logEl.textContent='';}
function toggleAuto(){
  autoScroll=!autoScroll;
  autoBtn.textContent='AutoScroll: '+(autoScroll?'ON':'OFF');
  if(autoScroll) logEl.scrollTop=logEl.scrollHeight;
}
async function sendRaw(s){
  try{
    await fetch('/cmd',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:'raw=1&c='+encodeURIComponent(s)});
  }catch(e){stEl.textContent='send err';}
}
async function sendCmd(c){
  try{
    await fetch('/cmd',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:'c='+encodeURIComponent(c)});
  }catch(e){stEl.textContent='send err';}
}
async function estop(){
  try{await fetch('/estop',{method:'POST'});}catch(e){}
}
async function uploadOta(inp){
  if(!inp.files||!inp.files.length)return;
  const f=inp.files[0];
  if(!confirm('Flash '+f.name+' ('+f.size+' bytes) over Wi-Fi? Robot will reboot.')){inp.value='';return;}
  stEl.textContent='flashing...';
  stEl.style.color='#d29922';
  const fd=new FormData();
  fd.append('firmware',f,f.name);
  try{
    const r=await fetch('/ota',{method:'POST',body:fd});
    const txt=await r.text();
    appendText('\n[OTA] '+txt+'\n');
    stEl.textContent=r.ok?'rebooting...':'OTA failed';
  }catch(e){
    appendText('\n[OTA] upload error: '+e+'\n');
    stEl.textContent='OTA err';
  }
  inp.value='';
}
function submitInput(){
  const v=cmdEl.value;
  if(v.length>0){hist.push(v); if(hist.length>40)hist.shift(); hIdx=hist.length;}
  sendCmd(v);
  cmdEl.value='';
  cmdEl.focus();
}
cmdEl.addEventListener('keydown',e=>{
  if(e.key==='Enter'){e.preventDefault();submitInput();}
  else if(e.key==='ArrowUp'&&hist.length){e.preventDefault();if(hIdx>0)hIdx--;cmdEl.value=hist[hIdx]||'';}
  else if(e.key==='ArrowDown'&&hist.length){e.preventDefault();if(hIdx<hist.length-1){hIdx++;cmdEl.value=hist[hIdx];}else{hIdx=hist.length;cmdEl.value='';}}
});
async function poll(){
  if(busy)return;
  busy=true;
  try{
    const r=await fetch('/log?seq='+seq,{cache:'no-store'});
    if(r.ok){
      const ns=parseInt(r.headers.get('X-Seq')||seq,10);
      const t=await r.text();
      if(!isNaN(ns)) seq=ns;
      appendText(t);
      stEl.textContent='connected';
      stEl.style.color='#3fb950';
    }
  }catch(e){
    stEl.textContent='offline';
    stEl.style.color='#f85149';
  }
  busy=false;
}
setInterval(poll,150);
poll();
</script>
</body>
</html>
)HTML";

void pushLogByte(uint8_t b) {
    gLogBuf[gLogSeq % kLogBufSize] = static_cast<char>(b);
    ++gLogSeq;
}

void pushTcpTxBytes(const uint8_t* data, size_t len) {
    if (!gEnabled || !gTcpClient || !gTcpClient.connected() || len == 0) {
        return;
    }
    if (len >= kTcpTxBufSize) {
        memcpy(gTcpTxBuf, data + (len - kTcpTxBufSize), kTcpTxBufSize);
        gTcpTxLen = kTcpTxBufSize;
        return;
    }
    if (gTcpTxLen + len > kTcpTxBufSize) {
        size_t drop = (gTcpTxLen + len) - kTcpTxBufSize;
        memmove(gTcpTxBuf, gTcpTxBuf + drop, gTcpTxLen - drop);
        gTcpTxLen -= drop;
    }
    memcpy(gTcpTxBuf + gTcpTxLen, data, len);
    gTcpTxLen += len;
}

void flushTcpTx() {
    if (!gEnabled || gTcpTxLen == 0) {
        return;
    }
    if (!gTcpClient || !gTcpClient.connected()) {
        gTcpTxLen = 0;
        return;
    }
    size_t sent = gTcpClient.write(gTcpTxBuf, gTcpTxLen);
    if (sent >= gTcpTxLen) {
        gTcpTxLen = 0;
    } else if (sent > 0) {
        memmove(gTcpTxBuf, gTcpTxBuf + sent, gTcpTxLen - sent);
        gTcpTxLen -= sent;
    }
}

void pushRxByte(uint8_t b) {
    size_t next = (gRxHead + 1U) % kRxBufSize;
    if (next != gRxTail) {
        gRxBuf[gRxHead] = b;
        gRxHead = next;
    }
}

void handleHttpRoot() {
    gWeb.send_P(200, "text/html", kIndexHtml);
}

void handleHttpLog() {
    uint32_t clientSeq = 0;
    if (gWeb.hasArg("seq")) {
        clientSeq = static_cast<uint32_t>(strtoul(gWeb.arg("seq").c_str(), nullptr, 10));
    }

    uint32_t curSeq = gLogSeq;
    uint32_t avail  = curSeq - clientSeq;  // Unsigned wrap-safe diff
    if (avail > kLogBufSize) {
        avail = kLogBufSize;
        clientSeq = curSeq - avail;
    }
    // Cap single HTTP chunk to keep memory small & response fast
    constexpr uint32_t kMaxChunk = 2048;
    if (avail > kMaxChunk) {
        clientSeq = curSeq - kMaxChunk;
        avail = kMaxChunk;
    }

    static char out[kMaxChunk + 1];
    for (uint32_t i = 0; i < avail; ++i) {
        out[i] = gLogBuf[(clientSeq + i) % kLogBufSize];
    }
    out[avail] = '\0';

    char seqHdr[16];
    snprintf(seqHdr, sizeof(seqHdr), "%lu", static_cast<unsigned long>(curSeq));
    gWeb.sendHeader("X-Seq", seqHdr);
    gWeb.sendHeader("Cache-Control", "no-store");
    gWeb.send(200, "text/plain", out);
}

void handleHttpCmd() {
    String c = gWeb.arg("c");
    bool raw = gWeb.hasArg("raw") && gWeb.arg("raw") == "1";
    if (c.length() > 0) {
        injectInput(c.c_str(), c.length());
    }
    if (!raw) {
        pushRxByte('\n');
    }
    gWeb.send(200, "text/plain", "OK");
}

void handleHttpEstop() {
    if (gEstopCb != nullptr) {
        gEstopCb("web");
    }
    // Also break out of any blocking CLI stream (tof/line/color/enc/imu)
    pushRxByte('\n');
    gWeb.send(200, "text/plain", "STOPPED");
}

void prepareSafeForOta(const char* src) {
    if (gEstopCb != nullptr) {
        gEstopCb(src);
    }
    hal::gripper::detach(hal::gripper::Servo::Grip);
    hal::gripper::detach(hal::gripper::Servo::Lift);
    hal::ui::setRgb(40, 40, 40);  // White = OTA flashing in progress
}

bool gHttpOtaOk = false;

void handleHttpOtaUpload() {
    HTTPUpload& up = gWeb.upload();
    if (up.status == UPLOAD_FILE_START) {
        gHttpOtaOk = false;
        prepareSafeForOta("web-ota");
        Console.printf("\r\n[OTA] Web upload start: %s\r\n", up.filename.c_str());
        if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
            Console.printf("[OTA] Update.begin failed: %s\r\n", Update.errorString());
        } else {
            gHttpOtaOk = true;
        }
    } else if (up.status == UPLOAD_FILE_WRITE) {
        if (gHttpOtaOk && Update.write(up.buf, up.currentSize) != up.currentSize) {
            Console.printf("[OTA] Update.write failed: %s\r\n", Update.errorString());
            gHttpOtaOk = false;
        }
    } else if (up.status == UPLOAD_FILE_END) {
        if (gHttpOtaOk && Update.end(true)) {
            Console.printf("[OTA] Web upload OK (%u bytes). Rebooting...\r\n", up.totalSize);
        } else {
            Console.printf("[OTA] Update.end failed: %s\r\n", Update.errorString());
            gHttpOtaOk = false;
        }
    } else if (up.status == UPLOAD_FILE_ABORTED) {
        Update.abort();
        gHttpOtaOk = false;
        Console.printf("[OTA] Web upload aborted.\r\n");
    }
}

void handleHttpOtaDone() {
    if (gHttpOtaOk && !Update.hasError()) {
        gWeb.sendHeader("Connection", "close");
        gWeb.send(200, "text/plain", "OTA OK - rebooting Crusader-I...");
        delay(350);
        ESP.restart();
    } else {
        gWeb.sendHeader("Connection", "close");
        gWeb.send(500, "text/plain", String("OTA FAIL: ") + Update.errorString());
        hal::ui::setRgb(50, 0, 0);
    }
}

void serviceTcp() {
    if (gTcpServer.hasClient()) {
        WiFiClient incoming = gTcpServer.accept();
        if (incoming) {
            if (gTcpClient && gTcpClient.connected()) {
                gTcpClient.stop();
            }
            gTcpClient = incoming;
            gTcpClient.setNoDelay(true);
            gTcpClient.setTimeout(1);
            gTcpTxLen = 0;
            gIacSkip  = 0;

            const char* banner = "\r\n[Crusader-I Wireless Serial Connected]\r\n> ";
            gTcpClient.write(reinterpret_cast<const uint8_t*>(banner), strlen(banner));
        }
    }

    if (gTcpClient && !gTcpClient.connected()) {
        gTcpClient.stop();
        gTcpTxLen = 0;
        gIacSkip  = 0;
    }

    if (gTcpClient && gTcpClient.connected()) {
        // Read incoming bytes (strip Telnet IAC sequences if a Telnet client connects)
        int budget = 64;
        while (budget-- > 0 && gTcpClient.available() > 0) {
            int ch = gTcpClient.read();
            if (ch < 0) {
                break;
            }
            uint8_t b = static_cast<uint8_t>(ch);
            if (gIacSkip > 0) {
                --gIacSkip;
                continue;
            }
            if (b == 0xFFU) {
                gIacSkip = 2;
                continue;
            }
            pushRxByte(b);
        }
        flushTcpTx();
    }
}

}  // namespace

void DualStream::begin(unsigned long baud) {
    ::Serial.begin(baud);
}

DualStream::operator bool() const {
    return static_cast<bool>(::Serial);
}

size_t DualStream::write(uint8_t b) {
    ::Serial.write(b);
    pushLogByte(b);
    pushTcpTxBytes(&b, 1);
    return 1;
}

size_t DualStream::write(const uint8_t* buffer, size_t size) {
    if (buffer == nullptr || size == 0) {
        return 0;
    }
    ::Serial.write(buffer, size);
    for (size_t i = 0; i < size; ++i) {
        pushLogByte(buffer[i]);
    }
    pushTcpTxBytes(buffer, size);
    return size;
}

int DualStream::available() {
    int usb = ::Serial.available();
    if (usb > 0) {
        return usb;
    }
    return static_cast<int>((gRxHead + kRxBufSize - gRxTail) % kRxBufSize);
}

int DualStream::read() {
    if (::Serial.available() > 0) {
        return ::Serial.read();
    }
    if (gRxHead == gRxTail) {
        return -1;
    }
    uint8_t b = gRxBuf[gRxTail];
    gRxTail = (gRxTail + 1U) % kRxBufSize;
    return static_cast<int>(b);
}

int DualStream::peek() {
    if (::Serial.available() > 0) {
        return ::Serial.peek();
    }
    if (gRxHead == gRxTail) {
        return -1;
    }
    return static_cast<int>(gRxBuf[gRxTail]);
}

void DualStream::flush() {
    ::Serial.flush();
    flushTcpTx();
}

void begin() {
    if (gEnabled) {
        return;
    }

    WiFi.persistent(false);
    WiFi.mode(WIFI_AP);
    // Moderate TX power: strong 10+ m arena coverage while avoiding 3.3 V rail brownout spikes
    WiFi.setTxPower(WIFI_POWER_11dBm);

    bool apOk = WiFi.softAP(cfg::WIFI_AP_SSID, cfg::WIFI_AP_PASS);
    if (!apOk) {
        Console.printf("[WIFI] SoftAP start FAILED\r\n");
        return;
    }

    IPAddress ip = WiFi.softAPIP();
    snprintf(gIpBuf, sizeof(gIpBuf), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);

    gTcpServer.begin();
    gTcpServer.setNoDelay(true);

    gWeb.on("/", HTTP_GET, handleHttpRoot);
    gWeb.on("/log", HTTP_GET, handleHttpLog);
    gWeb.on("/cmd", HTTP_POST, handleHttpCmd);
    gWeb.on("/cmd", HTTP_GET, handleHttpCmd);
    gWeb.on("/estop", HTTP_POST, handleHttpEstop);
    gWeb.on("/ota", HTTP_POST, handleHttpOtaDone, handleHttpOtaUpload);
    gWeb.begin();

    ArduinoOTA.setHostname("crusader");
    ArduinoOTA.setPassword(cfg::WIFI_AP_PASS);
    ArduinoOTA.setMdnsEnabled(false);
    ArduinoOTA.setRebootOnSuccess(false);
    ArduinoOTA.onStart([]() {
        prepareSafeForOta("pio-ota");
        Console.printf("\r\n[OTA] PlatformIO wireless upload started...\r\n");
    });
    ArduinoOTA.onEnd([]() {
        Console.printf("\r\n[OTA] Upload complete! Rebooting in 500 ms...\r\n");
        gOtaRebootPend = true;
        gOtaRebootMs   = millis() + 500UL;
    });
    ArduinoOTA.onError([](ota_error_t err) {
        Console.printf("\r\n[OTA] Error #%u\r\n", static_cast<unsigned>(err));
        hal::ui::setRgb(50, 0, 0);
    });
    ArduinoOTA.begin();

    gEnabled  = true;
    gTcpTxLen = 0;
    gIacSkip  = 0;

    Console.printf("[WIFI] AP '%s' pass '%s' | Web+OTA: http://%s | TCP: %s:%u\r\n",
                   cfg::WIFI_AP_SSID, cfg::WIFI_AP_PASS, gIpBuf, gIpBuf, cfg::WIFI_TCP_PORT);
}

void stop() {
    if (!gEnabled) {
        return;
    }
    if (gTcpClient) {
        gTcpClient.stop();
    }
    ArduinoOTA.end();
    gTcpServer.stop();
    gWeb.stop();
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_OFF);
    gEnabled  = false;
    gTcpTxLen = 0;
    snprintf(gIpBuf, sizeof(gIpBuf), "0.0.0.0");
    Console.printf("[WIFI] Wireless serial OFF (radio disabled)\r\n");
}

void update() {
    if (!gEnabled) {
        return;
    }
    if (gOtaRebootPend && static_cast<int32_t>(millis() - gOtaRebootMs) >= 0) {
        ESP.restart();
    }
    serviceTcp();
    gWeb.handleClient();
    ArduinoOTA.handle();
}

bool enabled() {
    return gEnabled;
}

bool tcpConnected() {
    return gEnabled && gTcpClient && gTcpClient.connected();
}

uint8_t stationCount() {
    return gEnabled ? static_cast<uint8_t>(WiFi.softAPgetStationNum()) : 0U;
}

const char* ipAddress() {
    return gIpBuf;
}

void injectInput(const char* data, size_t len) {
    if (data == nullptr) {
        return;
    }
    for (size_t i = 0; i < len; ++i) {
        pushRxByte(static_cast<uint8_t>(data[i]));
    }
}

void setEstopCallback(void (*cb)(const char* why)) {
    gEstopCb = cb;
}

}  // namespace wifi_serial
