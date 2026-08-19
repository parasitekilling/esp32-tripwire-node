#include "esp_camera.h"
#include <WiFi.h>
#include "esp_http_server.h"
#include "img_converters.h"
#include "SD_MMC.h"
#include "FS.h"

#define TRIG_PIN    13
#define ECHO_PIN    12
#define SERVO_PIN   2

#define PWDN_GPIO_NUM   32
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM    0
#define SIOD_GPIO_NUM   26
#define SIOC_GPIO_NUM   27
#define Y9_GPIO_NUM     35
#define Y8_GPIO_NUM     34
#define Y7_GPIO_NUM     39
#define Y6_GPIO_NUM     36
#define Y5_GPIO_NUM     21
#define Y4_GPIO_NUM     19
#define Y3_GPIO_NUM     18
#define Y2_GPIO_NUM      5
#define VSYNC_GPIO_NUM  25
#define HREF_GPIO_NUM   23
#define PCLK_GPIO_NUM   22

const char* AP_SSID = "TripwireScope";
const char* AP_PASS = "12345678";

#define DETECT_CM      5.0f
#define VISUAL_PCT     4.0f
#define BASELINE_N     25
#define POLL_MS       200

#define SERVO_MIN_DUTY  1638
#define SERVO_MAX_DUTY  8192
int servoAngle = 90;

#define RING_SZ 5
struct {
    uint8_t* b[RING_SZ];
    size_t   bl[RING_SZ];
    uint8_t* a[RING_SZ];
    size_t   al[RING_SZ];
    bool     v[RING_SZ];
    int      head;
    int      count;
} ring = {};

enum State { ST_IDLE, ST_CAL, ST_ARMED };
State  sys_state    = ST_IDLE;
float  baseline_cm  = -1.0f;
bool   calibrated   = false;
float  current_cm   = 0.0f;
bool   alarm_active = false;
int    detections   = 0;
bool   sd_ok        = false;
bool   cam_ok       = false;
bool   useCameraValidation = true;
int    snap_ctr     = 0;
int    calib_count  = 0;
float  calib_sum    = 0.0f;
unsigned long last_poll = 0;

float readCM() {
    digitalWrite(TRIG_PIN, LOW);   delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);  delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);
    long dur = pulseIn(ECHO_PIN, HIGH, 23000);
    if (dur == 0) return -1.0f;
    return dur * 0.0343f / 2.0f;
}

void setServoAngle(int angle) {
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;
    int duty = map(angle, 0, 180, SERVO_MIN_DUTY, SERVO_MAX_DUTY);
    ledcWrite(1, duty);
}

bool initCamera() {
    camera_config_t cfg = {};
    cfg.ledc_channel   = LEDC_CHANNEL_0;
    cfg.ledc_timer     = LEDC_TIMER_0;
    cfg.pin_d0         = Y2_GPIO_NUM;
    cfg.pin_d1         = Y3_GPIO_NUM;
    cfg.pin_d2         = Y4_GPIO_NUM;
    cfg.pin_d3         = Y5_GPIO_NUM;
    cfg.pin_d4         = Y6_GPIO_NUM;
    cfg.pin_d5         = Y7_GPIO_NUM;
    cfg.pin_d6         = Y8_GPIO_NUM;
    cfg.pin_d7         = Y9_GPIO_NUM;
    cfg.pin_xclk       = XCLK_GPIO_NUM;
    cfg.pin_pclk       = PCLK_GPIO_NUM;
    cfg.pin_vsync      = VSYNC_GPIO_NUM;
    cfg.pin_href       = HREF_GPIO_NUM;
    cfg.pin_sscb_sda   = SIOD_GPIO_NUM;
    cfg.pin_sscb_scl   = SIOC_GPIO_NUM;
    cfg.pin_pwdn       = PWDN_GPIO_NUM;
    cfg.pin_reset      = RESET_GPIO_NUM;
    cfg.xclk_freq_hz   = 20000000;
    cfg.pixel_format   = PIXFORMAT_RGB565;
    cfg.frame_size     = FRAMESIZE_QVGA;
    cfg.fb_count       = psramFound() ? 2 : 1;
    cfg.jpeg_quality   = 12;

    if (esp_camera_init(&cfg) != ESP_OK) {
        Serial.println("Camera init FAILED");
        return false;
    }
    sensor_t* s = esp_camera_sensor_get();
    if (s) {
        s->set_gain_ctrl(s, 1);
        s->set_exposure_ctrl(s, 1);
        s->set_awb_gain(s, 1);
        s->set_brightness(s, 1);
    }
    Serial.println("Camera OK (RGB565 QVGA)");
    return true;
}

void storeJPEGs(uint8_t* jpg1, size_t len1, uint8_t* jpg2, size_t len2) {
    if (!jpg1 || !jpg2 || len1 == 0 || len2 == 0) return;

    int slot = ring.head % RING_SZ;
    if (ring.v[slot]) {
        heap_caps_free(ring.b[slot]);
        heap_caps_free(ring.a[slot]);
        ring.v[slot] = false;
    }
    ring.b[slot] = (uint8_t*)heap_caps_malloc(len1, MALLOC_CAP_SPIRAM);
    ring.a[slot] = (uint8_t*)heap_caps_malloc(len2, MALLOC_CAP_SPIRAM);
    if (ring.b[slot] && ring.a[slot]) {
        memcpy(ring.b[slot], jpg1, len1);  ring.bl[slot] = len1;
        memcpy(ring.a[slot], jpg2, len2);  ring.al[slot] = len2;
        ring.v[slot] = true;
        ring.head++;
        ring.count = min(ring.count + 1, RING_SZ);
        Serial.printf("Stored in PSRAM slot %d\n", slot);
    } else {
        if (ring.b[slot]) heap_caps_free(ring.b[slot]);
        if (ring.a[slot]) heap_caps_free(ring.a[slot]);
    }
}

bool confirmWithCamera() {
    if (!cam_ok || !useCameraValidation) {
        return true;
    }

    camera_fb_t* f1 = esp_camera_fb_get();
    if (!f1) { Serial.println("Failed frame1"); return false; }
    delay(150);
    camera_fb_t* f2 = esp_camera_fb_get();
    if (!f2) { esp_camera_fb_return(f1); Serial.println("Failed frame2"); return false; }

    int changed = 0;
    int total   = (int)min(f1->len, f2->len);
    for (int i = 0; i < total; i += 4) {
        if (abs((int)f1->buf[i] - (int)f2->buf[i]) > 22) changed++;
    }
    float pct = (changed * 400.0f) / (float)total;
    bool detected = (pct >= VISUAL_PCT);
    Serial.printf("Visual diff: %.1f%%  %s\n", pct, detected ? "DETECTED" : "NO");

    if (detected) {
        uint8_t *j1 = nullptr, *j2 = nullptr;
        size_t l1 = 0, l2 = 0;
        bool ok1 = frame2jpg(f1, 82, &j1, &l1);
        bool ok2 = frame2jpg(f2, 82, &j2, &l2);
        if (ok1 && ok2) {
            storeJPEGs(j1, l1, j2, l2);
        }
        if (j1) free(j1);
        if (j2) free(j2);
    }

    esp_camera_fb_return(f1);
    esp_camera_fb_return(f2);
    return detected;
}

esp_err_t h_status(httpd_req_t* req) {
    const char* st = (sys_state == ST_IDLE) ? "IDLE" :
                     (sys_state == ST_CAL)  ? "CALIBRATING" : "ARMED";
    int pct = (sys_state == ST_CAL && BASELINE_N > 0) ?
              (calib_count * 100 / BASELINE_N) : 0;
    bool isRed = calibrated && current_cm > 1.0f && fabsf(current_cm - baseline_cm) > DETECT_CM;
    char json[450];
    snprintf(json, sizeof(json),
        "{\"state\":\"%s\",\"dist\":%.1f,\"base\":%.1f,"
        "\"alarm\":%s,\"det\":%d,\"cal\":%s,"
        "\"sd\":%s,\"cam\":%s,\"pct\":%d,\"snaps\":%d,\"ang\":%d,"
        "\"useCam\":%s,\"isRed\":%s}",
        st, current_cm, baseline_cm,
        alarm_active ? "true" : "false", detections,
        calibrated ? "true" : "false",
        sd_ok ? "true" : "false",
        cam_ok ? "true" : "false",
        pct, ring.count, servoAngle,
        useCameraValidation ? "true" : "false",
        isRed ? "true" : "false"
    );
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req, json, strlen(json));
}

esp_err_t h_cal(httpd_req_t* req) {
    sys_state = ST_CAL; calib_count = 0; calib_sum = 0.0f; calibrated = false; alarm_active = false;
    Serial.println("Calibration started");
    httpd_resp_send(req, "OK", 2);
    return ESP_OK;
}

esp_err_t h_arm(httpd_req_t* req) {
    if (!calibrated) {
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_send(req, "calibrate first", 15);
        return ESP_OK;
    }
    sys_state = ST_ARMED; alarm_active = false;
    Serial.println("ARMED");
    httpd_resp_send(req, "OK", 2);
    return ESP_OK;
}

esp_err_t h_disarm(httpd_req_t* req) {
    sys_state = ST_IDLE; alarm_active = false;
    Serial.println("DISARMED");
    httpd_resp_send(req, "OK", 2);
    return ESP_OK;
}

esp_err_t h_reset(httpd_req_t* req) {
    alarm_active = false;
    Serial.println("Alarm reset");
    httpd_resp_send(req, "OK", 2);
    return ESP_OK;
}

esp_err_t h_servo(httpd_req_t* req) {
    char query[32] = {};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        char val[8] = {};
        if (httpd_query_key_value(query, "a", val, sizeof(val)) == ESP_OK) {
            int a = atoi(val);
            if (a >= 0 && a <= 180) {
                servoAngle = a;
                setServoAngle(a);
                Serial.printf("Servo → %d°\n", a);
            }
        }
    }
    httpd_resp_send(req, "OK", 2);
    return ESP_OK;
}

esp_err_t h_toggleCam(httpd_req_t* req) {
    char query[32] = {};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        char val[8] = {};
        if (httpd_query_key_value(query, "en", val, sizeof(val)) == ESP_OK) {
            useCameraValidation = (val[0] == '1');
            Serial.printf("Camera validation: %s\n", useCameraValidation ? "ON" : "OFF");
        }
    }
    httpd_resp_send(req, "OK", 2);
    return ESP_OK;
}

esp_err_t h_snap(httpd_req_t* req) {
    char query[32] = {};
    int idx = 0; bool wantAfter = false;
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        char v[8] = {}; if (httpd_query_key_value(query, "i", v, sizeof(v)) == ESP_OK) idx = atoi(v) % RING_SZ;
        char d[4] = {}; if (httpd_query_key_value(query, "d", d, sizeof(d)) == ESP_OK) wantAfter = (d[0] == '1');
    }
    if (!ring.v[idx]) { httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "No snapshot"); return ESP_OK; }
    uint8_t* buf = wantAfter ? ring.a[idx] : ring.b[idx];
    size_t   len = wantAfter ? ring.al[idx] : ring.bl[idx];
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, (char*)buf, len);
}

const char HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>Tripwire Scope</title>
<style>
:root{--bg:#010c03;--s:#071509;--b:#0d3318;--g:#2aff5e;--gd:#165c2e;--gk:#0a2410;
  --r:#ff2222;--a:#ffaa00;--t:#a8ffbe;--m:#3a6648;}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent;margin:0;padding:0;}
body{background:var(--bg);color:var(--t);font-family:'Courier New',monospace;
  display:flex;flex-direction:column;align-items:center;padding:10px;gap:10px;}
.card{width:100%;background:var(--s);border:1px solid var(--b);border-radius:12px;}

.hdr{display:flex;align-items:center;justify-content:space-between;padding:14px 18px;}
.hdr h1{font-size:20px;font-weight:700;letter-spacing:.15em;color:var(--g);}
.hdr p{font-size:11px;color:var(--m);margin-top:2px;}
.pill{display:flex;align-items:center;gap:10px;font-size:17px;font-weight:700;}
.led{width:14px;height:14px;border-radius:50%;background:var(--r);box-shadow:0 0 8px var(--r);flex-shrink:0;}
.led.on{background:var(--g);box-shadow:0 0 14px var(--g);animation:bk .9s infinite;}
.led.cal{background:var(--a);box-shadow:0 0 12px var(--a);animation:bk .4s infinite;}
@keyframes bk{0%,100%{opacity:1;}50%{opacity:.1;}}

.alarm{width:100%;border-radius:12px;padding:24px;text-align:center;display:none;
  background:var(--r);animation:pr .35s infinite;}
.alarm.on{display:block;}
.alarm h2{font-size:34px;font-weight:700;color:#fff;}
.alarm p{font-size:15px;color:rgba(255,255,255,.9);margin-top:6px;}
@keyframes pr{0%,100%{opacity:1;}50%{opacity:.65;}}

.dc{padding:22px;text-align:center;}
.dc-l{font-size:13px;font-weight:700;letter-spacing:.25em;color:var(--m);}
.dc-n{font-size:96px;font-weight:700;line-height:1;color:var(--g);
  text-shadow:0 0 30px rgba(42,255,94,.3);}
.dc-n.hot{color:var(--r);text-shadow:0 0 30px rgba(255,34,34,.4);}
.dc-u{font-size:17px;font-weight:700;letter-spacing:.2em;color:var(--m);margin-top:4px;}
.dc-b{margin-top:14px;font-size:16px;color:var(--m);}
.dc-b b{color:var(--t);font-size:19px;}

.sc-in{padding:14px;display:flex;flex-direction:column;align-items:center;}
canvas{width:100%;max-width:380px;display:block;}
.sc-sub{font-size:12px;font-weight:700;letter-spacing:.12em;color:var(--m);margin-top:8px;}

.sv-in{padding:18px;}
.sv-in h2{font-size:12px;font-weight:700;letter-spacing:.18em;color:var(--m);
  text-transform:uppercase;margin-bottom:14px;}
.sv-row{display:flex;align-items:center;gap:14px;}
.sv-row input[type=range]{flex:1;-webkit-appearance:none;height:8px;
  background:var(--gk);border-radius:4px;outline:none;}
.sv-row input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;
  width:32px;height:32px;border-radius:50%;background:var(--g);
  cursor:pointer;box-shadow:0 0 12px var(--g);}
.sv-val{font-size:32px;font-weight:700;color:var(--g);min-width:70px;text-align:right;}
.sv-sub{font-size:11px;color:var(--m);margin-top:8px;}

.cam-card{width:100%;border:1px solid var(--b);border-radius:12px;overflow:hidden;
  background:#000;padding:20px;text-align:center;color:var(--m);font-size:16px;
  font-weight:700;letter-spacing:.1em;}
.cam-card span{color:var(--g);}

.cb-wrap{width:100%;display:none;}
.cb-wrap.on{display:block;}
.cb-in{padding:18px;}
.cb-t{font-size:14px;font-weight:700;color:var(--m);}
.bar-t{width:100%;height:16px;background:var(--gk);border-radius:8px;
  overflow:hidden;margin:12px 0 8px;}
.bar-f{height:100%;background:var(--g);border-radius:8px;
  transition:width .3s;box-shadow:0 0 10px var(--g);}

.btns{width:100%;display:flex;flex-direction:column;gap:10px;}
.btn{width:100%;padding:22px;border:none;border-radius:12px;
  font-family:'Courier New',monospace;font-weight:700;font-size:20px;
  letter-spacing:.07em;cursor:pointer;transition:transform .1s;}
.btn:active{transform:scale(.97);}
.btn:disabled{opacity:.35;cursor:not-allowed;}
.bc{background:var(--g);color:#011507;}
.ba{background:var(--r);color:#fff;}
.bd{background:var(--s);color:var(--t);border:2px solid var(--b);}
.br{background:var(--a);color:#140800;}

.stats{width:100%;display:grid;grid-template-columns:1fr 1fr;gap:10px;}
.st{border-radius:12px;padding:18px;}
.st-l{font-size:11px;font-weight:700;letter-spacing:.18em;color:var(--m);margin-bottom:6px;}
.st-v{font-size:30px;font-weight:700;color:var(--g);}
.st-v.r{color:var(--r);}.st-v.a{color:var(--a);}

.log-in{padding:16px;}
.log-in h2{font-size:12px;font-weight:700;letter-spacing:.18em;color:var(--m);
  text-transform:uppercase;margin-bottom:10px;}
.li{max-height:160px;overflow-y:auto;font-size:13px;font-weight:700;line-height:1.7;}
.li div{padding:2px 0;border-bottom:1px solid var(--gk);}
.ea{color:var(--r);}.eo{color:var(--g);}.ei{color:var(--m);}

.check{display:flex;align-items:center;gap:12px;padding:12px 18px;
  background:var(--gk);border-radius:10px;font-size:14px;font-weight:700;}
.check input[type=checkbox]{width:22px;height:22px;cursor:pointer;}
</style>
</head>
<body>

<div class="card hdr">
  <div><h1>TRIPWIRE SCOPE</h1><p>OFFLINE · 192.168.4.1</p></div>
  <div class="pill"><div class="led" id="led"></div><span id="st">IDLE</span></div>
</div>

<div class="alarm" id="alarm">
  <h2>⚠ INTRUSION ⚠</h2><p>Tap RESET ALARM to clear</p>
</div>

<div class="card dc">
  <div class="dc-l">DISTANCE</div>
  <div class="dc-n" id="dn">--</div>
  <div class="dc-u">CENTIMETERS</div>
  <div class="dc-b">Baseline: <b id="bt">not set</b></div>
</div>

<div class="card sc-in">
  <canvas id="scope" width="380" height="210"></canvas>
  <div class="sc-sub" id="scsub">FIXED BEAM · 90°</div>
</div>

<div class="card sv-in">
  <h2>Beam Angle</h2>
  <div class="sv-row">
    <input type="range" min="0" max="180" value="90" id="sl" oninput="slMv(this.value)">
    <div class="sv-val" id="sv">90°</div>
  </div>
  <div class="sv-sub">Set angle FIRST, then Calibrate</div>
</div>

<div class="cam-card">
  <span>● CAMERA READY</span><br>
  <small style="font-weight:400;opacity:.6;">(Live stream disabled for performance)</small>
</div>

<div class="card check">
  <label>Use camera to avoid false alarms</label>
  <input type="checkbox" id="camCheck" checked onchange="toggleCam(this.checked)">
</div>

<div class="card cb-wrap" id="cbw">
  <div class="cb-in">
    <div class="cb-t">Sampling — keep area clear</div>
    <div class="bar-t"><div class="bar-f" id="bf" style="width:0"></div></div>
    <div class="cb-t" id="cpct">0 %</div>
  </div>
</div>

<div class="btns">
  <button class="btn bc" onclick="doC()">CALIBRATE (after angle set)</button>
  <button class="btn ba" id="ba" onclick="doA()" disabled>ARM — HUNT MODE</button>
  <button class="btn bd" onclick="doD()">DISARM</button>
  <button class="btn br" onclick="doR()">RESET ALARM</button>
</div>

<div class="stats">
  <div class="card st"><div class="st-l">DETECTIONS</div><div class="st-v r" id="sdet">0</div></div>
  <div class="card st"><div class="st-l">STORAGE</div><div class="st-v" id="ssto">—</div></div>
  <div class="card st"><div class="st-l">CAMERA</div><div class="st-v" id="scam">—</div></div>
  <div class="card st"><div class="st-l">BASELINE</div><div class="st-v a" id="sbas">—</div></div>
</div>

<div class="card log-in">
  <h2>Event Log</h2>
  <div class="li" id="li"></div>
</div>

<script>
const cv=document.getElementById('scope'), cx=cv.getContext('2d');
const W=380,H=210,CX=190,CY=208,R=192,MAX=200;
let hist=[], curD=0, curA=90, ph=0;

function drawScope(){
  cx.clearRect(0,0,W,H);
  cx.save();
  cx.beginPath();cx.arc(CX,CY,R+8,-Math.PI,0);
  cx.lineTo(W,H+5);cx.lineTo(0,H+5);cx.closePath();cx.clip();
  for(let i=1;i<=5;i++){
    const rr=(R/5)*i;
    cx.strokeStyle=`rgba(42,255,94,${0.07+i*0.03})`; cx.lineWidth=1.5;
    cx.beginPath();cx.arc(CX,CY,rr,-Math.PI,0);cx.stroke();
    cx.fillStyle='rgba(168,255,190,.5)'; cx.font='bold 10px monospace';
    cx.fillText(Math.round(MAX/5*i)+'cm', CX+rr*0.05, CY-rr+11);
  }
  cx.strokeStyle='rgba(42,255,94,.07)'; cx.lineWidth=1;
  for(let a=0; a<=180; a+=30){
    const ra=-Math.PI+(a*Math.PI/180);
    cx.beginPath();cx.moveTo(CX,CY);
    cx.lineTo(CX+R*Math.cos(ra), CY+R*Math.sin(ra)); cx.stroke();
  }
  cx.fillStyle='rgba(168,255,190,.6)'; cx.font='bold 10px monospace';
  [0,45,90,135,180].forEach(a=>{
    const ra=-Math.PI+(a*Math.PI/180);
    cx.fillText(a+'°', CX+(R+15)*Math.cos(ra)-8, CY+(R+15)*Math.sin(ra)+4);
  });
  const now=performance.now();
  hist.forEach(h=>{
    const age=now-h.t; if(age>8000)return;
    const al=Math.max(0,1-age/8000);
    const fr=Math.min(h.d/MAX,1);
    const ra=-Math.PI+(h.a*Math.PI/180);
    const px=CX+R*fr*Math.cos(ra), py=CY+R*fr*Math.sin(ra);
    if(py>CY+2)return;
    cx.beginPath();
    cx.fillStyle=h.d<35?`rgba(255,34,34,${al})`:`rgba(42,255,94,${al*.8})`;
    cx.arc(px, py, h.d<35?6:4, 0, Math.PI*2); cx.fill();
  });
  const ra=-Math.PI+(curA*Math.PI/180);
  const gw=0.5+0.45*Math.sin(ph);
  cx.strokeStyle=`rgba(42,255,94,${gw})`; cx.lineWidth=3;
  cx.shadowColor='#2aff5e'; cx.shadowBlur=12;
  cx.beginPath();cx.moveTo(CX,CY);cx.lineTo(CX+R*Math.cos(ra), CY+R*Math.sin(ra));cx.stroke();
  cx.shadowBlur=0;
  if(curD>0){
    const fr=Math.min(curD/MAX,1);
    const px=CX+R*fr*Math.cos(ra), py=CY+R*fr*Math.sin(ra);
    if(py<=CY+2){
      const col=curD<35?'#ff2222':'#2aff5e';
      cx.shadowColor=col; cx.shadowBlur=22; cx.fillStyle=col;
      cx.beginPath();cx.arc(px,py,10,0,Math.PI*2);cx.fill();cx.shadowBlur=0;
    }
  }
  cx.restore();
  cx.strokeStyle='rgba(42,255,94,.45)'; cx.lineWidth=2;
  cx.beginPath();cx.moveTo(0,CY);cx.lineTo(W,CY);cx.stroke();
  ph+=0.08; requestAnimationFrame(drawScope);
}
drawScope();

let svT=null;
function slMv(v){
  document.getElementById('sv').textContent=v+'°';
  document.getElementById('scsub').textContent='FIXED BEAM · '+v+'°';
  curA=parseInt(v);
  clearTimeout(svT);
  svT=setTimeout(()=>{ fetch('/servo?a='+v); log('Servo → '+v+'°'); }, 300);
}

let userToggled = false;

function toggleCam(en){
  userToggled = true;
  fetch('/togglecam?en='+(en?1:0));
  log('Camera validation '+(en?'ON':'OFF'));
  setTimeout(() => { userToggled = false; }, 1000);
}

let alarmInt=null, ac=null;

function playAlarm() {
  try {
    if (!ac) ac = new (window.AudioContext || window.webkitAudioContext)();
    if (ac.state === 'suspended') ac.resume();
    function beep() {
      const o = ac.createOscillator();
      const g = ac.createGain();
      o.connect(g);
      g.connect(ac.destination);
      o.type = 'sawtooth';
      o.frequency.setValueAtTime(880, ac.currentTime);
      o.frequency.exponentialRampToValueAtTime(440, ac.currentTime + 0.2);
      g.gain.setValueAtTime(0.7, ac.currentTime);
      g.gain.exponentialRampToValueAtTime(0.001, ac.currentTime + 0.3);
      o.start();
      o.stop(ac.currentTime + 0.35);
    }
    beep();
    if (alarmInt) clearInterval(alarmInt);
    alarmInt = setInterval(beep, 700);
    if ('vibrate' in navigator) navigator.vibrate([300,150,300,150,600]);
  } catch(e) { console.log('Audio error', e); }
}

function stopAlarm() {
  if (alarmInt) { clearInterval(alarmInt); alarmInt = null; }
}

let wasAlarm=false;
async function poll(){
  try{
    const r=await fetch('/api/status', {cache:'no-store'});
    const d=await r.json();
    curD=d.dist; curA=d.ang;
    hist.push({t:performance.now(), d:curD, a:curA});
    if(hist.length>300) hist.shift();

    const dn=document.getElementById('dn');
    dn.textContent=curD>0 ? curD.toFixed(1) : '--';
    dn.className='dc-n' + (d.isRed==='true' ? ' hot' : '');
    document.getElementById('bt').textContent = d.cal ? d.base.toFixed(1)+' cm' : 'not set';
    document.getElementById('sbas').textContent = d.cal ? d.base.toFixed(0)+'cm' : '—';

    const led=document.getElementById('led');
    document.getElementById('st').textContent=d.state;
    led.className='led';
    if(d.state==='ARMED') led.classList.add('on');
    else if(d.state==='CALIBRATING') led.classList.add('cal');

    const cbw=document.getElementById('cbw');
    if(d.state==='CALIBRATING'){
      cbw.classList.add('on');
      document.getElementById('bf').style.width=d.pct+'%';
      document.getElementById('cpct').textContent=d.pct+' %';
    } else cbw.classList.remove('on');

    document.getElementById('ba').disabled = !d.cal || d.state==='CALIBRATING';
    document.getElementById('sdet').textContent = d.det;

    const ss=document.getElementById('ssto');
    ss.textContent = d.sd ? 'SD OK' : 'PSRAM';
    ss.className='st-v' + (d.sd ? '' : ' a');
    const sc=document.getElementById('scam');
    sc.textContent = d.cam ? 'OK' : 'ERR';
    sc.className='st-v' + (d.cam ? '' : ' r');

    if (!userToggled) {
        const cb = document.getElementById('camCheck');
        if (cb.checked !== (d.useCam === 'true')) cb.checked = (d.useCam === 'true');
    }

    if(d.alarm){
      document.getElementById('alarm').classList.add('on');
      if(!wasAlarm){ playAlarm(); log('⚠ INTRUSION CONFIRMED','ea'); }
    } else {
      document.getElementById('alarm').classList.remove('on');
      if(wasAlarm) stopAlarm();
    }
    wasAlarm = d.alarm;

    const sl=document.getElementById('sl');
    if(Math.abs(parseInt(sl.value)-d.ang)>2){
      sl.value=d.ang;
      document.getElementById('sv').textContent=d.ang+'°';
    }
  } catch(e){}
  setTimeout(poll, 400);
}
poll();

function log(m, c='ei'){
  const d=document.createElement('div'), t=new Date().toLocaleTimeString();
  d.textContent='['+t+'] '+m; d.className=c;
  const l=document.getElementById('li'); l.prepend(d);
  while(l.children.length>50) l.removeChild(l.lastChild);
}
async function doC(){ await fetch('/calibrate'); log('Calibrating — clear area'); }
async function doA(){ const r=await fetch('/arm'); r.ok ? log('ARMED','eo') : log('Calibrate first','ea'); }
async function doD(){ await fetch('/disarm'); log('Disarmed'); }
async function doR(){ await fetch('/reset-alarm'); log('Alarm cleared'); }
</script>
</body>
</html>
)HTML";

esp_err_t h_index(httpd_req_t* req) {
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req, HTML, HTTPD_RESP_USE_STRLEN);
}

void startServer() {
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = 80;
    cfg.max_uri_handlers = 14;
    cfg.stack_size = 8192;
    httpd_handle_t srv = NULL;
    if (httpd_start(&srv, &cfg) != ESP_OK) {
        Serial.println("Server start FAILED");
        return;
    }
    const httpd_uri_t uris[] = {
        {"/",            HTTP_GET, h_index,     NULL},
        {"/api/status",  HTTP_GET, h_status,    NULL},
        {"/calibrate",   HTTP_GET, h_cal,       NULL},
        {"/arm",         HTTP_GET, h_arm,       NULL},
        {"/disarm",      HTTP_GET, h_disarm,    NULL},
        {"/reset-alarm", HTTP_GET, h_reset,     NULL},
        {"/servo",       HTTP_GET, h_servo,     NULL},
        {"/snap",        HTTP_GET, h_snap,      NULL},
        {"/togglecam",   HTTP_GET, h_toggleCam, NULL},
    };
    for (const auto& u : uris) httpd_register_uri_handler(srv, &u);
    Serial.println("Server: http://192.168.4.1");
}

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n=== TRIPWIRE SCOPE FINAL (servo GPIO2, no SD) ===");

    pinMode(TRIG_PIN, OUTPUT);
    pinMode(ECHO_PIN, INPUT);

    ledcSetup(1, 50, 16);
    ledcAttachPin(SERVO_PIN, 1);
    setServoAngle(90);
    Serial.println("Servo: PWM ready on GPIO2 (ch1) – at 90°");
    delay(2000);

    cam_ok = initCamera();
    Serial.printf("Camera: %s\n", cam_ok ? "OK" : "FAIL");

    sd_ok = false;
    Serial.println("SD: disabled (GPIO2 used for servo)");

    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    Serial.printf("AP: %s | IP: %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());

    startServer();
    Serial.println("Ready - connect to TripwireScope");
    Serial.println("Set servo angle, Calibrate, Arm.");
}

void loop() {
    unsigned long now = millis();
    if (now - last_poll >= (unsigned long)POLL_MS) {
        last_poll = now;

        float d = readCM();
        if (d > 1.0f && d < 400.0f) current_cm = d;
        else current_cm = 0.0f;

        if (sys_state == ST_CAL) {
            if (current_cm > 5.0f) {
                calib_sum += current_cm;
                calib_count++;
                Serial.printf("Calib %d/%d: %.1f cm\n", calib_count, BASELINE_N, current_cm);
            }
            if (calib_count >= BASELINE_N) {
                baseline_cm = calib_sum / (float)calib_count;
                calibrated = true;
                sys_state = ST_IDLE;
                Serial.printf("✅ CALIBRATED: baseline = %.1f cm\n", baseline_cm);
                Serial.printf("Threshold: ±%.1f cm\n", DETECT_CM);
            }
        }
        else if (sys_state == ST_ARMED && calibrated && !alarm_active && current_cm > 1.0f) {
            float dev = fabsf(current_cm - baseline_cm);
            if (dev > DETECT_CM) {
                Serial.printf("⚠ Sensor dev: %.1f cm (threshold %.1f)\n", dev, DETECT_CM);
                if (confirmWithCamera()) {
                    alarm_active = true;
                    detections++;
                    Serial.printf("🚨 DETECTION #%d at %.1f cm\n", detections, current_cm);
                } else {
                    Serial.println("Camera didn't confirm - false positive avoided");
                }
            }
        }
    }
    delay(5);
}