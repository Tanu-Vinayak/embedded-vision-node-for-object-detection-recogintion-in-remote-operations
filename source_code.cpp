#include "esp_camera.h"
#include <WiFi.h>
#include <WebServer.h>

// --- Network Configuration ---
const char* ssid = "Keshav__";
const char* password = "123456788";

#define BUTTON_PIN 13

// Bounding box macro safely protecting VGA array boundaries (640x480)
#define DRAW_PIXEL(x, y, w, color) if(x >= 0 && x < w && y >= 0 && y < 480) globalRGB565Buffer[y * w + x] = color;

// Physical Bottle Context (Meters)
float targetHeight = 0.25; 
float targetWidth = 0.08;  
float targetDistance = 3.0; 
float pixelsOnTargetX = 0.0;
float pixelsOnTargetY = 0.0;
float pixelsCritical = 0.0;

// FIX: Vertical adjustment offset to push the blind tracking box down onto the bottle
int targetCenterOffsetY = 80; 

uint16_t* globalRGB565Buffer = NULL;
int masterWidth = 0;
int masterHeight = 0;
size_t masterLen = 0;

// Hardware Mappings for ESP32-CAM
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

WebServer server(80);

const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE HTML><html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>VGA High-Resolution DRI Tracker</title>
  <style>
    body { font-family: 'Courier New', monospace; text-align: center; background: #0b0c10; color: #66fcf1; padding: 20px; margin: 0; }
    .box { background: #1f2833; padding: 30px; border-radius: 4px; max-width: 1100px; margin: 20px auto; box-shadow: 0 0 20px rgba(102,252,241,0.2); border: 1px solid #45f3ff; }
    h2 { color: #fff; letter-spacing: 2px; margin-top: 0; text-transform: uppercase; }
    .panel { display: flex; flex-wrap: wrap; gap: 20px; justify-content: center; margin-bottom: 25px; background: #0b0c10; padding: 20px; border-radius: 4px; border: 1px solid #1f2833; }
    .input-field { display: flex; flex-direction: column; text-align: left; }
    label { font-size: 11px; text-transform: uppercase; color: #c5a059; margin-bottom: 6px; font-weight: bold; }
    input { background: #1f2833; border: 1px solid #66fcf1; color: #fff; padding: 10px; width: 140px; text-align: center; font-size: 14px; }
    .btn { padding: 10px 24px; background: #66fcf1; color: #0b0c10; font-weight: bold; border: none; cursor: pointer; transition: 0.2s; height: 43px; margin-top: 20px; }
    .btn:hover { background: #45f3ff; box-shadow: 0 0 10px #66fcf1; }
    .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(240px, 1fr)); gap: 15px; margin-top: 25px; }
    .card { background: #0b0c10; border: 1px solid #1f2833; padding: 15px; border-radius: 2px; text-align: center; position: relative; }
    .card.pass { border-top: 4px solid #45f3ff; }
    .card.fail { border-top: 4px solid #ff4a4a; }
    h4 { margin: 0 0 10px 0; font-size: 13px; color: #fff; letter-spacing: 1px; }
    img { width: 100%; height: 190px; object-fit: contain; background: #000; border: 1px solid #1f2833; }
    .telemetry { text-align: left; background: #000; padding: 20px; border-left: 4px solid #66fcf1; margin: 20px 0; font-size: 13px; color: #85f5ff; line-height: 1.6; }
    .badge { display: inline-block; padding: 6px 12px; font-size: 11px; font-weight: bold; margin-top: 12px; width: 85%; }
    .badge.pass { background: rgba(69,243,255,0.15); color: #45f3ff; border: 1px solid #45f3ff; }
    .badge.fail { background: rgba(255,74,74,0.15); color: #ff4a4a; border: 1px solid #ff4a4a; }
  </style>
</head>
<body>
  <div class="box">
    <h2>// DRI VGA RANGE MATRIX ENGINE //</h2>
    <p style="color:#a9b2c3; font-size:13px; margin-bottom: 25px;">Upgraded VGA Resolution Array (640x480) — IFOV Tightened to 0.305 mrad/px</p>
    
    <form action="/update" method="GET" class="panel">
      <div class="input-field">
        <label>Target Height (m)</label>
        <input type="number" name="h" step="0.01" value="%HEIGHT%">
      </div>
      <div class="input-field">
        <label>Target Width (m)</label>
        <input type="number" name="w" step="0.01" value="%WIDTH%">
      </div>
      <div class="input-field">
        <label>Range to Target (m)</label>
        <input type="number" name="d" step="0.1" value="%DIST%">
      </div>
      <input type="submit" class="btn" value="RUN TARGET ANALYSIS">
    </form>

    <div class="telemetry">
      <strong>VGA OPTICAL TELEMETRY MATRIX:</strong><br>
      &gt; Sensor Mode        : VGA (640x480) High-Fidelity Capture Profile<br>
      &gt; Optic Density (IFOV): <span style="color:#66fcf1;">0.305 mrad/px</span> (Enhanced Target Resolution)<br>
      &gt; Spatial Footprint   : %PXTARGET_W% px Horizontal x %PXTARGET_H% px Vertical<br>
      &gt; Critical Resolution : <span style="color:#fff; font-weight:bold;">%PXTARGET% Resolvable Pixels</span> across target width.
    </div>

    <div class="grid">
      <div class="card pass">
        <h4>[01] OPTICAL FEED (VGA WIDE)</h4>
        <img src="/img_stream?mode=orig&t=%RAND%">
        <div class="badge pass">RAW DATA ACQUISITION</div>
      </div>
      <div class="card %DET_STAT%">
        <h4>[02] DETECTION CRITERIA</h4>
        <img src="/img_stream?mode=detect&t=%RAND%">
        <div class="badge %DET_STAT%">REQ: 2.0 PX | %DET_BADGE%</div>
      </div>
      <div class="card %REC_STAT%">
        <h4>[03] RECOGNITION CRITERIA</h4>
        <img src="/img_stream?mode=recognize&t=%RAND%">
        <div class="badge %REC_STAT%">REQ: 8.0 PX | %REC_BADGE%</div>
      </div>
      <div class="card %ID_STAT%">
        <h4>[04] IDENTIFICATION CRITERIA</h4>
        <img src="/img_stream?mode=identify&t=%RAND%">
        <div class="badge %ID_STAT%">REQ: 12.8 PX | %ID_BADGE%</div>
      </div>
    </div>
  </div>
</body>
</html>
)rawliteral";

String processor(const String& var) {
  float targetAngleW = (targetWidth / targetDistance) * 1000.0;
  float targetAngleH = (targetHeight / targetDistance) * 1000.0;
  pixelsOnTargetX = targetAngleW / 0.3055;
  pixelsOnTargetY = targetAngleH / 0.3055;
  pixelsCritical = min(pixelsOnTargetX, pixelsOnTargetY);

  if (var == "HEIGHT") return String(targetHeight, 2);
  if (var == "WIDTH") return String(targetWidth, 2);
  if (var == "DIST") return String(targetDistance, 1);
  if (var == "PXTARGET_W") return String(pixelsOnTargetX, 1);
  if (var == "PXTARGET_H") return String(pixelsOnTargetY, 1);
  if (var == "PXTARGET") return String(pixelsCritical, 1);
  if (var == "DET_STAT") return (pixelsCritical >= 2.0) ? "pass" : "fail";
  if (var == "DET_BADGE") return (pixelsCritical >= 2.0) ? "RESOLVED (BLOB)" : "UNRESOLVED";
  if (var == "REC_STAT") return (pixelsCritical >= 8.0) ? "pass" : "fail";
  if (var == "REC_BADGE") return (pixelsCritical >= 8.0) ? "RESOLVED (SHAPE)" : "UNRESOLVED";
  if (var == "ID_STAT") return (pixelsCritical >= 12.8) ? "pass" : "fail";
  if (var == "ID_BADGE") return (pixelsCritical >= 12.8) ? "RESOLVED (OBJECT)" : "UNRESOLVED";
  if (var == "RAND") return String(random(1000, 9999));
  return String();
}

String compileHtmlTemplate() {
  String html = String(index_html);
  String tokens[] = {"HEIGHT", "WIDTH", "DIST", "PXTARGET_W", "PXTARGET_H", "PXTARGET", "DET_STAT", "DET_BADGE", "REC_STAT", "REC_BADGE", "ID_STAT", "ID_BADGE", "RAND"};
  for (String token : tokens) {
    html.replace("%" + token + "%", processor(token));
  }
  return html;
}

void captureMasterColorFrame() {
  camera_fb_t * fb = esp_camera_fb_get();
  if(!fb) { Serial.println("VGA FPA Frame Capture Fault."); return; }

  if (globalRGB565Buffer == NULL) {
    globalRGB565Buffer = (uint16_t*)ps_malloc(640 * 480 * sizeof(uint16_t));
  }

  if (globalRGB565Buffer) {
    masterWidth = fb->width;
    masterHeight = fb->height;
    masterLen = fb->len;
    memcpy(globalRGB565Buffer, fb->buf, fb->len);

    int centerX = masterWidth / 2;
    // FIX: Shift tracking box center down by our offset factor
    int centerY = (masterHeight / 2) + targetCenterOffsetY; 
    
    int boxW = constrain((int)pixelsOnTargetX, 20, 320);
    int boxH = constrain((int)pixelsOnTargetY, 20, 360);
    
    int startX = centerX - (boxW / 2);
    int startY = centerY - (boxH / 2);
    int endX = startX + boxW;
    int endY = startY + boxH;

    uint16_t trackingColor = 0xF800; // Red

    for(int x = startX; x <= endX; x++) { DRAW_PIXEL(x, startY, masterWidth, trackingColor); DRAW_PIXEL(x, endY, masterWidth, trackingColor); }
    for(int y = startY; y <= endY; y++) { DRAW_PIXEL(startX, y, masterWidth, trackingColor); DRAW_PIXEL(endX, y, masterWidth, trackingColor); }
  }
  esp_camera_fb_return(fb);
}

void generateAndStreamJpg() {
  if (globalRGB565Buffer == NULL) {
    server.send(500, "text/plain", "Buffer Fault");
    return;
  }

  String mode = "orig";
  if (server.hasArg("mode")) mode = server.arg("mode");

  int outW = 140;
  int outH = 140;
  
  int centerX = masterWidth / 2;
  // FIX: Crop logic now centers correctly around the shifted target center offset
  int centerY = (masterHeight / 2) + targetCenterOffsetY; 

  int cropW = constrain((int)pixelsOnTargetX * 2, 40, 320);
  int cropH = constrain((int)pixelsOnTargetY * 2, 40, 320);
  int cropX = centerX - (cropW / 2);
  int cropY = centerY - (cropH / 2);

  uint16_t* localProcessingWindow = NULL;

  if (mode == "orig") {
    outW = masterWidth;
    outH = masterHeight;
    localProcessingWindow = globalRGB565Buffer;
  } 
  else {
    localProcessingWindow = (uint16_t*)ps_malloc(outW * outH * sizeof(uint16_t));
    if (!localProcessingWindow) { server.send(500, "text/plain", "OOM Frame Handler"); return; }

    // FIX: Optimized downsampling limits to create distinct blur states on high res VGA imagery
    int pixelationFactor = 1;
    if (mode == "detect") {
      pixelationFactor = constrain((int)(120.0 / pixelsCritical), 6, 32); 
    } else if (mode == "recognize") {
      pixelationFactor = constrain((int)(40.0 / pixelsCritical), 3, 12);  
    } else if (mode == "identify") {
      pixelationFactor = 1; 
    }

    for (int y = 0; y < outH; y++) {
      int effectiveY = (y / pixelationFactor) * pixelationFactor;
      int srcY = cropY + (effectiveY * cropH) / outH;
      srcY = constrain(srcY, 0, masterHeight - 1);

      for (int x = 0; x < outW; x++) {
        int effectiveX = (x / pixelationFactor) * pixelationFactor;
        int srcX = cropX + (effectiveX * cropW) / outW;
        srcX = constrain(srcX, 0, masterWidth - 1);

        localProcessingWindow[y * outW + x] = globalRGB565Buffer[srcY * masterWidth + srcX];
      }
    }
  }

  uint8_t* outJpgBuf = NULL;
  size_t outJpgLen = 0;
  size_t bufferSizeInBytes = (size_t)outW * (size_t)outH * 2;
  
  bool encoded = fmt2jpg((uint8_t*)localProcessingWindow, bufferSizeInBytes, outW, outH, PIXFORMAT_RGB565, 8, &outJpgBuf, &outJpgLen);

  if (mode != "orig") {
    free(localProcessingWindow);
  }

  if (encoded) {
    server.sendHeader("Content-Disposition", "inline; filename=stream.jpg");
    server.setContentLength(outJpgLen);
    server.send(200, "image/jpeg", "");
    server.client().write((const uint8_t*)outJpgBuf, outJpgLen);
    free(outJpgBuf);
  } else {
    server.send(500, "text/plain", "JPEG Codec Error");
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  if (!psramInit()) { Serial.println("FPA PSRAM Crash."); while(1); }

  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0; config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM; config.pin_d1 = Y3_GPIO_NUM; config.pin_d2 = Y4_GPIO_NUM; config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM; config.pin_d5 = Y7_GPIO_NUM; config.pin_d6 = Y8_GPIO_NUM; config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM; config.pin_pclk = PCLK_GPIO_NUM; config.pin_href = HREF_GPIO_NUM; config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM; config.pin_sscb_scl = SIOC_GPIO_NUM; config.pin_pwdn = PWDN_GPIO_NUM; config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  
  config.pixel_format = PIXFORMAT_RGB565; 
  config.frame_size = FRAMESIZE_VGA; 
  config.jpeg_quality = 6;               
  config.fb_count = 1;
  config.fb_location = CAMERA_FB_IN_PSRAM;

  if (esp_camera_init(&config) != ESP_OK) { Serial.println("Camera Setup Error"); return; }

  sensor_t * s = esp_camera_sensor_get();
  if (s) {
    s->set_brightness(s, 1);       
    s->set_contrast(s, 2);         
    s->set_sharpness(s, 2);        
    s->set_denoise(s, 1);          
    s->set_bpc(s, 1);              
    s->set_wpc(s, 1);              
  }

  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.printf("\nTracking Mainframe Live: http://%s\n", WiFi.localIP().toString().c_str());

  server.on("/", HTTP_GET, [](){
    server.send(200, "text/html", compileHtmlTemplate());
  });

  server.on("/update", HTTP_GET, [](){
    if (server.hasArg("h")) targetHeight = server.arg("h").toFloat();
    if (server.hasArg("w")) targetWidth = server.arg("w").toFloat();
    if (server.hasArg("d")) targetDistance = server.arg("d").toFloat();
    
    captureMasterColorFrame(); 
    server.sendHeader("Location", "/");
    server.send(303);
  });

  server.on("/img_stream", HTTP_GET, [](){
    generateAndStreamJpg();
  });

  server.begin();
  captureMasterColorFrame(); 
}

void loop() {
  server.handleClient();
  
  if (digitalRead(BUTTON_PIN) == LOW) {
    delay(50);
    if (digitalRead(BUTTON_PIN) == LOW) {
      captureMasterColorFrame();
      while(digitalRead(BUTTON_PIN) == LOW);
    }
  }
}
