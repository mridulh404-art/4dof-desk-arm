/*
  4 DOF arm - ESP32 servo controller
  ----------------------------------
  The control page (web\index.html) sends the 5 servo angles over WiFi; this sketch moves the
  servos to them smoothly, with a speed limit, so the arm never jumps.

  Board   : any ESP32 dev board (Arduino IDE: "ESP32 Dev Module")
  Library : ESP32Servo  (Arduino IDE -> Tools -> Manage Libraries -> search "ESP32Servo")

  Wiring (signal wires; servo power from a separate 6 V 5 A supply, NOT from the ESP32):
     base MG996R      -> GPIO 13
     shoulder MG996R  -> GPIO 14
     elbow MG996R     -> GPIO 27
     wrist SG90       -> GPIO 26
     gripper SG90     -> GPIO 25
     supply GND  <->  ESP32 GND   (grounds MUST be connected)
     1000 uF capacitor across the servo supply

  HTTP commands (all return JSON):
     /state                      current angles
     /set?a=b,s,e,w,g&v=60       new target angles (deg 0..180), v = speed 20..100 %
     /home                       go to the home pose
     /stop                       servos go limp (emergency stop)
     /                           small built-in slider page (works from a phone too)
*/
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <ESP32Servo.h>

// ------------------------------------------------------------------ change these
const char *WIFI_SSID = "YOUR_WIFI_NAME";
const char *WIFI_PASS = "YOUR_WIFI_PASSWORD";
// ------------------------------------------------------------------

const int N = 5;
const char *NAME[N]   = {"base", "shoulder", "elbow", "wrist", "gripper"};
const int PIN[N]      = {13, 14, 27, 26, 25};
const int US_MIN[N]   = {500, 500, 500, 500, 500};      // pulse at 0 deg   (adjust if a servo buzzes at the ends)
const int US_MAX[N]   = {2500, 2500, 2500, 2400, 2400}; // pulse at 180 deg
const float HOME[N]   = {90, 90, 75, 90, 90};           // = MATLAB home pose [0 90 -90 0] + offsets, gripper middle
const float MAX_DPS[N] = {90, 70, 90, 180, 180};        // top speed at 100 % (deg/s)

Servo servo[N];
float cur[N], tgt[N];
float speedPct = 60;
bool attached = false;
unsigned long lastStep = 0, lastCmd = 0;
WebServer server(80);

void attachAll() {
  if (attached) return;
  for (int i = 0; i < N; i++) {
    servo[i].setPeriodHertz(50);
    servo[i].attach(PIN[i], US_MIN[i], US_MAX[i]);
    servo[i].write((int)round(cur[i]));
  }
  attached = true;
}

void detachAll() {
  for (int i = 0; i < N; i++) servo[i].detach();
  attached = false;
  for (int i = 0; i < N; i++) tgt[i] = cur[i];
}

void writeServo(int i) {
  int us = US_MIN[i] + (int)((US_MAX[i] - US_MIN[i]) * cur[i] / 180.0f + 0.5f);
  servo[i].writeMicroseconds(us);
}

String stateJson() {
  String s = "{\"name\":\"4dof-arm\",\"attached\":" + String(attached ? "true" : "false") + ",\"speed\":" + String(speedPct, 0) + ",\"angles\":[";
  for (int i = 0; i < N; i++) s += String(cur[i], 1) + (i < N - 1 ? "," : "");
  s += "],\"targets\":[";
  for (int i = 0; i < N; i++) s += String(tgt[i], 1) + (i < N - 1 ? "," : "");
  return s + "]}";
}

void reply(const String &body, int code = 200) {
  server.sendHeader("Access-Control-Allow-Origin", "*");      // the control page runs on the laptop
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", body);
}

void handleSet() {
  if (server.hasArg("a")) {
    String a = server.arg("a");
    float v[N]; int n = 0, start = 0;
    for (int k = 0; k <= (int)a.length() && n < N; k++) {
      if (k == (int)a.length() || a[k] == ',') { v[n++] = a.substring(start, k).toFloat(); start = k + 1; }
    }
    if (n != N) { reply("{\"error\":\"need 5 angles\"}", 400); return; }
    for (int i = 0; i < N; i++) tgt[i] = constrain(v[i], 0, 180);
  }
  if (server.hasArg("v")) speedPct = constrain(server.arg("v").toFloat(), 10, 100);
  attachAll();
  lastCmd = millis();
  reply(stateJson());
}

const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html><head><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Arm</title><style>body{font:16px system-ui;margin:16px;max-width:520px}label{display:block;margin-top:14px;font-weight:600}
input{width:100%}button{font:inherit;padding:10px 14px;margin:14px 6px 0 0;border-radius:8px;border:1px solid #ccc}
.stop{background:#c0392b;color:#fff;border:0;font-weight:700}</style></head><body>
<h2>4 DOF arm</h2><p>Servo angles (0-180). For the 3D control page use the laptop.</p><div id=s></div>
<button onclick="go('/home')">Home</button><button class=stop onclick="go('/stop')">STOP</button>
<script>
const n=['Base','Shoulder','Elbow','Wrist','Gripper'];let a=[90,90,75,90,90],t=0;
fetch('/state').then(r=>r.json()).then(j=>{a=j.angles;draw()});
function draw(){s.innerHTML=n.map((x,i)=>`<label>${x} <span id=v${i}>${a[i]|0}</span>&deg;</label><input type=range min=0 max=180 value=${a[i]} oninput="a[${i}]=+this.value;v${i}.textContent=this.value;send()">`).join('')}
function send(){clearTimeout(t);t=setTimeout(()=>fetch('/set?a='+a.join(',')+'&v=50'),60)}
function go(p){fetch(p).then(r=>r.json()).then(j=>{a=j.targets;draw()})}
</script></body></html>)HTML";

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < N; i++) { cur[i] = HOME[i]; tgt[i] = HOME[i]; }
  ESP32PWM::allocateTimer(0); ESP32PWM::allocateTimer(1); ESP32PWM::allocateTimer(2); ESP32PWM::allocateTimer(3);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("WiFi");
  while (WiFi.status() != WL_CONNECTED) { delay(400); Serial.print("."); }
  Serial.println();
  Serial.print("Arm ready. Type this address into the control page:  ");
  Serial.println(WiFi.localIP());
  if (MDNS.begin("arm")) Serial.println("(or use  arm.local )");

  server.on("/", []() { server.send_P(200, "text/html", PAGE); });
  server.on("/state", []() { reply(stateJson()); });
  server.on("/set", handleSet);
  server.on("/home", []() { for (int i = 0; i < N; i++) tgt[i] = HOME[i]; attachAll(); reply(stateJson()); });
  server.on("/stop", []() { detachAll(); reply(stateJson()); });
  server.onNotFound([]() { reply("{\"error\":\"unknown\"}", 404); });
  server.begin();
  // Servos stay limp until the first command. The first command first holds the HOME pose,
  // so put the arm roughly at home (arm up, forearm forward) before you start.
}

void loop() {
  server.handleClient();
  unsigned long now = millis();
  if (now - lastStep >= 10) {                       // 100 Hz smooth motion towards the targets
    float dt = (now - lastStep) / 1000.0f;
    lastStep = now;
    if (attached) {
      for (int i = 0; i < N; i++) {
        float step = MAX_DPS[i] * speedPct / 100.0f * dt;
        float d = tgt[i] - cur[i];
        if (fabs(d) > 0.01f) {
          cur[i] += constrain(d, -step, step);
          writeServo(i);
        }
      }
    }
  }
}
