#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Adafruit_PWMServoDriver.h>
#include "config.h"
#include "kinematics.h"
#include "sensors.h"
#include "arm_6dof.h"

Adafruit_PWMServoDriver pcaLegs(PCA_LEGS_ADDR);
Adafruit_PWMServoDriver pcaArm(PCA_ARM_ADDR);
VL53L1X tofLeft;
VL53L1X tofRight;
WebServer server(80);

float legOffsetDeg[12] = {0};

enum RobotMode { MODE_STAND = 0, MODE_SIT = 1, MODE_WALK = 2, MODE_AUTO = 3 };
RobotMode currentMode = MODE_STAND;
float cmdVx = 0.0f;
float cmdYaw = 0.0f;
float walkTimeSec = 0.0f;

void writeServoDeg(Adafruit_PWMServoDriver& driver, uint8_t ch, float deg) {
    if (deg < 0.0f) deg = 0.0f;
    if (deg > 180.0f) deg = 180.0f;
    uint16_t us = (uint16_t)(SERVO_MIN_US + (deg / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US));
    driver.writeMicroseconds(ch, us);
}

void applyLegPose(const float geomDeg[12]) {
    for (int ch = 0; ch < 12; ++ch) {
        float servoDeg = LEG_ZERO_DEG[ch] + LEG_DIR[ch] * geomDeg[ch] + legOffsetDeg[ch];
        writeServoDeg(pcaLegs, ch, servoDeg);
    }
}

void applyArmPose() {
    for (int ch = 0; ch < 6; ++ch) {
        writeServoDeg(pcaArm, ch, armCtrl.current[ch]);
    }
}

float readBatteryVoltage() {
    int raw = analogRead(BAT_ADC_PIN);
    float v_adc = (raw / 4095.0f) * 3.3f;
    return v_adc * (127.0f / 27.0f);
}

// Logic tu hanh: ne vat can bang 2x VL53L1X & tuong tac nguoi bang LD2410B
void computeAutoBehavior() {
    uint16_t dL = sensors.distLeftMm;
    uint16_t dR = sensors.distRightMm;

    if (dL < 220 && dR < 220) {
        // Bi chan ca 2 ben -> lui nhe va quay phai
        cmdVx = -18.0f;
        cmdYaw = +0.8f;
    } else if (dL < 300) {
        // Vat can ben Trai -> re Phai
        cmdVx = 10.0f;
        cmdYaw = +0.85f;
    } else if (dR < 300) {
        // Vat can ben Phai -> re Trai
        cmdVx = 10.0f;
        cmdYaw = -0.85f;
    } else if (sensors.humanDetected && sensors.humanDistCm > 0 && sensors.humanDistCm < 60) {
        // Co nguoi o gan (< 60cm) -> dung lai chao
        cmdVx = 0.0f;
        cmdYaw = 0.0f;
    } else {
        // Duong thoang -> di tien
        cmdVx = 28.0f;
        cmdYaw = 0.0f;
    }
}

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html lang="vi"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32-S3 Robot Dog 12-DOF</title>
<style>
body{font-family:sans-serif;background:#0f172a;color:#e2e8f0;margin:0;padding:14px;text-align:center}
h2{color:#38bdf8;margin-bottom:4px}
.card{background:#1e293b;border-radius:12px;padding:14px;margin:10px auto;max-width:440px}
.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:8px}
button{background:#0284c7;color:#fff;border:none;border-radius:8px;padding:11px;font-size:14px;font-weight:700;cursor:pointer}
button.stop{background:#dc2626} button.pose{background:#475569} button.auto{background:#16a34a}
.row{display:flex;align-items:center;gap:8px;margin:6px 0;font-size:13px}
.row input{flex:1}
#info{font-size:13px;color:#94a3b8;margin:6px 0}
</style></head><body>
<h2>DIY Robot Dog 12-DOF + 6-DOF Arm</h2>
<div id="info">Pin: -- V | ToF L/R: --/-- mm | Người: --</div>
<div class="card">
  <b>Điều khiển Di chuyển &amp; Tự hành</b>
  <div class="grid">
    <div></div><button onclick="cmd('fwd')">Tiến</button><div></div>
    <button onclick="cmd('left')">Quay Trái</button>
    <button class="stop" onclick="cmd('stop')">DỪNG</button>
    <button onclick="cmd('right')">Quay Phải</button>
    <div></div><button onclick="cmd('back')">Lùi</button><div></div>
  </div>
  <div class="grid" style="grid-template-columns:1fr 1fr 1fr;margin-top:10px">
    <button class="pose" onclick="cmd('stand')">Đứng</button>
    <button class="pose" onclick="cmd('sit')">Ngồi</button>
    <button class="auto" onclick="cmd('auto')">Tự hành (AUTO)</button>
  </div>
</div>
<div class="card">
  <b>Cánh tay 6-DOF (PCA9685 #2 - 0x41)</b>
  <div class="grid" style="grid-template-columns:1fr 1fr;margin-bottom:8px">
    <button class="auto" onclick="cmd('pick')">Gắp đồ tự động</button>
    <button class="pose" onclick="cmd('armhome')">Thu tay gọn</button>
  </div>
  <div class="row"><span>Base</span><input type="range" min="0" max="180" value="90" oninput="arm(0,this.value)"></div>
  <div class="row"><span>Shoulder</span><input type="range" min="15" max="165" value="140" oninput="arm(1,this.value)"></div>
  <div class="row"><span>Elbow</span><input type="range" min="15" max="165" value="150" oninput="arm(2,this.value)"></div>
  <div class="row"><span>Wrist P</span><input type="range" min="0" max="180" value="90" oninput="arm(3,this.value)"></div>
  <div class="row"><span>Wrist R</span><input type="range" min="0" max="180" value="90" oninput="arm(4,this.value)"></div>
  <div class="row"><span>Gripper</span><input type="range" min="20" max="140" value="40" oninput="arm(5,this.value)"></div>
</div>
<script>
function cmd(c){fetch('/cmd?c='+c);}
function arm(j,v){fetch('/arm?j='+j+'&v='+v);}
setInterval(()=>fetch('/status').then(r=>r.text()).then(t=>document.getElementById('info').innerText=t),500);
</script></body></html>
)rawliteral";

void setupWeb() {
    WiFi.softAP(WIFI_SSID, WIFI_PASS);
    server.on("/", []() { server.send_P(200, "text/html", INDEX_HTML); });
    server.on("/cmd", []() {
        String c = server.arg("c");
        if (c == "fwd")        { currentMode = MODE_WALK; cmdVx = 30.0f; cmdYaw = 0.0f; }
        else if (c == "back")  { currentMode = MODE_WALK; cmdVx = -25.0f; cmdYaw = 0.0f; }
        else if (c == "left")  { currentMode = MODE_WALK; cmdVx = 0.0f; cmdYaw = -0.8f; }
        else if (c == "right") { currentMode = MODE_WALK; cmdVx = 0.0f; cmdYaw = +0.8f; }
        else if (c == "sit")   { currentMode = MODE_SIT;  cmdVx = 0.0f; cmdYaw = 0.0f; }
        else if (c == "auto")  { currentMode = MODE_AUTO; }
        else if (c == "pick")  { armCtrl.startPickSequence(); }
        else if (c == "armhome") { armCtrl.stage = PICK_IDLE; armCtrl.setTarget(ARM_POSE_HOME); }
        else                   { currentMode = MODE_STAND; cmdVx = 0.0f; cmdYaw = 0.0f; }
        server.send(200, "text/plain", "OK");
    });
    server.on("/arm", []() {
        int j = server.arg("j").toInt();
        float v = server.arg("v").toFloat();
        if (j >= 0 && j < 6) {
            armCtrl.stage = PICK_IDLE;
            armCtrl.target[j] = v;
        }
        server.send(200, "text/plain", "OK");
    });
    server.on("/status", []() {
        char buf[96];
        snprintf(buf, sizeof(buf), "Pin: %.2fV | ToF L/R: %u/%umm | Người: %s (%ucm)",
                 readBatteryVoltage(),
                 sensors.distLeftMm, sensors.distRightMm,
                 sensors.humanDetected ? "CÓ" : "Không", sensors.humanDistCm);
        server.send(200, "text/plain", buf);
    });
    server.begin();
}

void setup() {
    Serial.begin(115200);
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 400000);

    pcaLegs.begin();
    pcaLegs.setOscillatorFrequency(27000000);
    pcaLegs.setPWMFreq(SERVO_FREQ_HZ);

    pcaArm.begin();
    pcaArm.setOscillatorFrequency(27000000);
    pcaArm.setPWMFreq(SERVO_FREQ_HZ);

    initSensors();

    float standPose[12] = {0};
    compute_trot_pose(0.0f, 0.0f, 0.0f, standPose);
    applyLegPose(standPose);
    applyArmPose();

    setupWeb();
    Serial.print("Robot Dog 12-DOF san sang! WiFi: ");
    Serial.println(WIFI_SSID);
}

void loop() {
    server.handleClient();
    updateSensors();

    // Vong lap dieu khien co dinh 50 Hz (20 ms)
    static uint32_t lastMs = 0;
    uint32_t nowMs = millis();
    if (nowMs - lastMs >= 20) {
        float dt = (nowMs - lastMs) / 1000.0f;
        lastMs = nowMs;

        if (currentMode == MODE_AUTO) {
            computeAutoBehavior();
        }

        float pose[12] = {0};
        if (currentMode == MODE_SIT) {
            float hp = 0.0f, kn = 0.0f;
            leg_ik(-15.0f, -95.0f, hp, kn);
            for (int leg = 0; leg < 4; ++leg) {
                pose[leg * 3 + 0] = 0.0f;
                pose[leg * 3 + 1] = hp;
                pose[leg * 3 + 2] = kn;
            }
        } else if (currentMode == MODE_WALK || currentMode == MODE_AUTO) {
            walkTimeSec += dt;
            compute_trot_pose(walkTimeSec, cmdVx, cmdYaw, pose);
        } else {
            walkTimeSec = 0.0f;
            compute_trot_pose(0.0f, 0.0f, 0.0f, pose);
        }

        applyLegPose(pose);
        armCtrl.update(2.0f);
        applyArmPose();
    }
}
