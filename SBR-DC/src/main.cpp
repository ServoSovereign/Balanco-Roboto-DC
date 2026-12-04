#include <Arduino.h>
#include <Wire.h>
#include <MPU6050_light.h>
#include <Kalman.h>
#include <PID_v1.h>
#include <WiFi.h>
#include <WebServer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// L298N motor driver pins (ESP32)
#define ENA 2
#define IN1 4
#define IN2 16
#define IN3 17
#define IN4 5
#define ENB 19

// Encoder pins are kept for later use.
#define ENC_L_A 25
#define ENC_L_B 26
#define ENC_R_A 32
#define ENC_R_B 33

typedef uint8_t uint8;
typedef uint32_t uint32;

constexpr bool motorTestMode = false;
constexpr bool wifiMode = false;  // set false to disable Wi-Fi tuning
constexpr uint32 pwmFrequency   = 1000;
constexpr uint8 pwmResolution   = 8;
constexpr uint8 pwmTestSpeed    = 50;
int pwmMinMotor = 70;
constexpr uint8 pwmLeftChannel  = 0;
constexpr uint8 pwmRightChannel = 1;

constexpr bool applyCustomOffsets = true; // run the mpuCalibration environment, then paste its values below
constexpr float gyroOffsetX = 1.568307f;
constexpr float gyroOffsetY = -0.306992f;
constexpr float gyroOffsetZ = 1.247328f;
constexpr float accelOffsetX = 0.029946f;
constexpr float accelOffsetY = -0.010984f;
constexpr float accelOffsetZ = 0.047535f;

// Start with modest gains. Tune with the wheels lifted first.
float kp = 60.0f; //20
float ki = 180.0f;  //0
float kd = 0.4f;  //0.5
float trimAngle = -0.5f;  // balance target relative to the calibrated zero 1.0

constexpr float fallAngle = 30.0f;
constexpr uint32 controlIntervalMs = 10;  // milliseconds
constexpr float pitchPredictionMs = 30.0f;  // estimate the angle this many milliseconds ahead

MPU6050 mpu(Wire);
Kalman pitchFilter;
constexpr float kalmanQAngle = 0.001f;
constexpr float kalmanQBias = 0.003f;
constexpr float kalmanRMeasure = 0.03f;
float pitchZero = 0.0f;
float pitchAngle = 0.0f;
uint32 lastKalmanUs = 0;
double pidInput = 0.0;
double pidOutputValue = 0.0;
double pidSetpoint = 0.0;
float motorOutput = 0.0f;
int motorPwm = 0;
bool balanceEnabled = false;
uint32 nextControlMs = 0;
uint32 lastPrint = 0;

WebServer server(80);
portMUX_TYPE tuningMux = portMUX_INITIALIZER_UNLOCKED;
PID balancePid(&pidInput, &pidOutputValue, &pidSetpoint, kp, ki, kd, REVERSE);

void setMotors(bool forward, uint8 pwm);
void stopMotors();
void initSensor();
void initPins();
void controlStep();
void updatePitchFilter();
float predictPitchAngle();
void runMotorTest();
void startWifi();
void wifiTask(void* parameter);

const char tunePage[] PROGMEM = R"rawliteral(
<!doctype html><html><head><meta name="viewport" content="width=device-width,initial-scale=1"><title>SBR Tuning</title>
<style>body{font:16px sans-serif;max-width:520px;margin:24px auto;padding:0 14px;background:#111;color:#eee}.row{display:grid;grid-template-columns:100px 1fr 64px;gap:10px;align-items:center;margin:18px 0}input{width:100%}small{color:#aaa}</style></head>
<body><h2>SBR tuning</h2><div id="controls"></div><small id="status">Loading settings...</small>
<script>
const controls=[{name:'kp',label:'Kp',min:0,max:100,step:1},{name:'ki',label:'Ki',min:0,max:300,step:1},{name:'kd',label:'Kd',min:0,max:10,step:0.1},{name:'trimAngle',label:'Trim angle',min:-10,max:10,step:0.1},{name:'pwmMinMotor',label:'Min PWM',min:0,max:200,step:1}];
const rows={};
for(const item of controls){const row=document.createElement('div');row.className='row';const label=document.createElement('label');label.textContent=item.label;const range=document.createElement('input');range.type='range';range.min=item.min;range.max=item.max;range.step=item.step;const value=document.createElement('output');row.append(label,range,value);document.getElementById('controls').append(row);rows[item.name]={range,value};range.oninput=()=>{value.textContent=range.value};range.onchange=async()=>{try{const response=await fetch('/set?name='+item.name+'&value='+range.value);document.getElementById('status').textContent=await response.text()}catch(e){document.getElementById('status').textContent='Connection error'}}}
fetch('/state').then(r=>r.json()).then(data=>{for(const item of controls){rows[item.name].range.value=data[item.name];rows[item.name].value.textContent=data[item.name]}document.getElementById('status').textContent='Settings loaded'}).catch(()=>{document.getElementById('status').textContent='Could not load settings'});
</script></body></html>
)rawliteral";


void setup() {
  Serial.begin(115200);
  Wire.begin();
  initPins();
  stopMotors();
  if (wifiMode) startWifi();
  if (motorTestMode) {
    Serial.println("Motor test mode");
  } else {
    initSensor();
    nextControlMs = millis();
    balancePid.SetOutputLimits(-255, 255);
    balancePid.SetSampleTime(controlIntervalMs);
    balancePid.SetMode(AUTOMATIC);
    balanceEnabled = true;
    Serial.println("Balancing started");
  }
}

void loop() {
  if (motorTestMode) {
    runMotorTest();
    return;
  }

  mpu.update();
  updatePitchFilter();

  uint32 nowMs = millis();
  if ((int32_t)(nowMs - nextControlMs) >= 0) {
    nextControlMs = nowMs + controlIntervalMs;
    controlStep();
  }

  if (millis() - lastPrint >= 10) {
    lastPrint = millis();
    float pitch = predictPitchAngle() - pitchZero;
    float gyroX = mpu.getGyroX();
    Serial.print("Pitch: ");
    Serial.print(pitch);
    Serial.print("  Gyro X: ");
    Serial.print(gyroX);
    Serial.print("  PID: ");
    Serial.print(motorOutput);
    Serial.print("  PWM: ");
    Serial.println(motorPwm);
  }
}

void runMotorTest() {
  Serial.println("Both motors forward");
  setMotors(true, pwmTestSpeed);
  delay(2000);
  stopMotors();
  delay(1000);

  Serial.println("Both motors reverse");
  setMotors(false, pwmTestSpeed);
  delay(2000);
  stopMotors();
  delay(1000);
}
void updatePitchFilter() {
  uint32 nowUs = micros();
  float dt = (nowUs - lastKalmanUs) / 1000000.0f;
  lastKalmanUs = nowUs;

  if (dt > 0.0f) {
    float accelPitch = atan2f(mpu.getAccY(), mpu.getAccZ()) * RAD_TO_DEG;
    pitchAngle = pitchFilter.getAngle(accelPitch, mpu.getGyroX(), dt);
  }
}
float predictPitchAngle() {
  float predictionSeconds = pitchPredictionMs / 1000.0f;
  return pitchAngle + mpu.getGyroX() * predictionSeconds;
}
void startWifi() {
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP("SBR-Tuner", "12345678")) {
    Serial.println("Wi-Fi access point failed to start");
    return;
  }

  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", tunePage); });
  server.on("/state", HTTP_GET, []() {
    float kpValue, kiValue, kdValue, trimValue;
    int pwmValue;
    portENTER_CRITICAL(&tuningMux);
    kpValue = kp; kiValue = ki; kdValue = kd; trimValue = trimAngle; pwmValue = pwmMinMotor;
    portEXIT_CRITICAL(&tuningMux);
    char state[160];
    snprintf(state, sizeof(state), "{\"kp\":%.2f,\"ki\":%.2f,\"kd\":%.2f,\"trimAngle\":%.2f,\"pwmMinMotor\":%d}", kpValue, kiValue, kdValue, trimValue, pwmValue);
    server.send(200, "application/json", state);
  });
  server.on("/set", HTTP_GET, []() {
    if (!server.hasArg("name") || !server.hasArg("value")) {
      server.send(400, "text/plain", "Missing setting or value");
      return;
    }
    String name = server.arg("name");
    float value = server.arg("value").toFloat();
    bool valid = true;
    portENTER_CRITICAL(&tuningMux);
    if (name == "kp") kp = constrain(value, 0.0f, 100.0f);
    else if (name == "ki") ki = constrain(value, 0.0f, 300.0f);
    else if (name == "kd") kd = constrain(value, 0.0f, 10.0f);
    else if (name == "trimAngle") trimAngle = constrain(value, -10.0f, 10.0f);
    else if (name == "pwmMinMotor") pwmMinMotor = (int)constrain(value, 0.0f, 200.0f);
    else valid = false;
    portEXIT_CRITICAL(&tuningMux);
    server.send(valid ? 200 : 400, "text/plain", valid ? "Setting updated" : "Unknown setting");
  });
  server.begin();
  if (xTaskCreatePinnedToCore(wifiTask, "wifiTask", 4096, nullptr, 1, nullptr, 0) != pdPASS) {
    Serial.println("Wi-Fi server task failed to start");
    return;
  }
  Serial.print("Wi-Fi tuning: connect to SBR-Tuner, then open http://");
  Serial.println(WiFi.softAPIP());
}
void wifiTask(void* parameter) {
  while (true) {
    server.handleClient();
    vTaskDelay(1);
  }
}
void controlStep() {
  if (!balanceEnabled) {
    stopMotors();
    motorOutput = 0.0f;
    motorPwm = 0;
    return;
  }

  float pitch = predictPitchAngle() - pitchZero;
  if (fabsf(pitch) >= fallAngle) {
    balanceEnabled = false;
    balancePid.SetMode(MANUAL);
    motorOutput = 0.0f;
    motorPwm = 0;
    stopMotors();
    Serial.println("Fall angle reached. Power cycle to restart.");
    return;
  }

  float localKp, localKi, localKd, localTrimAngle;
  int localPwmMinMotor;
  portENTER_CRITICAL(&tuningMux);
  localKp = kp; localKi = ki; localKd = kd; localTrimAngle = trimAngle; localPwmMinMotor = pwmMinMotor;
  portEXIT_CRITICAL(&tuningMux);
  pidInput = pitch;
  pidSetpoint = localTrimAngle;
  balancePid.SetTunings(localKp, localKi, localKd);
  balancePid.Compute();
  motorOutput = (float)pidOutputValue;

  if (motorOutput != 0.0f) {
    int pwm = localPwmMinMotor + (int)(fabsf(motorOutput) * (255 - localPwmMinMotor) / 255.0f);
    motorPwm = motorOutput > 0.0f ? pwm : -pwm;
    setMotors(motorPwm > 0, (uint8)pwm);
  } else {
    motorPwm = 0;
    stopMotors();
  }
}
void initSensor() {
  Wire.setClock(100000);
  byte status = mpu.begin();
  if (status != 0) {
    Serial.print("MPU6050 initialization failed: ");
    Serial.println(status);
    while (true) delay(1000);
  }

  delay(1000);
  Serial.println("Applying the saved MPU6050 calibration offsets...");
  if (applyCustomOffsets) {
    mpu.setGyroOffsets(gyroOffsetX, gyroOffsetY, gyroOffsetZ);
    mpu.setAccOffsets(accelOffsetX, accelOffsetY, accelOffsetZ);
  } else {
    mpu.calcOffsets(true, true);
  }

  mpu.update();
  pitchFilter.setQangle(kalmanQAngle);
  pitchFilter.setQbias(kalmanQBias);
  pitchFilter.setRmeasure(kalmanRMeasure);

  pitchAngle = atan2f(mpu.getAccY(), mpu.getAccZ()) * RAD_TO_DEG;
  pitchFilter.setAngle(pitchAngle);
  pitchZero = pitchAngle;
  lastKalmanUs = micros();
  Serial.println("MPU6050 ready");
}
void initPins() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  ledcSetup(pwmLeftChannel, pwmFrequency, pwmResolution);
  ledcSetup(pwmRightChannel, pwmFrequency, pwmResolution);
  ledcAttachPin(ENA, pwmLeftChannel);
  ledcAttachPin(ENB, pwmRightChannel);
}
void setMotors(bool forward, uint8 pwm) {
  digitalWrite(IN1, forward ? HIGH : LOW);
  digitalWrite(IN2, forward ? LOW : HIGH);
  digitalWrite(IN3, forward ? HIGH : LOW);
  digitalWrite(IN4, forward ? LOW : HIGH);
  ledcWrite(pwmLeftChannel, pwm);
  ledcWrite(pwmRightChannel, pwm);
}
void stopMotors() {
  ledcWrite(pwmLeftChannel, 0);
  ledcWrite(pwmRightChannel, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}
