/*
 * ============================================================
 *  五边形光敏传感器 — 太阳能板双轴自动追光系统
 *  Pentagonal LDR Array — Dual-Axis Solar Tracking System
 * ============================================================
 *
 *  硬件连接:
 *    LDR0 (  0°) → A0    Pan 舵机  → D9
 *    LDR1 ( 72°) → A1    Tilt 舵机 → D10
 *    LDR2 (144°) → A2    状态 LED  → D13
 *    LDR3 (216°) → A3
 *    LDR4 (288°) → A4
 *
 *  每个 LDR 与 10kΩ 电阻组成分压电路:
 *    VCC ── LDR ──┬── A0~A4
 *                 │
 *               10kΩ
 *                 │
 *                GND
 *
 *  算法核心:
 *    5 个传感器在正五边形顶点 (间隔 72°) 采集光强,
 *    通过加权向量合成计算光源方向, 驱动双舵机追踪。
 *
 *  串口: 115200 baud
 */

#include <Servo.h>

// ========================= 引脚定义 =========================
const uint8_t LDR_PINS[5]       = {A0, A1, A2, A3, A4};
const uint8_t PAN_SERVO_PIN     = 9;
const uint8_t TILT_SERVO_PIN    = 10;
const uint8_t TRACKER_LED_PIN       = 13;

// ========================= 五边形几何 =========================
// 传感器在正五边形顶点对应的角度 (度), 以 +X 方向(正前方)为 0°
// 排列顺序: 0°, 72°, 144°, 216°, 288° (逆时针)
const float SENSOR_ANGLE_DEG[5] = {0.0, 72.0, 144.0, 216.0, 288.0};

// 预计算 cos(θ) 和 sin(θ), 避免运行时重复计算三角函数
// cos(0°)=1, cos(72°)≈0.309017, cos(144°)≈-0.809017, etc.
// sin(0°)=0, sin(72°)≈0.951057, sin(144°)≈0.587785, etc.
const float SENSOR_COS[5] = {
  1.0, 0.3090169943749474, -0.8090169943749475,
  -0.8090169943749475, 0.3090169943749474
};
const float SENSOR_SIN[5] = {
  0.0, 0.9510565162951535, 0.5877852522924731,
  -0.5877852522924731, -0.9510565162951535
};

// ========================= 舵机对象 =========================
Servo panServo;
Servo tiltServo;

// 舵机机械行程限制
const int PAN_MIN        = 5;
const int PAN_MAX        = 175;
const int TILT_MIN       = 20;
const int TILT_MAX       = 160;
const int PAN_CENTER     = 90;
const int TILT_HORIZONTAL = 80;   // 面板水平时的 tilt 角度
const int TILT_SWING     = 55;    // 最大倾斜幅度 (水平→倾斜)

// 当前舵机角度 (用于平滑移动)
float currentPan  = PAN_CENTER;
float currentTilt = TILT_HORIZONTAL;

// ========================= EMA 滤波系数 =========================
// α_sensor: 传感器读数的平滑速度 (越大响应越快, 越小越平滑)
// α_target: 目标角度的平滑速度 (防止舵机突变)
const float SENSOR_EMA_ALPHA = 0.25;
const float TARGET_EMA_ALPHA = 0.12;

// 各传感器 EMA 值 (0~1023 原始范围)
float emaSensorRaw[5]   = {512, 512, 512, 512, 512};
// 目标角度 EMA 值
float emaTargetPan      = PAN_CENTER;
float emaTargetTilt     = TILT_HORIZONTAL;

// ========================= 自动校准 =========================
// 校准时持续更新 min/max, 用于后续归一化
uint16_t calMin[5];       // 各传感器记录到的最小值
uint16_t calMax[5];       // 各传感器记录到的最大值
bool     calComplete = false;
// 校准阶段: 启动后前几秒先静态采集, 然后旋转扫描
unsigned long calStartMs = 0;
const unsigned long CAL_STATIC_MS  = 2000;   // 静态采集时长
const unsigned long CAL_SWEEP_MS   = 5000;   // 扫描时长
const unsigned long CAL_TOTAL_MS   = CAL_STATIC_MS + CAL_SWEEP_MS;

// ========================= 系统状态机 =========================
enum SystemMode {
  MODE_CALIBRATION,   // 自动校准
  MODE_TRACKING,      // 正常追光
  MODE_CLOUD_HOLD,    // 阴云暂持
  MODE_NIGHT          // 夜间休眠
};
void switchMode(SystemMode newMode, unsigned long now);
SystemMode mode = MODE_CALIBRATION;
unsigned long modeEntryMs  = 0;
unsigned long lastUpdateMs = 0;
const unsigned long UPDATE_INTERVAL_US = 40000;  // 40ms → 25Hz

// ========================= 阈值参数 =========================
const float NIGHT_TOTAL_THRESHOLD    = 0.04;   // 归一化总光强 < 此值 → 夜间
const float DIRECTIONALITY_MIN       = 0.08;   // 方向性 < 此值 → 散射光, 保持水平
const float DEAD_ZONE_DEG            = 1.5;    // 目标变化 < 死区 → 不移动舵机
const float MAX_STEP_DEG             = 2.5;    // 单次舵机最大步进角度
const unsigned long CLOUD_HOLD_MS    = 4000;   // 阴云保持时长
const unsigned long NIGHT_CONFIRM_MS = 3000;   // 持续黑暗确认时长

// ========================= 阴云检测 =========================
// 光强骤降检测: 当前总光强比短时均值低超过此比例 → 认为有云遮挡
const float CLOUD_DROP_RATIO = 0.45;
float shortTermAvgTotal = 0;   // 短时均值 (用于骤降检测)
unsigned long cloudStartMs = 0;

// ========================= 调试输出 =========================
unsigned long lastDebugMs = 0;
const unsigned long DEBUG_INTERVAL_MS = 400;

// ================================================================
//                          setup()
// ================================================================
void setup() {
  Serial.begin(115200);
  while (!Serial);  // 等待串口就绪 (部分板子需要)

  // 初始化舵机
  panServo.attach(PAN_SERVO_PIN);
  tiltServo.attach(TILT_SERVO_PIN);
  panServo.write(PAN_CENTER);
  tiltServo.write(TILT_HORIZONTAL);

  // 初始化 LED
  pinMode(TRACKER_LED_PIN, OUTPUT);
  digitalWrite(TRACKER_LED_PIN, LOW);

  // 初始化校准 min/max
  for (int i = 0; i < 5; i++) {
    calMin[i] = 1023;
    calMax[i] = 0;
  }

  // 记录启动时间
  calStartMs   = millis();
  modeEntryMs  = millis();
  lastUpdateMs = millis();
  mode = MODE_CALIBRATION;

  Serial.println(F("\n======================================"));
  Serial.println(F(" Pentagonal LDR Solar Tracker v2.0"));
  Serial.println(F(" Initializing calibration..."));
  Serial.println(F("======================================"));
}

// ================================================================
//                          loop()
// ================================================================
void loop() {
  unsigned long now = millis();

  // --- 读取传感器 (始终执行, 保持 EMA 更新) ---
  uint16_t rawReadings[5];
  readLDRs(rawReadings);

  // --- 状态机 ---
  switch (mode) {

    case MODE_CALIBRATION:
      runCalibration(now, rawReadings);
      break;

    case MODE_TRACKING:
      runTracking(now, rawReadings);
      break;

    case MODE_CLOUD_HOLD:
      runCloudHold(now, rawReadings);
      break;

    case MODE_NIGHT:
      runNight(now, rawReadings);
      break;
  }

  // --- 调试输出 ---
  if (now - lastDebugMs >= DEBUG_INTERVAL_MS) {
    lastDebugMs = now;
    printDebug(rawReadings);
  }
}

// ================================================================
//                    读取 5 路 LDR (带 EMA 滤波)
// ================================================================
void readLDRs(uint16_t raw[5]) {
  for (int i = 0; i < 5; i++) {
    int val = analogRead(LDR_PINS[i]);

    // 初始化 EMA (第一次读取)
    if (emaSensorRaw[i] < 0.1) {
      emaSensorRaw[i] = (float)val;
    } else {
      emaSensorRaw[i] = SENSOR_EMA_ALPHA * (float)val
                      + (1.0 - SENSOR_EMA_ALPHA) * emaSensorRaw[i];
    }
    raw[i] = (uint16_t)(emaSensorRaw[i] + 0.5);
  }
}

// ================================================================
//                    归一化 (使用校准数据)
// ================================================================
// 将原始读数映射到 [0, 1], 并做限幅
void normalizeReadings(const uint16_t raw[5], float norm[5]) {
  for (int i = 0; i < 5; i++) {
    uint16_t rMin = calMin[i];
    uint16_t rMax = calMax[i];

    // 如果 min==max (传感器未变化), 避免除以零
    if (rMax <= rMin + 1) {
      norm[i] = 0.5;  // 中性值
      continue;
    }

    float val = (float)(raw[i] - rMin) / (float)(rMax - rMin);

    // 限幅到 [0, 1]
    if (val < 0.0) val = 0.0;
    if (val > 1.0) val = 1.0;

    norm[i] = val;
  }
}

// ================================================================
//                光强向量合成 (加权矢量求和)
// ================================================================
// 输入: 5 个归一化读数 [0,1]
// 输出:
//   Vx, Vy  — 合成向量
//   magnitude — 向量模长 (0~1, 越大越定向)
//   directionDeg — 光源方位角 [0, 360)
//   totalIntensity — 归一化总光强
void computeLightVector(const float norm[5],
                        float &vx, float &vy,
                        float &magnitude, float &directionDeg,
                        float &totalIntensity) {
  vx = 0.0;
  vy = 0.0;
  totalIntensity = 0.0;

  for (int i = 0; i < 5; i++) {
    vx += norm[i] * SENSOR_COS[i];
    vy += norm[i] * SENSOR_SIN[i];
    totalIntensity += norm[i];
  }

  magnitude = sqrt(vx * vx + vy * vy);

  // 计算方位角 [0, 360)
  directionDeg = atan2(vy, vx) * 180.0 / PI;
  if (directionDeg < 0.0) {
    directionDeg += 360.0;
  }
}

// ================================================================
//                    校准模式
// ================================================================
void runCalibration(unsigned long now, const uint16_t raw[5]) {
  unsigned long elapsed = now - calStartMs;

  // --- 更新 min/max ---
  for (int i = 0; i < 5; i++) {
    if (raw[i] < calMin[i]) calMin[i] = raw[i];
    if (raw[i] > calMax[i]) calMax[i] = raw[i];
  }

  // --- 旋转扫描 (第二阶段) ---
  if (elapsed > CAL_STATIC_MS && elapsed <= CAL_TOTAL_MS) {
    // 线性插值: 0° → 180°
    float progress = (float)(elapsed - CAL_STATIC_MS) / (float)CAL_SWEEP_MS;
    int scanAngle = (int)(progress * 180.0);
    scanAngle = constrain(scanAngle, PAN_MIN, PAN_MAX);
    panServo.write(scanAngle);
  }

  // --- 校准结束, 进入追踪 ---
  if (elapsed >= CAL_TOTAL_MS) {
    calComplete = true;
    panServo.write(PAN_CENTER);
    currentPan = PAN_CENTER;

    Serial.println(F("\n--- Calibration Complete ---"));
    for (int i = 0; i < 5; i++) {
      Serial.print(F("  LDR"));
      Serial.print(i);
      Serial.print(F(": min="));
      Serial.print(calMin[i]);
      Serial.print(F(", max="));
      Serial.println(calMax[i]);
    }
    Serial.println(F("-----------------------------\n"));

    switchMode(MODE_TRACKING, now);
  }
}

// ================================================================
//                    正常追踪模式
// ================================================================
void runTracking(unsigned long now, const uint16_t raw[5]) {

  // 归一化
  float norm[5];
  normalizeReadings(raw, norm);

  // 向量合成
  float vx, vy, magnitude, lightDirDeg, totalIntensity;
  computeLightVector(norm, vx, vy, magnitude, lightDirDeg, totalIntensity);

  // 方向性 = 向量模长 / 总光强
  // totalIntensity 最大约为 5 (5 个传感器全满), 但通常 < 5
  // 归一化方向性: directionality ∈ [0, 1]
  float directionality = 0.0;
  if (totalIntensity > 0.001) {
    directionality = magnitude / totalIntensity;
    // 理论最大值 (单传感器满, 其余为0): 1/1 = 1
    // 理论最大值 (单传感器满, 其余有残余光): < 1
    // 限制上限
    if (directionality > 1.0) directionality = 1.0;
  }

  // --- 夜间检测 ---
  if (totalIntensity < NIGHT_TOTAL_THRESHOLD) {
    // 需要持续黑暗确认
    if (now - modeEntryMs > NIGHT_CONFIRM_MS) {
      switchMode(MODE_NIGHT, now);
      return;
    }
  }

  // --- 阴云骤降检测 ---
  // 用长周期 EMA 跟踪短时均值, 检测骤降
  if (shortTermAvgTotal < 0.001) {
    shortTermAvgTotal = totalIntensity;  // 初始化
  } else {
    shortTermAvgTotal = 0.05 * totalIntensity + 0.95 * shortTermAvgTotal;
  }

  // 当前总光强明显低于短时均值 → 可能有云遮挡
  if (totalIntensity > NIGHT_TOTAL_THRESHOLD
      && shortTermAvgTotal > 0.05
      && totalIntensity < shortTermAvgTotal * CLOUD_DROP_RATIO) {
    switchMode(MODE_CLOUD_HOLD, now);
    return;
  }

  // --- 计算目标舵机角度 ---

  // Pan: 将光源方向 [0°, 360°) 映射到舵机范围 [PAN_MIN, PAN_MAX]
  // 注意: 舵机只能转 180°, 无法覆盖 360°
  // 使用比例映射: 0°→PAN_MIN, 360°→PAN_MAX (取模 360, 取最短路径)
  float rawPanTarget = (lightDirDeg / 360.0) * (float)(PAN_MAX - PAN_MIN) + PAN_MIN;

  // 处理 360°→0° 的环绕问题: 选择最短旋转路径
  float panError = rawPanTarget - emaTargetPan;
  // 标准化误差到 [-180, 180]
  while (panError > 180.0) panError -= 360.0;
  while (panError < -180.0) panError += 360.0;
  float adjustedPan = emaTargetPan + panError;

  // 将 adjustedPan 约束到 [PAN_MIN, PAN_MAX]
  // 如果超出范围则 wrap
  if (adjustedPan < PAN_MIN) adjustedPan += (PAN_MAX - PAN_MIN);
  if (adjustedPan > PAN_MAX) adjustedPan -= (PAN_MAX - PAN_MIN);
  adjustedPan = constrain(adjustedPan, PAN_MIN, PAN_MAX);

  // Tilt: 基于方向性强度
  // directionality → 0: 散射光, 面板保持水平
  // directionality → 1: 强定向光, 面板倾斜朝向光源
  float tiltOffset = directionality * (float)TILT_SWING;
  float rawTiltTarget = TILT_HORIZONTAL - tiltOffset;
  rawTiltTarget = constrain(rawTiltTarget, TILT_MIN, TILT_MAX);

  // --- EMA 平滑目标角度 ---
  emaTargetPan  = TARGET_EMA_ALPHA * adjustedPan  + (1.0 - TARGET_EMA_ALPHA) * emaTargetPan;
  emaTargetTilt = TARGET_EMA_ALPHA * rawTiltTarget + (1.0 - TARGET_EMA_ALPHA) * emaTargetTilt;

  // --- 驱动舵机 (带死区和步进限制) ---
  moveServosSmooth(emaTargetPan, emaTargetTilt);

  lastUpdateMs = now;
}

// ================================================================
//                    阴云保持模式
// ================================================================
void runCloudHold(unsigned long now, const uint16_t raw[5]) {
  // 保持当前舵机位置不更新
  // 但持续读取传感器, 检测云是否散去

  float norm[5];
  normalizeReadings(raw, norm);
  float vx, vy, magnitude, dir, total;
  computeLightVector(norm, vx, vy, magnitude, dir, total);

  // 更新短时均值
  if (total > 0.001) {
    shortTermAvgTotal = 0.05 * total + 0.95 * shortTermAvgTotal;
  }

  // 如果光强恢复到短时均值的 70% 以上 → 云已散去
  if (total > shortTermAvgTotal * 0.70 || now - modeEntryMs > CLOUD_HOLD_MS) {
    switchMode(MODE_TRACKING, now);
  }
}

// ================================================================
//                    夜间休眠模式
// ================================================================
void runNight(unsigned long now, const uint16_t raw[5]) {
  // 将面板缓慢归位到水平 + 居中
  float nightPan  = PAN_CENTER;
  float nightTilt = TILT_HORIZONTAL;
  emaTargetPan  = 0.08 * nightPan  + 0.92 * emaTargetPan;
  emaTargetTilt = 0.08 * nightTilt + 0.92 * emaTargetTilt;
  moveServosSmooth(emaTargetPan, emaTargetTilt);

  // 检测天亮
  float norm[5];
  normalizeReadings(raw, norm);
  float total = 0;
  for (int i = 0; i < 5; i++) total += norm[i];

  if (total > NIGHT_TOTAL_THRESHOLD * 3.0) {
    // 光强恢复, 重新初始化并进入追踪
    shortTermAvgTotal = total;
    switchMode(MODE_TRACKING, now);
  }

  lastUpdateMs = now;
}

// ================================================================
//                平滑舵机驱动 (死区 + 步进限制)
// ================================================================
void moveServosSmooth(float targetPan, float targetTilt) {
  // --- Pan ---
  float panDelta = targetPan - currentPan;
  if (fabs(panDelta) >= DEAD_ZONE_DEG) {
    // 步进限制
    if (panDelta > MAX_STEP_DEG)  panDelta = MAX_STEP_DEG;
    if (panDelta < -MAX_STEP_DEG) panDelta = -MAX_STEP_DEG;
    currentPan += panDelta;
    currentPan = constrain(currentPan, PAN_MIN, PAN_MAX);
    panServo.write((int)(currentPan + 0.5));
  }

  // --- Tilt ---
  float tiltDelta = targetTilt - currentTilt;
  if (fabs(tiltDelta) >= DEAD_ZONE_DEG) {
    if (tiltDelta > MAX_STEP_DEG)  tiltDelta = MAX_STEP_DEG;
    if (tiltDelta < -MAX_STEP_DEG) tiltDelta = -MAX_STEP_DEG;
    currentTilt += tiltDelta;
    currentTilt = constrain(currentTilt, TILT_MIN, TILT_MAX);
    tiltServo.write((int)(currentTilt + 0.5));
  }
}

// ================================================================
//                    状态切换
// ================================================================
void switchMode(SystemMode newMode, unsigned long now) {
  mode = newMode;
  modeEntryMs = now;

  switch (newMode) {
    case MODE_CALIBRATION:
      digitalWrite(TRACKER_LED_PIN, LOW);
      break;
    case MODE_TRACKING:
      digitalWrite(TRACKER_LED_PIN, HIGH);
      Serial.println(F("[MODE] TRACKING"));
      break;
    case MODE_CLOUD_HOLD:
      digitalWrite(TRACKER_LED_PIN, LOW);
      Serial.println(F("[MODE] CLOUD HOLD"));
      break;
    case MODE_NIGHT:
      digitalWrite(TRACKER_LED_PIN, LOW);
      Serial.println(F("[MODE] NIGHT — panel parked"));
      break;
  }
}

// ================================================================
//                    串口调试输出
// ================================================================
void printDebug(const uint16_t raw[5]) {
  // 归一化读数
  float norm[5];
  if (calComplete) {
    normalizeReadings(raw, norm);
  } else {
    for (int i = 0; i < 5; i++) {
      norm[i] = (float)raw[i] / 1023.0;
    }
  }

  float vx, vy, magnitude, dirDeg, totalIntensity;
  computeLightVector(norm, vx, vy, magnitude, dirDeg, totalIntensity);

  float dirNorm = 0;
  if (totalIntensity > 0.001) {
    dirNorm = magnitude / totalIntensity;
    if (dirNorm > 1.0) dirNorm = 1.0;
  }

  // 模式名称
  const char* modeStr;
  switch (mode) {
    case MODE_CALIBRATION: modeStr = "CAL";  break;
    case MODE_TRACKING:    modeStr = "TRK";  break;
    case MODE_CLOUD_HOLD:  modeStr = "CLD";  break;
    case MODE_NIGHT:       modeStr = "NIT";  break;
    default:               modeStr = "???";  break;
  }

  Serial.print(F("["));
  Serial.print(modeStr);
  Serial.print(F("] LDR: "));
  for (int i = 0; i < 5; i++) {
    Serial.print(raw[i]);
    if (i < 4) Serial.print(F(", "));
  }

  Serial.print(F("  | Dir: "));
  Serial.print(dirDeg, 1);
  Serial.print(F("°"));

  Serial.print(F("  | DirStr: "));
  Serial.print(dirNorm, 3);

  Serial.print(F("  | Pan: "));
  Serial.print(currentPan, 1);
  Serial.print(F("°"));

  Serial.print(F("  | Tilt: "));
  Serial.print(currentTilt, 1);
  Serial.print(F("°"));

  Serial.print(F("  | Total: "));
  Serial.println(totalIntensity, 3);
}

// ================================================================
//                      End of File
// ================================================================
