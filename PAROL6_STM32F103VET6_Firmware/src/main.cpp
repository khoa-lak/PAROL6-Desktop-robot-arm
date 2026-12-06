/**
 * PAROL6 6-DOF Stepper Controller Firmware for STM32F103VET6
 * Compatible with PAROL6 Studio USB Serial Protocol ($MJ, G0, G28, M17/M18, M114, M112)
 */
#include <Arduino.h>
#include "iodefs.h"

#ifdef USBCON
#define Serial SerialUSB
#endif

#define NUM_AXES 6
#define NUM_EN_GROUPS 3
#define SERIAL_BAUD 115200
#define STEP_TIMER_HZ 25000UL

bool hseClockOk = false;

extern "C" void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {};

  // Use external 8 MHz crystal (HSE) -> 72 MHz SYSCLK & 48 MHz USB (required for STM32F103 USB CDC)
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    hseClockOk = false;
    // Fallback to HSI if board has no 8MHz crystal
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSEState = RCC_HSE_OFF;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
    RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL12;
    HAL_RCC_OscConfig(&RCC_OscInitStruct);
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1);
    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
    PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL;
    HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit);
    return;
  }

  hseClockOk = true;

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2);

  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5; // 72 / 1.5 = 48 MHz
  HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit);
}

const uint8_t STEP_PINS[NUM_AXES]        = {STEP1, STEP2, STEP3, STEP4, STEP5, STEP6};
const uint8_t DIR_PINS[NUM_AXES]         = {DIR1,  DIR2,  DIR3,  DIR4,  DIR5,  DIR6};
const uint8_t EN_GROUP_PINS[NUM_EN_GROUPS] = {EN_PAIR_1_2, EN_PAIR_3_4, EN_PAIR_5_6};
const uint8_t LIMIT_PINS[NUM_AXES]       = {LIMIT1, LIMIT2, LIMIT3, LIMIT4, LIMIT5, LIMIT6};

HardwareTimer *stepTimer = nullptr;

volatile bool axisActive[NUM_AXES] = {false, false, false, false, false, false};
volatile int8_t axisDirSign[NUM_AXES] = {1, 1, 1, 1, 1, 1};
volatile uint32_t axisStepAccum[NUM_AXES] = {0, 0, 0, 0, 0, 0};
volatile uint32_t axisPhaseInc[NUM_AXES] = {0, 0, 0, 0, 0, 0};
volatile int32_t axisStepsRemaining[NUM_AXES] = {0, 0, 0, 0, 0, 0};
volatile long axisCurrentSteps[NUM_AXES] = {0, 0, 0, 0, 0, 0};
volatile uint8_t axisStopOnLimit[NUM_AXES] = {0, 0, 0, 0, 0, 0}; // 0=none, 1=stop when triggered, 2=stop when cleared

float stepsPerDeg[NUM_AXES] = {
  STEPS_PER_DEG[0], STEPS_PER_DEG[1], STEPS_PER_DEG[2],
  STEPS_PER_DEG[3], STEPS_PER_DEG[4], STEPS_PER_DEG[5]
};
float axisMaxSpeed[NUM_AXES] = {2000.0f, 2000.0f, 2000.0f, 2000.0f, 2000.0f, 2000.0f};
bool dirInvert[NUM_AXES] = {
  DIR_INVERT[0], DIR_INVERT[1], DIR_INVERT[2],
  DIR_INVERT[3], DIR_INVERT[4], DIR_INVERT[5]
};
uint8_t enActiveLevel = EN_ACTIVE_LEVEL;
uint8_t limitActiveState = LIMIT_ACTIVE_STATE;
bool limitInvert[NUM_AXES] = {false, false, false, false, false, false};
bool isLimitTriggered(int axis);
float maxStepsLimit = 4000.0f;
float motorAccel = 2500.0f;

float currentDeg[NUM_AXES] = {0, 0, 0, 0, 0, 0};
bool motorsEnabled = false;
bool estopActive = false;
String rxBuffer = "";

void releaseJtagPinsForGpio() {
  // Frees PA15, PB3, PB4 while keeping SWD (PA13/PA14) working for ST-Link
  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_AFIO_REMAP_SWJ_NOJTAG();
}

void setMotorsEnabled(bool en) {
  motorsEnabled = en;
  uint8_t inactiveLevel = (enActiveLevel == LOW) ? HIGH : LOW;
  uint8_t level = en ? enActiveLevel : inactiveLevel;
  for (int i = 0; i < NUM_EN_GROUPS; i++) {
    digitalWrite(EN_GROUP_PINS[i], level);
  }
}

void stopAllAxesTimer() {
  noInterrupts();
  for (int i = 0; i < NUM_AXES; i++) {
    axisActive[i] = false;
    axisStepsRemaining[i] = 0;
    axisStopOnLimit[i] = 0;
  }
  interrupts();
}

void emergencyStop() {
  estopActive = true;
  stopAllAxesTimer();
  setMotorsEnabled(false);
  Serial.println("ERR:ESTOP_TRIGGERED");
}

uint32_t speedToPhaseInc(float stepsPerSec) {
  float clamped = constrain(stepsPerSec, 0.0f, (float)(STEP_TIMER_HZ - 1000UL));
  return (uint32_t)((clamped * 4294967296.0) / (double)STEP_TIMER_HZ);
}

void startAxisMotion(int axis, int8_t dirSign, float speedStepsPerSec, int32_t stepsCount, uint8_t limitMode) {
  bool pinHigh = (dirSign > 0) ^ dirInvert[axis];
  digitalWrite(DIR_PINS[axis], pinHigh ? HIGH : LOW);
  uint32_t inc = speedToPhaseInc(speedStepsPerSec);

  noInterrupts();
  axisDirSign[axis] = (dirSign >= 0) ? 1 : -1;
  axisPhaseInc[axis] = inc;
  axisStepsRemaining[axis] = stepsCount;
  axisStopOnLimit[axis] = limitMode;
  axisStepAccum[axis] = 0;
  axisActive[axis] = (inc > 0 && stepsCount != 0);
  interrupts();
}

void onStepTimer() {
  if (estopActive || !motorsEnabled) return;

  uint8_t stepMask = 0;
  for (int i = 0; i < NUM_AXES; i++) {
    if (!axisActive[i]) continue;

    uint8_t mode = axisStopOnLimit[i];
    if (mode == 1 && isLimitTriggered(i)) {
      axisActive[i] = false;
      continue;
    }
    if (mode == 2 && !isLimitTriggered(i)) {
      axisActive[i] = false;
      continue;
    }
    if (axisStepsRemaining[i] == 0) {
      axisActive[i] = false;
      continue;
    }

    uint32_t prev = axisStepAccum[i];
    uint32_t next = prev + axisPhaseInc[i];
    axisStepAccum[i] = next;
    if (next < prev) {
      digitalWrite(STEP_PINS[i], HIGH);
      stepMask |= (1U << i);
      axisCurrentSteps[i] += axisDirSign[i];
      if (axisStepsRemaining[i] > 0) {
        axisStepsRemaining[i]--;
        if (axisStepsRemaining[i] == 0) {
          axisActive[i] = false;
        }
      }
    }
  }

  if (stepMask) {
    delayMicroseconds(4);
    for (int i = 0; i < NUM_AXES; i++) {
      if (stepMask & (1U << i)) {
        digitalWrite(STEP_PINS[i], LOW);
      }
    }
  }
}

long degToSteps(int axis, float deg) {
  float clamped = constrain(deg, JOINT_MIN_DEG[axis], JOINT_MAX_DEG[axis]);
  return lroundf(clamped * stepsPerDeg[axis]);
}

float stepsToDeg(int axis, long steps) {
  return (float)steps / stepsPerDeg[axis];
}

void moveAllJointsDeg(const float targetDeg[NUM_AXES], float speedFeed) {
  if (estopActive) {
    Serial.println("ERR:ESTOP_ACTIVE_SEND_M999");
    return;
  }
  if (!motorsEnabled) {
    setMotorsEnabled(true);
  }

  float fScale = constrain(speedFeed, 5.0f, 300.0f) / 100.0f;
  float hardCap = min(maxStepsLimit, (float)(STEP_TIMER_HZ - 1000UL));
  long deltaSteps[NUM_AXES];
  float durationSec = 0.0f;
  bool anyMove = false;

  noInterrupts();
  for (int i = 0; i < NUM_AXES; i++) {
    long target = degToSteps(i, targetDeg[i]);
    deltaSteps[i] = target - axisCurrentSteps[i];
    long ad = labs(deltaSteps[i]);
    if (ad > 0) {
      anyMove = true;
      float effSpeed = constrain(axisMaxSpeed[i] * fScale, 50.0f, hardCap);
      float t = (float)ad / effSpeed;
      if (t > durationSec) durationSec = t;
    }
    currentDeg[i] = stepsToDeg(i, target);
  }
  interrupts();

  if (!anyMove || durationSec <= 0.0f) {
    Serial.println("OK");
    return;
  }

  for (int i = 0; i < NUM_AXES; i++) {
    long ad = labs(deltaSteps[i]);
    if (ad == 0) {
      noInterrupts();
      axisActive[i] = false;
      axisStepsRemaining[i] = 0;
      interrupts();
    } else {
      float axisSpeed = (float)ad / durationSec;
      int8_t dirSign = (deltaSteps[i] > 0) ? 1 : -1;
      startAxisMotion(i, dirSign, axisSpeed, (int32_t)ad, 0);
    }
  }
  Serial.println("OK");
}

unsigned long lastBlinkMs = 0;
bool ledState = false;

void updateStatusLed() {
  unsigned long now = millis();
  unsigned long blinkPeriod = hseClockOk ? 300UL : 80UL;
  if (now - lastBlinkMs >= blinkPeriod) {
    lastBlinkMs = now;
    ledState = !ledState;
    digitalWrite(PC13, ledState ? HIGH : LOW);
  }
}

enum HomeState {
  HOME_IDLE = 0,
  HOME_SEEK,
  HOME_BACKOFF,
  HOME_CLEAR,
  HOME_TOUCH
};

// Default homing order: J3, J2, J6, J5, J4, J1 (lift arm before rotating base J1, J6 before J5)
int homeOrder[NUM_AXES] = {2, 1, 5, 4, 3, 0};

HomeState homeState = HOME_IDLE;
int homeStepIdx = 0;
unsigned long homePhaseStartMs = 0;
float homeSpeedPct = 30.0f;
float homeFeedScale = 1.0f;
float homeSpeedSteps = 300.0f;
float homeBackoffSteps = 150.0f;
float homeTouchSteps = 75.0f;
float homeBackoffDeg = 2.0f;
unsigned long homeBackoffTimeoutMs = 4000UL;

int8_t getHomeDirSign(int axis) {
  // J1, J3, J5 move '-' in Control '+' mode (range [-max..0]), so their Homing return direction is '+'
  if (axis == 0 || axis == 2 || axis == 4) return 1;
  return -1;
}

void beginHomeStep(int stepIdx) {
  if (stepIdx >= NUM_AXES) {
    homeState = HOME_IDLE;
    Serial.println("OK:HOMED");
    return;
  }
  homeStepIdx = stepIdx;
  int axis = homeOrder[homeStepIdx];
  float hardCap = min(maxStepsLimit, (float)(STEP_TIMER_HZ - 1000UL));
  float hScale = constrain(homeSpeedPct, 5.0f, 100.0f) / 100.0f;
  homeSpeedSteps = constrain(axisMaxSpeed[axis] * homeFeedScale * hScale, 50.0f, hardCap);
  homeBackoffSteps = constrain(homeSpeedSteps * 0.50f, 50.0f, homeSpeedSteps);
  homeTouchSteps = constrain(homeSpeedSteps * 0.25f, 40.0f, homeSpeedSteps);

  homeState = HOME_SEEK;
  homePhaseStartMs = millis();
  Serial.print("INFO:HOMING_J");
  Serial.println(axis + 1);
  if (!isLimitTriggered(axis)) {
    startAxisMotion(axis, getHomeDirSign(axis), homeSpeedSteps, -1, 1);
  }
}

void startHoming(float speedFeed = 100.0f) {
  if (estopActive) {
    Serial.println("ERR:ESTOP_ACTIVE_SEND_M999");
    return;
  }
  stopAllAxesTimer();
  setMotorsEnabled(true);
  Serial.println("INFO:HOMING_START");

  homeFeedScale = constrain(speedFeed, 5.0f, 300.0f) / 100.0f;
  beginHomeStep(0);
}

void updateHoming() {
  if (homeState == HOME_IDLE) return;
  if (estopActive || !motorsEnabled) {
    homeState = HOME_IDLE;
    return;
  }

  int axis = homeOrder[homeStepIdx];
  unsigned long elapsed = millis() - homePhaseStartMs;

  if (homeState == HOME_SEEK) {
    if (isLimitTriggered(axis) || elapsed > 25000UL) {
      if (!isLimitTriggered(axis)) {
        noInterrupts();
        axisActive[axis] = false;
        interrupts();
        Serial.print("WARN:HOME_TIMEOUT_J");
        Serial.println(axis + 1);
      }
      if (isLimitTriggered(axis)) {
        homeState = HOME_BACKOFF;
        homePhaseStartMs = millis();
        startAxisMotion(axis, -getHomeDirSign(axis), homeBackoffSteps, -1, 2);
      } else {
        noInterrupts();
        axisCurrentSteps[axis] = 0;
        interrupts();
        currentDeg[axis] = 0.0f;
        beginHomeStep(homeStepIdx + 1);
      }
    }
  } else if (homeState == HOME_BACKOFF) {
    if (!isLimitTriggered(axis) || elapsed > homeBackoffTimeoutMs) {
      long clearSteps = (homeBackoffDeg > 0.05f) ? lroundf(homeBackoffDeg * stepsPerDeg[axis]) : 0;
      if (clearSteps > 0) {
        homeState = HOME_CLEAR;
        homePhaseStartMs = millis();
        startAxisMotion(axis, -getHomeDirSign(axis), homeBackoffSteps, (int32_t)clearSteps, 0);
      } else {
        homeState = HOME_TOUCH;
        homePhaseStartMs = millis();
        startAxisMotion(axis, getHomeDirSign(axis), homeTouchSteps, -1, 1);
      }
    }
  } else if (homeState == HOME_CLEAR) {
    noInterrupts();
    bool done = !axisActive[axis];
    interrupts();
    if (done || elapsed > homeBackoffTimeoutMs) {
      homeState = HOME_TOUCH;
      homePhaseStartMs = millis();
      startAxisMotion(axis, getHomeDirSign(axis), homeTouchSteps, -1, 1);
    }
  } else if (homeState == HOME_TOUCH) {
    if (isLimitTriggered(axis) || elapsed > max(homeBackoffTimeoutMs, 6000UL)) {
      noInterrupts();
      axisActive[axis] = false;
      axisCurrentSteps[axis] = 0;
      interrupts();
      currentDeg[axis] = 0.0f;
      Serial.print("OK:HOME_J");
      Serial.println(axis + 1);
      beginHomeStep(homeStepIdx + 1);
    }
  }
}

bool isLimitTriggered(int axis) {
  bool triggered = (digitalRead(LIMIT_PINS[axis]) == limitActiveState);
  return limitInvert[axis] ? !triggered : triggered;
}

void reportStatus() {
  Serial.print("POS:");
  for (int i = 0; i < NUM_AXES; i++) {
    noInterrupts();
    long st = axisCurrentSteps[i];
    interrupts();
    Serial.print(" J");
    Serial.print(i + 1);
    Serial.print("=");
    Serial.print(stepsToDeg(i, st), 2);
  }
  Serial.print(" | SENS:");
  for (int i = 0; i < NUM_AXES; i++) {
    int triggered = isLimitTriggered(i) ? 1 : 0;
    Serial.print(" S");
    Serial.print(i + 1);
    Serial.print("=");
    Serial.print(triggered);
  }
  Serial.print(" | EN=");
  Serial.print(motorsEnabled ? 1 : 0);
  Serial.println();
}

float parseKeyFloat(const String &line, const char *key, float fallback) {
  int idx = line.indexOf(key);
  if (idx < 0) return fallback;
  int start = idx + strlen(key);
  int end = start;
  while (end < (int)line.length()) {
    char ch = line.charAt(end);
    if ((ch >= '0' && ch <= '9') || ch == '.' || ch == '-' || ch == '+') {
      end++;
    } else {
      break;
    }
  }
  if (end == start) return fallback;
  return line.substring(start, end).toFloat();
}

void handleLine(String line) {
  line.trim();
  if (line.length() == 0 || line.startsWith(";")) return;

  // Strip inline G-code comment
  int semi = line.indexOf(';');
  if (semi >= 0) {
    line = line.substring(0, semi);
    line.trim();
    if (line.length() == 0) return;
  }

  // 1. PAROL6 Studio runtime configuration: $CFG,STEPS,... | $CFG,DIR,... | $CFG,LEVEL,... | $CFG,ACCEL,...
  if (line.startsWith("$CFG,STEPS,")) {
    int startIdx = 11;
    for (int k = 0; k < NUM_AXES; k++) {
      int comma = line.indexOf(',', startIdx);
      float v = (comma < 0) ? line.substring(startIdx).toFloat() : line.substring(startIdx, comma).toFloat();
      if (v > 0.01f) stepsPerDeg[k] = v;
      if (comma < 0) break;
      startIdx = comma + 1;
    }
    Serial.println("OK:CFG_STEPS");
    return;
  }
  if (line.startsWith("$CFG,DIR,")) {
    int startIdx = 9;
    for (int k = 0; k < NUM_AXES; k++) {
      int comma = line.indexOf(',', startIdx);
      int v = (comma < 0) ? line.substring(startIdx).toInt() : line.substring(startIdx, comma).toInt();
      dirInvert[k] = (v != 0);
      if (comma < 0) break;
      startIdx = comma + 1;
    }
    Serial.println("OK:CFG_DIR");
    return;
  }
  if (line.startsWith("$CFG,LIMINV,")) {
    int startIdx = 12;
    for (int k = 0; k < NUM_AXES; k++) {
      int comma = line.indexOf(',', startIdx);
      int v = (comma < 0) ? line.substring(startIdx).toInt() : line.substring(startIdx, comma).toInt();
      limitInvert[k] = (v != 0);
      if (comma < 0) break;
      startIdx = comma + 1;
    }
    Serial.println("OK:CFG_LIMINV");
    return;
  }
  if (line.startsWith("$CFG,LEVEL,")) {
    int c1 = line.indexOf(',', 11);
    if (c1 > 0) {
      enActiveLevel = (line.substring(11, c1).toInt() != 0) ? HIGH : LOW;
      limitActiveState = (line.substring(c1 + 1).toInt() != 0) ? HIGH : LOW;
      setMotorsEnabled(motorsEnabled);
    }
    Serial.println("OK:CFG_LEVEL");
    return;
  }
  if (line.startsWith("$CFG,ACCEL,")) {
    int c1 = line.indexOf(',', 11);
    if (c1 > 0) {
      float acc = line.substring(11, c1).toFloat();
      float mx = line.substring(c1 + 1).toFloat();
      if (acc >= 50.0f) motorAccel = acc;
      if (mx >= 100.0f) maxStepsLimit = mx;
    }
    Serial.println("OK:CFG_ACCEL");
    return;
  }
  if (line.startsWith("$CFG,HOME,")) {
    int c1 = line.indexOf(',', 10);
    if (c1 > 0) {
      homeBackoffDeg = constrain(line.substring(10, c1).toFloat(), 0.0f, 45.0f);
      int c2 = line.indexOf(',', c1 + 1);
      if (c2 > 0) {
        homeBackoffTimeoutMs = (unsigned long)constrain(line.substring(c1 + 1, c2).toInt(), 500, 20000);
        homeSpeedPct = constrain(line.substring(c2 + 1).toFloat(), 5.0f, 100.0f);
      } else {
        homeBackoffTimeoutMs = (unsigned long)constrain(line.substring(c1 + 1).toInt(), 500, 20000);
      }
    }
    Serial.println("OK:CFG_HOME");
    return;
  }
  if (line.startsWith("$CFG,SPEED,")) {
    int startIdx = 11;
    for (int k = 0; k < NUM_AXES; k++) {
      int comma = line.indexOf(',', startIdx);
      float v = (comma < 0) ? line.substring(startIdx).toFloat() : line.substring(startIdx, comma).toFloat();
      if (v >= 50.0f && v <= 25000.0f) axisMaxSpeed[k] = v;
      if (comma < 0) break;
      startIdx = comma + 1;
    }
    Serial.println("OK:CFG_SPEED");
    return;
  }
  if (line.startsWith("$CFG,HORDER,")) {
    int startIdx = 12;
    bool used[NUM_AXES] = {false, false, false, false, false, false};
    int parsed[NUM_AXES];
    int count = 0;
    for (int k = 0; k < NUM_AXES; k++) {
      int comma = line.indexOf(',', startIdx);
      int ax = (comma < 0) ? line.substring(startIdx).toInt() : line.substring(startIdx, comma).toInt();
      if (ax >= 1 && ax <= NUM_AXES && !used[ax - 1]) {
        used[ax - 1] = true;
        parsed[count++] = ax - 1;
      }
      if (comma < 0) break;
      startIdx = comma + 1;
    }
    if (count == NUM_AXES) {
      for (int k = 0; k < NUM_AXES; k++) homeOrder[k] = parsed[k];
    }
    Serial.println("OK:CFG_HORDER");
    return;
  }

  // 2. PAROL6 Studio direct stream: $MJ,j1,j2,j3,j4,j5,j6,speed
  if (line.startsWith("$MJ,")) {
    float vals[7] = {0, 0, 0, 0, 0, 0, 1000};
    int startIdx = 4;
    for (int k = 0; k < 7; k++) {
      int comma = line.indexOf(',', startIdx);
      if (comma < 0) {
        vals[k] = line.substring(startIdx).toFloat();
        break;
      }
      vals[k] = line.substring(startIdx, comma).toFloat();
      startIdx = comma + 1;
    }
    moveAllJointsDeg(vals, vals[6]);
    return;
  }

  // 2. Dwell: $DWELL,ms or G4 P<ms>
  if (line.startsWith("$DWELL,")) {
    delay((unsigned long)max(0L, line.substring(7).toInt()));
    Serial.println("OK");
    return;
  }
  if (line.startsWith("G4 ")) {
    float p = parseKeyFloat(line, "P", 0.0f);
    if (p > 0) delay((unsigned long)p);
    Serial.println("OK");
    return;
  }

  // 3. G0 Joint move: G0 J1=... J2=... ... F...
  if (line.startsWith("G0 ") && line.indexOf("J1=") >= 0) {
    float target[NUM_AXES];
    for (int i = 0; i < NUM_AXES; i++) {
      String key = "J" + String(i + 1) + "=";
      target[i] = parseKeyFloat(line, key.c_str(), currentDeg[i]);
    }
    float f = parseKeyFloat(line, "F", 1000.0f);
    moveAllJointsDeg(target, f);
    return;
  }

  // 4. Homing / Status / Motor Enable / E-Stop
  if (line.startsWith("G28")) {
    float f = parseKeyFloat(line, "F", 1000.0f);
    startHoming(f);
  } else if (line == "M114" || line == "STATUS" || line == "S") {
    reportStatus();
  } else if (line == "M17") {
    estopActive = false;
    setMotorsEnabled(true);
    Serial.println("OK:MOTORS_ON");
  } else if (line == "M18" || line == "M84") {
    setMotorsEnabled(false);
    Serial.println("OK:MOTORS_OFF");
  } else if (line == "M112") {
    emergencyStop();
  } else if (line == "M999") {
    estopActive = false;
    Serial.println("OK:ESTOP_CLEARED");
  } else if (line.startsWith("G21") || line.startsWith("G90") || line.startsWith("F") || line == "M2") {
    Serial.println("OK");
  } else {
    Serial.print("OK:IGNORED:");
    Serial.println(line);
  }
}

void initMotorAndLimitPins() {
  for (int i = 0; i < NUM_EN_GROUPS; i++) {
    pinMode(EN_GROUP_PINS[i], OUTPUT);
    digitalWrite(EN_GROUP_PINS[i], EN_INACTIVE_LEVEL);
  }

  for (int i = 0; i < NUM_AXES; i++) {
    pinMode(LIMIT_PINS[i], LIMIT_INPUT_MODE);
    pinMode(STEP_PINS[i], OUTPUT);
    digitalWrite(STEP_PINS[i], LOW);
    pinMode(DIR_PINS[i], OUTPUT);
    digitalWrite(DIR_PINS[i], dirInvert[i] ? HIGH : LOW);
  }

  setMotorsEnabled(false);

  stepTimer = new HardwareTimer(TIM2);
  stepTimer->setOverflow(STEP_TIMER_HZ, HERTZ_FORMAT);
  stepTimer->attachInterrupt(onStepTimer);
  stepTimer->resume();
}

void setup() {
  releaseJtagPinsForGpio();

  // Hold USB D+ (PA12) LOW for 250ms so Windows USB 3.0 xHCI detects a full unplug/replug on chip Reset
  pinMode(PA12, OUTPUT);
  digitalWrite(PA12, LOW);
  delay(250);
  pinMode(PA12, INPUT);

  initMotorAndLimitPins();
  pinMode(PC13, OUTPUT);

  Serial.begin(SERIAL_BAUD);
  unsigned long tUsb = millis();
  while (!Serial && (millis() - tUsb < 1200UL)) {
    delay(10);
  }
  Serial.println("PAROL6 STM32F103VET6 READY");
}

void loop() {
  updateStatusLed();
  updateHoming();

  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (rxBuffer.length() > 0) {
        handleLine(rxBuffer);
        rxBuffer = "";
      }
    } else {
      if (rxBuffer.length() < 160) {
        rxBuffer += c;
      }
    }
  }
}
