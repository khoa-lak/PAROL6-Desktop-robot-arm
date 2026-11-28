/**
 * PAROL6 6-DOF Stepper Controller Firmware for STM32F103VET6
 * Compatible with PAROL6 Studio USB Serial Protocol ($MJ, G0, G28, M17/M18, M114, M112)
 */
#include <Arduino.h>
#include <AccelStepper.h>
#include <MultiStepper.h>
#include "iodefs.h"

#ifdef USBCON
#define Serial SerialUSB
#endif

#define NUM_AXES 6
#define NUM_EN_GROUPS 3
#define SERIAL_BAUD 115200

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

AccelStepper* steppers[NUM_AXES] = {nullptr};

MultiStepper multiStepper;

float stepsPerDeg[NUM_AXES] = {
  STEPS_PER_DEG[0], STEPS_PER_DEG[1], STEPS_PER_DEG[2],
  STEPS_PER_DEG[3], STEPS_PER_DEG[4], STEPS_PER_DEG[5]
};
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

void emergencyStop() {
  estopActive = true;
  for (int i = 0; i < NUM_AXES; i++) {
    if (steppers[i]) {
      steppers[i]->stop();
      steppers[i]->setCurrentPosition(steppers[i]->currentPosition());
    }
  }
  setMotorsEnabled(false);
  Serial.println("ERR:ESTOP_TRIGGERED");
}

long degToSteps(int axis, float deg) {
  float clamped = constrain(deg, JOINT_MIN_DEG[axis], JOINT_MAX_DEG[axis]);
  float sign = dirInvert[axis] ? -1.0f : 1.0f;
  return lroundf(clamped * stepsPerDeg[axis] * sign);
}

float stepsToDeg(int axis, long steps) {
  float sign = dirInvert[axis] ? -1.0f : 1.0f;
  return (float)steps / (stepsPerDeg[axis] * sign);
}

void applySpeedLimit(float speedFeed) {
  float scaled = constrain(speedFeed * 4.0f, 200.0f, maxStepsLimit);
  for (int i = 0; i < NUM_AXES; i++) {
    if (steppers[i]) {
      steppers[i]->setMaxSpeed(scaled);
      steppers[i]->setAcceleration(motorAccel);
    }
  }
}

void moveAllJointsDeg(const float targetDeg[NUM_AXES], float speedFeed) {
  if (estopActive) {
    Serial.println("ERR:ESTOP_ACTIVE_SEND_M999");
    return;
  }
  if (!motorsEnabled) {
    setMotorsEnabled(true);
  }
  applySpeedLimit(speedFeed);

  long targetSteps[NUM_AXES];
  for (int i = 0; i < NUM_AXES; i++) {
    targetSteps[i] = degToSteps(i, targetDeg[i]);
    currentDeg[i] = stepsToDeg(i, targetSteps[i]);
  }

  multiStepper.moveTo(targetSteps);
  // Blocking coordinated run so all 6 joints arrive synchronously
  while (multiStepper.run()) {
    // Allow immediate E-Stop via serial while moving
    while (Serial.available()) {
      char c = (char)Serial.read();
      if (c == '!' || c == 0x18) {
        emergencyStop();
        return;
      }
    }
  }
  Serial.println("OK");
}

void homeAllAxes() {
  if (estopActive) {
    Serial.println("ERR:ESTOP_ACTIVE_SEND_M999");
    return;
  }
  setMotorsEnabled(true);
  Serial.println("INFO:HOMING_START");

  for (int i = 0; i < NUM_AXES; i++) {
    steppers[i]->setMaxSpeed(1200.0f);
    steppers[i]->setAcceleration(1500.0f);
    long dirSign = dirInvert[i] ? 1L : -1L;

    // Move toward limit sensor until triggered (safety timeout 15s per axis)
    unsigned long t0 = millis();
    steppers[i]->setSpeed(800.0f * dirSign);
    while (!isLimitTriggered(i)) {
      steppers[i]->runSpeed();
      if (millis() - t0 > 15000UL) {
        Serial.print("WARN:HOME_TIMEOUT_J");
        Serial.println(i + 1);
        break;
      }
    }

    // Back off until sensor clears, then slowly re-touch Home so LED stays RED at Home
    if (isLimitTriggered(i)) {
      steppers[i]->setSpeed(-400.0f * dirSign);
      unsigned long t1 = millis();
      while (isLimitTriggered(i) && (millis() - t1 < 3000UL)) {
        steppers[i]->runSpeed();
      }
      steppers[i]->setSpeed(200.0f * dirSign);
      unsigned long t2 = millis();
      while (!isLimitTriggered(i) && (millis() - t2 < 3000UL)) {
        steppers[i]->runSpeed();
      }
    }

    steppers[i]->setCurrentPosition(0);
    currentDeg[i] = 0.0f;
  }

  Serial.println("OK:HOMED");
}

bool isLimitTriggered(int axis) {
  bool triggered = (digitalRead(LIMIT_PINS[axis]) == limitActiveState);
  return limitInvert[axis] ? !triggered : triggered;
}

void reportStatus() {
  Serial.print("POS:");
  for (int i = 0; i < NUM_AXES; i++) {
    Serial.print(" J");
    Serial.print(i + 1);
    Serial.print("=");
    Serial.print(stepsToDeg(i, steppers[i]->currentPosition()), 2);
  }
  Serial.print(" | SENS:");
  for (int i = 0; i < NUM_AXES; i++) {
    int triggered = isLimitTriggered(i) ? 1 : 0;
    Serial.print(" S");
    Serial.print(i + 1);
    Serial.print("=");
    Serial.print(triggered);
  }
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
      if (steppers[k]) steppers[k]->setPinsInverted(dirInvert[k], false, false);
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
    homeAllAxes();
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
    steppers[i] = new AccelStepper(AccelStepper::DRIVER, STEP_PINS[i], DIR_PINS[i]);
    steppers[i]->setPinsInverted(dirInvert[i], false, false);
    steppers[i]->setMaxSpeed(maxStepsLimit);
    steppers[i]->setAcceleration(motorAccel);
    steppers[i]->setMinPulseWidth(5); // 5 us pulse width safe for TB6600/A4988/TMC2209
    multiStepper.addStepper(*steppers[i]);
  }

  setMotorsEnabled(true);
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

unsigned long lastBlinkMs = 0;
bool ledState = false;

void loop() {
  unsigned long now = millis();

  unsigned long blinkPeriod = hseClockOk ? 300UL : 80UL;
  if (now - lastBlinkMs >= blinkPeriod) {
    lastBlinkMs = now;
    ledState = !ledState;
    digitalWrite(PC13, ledState ? HIGH : LOW);
  }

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
