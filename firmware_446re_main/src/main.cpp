#include <Arduino.h>

// ===== Pins（M0=左前, M1=右前, M2=左後, M3=右後）=====
const uint32_t PIN_LED       = PC4;
const uint32_t PIN_EMS       = PA7;  // High＝解除
const uint32_t PIN_BATT      = PA4;
const uint32_t PIN_NSLEEP    = PA6;  // 4輪共通
const uint32_t PIN_EN[4]     = {PC6_ALT1, PC7_ALT1, PC8_ALT1, PC9_ALT1};  // TIM8
const uint32_t PIN_PH[4]     = {PB12, PB13, PB14, PB15};
const uint32_t PIN_NFAULT[4] = {PC0, PC1, PC2, PC3};  // Low＝異常
HardwareSerial AtomSerial(PC11, PC10);                // RX, TX

// ===== 向き =====
const int8_t WHEEL_DIR[4] = {1, -1, 1, -1};  // 前進で逆に回る車輪は符号を反転
const int8_t ENC_SIGN     = -1;              // PH=Hでカウントが減るため

// ===== Constants =====
const float MAX_RPM        = 100.0f;  // 約0.36m/s
const float TURN_RPM       = 80.0f;
const float ACCEL          = 200.0f;  // [rpm/s]
const float COUNTS_PER_REV = 1320.0f;
const float BATT_RATIO     = 6.1f;
const float FF_OFFSET      = 0.57f;  // FFは12Vで測った値
const float FF_SLOPE       = 0.0016f;
const float KP             = 0.002f;
const float KI             = 0.02f;
const uint32_t CTRL_US         = 10000;
const uint32_t LINK_TIMEOUT_MS = 200;
const uint32_t STALL_MS        = 500;
const uint8_t  HEADER          = 0x7F;  // 指令は±100なので重ならない

// ===== Globals =====
TIM_HandleTypeDef henc[4];
uint16_t lastCount[4];
float    target[4], speed[4], integ[4];
uint32_t stallMs[4];
float    cmdV = 0, cmdW = 0;  // -1〜1（Wは左旋回が＋）
float    vbat = 12.0f;
bool     driving = false;
bool     padOk = false;
uint32_t lastRxMs = 0;
const char *stopReason = "BOOT";
int      stopWheel = -1;

// ===== Prototypes =====
void readAtom();
void checkStop();
void controlStep(float dt);
void printStatus();
void startDrive();
void stopDrive(const char *reason, int wheel = -1);
void setDuty(int i, float duty);
void initEncPins(GPIO_TypeDef *port, uint32_t pins, uint32_t af);
void initEncoder(int i, TIM_TypeDef *tim);

// 水晶8MHz → CPU 168MHz、USB 48MHz
extern "C" void SystemClock_Config(void) {
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitTypeDef osc = {};
  osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  osc.HSEState = RCC_HSE_ON;
  osc.PLL.PLLState = RCC_PLL_ON;
  osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  osc.PLL.PLLM = 4;
  osc.PLL.PLLN = 168;
  osc.PLL.PLLP = RCC_PLLP_DIV2;
  osc.PLL.PLLQ = 7;
  osc.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&osc) != HAL_OK) return;  // 失敗なら内蔵16MHzのまま

  RCC_ClkInitTypeDef clk = {};
  clk.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                  RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
  clk.APB1CLKDivider = RCC_HCLK_DIV4;
  clk.APB2CLKDivider = RCC_HCLK_DIV2;
  HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5);
}

void setup() {
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_EMS, INPUT);
  pinMode(PIN_NSLEEP, OUTPUT);
  digitalWrite(PIN_NSLEEP, LOW);
  analogReadResolution(12);
  analogWriteFrequency(20000);
  analogWriteResolution(12);
  for (int i = 0; i < 4; i++) {
    pinMode(PIN_NFAULT[i], INPUT);
    pinMode(PIN_PH[i], OUTPUT);
    analogWrite(PIN_EN[i], 0);
  }

  __HAL_RCC_TIM1_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();
  __HAL_RCC_TIM4_CLK_ENABLE();
  initEncPins(GPIOA, GPIO_PIN_8 | GPIO_PIN_9, GPIO_AF1_TIM1);
  initEncPins(GPIOA, GPIO_PIN_15, GPIO_AF1_TIM2);
  initEncPins(GPIOB, GPIO_PIN_3, GPIO_AF1_TIM2);
  initEncPins(GPIOB, GPIO_PIN_4 | GPIO_PIN_5, GPIO_AF2_TIM3);
  initEncPins(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_AF2_TIM4);
  initEncoder(0, TIM1);
  initEncoder(1, TIM2);
  initEncoder(2, TIM3);
  initEncoder(3, TIM4);

  SerialUSB.begin();
  AtomSerial.begin(115200);
}

void loop() {
  static uint32_t lastUs = 0;
  readAtom();
  checkStop();
  uint32_t now = micros();
  if (now - lastUs >= CTRL_US) {
    controlStep((now - lastUs) * 1e-6f);
    lastUs = now;
  }
  printStatus();
}

// ===== ATOMからの指令 [HEADER, v, w, flags, 合計] =====
void readAtom() {
  static uint8_t buf[5];
  static uint8_t n = 0;
  static bool lastStart = false;
  while (AtomSerial.available()) {
    buf[n] = AtomSerial.read();
    if (buf[0] != HEADER) continue;
    if (++n < 5) continue;
    n = 0;
    if ((uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]) != buf[4]) continue;

    lastRxMs = millis();
    cmdV  = (int8_t)buf[1] / 100.0f;
    cmdW  = (int8_t)buf[2] / 100.0f;
    padOk = buf[3] & 1;
    bool start = buf[3] & 2;
    if (buf[3] & 4) stopDrive("X");
    else if (start && !lastStart) startDrive();
    lastStart = start;
  }
}

// ===== 運転・停止 =====
void startDrive() {
  if (driving || !padOk || cmdV != 0 || cmdW != 0 || !digitalRead(PIN_EMS)) return;
  for (int i = 0; i < 4; i++) {
    target[i]  = 0;
    integ[i]   = 0;
    stallMs[i] = millis();
  }
  digitalWrite(PIN_NSLEEP, HIGH);
  delay(2);  // ドライバの起動待ち
  driving = true;
}

void stopDrive(const char *reason, int wheel) {
  for (int i = 0; i < 4; i++) analogWrite(PIN_EN[i], 0);
  digitalWrite(PIN_NSLEEP, LOW);
  driving    = false;
  stopReason = reason;
  stopWheel  = wheel;
}

void checkStop() {
  if (!driving) return;
  if (millis() - lastRxMs > LINK_TIMEOUT_MS) return stopDrive("ATOM");
  if (!padOk) return stopDrive("PS4");
  if (!digitalRead(PIN_EMS)) return stopDrive("EMS");
  for (int i = 0; i < 4; i++) {
    if (!digitalRead(PIN_NFAULT[i])) return stopDrive("FAULT", i);
  }
}

// ===== 速度制御（PI＋FF）=====
void controlStep(float dt) {
  vbat += 0.05f * (analogRead(PIN_BATT) * 3.3f / 4095 * BATT_RATIO - vbat);

  for (int i = 0; i < 4; i++) {
    uint16_t count = __HAL_TIM_GET_COUNTER(&henc[i]);
    speed[i] = ENC_SIGN * (int16_t)(count - lastCount[i]) / COUNTS_PER_REV / dt * 60.0f;
    lastCount[i] = count;
    if (!driving) continue;

    float side = (i % 2) ? 1.0f : -1.0f;  // 右＋、左−
    float goal = WHEEL_DIR[i] * (cmdV * MAX_RPM + side * cmdW * TURN_RPM);
    float next = constrain(goal, target[i] - ACCEL * dt, target[i] + ACCEL * dt);
    if (next * target[i] <= 0) integ[i] = 0;  // 停止・反転でI項をリセット
    target[i] = next;

    // 指令どおりに回らない（ロック・断線・逆接続）なら止める
    bool moving = fabsf(next) < 30.0f || speed[i] * copysignf(1.0f, next) > 5.0f;
    if (moving) stallMs[i] = millis();
    if (millis() - stallMs[i] > STALL_MS) {
      stopDrive("STALL", i);
      continue;
    }

    float duty = 0;
    if (next != 0) {
      float err = next - speed[i];
      duty = copysignf(FF_OFFSET, next) + FF_SLOPE * next + KP * err + KI * (integ[i] + err * dt);
      if (fabsf(duty) < 1.0f) integ[i] += err * dt;  // ワインドアップ対策
      duty = constrain(duty, -1.0f, 1.0f) * 12.0f / max(vbat, 9.0f);  // 電池電圧の補正
    }
    setDuty(i, duty);
  }
}

void setDuty(int i, float duty) {
  digitalWrite(PIN_PH[i], duty >= 0 ? HIGH : LOW);
  analogWrite(PIN_EN[i], (uint32_t)(min(fabsf(duty), 1.0f) * 4095));
}

// ===== 表示（前進が＋、目標/実測 rpm）=====
void printStatus() {
  static uint32_t lastPrint = 0, lastBlink = 0;
  bool linkOk = padOk && millis() - lastRxMs <= LINK_TIMEOUT_MS;
  if (millis() - lastBlink >= (linkOk ? 500u : 100u)) {
    lastBlink = millis();
    digitalWrite(PIN_LED, !digitalRead(PIN_LED));
  }
  if (millis() - lastPrint < 200 || SerialUSB.availableForWrite() < 100) return;
  lastPrint = millis();

  if (driving) {
    SerialUSB.print("DRIVE");
  } else {
    SerialUSB.print("STOP:");
    SerialUSB.print(stopReason);
    if (stopWheel >= 0) SerialUSB.print(stopWheel);
  }
  SerialUSB.print("\t");
  SerialUSB.print(vbat, 1);
  for (int i = 0; i < 4; i++) {
    SerialUSB.print("\t");
    SerialUSB.print(driving ? (int)(WHEEL_DIR[i] * target[i]) : 0);
    SerialUSB.print("/");
    SerialUSB.print((int)(WHEEL_DIR[i] * speed[i]));
  }
  SerialUSB.println();
}

// ===== Encoder =====
void initEncPins(GPIO_TypeDef *port, uint32_t pins, uint32_t af) {
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  GPIO_InitTypeDef gpio = {};
  gpio.Pin       = pins;
  gpio.Mode      = GPIO_MODE_AF_PP;
  gpio.Pull      = GPIO_PULLUP;
  gpio.Alternate = af;
  HAL_GPIO_Init(port, &gpio);
}

void initEncoder(int i, TIM_TypeDef *tim) {
  henc[i].Instance         = tim;
  henc[i].Init.CounterMode = TIM_COUNTERMODE_UP;
  henc[i].Init.Period      = 0xFFFF;

  TIM_Encoder_InitTypeDef enc = {};
  enc.EncoderMode  = TIM_ENCODERMODE_TI12;
  enc.IC1Polarity  = TIM_ICPOLARITY_RISING;
  enc.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  enc.IC1Filter    = 10;
  enc.IC2Polarity  = TIM_ICPOLARITY_RISING;
  enc.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  enc.IC2Filter    = 10;
  HAL_TIM_Encoder_Init(&henc[i], &enc);
  HAL_TIM_Encoder_Start(&henc[i], TIM_CHANNEL_ALL);
}