#include <Arduino.h>

// ===== Pins =====
const uint32_t PIN_EN     = 7;    // D7 (PA8, TIM1_CH1)
const uint32_t PIN_PH     = PC4;
const uint32_t PIN_NSLEEP = PC8;
const uint32_t PIN_NFAULT = PC6;

// ===== Constants =====
const uint32_t PWM_FREQ_HZ    = 20000;
const uint8_t  PWM_BITS       = 12;
const uint32_t PWM_MAX        = (1 << PWM_BITS) - 1;  // 4095
const uint8_t  ENC_FILTER     = 10;
const float    COUNTS_PER_REV = 1320.0f;
const int8_t   ENC_SIGN       = -1;     // PH=Hで速度が正になるように反転
const float FF_OFFSET = 0.57f;    // 回り始めに必要なデューティ
const float FF_SLOPE  = 0.0016f;  // [duty/rpm]

const uint32_t CTRL_PERIOD_US = 10000;  // 10ms（100Hz）
const uint8_t  PRINT_EVERY    = 5;      // 50msごとに表示

const float KP = 0.002f;  // [duty/rpm]
const float KI = 0.02f;   // [duty/(rpm·s)]

const float    TARGETS_RPM[] = {100.0f, 200.0f, 0.0f, -100.0f, 0.0f};
const uint8_t  NUM_TARGETS   = sizeof(TARGETS_RPM) / sizeof(TARGETS_RPM[0]);
const uint32_t STEP_MS       = 3000;

// ===== Globals =====
TIM_HandleTypeDef htim5;
bool     running   = false;
uint32_t startMs   = 0;
uint32_t lastUs    = 0;
int32_t  lastCount = 0;
float    integ     = 0.0f;
uint8_t  printCnt  = 0;

// ===== Prototypes =====
void initEncoderTim5();
void startRun();
void stopRun();
void controlStep(float targetRpm);
void setDuty(float duty);

void setup() {
  Serial.begin(115200);
  initEncoderTim5();

  pinMode(PIN_PH, OUTPUT);
  pinMode(PIN_NSLEEP, OUTPUT);
  pinMode(PIN_NFAULT, INPUT_PULLUP);
  digitalWrite(PIN_NSLEEP, LOW);

  analogWriteFrequency(PWM_FREQ_HZ);
  analogWriteResolution(PWM_BITS);
  analogWrite(PIN_EN, 0);
}

void loop() {
  if (!running) {
    if (digitalRead(USER_BTN) == LOW) startRun();
    return;
  }

  uint32_t step = (millis() - startMs) / STEP_MS;
  if (step >= NUM_TARGETS) {
    stopRun();
    return;
  }

  if (micros() - lastUs >= CTRL_PERIOD_US) {
    controlStep(TARGETS_RPM[step]);
  }
}

// ===== Run control =====
void startRun() {
  integ     = 0.0f;
  lastCount = (int32_t)__HAL_TIM_GET_COUNTER(&htim5);
  lastUs    = micros();
  startMs   = millis();
  digitalWrite(PIN_NSLEEP, HIGH);
  delay(1);
  running = true;
  Serial.println("target,speed,duty");
}

void stopRun() {
  setDuty(0.0f);
  digitalWrite(PIN_NSLEEP, LOW);
  running = false;
}

// ===== Speed PI =====
void controlStep(float targetRpm) {
  uint32_t nowUs = micros();
  float dt = (nowUs - lastUs) * 1e-6f;
  lastUs = nowUs;

  int32_t count = (int32_t)__HAL_TIM_GET_COUNTER(&htim5);
  float speedRpm = ENC_SIGN * (count - lastCount) / COUNTS_PER_REV / dt * 60.0f;
  lastCount = count;

  float err  = targetRpm - speedRpm;
  float duty = 0.0f;
  if (targetRpm == 0.0f) {
    integ = 0.0f;  // 停止指令ではI項をリセットしてデューティ0
  } else {
    float ff = copysignf(FF_OFFSET + FF_SLOPE * fabsf(targetRpm), targetRpm);
    duty = ff + KP * err + KI * (integ + err * dt);
    if (duty > -1.0f && duty < 1.0f) integ += err * dt;  // ワインドアップ対策
    duty = constrain(duty, -1.0f, 1.0f);
  }
  setDuty(duty);

  if (++printCnt >= PRINT_EVERY) {
    printCnt = 0;
    Serial.print(targetRpm); Serial.print(',');
    Serial.print(speedRpm);  Serial.print(',');
    Serial.println(duty);
  }
}

// ===== Motor =====
void setDuty(float duty) {
  digitalWrite(PIN_PH, duty >= 0.0f ? HIGH : LOW);
  analogWrite(PIN_EN, (uint32_t)(fabsf(duty) * PWM_MAX));
}

// ===== Encoder =====
// initEncoderTim5() は前回のものをそのまま置く
void initEncoderTim5() {
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_TIM5_CLK_ENABLE();

  GPIO_InitTypeDef gpio = {};
  gpio.Pin       = GPIO_PIN_0 | GPIO_PIN_1;  // A0, A1
  gpio.Mode      = GPIO_MODE_AF_PP;
  gpio.Pull      = GPIO_PULLUP;
  gpio.Speed     = GPIO_SPEED_FREQ_LOW;
  gpio.Alternate = GPIO_AF2_TIM5;
  HAL_GPIO_Init(GPIOA, &gpio);

  htim5.Instance           = TIM5;
  htim5.Init.Prescaler     = 0;
  htim5.Init.CounterMode   = TIM_COUNTERMODE_UP;
  htim5.Init.Period        = 0xFFFFFFFF;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;

  TIM_Encoder_InitTypeDef enc = {};
  enc.EncoderMode  = TIM_ENCODERMODE_TI12;  // A・B両方の両エッジを数える（4逓倍）
  enc.IC1Polarity  = TIM_ICPOLARITY_RISING;
  enc.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  enc.IC1Filter    = ENC_FILTER;
  enc.IC2Polarity  = TIM_ICPOLARITY_RISING;
  enc.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  enc.IC2Filter    = ENC_FILTER;
  HAL_TIM_Encoder_Init(&htim5, &enc);
  HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL);
}