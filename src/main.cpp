#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>
#include <stdio.h>

// ============================================================================
// USER CONFIGURATION / TUNING BLOCK
// ============================================================================
// CONTROL MODE:
//   Roll/Pitch = ANGLE mode (RC stick -> target angle in degrees; P on angle
//                error, D damping on measured gyro rate, small I trim).
//   Yaw        = HEADING HOLD + RATE mode. RC stick commands a yaw rate; when
//                the stick is centered the controller locks the current
//                heading and actively corrects drift with an outer heading
//                loop around the yaw-rate PID.
//
// This is intentionally conservative / slightly under-tuned for an F-450,
// 1000KV motors, 3S LiPo, and 30A ESCs. Tune with PROPS REMOVED first.
// PID output units are microseconds of motor differential (ESC pulse width).

// --- Control loop -----------------------------------------------------------
#define CONTROL_LOOP_HZ 250
#define LOOP_PERIOD_US (1000000UL / CONTROL_LOOP_HZ)

// --- Independent watchdog (opt-in) ------------------------------------------
// IWDG resets the MCU (and cuts motors via setup()'s 1000 us init) if the main
// loop hangs for > ~19 ms. DISABLED by default: on STM32F1 the IWDG survives a
// system reset and would keep resetting the HID bootloader during flashing
// (bricking upload). Enable only after final flashing, immediately before
// flight. Feed happens once per loop() iteration.
#define ENABLE_IWDG 0

// --- Bench-test safety ------------------------------------------------------
// BENCH_TEST_MODE = 1: props-off bench mode. Motor outputs are hard-capped at
// BENCH_MAX_OUTPUT_US (and the OLED shows live motor outputs even when armed).
// Set to 0 only when ready for a real props-on maiden hover (2000 us cap).
#define BENCH_TEST_MODE 0
#define BENCH_MAX_OUTPUT_US 1600

#if BENCH_TEST_MODE
#define MOTOR_MAX_OUTPUT_US BENCH_MAX_OUTPUT_US
#else
#define MOTOR_MAX_OUTPUT_US 2000
#endif

// --- Roll/Pitch Angle PID gains (conservative defaults) ---------------------
// KP: microseconds of motor differential per degree of angle error.
// KI: microseconds per (degree * second) of accumulated angle error.
// KD: microseconds per (degree/second) of measured gyro rate (rate damping).
#define PID_ROLL_KP 3.2f
#define PID_ROLL_KI 0.03f
#define PID_ROLL_KD 0.45f
#define PID_PITCH_KP 3.2f
#define PID_PITCH_KI 0.03f
#define PID_PITCH_KD 0.45f

#define PID_ANGLE_MAX_OUTPUT_US 250.0f
#define PID_ANGLE_MAX_I_OUTPUT_US 40.0f

// --- Yaw Rate PID gains -----------------------------------------------------
// KP: microseconds per deg/s of yaw-rate error.
// KI: microseconds per accumulated deg/s error (deg/s * s = deg).
// KD: derivative on yaw-rate error; 0.0 = disabled (recommended initially).
// Yaw gains and limits are raised independently of roll/pitch: the stronger
// integrator trims steady yaw torque/gyro-bias drift quickly, while the higher
// output/authority lets the controller actually cancel that drift in flight.
#define PID_YAW_KP 2.5f
#define PID_YAW_KI 0.90f
#define PID_YAW_KD 0.0f
#define PID_YAW_MAX_OUTPUT_US 220.0f
#define PID_YAW_MAX_I_OUTPUT_US 90.0f

// Heading hold: with the yaw stick centered, an outer P loop converts heading
// error (degrees) into a yaw-rate target (deg/s) for the rate PID above. While
// the pilot commands yaw, the heading setpoint tracks measured yaw so the new
// heading is locked when the stick returns to center.
#define YAW_HEADING_HOLD_KP 4.0f        // (deg/s) of rate target per deg error

// --- Receiver calibration / limits ------------------------------------------
#define RC_DEADBAND_US 20           // soft Roll/Pitch deadband around center
#define RC_YAW_DEADBAND_US 30       // wider yaw deadband for TX pot jitter
#define RC_MIN_US 1000
#define RC_MID_US 1500
#define RC_MAX_US 2000
#define RC_VALID_MIN_US 800
#define RC_VALID_MAX_US 2200
#define RC_FAILSAFE_TIMEOUT_MS 100UL
#define FAILSAFE_DESCENT_MS 250UL // graceful motor ramp-down on RC signal loss

// Raw pulse endpoints measured from the original working receiver setup.
// Captured pulses are remapped from this range onto the standard 1000-2000 us
// range used everywhere else (arming, stick scaling, motor output).
#define RC_RAW_MIN_US 1169
#define RC_RAW_MAX_US 1833

#define ANGLE_MAX_DEG 18.0f                 // conservative max roll/pitch angle
#define ANGLE_STICK_EXPO 0.55f              // 0 = linear, 1 = full expo (gentle center)
#define YAW_MAX_RATE_DPS 150.0f             // pilot max yaw rate (deg/s)
#define YAW_STICK_EXPO 0.25f                // gentle yaw center expo
#define THROTTLE_SLEW_US_PER_S 800.0f       // smooth linear throttle ramp rate

// --- Arming / disarming safety state machine --------------------------------
// Arm:   throttle low + sticks centered + yaw full right, held for 1.5 s.
// Disarm: throttle low + yaw full left, held for 1.0 s (or any fault/RC loss).
#define ARM_THROTTLE_MAX_US 1050
#define ARM_YAW_RIGHT_MIN_US 1850
#define DISARM_YAW_LEFT_MAX_US 1150
#define ARM_STICK_CENTER_TOL_US 120
#define ARM_HOLD_MS 1500UL
#define DISARM_HOLD_MS 1000UL
#define THROTTLE_ACTIVE_MIN_US 1120 // below this: idle, reset PIDs/ramp

// --- Accelerometer level calibration (stick gesture) ------------------------
// Disarmed + throttle low + pitch stick full up, held LEVEL_CAL_HOLD_MS, stores
// the current accelerometer tilt as the "level" reference. Corrects IMU
// mounting / CG offset so self-level holds true horizontal.
#define LEVEL_CAL_HOLD_MS 1500UL
#define LEVEL_CAL_PITCH_MIN_US 1850

// --- IMU / sensor fusion ----------------------------------------------------
#define MPU6050_ADDR 0x68
#define GYRO_LSB_PER_DPS 65.5f       // +/-500 dps (GYRO_CONFIG = 0x08)
#define ACCEL_LSB_PER_G 4096.0f      // +/-8 g   (ACCEL_CONFIG = 0x10)
#define COMP_FILTER_ALPHA 0.99f      // 99% gyro, 1% accel per 250 Hz sample
#define ACC_LPF_ALPHA 0.15f          // gentle low-pass on accel-derived angles
#define PID_D_LPF_ALPHA 0.20f        // low-pass on D-term gyro measurement
#define GYRO_CAL_SAMPLES 500
#define GYRO_CAL_ATTEMPTS 3
#define GYRO_CAL_SETTLE_MS 100
#define GYRO_CAL_MAX_STD_LSB 60.0f   // reject calibration if gyro noisy/moving
#define GYRO_CAL_MAX_DRIFT_LSB 25.0f // reject if first/second half means differ
#define GYRO_CAL_MAX_BIAS_LSB 1000.0f
#define IMU_FAIL_LIMIT 5             // consecutive read failures before fault

// Axis sign configuration. Conventions used throughout the controller:
//   +pitch = nose UP
//   +roll  = RIGHT side DOWN
//   +yaw   = clockwise/right (viewed from above)
// Keep these consistent with the mixer below.
#define GYRO_PITCH_SIGN (+1.0f)
#define GYRO_ROLL_SIGN (-1.0f)
#define GYRO_YAW_SIGN (+1.0f)        // raw +Z is CW/right with this IMU mounting

// Mixer sign configuration. With the conventions above, positive pitch
// correction must speed the FRONT motors (so pitch is inverted relative to
// the raw mixer table), while positive roll correction speeds the LEFT motors.
#define MIX_ROLL_SIGN (+1.0f)
#define MIX_PITCH_SIGN (-1.0f)
#define MIX_YAW_SIGN (+1.0f)

// --- Battery monitoring (PA4, existing wiring unchanged) --------------------
// Schematic divider: R3 = 10k (battery+ to PA4), R4 = 1k (PA4 to GND), so
// Vbattery = Vadc * (10k + 1k) / 1k = Vadc * 11.
#define BATTERY_ADC_PIN 4            // A4 -> PA4
#define BATTERY_DIVIDER_RATIO 11.0f
#define BATTERY_ADC_VREF_V 3.3f
#define BATTERY_ADC_MAX_COUNTS 4095.0f // 12-bit ADC (analogReadResolution(12))
#define BATTERY_ADC_SCALE \
  ((BATTERY_DIVIDER_RATIO * BATTERY_ADC_VREF_V) / BATTERY_ADC_MAX_COUNTS)
#define BATTERY_FILTER_ALPHA 0.92f
#define BATTERY_LOW_V 10.5f       // ~3.5 V/cell warning
#define BATTERY_CRITICAL_V 9.9f   // ~3.3 V/cell warning
#define BATTERY_CRIT_SLEW_US_PER_S 3000.0f // fast throttle ramp-down on critical low battery

// --- OLED status screen (non-blocking chunked updates) ----------------------
#define OLED_I2C_ADDR 0x3C
#define OLED_REFRESH_INTERVAL_MS 500UL // 2 Hz redraw; chunks spread over loops
#define OLED_CHUNK_BYTES 16
// ============================================================================

// ============================================================================
// PIN / PERIPHERAL DEFINITIONS - DO NOT REASSIGN OR REMAP
// ============================================================================
#define pinGroupTimer1 PA2  // TIM2 instance (PA0-PA3 receiver inputs)
#define pinGroupTimer2 PA6  // TIM3 instance (PA6/PA7 receiver inputs)
#define pinGroupTimer3 PB6  // TIM4 channel 1 (motor 1 on PB6)

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32

#define OLED_BUFFER_SIZE ((SCREEN_WIDTH * SCREEN_HEIGHT) / 8)
#define OLED_TOTAL_CHUNKS (OLED_BUFFER_SIZE / OLED_CHUNK_BYTES)
#define OLED_CHUNKS_PER_PAGE (SCREEN_WIDTH / OLED_CHUNK_BYTES)

// Receiver input pin mapping (matches the hardware/schematic wiring):
//   PA0 = TIM2_CH1 = roll
//   PA1 = TIM2_CH2 = pitch
//   PA2 = TIM2_CH3 = unused
//   PA3 = TIM2_CH4 = throttle
//   PA6 = TIM3_CH1 = yaw
//   PA7 = TIM3_CH2 = unused
// Motor wiring (verified against actual wiring):
//   PB6 = TIM4_CH1 = front-left  (logical M1)
//   PB7 = TIM4_CH2 = front-right (logical M2)
//   PB8 = TIM4_CH3 = rear-right  (logical M4)
//   PB9 = TIM4_CH4 = rear-left   (logical M3)

// ============================================================================
// GLOBALS
// ============================================================================
volatile int32_t rawReceiverA0, timer2Channel1Rise;
volatile int32_t rawReceiverA1, timer2Channel2Rise;
volatile int32_t rawReceiverA2, timer2Channel3Rise;
volatile int32_t rawReceiverA3, timer2Channel4Rise;
volatile int32_t rawReceiverA6, timer3Channel1Rise;
volatile int32_t rawReceiverA7, timer3Channel2Rise;
volatile uint32_t rcEdgeCount[6];

int throttle;
float receiverRoll = 0.0f, receiverPitch = 0.0f, receiverYaw = 0.0f;
float receiverAuthority = ANGLE_MAX_DEG;
float smoothedThrottleUs = RC_MIN_US;

HardwareTimer *timer2;
HardwareTimer *timer3;
HardwareTimer *timer4;

// Raw MPU-6050 values (16-bit signed, register order X/Y/Z).
int16_t rawXAcc, rawYAcc, rawZAcc;
int16_t rawGyroPitch, rawGyroRoll, rawGyroYaw;
int16_t rawTemp;
float gyroBiasPitch = 0.0f, gyroBiasRoll = 0.0f, gyroBiasYaw = 0.0f;

// Fused attitude (degrees), gyro rates (deg/s), positive yaw = right.
float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;
float yawHeadingTarget = 0.0f;
float gyroPitchRate = 0.0f, gyroRollRate = 0.0f, yawRate = 0.0f;
float accRoll = 0.0f, accPitch = 0.0f;
float accRollFilt = 0.0f, accPitchFilt = 0.0f;
bool attitudeInitialized = false;
bool imuHealthy = false;
uint8_t imuFailCount = 0;
uint8_t i2cRecoveryAttempts = 0;

// Raw accelerometer angles (before level offset) and the calibrated "level"
// reference. Subtracted from the accel angles so self-level holds true level.
float accRollRaw = 0.0f, accPitchRaw = 0.0f;
float accRollOffset = 0.0f, accPitchOffset = 0.0f;
bool levelCalActive = false;
uint32_t levelCalStartMs = 0;
float levelCalRollSum = 0.0f, levelCalPitchSum = 0.0f;
uint16_t levelCalCount = 0;

// Receiver snapshot in microseconds.
int rcPulseUs[6] = {0, 0, 0, 0, 0, 0};
uint32_t rcSeenCounts[6] = {0, 0, 0, 0, 0, 0};
uint32_t rcLastValidMs[6] = {0, 0, 0, 0, 0, 0};
bool rcSignalValid = false;

// PID state.
struct PidState {
  float integral;
  float lastError;
  float filteredRate;
};
PidState rollPid = {0.0f, 0.0f, 0.0f};
PidState pitchPid = {0.0f, 0.0f, 0.0f};
PidState yawPid = {0.0f, 0.0f, 0.0f};

// Motor outputs (microseconds) for status / bench display.
int motorOutput[4] = {1000, 1000, 1000, 1000};

// Flight state.
bool armed = false;
bool armGestureActive = false;
bool disarmGestureActive = false;
uint32_t armGestureStartMs = 0;
uint32_t disarmGestureStartMs = 0;
bool failsafeDescent = false;
uint32_t failsafeDescentStartMs = 0;

// Loop / battery / status.
uint32_t lastLoopStartUs = 0;
float loopHz = CONTROL_LOOP_HZ;
bool loopOverrun = false;
float batteryVoltage = 0.0f;
bool batteryLow = false;
bool batteryCritical = false;

// OLED state.
bool oledPresent = false;
bool oledFrameActive = false;
uint8_t oledChunkIndex = 0;
uint32_t oledLastFrameMs = 0;

TwoWire Wire1(PB11, PB10); // existing I2C pins: unchanged
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire1);

// Physical receiver input pins (order matches rcEdgeCount[]).
enum {
  RC_PIN_A0 = 0,
  RC_PIN_A1 = 1,
  RC_PIN_A2 = 2,
  RC_PIN_A3 = 3,
  RC_PIN_A6 = 4,
  RC_PIN_A7 = 5
};

// Logical receiver channels used by the flight controller.
enum {
  RC_CH_ROLL = 0,
  RC_CH_PITCH = 1,
  RC_CH_YAW = 2,
  RC_CH_THROTTLE = 3,
  RC_CH_AUX1 = 4,
  RC_CH_AUX2 = 5
};

// Maps each physical input pin to the logical channel it carries.
static const uint8_t RC_PIN_TO_CHANNEL[6] = {
    RC_CH_ROLL,     // PA0 / TIM2_CH1 = roll
    RC_CH_PITCH,    // PA1 / TIM2_CH2 = pitch
    RC_CH_AUX1,     // PA2 / TIM2_CH3 = unused
    RC_CH_THROTTLE, // PA3 / TIM2_CH4 = throttle
    RC_CH_YAW,      // PA6 / TIM3_CH1 = yaw
    RC_CH_AUX2      // PA7 / TIM3_CH2 = unused
};

// ============================================================================
// RECEIVER INPUT CAPTURE ISRs (same pins / timer channels)
// ============================================================================
static inline int32_t capturePulseWidth(uint32_t nowCap, int32_t riseStored)
{
  uint32_t rise = (uint32_t)riseStored & 0xFFFFu;
  uint32_t now = nowCap & 0xFFFFu;
  if (now >= rise)
    return (int32_t)(now - rise);
  return (int32_t)(0x10000u + now - rise);
}

void handlerReceiverA0(void)
{
  if (GPIOA->IDR & (1UL << 0))
  {
    timer2Channel1Rise = TIM2->CCR1;
    TIM2->CCER |= TIM_CCER_CC1P;
  }
  else
  {
    rawReceiverA0 = capturePulseWidth(TIM2->CCR1, timer2Channel1Rise);
    rcEdgeCount[RC_PIN_A0]++;
    TIM2->CCER &= ~TIM_CCER_CC1P;
  }
}

void handlerReceiverA1(void)
{
  if (GPIOA->IDR & (1UL << 1))
  {
    timer2Channel2Rise = TIM2->CCR2;
    TIM2->CCER |= TIM_CCER_CC2P;
  }
  else
  {
    rawReceiverA1 = capturePulseWidth(TIM2->CCR2, timer2Channel2Rise);
    rcEdgeCount[RC_PIN_A1]++;
    TIM2->CCER &= ~TIM_CCER_CC2P;
  }
}

void handlerReceiverA2(void)
{
  if (GPIOA->IDR & (1UL << 2))
  {
    timer2Channel3Rise = TIM2->CCR3;
    TIM2->CCER |= TIM_CCER_CC3P;
  }
  else
  {
    rawReceiverA2 = capturePulseWidth(TIM2->CCR3, timer2Channel3Rise);
    rcEdgeCount[RC_PIN_A2]++;
    TIM2->CCER &= ~TIM_CCER_CC3P;
  }
}

void handlerReceiverA3(void)
{
  if (GPIOA->IDR & (1UL << 3))
  {
    timer2Channel4Rise = TIM2->CCR4;
    TIM2->CCER |= TIM_CCER_CC4P;
  }
  else
  {
    rawReceiverA3 = capturePulseWidth(TIM2->CCR4, timer2Channel4Rise);
    rcEdgeCount[RC_PIN_A3]++;
    TIM2->CCER &= ~TIM_CCER_CC4P;
  }
}

void handlerReceiverA6(void)
{
  if (GPIOA->IDR & (1UL << 6))
  {
    timer3Channel1Rise = TIM3->CCR1;
    TIM3->CCER |= TIM_CCER_CC1P;
  }
  else
  {
    rawReceiverA6 = capturePulseWidth(TIM3->CCR1, timer3Channel1Rise);
    rcEdgeCount[RC_PIN_A6]++;
    TIM3->CCER &= ~TIM_CCER_CC1P;
  }
}

void handlerReceiverA7(void)
{
  if (GPIOA->IDR & (1UL << 7))
  {
    timer3Channel2Rise = TIM3->CCR2;
    TIM3->CCER |= TIM_CCER_CC2P;
  }
  else
  {
    rawReceiverA7 = capturePulseWidth(TIM3->CCR2, timer3Channel2Rise);
    rcEdgeCount[RC_PIN_A7]++;
    TIM3->CCER &= ~TIM_CCER_CC2P;
  }
}

void setupTimers()
{
  // Timer 2: receiver inputs PA0-PA3, 1 MHz capture clock (original setup).
  TIM_TypeDef *instanceTimer2 = (TIM_TypeDef *)pinmap_peripheral(digitalPinToPinName(pinGroupTimer1), PinMap_PWM);
  timer2 = new HardwareTimer(instanceTimer2);
  timer2->attachInterrupt((uint32_t)1, handlerReceiverA0);
  timer2->attachInterrupt((uint32_t)2, handlerReceiverA1);
  timer2->attachInterrupt((uint32_t)3, handlerReceiverA2);
  timer2->attachInterrupt((uint32_t)4, handlerReceiverA3);
  TIM2->CR1 = TIM_CR1_CEN;
  TIM2->CR2 = 0;
  TIM2->SMCR = 0;
  TIM2->DIER = TIM_DIER_CC1IE | TIM_DIER_CC2IE | TIM_DIER_CC3IE | TIM_DIER_CC4IE;
  TIM2->EGR = 0;
  TIM2->CCMR1 = 0b100000001; // CC1S/CC2S = 01 (input capture)
  TIM2->CCMR2 = 0b100000001; // CC3S/CC4S = 01 (input capture)
  TIM2->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
  TIM2->PSC = 71;       // 72 MHz / 72 = 1 MHz (1 us per tick)
  TIM2->ARR = 0xFFFF;
  TIM2->DCR = 0;

  // Timer 3: receiver inputs PA6/PA7, 1 MHz capture clock (original setup).
  TIM_TypeDef *instanceTimer3 = (TIM_TypeDef *)pinmap_peripheral(digitalPinToPinName(pinGroupTimer2), PinMap_PWM);
  timer3 = new HardwareTimer(instanceTimer3);
  timer3->attachInterrupt((uint32_t)1, handlerReceiverA6);
  timer3->attachInterrupt((uint32_t)2, handlerReceiverA7);
  TIM3->CR1 = TIM_CR1_CEN;
  TIM3->CR2 = 0;
  TIM3->SMCR = 0;
  TIM3->DIER = TIM_DIER_CC1IE | TIM_DIER_CC2IE;
  TIM3->EGR = 0;
  TIM3->CCMR1 = 0b100000001; // CC1S/CC2S = 01 (input capture)
  TIM3->CCMR2 = 0;
  TIM3->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
  TIM3->PSC = 71;       // 1 MHz
  TIM3->ARR = 0xFFFF;
  TIM3->DCR = 0;

  // Timer 4: motor PWM outputs PB6-PB9, 200 Hz, 1 us resolution.
  TIM_TypeDef *instanceTimer4 = (TIM_TypeDef *)pinmap_peripheral(digitalPinToPinName(pinGroupTimer3), PinMap_PWM);
  timer4 = new HardwareTimer(instanceTimer4);
  timer4->setMode(1, TIMER_OUTPUT_COMPARE_PWM1, PB6);
  timer4->setMode(2, TIMER_OUTPUT_COMPARE_PWM1, PB7);
  timer4->setMode(3, TIMER_OUTPUT_COMPARE_PWM1, PB8);
  timer4->setMode(4, TIMER_OUTPUT_COMPARE_PWM1, PB9);
  TIM4->CR1 = TIM_CR1_CEN;
  TIM4->CR2 = 0;
  TIM4->SMCR = 0;
  TIM4->DIER = 0;
  TIM4->EGR = 0;
  TIM4->CCMR1 = 0b0110100001101000; // PWM1 mode + preload enable
  TIM4->CCMR2 = 0b0110100001101000;
  TIM4->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
  TIM4->PSC = 71;       // 1 MHz
  TIM4->ARR = 5000;     // 200 Hz PWM frame
  TIM4->DCR = 0;
  TIM4->CCR1 = 1000;
  TIM4->CCR2 = 1000;
  TIM4->CCR3 = 1000;
  TIM4->CCR4 = 1000;
}

// ============================================================================
// MPU-6050 I2C HELPERS
// ============================================================================
bool mpuWriteReg(uint8_t reg, uint8_t value)
{
  Wire1.beginTransmission(MPU6050_ADDR);
  Wire1.write(reg);
  Wire1.write(value);
  return Wire1.endTransmission() == 0;
}

bool mpuReadReg(uint8_t reg, uint8_t &value)
{
  Wire1.beginTransmission(MPU6050_ADDR);
  Wire1.write(reg);
  if (Wire1.endTransmission() != 0)
    return false;
  if (Wire1.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)1) != 1)
    return false;
  if (Wire1.available() < 1)
    return false;
  value = (uint8_t)Wire1.read();
  return true;
}

bool readMpuRaw(uint8_t *buf)
{
  Wire1.beginTransmission(MPU6050_ADDR);
  Wire1.write((uint8_t)0x3B);
  if (Wire1.endTransmission() != 0)
    return false;
  if (Wire1.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)14) != 14)
    return false;
  if (Wire1.available() < 14)
    return false;
  for (uint8_t i = 0; i < 14; i++)
    buf[i] = (uint8_t)Wire1.read();
  return true;
}

// Recover a stuck I2C bus by bit-banging SCL to release a slave holding SDA
// low, then re-initialize Wire1. PB10=SCL, PB11=SDA (existing I2C2 pins,
// unchanged). Called only on repeated IMU read failures.
void i2cBusRecover()
{
  pinMode(PB10, OUTPUT_OPEN_DRAIN);
  pinMode(PB11, OUTPUT_OPEN_DRAIN);
  digitalWrite(PB11, HIGH); // release SDA
  digitalWrite(PB10, HIGH);
  delayMicroseconds(5);
  for (uint8_t i = 0; i < 16; i++) // clock out any slave stuck mid-byte
  {
    digitalWrite(PB10, LOW);
    delayMicroseconds(5);
    digitalWrite(PB10, HIGH);
    delayMicroseconds(5);
  }
  digitalWrite(PB11, LOW); // generate STOP: SDA low -> high with SCL high
  digitalWrite(PB10, HIGH);
  delayMicroseconds(5);
  digitalWrite(PB11, HIGH);
  delayMicroseconds(5);
  Wire1.end();
  Wire1.begin();
  Wire1.setClock(400000);
}

static inline int16_t combineBytes(uint8_t hi, uint8_t lo)
{
  return (int16_t)(((uint16_t)hi << 8) | (uint16_t)lo);
}

bool startGyro()
{
  // Reset device, then wake using PLL with X gyro as clock reference.
  if (!mpuWriteReg(0x6B, 0x80))
    return false;
  delay(100);
  if (!mpuWriteReg(0x6B, 0x01))
    return false;

  uint8_t who = 0;
  if (!mpuReadReg(0x75, who) || who != 0x68)
    return false;

  if (!mpuWriteReg(0x19, 0x03)) // SMPLRT_DIV = 3 -> 1 kHz / (1+3) = 250 Hz
    return false;
  if (!mpuWriteReg(0x1A, 0x03)) // DLPF ~44 Hz accel / ~42 Hz gyro
    return false;
  if (!mpuWriteReg(0x1B, 0x08)) // Gyro +/-500 deg/s (65.5 LSB/deg/s)
    return false;
  if (!mpuWriteReg(0x1C, 0x10)) // Accel +/-8 g (4096 LSB/g)
    return false;
  delay(50);
  return true;
}

bool calibrateGyro()
{
  uint8_t buf[14];
  const uint16_t halfSamples = GYRO_CAL_SAMPLES / 2;

  for (uint8_t attempt = 0; attempt < GYRO_CAL_ATTEMPTS; attempt++)
  {
    float sumPitch = 0.0f, sumRoll = 0.0f, sumYaw = 0.0f;
    float sumSqPitch = 0.0f, sumSqRoll = 0.0f, sumSqYaw = 0.0f;
    float firstHalfPitch = 0.0f, firstHalfRoll = 0.0f, firstHalfYaw = 0.0f;
    bool readOk = true;

    for (uint16_t i = 0; i < GYRO_CAL_SAMPLES; i++)
    {
      if (!readMpuRaw(buf))
      {
        readOk = false;
        break;
      }
      float gp = (float)combineBytes(buf[8], buf[9]);   // GYRO_XOUT -> pitch
      float gr = (float)combineBytes(buf[10], buf[11]); // GYRO_YOUT -> roll
      float gy = (float)combineBytes(buf[12], buf[13]); // GYRO_ZOUT -> yaw

      sumPitch += gp;
      sumRoll += gr;
      sumYaw += gy;
      sumSqPitch += gp * gp;
      sumSqRoll += gr * gr;
      sumSqYaw += gy * gy;
      if (i < halfSamples)
      {
        firstHalfPitch += gp;
        firstHalfRoll += gr;
        firstHalfYaw += gy;
      }
      delay(2);
    }
    if (!readOk)
      return false;

    float biasPitch = sumPitch / (float)GYRO_CAL_SAMPLES;
    float biasRoll = sumRoll / (float)GYRO_CAL_SAMPLES;
    float biasYaw = sumYaw / (float)GYRO_CAL_SAMPLES;

    // Reject calibration if the sensor was moving/vibration-contaminated.
    float varPitch = sumSqPitch / (float)GYRO_CAL_SAMPLES - biasPitch * biasPitch;
    float varRoll = sumSqRoll / (float)GYRO_CAL_SAMPLES - biasRoll * biasRoll;
    float varYaw = sumSqYaw / (float)GYRO_CAL_SAMPLES - biasYaw * biasYaw;
    if (varPitch < 0.0f) varPitch = 0.0f;
    if (varRoll < 0.0f) varRoll = 0.0f;
    if (varYaw < 0.0f) varYaw = 0.0f;
    float stdPitch = sqrtf(varPitch);
    float stdRoll = sqrtf(varRoll);
    float stdYaw = sqrtf(varYaw);

    // Compare first-half and second-half means directly (detects slow drift).
    float secondHalf = (float)(GYRO_CAL_SAMPLES - halfSamples);
    float firstMeanPitch = firstHalfPitch / (float)halfSamples;
    float firstMeanRoll = firstHalfRoll / (float)halfSamples;
    float firstMeanYaw = firstHalfYaw / (float)halfSamples;
    float secondMeanPitch = (sumPitch - firstHalfPitch) / secondHalf;
    float secondMeanRoll = (sumRoll - firstHalfRoll) / secondHalf;
    float secondMeanYaw = (sumYaw - firstHalfYaw) / secondHalf;
    float driftPitch = fabsf(firstMeanPitch - secondMeanPitch);
    float driftRoll = fabsf(firstMeanRoll - secondMeanRoll);
    float driftYaw = fabsf(firstMeanYaw - secondMeanYaw);

    bool still = stdPitch <= GYRO_CAL_MAX_STD_LSB &&
                 stdRoll <= GYRO_CAL_MAX_STD_LSB &&
                 stdYaw <= GYRO_CAL_MAX_STD_LSB &&
                 driftPitch <= GYRO_CAL_MAX_DRIFT_LSB &&
                 driftRoll <= GYRO_CAL_MAX_DRIFT_LSB &&
                 driftYaw <= GYRO_CAL_MAX_DRIFT_LSB;
    if (!still)
    {
      if ((uint8_t)(attempt + 1) < GYRO_CAL_ATTEMPTS)
        delay(GYRO_CAL_SETTLE_MS);
      continue;
    }

    if (fabsf(biasPitch) > GYRO_CAL_MAX_BIAS_LSB ||
        fabsf(biasRoll) > GYRO_CAL_MAX_BIAS_LSB ||
        fabsf(biasYaw) > GYRO_CAL_MAX_BIAS_LSB)
      return false;

    gyroBiasPitch = biasPitch;
    gyroBiasRoll = biasRoll;
    gyroBiasYaw = biasYaw;
    return true;
  }
  return false;
}

static inline float wrapDegrees(float angle)
{
  while (angle > 180.0f)
    angle -= 360.0f;
  while (angle < -180.0f)
    angle += 360.0f;
  return angle;
}

bool readOrientation(float dt)
{
  uint8_t buf[14];
  if (!readMpuRaw(buf))
    return false;

  rawXAcc = combineBytes(buf[0], buf[1]);
  rawYAcc = combineBytes(buf[2], buf[3]);
  rawZAcc = combineBytes(buf[4], buf[5]);
  rawTemp = combineBytes(buf[6], buf[7]);
  rawGyroPitch = combineBytes(buf[8], buf[9]);   // GYRO_XOUT
  rawGyroRoll = combineBytes(buf[10], buf[11]);  // GYRO_YOUT
  rawGyroYaw = combineBytes(buf[12], buf[13]);   // GYRO_ZOUT

  float gx = ((float)rawGyroPitch - gyroBiasPitch) / GYRO_LSB_PER_DPS;
  float gy = ((float)rawGyroRoll - gyroBiasRoll) / GYRO_LSB_PER_DPS;
  float gz = ((float)rawGyroYaw - gyroBiasYaw) / GYRO_LSB_PER_DPS;

  gyroPitchRate = GYRO_PITCH_SIGN * gx;
  gyroRollRate = GYRO_ROLL_SIGN * gy;
  yawRate = GYRO_YAW_SIGN * gz;

  float ax = (float)rawXAcc;
  float ay = (float)rawYAcc;
  float az = (float)rawZAcc;
  float accNormSq = ax * ax + ay * ay + az * az;

  accPitchRaw = atan2f(ay, sqrtf(ax * ax + az * az)) * 57.29578f;
  accRollRaw = atan2f(ax, sqrtf(ay * ay + az * az)) * 57.29578f;
  accPitch = accPitchRaw - accPitchOffset;
  accRoll = accRollRaw - accRollOffset;

  if (!attitudeInitialized)
  {
    accRollFilt = accRoll;
    accPitchFilt = accPitch;
    roll = accRoll;
    pitch = accPitch;
    attitudeInitialized = true;
  }
  else
  {
    // Integrate gyro with actual loop dt, then blend filtered accel correction.
    roll += gyroRollRate * dt;
    pitch += gyroPitchRate * dt;
    yaw += yawRate * dt;
    roll = wrapDegrees(roll);
    pitch = wrapDegrees(pitch);
    yaw = wrapDegrees(yaw);

    // Only trust accelerometer if magnitude is plausible (~0.37 g to 2.9 g).
    if (accNormSq > 2250000.0f && accNormSq < 144000000.0f)
    {
      accRollFilt += ACC_LPF_ALPHA * (accRoll - accRollFilt);
      accPitchFilt += ACC_LPF_ALPHA * (accPitch - accPitchFilt);
      roll = COMP_FILTER_ALPHA * roll + (1.0f - COMP_FILTER_ALPHA) * accRollFilt;
      pitch = COMP_FILTER_ALPHA * pitch + (1.0f - COMP_FILTER_ALPHA) * accPitchFilt;
    }
  }
  return true;
}

// ============================================================================
// RECEIVER PROCESSING
// ============================================================================
static inline int normalizeReceiverPulse(int pulse)
{
  if (pulse <= RC_RAW_MIN_US)
    return RC_MIN_US;
  if (pulse >= RC_RAW_MAX_US)
    return RC_MAX_US;
  const int32_t rawSpan = RC_RAW_MAX_US - RC_RAW_MIN_US;
  const int32_t outSpan = RC_MAX_US - RC_MIN_US;
  return RC_MIN_US +
         (int)(((int32_t)(pulse - RC_RAW_MIN_US) * outSpan + rawSpan / 2) / rawSpan);
}

static inline int32_t receiverRawValue(uint8_t i)
{
  switch (i)
  {
    case RC_PIN_A0: return rawReceiverA0;
    case RC_PIN_A1: return rawReceiverA1;
    case RC_PIN_A2: return rawReceiverA2;
    case RC_PIN_A3: return rawReceiverA3;
    case RC_PIN_A6: return rawReceiverA6;
    default:        return rawReceiverA7;
  }
}

void updateReceiver(uint32_t nowMs)
{
  int32_t snap[6];
  uint32_t counts[6];

  // Snapshot each channel consistently. The capture ISR updates both the pulse
  // width and the edge count; if it fires between the two reads, the new count
  // would be paired with a stale width. Re-read the count and retry once.
  for (uint8_t i = 0; i < 6; i++)
  {
    for (uint8_t retry = 0; retry < 2; retry++)
    {
      uint32_t c1 = rcEdgeCount[i];
      snap[i] = receiverRawValue(i);
      counts[i] = rcEdgeCount[i];
      if (counts[i] == c1)
        break;
    }
  }

  for (uint8_t i = 0; i < 6; i++)
  {
    if (counts[i] != rcSeenCounts[i])
    {
      rcSeenCounts[i] = counts[i];
      int32_t pulse = snap[i];
      if (pulse >= RC_VALID_MIN_US && pulse <= RC_VALID_MAX_US)
      {
        uint8_t ch = RC_PIN_TO_CHANNEL[i];
        rcPulseUs[ch] = normalizeReceiverPulse((int)pulse);
        rcLastValidMs[ch] = nowMs;
      }
    }
  }

  bool valid = true;
  const uint8_t flightChannels[] = {RC_CH_YAW, RC_CH_THROTTLE, RC_CH_PITCH, RC_CH_ROLL};
  for (uint8_t i = 0; i < 4; i++)
  {
    uint8_t ch = flightChannels[i];
    if (rcLastValidMs[ch] == 0 ||
        (uint32_t)(nowMs - rcLastValidMs[ch]) > RC_FAILSAFE_TIMEOUT_MS)
    {
      valid = false;
    }
  }
  rcSignalValid = valid;
}

static inline float clampFloat(float v, float lo, float hi)
{
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

float stickToBipolar(int pulseUs, float maxOutput, float deadbandUs, float expo)
{
  float delta = (float)pulseUs - (float)RC_MID_US;
  if (fabsf(delta) <= deadbandUs)
    return 0.0f;
  float sign = (delta > 0.0f) ? 1.0f : -1.0f;
  float magnitude = fabsf(delta) - deadbandUs;
  float halfRange = (float)(RC_MAX_US - RC_MID_US) - deadbandUs;
  float normalized = clampFloat(magnitude / halfRange, 0.0f, 1.0f);
  // Cubic expo: gentle near center, full authority at stick endpoints.
  float shaped = (1.0f - expo) * normalized + expo * normalized * normalized * normalized;
  return sign * shaped * maxOutput;
}

void scaleReceiver()
{
  // Clamp throttle to the ESC's valid 1000-2000 us range.
  throttle = constrain(rcPulseUs[RC_CH_THROTTLE], RC_MIN_US, RC_MAX_US);
  receiverRoll = stickToBipolar(rcPulseUs[RC_CH_ROLL], ANGLE_MAX_DEG,
                                RC_DEADBAND_US, ANGLE_STICK_EXPO);
  receiverPitch = stickToBipolar(rcPulseUs[RC_CH_PITCH], ANGLE_MAX_DEG,
                                 RC_DEADBAND_US, ANGLE_STICK_EXPO);
  receiverYaw = stickToBipolar(rcPulseUs[RC_CH_YAW], YAW_MAX_RATE_DPS,
                               RC_YAW_DEADBAND_US, YAW_STICK_EXPO);
}

// ============================================================================
// PID / MIXER / MOTOR OUTPUT
// ============================================================================
void resetPid()
{
  rollPid.integral = 0.0f;
  rollPid.lastError = 0.0f;
  rollPid.filteredRate = 0.0f;
  pitchPid.integral = 0.0f;
  pitchPid.lastError = 0.0f;
  pitchPid.filteredRate = 0.0f;
  yawPid.integral = 0.0f;
  yawPid.lastError = 0.0f;
  yawPid.filteredRate = 0.0f;
  yawHeadingTarget = yaw;
}

float computeAnglePid(float error, float gyroRate, float kp, float ki, float kd,
                      float maxIOut, float maxOut, PidState &state,
                      bool allowIntegral, float dt)
{
  float pTerm = kp * error;
  // Derivative on measurement with low-pass filtering to reject vibration.
  state.filteredRate += PID_D_LPF_ALPHA * (gyroRate - state.filteredRate);
  float dTerm = -kd * state.filteredRate;
  float iTerm = ki * state.integral;
  float outUnsat = pTerm + dTerm + iTerm;

  if (!allowIntegral || ki <= 0.000001f)
  {
    state.integral = 0.0f;
    iTerm = 0.0f;
  }
  else
  {
    // Conditional integration anti-windup + hard clamp on I contribution.
    bool satHigh = (outUnsat > maxOut) && (error > 0.0f);
    bool satLow = (outUnsat < -maxOut) && (error < 0.0f);
    if (!satHigh && !satLow)
    {
      float candidate = state.integral + error * dt;
      float maxIntegralState = maxIOut / ki;
      state.integral = clampFloat(candidate, -maxIntegralState, maxIntegralState);
    }
    iTerm = ki * state.integral;
    iTerm = clampFloat(iTerm, -maxIOut, maxIOut);
  }

  float out = pTerm + dTerm + iTerm;
  return clampFloat(out, -maxOut, maxOut);
}

float computeRatePid(float error, float kp, float ki, float kd,
                     float maxIOut, float maxOut, PidState &state,
                     bool allowIntegral, float dt)
{
  float pTerm = kp * error;
  float dTerm = 0.0f;
  if (kd > 0.000001f && dt > 0.000001f)
    dTerm = kd * (error - state.lastError) / dt;
  state.lastError = error;

  float iTerm = ki * state.integral;
  float outUnsat = pTerm + dTerm + iTerm;

  if (!allowIntegral || ki <= 0.000001f)
  {
    state.integral = 0.0f;
    iTerm = 0.0f;
  }
  else
  {
    bool satHigh = (outUnsat > maxOut) && (error > 0.0f);
    bool satLow = (outUnsat < -maxOut) && (error < 0.0f);
    if (!satHigh && !satLow)
    {
      float candidate = state.integral + error * dt;
      float maxIntegralState = maxIOut / ki;
      state.integral = clampFloat(candidate, -maxIntegralState, maxIntegralState);
    }
    iTerm = ki * state.integral;
    iTerm = clampFloat(iTerm, -maxIOut, maxIOut);
  }

  float out = pTerm + dTerm + iTerm;
  return clampFloat(out, -maxOut, maxOut);
}

static inline int clampMotorUs(float value)
{
  if (value < (float)RC_MIN_US)
    return RC_MIN_US;
  if (value > (float)MOTOR_MAX_OUTPUT_US)
    return MOTOR_MAX_OUTPUT_US;
  return (int)(value + 0.5f);
}

void writeMotors(int m1, int m2, int m3, int m4)
{
  motorOutput[0] = m1;
  motorOutput[1] = m2;
  motorOutput[2] = m3;
  motorOutput[3] = m4;
  TIM4->CCR1 = (uint32_t)m1; // PB6: front-left
  TIM4->CCR2 = (uint32_t)m2; // PB7: front-right
  TIM4->CCR3 = (uint32_t)m4; // PB8: rear-right (m4)
  TIM4->CCR4 = (uint32_t)m3; // PB9: rear-left  (m3)
}

void motorsOff()
{
  writeMotors(RC_MIN_US, RC_MIN_US, RC_MIN_US, RC_MIN_US);
}

// ============================================================================
// SAFETY STATE MACHINE
// ============================================================================
bool sticksCentered()
{
  return abs(rcPulseUs[RC_CH_ROLL] - RC_MID_US) <= ARM_STICK_CENTER_TOL_US &&
         abs(rcPulseUs[RC_CH_PITCH] - RC_MID_US) <= ARM_STICK_CENTER_TOL_US;
}

// Disarmed + throttle low + pitch stick full up, held for LEVEL_CAL_HOLD_MS,
// stores the average raw accel tilt as the "level" reference (see H3 fix).
void updateCalibrationGestures(uint32_t nowMs)
{
  if (armed || !imuHealthy)
  {
    levelCalActive = false;
    return;
  }

  bool throttleLow = rcPulseUs[RC_CH_THROTTLE] <= ARM_THROTTLE_MAX_US;
  bool pitchUp = rcPulseUs[RC_CH_PITCH] >= LEVEL_CAL_PITCH_MIN_US;

  if (throttleLow && pitchUp)
  {
    if (!levelCalActive)
    {
      levelCalActive = true;
      levelCalStartMs = nowMs;
      levelCalRollSum = 0.0f;
      levelCalPitchSum = 0.0f;
      levelCalCount = 0;
    }
    levelCalRollSum += accRollRaw;
    levelCalPitchSum += accPitchRaw;
    levelCalCount++;
    if ((uint32_t)(nowMs - levelCalStartMs) >= LEVEL_CAL_HOLD_MS && levelCalCount > 0)
    {
      accRollOffset = levelCalRollSum / (float)levelCalCount;
      accPitchOffset = levelCalPitchSum / (float)levelCalCount;
      // Re-level attitude to the new reference immediately.
      roll = 0.0f;
      pitch = 0.0f;
      accRollFilt = 0.0f;
      accPitchFilt = 0.0f;
      levelCalActive = false;
    }
  }
  else
  {
    levelCalActive = false;
  }
}

void updateArmState(uint32_t nowMs)
{
  if (!rcSignalValid || !imuHealthy)
  {
    // RC loss: begin a brief graceful motor ramp-down (deferred to
    // updateMotors) instead of an instant cut. IMU fault: no attitude
    // reference, so cut motors immediately.
    if (!rcSignalValid && armed)
    {
      failsafeDescent = true;
      failsafeDescentStartMs = nowMs;
    }
    armed = false;
    armGestureActive = false;
    disarmGestureActive = false;
    resetPid();
    if (!rcSignalValid)
      return; // defer ramp-down to updateMotors
    motorsOff();
    return;
  }

  bool throttleLow = (rcPulseUs[RC_CH_THROTTLE] <= ARM_THROTTLE_MAX_US);
  int yawPulse = rcPulseUs[RC_CH_YAW];

  if (!armed)
  {
    bool armCondition = !batteryCritical &&
                        throttleLow &&
                        sticksCentered() &&
                        (yawPulse >= ARM_YAW_RIGHT_MIN_US);
    if (armCondition)
    {
      if (!armGestureActive)
      {
        armGestureActive = true;
        armGestureStartMs = nowMs;
      }
      else if ((uint32_t)(nowMs - armGestureStartMs) >= ARM_HOLD_MS)
      {
        armed = true;
        armGestureActive = false;
        disarmGestureActive = false;
        resetPid();
      }
    }
    else
    {
      armGestureActive = false;
    }
  }
  else
  {
    bool disarmCondition = throttleLow && (yawPulse <= DISARM_YAW_LEFT_MAX_US);
    if (disarmCondition)
    {
      if (!disarmGestureActive)
      {
        disarmGestureActive = true;
        disarmGestureStartMs = nowMs;
      }
      else if ((uint32_t)(nowMs - disarmGestureStartMs) >= DISARM_HOLD_MS)
      {
        armed = false;
        disarmGestureActive = false;
        resetPid();
      }
    }
    else
    {
      disarmGestureActive = false;
    }
  }
}

void updateMotors(float dt)
{
  if (failsafeDescent)
  {
    uint32_t elapsed = (uint32_t)(millis() - failsafeDescentStartMs);
    if (elapsed >= FAILSAFE_DESCENT_MS)
    {
      failsafeDescent = false;
      resetPid();
      smoothedThrottleUs = RC_MIN_US;
      motorsOff();
    }
    else
    {
      // Linear ramp from pre-loss throttle down to idle over the window.
      float frac = (float)elapsed / (float)FAILSAFE_DESCENT_MS;
      float out = (float)RC_MIN_US +
                  (smoothedThrottleUs - (float)RC_MIN_US) * (1.0f - frac);
      int o = (int)(out + 0.5f);
      if (o < RC_MIN_US)
        o = RC_MIN_US;
      writeMotors(o, o, o, o);
    }
    return;
  }

  if (!armed || !rcSignalValid || !imuHealthy)
  {
    resetPid();
    smoothedThrottleUs = RC_MIN_US;
    motorsOff();
    return;
  }

  int throttleCmd = constrain(rcPulseUs[RC_CH_THROTTLE], RC_MIN_US, RC_MAX_US);

  // Critical battery: force a controlled descent by driving the throttle
  // target to idle with a faster slew (attitude P/D stays active to hold level).
  float slewRate = THROTTLE_SLEW_US_PER_S;
  if (batteryCritical)
  {
    throttleCmd = RC_MIN_US;
    slewRate = BATTERY_CRIT_SLEW_US_PER_S;
  }

  if (throttleCmd <= THROTTLE_ACTIVE_MIN_US && !batteryCritical)
  {
    // Armed but below safe takeoff threshold: idle, clear all PID state.
    resetPid();
    smoothedThrottleUs = RC_MIN_US;
    motorsOff();
    return;
  }

  // Smooth linear throttle ramp from idle to avoid a twitchy liftoff.
  if (smoothedThrottleUs < (float)RC_MIN_US)
    smoothedThrottleUs = RC_MIN_US;
  float maxThrottleStep = slewRate * dt;
  float throttleDelta = (float)throttleCmd - smoothedThrottleUs;
  if (throttleDelta > maxThrottleStep)
    smoothedThrottleUs += maxThrottleStep;
  else if (throttleDelta < -maxThrottleStep)
    smoothedThrottleUs -= maxThrottleStep;
  else
    smoothedThrottleUs = (float)throttleCmd;

  // Roll/pitch targets are angles (degrees from level). Yaw stick commands a
  // rate; with stick centered, hold the locked heading and correct drift.
  float rollTarget = receiverRoll;
  float pitchTarget = receiverPitch;
  float yawRateTarget;
  if (fabsf(receiverYaw) > 0.001f)
  {
    // Pilot is commanding yaw: track measured heading so release locks here.
    yawHeadingTarget = yaw;
    yawRateTarget = receiverYaw;
  }
  else
  {
    float yawHeadingError = wrapDegrees(yawHeadingTarget - yaw);
    yawRateTarget = clampFloat(YAW_HEADING_HOLD_KP * yawHeadingError,
                               -YAW_MAX_RATE_DPS, YAW_MAX_RATE_DPS);
  }

  float rollError = rollTarget - roll;
  float pitchError = pitchTarget - pitch;
  float yawError = yawRateTarget - yawRate;

  bool allowIntegral = armed && (throttleCmd > THROTTLE_ACTIVE_MIN_US);

  float rollCorrection = computeAnglePid(
      rollError, gyroRollRate,
      PID_ROLL_KP, PID_ROLL_KI, PID_ROLL_KD,
      PID_ANGLE_MAX_I_OUTPUT_US, PID_ANGLE_MAX_OUTPUT_US,
      rollPid, allowIntegral, dt);

  float pitchCorrection = computeAnglePid(
      pitchError, gyroPitchRate,
      PID_PITCH_KP, PID_PITCH_KI, PID_PITCH_KD,
      PID_ANGLE_MAX_I_OUTPUT_US, PID_ANGLE_MAX_OUTPUT_US,
      pitchPid, allowIntegral, dt);

  float yawCorrection = computeRatePid(
      yawError,
      PID_YAW_KP, PID_YAW_KI, PID_YAW_KD,
      PID_YAW_MAX_I_OUTPUT_US, PID_YAW_MAX_OUTPUT_US,
      yawPid, allowIntegral, dt);

  // Standard X-frame mixer:
  //   M1 FL: +roll -pitch +yaw
  //   M2 FR: -roll -pitch -yaw
  //   M3 RL: +roll +pitch -yaw
  //   M4 RR: -roll +pitch +yaw
  float rollMix = MIX_ROLL_SIGN * rollCorrection;
  float pitchMix = MIX_PITCH_SIGN * pitchCorrection;
  float yawMix = MIX_YAW_SIGN * yawCorrection;
  float baseThrottle = smoothedThrottleUs;

  float m1 = baseThrottle + rollMix - pitchMix + yawMix;
  float m2 = baseThrottle - rollMix - pitchMix - yawMix;
  float m3 = baseThrottle + rollMix + pitchMix - yawMix;
  float m4 = baseThrottle - rollMix + pitchMix + yawMix;

  writeMotors(clampMotorUs(m1), clampMotorUs(m2), clampMotorUs(m3), clampMotorUs(m4));
}

// ============================================================================
// OLED STATUS SCREEN (chunked, non-blocking)
// ============================================================================
void oledSendChunk(uint8_t chunkIndex)
{
  if (!oledPresent)
    return;
  if (chunkIndex >= OLED_TOTAL_CHUNKS)
    return;

  uint8_t page = chunkIndex / OLED_CHUNKS_PER_PAGE;
  uint8_t col = (uint8_t)((chunkIndex % OLED_CHUNKS_PER_PAGE) * OLED_CHUNK_BYTES);
  uint8_t *buffer = display.getBuffer();
  if (buffer == NULL)
    return;

  // SSD1306 commands: page addressing mode, page, column low/high nibble.
  Wire1.beginTransmission(OLED_I2C_ADDR);
  Wire1.write((uint8_t)0x00); // command stream
  Wire1.write((uint8_t)0x20); Wire1.write((uint8_t)0x02); // page addressing
  Wire1.write((uint8_t)(0xB0 | (page & 0x07)));
  Wire1.write((uint8_t)(0x00 | (col & 0x0F)));
  Wire1.write((uint8_t)(0x10 | ((col >> 4) & 0x0F)));
  Wire1.endTransmission();

  Wire1.beginTransmission(OLED_I2C_ADDR);
  Wire1.write((uint8_t)0x40); // data stream
  for (uint8_t i = 0; i < OLED_CHUNK_BYTES; i++)
  {
    Wire1.write(buffer[(uint16_t)page * SCREEN_WIDTH + col + i]);
  }
  Wire1.endTransmission();
}

void drawOledStatus()
{
  if (!oledPresent)
    return;

  char line[24];
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(WHITE);
  display.setCursor(0, 0);

  int battDeci = (int)lroundf(batteryVoltage * 10.0f);
  if (battDeci < 0)
    battDeci = 0;
  snprintf(line, sizeof(line), "%s %d.%dV %3dHz",
           armed ? "ARMED" : "DISARM",
           battDeci / 10,
           battDeci % 10,
           (int)(loopHz + 0.5f));
  display.println(line);

  display.setCursor(0, 8);
  // Live transmitter roll/pitch/yaw pulse widths after normalization
  // (1000 us = full left/low, 1500 us = centered, 2000 us = full right/high).
  snprintf(line, sizeof(line), "R%04d P%04d Y%04d",
           rcPulseUs[RC_CH_ROLL],
           rcPulseUs[RC_CH_PITCH],
           rcPulseUs[RC_CH_YAW]);
  display.println(line);

  display.setCursor(0, 16);
  const char *status;
  bool throttleActive = rcSignalValid &&
                        rcPulseUs[RC_CH_THROTTLE] > THROTTLE_ACTIVE_MIN_US;
  if (!imuHealthy)
    status = "IMU ERROR";
  else if (!rcSignalValid)
    status = "RC FAILSAFE";
  else if (batteryCritical)
    status = "BATT CRITICAL";
  else if (batteryLow)
    status = "LOW BATTERY";
  else if (!armed)
  {
    // Show which arming condition is still missing.
    if (levelCalActive)
      status = "CAL LEVEL...";
    else if (rcPulseUs[RC_CH_THROTTLE] > ARM_THROTTLE_MAX_US)
      status = "ARM: THR LOW";
    else if (!sticksCentered())
      status = "ARM: CENTER R/P";
    else if (rcPulseUs[RC_CH_YAW] < ARM_YAW_RIGHT_MIN_US)
      status = "ARM: YAW RIGHT";
    else
    {
      uint32_t heldMs = armGestureActive
                            ? (uint32_t)(millis() - armGestureStartMs)
                            : 0UL;
      snprintf(line, sizeof(line), "ARMING %lu.%lus",
               (unsigned long)(heldMs / 1000UL),
               (unsigned long)((heldMs / 100UL) % 10UL));
      status = line;
    }
  }
  else if (loopOverrun)
    status = "LOOP OVERRUN";
  else
  {
    snprintf(line, sizeof(line), "THR %04d %s",
             rcPulseUs[RC_CH_THROTTLE], throttleActive ? "ACTIVE" : "IDLE");
    status = line;
  }
  display.println(status);

  display.setCursor(0, 24);
  snprintf(line, sizeof(line), "M%04d %04d %04d %04d",
           motorOutput[0], motorOutput[1], motorOutput[2], motorOutput[3]);
  display.println(line);
}

void oledUpdateStart(uint32_t nowMs)
{
  bool allowed = oledPresent && (!armed || BENCH_TEST_MODE);
  if (!allowed)
  {
    oledFrameActive = false;
    return;
  }
  if (!oledFrameActive &&
      (uint32_t)(nowMs - oledLastFrameMs) >= OLED_REFRESH_INTERVAL_MS)
  {
    drawOledStatus();
    oledFrameActive = true;
    oledChunkIndex = 0;
    oledLastFrameMs = nowMs;
  }
}

void oledUpdateStep()
{
  if (!oledPresent)
    return;
  if (armed && !BENCH_TEST_MODE)
  {
    oledFrameActive = false;
    return;
  }
  if (!oledFrameActive)
    return;
  oledSendChunk(oledChunkIndex);
  oledChunkIndex++;
  if (oledChunkIndex >= OLED_TOTAL_CHUNKS)
    oledFrameActive = false;
}

// ============================================================================
// BATTERY / LED HELPERS
// ============================================================================
float readBatteryVoltage()
{
  return (float)analogRead(BATTERY_ADC_PIN) * BATTERY_ADC_SCALE;
}

void updateLeds()
{
  // PB3 = armed indicator, PB4 = error/fault indicator (same pins as before).
  digitalWrite(PB3, armed ? HIGH : LOW);
  bool error = !imuHealthy || !rcSignalValid || batteryLow ||
               batteryCritical || loopOverrun;
  digitalWrite(PB4, error ? HIGH : LOW);
}

// ============================================================================
// INDEPENDENT WATCHDOG (opt-in)
// ============================================================================
#if ENABLE_IWDG
static void iwdgInit()
{
  RCC->CSR |= RCC_CSR_LSION;          // enable LSI (IWDG clock source)
  while (!(RCC->CSR & RCC_CSR_LSIRDY)) {}
  IWDG->KR = 0x5555;                  // unlock PR/RLR
  IWDG->PR = 5;                       // prescaler /128 (LSI ~40 kHz)
  while (IWDG->SR & IWDG_SR_PVU) {}
  IWDG->RLR = 5;                      // (5+1) * 128 / 40000 = 19.2 ms timeout
  while (IWDG->SR & IWDG_SR_RVU) {}
  IWDG->KR = 0xAAAA;                  // reload counter
  IWDG->KR = 0xCCCC;                  // start watchdog
}

static inline void iwdgFeed()
{
  IWDG->KR = 0xAAAA;
}
#else
static inline void iwdgInit() {}
static inline void iwdgFeed() {}
#endif

// ============================================================================
// SETUP
// ============================================================================
void setup()
{
  Serial.begin(57600);
  analogReadResolution(12); // battery calibration assumes full 12-bit ADC range

  // PB3/PB4 are JTAG pins by default on STM32F103. Disable JTAG (keep SWD)
  // so the existing error/status LED pins work as GPIO. Pins unchanged.
  RCC->APB2ENR |= (1UL << 0); // AFIO clock enable
  AFIO->MAPR = (AFIO->MAPR & ~(7UL << 24)) | (2UL << 24); // SWJ_CFG=010

  pinMode(PB3, OUTPUT);
  pinMode(PB4, OUTPUT);
  digitalWrite(PB3, LOW);
  digitalWrite(PB4, LOW);

  setupTimers(); // all four motors immediately get safe 1000 us pulses

  Wire1.begin();
  Wire1.setClock(400000); // same I2C pins, faster bus

  batteryVoltage = readBatteryVoltage();
  batteryLow = batteryVoltage < BATTERY_LOW_V;
  batteryCritical = batteryVoltage < BATTERY_CRITICAL_V;

  oledPresent = display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDR);
  Wire1.setClock(400000); // ensure 400 kHz after display init
  if (oledPresent)
  {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(WHITE);
    display.setCursor(0, 0);
    display.println("FC BOOT");
    display.println("Calibrating IMU...");
    display.display(); // one-time startup screen only
  }

  bool gyroReady = startGyro();
  if (gyroReady && !calibrateGyro())
    gyroReady = false;

  if (gyroReady)
  {
    imuHealthy = true;
    attitudeInitialized = false;
    if (!readOrientation(0.0f))
    {
      imuHealthy = false;
      gyroReady = false;
    }
  }
  else
  {
    imuHealthy = false;
  }

  if (oledPresent)
  {
    display.clearDisplay();
    display.setCursor(0, 0);
    display.println(gyroReady ? "IMU OK" : "IMU ERROR");
    display.print("BAT ");
    display.print(batteryVoltage, 1);
    display.println("V");
    display.println(BENCH_TEST_MODE ? "BENCH MODE" : "FLIGHT MODE");
    display.display();
  }

  resetPid();
  motorsOff();
  lastLoopStartUs = micros();
  oledLastFrameMs = millis();

  iwdgInit(); // start watchdog last, after all blocking calibration
}

// ============================================================================
// MAIN CONTROL LOOP
// ============================================================================
void loop()
{
  iwdgFeed();
  uint32_t loopStartUs = micros();
  uint32_t nowMs = millis();

  // Compute actual loop dt (clamped for safety if a stall occurs).
  float dt = (float)(uint32_t)(loopStartUs - lastLoopStartUs) * 1e-6f;
  if (dt <= 0.0005f || dt > 0.1f)
    dt = 1.0f / (float)CONTROL_LOOP_HZ;
  lastLoopStartUs = loopStartUs;

  float instantHz = 1.0f / dt;
  loopHz = loopHz * 0.95f + instantHz * 0.05f;

  // 1) Receiver snapshot / validation / timeout.
  updateReceiver(nowMs);

  // 2) Battery filter (fixed scale applied consistently).
  batteryVoltage = batteryVoltage * BATTERY_FILTER_ALPHA +
                   readBatteryVoltage() * (1.0f - BATTERY_FILTER_ALPHA);
  batteryLow = batteryVoltage < BATTERY_LOW_V;
  batteryCritical = batteryVoltage < BATTERY_CRITICAL_V;

  // 3) IMU read + sensor fusion.
  if (imuHealthy)
  {
    if (readOrientation(dt))
    {
      imuFailCount = 0;
      i2cRecoveryAttempts = 0;
    }
    else if (++imuFailCount >= IMU_FAIL_LIMIT)
    {
      // Bus may be stuck low (IMU and OLED share I2C). Attempt recovery a few
      // times before declaring an IMU fault (which cuts motors).
      if (i2cRecoveryAttempts < 2)
      {
        i2cBusRecover();
        i2cRecoveryAttempts++;
        imuFailCount = 0;
      }
      else
      {
        imuHealthy = false;
      }
    }
  }

  // 4) Scaling + safety interlock + motor output.
  scaleReceiver();
  updateCalibrationGestures(nowMs);
  updateArmState(nowMs);
  updateMotors(dt);

  // 5) Control-loop overrun detection. Measure the flight-control work only:
  // the OLED refresh does its own chunked UI work and must not flag a fault
  // (otherwise the error LED blinks once per OLED frame). Compute before
  // updateLeds so the LED reflects the current iteration, not the last one.
  uint32_t busyUs = micros() - loopStartUs;
  loopOverrun = (busyUs > LOOP_PERIOD_US);

  // 6) Status LEDs.
  updateLeds();

  // 7) Non-blocking OLED: one small chunk per loop when permitted.
  oledUpdateStart(nowMs);
  oledUpdateStep();

  // 8) Fixed-rate pacing to 250 Hz.
  while ((uint32_t)(micros() - loopStartUs) < LOOP_PERIOD_US)
  {
    // busy-wait for deterministic period
  }
}
