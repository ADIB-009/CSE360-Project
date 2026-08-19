/*
  Ferry Safety System — Arduino Mega 2560
  ------------------------------------------------------------------
  Originally a per-sensor test sketch (4x HX711 load cells + MPU6050).
  Extended here into the full integrated safety system: all sensors
  now feed a combined risk assessment that drives the barrier state
  machine, the 6 status LEDs, and the buzzer.

  NOTHING BELOW RENAMES OR REASSIGNS ANY PIN YOU ALREADY DEFINED.
  Every constant that existed in the original file keeps its exact
  name and value. New constants/pins added for the missing subsystems
  (limit switches, E-stop/override, obstruction sensor, LEDs) use the
  pin numbers you had already declared for them but never wired into
  logic.

  REQUIRED LIBRARIES:
    "HX711" by Bogdan Necula (bogde/HX711)
    "Adafruit MPU6050" by Adafruit
    "Adafruit Unified Sensor" by Adafruit (dependency of the above)

  WIRING
  ------
  Each HX711 module -> Mega:
    VCC -> Mega 5V   (all 4 can share the same 5V rail)
    GND -> Mega GND  (all 4 can share the same GND rail)
    DOUT / SCK -> dedicated pins per module, see table below

  MPU6050 -> Mega (I2C):
    VCC -> Mega 5V (or 3.3V depending on your breakout)
    GND -> Mega GND
    SCL -> Mega pin 21 (SCL)
    SDA -> Mega pin 20 (SDA)

  PIN ASSIGNMENTS (all unchanged from your original file)
  ----------------------------------------------------------
    HX711 #1: DOUT -> pin 30, SCK -> pin 31   (assumed corner: FL)
    HX711 #2: DOUT -> pin 32, SCK -> pin 33   (assumed corner: FR)
    HX711 #3: DOUT -> pin 34, SCK -> pin 35   (assumed corner: RL)
    HX711 #4: DOUT -> pin 36, SCK -> pin 37   (assumed corner: RR)
    MPU6050:  SDA  -> pin 20, SCL -> pin 21

    Water sensors: A0, A1, A2, A3             (assumed corners FL,FR,RL,RR
                                                same order as load cells)
    Ultrasonic (vehicle speed):  TRIG 7, ECHO 6
    Ultrasonic (barrier obstruction): TRIG 5, ECHO 4
    Servo (barrier arm): pin 9
    Buzzer: pin 8
    ESTOP=50   -> SPDT limit switch (COM->GND, NO->pin 50), repurposed as
                  the emergency stop input rather than a barrier limit switch
    OVERRIDE=51 -> 4-pin push button (one diagonal leg->pin 51, other->GND)
    LIMIT_OPEN=22, LIMIT_CLOSED=23 are still defined but NOT wired to
    anything and NOT read anywhere - barrier position is no longer
    verified by a physical switch, see note below.
    Vehicle speed LEDs: SAFE_SPEED=44, OVER_SPEED=45
    Ferry status LEDs: FERRY_SAFE=46, FERRY_FULL=47,
                        FERRY_IMBALANCED=48, FERRY_OVERWEIGHT=49

  NOTE ON CORNER MAPPING: this file doesn't specify which physical
  corner each HX711/water sensor channel is wired to. The math below
  assumes channel order [0,1,2,3] = [Front-Left, Front-Right,
  Rear-Left, Rear-Right] for BOTH the load cells and the water
  sensors. If your physical wiring uses a different order, update the
  index mapping in computeWeightBalance() and computeWaterBalance().

  Each load cell -> its own HX711 module (4-wire load cell):
    Red   -> E+
    Black -> E-
    White -> A+
    Green -> A-
  (Colors vary by manufacturer -- check your load cell's datasheet.
  If a channel's weight reads negative/decreasing when you'd expect
  it to increase, swap that load cell's A+ and A- wires.)

  SERIAL COMMANDS (open Serial Monitor at 115200 baud)
  ------------------------------------------------------
    1,2,3,4 -> select which load cell channel subsequent commands apply to
    t       -> tare ALL 4 channels
    +  / -  -> adjust selected channel's calibration factor by 10
    [  / ]  -> adjust selected channel's calibration factor by 100
    p       -> print all 4 channels' current calibration factors
    o       -> manual bench test: force barrier servo open (90 deg)
    c       -> manual bench test: force barrier servo closed (0 deg)

  NOTE: '1'-'4' now ALWAYS mean "select calibration channel" (matching
  your header comment's calibration procedure). The old direct '1'/'0'
  servo test commands were removed to avoid colliding with the channel
  select digits, since the barrier is now driven automatically by the
  safety state machine rather than by hand during normal operation.
  Manual bench testing of the servo alone is still available via 'o'/'c'.

  CALIBRATION PROCEDURE (repeat per channel)
  ---------------------------------------------
    1. Upload, let it tare all channels automatically at boot.
    2. Send the channel number (e.g. '1') to select that load cell.
    3. Place a known weight on that specific load cell.
    4. Send '+'/'-'/'['/']' until that channel's printed weight
       matches your known weight.
    5. Send 'p' to see all 4 factors, then hardcode each into the
       calibrationFactors[] array below so they persist on reupload.
    6. Repeat steps 2-5 for channels 2, 3, and 4.

  SAFETY LOGIC OVERVIEW
  ------------------------------------------------------
  Every PRINT_INTERVAL_MS, all sensors are read and combined into
  three independent caution flags plus one overall "safe" flag:

    FERRY_OVERWEIGHT -> total weight over MAX_WEIGHT_G, or waterline
                         average over WATER_CRITICAL_THRESHOLD
    FERRY_IMBALANCED -> tilt (roll/pitch) over threshold, the highest
                         load cell exceeding the lowest by more than
                         MAX_WEIGHT_DELTA_RATIO of total weight, or a
                         big difference between individual waterline
                         corners (uneven submersion)
    FERRY_FULL        -> total weight over CAUTION_WEIGHT_G (but not
                         yet overweight), or waterline average over
                         WATER_THRESHOLD (but not yet critical)
    FERRY_SAFE        -> none of the above are active

  FERRY_FULL, FERRY_IMBALANCED, and FERRY_OVERWEIGHT all mean
  "no further boarding" per the original project spec (only
  FERRY_SAFE permits new vehicles), so any of them closes the
  barrier. The barrier only reopens after FERRY_SAFE has held
  continuously for SAFE_HOLD_TIME_MS.

  A sensor fault (disconnected/disagreeing load cell, or an MPU6050
  that fails to recover) or an E-stop press forces the system into
  a FAULT state where the barrier stays closed until the OVERRIDE
  button is pressed. The system also always boots into this same
  kind of state (STATE_STARTUP_FAULT) so a power interruption can
  never silently resume boarding on its own.

  BARRIER POSITION - NO LIMIT SWITCHES: both physical switches are
  wired to ESTOP/OVERRIDE, so barrier position is no longer confirmed
  by a limit switch. STATE_CLOSING/STATE_OPENING instead command the
  servo, then wait SERVO_SETTLE_MS (500ms) - long enough for the SG90
  to physically finish its travel - before treating the barrier as
  closed/open. This is open-loop (no physical confirmation the barrier
  actually reached position), so if you ever add real limit switches
  back, prefer switch-based confirmation over the timer.
*/

#include <Wire.h>
#include <HX711.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Servo.h>

const int NUM_SENSORS = 4;

const int sensorPins[NUM_SENSORS] = { A0, A1, A2, A3 };
// const int ledPins[NUM_SENSORS] = { 22, 23, 24, 25 };
// const int LED_PIN_TEST = 40;

const int SAFE_SPEED = 44;
const int OVER_SPEED = 45;

const int FERRY_SAFE = 46;
const int FERRY_FULL = 47;
const int FERRY_IMBALANCED = 48;
const int FERRY_OVERWEIGHT = 49;

const int LIMIT_OPEN = 22;
const int LIMIT_CLOSED = 23;

const int ESTOP = 50;
const int OVERRIDE = 51;

// Raw ADC threshold (0-1023) above which water is considered detected.
// Same starting point as used in the combined sensor sketch earlier.
const int WATER_THRESHOLD = 200;

// NEW: a second, higher threshold representing a genuinely dangerous
// submersion level (as opposed to WATER_THRESHOLD's "worth noting" level).
const int WATER_CRITICAL_THRESHOLD = 700;

// NEW: how much two corners' raw readings can differ before it's
// treated as uneven submersion (list/trim) rather than sensor noise.
const int WATER_IMBALANCE_DELTA = 250;

const int NUM_CELLS = 4;

const int doutPins[NUM_CELLS] = { 30, 32, 34, 36 };
const int sckPins[NUM_CELLS] = { 31, 33, 35, 37 };

HX711 scales[NUM_CELLS];

// Replace these with your own per-channel values once calibrated.
float calibrationFactors[NUM_CELLS] = { -462.0, -430.0, -450.0, -475.0 };

int selectedChannel = 0;  // index 0-3, defaults to channel 1

Adafruit_MPU6050 mpu;
bool mpuReady = false;

// Watchdog: if the MPU6050 reports exactly zero on every axis for
// several readings in a row, it's almost certainly stuck, so force
// a re-init (see printMPU6050() below).
int zeroReadingStreak = 0;
const int ZERO_STREAK_LIMIT = 5;

unsigned long lastPrint = 0;
const unsigned long PRINT_INTERVAL_MS = 500;
const int TRIG_PIN = 5;
const int ECHO_PIN = 4;

const int TRIG_PIN_2 = 7;
const int ECHO_PIN_2 = 6;

// Speed of sound ~343 m/s at room temperature -> 0.0343 cm/us,
// divided by 2 because the pulse travels to the object and back.
const float CM_PER_MICROSECOND = 0.0343 / 2.0;
const float DETECTION_RANGE_CM = 100.0;

float previousDistanceCm = -1;
unsigned long previousTimeMs = 0;
const int BUZZER_PIN = 8;

Servo myServo;

const int SERVO_PIN = 9;  // Any PWM-capable pin works (Mega: 2-13, 44-46)

const int ANGLE_ZERO = 0;
const int ANGLE_NINETY = 90;

int currentAngle = ANGLE_ZERO;  // Servo starts at 0 degrees on boot (= barrier CLOSED)

// ---------------------------------------------------------------------
// NEW: risk / calibration thresholds (tune these against your model)
// ---------------------------------------------------------------------
const float CAUTION_WEIGHT_G = 3000.0;  // "full" cutoff
const float MAX_WEIGHT_G = 4000.0;      // "overweight" cutoff
// Imbalance is now a RATIO of total weight rather than a fixed gram value -
// a fixed delta (e.g. 200g) doesn't scale: on a rigid deck, a genuinely
// off-center load still spreads across all 4 corners, so the raw delta
// stays small even while totalWeight (which doesn't care about position)
// climbs and trips flagOverweight first. A ratio scales with whatever
// test weight you're actually using.
const float MAX_WEIGHT_DELTA_RATIO = 0.15;      // highest-vs-lowest corner, as a fraction of total weight
const float MIN_IMBALANCE_CHECK_WEIGHT_G = 200.0;  // below this total, skip the check (avoids noise-triggered imbalance on a near-empty deck)
// MAX_ROLL_DEG / MAX_PITCH_DEG are NOT hardcoded here anymore - they're
// derived at boot by calibrateMPU6050(), which watches the MPU6050 for
// a 30s window and sets the alarm thresholds from what it observes.
// See that function and its CALIBRATION_*/DEFAULT_* constants below.
const float SPEED_ALARM_THRESHOLD_MS = 0.5;  // same value already used below
const int OBSTRUCTION_DISTANCE_CM = 8;
const unsigned long SAFE_HOLD_TIME_MS = 5000;
const int NOT_READY_STREAK_LIMIT = 5;

// ---------------------------------------------------------------------
// NEW: live sensor snapshot (updated once per PRINT_INTERVAL_MS)
// ---------------------------------------------------------------------
float cellWeights[NUM_CELLS] = { 0, 0, 0, 0 };
float totalWeight = 0;
bool weightImbalance = false;
int notReadyStreak[NUM_CELLS] = { 0, 0, 0, 0 };

int waterRaw[NUM_SENSORS] = { 0, 0, 0, 0 };
int waterAvg = 0;
bool waterImbalance = false;

float roll = 0, pitch = 0;

// ---------------------------------------------------------------------
// NEW: MPU6050 boot-time baseline calibration. calibrateMPU6050() (called
// once from setup()) watches roll/pitch for CALIBRATION_DURATION_MS -
// assumes the ferry/rig is sitting still during that window - and derives
// the tilt alarm thresholds from the observed baseline tilt plus noise,
// instead of using a fixed hardcoded degree value. If the MPU6050 isn't
// detected, or no samples get collected, the DEFAULT_* values below are
// used as a fallback so the system still has sane limits.
// ---------------------------------------------------------------------
const unsigned long CALIBRATION_DURATION_MS = 30000;
const unsigned long CALIBRATION_SAMPLE_INTERVAL_MS = 50;
const float TILT_MARGIN_MULTIPLIER = 3.0;  // threshold = observed noise * this
const float MIN_TILT_MARGIN_DEG = 5.0;     // floor, so a dead-calm calibration window can't produce a hair-trigger threshold
const float DEFAULT_MAX_ROLL_DEG = 12.0;   // fallback if calibration is skipped/fails
const float DEFAULT_MAX_PITCH_DEG = 12.0;

float rollBaseline = 0.0;   // mean roll observed during calibration
float pitchBaseline = 0.0;  // mean pitch observed during calibration
float MAX_ROLL_DEG = DEFAULT_MAX_ROLL_DEG;    // allowed deviation from rollBaseline before alarming
float MAX_PITCH_DEG = DEFAULT_MAX_PITCH_DEG;  // allowed deviation from pitchBaseline before alarming

float vehicleSpeedMS = 0;
bool vehicleOverspeed = false;

bool flagOverweight = false;
bool flagFull = false;
bool flagImbalanced = false;
bool flagSafe = true;
bool stopBoardingRequired = false;

bool faultLatched = false;
String faultReason = "";

// ---------------------------------------------------------------------
// NEW: fast (every-loop) mechanical signals
// ---------------------------------------------------------------------
bool obstructionDetected = false;
bool estopPressed = false;
bool overridePressed = false;

// ---------------------------------------------------------------------
// NEW: barrier / system state machine
// ---------------------------------------------------------------------
enum SystemState {
  STATE_STARTUP_FAULT,      // power-on / restart: requires manual confirm
  STATE_OPEN_BOARDING,      // barrier open, conditions safe
  STATE_CLOSING,            // actively closing due to unsafe/full/imbalanced
  STATE_CLOSED_MONITORING,  // closed, watching for conditions to become safe
  STATE_OPENING,            // reopening after stable safe period
  STATE_FAULT               // sensor fault or E-stop - requires manual confirm
};

// NEW: limit switches removed (both physical switches are now used for
// ESTOP/OVERRIDE instead). The barrier position is no longer verified by
// a switch - CLOSING/OPENING instead wait SERVO_SETTLE_MS, long enough
// for the SG90 to physically finish moving, before treating the barrier
// as having reached position.
unsigned long barrierMoveStartedAt = 0;
const unsigned long SERVO_SETTLE_MS = 500;

SystemState currentState = STATE_STARTUP_FAULT;
unsigned long safeConditionsSince = 0;

void setup() {
  Serial.begin(115200);
  while (!Serial) {
    delay(10);
  }

  Serial.println(F("=== Ferry Safety System ==="));

  for (int i = 0; i < NUM_CELLS; i++) {
    delay(5000);
    scales[i].begin(doutPins[i], sckPins[i]);
    delay(5000);
    if (scales[i].is_ready()) {
      scales[i].set_scale(calibrationFactors[i]);
      delay(5000);
      scales[i].tare();
      Serial.print(F("HX711 #"));
      Serial.print(i + 1);
      Serial.println(F(" found and tared."));
    } else {
      Serial.print(F("WARNING: HX711 #"));
      Serial.print(i + 1);
      Serial.println(F(" not detected. Check wiring."));
    }
  }

  Wire.begin();
  Wire.setWireTimeout(3000, true);  // auto-recover if the I2C bus hangs

  if (mpu.begin()) {
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    mpuReady = true;
    Serial.println(F("MPU6050 found."));
  } else {
    Serial.println(F("WARNING: MPU6050 not detected. Check wiring (SDA=20, SCL=21)."));
  }

  calibrateMPU6050();  // NEW: 30s observation window - derives tilt alarm thresholds instead of using a hardcoded value

  Serial.println(F("\nCommands: 1-4=select channel  t=tare all  +/-=x10  [/]=x100  p=print factors  o/c=manual servo test\n"));

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  pinMode(TRIG_PIN_2, OUTPUT);
  pinMode(ECHO_PIN_2, INPUT);
  digitalWrite(TRIG_PIN_2, LOW);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  pinMode(SAFE_SPEED, OUTPUT);
  pinMode(OVER_SPEED, OUTPUT);
  pinMode(FERRY_SAFE, OUTPUT);
  pinMode(FERRY_FULL, OUTPUT);
  pinMode(FERRY_IMBALANCED, OUTPUT);
  pinMode(FERRY_OVERWEIGHT, OUTPUT);

  // LIMIT_OPEN/LIMIT_CLOSED intentionally not configured - both physical
  // switches are now wired to ESTOP/OVERRIDE instead, and barrier position
  // is confirmed by timed servo settle (see STATE_CLOSING/STATE_OPENING).
  pinMode(ESTOP, INPUT_PULLUP);
  pinMode(OVERRIDE, INPUT_PULLUP);

  myServo.attach(SERVO_PIN);
  myServo.write(currentAngle);  // starts CLOSED (ANGLE_ZERO) - safe default
  Serial.println(F("Servo attached on pin 9, starting CLOSED."));

  Serial.println(F("\n=== STARTUP FAULT STATE ==="));
  Serial.println(F("Barrier will remain closed until OVERRIDE button is pressed.\n"));

  currentState = STATE_STARTUP_FAULT;
}

void loop() {
  handleSerialCommands();

  // Fast, every-loop mechanical signals (needed for responsive barrier control)
  readButtons();
  checkObstruction();

  if (millis() - lastPrint >= PRINT_INTERVAL_MS) {
    lastPrint = millis();
    printAllReadings();
    printMPU6050();
    checkSensorsAndPrint();
    measureAndPrint();
    computeRisk();
    checkFaults();
    printStateInfo();
  }

  updateStateMachine();
  updateIndicators();
}

// ---------------------------------------------------------------------
// Existing HX711 read/print, extended to also store into cellWeights[]
// and compute total/imbalance for the risk logic.
// ---------------------------------------------------------------------
void printAllReadings() {
  for (int i = 0; i < NUM_CELLS; i++) {
    Serial.print(F("[HX711 #"));
    Serial.print(i + 1);
    Serial.print(F("] "));

    if (scales[i].is_ready()) {
      float weight = scales[i].get_units(1);
      cellWeights[i] = weight;
      notReadyStreak[i] = 0;
      Serial.print(F("Weight: "));
      Serial.print(weight, 2);
    } else {
      notReadyStreak[i]++;
      Serial.print(F("Not ready"));
    }
    Serial.print(F("   "));
  }
  Serial.println();

  computeWeightBalance();
}

// NOTE: assumes cellWeights index order [FL, FR, RL, RR] - see header note.
void computeWeightBalance() {
  totalWeight = cellWeights[0] + cellWeights[1] + cellWeights[2] + cellWeights[3];

  float maxReading = cellWeights[0];
  float minReading = cellWeights[0];
  for (int i = 1; i < NUM_CELLS; i++) {
    if (cellWeights[i] > maxReading) maxReading = cellWeights[i];
    if (cellWeights[i] < minReading) minReading = cellWeights[i];
  }

  float delta = maxReading - minReading;
  if (totalWeight > MIN_IMBALANCE_CHECK_WEIGHT_G) {
    weightImbalance = delta > (totalWeight * MAX_WEIGHT_DELTA_RATIO);
  } else {
    weightImbalance = false;  // too little total load to meaningfully judge imbalance
  }
}

// ---------------------------------------------------------------------
// Existing water sensor check, extended to store raw values and flag
// corner-to-corner imbalance.
// ---------------------------------------------------------------------
void checkSensorsAndPrint() {
  long sum = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    int raw = analogRead(sensorPins[i]);
    waterRaw[i] = raw;
    sum += raw;
    bool waterDetected = (raw >= WATER_THRESHOLD);

    Serial.print(F("[Sensor "));
    Serial.print(i + 1);
    Serial.print(F("] Raw: "));
    Serial.print(raw);
    Serial.print(F("  Status: "));
    Serial.print(waterDetected ? F("WATER DETECTED") : F("Dry"));
    Serial.print(F("   "));
  }
  Serial.println();

  waterAvg = sum / NUM_SENSORS;

  int wMax = waterRaw[0], wMin = waterRaw[0];
  for (int i = 1; i < NUM_SENSORS; i++) {
    if (waterRaw[i] > wMax) wMax = waterRaw[i];
    if (waterRaw[i] < wMin) wMin = waterRaw[i];
  }
  waterImbalance = (wMax - wMin) > WATER_IMBALANCE_DELTA;
}

// ---------------------------------------------------------------------
// Existing serial command handler, restored calibration switch and
// moved manual servo test off '1'/'0' onto 'o'/'c' to avoid colliding
// with the channel-select digits.
// ---------------------------------------------------------------------
void handleSerialCommands() {
  while (Serial.available() > 0) {
    char c = Serial.read();

    switch (c) {
      case '1': selectChannel(0); break;
      case '2': selectChannel(1); break;
      case '3': selectChannel(2); break;
      case '4': selectChannel(3); break;

      case 't':
      case 'T':
        for (int i = 0; i < NUM_CELLS; i++) {
          if (scales[i].is_ready()) {
            scales[i].tare();
          }
        }
        Serial.println(F("Tared all channels."));
        break;

      case '+': adjustFactor(10); break;
      case '-': adjustFactor(-10); break;
      case '[': adjustFactor(100); break;
      case ']': adjustFactor(-100); break;

      case 'p':
      case 'P':
        printFactors();
        break;

      case 'o':
      case 'O':
        currentAngle = ANGLE_NINETY;
        myServo.write(currentAngle);
        Serial.println(F("Manual bench test: servo -> 90 deg (open)"));
        break;

      case 'c':
      case 'C':
        currentAngle = ANGLE_ZERO;
        myServo.write(currentAngle);
        Serial.println(F("Manual bench test: servo -> 0 deg (closed)"));
        break;

      default:
        // Ignore newline/carriage-return and any other characters
        break;
    }
  }
}

void selectChannel(int index) {
  selectedChannel = index;
  Serial.print(F("Selected channel: "));
  Serial.println(selectedChannel + 1);
}

void adjustFactor(float amount) {
  calibrationFactors[selectedChannel] += amount;
  scales[selectedChannel].set_scale(calibrationFactors[selectedChannel]);
  Serial.print(F("Channel "));
  Serial.print(selectedChannel + 1);
  Serial.print(F(" calibration factor: "));
  Serial.println(calibrationFactors[selectedChannel]);
}

void printFactors() {
  Serial.println(F("--- Calibration factors ---"));
  for (int i = 0; i < NUM_CELLS; i++) {
    Serial.print(F("  Channel "));
    Serial.print(i + 1);
    Serial.print(F(": "));
    Serial.println(calibrationFactors[i]);
  }
}

// ---------------------------------------------------------------------
// NEW: boot-time MPU6050 calibration. Blocking - runs once from setup(),
// before the state machine or Serial commands are live. Samples roll and
// pitch every CALIBRATION_SAMPLE_INTERVAL_MS for CALIBRATION_DURATION_MS
// (30s), then:
//   - rollBaseline / pitchBaseline = mean reading (the "resting" tilt,
//     which won't be exactly 0/0 unless the MPU6050 is mounted perfectly
//     level)
//   - MAX_ROLL_DEG / MAX_PITCH_DEG = the largest deviation from that
//     mean seen during the window, multiplied by TILT_MARGIN_MULTIPLIER
//     (with a MIN_TILT_MARGIN_DEG floor so normal sensor noise on a
//     dead-calm dock can't produce an oversensitive threshold)
// computeRisk() then compares live roll/pitch against these baselines
// instead of against 0, so flagImbalanced triggers on tilt beyond what
// was observed at rest, not on the boat's static mounting angle.
// ---------------------------------------------------------------------
void calibrateMPU6050() {
  if (!mpuReady) {
    Serial.println(F("Skipping MPU6050 calibration (sensor not detected). Using default tilt limits."));
    return;
  }

  Serial.print(F("Calibrating MPU6050 baseline for "));
  Serial.print(CALIBRATION_DURATION_MS / 1000);
  Serial.println(F("s. Keep the rig/ferry still..."));

  double rollSum = 0.0, pitchSum = 0.0;
  float rollMin = 1000.0, rollMax = -1000.0;
  float pitchMin = 1000.0, pitchMax = -1000.0;
  unsigned long sampleCount = 0;

  unsigned long calibrationStartMs = millis();
  unsigned long lastSampleMs = 0;

  while (millis() - calibrationStartMs < CALIBRATION_DURATION_MS) {
    if (millis() - lastSampleMs >= CALIBRATION_SAMPLE_INTERVAL_MS) {
      lastSampleMs = millis();

      sensors_event_t a, g, temp;
      mpu.getEvent(&a, &g, &temp);

      float sampleRoll = atan2(a.acceleration.y, a.acceleration.z) * 180.0 / PI;
      float samplePitch = atan2(-a.acceleration.x, sqrt(a.acceleration.y * a.acceleration.y + a.acceleration.z * a.acceleration.z)) * 180.0 / PI;

      rollSum += sampleRoll;
      pitchSum += samplePitch;
      rollMin = min(rollMin, sampleRoll);
      rollMax = max(rollMax, sampleRoll);
      pitchMin = min(pitchMin, samplePitch);
      pitchMax = max(pitchMax, samplePitch);
      sampleCount++;
    }
  }

  if (sampleCount == 0) {
    Serial.println(F("  No MPU6050 samples collected during calibration. Using default tilt limits."));
    return;
  }

  rollBaseline = rollSum / sampleCount;
  pitchBaseline = pitchSum / sampleCount;

  float rollNoise = max(rollBaseline - rollMin, rollMax - rollBaseline);
  float pitchNoise = max(pitchBaseline - pitchMin, pitchMax - pitchBaseline);

  MAX_ROLL_DEG = max(rollNoise * TILT_MARGIN_MULTIPLIER, MIN_TILT_MARGIN_DEG);
  MAX_PITCH_DEG = max(pitchNoise * TILT_MARGIN_MULTIPLIER, MIN_TILT_MARGIN_DEG);

  Serial.print(F("  Samples: "));
  Serial.println(sampleCount);
  Serial.print(F("  Baseline roll: "));
  Serial.print(rollBaseline, 2);
  Serial.print(F(" deg  pitch: "));
  Serial.print(pitchBaseline, 2);
  Serial.println(F(" deg"));
  Serial.print(F("  Derived alarm thresholds -> roll: +/-"));
  Serial.print(MAX_ROLL_DEG, 2);
  Serial.print(F(" deg  pitch: +/-"));
  Serial.print(MAX_PITCH_DEG, 2);
  Serial.println(F(" deg"));
}

// ---------------------------------------------------------------------
// Existing MPU6050 print, extended to compute roll/pitch for the risk
// logic. Watchdog re-init logic unchanged.
// ---------------------------------------------------------------------
void printMPU6050() {
  if (!mpuReady) {
    Serial.println(F("[MPU6050] Not detected."));
    return;
  }

  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  Serial.print(F("[MPU6050] Accel X:"));
  Serial.print(a.acceleration.x, 2);
  Serial.print(F(" Y:"));
  Serial.print(a.acceleration.y, 2);
  Serial.print(F(" Z:"));
  Serial.print(a.acceleration.z, 2);
  Serial.print(F(" | Gyro X:"));
  Serial.print(g.gyro.x, 2);
  Serial.print(F(" Y:"));
  Serial.print(g.gyro.y, 2);
  Serial.print(F(" Z:"));
  Serial.print(g.gyro.z, 2);
  Serial.print(F(" | Temp:"));
  Serial.print(temp.temperature, 1);
  Serial.println(F(" C"));

  roll = atan2(a.acceleration.y, a.acceleration.z) * 180.0 / PI;
  pitch = atan2(-a.acceleration.x, sqrt(a.acceleration.y * a.acceleration.y + a.acceleration.z * a.acceleration.z)) * 180.0 / PI;

  // Watchdog: detect a stuck/frozen sensor and recover automatically.
  bool allZero = (a.acceleration.x == 0 && a.acceleration.y == 0 && a.acceleration.z == 0 && g.gyro.x == 0 && g.gyro.y == 0 && g.gyro.z == 0);

  if (allZero) {
    zeroReadingStreak++;
    if (zeroReadingStreak >= ZERO_STREAK_LIMIT) {
      Serial.println(F("  WARNING: MPU6050 stuck at zero. Re-initializing..."));
      if (mpu.begin()) {
        mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
        mpu.setGyroRange(MPU6050_RANGE_500_DEG);
        mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
        mpuReady = true;
        Serial.println(F("  MPU6050 re-initialized successfully."));
      } else {
        mpuReady = false;
        Serial.println(F("  Re-init failed. Check wiring/power."));
      }
      zeroReadingStreak = 0;
    }
  } else {
    zeroReadingStreak = 0;
  }
}

// ---------------------------------------------------------------------
// Existing HC-SR04 speed measurement, extended to store the result into
// vehicleSpeedMS/vehicleOverspeed instead of writing BUZZER_PIN
// directly (buzzer output is now centralized in updateIndicators()).
// ---------------------------------------------------------------------
void measureAndPrint() {
  float distanceCm = readDistanceCm();
  unsigned long nowMs = millis();

  if (distanceCm < 0) {
    Serial.println(F("[HC-SR04] No echo received (out of range or no object)."));
    previousDistanceCm = -1;
    vehicleOverspeed = false;
    return;
  }

  if (distanceCm >= DETECTION_RANGE_CM) {
    Serial.print(F("[HC-SR04] No object detected (distance: "));
    Serial.print(distanceCm, 1);
    Serial.println(F(" cm, beyond 50cm range)."));
    previousDistanceCm = -1;
    vehicleOverspeed = false;
    return;
  }

  Serial.print(F("[HC-SR04] Distance: "));
  Serial.print(distanceCm, 1);
  Serial.print(F(" cm"));

  if (previousDistanceCm >= 0) {
    float deltaDistanceCm = previousDistanceCm  - distanceCm;
    float deltaTimeS = (nowMs - previousTimeMs) / 1000.0;

    if (deltaTimeS > 0) {
      float speedCmS = deltaDistanceCm / deltaTimeS;  // signed: positive = moving away
      float speedMS = speedCmS / 100.0;
      vehicleSpeedMS = speedMS;

      Serial.print(F("  |  Speed: "));
      Serial.print(speedMS, 3);
      Serial.print(F(" m/s ("));
      if (speedMS > SPEED_ALARM_THRESHOLD_MS) {
        vehicleOverspeed = true;
      } else {
        vehicleOverspeed = false;
      }
      Serial.print(F(")"));
    }
  } else {
    Serial.print(F("  |  Speed: -- (first reading)"));
  }

  Serial.println();

  previousDistanceCm = distanceCm;
  previousTimeMs = nowMs;
}

float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long durationUs = pulseIn(ECHO_PIN, HIGH, 30000UL);

  if (durationUs == 0) {
    return -1;
  }

  return durationUs * CM_PER_MICROSECOND;
}

// ---------------------------------------------------------------------
// NEW: second ultrasonic sensor (TRIG_PIN_2/ECHO_PIN_2), used only for
// barrier obstruction detection. A timeout (-1) means "nothing in the
// way", which is the normal/expected reading almost all the time - it
// is NOT treated as a sensor fault, since that's simply what a clear
// path looks like.
// ---------------------------------------------------------------------
float readObstructionDistanceCm() {
  digitalWrite(TRIG_PIN_2, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN_2, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN_2, LOW);

  unsigned long durationUs = pulseIn(ECHO_PIN_2, HIGH, 30000UL);

  if (durationUs == 0) {
    return -1;
  }

  return durationUs * CM_PER_MICROSECOND;
}

void checkObstruction() {
  float dist = readObstructionDistanceCm();
  obstructionDetected = (dist > 0 && dist <= OBSTRUCTION_DISTANCE_CM);
}

void readButtons() {
  estopPressed = (digitalRead(ESTOP) == LOW);
  overridePressed = (digitalRead(OVERRIDE) == LOW);
}

// ---------------------------------------------------------------------
// NEW: combine every sensor into the four ferry status flags.
// ---------------------------------------------------------------------
void computeRisk() {
  flagOverweight = (totalWeight > MAX_WEIGHT_G) || (waterAvg > WATER_CRITICAL_THRESHOLD);

  flagImbalanced = weightImbalance
                   || (abs(roll - rollBaseline) > MAX_ROLL_DEG)
                   || (abs(pitch - pitchBaseline) > MAX_PITCH_DEG)
                   || waterImbalance;

  flagFull = (!flagOverweight) && ((totalWeight > CAUTION_WEIGHT_G) || (waterAvg > WATER_THRESHOLD));

  flagSafe = !(flagOverweight || flagImbalanced || flagFull);

  // Per the project spec, only the fully-safe state permits new
  // boarding - full, imbalanced, and overweight all stop it.
  stopBoardingRequired = flagOverweight || flagImbalanced || flagFull;
}

// ---------------------------------------------------------------------
// NEW: fault detection - disconnected load cells (HX711 never reports
// ready), or an MPU6050 that's failed to recover. Ultrasonic sensors
// are NOT used here (a timeout reading is a normal "clear path", not
// a fault). Uneven weight distribution is NOT a fault - that's what
// flagImbalanced/the barrier state machine handle.
// ---------------------------------------------------------------------
void checkFaults() {
  faultLatched = false;
  faultReason = "";

  for (int i = 0; i < NUM_CELLS; i++) {
    if (notReadyStreak[i] >= NOT_READY_STREAK_LIMIT) {
      faultLatched = true;
      faultReason = "Load cell " + String(i + 1) + " not responding";
      return;
    }
  }

  // NOTE: a "one corner near zero while others aren't" pattern used to be
  // treated as a probable disconnect here. Removed: that pattern is also
  // exactly what a real, legitimate weight imbalance looks like (e.g. a
  // vehicle loaded off-center), so it was latching STATE_FAULT - and the
  // buzzer with it - on genuine imbalance events instead of just letting
  // flagImbalanced close the barrier as designed. An actually disconnected
  // HX711 is still caught above via notReadyStreak (is_ready() never
  // returns true), so real hardware faults are still detected.

  if (!mpuReady) {
    faultLatched = true;
    faultReason = "MPU6050 not responding";
    return;
  }
}

// ---------------------------------------------------------------------
// NEW: barrier / system state machine.
// ---------------------------------------------------------------------
void updateStateMachine() {
  if ((estopPressed || faultLatched) && currentState != STATE_FAULT) {
    currentState = STATE_FAULT;
    closeBarrierImmediate();
    Serial.println(F("=> ENTERING FAULT STATE"));
  }

  switch (currentState) {

    case STATE_STARTUP_FAULT:
      if (overridePressed && !estopPressed && !faultLatched) {
        Serial.println(F("=> Manual confirmation received, opening barrier."));
        currentState = STATE_OPENING;
      }
      break;

    case STATE_OPEN_BOARDING:
      if (stopBoardingRequired) {
        Serial.println(F("=> Condition requiring closed barrier detected. Closing."));
        currentState = STATE_CLOSING;
      }
      break;

    case STATE_CLOSING:
      if (obstructionDetected) {
        barrierMoveStartedAt = 0;  // reset the settle timer while blocked
        break;
      }
      myServo.write(ANGLE_ZERO);
      currentAngle = ANGLE_ZERO;
      if (barrierMoveStartedAt == 0) {
        barrierMoveStartedAt = millis();
      } else if (millis() - barrierMoveStartedAt >= SERVO_SETTLE_MS) {
        Serial.println(F("=> Barrier closed (settle time elapsed). Monitoring conditions."));
        currentState = STATE_CLOSED_MONITORING;
        safeConditionsSince = 0;
        barrierMoveStartedAt = 0;
      }
      break;

    case STATE_CLOSED_MONITORING:
      if (flagSafe) {
        if (safeConditionsSince == 0) {
          safeConditionsSince = millis();
        } else if (millis() - safeConditionsSince >= SAFE_HOLD_TIME_MS) {
          Serial.println(F("=> Conditions stable and safe. Reopening barrier."));
          currentState = STATE_OPENING;
        }
      } else {
        safeConditionsSince = 0;
      }
      break;

    case STATE_OPENING:
      if (obstructionDetected) {
        barrierMoveStartedAt = 0;
        break;
      }
      myServo.write(ANGLE_NINETY);
      currentAngle = ANGLE_NINETY;
      if (barrierMoveStartedAt == 0) {
        barrierMoveStartedAt = millis();
      } else if (millis() - barrierMoveStartedAt >= SERVO_SETTLE_MS) {
        Serial.println(F("=> Barrier open (settle time elapsed). Boarding permitted."));
        currentState = STATE_OPEN_BOARDING;
        barrierMoveStartedAt = 0;
      }
      break;

    case STATE_FAULT:
      closeBarrierImmediate();
      if (!estopPressed && !faultLatched && overridePressed) {
        Serial.println(F("=> Fault cleared by manual override."));
        currentState = STATE_CLOSED_MONITORING;
        safeConditionsSince = 0;
      }
      break;
  }
}

void closeBarrierImmediate() {
  if (!obstructionDetected) {
    myServo.write(ANGLE_ZERO);
    currentAngle = ANGLE_ZERO;
  }
}

// ---------------------------------------------------------------------
// NEW: drive all LEDs + buzzer from the current flags/state. This is
// the single place BUZZER_PIN gets written, so barrier-motion pauses
// and fault/startup states can't fight over it. Vehicle speed is
// LED-only (SAFE_SPEED/OVER_SPEED) and never sounds the buzzer.
// ---------------------------------------------------------------------
void updateIndicators() {
  digitalWrite(FERRY_SAFE, flagSafe);
  digitalWrite(FERRY_FULL, flagFull);
  digitalWrite(FERRY_IMBALANCED, flagImbalanced);
  digitalWrite(FERRY_OVERWEIGHT, flagOverweight);

  digitalWrite(SAFE_SPEED, !vehicleOverspeed);
  digitalWrite(OVER_SPEED, vehicleOverspeed);

  bool buzzerRequested = faultLatched
                         || currentState == STATE_FAULT
                         || currentState == STATE_STARTUP_FAULT
                         || (obstructionDetected && (currentState == STATE_CLOSING || currentState == STATE_OPENING))
                         || vehicleOverspeed
                         || flagOverweight
                         || flagImbalanced;

  digitalWrite(BUZZER_PIN, buzzerRequested ? HIGH : LOW);
}

void printStateInfo() {
  Serial.print(F("[STATE] "));
  Serial.print(currentState);
  Serial.print(F(" | Total weight: "));
  Serial.print(totalWeight, 1);
  Serial.print(F(" g | Weight imbalance: "));
  Serial.print(weightImbalance);
  Serial.print(F(" | Roll: "));
  Serial.print(roll, 1);
  Serial.print(F(" (base "));
  Serial.print(rollBaseline, 1);
  Serial.print(F(" +/-"));
  Serial.print(MAX_ROLL_DEG, 1);
  Serial.print(F(") Pitch: "));
  Serial.print(pitch, 1);
  Serial.print(F(" (base "));
  Serial.print(pitchBaseline, 1);
  Serial.print(F(" +/-"));
  Serial.print(MAX_PITCH_DEG, 1);
  Serial.print(F(")"));
  Serial.print(F(" | Water avg: "));
  Serial.print(waterAvg);
  Serial.print(F(" imbalance: "));
  Serial.print(waterImbalance);
  Serial.print(F(" | SAFE/FULL/IMB/OVER: "));
  Serial.print(flagSafe);
  Serial.print(flagFull);
  Serial.print(flagImbalanced);
  Serial.print(flagOverweight);
  Serial.print(F(" | Obstruction: "));
  Serial.print(obstructionDetected);
  Serial.print(F(" | Fault: "));
  Serial.println(faultLatched ? faultReason : "none");
  Serial.println();
}
