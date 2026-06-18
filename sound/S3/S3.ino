/*
  WOZ Servo Creature (4 servos, tabletop "tentacles")

  这版代码按“最小 units -> 配方倍数 -> 实际运动参数 -> 状态执行”重整，
  但 ABCD / TI / TO 的可见运动效果保持和当前稳定版一致。

  Pins: 1->D3, 2->D5, 3->D6, 4->D9

  Serial Monitor:
    - 115200 baud
    - line ending: Newline
    Commands:
      A  -> ambient
      BL -> attending left
      BR -> attending right
      CL -> imbalance cue (left dominant -> invite right)
      CR -> imbalance cue (right dominant -> invite left)
      D  -> rupture/overlap
      N  -> neutral hold (all 90)
      TI i -> test center-ward for servo i (1..4)
      TO i -> test side-ward for servo i (1..4)
      HELP -> help
      CAL i s -> flip direction of servo i (1..4), s=1 or -1. Example: CAL 2 -1
*/

#include <Servo.h>
#include <SoftwareSerial.h>
#include <DFRobotDFPlayerMini.h>

static const uint8_t DFPLAYER_RX_PIN = 11;  // Arduino D11 <- DFPlayer TX
static const uint8_t DFPLAYER_TX_PIN = 10;  // Arduino D10 -> DFPlayer RX
static const uint8_t DFPLAYER_VOLUME = 30;
static const uint16_t TRACK_BL_BR = 4;
static const uint16_t TRACK_CL_CR = 5;
static const uint16_t TRACK_D = 6;

SoftwareSerial mp3Serial(DFPLAYER_RX_PIN, DFPLAYER_TX_PIN);
DFRobotDFPlayerMini dfPlayer;
bool dfPlayerReady = false;

// ---------------------------------------------------------------------------
// Hardware mapping / calibration
// ---------------------------------------------------------------------------

static const uint8_t N_SERVOS = 4;
static const uint8_t SERVO_PINS[N_SERVOS] = {3, 5, 6, 9};   // servo1..4 -> D3/D5/D6/D9
static const int NEUTRAL[N_SERVOS] = {90, 90, 90, 90};      // per-servo neutral center
static const int ANGLE_MIN = 0;
static const int ANGLE_MAX = 180;

// Keep the verified left/right abstraction from the existing sketch.
// IMPORTANT: LEFT / RIGHT in commands and modes use the observer-facing frame:
// when you face the object, your right side maps to the code's RIGHT side.
// In the object's own body-facing frame, that same side would read as its left.
// Positive means this servo's "open to its own side" direction is positive.
static const int OUT_SIGN[N_SERVOS] = {+1, -1, -1, +1};

// Runtime mounting flip. Use CAL if a servo is physically reversed.
int dirFlip[N_SERVOS] = {+1, +1, +1, +1};

// ---------------------------------------------------------------------------
// Layer 1: minimal units
// All motion values above the hardware layer must be built from these units.
// ---------------------------------------------------------------------------

static const int ANGLE_UNIT_DEG = 1;               // minimal amplitude unit
static const unsigned long TIME_UNIT_MS = 25;      // minimal time unit
static const int COUNT_UNIT = 1;                   // minimal count unit
static const int RATIO_UNIT_BP = 1;                // minimal ratio unit (basis points)

// With neutral at 90 and limits at 0..180, full travel from center is 90 deg.
static const int FULL_SWEEP_U = 90;
static const int FULL_RATIO_BP = 1000;

#define DEG_U(n)   ((n) * ANGLE_UNIT_DEG)
#define TIME_U(n)  ((unsigned long)(n) * TIME_UNIT_MS)
#define COUNT_U(n) ((n) * COUNT_UNIT)
#define RATIO_BP(n) ((n) * RATIO_UNIT_BP)

// ---------------------------------------------------------------------------
// Layer 2: unified motion dimensions
// This layer should stay fixed across M1 / M2. It defines only generic sizes,
// durations, counts, and ratios - not state-specific names.
// ---------------------------------------------------------------------------

static const int AMP_MICRO_U = 4;
static const int AMP_SMALL_U = 20;
static const int AMP_MEDIUM_U = 40;
static const int AMP_LARGE_U = 45;
static const int AMP_XL_U = 60;
static const int AMP_FULL_U = FULL_SWEEP_U;

static const unsigned long TIME_TICK_TU = 1UL;
static const unsigned long TIME_QUICK_TU = 8UL;
static const unsigned long TIME_SHORT_TU = 10UL;
static const unsigned long TIME_SWEEP_TU = 14UL;
static const unsigned long TIME_MEDIUM_TU = 28UL;
static const unsigned long TIME_HOLD_TU = 40UL;
static const unsigned long TIME_GLIDE_TU = 48UL;
static const unsigned long TIME_AMBIENT_TU = 480UL;

static const int COUNT_SINGLE_U = 1;
static const int COUNT_DOUBLE_U = 2;
static const int COUNT_TRIPLE_U = 3;

static const int RATIO_NONE_BP = RATIO_BP(0);
static const int RATIO_HALF_BP = RATIO_BP(500);
static const int RATIO_FULL_BP = RATIO_BP(1000);

// ---------------------------------------------------------------------------
// Layer 3: materialized generic runtime dimensions
// These are fixed conversions from Layer 1 + Layer 2.
// ---------------------------------------------------------------------------

static const int AMP_MICRO_DEG = DEG_U(AMP_MICRO_U);
static const int AMP_SMALL_DEG = DEG_U(AMP_SMALL_U);
static const int AMP_MEDIUM_DEG = DEG_U(AMP_MEDIUM_U);
static const int AMP_LARGE_DEG = DEG_U(AMP_LARGE_U);
static const int AMP_XL_DEG = DEG_U(AMP_XL_U);
static const int AMP_FULL_DEG = DEG_U(AMP_FULL_U);

static const unsigned long TIME_TICK_MS = TIME_U(TIME_TICK_TU);
static const unsigned long TIME_QUICK_MS = TIME_U(TIME_QUICK_TU);
static const unsigned long TIME_SHORT_MS = TIME_U(TIME_SHORT_TU);
static const unsigned long TIME_SWEEP_MS = TIME_U(TIME_SWEEP_TU);
static const unsigned long TIME_MEDIUM_MS = TIME_U(TIME_MEDIUM_TU);
static const unsigned long TIME_HOLD_MS = TIME_U(TIME_HOLD_TU);
static const unsigned long TIME_GLIDE_MS = TIME_U(TIME_GLIDE_TU);
static const unsigned long TIME_AMBIENT_MS = TIME_U(TIME_AMBIENT_TU);

static const int COUNT_SINGLE = COUNT_U(COUNT_SINGLE_U);
static const int COUNT_DOUBLE = COUNT_U(COUNT_DOUBLE_U);
static const int COUNT_TRIPLE = COUNT_U(COUNT_TRIPLE_U);

// ---------------------------------------------------------------------------
// Layer 4: state machine / motion execution
// ---------------------------------------------------------------------------

enum SideTarget {
  SIDE_LEFT = -1,
  SIDE_CENTER = 0,
  SIDE_RIGHT = 1
};

enum SpreadTarget {
  SPREAD_GATHER = -1,   // move toward center
  SPREAD_CENTER = 0,
  SPREAD_OPEN = 1       // move away from center
};

enum WaveShape {
  WAVE_SINE_SIGNED = 0,
  WAVE_COSINE_BLEND
};

enum CPrimitive {
  C_PRIM_START_TO_DOMINANT = 0,
  C_PRIM_DOMINANT_TO_INVITE,
  C_PRIM_INVITE_JITTER,
  C_PRIM_INVITE_TO_DOMINANT
};

enum DPrimitive {
  D_PRIM_START_TO_OPEN = 0,
  D_PRIM_OPEN_TO_GATHER,
  D_PRIM_GATHER_FREEZE,
  D_PRIM_GATHER_TO_OPEN
};

enum Mode {
  MODE_NEUTRAL = 0,
  MODE_A,
  MODE_B_LEFT,
  MODE_B_RIGHT,
  MODE_C_LEFT_DOMINANT,   // invite RIGHT
  MODE_C_RIGHT_DOMINANT,  // invite LEFT
  MODE_D
};

// ---------------------------------------------------------------------------
// Layer 4: current baseline recipe
// From this point on, M1 / M2 should mainly change these recipe choices and
// combinations, while Layers 1-3 remain fixed.
// ---------------------------------------------------------------------------

static const int RECIPE_A_AMP_DEG = DEG_U(40);
static const unsigned long RECIPE_A_PERIOD_MS = TIME_AMBIENT_MS;

static const int RECIPE_B_NEAR_OUT_DEG = DEG_U(45);
static const int RECIPE_B_FAR_IN_DEG = DEG_U(60);
static const int RECIPE_B_ANTICIPATION_DEG = DEG_U(6);
static const unsigned long RECIPE_B_ANTICIPATION_MS = TIME_U(8);
static const unsigned long RECIPE_B_FRONT_MOVE_MS = TIME_U(56);
static const int RECIPE_B_REAR_ECHO_DEG = DEG_U(30);
static const unsigned long RECIPE_B_REAR_MOVE_MS = TIME_U(36);
static const int RECIPE_B_REAR_TARGET_PULSE_DEG = DEG_U(5);
static const int RECIPE_B_REAR_SUPPORT_PULSE_DEG = DEG_U(2);
static const unsigned long RECIPE_B_REAR_PULSE_PERIOD_MS = TIME_U(24);
static const int RECIPE_B_REAR_PULSE_REPEAT = COUNT_DOUBLE;
static const unsigned long RECIPE_B_REAR_PULSE_GAP_MS = TIME_U(12);
static const WaveShape RECIPE_B_REAR_PULSE_WAVE = WAVE_SINE_SIGNED;

// M1 C: anticipation -> smooth redirect -> local rear-side pulse -> return
static const int RECIPE_C_PREP_DEG = DEG_U(6);
static const int RECIPE_C_PREP_NEAR_DEG = DEG_U(45);
static const int RECIPE_C_PREP_FAR_DEG = DEG_U(30);
static const int RECIPE_C_FRONT_NEAR_DEG = RECIPE_B_NEAR_OUT_DEG;
static const int RECIPE_C_FRONT_FAR_DEG = RECIPE_B_FAR_IN_DEG;
static const int RECIPE_C_REAR_HIT_DEG = DEG_U(22);
static const unsigned long RECIPE_C_PREP_MS = TIME_U(10);
static const unsigned long RECIPE_C_REDIRECT_MS = TIME_U(28);
static const int RECIPE_C_REAR_PULSE_DEG = DEG_U(8);
static const unsigned long RECIPE_C_REAR_PULSE_PERIOD_MS = TIME_U(10);
static const int RECIPE_C_REAR_PULSE_REPEAT = COUNT_DOUBLE;
static const unsigned long RECIPE_C_RETURN_MS = TIME_U(20);
static const int RECIPE_C_REPEAT = COUNT_DOUBLE;
static const bool RECIPE_C_RETURN_TO_ANCHOR = true;

static const int RECIPE_D_FRONT_ANTICIPATION_DEG = AMP_FULL_DEG;
static const int RECIPE_D_FRONT_RESET_DEG = AMP_FULL_DEG;
static const int RECIPE_D_REAR_ECHO_DEG = AMP_FULL_DEG;
static const unsigned long RECIPE_D_FRONT_ANTICIPATION_MS = TIME_U(10);
static const unsigned long RECIPE_D_FRONT_RESET_MS = TIME_U(20);
static const unsigned long RECIPE_D_FRONT_HOLD_MS = TIME_U(6);
static const unsigned long RECIPE_D_REAR_ECHO_MS = TIME_U(16);
static const unsigned long RECIPE_D_RELEASE_MS = TIME_U(12);
static const int RECIPE_D_REPEAT = COUNT_TRIPLE;
static const bool RECIPE_D_RETURN_TO_ANCHOR = true;

Servo servos[N_SERVOS];
String inputLine;
int currentAngles[N_SERVOS] = {0, 0, 0, 0};
int bStartAngles[N_SERVOS] = {0, 0, 0, 0};
int cStartAngles[N_SERVOS] = {0, 0, 0, 0};
int dStartAngles[N_SERVOS] = {0, 0, 0, 0};

Mode mode = MODE_A;
Mode anchorMode = MODE_A;
unsigned long modeStartMs = 0;
unsigned long lastTickMs = 0;

static const unsigned long AUDIO_COMMAND_GAP_MS = 180;
static const unsigned long AUDIO_STOP_SETTLE_MS = 120;
static const unsigned long AUDIO_RESET_SETTLE_MS = 1200;
static const unsigned long AUDIO_RECOVERY_COOLDOWN_MS = 1500;
static const unsigned long AUDIO_INTERRUPT_WINDOW_MS = 1500;
static const uint8_t AUDIO_INTERRUPT_RESET_THRESHOLD = 3;

uint16_t pendingTrack = 0;
uint16_t currentTrack = 0;
bool audioTrackActive = false;
bool audioPlayPending = false;
bool audioStopPending = false;
bool audioRecoveryPending = false;
unsigned long nextAudioActionMs = 0;
unsigned long lastAudioCommandMs = 0;
unsigned long lastAudioRecoveryMs = 0;
unsigned long audioInterruptWindowStartMs = 0;
uint8_t audioInterruptCount = 0;

void clearDfPlayerSerialBuffer() {
  while (mp3Serial.available() > 0) {
    mp3Serial.read();
  }
}

void resetAudioInterruptWindow() {
  audioInterruptWindowStartMs = 0;
  audioInterruptCount = 0;
}

bool shouldForceRecoveryOnInterrupt() {
  unsigned long now = millis();

  if (audioInterruptWindowStartMs == 0 || (now - audioInterruptWindowStartMs) > AUDIO_INTERRUPT_WINDOW_MS) {
    audioInterruptWindowStartMs = now;
    audioInterruptCount = 1;
  } else if (audioInterruptCount < 255) {
    audioInterruptCount++;
  }

  return audioInterruptCount >= AUDIO_INTERRUPT_RESET_THRESHOLD;
}

void scheduleDfPlayerRecovery(const __FlashStringHelper *reason) {
  unsigned long now = millis();
  if (audioRecoveryPending) return;
  if ((now - lastAudioRecoveryMs) < AUDIO_RECOVERY_COOLDOWN_MS) return;

  Serial.print(F("DFPlayer recovery scheduled: "));
  Serial.println(reason);

  audioRecoveryPending = true;
  audioStopPending = false;
  audioTrackActive = false;
  currentTrack = 0;
  nextAudioActionMs = now + AUDIO_STOP_SETTLE_MS;
}

void initDfPlayer() {
  mp3Serial.listen();
  mp3Serial.begin(9600);
  delay(1000);

  if (!dfPlayer.begin(mp3Serial)) {
    dfPlayerReady = false;
    Serial.println(F("DFPlayer init failed. Check D11<-TX, D10->RX, VCC/GND, SD card."));
    return;
  }

  dfPlayerReady = true;
  dfPlayer.setTimeOut(250);
  dfPlayer.outputDevice(DFPLAYER_DEVICE_SD);
  dfPlayer.volume(DFPLAYER_VOLUME);
  clearDfPlayerSerialBuffer();
  Serial.println(F("DFPlayer ready."));
}

void playTrack(uint16_t trackNumber) {
  if (!dfPlayerReady) {
    Serial.println(F("Skip audio: DFPlayer not ready."));
    return;
  }

  mp3Serial.listen();
  Serial.print(F("Playing /mp3/"));
  if (trackNumber < 10) {
    Serial.print(F("000"));
  } else if (trackNumber < 100) {
    Serial.print(F("00"));
  } else if (trackNumber < 1000) {
    Serial.print(F("0"));
  }
  Serial.print(trackNumber);
  Serial.println(F(".mp3"));
  dfPlayer.playMp3Folder(trackNumber);
  lastAudioCommandMs = millis();
  currentTrack = trackNumber;
  audioTrackActive = true;
  resetAudioInterruptWindow();
}

void queueTrack(uint16_t trackNumber) {
  if (!dfPlayerReady) {
    Serial.println(F("Skip audio: DFPlayer not ready."));
    return;
  }

  unsigned long now = millis();

  if (audioTrackActive && currentTrack == trackNumber) {
    return;
  }

  pendingTrack = trackNumber;
  audioPlayPending = true;

  unsigned long earliestPlayMs = lastAudioCommandMs + AUDIO_COMMAND_GAP_MS;
  nextAudioActionMs = (now > earliestPlayMs) ? now : earliestPlayMs;

  if (audioTrackActive || currentTrack != 0) {
    if (shouldForceRecoveryOnInterrupt()) {
      scheduleDfPlayerRecovery(F("rapid retrigger"));
      return;
    }

    audioStopPending = true;
    return;
  }

  audioStopPending = false;
}

void recoverDfPlayer() {
  if (!dfPlayerReady) return;

  Serial.println(F("Recovering DFPlayer..."));
  mp3Serial.listen();
  clearDfPlayerSerialBuffer();
  dfPlayer.stop();
  delay(AUDIO_STOP_SETTLE_MS);
  clearDfPlayerSerialBuffer();
  dfPlayer.reset();
  delay(AUDIO_RESET_SETTLE_MS);
  clearDfPlayerSerialBuffer();
  dfPlayer.outputDevice(DFPLAYER_DEVICE_SD);
  dfPlayer.volume(DFPLAYER_VOLUME);
  clearDfPlayerSerialBuffer();

  lastAudioRecoveryMs = millis();
  lastAudioCommandMs = lastAudioRecoveryMs;
  audioRecoveryPending = false;
  audioTrackActive = false;
  currentTrack = 0;
  audioStopPending = false;
  resetAudioInterruptWindow();

  if (pendingTrack != 0) {
    audioPlayPending = true;
    nextAudioActionMs = lastAudioCommandMs + AUDIO_COMMAND_GAP_MS;
  }
}

void serviceDfPlayer() {
  if (!dfPlayerReady) return;

  mp3Serial.listen();
  while (dfPlayer.available()) {
    uint8_t type = dfPlayer.readType();
    int value = dfPlayer.read();

    if (type == DFPlayerPlayFinished) {
      audioTrackActive = false;
      currentTrack = 0;
      resetAudioInterruptWindow();
      continue;
    }

    if (type == DFPlayerError) {
      Serial.print(F("DFPlayer error: "));
      Serial.println(value);
      scheduleDfPlayerRecovery(F("module error"));
    }
  }

  unsigned long now = millis();

  if (audioRecoveryPending && now >= nextAudioActionMs) {
    recoverDfPlayer();
    return;
  }

  if (!audioPlayPending || now < nextAudioActionMs) {
    return;
  }

  if (audioStopPending) {
    Serial.println(F("Stopping current track before replay."));
    mp3Serial.listen();
    dfPlayer.stop();
    clearDfPlayerSerialBuffer();
    audioStopPending = false;
    audioTrackActive = false;
    currentTrack = 0;
    lastAudioCommandMs = now;
    nextAudioActionMs = now + AUDIO_STOP_SETTLE_MS;
    return;
  }

  uint16_t trackToPlay = pendingTrack;
  pendingTrack = 0;
  audioPlayPending = false;
  playTrack(trackToPlay);
}

void playTrackForCommand(const String &cmd) {
  if (cmd == "BL" || cmd == "BR") {
    queueTrack(TRACK_BL_BR);
    return;
  }

  if (cmd == "CL" || cmd == "CR") {
    queueTrack(TRACK_CL_CR);
    return;
  }

  if (cmd == "D") {
    queueTrack(TRACK_D);
  }
}

bool isBaseMode(Mode m) {
  return (m == MODE_A || m == MODE_B_LEFT || m == MODE_B_RIGHT);
}

bool isLeftSideServo(uint8_t idx) {
  return OUT_SIGN[idx] < 0;
}

uint8_t sideSlot(SideTarget side) {
  return (side == SIDE_LEFT) ? 0 : 1;
}

int applyRatioBp(int value, int ratioBp) {
  return (int)(((long)value * (long)ratioBp) / (long)FULL_RATIO_BP);
}

float sampleWaveSigned(WaveShape wave, unsigned long t_ms, unsigned long period_ms) {
  const float PI2 = 6.28318530718f;
  float phase = (float)(t_ms % period_ms) / (float)period_ms;
  if (wave == WAVE_SINE_SIGNED) {
    return sinf(PI2 * phase);
  }
  return cosf(PI2 * phase);
}

float sampleWaveBlend01(WaveShape wave, unsigned long t_ms, unsigned long period_ms) {
  float signedWave = sampleWaveSigned(wave, t_ms, period_ms);
  return (signedWave + 1.0f) * 0.5f;
}

int clampAngle(int a) {
  if (a < ANGLE_MIN) return ANGLE_MIN;
  if (a > ANGLE_MAX) return ANGLE_MAX;
  return a;
}

int angleWithDir(uint8_t idx, int neutral, int logicalDelta) {
  int a = neutral + dirFlip[idx] * logicalDelta;
  return clampAngle(a);
}

int logicalDeltaForSpread(uint8_t idx, int magnitudeDeg, SpreadTarget spread) {
  if (spread == SPREAD_CENTER) return 0;
  int sign = (spread == SPREAD_OPEN) ? OUT_SIGN[idx] : -OUT_SIGN[idx];
  return sign * magnitudeDeg;
}

int logicalDeltaForSide(uint8_t idx, int magnitudeDeg, SideTarget side) {
  if (side == SIDE_CENTER) return 0;

  bool servoLivesOnLeft = isLeftSideServo(idx);
  bool targetIsLeft = (side == SIDE_LEFT);
  SpreadTarget spread = (servoLivesOnLeft == targetIsLeft) ? SPREAD_OPEN : SPREAD_GATHER;

  return logicalDeltaForSpread(idx, magnitudeDeg, spread);
}

int targetAngleForSpread(uint8_t idx, int magnitudeDeg, SpreadTarget spread) {
  return angleWithDir(idx, NEUTRAL[idx], logicalDeltaForSpread(idx, magnitudeDeg, spread));
}

int targetAngleForSide(uint8_t idx, int magnitudeDeg, SideTarget side) {
  return angleWithDir(idx, NEUTRAL[idx], logicalDeltaForSide(idx, magnitudeDeg, side));
}

void writeServo(uint8_t idx, int angle) {
  int a = clampAngle(angle);
  servos[idx].write(a);
  currentAngles[idx] = a;
}

int lerpAngle(int a0, int a1, unsigned long elapsed, unsigned long dur) {
  if (dur == 0) return a1;
  if (elapsed >= dur) return a1;
  float k = (float)elapsed / (float)dur;
  return (int)((1.0f - k) * a0 + k * a1);
}

int easeLerpAngle(int a0, int a1, unsigned long elapsed, unsigned long dur) {
  if (dur == 0) return a1;
  if (elapsed >= dur) return a1;
  float k = (float)elapsed / (float)dur;
  float eased = k * k * (3.0f - 2.0f * k);
  return (int)((1.0f - eased) * a0 + eased * a1);
}

void writeBlend2(uint8_t idxA, int fromA, int toA,
                 uint8_t idxB, int fromB, int toB,
                 unsigned long elapsed, unsigned long dur) {
  writeServo(idxA, lerpAngle(fromA, toA, elapsed, dur));
  writeServo(idxB, lerpAngle(fromB, toB, elapsed, dur));
}

void writeBlend3(uint8_t idxA, int fromA, int toA,
                 uint8_t idxB, int fromB, int toB,
                 uint8_t idxC, int fromC, int toC,
                 unsigned long elapsed, unsigned long dur) {
  writeServo(idxA, lerpAngle(fromA, toA, elapsed, dur));
  writeServo(idxB, lerpAngle(fromB, toB, elapsed, dur));
  writeServo(idxC, lerpAngle(fromC, toC, elapsed, dur));
}

void holdAngles4(const int angles[N_SERVOS]) {
  for (uint8_t i = 0; i < N_SERVOS; i++) writeServo(i, angles[i]);
}

void blendAngles4(const int fromAngles[N_SERVOS], const int toAngles[N_SERVOS], unsigned long elapsed, unsigned long dur) {
  for (uint8_t i = 0; i < N_SERVOS; i++) {
    writeServo(i, lerpAngle(fromAngles[i], toAngles[i], elapsed, dur));
  }
}

void easeBlendAngles4(const int fromAngles[N_SERVOS], const int toAngles[N_SERVOS], unsigned long elapsed, unsigned long dur) {
  for (uint8_t i = 0; i < N_SERVOS; i++) {
    writeServo(i, easeLerpAngle(fromAngles[i], toAngles[i], elapsed, dur));
  }
}

void blendAngles4Sequential(const int fromAngles[N_SERVOS],
                            const int toAngles[N_SERVOS],
                            const uint8_t order[N_SERVOS],
                            unsigned long elapsed,
                            unsigned long moveMs,
                            unsigned long staggerMs) {
  for (uint8_t slot = 0; slot < N_SERVOS; slot++) {
    uint8_t idx = order[slot];
    unsigned long startMs = (unsigned long)slot * staggerMs;

    if (elapsed <= startMs) {
      writeServo(idx, fromAngles[idx]);
      continue;
    }

    unsigned long moveElapsed = elapsed - startMs;
    if (moveElapsed >= moveMs) {
      writeServo(idx, toAngles[idx]);
      continue;
    }

    writeServo(idx, lerpAngle(fromAngles[idx], toAngles[idx], moveElapsed, moveMs));
  }
}

void blendAngles4SequentialVariable(const int fromAngles[N_SERVOS],
                                    const int toAngles[N_SERVOS],
                                    const uint8_t order[N_SERVOS],
                                    const unsigned long moveMsBySlot[N_SERVOS],
                                    unsigned long elapsed,
                                    unsigned long staggerMs) {
  for (uint8_t slot = 0; slot < N_SERVOS; slot++) {
    uint8_t idx = order[slot];
    unsigned long startMs = (unsigned long)slot * staggerMs;
    unsigned long moveMs = moveMsBySlot[slot];

    if (elapsed <= startMs) {
      writeServo(idx, fromAngles[idx]);
      continue;
    }

    unsigned long moveElapsed = elapsed - startMs;
    if (moveElapsed >= moveMs) {
      writeServo(idx, toAngles[idx]);
      continue;
    }

    writeServo(idx, lerpAngle(fromAngles[idx], toAngles[idx], moveElapsed, moveMs));
  }
}

void fillSidePose(SideTarget side, int magnitudeDeg, int outAngles[N_SERVOS]) {
  for (uint8_t i = 0; i < N_SERVOS; i++) {
    outAngles[i] = targetAngleForSide(i, magnitudeDeg, side);
  }
}

int targetAngleForSignedSide(uint8_t idx, int signedDeg) {
  if (signedDeg > 0) return targetAngleForSide(idx, signedDeg, SIDE_RIGHT);
  if (signedDeg < 0) return targetAngleForSide(idx, -signedDeg, SIDE_LEFT);
  return angleWithDir(idx, NEUTRAL[idx], 0);
}

void fillNeutralPose(int outAngles[N_SERVOS]) {
  for (uint8_t i = 0; i < N_SERVOS; i++) {
    outAngles[i] = angleWithDir(i, NEUTRAL[i], 0);
  }
}

void fillCPairPose(bool frontPair, int signedDeg, int outAngles[N_SERVOS]) {
  fillNeutralPose(outAngles);
  uint8_t idxA = frontPair ? 0 : 2;
  uint8_t idxB = frontPair ? 1 : 3;
  outAngles[idxA] = targetAngleForSignedSide(idxA, signedDeg);
  outAngles[idxB] = targetAngleForSignedSide(idxB, signedDeg);
}

SideTarget oppositeSide(SideTarget side) {
  if (side == SIDE_LEFT) return SIDE_RIGHT;
  if (side == SIDE_RIGHT) return SIDE_LEFT;
  return SIDE_CENTER;
}

uint8_t nearFrontServoForSide(SideTarget side) {
  return (side == SIDE_LEFT) ? 1 : 0;
}

uint8_t farFrontServoForSide(SideTarget side) {
  return (side == SIDE_LEFT) ? 0 : 1;
}

uint8_t rearServoForSide(SideTarget side) {
  return (side == SIDE_LEFT) ? 2 : 3;
}

uint8_t oppositeRearServoForSide(SideTarget side) {
  return (side == SIDE_LEFT) ? 3 : 2;
}

void fillOriginalBFrontPose(SideTarget targetSide, int nearOutDeg, int farInDeg, int outAngles[N_SERVOS]) {
  fillNeutralPose(outAngles);
  uint8_t nearIdx = nearFrontServoForSide(targetSide);
  uint8_t farIdx = farFrontServoForSide(targetSide);
  outAngles[nearIdx] = targetAngleForSide(nearIdx, nearOutDeg, targetSide);
  // Keep the original B semantics: the far front servo goes inward while still
  // resolving toward the same attended side, not the opposite side.
  outAngles[farIdx] = targetAngleForSide(farIdx, farInDeg, targetSide);
}

void fillOriginalBAnticipationPose(SideTarget targetSide, int anticipationDeg, int outAngles[N_SERVOS]) {
  fillNeutralPose(outAngles);
  SideTarget reverseSide = oppositeSide(targetSide);
  uint8_t nearIdx = nearFrontServoForSide(targetSide);
  uint8_t farIdx = farFrontServoForSide(targetSide);
  outAngles[nearIdx] = targetAngleForSide(nearIdx, anticipationDeg, reverseSide);
  outAngles[farIdx] = targetAngleForSide(farIdx, anticipationDeg, reverseSide);
}

void overlayRearEchoPose(SideTarget targetSide, int echoDeg, int ioAngles[N_SERVOS]) {
  ioAngles[2] = targetAngleForSide(2, echoDeg, targetSide);
  ioAngles[3] = targetAngleForSide(3, echoDeg, targetSide);
}

void fillCThreeServoPose(SideTarget targetSide, int magnitudeDeg, int outAngles[N_SERVOS]) {
  fillNeutralPose(outAngles);
  outAngles[0] = targetAngleForSide(0, magnitudeDeg, targetSide);
  outAngles[1] = targetAngleForSide(1, magnitudeDeg, targetSide);
  uint8_t rearIdx = rearServoForSide(targetSide);
  outAngles[rearIdx] = targetAngleForSide(rearIdx, magnitudeDeg, targetSide);
}

void fillM1CHitPose(SideTarget targetSide, int outAngles[N_SERVOS]) {
  fillOriginalBFrontPose(targetSide, RECIPE_C_FRONT_NEAR_DEG, RECIPE_C_FRONT_FAR_DEG, outAngles);
  uint8_t rearIdx = rearServoForSide(targetSide);
  outAngles[rearIdx] = targetAngleForSide(rearIdx, RECIPE_C_REAR_HIT_DEG, targetSide);
}

void fillM1CPrepPose(SideTarget targetSide, int outAngles[N_SERVOS]) {
  fillOriginalBFrontPose(oppositeSide(targetSide), RECIPE_C_PREP_NEAR_DEG, RECIPE_C_PREP_FAR_DEG, outAngles);
  uint8_t rearIdx = rearServoForSide(targetSide);
  outAngles[rearIdx] = targetAngleForSide(rearIdx, RECIPE_C_PREP_DEG, oppositeSide(targetSide));
}

void fillM1DFrontResetPose(int outAngles[N_SERVOS]) {
  fillNeutralPose(outAngles);
  outAngles[0] = targetAngleForSpread(0, RECIPE_D_FRONT_RESET_DEG, SPREAD_GATHER);
  outAngles[1] = targetAngleForSpread(1, RECIPE_D_FRONT_RESET_DEG, SPREAD_GATHER);
}

void fillM1DFrontAnticipationPose(int outAngles[N_SERVOS]) {
  fillNeutralPose(outAngles);
  outAngles[0] = targetAngleForSpread(0, RECIPE_D_FRONT_ANTICIPATION_DEG, SPREAD_OPEN);
  outAngles[1] = targetAngleForSpread(1, RECIPE_D_FRONT_ANTICIPATION_DEG, SPREAD_OPEN);
}

void fillM1DRearEchoPose(int outAngles[N_SERVOS]) {
  fillM1DFrontResetPose(outAngles);
  outAngles[2] = targetAngleForSpread(2, RECIPE_D_REAR_ECHO_DEG, SPREAD_GATHER);
  outAngles[3] = targetAngleForSpread(3, RECIPE_D_REAR_ECHO_DEG, SPREAD_GATHER);
}

int heartDelta(uint8_t idx, float blend) {
  int outExtreme = (OUT_SIGN[idx] > 0) ? ANGLE_MAX : ANGLE_MIN;
  int inExtreme  = (OUT_SIGN[idx] > 0) ? ANGLE_MIN : ANGLE_MAX;
  int outMag = min(RECIPE_A_AMP_DEG, abs(outExtreme - NEUTRAL[idx]));
  int inMag  = min(RECIPE_A_AMP_DEG, abs(inExtreme - NEUTRAL[idx]));
  int outDelta = logicalDeltaForSpread(idx, outMag, SPREAD_OPEN);
  int inDelta  = logicalDeltaForSpread(idx, inMag, SPREAD_GATHER);

  if (idx <= 1) {
    return (int)((1.0f - blend) * outDelta + blend * inDelta);
  }
  return (int)((1.0f - blend) * inDelta + blend * outDelta);
}

// ---------- A ----------
void tickAmbient(unsigned long t) {
  const float PI2 = 6.28318530718f;
  float phase = cosf(PI2 * (float)(t % RECIPE_A_PERIOD_MS) / (float)RECIPE_A_PERIOD_MS);
  float blend = (phase + 1.0f) * 0.5f;

  for (uint8_t i = 0; i < N_SERVOS; i++) {
    writeServo(i, angleWithDir(i, NEUTRAL[i], heartDelta(i, blend)));
  }
}

// ---------- B ----------
void tickAttending(unsigned long t, SideTarget targetSide) {
  int frontTargetAngles[N_SERVOS];
  int anticipationAngles[N_SERVOS];
  int alignedAngles[N_SERVOS];
  fillOriginalBFrontPose(targetSide, RECIPE_B_NEAR_OUT_DEG, RECIPE_B_FAR_IN_DEG, frontTargetAngles);
  fillOriginalBAnticipationPose(targetSide, RECIPE_B_ANTICIPATION_DEG, anticipationAngles);
  for (uint8_t i = 0; i < N_SERVOS; i++) alignedAngles[i] = frontTargetAngles[i];
  overlayRearEchoPose(targetSide, RECIPE_B_REAR_ECHO_DEG, alignedAngles);

  unsigned long frontStartMs = RECIPE_B_ANTICIPATION_MS;
  unsigned long rearStartMs = frontStartMs + RECIPE_B_FRONT_MOVE_MS;
  unsigned long entryDoneMs = rearStartMs + RECIPE_B_REAR_MOVE_MS;

  if (t < RECIPE_B_ANTICIPATION_MS) {
    easeBlendAngles4(bStartAngles, anticipationAngles, t, RECIPE_B_ANTICIPATION_MS);
    return;
  }

  if (t < rearStartMs) {
    unsigned long phaseT = t - frontStartMs;
    easeBlendAngles4(anticipationAngles, frontTargetAngles, phaseT, RECIPE_B_FRONT_MOVE_MS);
    return;
  }

  if (t < entryDoneMs) {
    unsigned long phaseT = t - rearStartMs;
    easeBlendAngles4(frontTargetAngles, alignedAngles, phaseT, RECIPE_B_REAR_MOVE_MS);
    return;
  }

  int pulsingAngles[N_SERVOS];
  for (uint8_t i = 0; i < N_SERVOS; i++) pulsingAngles[i] = alignedAngles[i];

  unsigned long pulseWindowMs = (unsigned long)RECIPE_B_REAR_PULSE_REPEAT * RECIPE_B_REAR_PULSE_PERIOD_MS;
  unsigned long cycleMs = pulseWindowMs + RECIPE_B_REAR_PULSE_GAP_MS;
  unsigned long pulseElapsed = (cycleMs == 0) ? 0 : ((t - entryDoneMs) % cycleMs);
  if (pulseElapsed < pulseWindowMs && RECIPE_B_REAR_PULSE_PERIOD_MS > 0) {
    float wave = sampleWaveSigned(RECIPE_B_REAR_PULSE_WAVE, pulseElapsed, RECIPE_B_REAR_PULSE_PERIOD_MS);
    uint8_t rearLead = rearServoForSide(targetSide);
    uint8_t rearSupport = oppositeRearServoForSide(targetSide);
    pulsingAngles[rearLead] = clampAngle(alignedAngles[rearLead] + (int)(RECIPE_B_REAR_TARGET_PULSE_DEG * wave));
    pulsingAngles[rearSupport] = clampAngle(alignedAngles[rearSupport] + (int)(RECIPE_B_REAR_SUPPORT_PULSE_DEG * wave));
  }

  holdAngles4(pulsingAngles);
}

// ---------- C ----------
unsigned long cTotalMs() {
  unsigned long pulseMs = (unsigned long)RECIPE_C_REAR_PULSE_REPEAT * RECIPE_C_REAR_PULSE_PERIOD_MS;
  return (RECIPE_C_PREP_MS + RECIPE_C_REDIRECT_MS + pulseMs + RECIPE_C_RETURN_MS) * (unsigned long)RECIPE_C_REPEAT;
}

void tickOneShotC(unsigned long elapsed, SideTarget targetSide) {
  int centerAngles[N_SERVOS];
  fillNeutralPose(centerAngles);
  int prepAngles[N_SERVOS];
  int hitAngles[N_SERVOS];
  fillM1CPrepPose(targetSide, prepAngles);
  fillM1CHitPose(targetSide, hitAngles);

  unsigned long pulseMs = (unsigned long)RECIPE_C_REAR_PULSE_REPEAT * RECIPE_C_REAR_PULSE_PERIOD_MS;
  unsigned long comboMs = RECIPE_C_PREP_MS + RECIPE_C_REDIRECT_MS + pulseMs + RECIPE_C_RETURN_MS;
  if (comboMs == 0) {
    holdAngles4(centerAngles);
    return;
  }

  unsigned long totalMs = comboMs * (unsigned long)RECIPE_C_REPEAT;
  if (elapsed >= totalMs) {
    holdAngles4(centerAngles);
    return;
  }

  unsigned long repeatIdx = elapsed / comboMs;
  unsigned long inCombo = elapsed % comboMs;

  const int *roundStart = (repeatIdx == 0) ? cStartAngles : centerAngles;
  if (inCombo < RECIPE_C_PREP_MS) {
    easeBlendAngles4(roundStart, prepAngles, inCombo, RECIPE_C_PREP_MS);
    return;
  }

  inCombo -= RECIPE_C_PREP_MS;
  if (inCombo < RECIPE_C_REDIRECT_MS) {
    easeBlendAngles4(prepAngles, hitAngles, inCombo, RECIPE_C_REDIRECT_MS);
    return;
  }

  inCombo -= RECIPE_C_REDIRECT_MS;
  if (inCombo < pulseMs) {
    int pulseAngles[N_SERVOS];
    for (uint8_t i = 0; i < N_SERVOS; i++) pulseAngles[i] = hitAngles[i];
    uint8_t rearIdx = rearServoForSide(targetSide);
    float wave = sampleWaveSigned(WAVE_SINE_SIGNED, inCombo, RECIPE_C_REAR_PULSE_PERIOD_MS);
    pulseAngles[rearIdx] = clampAngle(hitAngles[rearIdx] + (int)(RECIPE_C_REAR_PULSE_DEG * wave));
    holdAngles4(pulseAngles);
    return;
  }

  inCombo -= pulseMs;
  easeBlendAngles4(hitAngles, centerAngles, inCombo, RECIPE_C_RETURN_MS);
}

// ---------- D ----------
void fillNeutralFromStartAngles(int outAngles[N_SERVOS]) {
  for (uint8_t i = 0; i < N_SERVOS; i++) {
    outAngles[i] = angleWithDir(i, NEUTRAL[i], 0);
  }
}

void tickOneShotD(unsigned long elapsed) {
  if (RECIPE_D_REPEAT <= 0) {
    holdAngles4(dStartAngles);
    return;
  }

  unsigned long roundDur = RECIPE_D_FRONT_ANTICIPATION_MS + RECIPE_D_FRONT_RESET_MS + RECIPE_D_FRONT_HOLD_MS + RECIPE_D_REAR_ECHO_MS + RECIPE_D_RELEASE_MS;
  unsigned long totalMs = roundDur * (unsigned long)RECIPE_D_REPEAT;
  if (elapsed >= totalMs) {
    int centerAngles[N_SERVOS];
    fillNeutralFromStartAngles(centerAngles);
    holdAngles4(centerAngles);
    return;
  }

  unsigned long inRound = elapsed % roundDur;
  unsigned long roundIdx = elapsed / roundDur;
  int centerAngles[N_SERVOS];
  int frontAnticipationAngles[N_SERVOS];
  int frontResetAngles[N_SERVOS];
  int rearEchoAngles[N_SERVOS];
  fillNeutralFromStartAngles(centerAngles);
  fillM1DFrontAnticipationPose(frontAnticipationAngles);
  fillM1DFrontResetPose(frontResetAngles);
  fillM1DRearEchoPose(rearEchoAngles);

  const int *roundStart = (roundIdx == 0) ? dStartAngles : centerAngles;
  if (inRound < RECIPE_D_FRONT_ANTICIPATION_MS) {
    easeBlendAngles4(roundStart, frontAnticipationAngles, inRound, RECIPE_D_FRONT_ANTICIPATION_MS);
    return;
  }

  inRound -= RECIPE_D_FRONT_ANTICIPATION_MS;
  if (inRound < RECIPE_D_FRONT_RESET_MS) {
    easeBlendAngles4(frontAnticipationAngles, frontResetAngles, inRound, RECIPE_D_FRONT_RESET_MS);
    return;
  }

  inRound -= RECIPE_D_FRONT_RESET_MS;
  if (inRound < RECIPE_D_FRONT_HOLD_MS) {
    holdAngles4(frontResetAngles);
    return;
  }

  inRound -= RECIPE_D_FRONT_HOLD_MS;
  if (inRound < RECIPE_D_REAR_ECHO_MS) {
    easeBlendAngles4(frontResetAngles, rearEchoAngles, inRound, RECIPE_D_REAR_ECHO_MS);
    return;
  }

  inRound -= RECIPE_D_REAR_ECHO_MS;
  easeBlendAngles4(rearEchoAngles, centerAngles, inRound, RECIPE_D_RELEASE_MS);
}

unsigned long dTotalMs() {
  if (RECIPE_D_REPEAT <= 0) return 0;
  return (RECIPE_D_FRONT_ANTICIPATION_MS + RECIPE_D_FRONT_RESET_MS + RECIPE_D_FRONT_HOLD_MS + RECIPE_D_REAR_ECHO_MS + RECIPE_D_RELEASE_MS) * (unsigned long)RECIPE_D_REPEAT;
}

// ---------- Serial ----------
void printHelp() {
  Serial.println(F("\nCommands: A, BL, BR, CL, CR, D, N, TI i, TO i, HELP, CAL i s"));
  Serial.println(F("Example: CAL 2 -1  (flip servo2 direction)"));
  Serial.println(F("Audio map: BL/BR->0004, CL/CR->0005, D->0006, A->no audio"));
}

void setMode(Mode m) {
  mode = m;
  modeStartMs = millis();

  if (isBaseMode(m)) {
    anchorMode = m;
  }

  if (mode == MODE_NEUTRAL) {
    for (uint8_t i = 0; i < N_SERVOS; i++) writeServo(i, angleWithDir(i, NEUTRAL[i], 0));
  }
  if (mode == MODE_B_LEFT || mode == MODE_B_RIGHT) {
    for (uint8_t i = 0; i < N_SERVOS; i++) bStartAngles[i] = currentAngles[i];
  }
  if (mode == MODE_C_LEFT_DOMINANT || mode == MODE_C_RIGHT_DOMINANT) {
    for (uint8_t i = 0; i < N_SERVOS; i++) cStartAngles[i] = currentAngles[i];
  }
  if (mode == MODE_D) {
    for (uint8_t i = 0; i < N_SERVOS; i++) dStartAngles[i] = currentAngles[i];
  }
}

void testSingle(uint8_t idx, bool sideward) {
  setMode(MODE_NEUTRAL);
  for (uint8_t i = 0; i < N_SERVOS; i++) {
    writeServo(i, angleWithDir(i, NEUTRAL[i], 0));
  }

  int delta = logicalDeltaForSpread(idx, AMP_FULL_DEG, sideward ? SPREAD_OPEN : SPREAD_GATHER);
  writeServo(idx, angleWithDir(idx, NEUTRAL[idx], delta));
}

bool parseCommand(String s) {
  s.trim();
  s.toUpperCase();
  if (s.length() == 0) return false;

  if (s == "HELP" || s == "?") { printHelp(); return true; }
  if (s == "A")  { setMode(MODE_A); return true; }
  if (s == "BL") { setMode(MODE_B_LEFT); playTrackForCommand(s); return true; }
  if (s == "BR") { setMode(MODE_B_RIGHT); playTrackForCommand(s); return true; }
  if (s == "CL") { setMode(MODE_C_LEFT_DOMINANT); playTrackForCommand(s); return true; }
  if (s == "CR") { setMode(MODE_C_RIGHT_DOMINANT); playTrackForCommand(s); return true; }
  if (s == "D")  { setMode(MODE_D); playTrackForCommand(s); return true; }
  if (s == "N")  { setMode(MODE_NEUTRAL); return true; }

  if (s.startsWith("TI")) {
    int i = s.substring(2).toInt();
    if (i >= 1 && i <= 4) {
      testSingle((uint8_t)(i - 1), false);
      return true;
    }
    Serial.println(F("Usage: TI <1..4>"));
    return false;
  }

  if (s.startsWith("TO")) {
    int i = s.substring(2).toInt();
    if (i >= 1 && i <= 4) {
      testSingle((uint8_t)(i - 1), true);
      return true;
    }
    Serial.println(F("Usage: TO <1..4>"));
    return false;
  }

  if (s.startsWith("CAL")) {
    int i = -1;
    int sf = 0;
    int p1 = s.indexOf(' ');
    int p2 = s.indexOf(' ', p1 + 1);
    if (p1 > 0 && p2 > p1) {
      i = s.substring(p1 + 1, p2).toInt();
      sf = s.substring(p2 + 1).toInt();
    }
    if (i >= 1 && i <= 4 && (sf == 1 || sf == -1)) {
      dirFlip[i - 1] = sf;
      return true;
    }
    Serial.println(F("Usage: CAL <1..4> <1|-1>"));
    return false;
  }

  Serial.println(F("Unknown. Type HELP."));
  return false;
}

void setup() {
  Serial.begin(115200);
  delay(200);
  printHelp();
  randomSeed(((unsigned long)analogRead(A0) << 16) ^ micros());
  initDfPlayer();

  for (uint8_t i = 0; i < N_SERVOS; i++) servos[i].attach(SERVO_PINS[i]);

  for (uint8_t i = 0; i < N_SERVOS; i++) writeServo(i, angleWithDir(i, NEUTRAL[i], 0));
  setMode(MODE_A);
}

void loop() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (inputLine.length() > 0) {
        String cmd = inputLine;
        inputLine = "";
        Serial.print(F("Received: "));
        Serial.println(cmd);
        if (parseCommand(cmd)) {
          Serial.print(F("Done: "));
          Serial.println(cmd);
        }
      }
    } else {
      inputLine += c;
    }
  }

  serviceDfPlayer();

  unsigned long now = millis();
  if (now - lastTickMs < TIME_TICK_MS) return;
  lastTickMs = now;

  unsigned long t = now - modeStartMs;

  switch (mode) {
    case MODE_NEUTRAL:
      break;

    case MODE_A:
      tickAmbient(t);
      break;

    case MODE_B_LEFT:
      tickAttending(t, SIDE_LEFT);
      break;

    case MODE_B_RIGHT:
      tickAttending(t, SIDE_RIGHT);
      break;

    case MODE_C_LEFT_DOMINANT:
      tickOneShotC(t, SIDE_LEFT);
      if (t > cTotalMs()) setMode(RECIPE_C_RETURN_TO_ANCHOR ? anchorMode : MODE_A);
      break;

    case MODE_C_RIGHT_DOMINANT:
      tickOneShotC(t, SIDE_RIGHT);
      if (t > cTotalMs()) setMode(RECIPE_C_RETURN_TO_ANCHOR ? anchorMode : MODE_A);
      break;

    case MODE_D:
      tickOneShotD(t);
      if (t > dTotalMs()) setMode(RECIPE_D_RETURN_TO_ANCHOR ? anchorMode : MODE_A);
      break;
  }
}
