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

// ---------------------------------------------------------------------------
// Hardware mapping / calibration
// ---------------------------------------------------------------------------

static const uint8_t N_SERVOS = 4;
static const uint8_t SERVO_PINS[N_SERVOS] = {3, 5, 6, 9};   // servo1..4 -> D3/D5/D6/D9
static const int NEUTRAL[N_SERVOS] = {90, 90, 90, 90};      // per-servo neutral center
static const int ANGLE_MIN = 0;
static const int ANGLE_MAX = 180;

// Keep the verified left/right abstraction from the existing sketch.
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

static const int RECIPE_A_SWEEP_SIDE_DEG = AMP_LARGE_DEG;
static const unsigned long RECIPE_A_MOVE_MS = TIME_GLIDE_MS;
static const unsigned long RECIPE_A_STAGGER_MS = TIME_MEDIUM_MS;
static const uint8_t RECIPE_A_SERVO_ORDER[N_SERVOS] = {0, 1, 2, 3};
static const SideTarget RECIPE_A_STAGE_TARGETS[4] = {
  SIDE_RIGHT,
  SIDE_CENTER,
  SIDE_LEFT,
  SIDE_CENTER
};

static const int RECIPE_B_ALIGN_SIDE_DEG = AMP_LARGE_DEG;
static const unsigned long RECIPE_B_ALIGN_MOVE_MS = TIME_GLIDE_MS;

// Current C recipe keeps the previously validated front-pair target logic.
static const int RECIPE_C_NEAR_SIDE_DEG = AMP_LARGE_DEG;
static const int RECIPE_C_FAR_SIDE_DEG = AMP_XL_DEG;
static const unsigned long RECIPE_C_SWING_MS = TIME_SWEEP_MS;
static const int RECIPE_C_JITTER_AMP_DEG = AMP_SMALL_DEG;
static const unsigned long RECIPE_C_JITTER_PERIOD_MS = TIME_QUICK_MS;
static const int RECIPE_C_JITTER_CYCLES = COUNT_TRIPLE;
static const int RECIPE_C_REPEAT = COUNT_DOUBLE;
static const WaveShape RECIPE_C_JITTER_WAVE = WAVE_SINE_SIGNED;
static const bool RECIPE_C_RETURN_TO_ANCHOR = true;
static const uint8_t RECIPE_C_NEAR_SERVO_BY_SIDE[2] = {1, 0};   // left, right
static const uint8_t RECIPE_C_FAR_SERVO_BY_SIDE[2] = {0, 1};    // left, right
static const uint8_t RECIPE_C_JITTER_SERVO_BY_DOMINANT_SIDE[2] = {3, 2};
static const uint8_t RECIPE_C_NEUTRAL_SERVO_BY_DOMINANT_SIDE[2] = {2, 3};
static const uint8_t RECIPE_C_PARALLEL_SERVO_BY_DOMINANT_SIDE[2] = {0, 1};
static const CPrimitive RECIPE_C_INTRO_SEQUENCE[1] = {C_PRIM_START_TO_DOMINANT};
static const CPrimitive RECIPE_C_LOOP_SEQUENCE[3] = {
  C_PRIM_DOMINANT_TO_INVITE,
  C_PRIM_INVITE_JITTER,
  C_PRIM_INVITE_TO_DOMINANT
};

static const int RECIPE_D_OPEN_AMP_DEG = AMP_FULL_DEG;
static const int RECIPE_D_GATHER_AMP_DEG = AMP_FULL_DEG;
static const unsigned long RECIPE_D_OUT_MS = TIME_SHORT_MS;
static const unsigned long RECIPE_D_IN_MS = TIME_QUICK_MS;
static const unsigned long RECIPE_D_COOL_MS = TIME_HOLD_MS;
static const int RECIPE_D_REPEAT = COUNT_TRIPLE;
static const bool RECIPE_D_RETURN_TO_ANCHOR = true;
static const SpreadTarget RECIPE_D_STAGE_SPREADS[2] = {SPREAD_OPEN, SPREAD_GATHER};
static const DPrimitive RECIPE_D_INTRO_SEQUENCE[1] = {D_PRIM_START_TO_OPEN};
static const DPrimitive RECIPE_D_LOOP_SEQUENCE[3] = {
  D_PRIM_OPEN_TO_GATHER,
  D_PRIM_GATHER_FREEZE,
  D_PRIM_GATHER_TO_OPEN
};
static const DPrimitive RECIPE_D_TAIL_SEQUENCE[2] = {
  D_PRIM_OPEN_TO_GATHER,
  D_PRIM_GATHER_FREEZE
};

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

void fillSidePose(SideTarget side, int magnitudeDeg, int outAngles[N_SERVOS]) {
  for (uint8_t i = 0; i < N_SERVOS; i++) {
    outAngles[i] = targetAngleForSide(i, magnitudeDeg, side);
  }
}

unsigned long aStageDurationMs() {
  return RECIPE_A_MOVE_MS + ((unsigned long)(N_SERVOS - 1) * RECIPE_A_STAGGER_MS);
}

unsigned long aTotalDurationMs() {
  return aStageDurationMs() * 4UL;
}

void renderAStage(SideTarget fromSide, SideTarget toSide, unsigned long elapsed) {
  int fromAngles[N_SERVOS];
  int toAngles[N_SERVOS];
  fillSidePose(fromSide, RECIPE_A_SWEEP_SIDE_DEG, fromAngles);
  fillSidePose(toSide, RECIPE_A_SWEEP_SIDE_DEG, toAngles);

  for (uint8_t slot = 0; slot < N_SERVOS; slot++) {
    uint8_t idx = RECIPE_A_SERVO_ORDER[slot];
    unsigned long startMs = (unsigned long)slot * RECIPE_A_STAGGER_MS;

    if (elapsed <= startMs) {
      writeServo(idx, fromAngles[idx]);
      continue;
    }

    unsigned long moveElapsed = elapsed - startMs;
    if (moveElapsed >= RECIPE_A_MOVE_MS) {
      writeServo(idx, toAngles[idx]);
      continue;
    }

    writeServo(idx, lerpAngle(fromAngles[idx], toAngles[idx], moveElapsed, RECIPE_A_MOVE_MS));
  }
}

// ---------- A ----------
void tickAmbient(unsigned long t) {
  unsigned long stageDur = aStageDurationMs();
  unsigned long totalDur = aTotalDurationMs();
  if (totalDur == 0) return;

  unsigned long cycleT = t % totalDur;
  uint8_t stageIdx = (uint8_t)(cycleT / stageDur);
  unsigned long stageElapsed = cycleT % stageDur;

  SideTarget fromSide = (stageIdx == 0) ? SIDE_CENTER : RECIPE_A_STAGE_TARGETS[stageIdx - 1];
  SideTarget toSide = RECIPE_A_STAGE_TARGETS[stageIdx];
  renderAStage(fromSide, toSide, stageElapsed);
}

// ---------- B ----------
void tickAttending(unsigned long t, SideTarget targetSide) {
  int targetAngles[N_SERVOS];
  for (uint8_t i = 0; i < N_SERVOS; i++) {
    targetAngles[i] = targetAngleForSide(i, RECIPE_B_ALIGN_SIDE_DEG, targetSide);
  }

  if (t < RECIPE_B_ALIGN_MOVE_MS) {
    blendAngles4(bStartAngles, targetAngles, t, RECIPE_B_ALIGN_MOVE_MS);
    return;
  }

  holdAngles4(targetAngles);
}

// ---------- C ----------
void attendTargets(SideTarget targetSide, int &t1, int &t2) {
  uint8_t slot = sideSlot(targetSide);
  uint8_t nearIdx = RECIPE_C_NEAR_SERVO_BY_SIDE[slot];
  uint8_t farIdx = RECIPE_C_FAR_SERVO_BY_SIDE[slot];

  int targetAngles[N_SERVOS];
  for (uint8_t i = 0; i < N_SERVOS; i++) targetAngles[i] = angleWithDir(i, NEUTRAL[i], 0);

  targetAngles[nearIdx] = targetAngleForSide(nearIdx, RECIPE_C_NEAR_SIDE_DEG, targetSide);
  targetAngles[farIdx] = targetAngleForSide(farIdx, RECIPE_C_FAR_SIDE_DEG, targetSide);

  t1 = targetAngles[0];
  t2 = targetAngles[1];
}

unsigned long cPrimitiveDurationMs(CPrimitive primitive) {
  switch (primitive) {
    case C_PRIM_START_TO_DOMINANT:
    case C_PRIM_DOMINANT_TO_INVITE:
    case C_PRIM_INVITE_TO_DOMINANT:
      return RECIPE_C_SWING_MS;
    case C_PRIM_INVITE_JITTER:
      return (unsigned long)RECIPE_C_JITTER_CYCLES * RECIPE_C_JITTER_PERIOD_MS;
  }
  return 0;
}

unsigned long cSequenceDurationMs(const CPrimitive *sequence, uint8_t count) {
  unsigned long total = 0;
  for (uint8_t i = 0; i < count; i++) total += cPrimitiveDurationMs(sequence[i]);
  return total;
}

void renderCPrimitive(CPrimitive primitive,
                      unsigned long elapsed,
                      uint8_t jitterIdx,
                      int invite1,
                      int invite2,
                      int dominant1,
                      int dominant2,
                      int parallelInvite,
                      int parallelDominant) {
  unsigned long stageDur = cPrimitiveDurationMs(primitive);

  switch (primitive) {
    case C_PRIM_START_TO_DOMINANT:
      writeBlend3(0, cStartAngles[0], dominant1,
                  1, cStartAngles[1], dominant2,
                  jitterIdx, cStartAngles[jitterIdx], parallelDominant,
                  elapsed, stageDur);
      return;

    case C_PRIM_DOMINANT_TO_INVITE:
      writeBlend3(0, dominant1, invite1,
                  1, dominant2, invite2,
                  jitterIdx, parallelDominant, parallelInvite,
                  elapsed, stageDur);
      return;

    case C_PRIM_INVITE_JITTER: {
      int jitterOff = (int)(RECIPE_C_JITTER_AMP_DEG * sampleWaveSigned(RECIPE_C_JITTER_WAVE, elapsed, RECIPE_C_JITTER_PERIOD_MS));
      writeServo(0, invite1 + jitterOff);
      writeServo(1, invite2 + jitterOff);
      writeServo(jitterIdx, parallelInvite + jitterOff);
      return;
    }

    case C_PRIM_INVITE_TO_DOMINANT:
      writeBlend3(0, invite1, dominant1,
                  1, invite2, dominant2,
                  jitterIdx, parallelInvite, parallelDominant,
                  elapsed, stageDur);
      return;
  }
}

unsigned long cTotalMs() {
  unsigned long introMs = cSequenceDurationMs(RECIPE_C_INTRO_SEQUENCE, 1);
  unsigned long loopMs = cSequenceDurationMs(RECIPE_C_LOOP_SEQUENCE, 3);
  return introMs + (unsigned long)RECIPE_C_REPEAT * loopMs;
}

void tickOneShotC(unsigned long elapsed, SideTarget dominantSide) {
  int left1, left2, right1, right2;
  attendTargets(SIDE_LEFT, left1, left2);
  attendTargets(SIDE_RIGHT, right1, right2);

  SideTarget inviteSide = (dominantSide == SIDE_LEFT) ? SIDE_RIGHT : SIDE_LEFT;
  uint8_t dominantSlot = sideSlot(dominantSide);

  int invite1 = (inviteSide == SIDE_RIGHT) ? right1 : left1;
  int invite2 = (inviteSide == SIDE_RIGHT) ? right2 : left2;
  int dominant1 = (dominantSide == SIDE_LEFT) ? left1 : right1;
  int dominant2 = (dominantSide == SIDE_LEFT) ? left2 : right2;

  uint8_t jitterIdx = RECIPE_C_JITTER_SERVO_BY_DOMINANT_SIDE[dominantSlot];
  uint8_t neutralIdx = RECIPE_C_NEUTRAL_SERVO_BY_DOMINANT_SIDE[dominantSlot];
  uint8_t parallelIdx = RECIPE_C_PARALLEL_SERVO_BY_DOMINANT_SIDE[dominantSlot];

  writeServo(neutralIdx, angleWithDir(neutralIdx, NEUTRAL[neutralIdx], 0));

  int parallelDominant = (parallelIdx == 0) ? dominant1 : dominant2;
  int parallelInvite = (parallelIdx == 0) ? invite1 : invite2;

  unsigned long introMs = cSequenceDurationMs(RECIPE_C_INTRO_SEQUENCE, 1);
  unsigned long loopMs = cSequenceDurationMs(RECIPE_C_LOOP_SEQUENCE, 3);

  if (elapsed < introMs) {
    renderCPrimitive(RECIPE_C_INTRO_SEQUENCE[0], elapsed, jitterIdx, invite1, invite2, dominant1, dominant2, parallelInvite, parallelDominant);
    return;
  }

  unsigned long t = elapsed - introMs;
  unsigned long totalLoopMs = (unsigned long)RECIPE_C_REPEAT * loopMs;
  if (t >= totalLoopMs) {
    writeServo(0, dominant1);
    writeServo(1, dominant2);
    writeServo(jitterIdx, parallelDominant);
    return;
  }

  unsigned long inLoop = t % loopMs;
  unsigned long walked = 0;
  for (uint8_t i = 0; i < 3; i++) {
    CPrimitive primitive = RECIPE_C_LOOP_SEQUENCE[i];
    unsigned long stageDur = cPrimitiveDurationMs(primitive);
    if (inLoop < walked + stageDur) {
      renderCPrimitive(primitive, inLoop - walked, jitterIdx, invite1, invite2, dominant1, dominant2, parallelInvite, parallelDominant);
      return;
    }
    walked += stageDur;
  }
}

// ---------- D ----------
unsigned long dPrimitiveDurationMs(DPrimitive primitive) {
  switch (primitive) {
    case D_PRIM_START_TO_OPEN:
    case D_PRIM_GATHER_TO_OPEN:
      return RECIPE_D_OUT_MS;
    case D_PRIM_OPEN_TO_GATHER:
      return RECIPE_D_IN_MS;
    case D_PRIM_GATHER_FREEZE:
      return RECIPE_D_COOL_MS;
  }
  return 0;
}

unsigned long dSequenceDurationMs(const DPrimitive *sequence, uint8_t count) {
  unsigned long total = 0;
  for (uint8_t i = 0; i < count; i++) total += dPrimitiveDurationMs(sequence[i]);
  return total;
}

void renderDPrimitive(DPrimitive primitive,
                      unsigned long elapsed,
                      const int openAngles[N_SERVOS],
                      const int gatherAngles[N_SERVOS]) {
  unsigned long stageDur = dPrimitiveDurationMs(primitive);

  switch (primitive) {
    case D_PRIM_START_TO_OPEN:
      blendAngles4(dStartAngles, openAngles, elapsed, stageDur);
      return;
    case D_PRIM_OPEN_TO_GATHER:
      blendAngles4(openAngles, gatherAngles, elapsed, stageDur);
      return;
    case D_PRIM_GATHER_FREEZE:
      holdAngles4(gatherAngles);
      return;
    case D_PRIM_GATHER_TO_OPEN:
      blendAngles4(gatherAngles, openAngles, elapsed, stageDur);
      return;
  }
}

void tickOneShotD(unsigned long elapsed) {
  int openAngles[N_SERVOS];
  int gatherAngles[N_SERVOS];
  for (uint8_t i = 0; i < N_SERVOS; i++) {
    openAngles[i] = targetAngleForSpread(i, RECIPE_D_OPEN_AMP_DEG, RECIPE_D_STAGE_SPREADS[0]);
    gatherAngles[i] = targetAngleForSpread(i, RECIPE_D_GATHER_AMP_DEG, RECIPE_D_STAGE_SPREADS[1]);
  }

  unsigned long introMs = dSequenceDurationMs(RECIPE_D_INTRO_SEQUENCE, 1);
  unsigned long loopMs = dSequenceDurationMs(RECIPE_D_LOOP_SEQUENCE, 3);
  unsigned long tailMs = dSequenceDurationMs(RECIPE_D_TAIL_SEQUENCE, 2);

  if (elapsed < introMs) {
    renderDPrimitive(RECIPE_D_INTRO_SEQUENCE[0], elapsed, openAngles, gatherAngles);
    return;
  }

  unsigned long t = elapsed - introMs;
  if (RECIPE_D_REPEAT <= 0) {
    holdAngles4(gatherAngles);
    return;
  }

  unsigned long repeatedLoopMs = (unsigned long)(RECIPE_D_REPEAT - 1) * loopMs;
  if (t < repeatedLoopMs) {
    unsigned long inLoop = t % loopMs;
    unsigned long walked = 0;
    for (uint8_t i = 0; i < 3; i++) {
      DPrimitive primitive = RECIPE_D_LOOP_SEQUENCE[i];
      unsigned long stageDur = dPrimitiveDurationMs(primitive);
      if (inLoop < walked + stageDur) {
        renderDPrimitive(primitive, inLoop - walked, openAngles, gatherAngles);
        return;
      }
      walked += stageDur;
    }
  }

  unsigned long inTail = t - repeatedLoopMs;
  if (inTail < tailMs) {
    unsigned long walked = 0;
    for (uint8_t i = 0; i < 2; i++) {
      DPrimitive primitive = RECIPE_D_TAIL_SEQUENCE[i];
      unsigned long stageDur = dPrimitiveDurationMs(primitive);
      if (inTail < walked + stageDur) {
        renderDPrimitive(primitive, inTail - walked, openAngles, gatherAngles);
        return;
      }
      walked += stageDur;
    }
  }

  holdAngles4(gatherAngles);
}

unsigned long dTotalMs() {
  unsigned long introMs = dSequenceDurationMs(RECIPE_D_INTRO_SEQUENCE, 1);
  unsigned long loopMs = dSequenceDurationMs(RECIPE_D_LOOP_SEQUENCE, 3);
  unsigned long tailMs = dSequenceDurationMs(RECIPE_D_TAIL_SEQUENCE, 2);
  if (RECIPE_D_REPEAT <= 0) return introMs;
  return introMs + (unsigned long)(RECIPE_D_REPEAT - 1) * loopMs + tailMs;
}

// ---------- Serial ----------
void printHelp() {
  Serial.println(F("\nCommands: A, BL, BR, CL, CR, D, N, TI i, TO i, HELP, CAL i s"));
  Serial.println(F("Example: CAL 2 -1  (flip servo2 direction)"));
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

  int delta = logicalDeltaForSpread(idx, RECIPE_D_OPEN_AMP_DEG, sideward ? SPREAD_OPEN : SPREAD_GATHER);
  writeServo(idx, angleWithDir(idx, NEUTRAL[idx], delta));
}

bool parseCommand(String s) {
  s.trim();
  s.toUpperCase();
  if (s.length() == 0) return false;

  if (s == "HELP" || s == "?") { printHelp(); return true; }
  if (s == "A")  { setMode(MODE_A); return true; }
  if (s == "BL") { setMode(MODE_B_LEFT); return true; }
  if (s == "BR") { setMode(MODE_B_RIGHT); return true; }
  if (s == "CL") { setMode(MODE_C_LEFT_DOMINANT); return true; }
  if (s == "CR") { setMode(MODE_C_RIGHT_DOMINANT); return true; }
  if (s == "D")  { setMode(MODE_D); return true; }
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
