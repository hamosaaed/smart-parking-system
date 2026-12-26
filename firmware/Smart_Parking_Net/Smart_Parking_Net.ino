#include <Arduino.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Preferences.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

// ---------------- Pins ----------------
const uint8_t ENT_TRIG = 15;
const uint8_t ENT_ECHO = 2;
const uint8_t EXT_TRIG = 18;
const uint8_t EXT_ECHO = 19;
const uint8_t SERVO_PIN = 4;
const uint8_t A_IN_TRIG = 12;
const uint8_t A_IN_ECHO = 34;
const uint8_t A_OUT_TRIG = 13;
const uint8_t A_OUT_ECHO = 14;
const uint8_t B_IN_TRIG = 32;
const uint8_t B_IN_ECHO = 25;
const uint8_t B_OUT_TRIG = 33;
const uint8_t B_OUT_ECHO = 35;
const uint8_t LCD_SDA = 21;
const uint8_t LCD_SCL = 22;
const uint8_t LCD_ADDR = 0x27;
const uint8_t GREEN_LED_PIN = 26;
const uint8_t RED_LED_PIN = 27;
const int BUZZER_PIN = 23;

// ---------------- Sensor settings ----------------
const float DETECT_CM = 15.0f;
const float MIN_CM = 2.0f;
const float MAX_CM = 200.0f;
const uint32_t ECHO_TIMEOUT_US = 12000;
const uint32_t SENSOR_GAP_MS = 20;
const uint8_t DETECT_CONFIRM = 2;
const uint8_t CLEAR_CONFIRM = 2;
const uint8_t READ_SLOTS = 8;

// ---------------- Gate settings ----------------
const uint8_t OPEN_ANGLE = 90;
const uint8_t CLOSE_ANGLE = 0;

const uint32_t GATE_OPEN_TIMEOUT_MS = 20000;
const uint32_t CROSS_CLOSE_DELAY_MS = 0;
const uint32_t GATE_CLEAR_HOLD_MS = 500;
const uint32_t GATE_DECIDE_MS = 150;
const uint32_t GATE_BOTH_SETTLE_MS = 600;

const uint32_t ENTRY_CONFIRM_MS = 30000;
const uint32_t ENTRY_WAIT_ALERT_MS = 5000;
const uint32_t ENTRY_RETURN_TIMEOUT_MS = 20000;

// ---------------- Block settings ----------------
const uint8_t BLOCK_CAP = 6;
const uint32_t SEQ_TIMEOUT_MS = 5000;
const uint32_t CLEAR_HOLD_MS = 500;
const uint32_t STATUS_EVERY_MS = 10000;

// ---------------- Fault settings ----------------
const uint8_t FAIL_CONFIRM = 5;
const uint8_t RECOVER_CONFIRM = 5;
const bool DEAD_SENSOR_IS_FAULT = true;
const uint32_t ECHO_RISE_TIMEOUT_US = 3000;
const uint8_t BAD_WINDOW_LIMIT = 7;
const float JUMP_CM = 100.0f;
const uint8_t UNSTABLE_JUMPS = 6;
const uint32_t FAULT_REMIND_MS = 5000;

// ---------------- LCD / recovery ----------------
const uint8_t LCD_COLS = 20;
const uint8_t LCD_ROWS = 4;
const uint32_t LCD_REFRESH_MS = 80;
const uint32_t LCD_PAGE_MS = 3000;
const uint32_t LCD_EVENT_MS = 3000;
const uint32_t RECOVERY_MS = 3000;

// ---------------- Types ----------------
enum SensorId { S_ENT, S_EXT, S_A_IN, S_A_OUT, S_B_IN, S_B_OUT, S_COUNT };
enum Bad : uint8_t { BAD_NONE, BAD_NO_ECHO, BAD_NO_SIGNAL, BAD_RANGE, BAD_UNSTABLE };

struct Sensor {
  const char* name;
  uint8_t trig;
  uint8_t echo;
  float cm;
  float prevCm;
  bool hasPrev;
  bool present;
  uint8_t detStreak;
  uint8_t clrStreak;
  bool fault;
  Bad reason;
  uint8_t failStreak;
  uint8_t okStreak;
  uint16_t badHist;
  uint16_t jumpHist;
  uint32_t faultSince;
  uint32_t lastRemind;
};

enum BlockState {
  B_IDLE,
  B_ENTRY_WAIT_FIRST_CLEAR,
  B_ENTRY_WAIT_INSIDE,
  B_EXIT_WAIT_FIRST_CLEAR,
  B_EXIT_WAIT_OUTSIDE,
  B_WAIT_CLEAR
};

struct Block {
  const char* name;
  uint8_t in;
  uint8_t out;
  BlockState state;
  uint8_t count;
  uint32_t since;
  uint32_t clearSince;
};

enum GateState { GATE_READY, GATE_OPEN, GATE_WAIT_CROSSING, GATE_WAIT_CLEAR };
enum GateOp { OP_NONE, OP_ENTRY, OP_EXIT };
enum Screen {
  SCR_NORMAL, SCR_RECOVERY, SCR_ENTRY_DETECTED, SCR_EXIT_DETECTED, SCR_ENTRY_PASSED,
  SCR_CAR_ENTERED, SCR_CAR_EXITED, SCR_BLOCK_FULL, SCR_ENTRY_NOT_COMPLETED,
  SCR_SENSOR_FAULT, SCR_COUNTER_ERROR, SCR_ENTRY_WAITING
};

// ---------------- Globals ----------------
Sensor sensors[S_COUNT] = {
  {"ENTRANCE SENSOR", ENT_TRIG, ENT_ECHO},
  {"EXIT SENSOR", EXT_TRIG, EXT_ECHO},
  {"BLOCK A INSIDE SENSOR", A_IN_TRIG, A_IN_ECHO},
  {"BLOCK A OUTSIDE SENSOR", A_OUT_TRIG, A_OUT_ECHO},
  {"BLOCK B INSIDE SENSOR", B_IN_TRIG, B_IN_ECHO},
  {"BLOCK B OUTSIDE SENSOR", B_OUT_TRIG, B_OUT_ECHO}
};

const char* const LCD_NAME[S_COUNT] = {
  "ENTRANCE SENSOR", "EXIT SENSOR", "BLOCK A INSIDE",
  "BLOCK A OUTSIDE", "BLOCK B INSIDE", "BLOCK B OUTSIDE"
};

const uint8_t READ_ORDER[READ_SLOTS] = {
  S_ENT, S_EXT, S_A_IN, S_A_OUT, S_ENT, S_EXT, S_B_IN, S_B_OUT
};

Block blocks[2] = {
  {"BLOCK A", S_A_IN, S_A_OUT, B_IDLE, 0, 0, 0},
  {"BLOCK B", S_B_IN, S_B_OUT, B_IDLE, 0, 0, 0}
};

GateState gate = GATE_WAIT_CLEAR;
GateOp gateOp = OP_NONE;
uint32_t gateOpenedAt = 0;
uint32_t gateClearSince = 0;
uint32_t crossedAt = 0;
uint32_t decideSince = 0;
uint32_t bothUntil = 0;
uint32_t entryClearAt = 0;
uint32_t entryPresentSince = 0;
bool crossConfirmed = false;
bool entryDenied = false;
Servo gateServo;

bool entryWatch = false;
uint32_t entryWatchUntil = 0;
bool entryWarning = false;

uint8_t lcdEvent = 0;
uint8_t lcdEventBlock = 0;
uint32_t lcdEventUntil = 0;

bool recovering = true;
uint32_t recoveryUntil = 0;
bool counterDataError = false;
bool counterASet = false;
bool counterBSet = false;

Preferences prefs;
uint8_t savedA = 255;
uint8_t savedB = 255;

bool anyEchoEver = false;
volatile bool linkEmergency = false;
bool statusDirty = false;
uint32_t lastStatusAt = 0;

// ---------------- Fault buzzer ----------------
bool faultTimerStarted = false;
bool faultBuzzerPlayed = false;
bool buzzerActive = false;

uint32_t faultStartedAt = 0;
uint32_t buzzerStartedAt = 0;

const uint32_t FAULT_CONFIRM_MS = 3000;
const uint32_t BUZZER_DURATION_MS = 2000;

// ---------------- Sensor helpers ----------------
bool carAt(const Sensor& s) { return !s.fault && s.present; }
bool clearAt(const Sensor& s) { return !s.fault && !s.present; }
bool healthyClearAt(const Sensor& s) { return !s.fault && !s.present; }

uint8_t faultCount() {
  uint8_t n = 0;
  for (uint8_t i = 0; i < S_COUNT; i++) {
    if (sensors[i].fault) n++;
  }
  return n;
}

// ---------------- Fault buzzer function ----------------
void updateFaultBuzzer(uint32_t now) {
  bool hasFault = (faultCount() > 0);

  if (!hasFault) {
    faultTimerStarted = false;
    faultBuzzerPlayed = false;

    if (buzzerActive) {
      digitalWrite(BUZZER_PIN, LOW);
      buzzerActive = false;
    }

    return;
  }

  if (!faultTimerStarted) {
    faultTimerStarted = true;
    faultStartedAt = now;
  }

  if (!faultBuzzerPlayed &&
      now - faultStartedAt >= FAULT_CONFIRM_MS) {

    digitalWrite(BUZZER_PIN, HIGH);
    buzzerActive = true;
    buzzerStartedAt = now;
    faultBuzzerPlayed = true;

    Serial.println("BUZZER: sensor fault confirmed");
  }

  if (buzzerActive &&
      now - buzzerStartedAt >= BUZZER_DURATION_MS) {

    digitalWrite(BUZZER_PIN, LOW);
    buzzerActive = false;

    Serial.println("BUZZER: alarm stopped");
  }
}

const char* reasonText(Bad b) {
  switch (b) {
    case BAD_NO_SIGNAL: return "No signal - check power and wiring";
    case BAD_RANGE: return "Invalid distance (below minimum)";
    case BAD_UNSTABLE: return "Unstable readings";
    default: return "Unknown";
  }
}

const char* reasonShort(Bad b) {
  switch (b) {
    case BAD_NO_SIGNAL: return "No Signal";
    case BAD_RANGE: return "Invalid Dist.";
    case BAD_UNSTABLE: return "Unstable";
    default: return "Unknown";
  }
}

void raiseFault(Sensor& s, uint32_t now) {
  s.fault = true;
  s.present = false;
  s.detStreak = 0;
  s.clrStreak = 0;
  s.faultSince = now;
  s.lastRemind = now;

  Serial.print("WARNING: ");
  Serial.print(s.name);
  Serial.println(" FAULT!");

  Serial.printf("  Reason: %s | TRIG=GPIO%d ECHO=GPIO%d\n",
                reasonText(s.reason), s.trig, s.echo);
}

void clearFault(Sensor& s, uint32_t now) {
  s.fault = false;
  s.failStreak = 0;
  s.badHist = 0;
  s.jumpHist = 0;
  s.detStreak = 0;
  s.clrStreak = 0;
  s.hasPrev = false;

  Serial.printf("OK: %s RECOVERED after %lu s\n",
                s.name,
                (unsigned long)((now - s.faultSince) / 1000UL));
}

Bad readSensor(Sensor& s) {
  digitalWrite(s.trig, LOW);
  delayMicroseconds(2);
  digitalWrite(s.trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(s.trig, LOW);

  uint32_t t0 = micros();

  while (digitalRead(s.echo) == LOW) {
    if (micros() - t0 > ECHO_RISE_TIMEOUT_US) {
      s.hasPrev = false;
      return BAD_NO_SIGNAL;
    }
  }

  anyEchoEver = true;

  uint32_t t1 = micros();

  while (digitalRead(s.echo) == HIGH) {
    if (micros() - t1 > ECHO_TIMEOUT_US) {
      s.hasPrev = false;
      return BAD_NO_ECHO;
    }
  }

  uint32_t dur = micros() - t1;

  s.cm = dur * 0.0343f / 2.0f;

  if (s.cm > MAX_CM) {
    s.hasPrev = false;
    return BAD_NO_ECHO;
  }

  if (s.cm < MIN_CM) return BAD_RANGE;

  bool jump = s.hasPrev && fabsf(s.cm - s.prevCm) > JUMP_CM;

  s.prevCm = s.cm;
  s.hasPrev = true;

  s.jumpHist = ((s.jumpHist << 1) | (jump ? 1 : 0)) & 0x03FF;

  if (__builtin_popcount(s.jumpHist) >= UNSTABLE_JUMPS) {
    return BAD_UNSTABLE;
  }

  return BAD_NONE;
}

void updateSensor(Sensor& s, uint32_t now) {
  Bad r = readSensor(s);
  bool dead = DEAD_SENSOR_IS_FAULT && anyEchoEver && r == BAD_NO_SIGNAL;
  bool bad = (r == BAD_RANGE || r == BAD_UNSTABLE || dead);

  s.badHist = ((s.badHist << 1) | (bad ? 1 : 0)) & 0x03FF;

  if (bad) {
    s.reason = r;
    s.okStreak = 0;
    s.detStreak = 0;
    s.clrStreak = 0;

    if (s.failStreak < 255) s.failStreak++;
  } else {
    s.failStreak = 0;

    if (s.okStreak < 255) s.okStreak++;

    bool car = (r == BAD_NONE && s.cm < DETECT_CM);

    if (car) {
      s.clrStreak = 0;
      if (s.detStreak < 255) s.detStreak++;

      if (s.detStreak >= DETECT_CONFIRM) s.present = true;
    } else {
      s.detStreak = 0;
      if (s.clrStreak < 255) s.clrStreak++;

      if (s.clrStreak >= CLEAR_CONFIRM) s.present = false;
    }
  }

  if (!s.fault) {
    if (s.failStreak >= FAIL_CONFIRM ||
        __builtin_popcount(s.badHist) >= BAD_WINDOW_LIMIT) {
      raiseFault(s, now);
    }
  } else if (s.okStreak >= RECOVER_CONFIRM) {
    clearFault(s, now);
  }
}

void reportFaults(uint32_t now) {
  for (uint8_t i = 0; i < S_COUNT; i++) {
    Sensor& s = sensors[i];

    if (s.fault && now - s.lastRemind >= FAULT_REMIND_MS) {
      s.lastRemind = now;

      Serial.printf("WARNING: %s FAULT STILL ACTIVE (%lu s) | Reason: %s\n",
                    s.name,
                    (unsigned long)((now - s.faultSince) / 1000UL),
                    reasonText(s.reason));
    }
  }
}

// ---------------- LED indicators ----------------
void updateIndicators(uint32_t now) {
  (void)now;

  bool alarm = faultCount() > 0;

  digitalWrite(GREEN_LED_PIN, alarm ? LOW : HIGH);
  digitalWrite(RED_LED_PIN, alarm ? HIGH : LOW);
}

// ---------------- Counter persistence ----------------
uint8_t countCheck(uint8_t a, uint8_t b) {
  return (uint8_t)(a ^ (uint8_t)(b << 3) ^ 0xA5);
}

void saveCounts() {
  uint8_t a = blocks[0].count;
  uint8_t b = blocks[1].count;

  if (a == savedA && b == savedB) return;

  prefs.putUChar("cA", a);
  prefs.putUChar("cB", b);
  prefs.putUChar("ck", countCheck(a, b));

  savedA = a;
  savedB = b;
}

void loadCounts() {
  prefs.begin("parking", false);

  uint8_t a = prefs.getUChar("cA", 255);
  uint8_t b = prefs.getUChar("cB", 255);
  uint8_t ck = prefs.getUChar("ck", 0);

  if (!prefs.isKey("ck")) {
    blocks[0].count = 0;
    blocks[1].count = 0;
    savedA = 255;
    savedB = 255;
    saveCounts();

    Serial.println("RECOVERY: no saved counters (first start), counters initialised to A=0 B=0");
  } else if (a <= BLOCK_CAP && b <= BLOCK_CAP && ck == countCheck(a, b)) {
    blocks[0].count = a;
    blocks[1].count = b;
    savedA = a;
    savedB = b;

    Serial.printf("RECOVERY: restored last known counts A=%d B=%d\n", a, b);
  } else {
    blocks[0].count = 0;
    blocks[1].count = 0;
    counterDataError = true;
    counterASet = false;
    counterBSet = false;
    savedA = 255;
    savedB = 255;

    Serial.println("ERROR: COUNTER DATA INVALID. Counting is locked until counters are corrected with R, A=n or B=n.");
  }
}

// ---------------- Main gate ----------------
bool spaceAvailable() {
  return blocks[0].count < BLOCK_CAP || blocks[1].count < BLOCK_CAP;
}

void openGate(GateOp op, uint32_t now) {
  if (entryWatch) {
    Serial.println("ENTRY: previous entry check cancelled by a new gate operation");
  }

  entryWatch = false;
  entryWarning = false;
  gateOp = op;
  gateOpenedAt = now;
  crossConfirmed = false;
  crossedAt = 0;
  entryClearAt = 0;
  entryPresentSince = (op == OP_ENTRY) ? now : 0;
  gate = GATE_OPEN;

  gateServo.write(OPEN_ANGLE);

  Serial.println(op == OP_ENTRY ? "GATE: ENTRY OPEN" : "GATE: EXIT OPEN");
}

void closeGate(uint32_t now, bool crossed) {
  gateServo.write(CLOSE_ANGLE);

  gate = GATE_WAIT_CLEAR;
  gateClearSince = 0;
  entryClearAt = 0;
  entryPresentSince = 0;

  Serial.println(crossed ? "GATE: car crossed, gate CLOSED"
                         : "GATE: gate CLOSED by timeout (crossing not confirmed)");

  if (gateOp == OP_ENTRY && crossed) {
    entryWatch = true;
    entryWatchUntil = now + ENTRY_CONFIRM_MS;

    Serial.println("ENTRY PASSED: waiting for a valid block entry");
  }
}

void updateGate(uint32_t now) {
  const Sensor& ent = sensors[S_ENT];
  const Sensor& ext = sensors[S_EXT];
  const Sensor& cross = (gateOp == OP_ENTRY) ? ext : ent;

  switch (gate) {
    case GATE_READY: {
      if (linkEmergency || ent.fault || ext.fault) {
        decideSince = 0;
        break;
      }

      if (entryDenied && !ent.present) {
        entryDenied = false;
      }

      bool carEnt = carAt(ent) && !entryDenied;
      bool carExt = ext.present && !ext.fault;

      if (carEnt && carExt) {
        bothUntil = now + GATE_BOTH_SETTLE_MS;
      }

      if ((int32_t)(now - bothUntil) < 0) {
        decideSince = 0;
        break;
      }

      if (!carEnt && !carExt) {
        decideSince = 0;
        break;
      }

      if (decideSince == 0) {
        decideSince = now;
      }

      if (now - decideSince < GATE_DECIDE_MS) {
        break;
      }

      if (carEnt && carExt) {
        break;
      }

      decideSince = 0;

      if (carExt) {
        Serial.println("GATE: EXIT REQUEST");
        openGate(OP_EXIT, now);
      }
      else if (carEnt) {
        if (counterDataError) {
          entryDenied = true;
          Serial.println("GATE: ENTRY DENIED - COUNTER ERROR");
        }
        else if (spaceAvailable()) {
          Serial.println("GATE: ENTRY REQUEST");
          openGate(OP_ENTRY, now);
        }
        else {
          entryDenied = true;
          Serial.println("GATE: PARKING FULL");
        }
      }

      break;
    }

    case GATE_OPEN:
      if (gateOp == OP_ENTRY) {
        // Entry: keep the gate open while the car is detected at the entrance.
        // Do not apply the normal 3-second timeout while the car is still there.
        if (ent.fault) {
          break;
        }

        if (ent.present) {
          entryClearAt = 0;
          if (entryPresentSince == 0) {
            entryPresentSince = now;
          }
        } else if (clearAt(ent)) {
          if (entryClearAt == 0) {
            entryClearAt = now;
          }
          gate = GATE_WAIT_CROSSING;
        }
      } else {
        // Preserve the original exit-gate behavior.
        if (!cross.fault && !cross.present) {
          gate = GATE_WAIT_CROSSING;
        }
        else if (now - gateOpenedAt >= GATE_OPEN_TIMEOUT_MS) {
          closeGate(now, false);
        }
      }
      break;

    case GATE_WAIT_CROSSING:
      if (gateOp == OP_ENTRY) {
        // If either gate sensor is faulty, do not close on the fallback timer.
        if (ent.fault || ext.fault) {
          break;
        }

        // The car returned to the entrance: cancel fallback and wait again.
        if (ent.present) {
          entryClearAt = 0;
          entryPresentSince = now;
          gate = GATE_OPEN;
          break;
        }

        if (!crossConfirmed && carAt(ext)) {
          crossConfirmed = true;
          crossedAt = now;
        }

        if (crossConfirmed &&
            now - crossedAt >= CROSS_CLOSE_DELAY_MS) {
          closeGate(now, true);
        }
        else if (!crossConfirmed &&
                 entryClearAt != 0 &&
                 now - entryClearAt >= ENTRY_RETURN_TIMEOUT_MS) {
          closeGate(now, false);
        }
      } else {
        // Preserve the original exit-gate crossing and timeout behavior.
        if (!cross.fault && !crossConfirmed && carAt(cross)) {
          crossConfirmed = true;
          crossedAt = now;
        }

        if (crossConfirmed &&
            now - crossedAt >= CROSS_CLOSE_DELAY_MS) {
          closeGate(now, true);
        }
        else if (now - gateOpenedAt >= GATE_OPEN_TIMEOUT_MS) {
          closeGate(now, crossConfirmed);
        }
      }
      break;

    case GATE_WAIT_CLEAR:
      if (healthyClearAt(ent) && healthyClearAt(ext)) {
        if (gateClearSince == 0) {
          gateClearSince = now;
        }
        else if (now - gateClearSince >= GATE_CLEAR_HOLD_MS) {
          gate = GATE_READY;
          gateOp = OP_NONE;
          entryClearAt = 0;
          entryPresentSince = 0;
        }
      }
      else {
        gateClearSince = 0;
      }
      break;
  }
}

void updateEntryWatch(uint32_t now) {
  if (entryWatch && (int32_t)(now - entryWatchUntil) >= 0) {
    entryWatch = false;
    entryWarning = true;

    Serial.println("WARNING: ENTRY NOT COMPLETED - no valid block entry was registered");
  }
}

void noteBlockEvent(bool entered, uint8_t blockIdx, bool counted, uint32_t now) {
  if (entered && counted) {
    entryWatch = false;
    entryWarning = false;

    Serial.println("ENTRY CONFIRMED: car successfully entered a block");
  }

  if (counted) {
    saveCounts();
    lcdEvent = entered ? 1 : 2;
  } else if (entered) {
    lcdEvent = 3;
  } else {
    return;
  }

  lcdEventBlock = blockIdx;
  lcdEventUntil = now + LCD_EVENT_MS;
}

// ---------------- Blocks ----------------
void printStatus() {
  int a = blocks[0].count;
  int b = blocks[1].count;
  int total = a + b;

  Serial.println("-------- Parking Status --------");

  Serial.printf("Block A: %d / %d Occupied | Available: %d\n",
                a, BLOCK_CAP, BLOCK_CAP - a);

  Serial.printf("Block B: %d / %d Occupied | Available: %d\n",
                b, BLOCK_CAP, BLOCK_CAP - b);

  Serial.printf("Total Occupied: %d / %d\n", total, BLOCK_CAP * 2);
  Serial.printf("Total Available: %d\n", BLOCK_CAP * 2 - total);

  Serial.printf("Parking Status: %s\n",
                total >= BLOCK_CAP * 2 ? "FULL" : "AVAILABLE");

  Serial.printf("Gate: %s\n",
                (gate == GATE_OPEN || gate == GATE_WAIT_CROSSING) ? "OPEN" : "CLOSED");

  Serial.printf("Sensor Faults: %d\n", faultCount());

  Serial.printf("Counter Data: %s\n",
                counterDataError ? "ERROR - LOCKED" : "OK");

  Serial.println("--------------------------------");
}

void setBlockState(Block& b, BlockState s, uint32_t now) {
  b.state = s;
  b.since = now;
  b.clearSince = 0;
}

void updateBlock(Block& b, uint32_t now) {
  const Sensor& in = sensors[b.in];
  const Sensor& out = sensors[b.out];

  uint8_t idx = (uint8_t)(&b - blocks);

  if (counterDataError) return;

  if (in.fault || out.fault) {
    if (b.state != B_WAIT_CLEAR) {
      Serial.printf("%s: sensor fault, current sequence cancelled; counting paused\n", b.name);
      setBlockState(b, B_WAIT_CLEAR, now);
    }

    b.clearSince = 0;
    return;
  }

  bool carIn = carAt(in);
  bool carOut = carAt(out);

  switch (b.state) {
    case B_IDLE:
      if (carIn && carOut) {
        setBlockState(b, B_WAIT_CLEAR, now);
      } else if (carOut) {
        setBlockState(b, B_ENTRY_WAIT_FIRST_CLEAR, now);
      } else if (carIn) {
        setBlockState(b, B_EXIT_WAIT_FIRST_CLEAR, now);
      }
      break;

    case B_ENTRY_WAIT_FIRST_CLEAR:
      if (now - b.since >= SEQ_TIMEOUT_MS) {
        Serial.printf("%s: entry sequence timeout - cancelled\n", b.name);
        setBlockState(b, B_WAIT_CLEAR, now);
      } else if (!carOut) {
        setBlockState(b, B_ENTRY_WAIT_INSIDE, now);
      }
      break;

    case B_ENTRY_WAIT_INSIDE:
      if (now - b.since >= SEQ_TIMEOUT_MS) {
        Serial.printf("%s: entry sequence timeout - cancelled\n", b.name);
        setBlockState(b, B_WAIT_CLEAR, now);
      } else if (carIn) {
        bool counted = false;

        if (b.count < BLOCK_CAP) {
          b.count++;
          counted = true;

          Serial.printf("%s: car ENTERED -> %d / %d\n",
                        b.name, b.count, BLOCK_CAP);
        } else {
          Serial.printf("%s: FULL - entry detected but not counted\n", b.name);
        }

        noteBlockEvent(true, idx, counted, now);
        statusDirty = true;
        setBlockState(b, B_WAIT_CLEAR, now);
      }
      break;

    case B_EXIT_WAIT_FIRST_CLEAR:
      if (now - b.since >= SEQ_TIMEOUT_MS) {
        Serial.printf("%s: exit sequence timeout - cancelled\n", b.name);
        setBlockState(b, B_WAIT_CLEAR, now);
      } else if (!carIn) {
        setBlockState(b, B_EXIT_WAIT_OUTSIDE, now);
      }
      break;

    case B_EXIT_WAIT_OUTSIDE:
      if (now - b.since >= SEQ_TIMEOUT_MS) {
        Serial.printf("%s: exit sequence timeout - cancelled\n", b.name);
        setBlockState(b, B_WAIT_CLEAR, now);
      } else if (carOut) {
        bool counted = false;

        if (b.count > 0) {
          b.count--;
          counted = true;

          Serial.printf("%s: car LEFT -> %d / %d\n",
                        b.name, b.count, BLOCK_CAP);
        } else {
          Serial.printf("%s: EMPTY - exit detected but not counted\n", b.name);
        }

        noteBlockEvent(false, idx, counted, now);
        statusDirty = true;
        setBlockState(b, B_WAIT_CLEAR, now);
      }
      break;

    case B_WAIT_CLEAR:
      if (clearAt(in) && clearAt(out)) {
        if (b.clearSince == 0) {
          b.clearSince = now;
        } else if (now - b.clearSince >= CLEAR_HOLD_MS) {
          setBlockState(b, B_IDLE, now);
        }
      } else {
        b.clearSince = 0;
      }
      break;
  }
}

// ---------------- Recovery ----------------
void updateRecovery(uint32_t now) {
  if (!recovering || (int32_t)(now - recoveryUntil) < 0) return;

  recovering = false;
  gate = GATE_WAIT_CLEAR;
  gateClearSince = 0;

  for (uint8_t i = 0; i < 2; i++) {
    setBlockState(blocks[i], B_WAIT_CLEAR, now);
  }

  statusDirty = true;
  Serial.println("RECOVERY: complete, system ready");

  if (!anyEchoEver) {
    Serial.println("SENSORS: no Echo signal from any sensor yet - dead-sensor check is off until one responds. Check 5V, GND and wiring.");
  }
}

// ---------------- Serial commands ----------------
void runCommand(const char* cmd, uint32_t now) {
  (void)now;

  if (strcmp(cmd, "R") == 0) {
    blocks[0].count = 0;
    blocks[1].count = 0;

    counterDataError = false;
    counterASet = true;
    counterBSet = true;
  } else if (strcmp(cmd, "C") == 0) {
    entryWatch = false;
    entryWarning = false;

    Serial.println("CMD: entry warning cleared");
    statusDirty = true;
    return;
  } else if (strcmp(cmd, "S") == 0) {
    statusDirty = true;
    printStatus();
    return;
  } else if ((cmd[0] == 'A' || cmd[0] == 'B') && cmd[1] == '=') {
    char* endp = nullptr;
    long v = strtol(cmd + 2, &endp, 10);

    if (cmd[2] == 0 || *endp != 0 || v < 0 || v > BLOCK_CAP) {
      Serial.println("CMD: value must be 0..6");
      return;
    }

    if (cmd[0] == 'A') {
      blocks[0].count = (uint8_t)v;
      counterASet = true;
    } else {
      blocks[1].count = (uint8_t)v;
      counterBSet = true;
    }

    counterDataError = !(counterASet && counterBSet);
  } else {
    Serial.println("CMD: R, A=n, B=n, C, S");
    return;
  }

  entryWatch = false;
  entryWarning = false;

  if (!counterDataError) {
    savedA = 255;
    savedB = 255;
    saveCounts();

    Serial.println("CMD: counters updated and saved");
  } else {
    Serial.println("CMD: set BOTH A=n and B=n to unlock counting, or send R");
  }

  statusDirty = true;
}

void handleSerial(uint32_t now) {
  static char buf[12];
  static uint8_t n = 0;

  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c >= 'a' && c <= 'z') {
      c = (char)(c - 32);
    }

    if (c == '\n' || c == '\r') {
      if (n > 0) {
        buf[n] = 0;
        runCommand(buf, now);
        n = 0;
      }
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = c;
    }
  }
}

// ---------------- LCD ----------------
LiquidCrystal_I2C* lcd = nullptr;

char lcdWant[LCD_ROWS][LCD_COLS + 1];
char lcdShown[LCD_ROWS][LCD_COLS + 1];

uint32_t lcdLastAt = 0;

bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void lcdBegin() {
  Wire.begin(LCD_SDA, LCD_SCL);

  uint8_t addr = 0;

  if (i2cPresent(LCD_ADDR)) {
    addr = LCD_ADDR;
  } else if (i2cPresent(0x3F)) {
    addr = 0x3F;
  }

  if (addr == 0) {
    Serial.println("LCD: not found at 0x27 / 0x3F");
    return;
  }

  lcd = new LiquidCrystal_I2C(addr, LCD_COLS, LCD_ROWS);

  lcd->init();
  lcd->backlight();
  lcd->clear();

  for (uint8_t r = 0; r < LCD_ROWS; r++) {
    memset(lcdShown[r], ' ', LCD_COLS);
    lcdShown[r][LCD_COLS] = 0;

    memset(lcdWant[r], ' ', LCD_COLS);
    lcdWant[r][LCD_COLS] = 0;
  }

  Serial.printf("LCD: ready at 0x%02X\n", addr);
}

void lcdSet(uint8_t row, const char* value) {
  uint8_t i = 0;

  for (; i < LCD_COLS && value[i]; i++) {
    lcdWant[row][i] = value[i];
  }

  for (; i < LCD_COLS; i++) {
    lcdWant[row][i] = ' ';
  }

  lcdWant[row][LCD_COLS] = 0;
}

int nthFault(uint8_t k) {
  for (uint8_t i = 0; i < S_COUNT; i++) {
    if (sensors[i].fault) {
      if (k == 0) return i;
      k--;
    }
  }

  return -1;
}

Screen pickScreen(uint32_t now) {
  if (recovering) return SCR_RECOVERY;
  if (counterDataError) return SCR_COUNTER_ERROR;
  if (faultCount() > 0) return SCR_SENSOR_FAULT;

  if (gate == GATE_OPEN || gate == GATE_WAIT_CROSSING) {
    if (gateOp == OP_ENTRY &&
        gate == GATE_OPEN &&
        sensors[S_ENT].present &&
        !sensors[S_ENT].fault &&
        entryPresentSince != 0 &&
        now - entryPresentSince >= ENTRY_WAIT_ALERT_MS) {
      return SCR_ENTRY_WAITING;
    }

    return gateOp == OP_ENTRY ? SCR_ENTRY_DETECTED : SCR_EXIT_DETECTED;
  }

  if (lcdEvent == 3 && (int32_t)(now - lcdEventUntil) < 0) return SCR_BLOCK_FULL;

  if (entryWatch) return SCR_ENTRY_PASSED;

  if (lcdEvent != 0 && (int32_t)(now - lcdEventUntil) < 0) {
    if (lcdEvent == 1) return SCR_CAR_ENTERED;
    if (lcdEvent == 2) return SCR_CAR_EXITED;
    return SCR_BLOCK_FULL;
  }

  if (entryWarning) return SCR_ENTRY_NOT_COMPLETED;

  return SCR_NORMAL;
}

void updateLcd(uint32_t now) {
  if (!lcd || now - lcdLastAt < LCD_REFRESH_MS) return;

  lcdLastAt = now;

  int a = blocks[0].count;
  int b = blocks[1].count;
  int total = a + b;
  int free12 = BLOCK_CAP * 2 - total;

  char line[40];
  char counts[40];

  snprintf(counts, sizeof counts, "A:%d/%d B:%d/%d",
           a, BLOCK_CAP, b, BLOCK_CAP);

  switch (pickScreen(now)) {
    case SCR_NORMAL:
      lcdSet(0, "SMART PARKING");

      snprintf(line, sizeof line, "A: %d/%d Free: %d",
               a, BLOCK_CAP, BLOCK_CAP - a);
      lcdSet(1, line);

      snprintf(line, sizeof line, "B: %d/%d Free: %d",
               b, BLOCK_CAP, BLOCK_CAP - b);
      lcdSet(2, line);

      if (free12 <= 0) {
        lcdSet(3, "PARKING FULL");
      } else {
        snprintf(line, sizeof line, "Available: %d/%d",
                 free12, BLOCK_CAP * 2);
        lcdSet(3, line);
      }
      break;

    case SCR_RECOVERY:
      lcdSet(0, "SYSTEM RECOVERY");
      lcdSet(1, "Last known counts:");
      lcdSet(2, counts);
      lcdSet(3, "Sensors starting...");
      break;

    case SCR_COUNTER_ERROR:
      lcdSet(0, "COUNTER DATA ERROR");
      lcdSet(1, "Counting is locked");
      lcdSet(2, "Set A=n and B=n");
      lcdSet(3, "Or send R to reset");
      break;

    case SCR_SENSOR_FAULT: {
      uint8_t n = faultCount();
      int idx = nthFault((uint8_t)((now / LCD_PAGE_MS) % n));

      if (idx < 0) break;

      if (n > 1) {
        snprintf(line, sizeof line, "SENSOR WARNING %d/%d",
                 (int)((now / LCD_PAGE_MS) % n) + 1, n);
        lcdSet(0, line);
      } else {
        lcdSet(0, "SENSOR WARNING");
      }

      lcdSet(1, LCD_NAME[idx]);

      snprintf(line, sizeof line, "Fault: %s",
               reasonShort(sensors[idx].reason));
      lcdSet(2, line);

      snprintf(line, sizeof line, "A:%d B:%d Free:%d",
               a, b, free12);
      lcdSet(3, line);
      break;
    }

    case SCR_ENTRY_DETECTED:
      lcdSet(0, "ENTRY DETECTED");
      lcdSet(1, "Wait exit sensor...");
      lcdSet(2, "Servo: OPEN");
      lcdSet(3, counts);
      break;

    case SCR_EXIT_DETECTED:
      lcdSet(0, "EXIT DETECTED");
      lcdSet(1, "Wait entrance sens.");
      lcdSet(2, "Servo: OPEN");
      lcdSet(3, counts);
      break;

    case SCR_ENTRY_WAITING: {
      uint32_t waiting = (now - entryPresentSince) / 1000UL;
      lcdSet(0, "CAR WAITING");
      lcdSet(1, "Entrance sensor");
      lcdSet(2, "Gate: OPEN");
      snprintf(line, sizeof line, "Waiting: %lu sec",
               (unsigned long)waiting);
      lcdSet(3, line);
      break;
    }

    case SCR_ENTRY_PASSED: {
      uint32_t left = entryWatchUntil > now
                        ? (entryWatchUntil - now + 999) / 1000
                        : 0;

      lcdSet(0, "ENTRY PASSED");
      lcdSet(1, "Checking blocks...");

      snprintf(line, sizeof line, "Time left: %lu sec",
               (unsigned long)left);
      lcdSet(2, line);

      lcdSet(3, counts);
      break;
    }

    case SCR_CAR_ENTERED:
    case SCR_CAR_EXITED:
      lcdSet(0, lcdEvent == 1 ? "CAR ENTERED" : "CAR EXITED");

      snprintf(line, sizeof line, "BLOCK A: %d/%d", a, BLOCK_CAP);
      lcdSet(1, line);

      snprintf(line, sizeof line, "BLOCK B: %d/%d", b, BLOCK_CAP);
      lcdSet(2, line);

      snprintf(line, sizeof line, "Available: %d/%d",
               free12, BLOCK_CAP * 2);
      lcdSet(3, line);
      break;

    case SCR_BLOCK_FULL:
      snprintf(line, sizeof line, "BLOCK %c FULL!",
               lcdEventBlock == 0 ? 'A' : 'B');
      lcdSet(0, line);

      lcdSet(1, "Car not counted");

      snprintf(line, sizeof line, "A:%d/%d B:%d/%d",
               a, BLOCK_CAP, b, BLOCK_CAP);
      lcdSet(2, line);

      lcdSet(3, "Check car position");
      break;

    case SCR_ENTRY_NOT_COMPLETED:
      lcdSet(0, "CAR NOT IN ANY BLOCK");
      lcdSet(1, "No block entry found");

      snprintf(line, sizeof line, "A:%d B:%d Free:%d",
               a, b, free12);
      lcdSet(2, line);

      lcdSet(3, "Check car position");
      break;
  }

  for (uint8_t r = 0; r < LCD_ROWS; r++) {
    if (strcmp(lcdWant[r], lcdShown[r]) != 0) {
      lcd->setCursor(0, r);
      lcd->print(lcdWant[r]);
      strcpy(lcdShown[r], lcdWant[r]);
      break;
    }
  }
}

#include "esp32_link.h"

// ---------------- Arduino entry points ----------------
uint8_t readSlot = 0;
uint32_t lastReadAt = 0;

void setup() {
  Serial.begin(115200);

  for (uint8_t i = 0; i < S_COUNT; i++) {
    pinMode(sensors[i].trig, OUTPUT);
    digitalWrite(sensors[i].trig, LOW);
    pinMode(sensors[i].echo, INPUT);
  }

  pinMode(GREEN_LED_PIN, OUTPUT);
  pinMode(RED_LED_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);

  digitalWrite(GREEN_LED_PIN, HIGH);
  digitalWrite(RED_LED_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);

  gateServo.attach(SERVO_PIN);
  gateServo.write(CLOSE_ANGLE);

  loadCounts();
  lcdBegin();
  linkBegin();

  recoveryUntil = millis() + RECOVERY_MS;

  Serial.println("Smart Parking System started - SYSTEM RECOVERY");
  printStatus();
}

void loop() {
  uint32_t now = millis();

  handleSerial(now);

  if (now - lastReadAt >= SENSOR_GAP_MS) {
    updateSensor(sensors[READ_ORDER[readSlot]], millis());

    readSlot = (readSlot + 1) % READ_SLOTS;

    now = millis();
    lastReadAt = now;
  }

  updateRecovery(now);

  if (!recovering) {
    updateGate(now);
    updateBlock(blocks[0], now);
    updateBlock(blocks[1], now);
    updateEntryWatch(now);
  }

  reportFaults(now);
  updateFaultBuzzer(now);
  updateIndicators(now);
  linkApply(now);
  updateLcd(now);

  if (statusDirty || now - lastStatusAt >= STATUS_EVERY_MS) {
    statusDirty = false;
    lastStatusAt = now;
    printStatus();
  }
}
