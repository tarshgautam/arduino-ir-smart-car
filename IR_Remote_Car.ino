/*
  ================================================================
         IR REMOTE CONTROLLED CAR  —  ARDUINO MEGA
         Speed 1-10  |  Horn  |  Headlights  |  Indicators
                     |  Laser |  Beeps
  ================================================================

  LIBRARIES REQUIRED  (Sketch → Include Library → Manage Libraries)
    1. AFMotor   by Adafruit
    2. IRremote  by Arduino-IRremote  (shirriff)

  ================================================================
  PIN REFERENCE TABLE
  ================================================================

  PIN   | COMPONENT                      | WIRING NOTE
  ------|--------------------------------|-----------------------------
  2     | IR Receiver  DATA              | VCC → 5V   GND → GND
  24    | Active Buzzer  (+)             | (–) → GND
  26    | Left  Headlight LED  (+)       | 220Ω → GND
  28    | Right Headlight LED  (+)       | 220Ω → GND
  30    | Left  Turn Indicator LED  (+)  | 220Ω → GND
  32    | Right Turn Indicator LED  (+)  | 220Ω → GND
  34    | Laser Module  signal (S)       | VCC → 5V   GND → GND

  MOTOR SHIELD — NEVER USE THESE PINS FOR ANYTHING ELSE:
    3, 4, 7, 8, 11, 12

  ================================================================
  MOTOR SHIELD TERMINALS
  ================================================================
  M1  →  Left  Front Motor
  M2  →  Left  Rear  Motor
  M3  →  Right Front Motor
  M4  →  Right Rear  Motor

  ================================================================
  SPEED LEVELS  1 – 10
  ================================================================
  Levels 1–9  →  evenly spaced via map()   PWM 25 → 200
  Level 10    →  hard jump to 255          TURBO (big gap on purpose)

   1=25   2=47   3=69   4=91   5=112
   6=134  7=156  8=178  9=200  10=255

  ================================================================
  TURN BEHAVIOUR
  ================================================================
  Tank spin — both sides counter-rotate (left side backward,
  right side forward for LEFT turn, and vice versa for RIGHT).
  turnSpeed is fixed at the top and stays constant regardless
  of the current speed level so turns are always predictable.

  ================================================================
  BEEP RULES
  ================================================================
  Speed change (normal)   →  1 short beep
  Reached level 10        →  double beep  (fired once, on arrival)
  Already at max, VOL+    →  double beep
  Reached level 1         →  double beep  (fired once, on arrival)
  Already at min, VOL-    →  double beep
  Laser toggle            →  1 short beep
  Startup                 →  double beep  (system alive)
  Horn (OK held)          →  continuous buzz until released

  VOL and LASER buttons only respond to the FIRST press, not
  to repeat signals — this is what was causing double beeps before.

  ================================================================
  REMOTE BUTTON MAP
  ================================================================
  UP       →  Move Forward      (hold = keep moving)
  DOWN     →  Move Backward     (hold = keep moving)
  LEFT     →  Tank spin left     (hold = keep turning)
  RIGHT    →  Tank spin right    (hold = keep turning)
  OK       →  Horn              (hold = buzz, release = off)
  VOL+     →  Speed UP          (first press only)
  VOL-     →  Speed DOWN        (first press only)
  LASER    →  Toggle Laser      (first press only)
  ================================================================
*/

#include <AFMotor.h>
#include <IRremote.h>

// ================================================================
//  REMOTE DEC CODES
// ================================================================

#define BTN_UP        6621615UL
#define BTN_DOWN      15008175UL
#define BTN_LEFT      9766575UL
#define BTN_RIGHT     1380015UL
#define BTN_OK        13632255UL
#define BTN_VOL_UP    724815UL
#define BTN_VOL_DOWN  9111375UL
#define BTN_LASER     11208015UL

// ================================================================
//  PIN DEFINITIONS
// ================================================================

#define IR_PIN      2
#define BUZZER_PIN  24
#define LED_L       26
#define LED_R       28
#define IND_L       30
#define IND_R       32
#define LASER_PIN   34

// ================================================================
//  MOTORS
// ================================================================

AF_DCMotor Mot1(1, MOTOR12_1KHZ);   // Left  Front
AF_DCMotor Mot2(2, MOTOR12_1KHZ);   // Left  Rear
AF_DCMotor Mot3(3, MOTOR34_1KHZ);   // Right Front
AF_DCMotor Mot4(4, MOTOR34_1KHZ);   // Right Rear

// ================================================================
//  DIRECTION ENUM
// ================================================================

enum CarDirection : byte {
  DIR_STOP,
  DIR_FORWARD,
  DIR_BACKWARD,
  DIR_LEFT,
  DIR_RIGHT
};

// ================================================================
//  CONSTANTS
// ================================================================

const byte turnSpeed    = 250;    // PWM for tank spin — tweak this to taste
#define STOP_TIMEOUT    400UL     // ms with no IR signal before auto-stop
#define HORN_TIMEOUT    300UL     // ms with no IR signal before horn off
#define BLINK_INTERVAL  300UL     // ms per indicator blink half-cycle

// ================================================================
//  STATE VARIABLES
// ================================================================

byte          speedLevel = 5;
bool          laserOn    = false;
bool          hornActive = false;
CarDirection  carDir     = DIR_STOP;

unsigned long lastIRTime = 0UL;
unsigned long lastBlink  = 0UL;
bool          blinkState = false;
CarDirection  prevDir    = DIR_STOP;   // tracks last direction to detect turn-to-turn switches

// ================================================================
//  SPEED FUNCTION
//  Levels 1–9  →  map() evenly  25 → 200
//  Level 10    →  hard 255  (TURBO gap intentional)
// ================================================================

int getMotorPWM(byte level) {
  if (level <= 1)  return 25;
  if (level >= 10) return 255;
  return (int)map((long)level, 1L, 9L, 25L, 200L);
}

// ================================================================
//  BEEP FUNCTIONS  (simple blocking — fine for non-driving moments)
//  Horn check inside ensures buzzer is never double-driven.
// ================================================================

void beepShort() {
  if (hornActive) return;
  digitalWrite(BUZZER_PIN, HIGH);
  delay(70);
  digitalWrite(BUZZER_PIN, LOW);
}

void beepDouble() {
  if (hornActive) return;
  digitalWrite(BUZZER_PIN, HIGH); delay(100);
  digitalWrite(BUZZER_PIN, LOW);  delay(80);
  digitalWrite(BUZZER_PIN, HIGH); delay(100);
  digitalWrite(BUZZER_PIN, LOW);
}

// ================================================================
//  MOTOR HELPERS
// ================================================================

// Set speed on all four motors
void setAllSpeed(int pwm) {
  Mot1.setSpeed(pwm);
  Mot2.setSpeed(pwm);
  Mot3.setSpeed(pwm);
  Mot4.setSpeed(pwm);
}

void releaseAllMotors() {
  Mot1.run(RELEASE);
  Mot2.run(RELEASE);
  Mot3.run(RELEASE);
  Mot4.run(RELEASE);
}

// ================================================================
//  MOVEMENT FUNCTIONS
// ================================================================

void moveForward() {
  setAllSpeed(getMotorPWM(speedLevel));
  Mot1.run(FORWARD);
  Mot2.run(FORWARD);
  Mot3.run(FORWARD);
  Mot4.run(FORWARD);
  carDir = DIR_FORWARD;
}

void moveBackward() {
  setAllSpeed(getMotorPWM(speedLevel));
  Mot1.run(BACKWARD);
  Mot2.run(BACKWARD);
  Mot3.run(BACKWARD);
  Mot4.run(BACKWARD);
  carDir = DIR_BACKWARD;
}

// Tank spin LEFT — left side backward, right side forward
void turnLeft() {
  Mot1.setSpeed(turnSpeed);
  Mot2.setSpeed(turnSpeed);
  Mot3.setSpeed(turnSpeed);
  Mot4.setSpeed(turnSpeed);
  Mot1.run(BACKWARD);
  Mot2.run(BACKWARD);
  Mot3.run(FORWARD);
  Mot4.run(FORWARD);
  carDir = DIR_LEFT;
}

// Tank spin RIGHT — left side forward, right side backward
void turnRight() {
  Mot1.setSpeed(turnSpeed);
  Mot2.setSpeed(turnSpeed);
  Mot3.setSpeed(turnSpeed);
  Mot4.setSpeed(turnSpeed);
  Mot1.run(FORWARD);
  Mot2.run(FORWARD);
  Mot3.run(BACKWARD);
  Mot4.run(BACKWARD);
  carDir = DIR_RIGHT;
}

void stopCar() {
  releaseAllMotors();
  carDir = DIR_STOP;
}

// ================================================================
//  HEADLIGHTS  +  AUTO TURN INDICATORS
// ================================================================

void handleLights(unsigned long now) {
  // Headlights always on
  digitalWrite(LED_L, HIGH);
  digitalWrite(LED_R, HIGH);

  // If the turn direction just flipped (LEFT→RIGHT or RIGHT→LEFT directly),
  // reset the blink cycle so the new indicator starts cleanly from OFF.
  if ((carDir == DIR_LEFT  && prevDir == DIR_RIGHT) ||
      (carDir == DIR_RIGHT && prevDir == DIR_LEFT)) {
    blinkState = false;
    lastBlink  = now;
  }
  prevDir = carDir;

  if (carDir == DIR_LEFT) {
    if (now - lastBlink >= BLINK_INTERVAL) {
      blinkState = !blinkState;
      lastBlink  = now;
    }
    digitalWrite(IND_L, blinkState ? HIGH : LOW);
    digitalWrite(IND_R, LOW);

  } else if (carDir == DIR_RIGHT) {
    if (now - lastBlink >= BLINK_INTERVAL) {
      blinkState = !blinkState;
      lastBlink  = now;
    }
    digitalWrite(IND_L, LOW);
    digitalWrite(IND_R, blinkState ? HIGH : LOW);

  } else {
    // Straight or stopped — both indicators off, blink state reset
    digitalWrite(IND_L, LOW);
    digitalWrite(IND_R, LOW);
    blinkState = false;
  }
}

// ================================================================
//  SETUP
// ================================================================

void setup() {
  Serial.begin(9600);

  IrReceiver.begin(IR_PIN, DISABLE_LED_FEEDBACK);

  pinMode(BUZZER_PIN, OUTPUT); digitalWrite(BUZZER_PIN, LOW);
  pinMode(LASER_PIN,  OUTPUT); digitalWrite(LASER_PIN,  LOW);
  pinMode(LED_L, OUTPUT);      digitalWrite(LED_L, LOW);
  pinMode(LED_R, OUTPUT);      digitalWrite(LED_R, LOW);
  pinMode(IND_L, OUTPUT);      digitalWrite(IND_L, LOW);
  pinMode(IND_R, OUTPUT);      digitalWrite(IND_R, LOW);

  // Startup double-beep — system alive
  beepDouble();

  Serial.println(F("================================================"));
  Serial.println(F("      IR Remote Car  —  System Ready!           "));
  Serial.println(F("================================================"));
  Serial.print  (F(" Speed Level  : ")); Serial.println(speedLevel);
  Serial.print  (F(" Motor PWM    : ")); Serial.println(getMotorPWM(speedLevel));
  Serial.println(F(" Laser        : OFF"));
  Serial.println(F("================================================"));
}

// ================================================================
//  LOOP
// ================================================================

void loop() {

  unsigned long now = millis();

  // --- HORN AUTO-OFF -------------------------------------------
  // Remote sends a repeat signal ~every 100ms while held.
  // If nothing arrives for 300ms, button was released.
  if (hornActive && (now - lastIRTime > HORN_TIMEOUT)) {
    hornActive = false;
    digitalWrite(BUZZER_PIN, LOW);
  }

  // --- AUTO-STOP -----------------------------------------------
  // Same repeat-signal logic — 400ms window for movement buttons.
  if (carDir != DIR_STOP && (now - lastIRTime > STOP_TIMEOUT)) {
    stopCar();
  }

  // --- LIGHTS --------------------------------------------------
  handleLights(now);

  // --- IR RECEIVE ----------------------------------------------
  if (IrReceiver.decode()) {

    // Only process known protocols — discard noise
    if (IrReceiver.decodedIRData.protocol != UNKNOWN) {

      uint32_t code    = IrReceiver.decodedIRData.decodedRawData;
      bool     isRepeat = (IrReceiver.decodedIRData.flags & IRDATA_FLAGS_IS_REPEAT);
      lastIRTime = now;

      // -- MOVEMENT  (repeats are fine — hold button = keep moving)
      if (code == BTN_UP) {
        moveForward();
      }
      else if (code == BTN_DOWN) {
        moveBackward();
      }
      else if (code == BTN_LEFT) {
        turnLeft();
      }
      else if (code == BTN_RIGHT) {
        turnRight();
      }

      // -- HORN  (repeats fine — hold = keep buzzing)
      else if (code == BTN_OK) {
        hornActive = true;
        digitalWrite(BUZZER_PIN, HIGH);
      }

      // -- SPEED UP  (first press only — ignore repeats)
      else if (code == BTN_VOL_UP && !isRepeat) {
        if (speedLevel < 10) {
          speedLevel++;
          // If already driving, apply new speed immediately — don't wait for next button press
          if (carDir == DIR_FORWARD || carDir == DIR_BACKWARD) {
            setAllSpeed(getMotorPWM(speedLevel));
          }
          if (speedLevel == 10) {
            beepDouble();
            Serial.println(F(">>> FULL TURBO!  Level 10 / PWM 255 <<<"));
          } else {
            beepShort();
            Serial.print(F("Speed: ")); Serial.print(speedLevel);
            Serial.print(F("  PWM: ")); Serial.println(getMotorPWM(speedLevel));
          }
        } else {
          beepDouble();   // already at max — warn
          Serial.println(F("Already at MAX (10)!"));
        }
      }

      // -- SPEED DOWN  (first press only — ignore repeats)
      else if (code == BTN_VOL_DOWN && !isRepeat) {
        if (speedLevel > 1) {
          speedLevel--;
          // If already driving, apply new speed immediately — don't wait for next button press
          if (carDir == DIR_FORWARD || carDir == DIR_BACKWARD) {
            setAllSpeed(getMotorPWM(speedLevel));
          }
          if (speedLevel == 1) {
            beepDouble();
            Serial.println(F(">>> CREEP MODE!  Level 1 / PWM 25 <<<"));
          } else {
            beepShort();
            Serial.print(F("Speed: ")); Serial.print(speedLevel);
            Serial.print(F("  PWM: ")); Serial.println(getMotorPWM(speedLevel));
          }
        } else {
          beepDouble();   // already at min — warn
          Serial.println(F("Already at MIN (1)!"));
        }
      }

      // -- LASER TOGGLE  (first press only — ignore repeats)
      else if (code == BTN_LASER && !isRepeat) {
        laserOn = !laserOn;
        digitalWrite(LASER_PIN, laserOn ? HIGH : LOW);
        beepShort();
        Serial.println(laserOn ? F(">>> Laser  ON") : F(">>> Laser OFF"));
      }
    }

    IrReceiver.resume();   // re-arm receiver after every decode
  }
}
