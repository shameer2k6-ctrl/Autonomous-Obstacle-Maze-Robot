/* G1: working L-shape Turn Fix + MPU6500 angle-controlled ticks.
   No encoders, PID, odometry, heading rollback, or V4 state machine.
   Original timed turning remains available via USE_GYRO=false.
   Gyro Z axis must be perpendicular to the floor. Keep still at startup.
   Required external library: VL53L0X by Pololu.
   Serial Monitor: 9600 baud.
   Test with wheels raised, then supervised on a clear floor.
*/
#include <Wire.h>
#include <math.h>
#include <VL53L0X.h>

// ================= MOTORS (L298N) =================
const byte ENA=5, IN1=2, IN2=3;
const byte ENB=6, IN3=4, IN4=7;
const bool REVERSE_LEFT=true, REVERSE_RIGHT=true;
const int MOTOR_SPEED=190;
const int SLOW_SPEED=150;
// Swap the logical left/right commands, not the electrical polarity.
const bool SWAP_MOTOR_SIDES=true;

// ================= SENSORS =================
VL53L0X leftTOF, rightTOF;
#define TCAADDR 0x70
const byte LEFT_CHANNEL=0, RIGHT_CHANNEL=1;
const byte FRONT_TRIG=8, FRONT_ECHO=9;
const byte BACK_TRIG=11, BACK_ECHO=10;
#define LEFT_IR_PIN A2
#define RIGHT_IR_PIN A3
// true = separate pins. false = shared front D9, rear D10;
// shared wiring requires a protective series resistor on Echo.
const bool SEPARATE_ULTRASONIC_PINS=true;

// ================= ORIGINAL SETTINGS =================
#define FRONT_LIMIT 22       // cm, stop threshold
#define SIDE_AVOID_LIMIT 150 // mm, side avoidance threshold
const int FRONT_SLOW=35;     // cm, slow approach threshold
const int FRONT_TURN_CLEAR=25; // cm, clearance to end active turn
const int BACK_CLEAR=25;     // cm, measured clearance before reversing
const bool ORIGINAL_NO_ECHO_FALLBACK=false;
// true preserves original front no-echo -> 100 cm behavior.
// A missing echo does NOT prove clearance. Set false for conservative testing.
const unsigned long PING_GAP_MS=60;

// ================= G1 GYRO SETTINGS =================
const bool USE_GYRO=true;            // false = exact original timed turns
const byte GYRO_CHANNEL=2, GYRO_ADDR=0x68;
const int GYRO_SIGN=-1;              // right positive if Z points up; logging only
const float TURN_TICK_DEG=10.0f;     // approximate angle per powered tick
const int TURN_SPEED=190;
const unsigned long TURN_PAUSE_MS=80;
const unsigned long MAX_TICK_TIME_MS=350;
const byte MAX_TICKS_PER_TURN=4;     // scan between ticks; original time budget also applies
const unsigned long GYRO_SAMPLE_MS=5;
bool gyroOK=false;
float gyroBias=0.0f;
int lastDirection=1;
int trapCounter=0;
unsigned long irBypassTimer=0, lastPing=0;
bool frontNoEcho=false;
int currentLeft=0, currentRight=0;

// Explicit prototypes for Arduino / C++.
void tcaSelect(uint8_t channel);
void motorSide(byte en, byte inA, byte inB, int pwm);
void motors(int left, int right);
void stopRobot();
void moveForward();
void reverseRobot();
void minorLeftCorrection();
void minorRightCorrection();
void turnLeftActive(int durationMS);
void turnRightActive(int durationMS);
void activeTurn(int direction, int durationMS);
void timedActiveTurn(int direction, int durationMS);
bool selectGyro();
bool gyroWrite(byte reg, byte value);
bool gyroRead(byte reg, byte *data, byte count);
bool gyroRate(float &rate);
bool initGyro();
bool gyroTick(int direction, unsigned long limit, unsigned long &poweredMs);
int getDistance();
int getBackDistance();
int readUltrasonic(byte trig, byte echo);
bool readSides(int &leftDist, int &rightDist);

void tcaSelect(uint8_t channel) {
  Wire.beginTransmission(TCAADDR);
  Wire.write((uint8_t)(1 << channel));
  Wire.endTransmission();
}

void setup() {
  Serial.begin(9600);
  pinMode(ENA,OUTPUT); pinMode(ENB,OUTPUT);
  pinMode(IN1,OUTPUT); pinMode(IN2,OUTPUT);
  pinMode(IN3,OUTPUT); pinMode(IN4,OUTPUT);
  stopRobot();
  Wire.begin();
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(25000UL,true);
#endif
  if (SEPARATE_ULTRASONIC_PINS) {
    pinMode(FRONT_TRIG,OUTPUT); digitalWrite(FRONT_TRIG,LOW);
    pinMode(BACK_TRIG,OUTPUT); digitalWrite(BACK_TRIG,LOW);
  }
  pinMode(FRONT_ECHO,INPUT);
  pinMode(BACK_ECHO,INPUT);
  pinMode(LEFT_IR_PIN,INPUT);
  pinMode(RIGHT_IR_PIN,INPUT);

  tcaSelect(LEFT_CHANNEL);
  leftTOF.setTimeout(150);
  if (!leftTOF.init()) {
    Serial.println(F("LEFT TOF FAIL CH0"));
    while (1) { stopRobot(); delay(100); }
  }
  leftTOF.setTimeout(75);
  tcaSelect(RIGHT_CHANNEL);
  rightTOF.setTimeout(150);
  if (!rightTOF.init()) {
    Serial.println(F("RIGHT TOF FAIL CH1"));
    while (1) { stopRobot(); delay(100); }
  }
  rightTOF.setTimeout(75);
  if (USE_GYRO) {
    gyroOK=initGyro();
    if (!gyroOK) Serial.println(F("GYRO UNAVAILABLE: original timed turns"));
  } else Serial.println(F("GYRO DISABLED: original timed turns"));
  Serial.println(F("G1 L-SHAPE LOGIC READY"));
  delay(500);
}

void loop() {
  int leftIR=digitalRead(LEFT_IR_PIN);
  int rightIR=digitalRead(RIGHT_IR_PIN);

  int frontDist=getDistance(); // cm
  // Stop immediately on a close or unknown front measurement, before ToF reads.
  if (frontDist<0 || frontDist<=FRONT_LIMIT) stopRobot();
  else if (frontDist<=FRONT_SLOW && currentLeft>0 && currentRight>0) motors(SLOW_SPEED,SLOW_SPEED);

  // ================= SIDE IR PROTECTION (front obstacle has priority) =================
  if (frontDist>FRONT_LIMIT && (long)(millis()-irBypassTimer)>=0) {
    if (leftIR==LOW && rightIR==HIGH) {
      minorRightCorrection();
      irBypassTimer=millis()+400;
      return;
    }
    if (rightIR==LOW && leftIR==HIGH) {
      minorLeftCorrection();
      irBypassTimer=millis()+400;
      return;
    }
  }

  int leftDist, rightDist;      // mm
  if (!readSides(leftDist,rightDist)) { stopRobot(); return; }
  Serial.print(F("F="));
  if (frontNoEcho) Serial.print(F("NO_ECHO/"));
  Serial.print(frontDist);
  Serial.print(F(" | L=")); Serial.print(leftDist);
  Serial.print(F(" | R=")); Serial.print(rightDist);
  Serial.print(F(" | IR L/R=")); Serial.print(leftIR); Serial.print('/'); Serial.println(rightIR);
  if (frontDist<0) { stopRobot(); return; }

  // ================= OPEN AREA / EXIT GATE DETECTION =================
  // Original branch retained; use the actual front limit rather than 20 cm.
  if (leftDist>500 && rightDist>500 && frontDist>FRONT_LIMIT) {
    trapCounter=0;
    if (frontDist<=FRONT_SLOW) motors(SLOW_SPEED,SLOW_SPEED);
    else moveForward();
    return;
  }

  // ================= SIDE TOF OBSTACLE CHECK =================
  if (frontDist>FRONT_LIMIT && leftDist<SIDE_AVOID_LIMIT && rightDist>(SIDE_AVOID_LIMIT+100)) {
    stopRobot(); delay(15);
    turnRightActive(320);
    return;
  }
  if (frontDist>FRONT_LIMIT && rightDist<SIDE_AVOID_LIMIT && leftDist>(SIDE_AVOID_LIMIT+100)) {
    stopRobot(); delay(15);
    turnLeftActive(320);
    return;
  }

  // ================= FRONT OBSTACLE CHECK =================
  if (frontDist>0 && frontDist<=FRONT_LIMIT) {
    stopRobot(); delay(20);
    trapCounter++;

    // Original recovery sequence: short reverse, then right turn.
    // Rear ultrasonic substitutes for the original rear IR sensor.
    if (trapCounter>=4) {
      stopRobot(); delay(15);
      int bCheck=getBackDistance();
      Serial.print(F("RECOVERY | B=")); Serial.println(bCheck);
      if (bCheck>BACK_CLEAR) {
        reverseRobot(); delay(70);
        stopRobot(); delay(15);
      } else {
        stopRobot();
      }
      turnRightActive(500);
      stopRobot(); delay(15);
      trapCounter=0;
      return;
    }

    int diff=abs(leftDist-rightDist);
    int turnTime;
    if (diff<150) turnTime=320;
    else if (diff<400) turnTime=420;
    else turnTime=520;

    if (leftDist>rightDist) {
      turnLeftActive(turnTime);
      lastDirection=-1;
    } else if (rightDist>leftDist) {
      turnRightActive(turnTime);
      lastDirection=1;
    } else {
      if (lastDirection==1) {
        turnLeftActive(380); lastDirection=-1;
      } else {
        turnRightActive(380); lastDirection=1;
      }
    }
    return;
  }
  trapCounter=0;
  if (frontDist<=FRONT_SLOW) motors(SLOW_SPEED,SLOW_SPEED);
  else moveForward();
}

// ================= ULTRASONIC =================
int readUltrasonic(byte trig, byte echo) {
  while (millis()-lastPing<PING_GAP_MS) delay(1);
  byte outputPin=SEPARATE_ULTRASONIC_PINS?trig:echo;
  pinMode(outputPin,OUTPUT);
  digitalWrite(outputPin,LOW); delayMicroseconds(2);
  digitalWrite(outputPin,HIGH); delayMicroseconds(10);
  digitalWrite(outputPin,LOW);
  if (!SEPARATE_ULTRASONIC_PINS) pinMode(echo,INPUT);
  lastPing=millis();
  unsigned long duration=pulseIn(echo,HIGH,25000UL);
  if (!duration) return -1;
  int distance=(int)(duration*0.034f/2.0f);
  if (distance>400) return -1;
  return max(1,distance);
}
int getDistance() {
  int distance=readUltrasonic(FRONT_TRIG,FRONT_ECHO);
  frontNoEcho=(distance<0);
  if (frontNoEcho && ORIGINAL_NO_ECHO_FALLBACK) return 100;
  return distance;
}
int getBackDistance() {
  // No echo is unknown at the rear, never permission to reverse.
  return readUltrasonic(BACK_TRIG,BACK_ECHO);
}

bool readSides(int &leftDist,int &rightDist) {
  tcaSelect(LEFT_CHANNEL);
  uint16_t l=leftTOF.readRangeSingleMillimeters();
  if (leftTOF.timeoutOccurred()) {
    stopRobot(); Serial.println(F("LEFT TOF TIMEOUT")); return false;
  }
  tcaSelect(RIGHT_CHANNEL);
  uint16_t r=rightTOF.readRangeSingleMillimeters();
  if (rightTOF.timeoutOccurred()) {
    stopRobot(); Serial.println(F("RIGHT TOF TIMEOUT")); return false;
  }
  leftDist=(l==0 || l>8000)?1500:(int)l;
  rightDist=(r==0 || r>8000)?1500:(int)r;
  return true;
}

// ================= L298N MOTORS =================
// Positive logical PWM = forward, negative = reverse, zero = coast.
void motorSide(byte en,byte inA,byte inB,int pwm) {
  analogWrite(en,0);
  digitalWrite(inA,pwm>0?HIGH:LOW);
  digitalWrite(inB,pwm<0?HIGH:LOW);
  analogWrite(en,abs(pwm));
}
void motors(int left,int right) {
  if (SWAP_MOTOR_SIDES) { int temp=left; left=right; right=temp; }
  if (left!=currentLeft) {
    motorSide(ENA,IN1,IN2,REVERSE_LEFT?-left:left);
    currentLeft=left;
  }
  if (right!=currentRight) {
    motorSide(ENB,IN3,IN4,REVERSE_RIGHT?-right:right);
    currentRight=right;
  }
}
void moveForward() { motors(MOTOR_SPEED,MOTOR_SPEED); }
void reverseRobot() { motors(-MOTOR_SPEED,-MOTOR_SPEED); }
void stopRobot() {
  analogWrite(ENA,0); analogWrite(ENB,0);
  digitalWrite(IN1,LOW); digitalWrite(IN2,LOW);
  digitalWrite(IN3,LOW); digitalWrite(IN4,LOW);
  currentLeft=0; currentRight=0;
}

// ================= MINOR IR CORRECTIONS =================
void minorLeftCorrection() {
  Serial.println(F("IR: TURN LEFT"));
  motors(-MOTOR_SPEED,MOTOR_SPEED); delay(60); stopRobot();
}
void minorRightCorrection() {
  Serial.println(F("IR: TURN RIGHT"));
  motors(MOTOR_SPEED,-MOTOR_SPEED); delay(60); stopRobot();
}

// ================= ORIGINAL ACTIVE SENSING TURNS =================
void turnLeftActive(int durationMS) { activeTurn(-1,durationMS); }
void turnRightActive(int durationMS) { activeTurn(1,durationMS); }
void timedActiveTurn(int direction,int durationMS) {
  Serial.println(direction>0?F("TURN RIGHT"):F("TURN LEFT"));
  motors(direction*MOTOR_SPEED,-direction*MOTOR_SPEED);
  unsigned long startTime=millis();
  while (millis()-startTime<(unsigned long)durationMS) {
    int fDist=getDistance();
    int lDist,rDist;
    if (!readSides(lDist,rDist)) break;
    if (fDist<0) break;
    // Original early-exit conditions intentionally retained.
    if (fDist>FRONT_TURN_CLEAR && (lDist>300 || rDist>300)) break;
    if (fDist<15 || lDist<50 || rDist<50) break;
    delay(10);
  }
  stopRobot();
}


// ================= G1: MPU6500 / MPU6050 =================
// All gyro transactions occur on CH2; each ToF read selects its own channel.
// No additional MPU library needed. Z angular rate at +/-250 deg/s (131 LSB/deg/s).
bool selectGyro() {
  Wire.beginTransmission(TCAADDR);
  Wire.write((uint8_t)(1U<<GYRO_CHANNEL));
  return Wire.endTransmission()==0;
}
bool gyroWrite(byte reg,byte value) {
  Wire.beginTransmission(GYRO_ADDR);
  Wire.write(reg); Wire.write(value);
  return Wire.endTransmission()==0;
}
bool gyroRead(byte reg,byte *data,byte count) {
  Wire.beginTransmission(GYRO_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false)!=0) return false;
  if (Wire.requestFrom((uint8_t)GYRO_ADDR,(uint8_t)count)!=count) return false;
  for (byte i=0;i<count;i++) {
    if (!Wire.available()) return false;
    data[i]=(byte)Wire.read();
  }
  return true;
}
bool gyroRate(float &rate) {
  byte data[2];
  if (!gyroRead(0x47,data,2)) return false;
  int16_t raw=(int16_t)(((uint16_t)data[0]<<8)|data[1]);
  rate=raw/131.0f;
  return true;
}
bool initGyro() {
  stopRobot();
  if (!selectGyro()) return false;
  byte id;
  if (!gyroRead(0x75,&id,1)) return false;
  Serial.print(F("GYRO WHO_AM_I=0x")); Serial.println(id,HEX);
  if (id!=0x70 && id!=0x68) return false;
  if (!gyroWrite(0x6B,0x01) || !gyroWrite(0x6C,0x00)) return false;
  delay(100);
  if (!gyroWrite(0x1B,0x00) || !gyroWrite(0x1A,0x03) || !gyroWrite(0x19,0x04)) return false;
  Serial.println(F("Keep robot STILL: gyro calibration"));
  delay(300);
  float sum=0.0f;
  for (int i=0;i<400;i++) {
    float rate;
    if (!gyroRate(rate)) return false;
    sum+=rate;
    delay(GYRO_SAMPLE_MS);
  }
  gyroBias=sum/400.0f;
  Serial.print(F("GYRO OK, bias deg/s=")); Serial.println(gyroBias,3);
  return true;
}

// A bounded motor pulse. Measure only the local change in angle;
// no continuous global yaw, no heading hold, no encoder requirements.
// Sensor measurements are made with the motors stopped between pulses.
bool gyroTick(int direction,unsigned long limit,unsigned long &poweredMs) {
  poweredMs=0;
  stopRobot();
  float raw;
  if (!selectGyro() || !gyroRate(raw)) return false;
  float previous=GYRO_SIGN*(raw-gyroBias), angle=0.0f;
  unsigned long previousUs=micros();
  unsigned long start=millis();
  motors(direction*TURN_SPEED,-direction*TURN_SPEED);
  bool ok=true;
  while (millis()-start<limit && fabs(angle)<TURN_TICK_DEG) {
    delay(GYRO_SAMPLE_MS);
    if (millis()-start>=limit) break;
    if (!gyroRate(raw)) { ok=false; break; }
    unsigned long now=micros();
    float rate=GYRO_SIGN*(raw-gyroBias);
    angle+=0.5f*(previous+rate)*(now-previousUs)*0.000001f;
    previousUs=now; previous=rate;
  }
  stopRobot();
  poweredMs=millis()-start;
  // Include coasting angle during the settling pause for diagnostics.
  float poweredAngle=angle;
  unsigned long pauseStart=millis();
  while (ok && millis()-pauseStart<TURN_PAUSE_MS) {
    delay(GYRO_SAMPLE_MS);
    if (!gyroRate(raw)) { ok=false; break; }
    unsigned long now=micros();
    float rate=GYRO_SIGN*(raw-gyroBias);
    angle+=0.5f*(previous+rate)*(now-previousUs)*0.000001f;
    previousUs=now; previous=rate;
  }
  Serial.print(direction>0?F("TICK RIGHT"):F("TICK LEFT"));
  Serial.print(F(" | angle=")); Serial.print(poweredAngle,1);
  Serial.print(F(" | settled=")); Serial.print(angle,1);
  Serial.print(F(" | ms=")); Serial.println(poweredMs);
  if (!ok) return false;
  if (fabs(poweredAngle)<2.0f) Serial.println(F("LOW TURN ANGLE: check mounting or movement"));
  if (direction*angle<-2.0f) Serial.println(F("GYRO SIGN: change GYRO_SIGN if physical turn is correct"));
  return true;
}

// Only this active-turn routine changes the working navigation algorithm.
// Same original turn time budget, same direction choice, same exit checks.
void activeTurn(int direction,int durationMS) {
  if (!gyroOK) { timedActiveTurn(direction,durationMS); return; }
  unsigned long remaining=(unsigned long)durationMS;
  for (byte tick=0;tick<MAX_TICKS_PER_TURN && remaining>0;tick++) {
    unsigned long used=0;
    unsigned long limit=min(remaining,MAX_TICK_TIME_MS);
    if (!gyroTick(direction,limit,used)) {
      stopRobot(); gyroOK=false;
      Serial.println(F("GYRO READ FAILED: timed turns from next loop"));
      return; // rescan before issuing another movement
    }
    remaining=(used>=remaining)?0:remaining-used;
    int fDist=getDistance();
    int lDist,rDist;
    if (!readSides(lDist,rDist)) break;
    Serial.print(F("TICK SCAN F=")); Serial.print(fDist);
    Serial.print(F(" L=")); Serial.print(lDist);
    Serial.print(F(" R=")); Serial.println(rDist);
    // Preserve the tested original conditions, now evaluated between ticks.
    if (fDist<0) break;
    if (fDist>FRONT_TURN_CLEAR && (lDist>300 || rDist>300)) break;
    if (fDist<15 || lDist<50 || rDist<50) break;
  }
  stopRobot();
}
