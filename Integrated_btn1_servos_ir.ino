#include <Arduino.h>
#include <SoftwareWire.h>
#include "direction.h"
#include "exploration.h"
#include "map.h"

// button a - D8 (these are temporary)
// button b - D11
const int button_a = 8;
const int button_b = 11;

const int irLeft   = 14;
const int irMid    = 15;
const int irRight  = 16;
const bool blackHigh = true;

// software i2c for motor hat (D9 = SDA, D10 = SCL)
SoftwareWire myWire(9, 10);
const uint8_t HAT_ADDR  = 0x60;
const uint8_t REG_MODE1 = 0x00;
const uint8_t REG_PRE   = 0xFE;
const uint8_t LED0_ON   = 0x06;

const uint8_t M1_PWM = 8,  M1_IN2 = 9,  M1_IN1 = 10;
const uint8_t M2_PWM = 13, M2_IN2 = 12, M2_IN1 = 11;

// speeds & tuned delays (ms)
int cruiseSpd   = 30;
const int fwdSpd      = 35;
const int revSpd      = 51;
const int turnSpd     = 32;

const unsigned long pastJunctionMs  = 1300;
const unsigned long leaveLineMs     = 250;
const unsigned long uturnBlindMs    = 1050;
const unsigned long backupMs        = 750;
const unsigned long turnMaxMs       = 3500;
const unsigned long wiggleMs        = 220;

const int trimL = 0;
const int trimR = 0;

// keeps track of current time for graph edge values
unsigned long nodeStartTime;
// tracks the total time when vehicle is not going straight/is processing data
unsigned long serviceTime;
unsigned long currentTime;
unsigned long edgeTime;

int sensorState = 0;

enum state
{
  idle_a,
  start_a,
  explore_a,
  backtrack_a,
  finish_a,
  calculateRoute_a,
  idle_b,
  start_b,
  solve_b,
  finish_b
};

state currentState = idle_a;


void initializeSensors() {
  pinMode(irLeft, INPUT);
  pinMode(irMid, INPUT);
  pinMode(irRight, INPUT);
}

int isBlack(int pin) {
  int raw = digitalRead(pin);
  return blackHigh ? raw : !raw;
}

// 0 = left and right black, 1 = all white, 2 = middle black, 3 = left black
// 4 = right black, 5 = left and middle black, 6 = middle and right black
// 7 = all black
int getSensorState() {
  int l = isBlack(irLeft);
  int m = isBlack(irMid);
  int r = isBlack(irRight);

  if ( l && !m &&  r) return 0;
  if (!l && !m && !r) return 1;
  if (!l &&  m && !r) return 2;
  if ( l && !m && !r) return 3;
  if (!l && !m &&  r) return 4;
  if ( l &&  m && !r) return 5;
  if (!l &&  m &&  r) return 6;
  return 7;
}


void hatWrite(uint8_t reg, uint8_t val) {
  myWire.beginTransmission(HAT_ADDR);
  myWire.write(reg);
  myWire.write(val);
  myWire.endTransmission();
}

void hatPwm(uint8_t ch, uint16_t on, uint16_t off) {
  myWire.beginTransmission(HAT_ADDR);
  myWire.write(LED0_ON + 4 * ch);
  myWire.write(on & 0xFF);
  myWire.write(on >> 8);
  myWire.write(off & 0xFF);
  myWire.write(off >> 8);
  myWire.endTransmission();
}

void hatPin(uint8_t ch, bool high) {
  if (high) hatPwm(ch, 4096, 0);
  else      hatPwm(ch, 0, 4096);
}

void runChannel(uint8_t pwmCh, uint8_t in1, uint8_t in2, int spd) {
  spd = constrain(spd, -255, 255);
  uint16_t duty = map(abs(spd), 0, 255, 0, 4095);

  if (spd > 0) {
    hatPin(in1, true);
    hatPin(in2, false);
    hatPwm(pwmCh, 0, duty);
  } else if (spd < 0) {
    hatPin(in1, false);
    hatPin(in2, true);
    hatPwm(pwmCh, 0, duty);
  } else {
    hatPin(in1, false);
    hatPin(in2, false);
    hatPwm(pwmCh, 0, 0);
  }
}

void setWheels(int leftSpd, int rightSpd) {
  int lOut = (leftSpd == 0)  ? 0 : (leftSpd  + (leftSpd  > 0 ? trimL : -trimL));
  int rOut = (rightSpd == 0) ? 0 : (rightSpd + (rightSpd > 0 ? trimR : -trimR));

  runChannel(M1_PWM, M1_IN1, M1_IN2, -lOut);
  runChannel(M2_PWM, M2_IN1, M2_IN2, -rOut);
}

void halt() {
  setWheels(0, 0);
}

bool initializeServos() {
  myWire.begin();
  myWire.beginTransmission(HAT_ADDR);
  if (myWire.endTransmission() != 0) return false;

  hatWrite(REG_MODE1, 0x10);
  hatWrite(REG_PRE, 3);
  hatWrite(REG_MODE1, 0xA0);
  delay(5);
  halt();
  return true;
}


void straightenLeft()  { setWheels(cruiseSpd - 4, cruiseSpd + 12); }
void straightenRight() { setWheels(cruiseSpd + 12, cruiseSpd - 4); }

bool findLostLine() {
  setWheels(-turnSpd, turnSpd);
  unsigned long tStart = millis();
  while (millis() - tStart < wiggleMs) {
    int st = getSensorState();
    if (st == 2 || st == 3 || st == 4) {
      halt();
      delay(40);
      return true;
    }
  }

  setWheels(turnSpd, -turnSpd);
  tStart = millis();
  while (millis() - tStart < (wiggleMs * 2)) {
    int st = getSensorState();
    if (st == 2 || st == 3 || st == 4) {
      halt();
      delay(40);
      return true;
    }
  }

  setWheels(-turnSpd, turnSpd);
  delay(wiggleMs);
  halt();
  delay(40);
  return false;
}

void inch() {
  setWheels(fwdSpd, fwdSpd);
  delay(pastJunctionMs);
  halt();
  delay(60);
}

void backUp() {
  setWheels(-revSpd, -revSpd);
  delay(backupMs);
  halt();
  delay(80);
}

uint8_t scanJunction(int entryState, bool &hitGoal) {
  hitGoal = false;
  uint8_t paths = 0;

  if (entryState == 5 || entryState == 7) paths |= (1 << TURN_LEFT);
  if (entryState == 6 || entryState == 7) paths |= (1 << TURN_RIGHT);

  inch();
  int afterState = getSensorState();

  if (entryState == 7 && afterState == 7) {
    hitGoal = true;
  } else if (afterState == 2 || afterState == 3 || afterState == 4) {
    paths |= (1 << GO_STRAIGHT);
  }
  return paths;
}

void pivotLeft() {
  setWheels(-turnSpd, turnSpd);
  delay(leaveLineMs);
  unsigned long t0 = millis();
  while (millis() - t0 < turnMaxMs) {
    if (getSensorState() == 2) break;
  }
  halt();
  delay(80);
  backUp();
}

void pivotRight() {
  setWheels(turnSpd, -turnSpd);
  delay(leaveLineMs);
  unsigned long t0 = millis();
  while (millis() - t0 < turnMaxMs) {
    if (getSensorState() == 2) break;
  }
  halt();
  delay(80);
  backUp();
}

void doUturn() {
  setWheels(turnSpd, -turnSpd);
  delay(uturnBlindMs);
  unsigned long t0 = millis();
  while (millis() - t0 < turnMaxMs) {
    if (getSensorState() == 2) break;
  }
  halt();
  delay(80);
}

void doMove(int8_t cmd) {
  if      (cmd == GO_STRAIGHT) setWheels(cruiseSpd, cruiseSpd);
  else if (cmd == TURN_LEFT)   pivotLeft();
  else if (cmd == TURN_RIGHT)  pivotRight();
  else if (cmd == GO_BACK)     doUturn();
  else                         halt();
}


void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  pinMode(button_a, INPUT_PULLUP);
  pinMode(button_b, INPUT_PULLUP);
  pinMode(LED_BUILTIN, OUTPUT);

  currentState = idle_a;
  serviceTime = 0;
  initializeSensors();

  if (!initializeServos()) {
    while (1) {
      digitalWrite(LED_BUILTIN, HIGH);
      delay(100);
      digitalWrite(LED_BUILTIN, LOW);
      delay(100);
    }
  }
  halt();
}

void loop() {
  switch (currentState)
  {
    case idle_a:
      halt();
      // looks for button a to be pressed to switch states
      if (digitalRead(button_a) == LOW)
      {
        delay(50);
        if (digitalRead(button_a) == LOW)
        {
          while (digitalRead(button_a) == LOW) delay(10);
          delay(800);
          currentState = start_a;
          // creates map when starting (again)
          explore_start();
        }
      }
      break;

    case start_a:
      // leaves state after locating start
      // maybe have sensor hold the values for x amount of time
      // before starting to ensure errors dont start it
      if (getSensorState() == 7 || getSensorState() == 0)
      {
        while (getSensorState() == 7) {
          setWheels(cruiseSpd, cruiseSpd);
        }
        currentState = explore_a;
        nodeStartTime = millis();
        serviceTime = 0;
      }
      break;

    case explore_a:
      // continuously check the state of the sensors
      // pattern will change if: needs to be realigned with line,
      // if it encounters an intersection, or reaching a deadend/finish
      // before maze has been solved
      // stop servos if state has been changed to evaluate next decision
      // servos are running (straight) by default and changed if routine is called

      // 0 = left and right black, 1 = all white, 2 = middle black, 3 = left black
      // 4 = right black, 5 = left and middle black, 6 = middle and right black
      // 7 = all black
      sensorState = getSensorState();
      if (sensorState == 2)
      {
        setWheels(cruiseSpd, cruiseSpd);
      }
      else
      {
        currentTime = millis();
        // values for straightening
        if (sensorState == 3 || sensorState == 4)
        {
          // left sensor is black to turn right until straight
          if (sensorState == 3)
          {
            // servo runs routine using sensors
            // turn left and check middle sensor until it turns black
            straightenLeft();
            // total up the time for service
            serviceTime = serviceTime + (millis() - currentTime);
          }
          // right sensor is black, turn left until straight
          else
          {
            // servo runs routine using sensors
            // turn right and check middle sensor until it turns black
            straightenRight();
            // total up the time for service
            serviceTime = serviceTime + (millis() - currentTime);
          }
        }
        // checks intersections
        else if (sensorState >= 5 && sensorState <= 7)
        {
          delay(25);
          int confirmed = getSensorState();
          if (confirmed < 5 || confirmed > 7) break;

          edgeTime = millis() - nodeStartTime - serviceTime;
          halt();

          bool hitGoal = false;
          // servo moves vehicle forward an inch, which will determine the intersection type
          uint8_t exits = scanJunction(confirmed, hitGoal);

          // add to algorithm's graph
          // if it's the finish, mark it as the finish and backtrack
          // else choose path and continue exploring
          int8_t nextMove = explore_at_intersection(exits, edgeTime, hitGoal);

          if (nextMove == EXPLORE_DONE)
          {
            halt();
            digitalWrite(LED_BUILTIN, HIGH);
            currentState = finish_a;
            break;
          }
                    if (nextMove == EXPLORE_ERROR)
          {
            halt();
            digitalWrite(LED_BUILTIN, LOW);
            currentState = idle_a;
            break;
          }

          doMove(nextMove);
          nodeStartTime = millis();
          serviceTime = 0;
        }
        // deadend or needs straightening
        else if (sensorState == 1)
        {
          halt();
          // stop and check if deadend (inch then rotate to check)
          // if need straightening, continue forwards
          if (findLostLine())
          {
            serviceTime = serviceTime + (millis() - currentTime);
            break;
          }

          // if deadend, update algorithm's graph and backtrack
          edgeTime = millis() - nodeStartTime - serviceTime;
          int8_t nextMove = explore_at_intersection(0, edgeTime, false);

          if (nextMove == EXPLORE_DONE)
          {
            halt();
            digitalWrite(LED_BUILTIN, HIGH);
            currentState = finish_a;
            break;
          }
          if (nextMove == EXPLORE_ERROR)
          {
            halt();
            digitalWrite(LED_BUILTIN, LOW);
            currentState = idle_a;
            break;
          }

          doMove(nextMove);
          nodeStartTime = millis();
          serviceTime = 0;
        }
      }
      break;

    case backtrack_a:
      // navigate to unexplored node from current location
      // then change to explore_a state when finished
      // similar to finish_a but only for navigating to unexplored nodes
      currentState = explore_a;
      break;

    case finish_a:
      // navigate to finish from current location
      // change to calculateRoute_a state
      halt();
      currentState = calculateRoute_a;
      break;

    case calculateRoute_a:
      // calculate the fastest route then change to idle_b state
      currentState = idle_b;
      break;

    case idle_b:
      halt();
      // wait for button b press
      if (digitalRead(button_b) == LOW)
      {
        delay(50);
        if (digitalRead(button_b) == LOW)
        {
          while (digitalRead(button_b) == LOW) delay(10);
          delay(800);
          currentState = start_b;
        }
      }
      break;

    case start_b:
      // begins solving after locating start
      if (getSensorState() == 7 || getSensorState() == 0)
      {
        currentState = solve_b;
      }
      break;

    case solve_b:
      // execute fastest path
      // once finished, stay idle in finish_b state
      currentState = finish_b;
      break;

    case finish_b:
      halt();
      // maybe wait for button a press, then clear the graph in algorithm
      // and reset state to idle_a?
      if (digitalRead(button_a) == LOW)
      {
        delay(50);
        if (digitalRead(button_a) == LOW)
        {
          while (digitalRead(button_a) == LOW) delay(10);
          currentState = idle_a;
        }
      }
      break;
  }
}

