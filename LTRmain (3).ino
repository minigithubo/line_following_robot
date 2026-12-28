#include <Arduino.h>
#include <SoftwareWire.h>

// keeps track of current time for graph edge values
unsigned long nodeStartTime;
// tracks the total time when vehicle is not going straight/is processing data
unsigned long serviceTime;
unsigned long currentTime;
unsigned long edgeTime;

// pins for each button
int button_a = 8;
int button_b = 11;

// sensors
const int LEFT_PIN   = 14;
const int CENTER_PIN = 16;
const int RIGHT_PIN  = 15;
const bool BLACK_IS_HIGH = true;

// servo related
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
const float multiplier = 1.14;
const int slowTurnSpd     = 17;
const int slowTurnSpd_opp = 0;
const int fwdSpdL         = 21;
const int fwdSpdR         = fwdSpdL * multiplier; // right is slightly faster to compensate for drift
const int revSpdL         = -35;
const int revSpdR         = revSpdL * multiplier;
const int turnSpd         = 75;
const int turnSpd_opp     = 21;

const unsigned long pastJunctionMs  = 300;
const unsigned long leaveLineMs     = 250;
const unsigned long uturnBlindMs    = 1000;
const unsigned long backupMs        = 750;
const unsigned long turnMaxMs       = 3500;
const unsigned long wiggleMs        = 220;

const int trimL = 0;
const int trimR = 0;

// forward declaration for sensor functions
void initializeSensors();
int readBlack(int pin);
int getSensorState();
int sensorOverTime(int ms);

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
int currentState;
//
void setup() {
  Serial.begin(115200);
  serviceTime = 0;
  currentState = idle_a;

  // set sensor pins
  initializeSensors();

  // set servo hat and pins
  initializeServos();

  if (!initializeServos()) {
    while (1) {
      digitalWrite(LED_BUILTIN, HIGH);
      delay(100);
      digitalWrite(LED_BUILTIN, LOW);
      delay(100);
      digitalWrite(LED_BUILTIN, HIGH);
      delay(100);
    }
  }

  // buttons start high and press brings low
  pinMode(button_a, INPUT_PULLUP);
  pinMode(button_b, INPUT_PULLUP);
  pinMode(LED_BUILTIN, OUTPUT);
}

void loop() {
  switch (currentState) {
    case (idle_a):
      // looks for button a to be pressed to switch states
      if (digitalRead(button_a) == 0)
      {
        currentState = start_a;

        // creates map when starting (again)
        // map_init();
      }
      break;
    case (start_a):
      // leaves state after locating start
      // maybe have sensor hold the values for x amount of time
      // before starting to ensure errors dont start it
      if (getSensorState() == 0)
      {
        // stay on start for 1 second
        delay(800);
        if (getSensorState() == 0)
        {
          // move until off start
          while (sensorOverTime(50) != 2) {
            setWheels(fwdSpdL, fwdSpdR);
          }
          halt();
          delay(700);
          currentState = explore_a;
          // nodeStartTime = millis();
        }
      }
      break;
    case (explore_a):
      // continuously check the state of the sensors
      // pattern will change if: needs to be realigned with line,
      // if it encounters an intersection, or reaching a deadend/finish
      // before maze has been solved
      // stop servos if state has been changed to evaluate next decision
      // servos are running (straight) by default and changed if routine is called

      // 0 = left and right black, 1 = all white, 2 = middle black, 3 = left black
      // 4 = right black, 5 = left and middle black, 6 = middle and right black
      // 7 = all black
      int sensorState = sensorOverTime(80);
      if (sensorState != 2)
      {
        halt();
        currentTime = millis();
        // values for straightening
        if (sensorState == 3 || sensorState == 4)
        {
          // left sensor is black so turn left until straight
          if (sensorState == 3)
          {
            // servo runs routine using sensors
            // turn left and check middle sensor until it turns black
            straightenLeft();
            // total up the time for service
            serviceTime = serviceTime + (millis() - currentTime);
          }
          // right sensor is black, so turn left until straight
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
          edgeTime = millis() - nodeStartTime - serviceTime;
          // check if visited node
          // explore_at_intersection(sensorState, edgeTime, false);
          // if visited, then backtrack
          // if (map_visited)
          // {
          //   state = backtrack_a;
          // }
          // else do inch function with servo + sensor
          // else
          // {
          //   // servo moves vehicle forward an inch, which will determine the intersection type
          //   inch();
            
          //   // add to algorithm's graph
          //   // if it's the finish, mark it as the finish and backtrack
          //   // else choose path and continue exploring
          // }
          inch();
          int fwdState = getSensorState();  // will either be 1 (all white) or 2 (center black)
          inchBack();
          // without map, do take-left-turn method to navigate maze
          if (sensorState == 5) { // left intersections
            if (fwdState == 1) {
              // doesnt continue forwards
              pivot(fwdState, 0);
            }
            else {
              // continues forwards
              // if chosen path is straight then do something else (hasnt been implemented), else pivot left
              pivot(fwdState, 0);
            }
          }
          else if (sensorState == 6) { // right intersections
            if (fwdState == 1) {
              // doesnt continue forwards
              pivot(fwdState, 1);
            }
            else {
              // continues forwards
              // if chosen path is straight then do something else (hasnt been implemented), else pivot right
              pivot(fwdState, 1);
            }
          }
          else if (sensorState == 7) { // T intersections
            if (fwdState == 1) {
              // doesnt continue forwards
              // choose right or left
              pivot(fwdState, 0);
            }
            else {
              // continues forwards
              // choose any
              pivot(fwdState, 0);
            }
          }
          
        }
        // deadend or needs straightening
        else if (sensorState == 1)
        {
          // stop and check if deadend (inch then rotate to check)
          // if need straightening, continue forwards
          // if deadend, update algorithm's graph and backtrack
          if (straighten() == 1)
          {
            // is a deadend
            pivot(0, 2);
          }
        }

        // check if maze fully explored
        // if (map_pick_unexplored_path == 1)
        // {
        //   state = finish_a;
        // }
      }
      else
      {
        // sensorState = 2 so just go straight
        setWheels(fwdSpdL, fwdSpdR);
      }
      break;
    case (backtrack_a):
      // navigate to unexplored node from current location
      // then change to explore_a state when finished
      // similar to finish_a but only for navigating to unexplored nodes

      break;
    case (finish_a):
      // navigate to finish from current location
      // change to calculateRoute_a state
      break;
    case (calculateRoute_a):
      // calculate the fastest route then change to idle_b state
      break;
    case (idle_b):
      // wait for button b press
      if (digitalRead(button_b) == 0)
      {
        currentState = start_b;
      }
      break;
    case (start_b):
      // begins solving after locating start
      if (getSensorState() == 0)
      {
        currentState = solve_b;
      }
      break;
    case (solve_b):
      // execute fastest path
      // once finished, stay idle in finish_b state
      break;
    case (finish_b):
      // maybe wait for button a press, then clear the graph in algorithm
      // and reset state to idle_a?
      break;
  }
}

void initializeSensors() {
  pinMode(LEFT_PIN, INPUT_PULLUP);
  pinMode(CENTER_PIN, INPUT_PULLUP);
  pinMode(RIGHT_PIN, INPUT_PULLUP);
}

int readBlack(int pin) {
  int v = digitalRead(pin);
  return BLACK_IS_HIGH ? v : !v;   // 1 when the sensor sees black
}

int getSensorState() {
  int l = readBlack(LEFT_PIN);
  int c = readBlack(CENTER_PIN);
  int r = readBlack(RIGHT_PIN);

  if ( l && !c &&  r) return 0;
  if (!l && !c && !r) return 1;
  if (!l &&  c && !r) return 2;
  if ( l && !c && !r) return 3;
  if (!l && !c &&  r) return 4;
  if ( l &&  c && !r) return 5;
  if (!l &&  c &&  r) return 6;
  return 7;                        // l && c && r
}

// use if right goes out first (sees black line) or left turns on (leaves black line)
int sensorOverTime(int ms) {
  // gets the value
  int initial = getSensorState();
  unsigned long prevTime = millis();
  // loop until it changes
  while (initial == getSensorState() && millis() - ms < prevTime);
  unsigned long elapsedTime = millis();
  // if loop is exited before time out means sensor changed prematurely
  if (elapsedTime < prevTime + ms) {
    return getSensorState();
  }
  return initial;
}