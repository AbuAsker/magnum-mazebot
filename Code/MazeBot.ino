int motor1A = 4;
int motor2A = 7;

int motor1B = 3;
int motor2B = 2;

int ENA = 5;
int ENB = 6;

int ena = 230;
int enb = 230;

int IR1 = 11;
int IR2 = 12;
int IR3 = 13;

int tri1 = A2;
int eco1 = A3;

int tri2 = A0;
int eco2 = A1;

int Duration1 = 0;
int Distance1 = 0;

int Duration2 = 0;
int Distance2 = 0;

// =====================================================
//                    NEW VARIABLES
// =====================================================

// ---- Distances (cm) ----
const int frontClearDistance = 25;   // Distance1 >= this -> front is clear, go forward
const int frontBackDistance = 17;    // Distance1 <  this -> too close, go back
const int leftWallDistance = 25;     // Distance2 <= this -> there is a wall on the left (used when the front is blocked)

// ---- Times (ms) ----
const unsigned long pauseTime = 200; // stop before turning
const unsigned long turnTime = 540;  // turning time
const unsigned long backTime = 300;  // reversing time
const unsigned long sensorGap = 15;  // wait between two ultrasonic readings (was delay(20))

// ---- Left wall centering (Sensor 2 is on the LEFT side) ----
// While driving forward the car keeps a steady distance from the left wall:
//   too close to the wall -> lean right      too far from the wall -> lean left
// To find leftTargetDistance: put the car in the middle of a straight corridor and read Distance2 in the Serial Monitor.
const int leftTargetDistance = 12;   // cm  : wanted distance from the left wall
const int leftDeadBand = 1;          // cm  : no correction while the error is within +/- this
const int leftOpeningDistance = 22;  // cm  : farther than this = opening on the left (not a drift) -> ignored, car goes straight
const int steerPerCm = 10;            // PWM : speed taken from ONE wheel for every cm of error (bigger = sharper correction)
const int maxSteer = 30;             // PWM : the biggest correction allowed (0-255)
const unsigned long leftLookAheadTime = 0;   // ms : 0 = off (old behaviour). More than 0 = steer by where the car WILL BE after this time
                                             //      (it brakes the swinging left-right; try 300 - 500 if the car swings in a straight corridor)

// ---- Phase 1: left opening log (it only PRINTS, it never changes the movement) ----
// Every time the left wall ends while the car drives straight, the Serial Monitor shows
// how long the opening lasted (ms), the biggest distance seen, and the time since the previous one.
// The length in ms of a normal 40 cm opening tells us the speed of the car.
const bool logLeftOpenings = true;            // false = switch the log off (the detector still works if useLeftHandRule = true)
const int openingDetectDistance = 28;         // cm : Distance2 above this = the left wall has ended (an opening)
const int openingConfirmReadings = 2;         // readings in a row needed to confirm the start or the end of an opening
const unsigned long openingSettleTime = 400;  // ms : ignore the left sensor just after the car starts driving forward

// ---- Phase 2: left-hand rule (the car enters every opening on its left) ----
// Maze rule: whenever the wall on the left ends, turn left into the opening. In a dead end the car turns around and comes back.
// This is what makes the car leave ANY maze whose exit is in the outer wall (it can never circle forever).
// The car does it in 4 steps:  (1) the left wall ends  (2) keep driving openingAdvanceTime so the car is in the MIDDLE of the opening
// (3) stop for pauseTime  (4) turn left.  If the opening is gone after the stop, the car does not turn and drives on.
// At power-on the same rule is applied once: if the left side is open at the start, the car turns left first.
const bool useLeftHandRule = true;            // false = Phase 1 only (the car never enters side openings)
const unsigned long openingAdvanceTime = 450; // ms : drive on after the opening is detected, then stop and turn (TUNE THIS ON THE REAL CAR)

bool isMovingForward = false;                 // true while the last motor command was "forward"
unsigned long forwardStartTime = 0;           // when the car started driving forward
bool leftOpeningActive = false;               // true while an opening is being measured
bool leftWallSeen = false;                    // true after the left wall was seen while driving (an opening is only counted AFTER a wall)
bool openingTurnPending = false;              // true = the next stop is for a left opening: turn left only if the left side is still open
int openingHits = 0;                          // readings in a row that agree on a start / an end
int openingCount = 0;                         // openings counted since power on
int openingMaxDistance = 0;                   // biggest Distance2 seen inside the current opening
bool openingHadNoEcho = false;               // true if the sensor returned no echo (Duration2 = 0) inside the current opening
unsigned long openingCandidateTime = 0;       // time of the first reading that agreed on a start / an end
unsigned long openingStartTime = 0;           // when the current opening started
unsigned long previousOpeningStartTime = 0;   // when the previous opening started

// ---- Stuck detection (the car keeps turning right-left-right-left in a corner) ----
// A turn is "quick" if the car had to stop again soon after the previous turn ended.
// stuckTurnLimit quick turns in a row, each one opposite to the one before = the car is trapped -> escape.
// Escape = reverse for escapeBackTime, then turn for escapeTurnTime, then drive normally again.
const int stuckTurnLimit = 5;                        // number of quick alternating turns that means "stuck"
const unsigned long stuckGapTime = 500;              // ms : max driving time between the end of a turn and the next stop to be "quick"
const unsigned long escapeBackTime = 300;            // ms : reversing time of the escape
const unsigned long escapeTurnTime = 2 * turnTime;   // ms : turning time of the escape (2 * turnTime = 180 deg, turnTime / 2 = 45 deg)
const bool escapeTurnRight = true;                   // direction of the escape turn (true = right, false = left)

int quickTurnCount = 0;                  // quick alternating turns counted so far
bool lastTurnWasRight = false;           // direction of the previous turn
unsigned long lastTurnEndTime = 0;       // when the previous turn ended

// ---- Ultrasonic reading ----
const unsigned long echoTimeout = 15000; // microseconds (about 2.5 m max range)
const int maxFailedReadings = 3;         // failed readings in a row before we trust "no echo"
const int noEchoDistance = 300;          // cm, used when there is really no echo (= far)

int failedReadings1 = 0;                 // failed readings in a row, front sensor
int failedReadings2 = 0;                 // failed readings in a row, left sensor

float leftDriftSpeed = 0;                // cm/s, smoothed sideways speed measured by the left sensor (positive = moving away from the wall)
int previousDistance2 = 0;               // the left reading before the last one
unsigned long previousLeftTime = 0;      // when that reading was taken

unsigned long lastSensorTime = 0;        // when the last ultrasonic reading finished
bool readFrontSensorNext = true;         // front and left sensors take turns

// ---- Car states ----
const int DRIVING = 0;     // moving, deciding from the front sensor
const int PAUSING = 1;     // stopped, waiting before the turn
const int TURNING = 2;     // turning for turnTime
const int REVERSING = 3;   // going back for backTime
const int ESCAPING_BACK = 4;   // stuck escape, part 1: going back for escapeBackTime
const int ESCAPING_TURN = 5;   // stuck escape, part 2: turning for escapeTurnTime
const int ADVANCING = 6;       // left-hand rule: driving on until the car is in the middle of the left opening

int carState = DRIVING;
unsigned long stateStartTime = 0;        // when the current state started


void setup()
{
  Serial.begin(115200);

  pinMode(motor1A, OUTPUT);
  pinMode(motor2A, OUTPUT);
  pinMode(motor1B, OUTPUT);
  pinMode(motor2B, OUTPUT);

  pinMode(ENA , OUTPUT);
  pinMode(ENB , OUTPUT);

  pinMode(IR1, INPUT);
  pinMode(IR2, INPUT);
  pinMode(IR3, INPUT);

  // Fixed: Trigger is OUTPUT, Echo is INPUT
  pinMode(tri1, OUTPUT);
  pinMode(eco1, INPUT);

  pinMode(tri2, OUTPUT);
  pinMode(eco2, INPUT);

  // Start with "far" so a bad first reading can never look like a wall at 0 cm
  Distance1 = noEchoDistance;
  Distance2 = noEchoDistance;

  // Left-hand rule at the start: wait pauseTime (the sensors take their first readings), then turn left only if the left side is open
  if (useLeftHandRule)
  {
    openingTurnPending = true;
    carState = PAUSING;
    stateStartTime = millis();
  }
}

void loop()
{
  // true only in the pass where the front sensor (Sensor 1) was just read
  bool newFrontReading = false;

  // -----------------------------------------------------
  // 1) SENSORS: one ultrasonic reading every sensorGap ms
  //    (front and left take turns, no delay() is used)
  // -----------------------------------------------------
  if (millis() - lastSensorTime >= sensorGap)
  {
    if (readFrontSensorNext)
    {
      // Sensor 1 (front) trigger pulse
      digitalWrite(tri1, LOW);
      delayMicroseconds(2);
      digitalWrite(tri1, HIGH);
      delayMicroseconds(10);
      digitalWrite(tri1, LOW);

      Duration1 = pulseIn(eco1, HIGH, echoTimeout);

      if (Duration1 > 0)
      {
        // Good reading
        Distance1 = (Duration1 * 0.0343) / 2.0;
        failedReadings1 = 0;
      }
      else
      {
        // No echo: keep the last good Distance1 until it fails several times in a row
        if (failedReadings1 < maxFailedReadings) failedReadings1++;
        if (failedReadings1 >= maxFailedReadings) Distance1 = noEchoDistance;
      }

      Serial.print("Distance1: ");
      Serial.print(Distance1);
      Serial.print(" cm");
      if (Duration1 == 0) Serial.print("  (no echo)");
      Serial.println();

      newFrontReading = true;
    }
    else
    {
      // Sensor 2 (left) trigger pulse
      digitalWrite(tri2, LOW);
      delayMicroseconds(2);
      digitalWrite(tri2, HIGH);
      delayMicroseconds(10);
      digitalWrite(tri2, LOW);

      Duration2 = pulseIn(eco2, HIGH, echoTimeout);

      if (Duration2 > 0)
      {
        // Good reading
        Distance2 = (Duration2 * 0.0343) / 2.0;
        failedReadings2 = 0;

        // Sideways speed of the car = how fast Distance2 changes (smoothed). Used only when leftLookAheadTime > 0.
        unsigned long leftReadingGap = millis() - previousLeftTime;
        if (isMovingForward && leftReadingGap > 0 && leftReadingGap < 150)
        {
          leftDriftSpeed = 0.7 * leftDriftSpeed + 0.3 * ((Distance2 - previousDistance2) * 1000.0 / leftReadingGap);
        }
        else
        {
          leftDriftSpeed = 0;
        }
        previousDistance2 = Distance2;
        previousLeftTime = millis();
      }
      else
      {
        // No echo: keep the last good Distance2 until it fails several times in a row
        if (failedReadings2 < maxFailedReadings) failedReadings2++;
        if (failedReadings2 >= maxFailedReadings) Distance2 = noEchoDistance;
      }

      Serial.print("Distance2: ");
      Serial.print(Distance2);
      Serial.print(" cm");
      if (Duration2 == 0) Serial.print("  (no echo)");
      Serial.println();

      // ---- Left opening detector (Phase 1 prints it, Phase 2 uses it) ----
      if (logLeftOpenings || useLeftHandRule)
      {
        if (isMovingForward && millis() - forwardStartTime >= openingSettleTime)
        {
          bool beyond = (Distance2 > openingDetectDistance);   // true = no wall close on the left

          if (!leftOpeningActive && !leftWallSeen)
          {
            // An opening only counts AFTER a wall: first see the left wall (Distance2 <= openingDetectDistance) for
            // openingConfirmReadings readings in a row. This also ignores the open side the car just came from after a turn.
            if (!beyond)
            {
              openingHits++;
              if (openingHits >= openingConfirmReadings)
              {
                leftWallSeen = true;
                openingHits = 0;
              }
            }
            else
            {
              openingHits = 0;
            }
          }
          else if (!leftOpeningActive)
          {
            if (beyond)
            {
              if (openingHits == 0) openingCandidateTime = millis();
              openingHits++;
            }
            else
            {
              openingHits = 0;
            }

            if (openingHits >= openingConfirmReadings)
            {
              leftOpeningActive = true;
              openingHits = 0;
              openingCount++;
              previousOpeningStartTime = openingStartTime;
              openingStartTime = openingCandidateTime;
              openingMaxDistance = Distance2;
              openingHadNoEcho = (Duration2 == 0);

              Serial.print("Left opening #");
              Serial.print(openingCount);
              Serial.println(" started");

              // Phase 2: drive on to the middle of the opening (state ADVANCING), then stop and turn left
              if (useLeftHandRule && carState == DRIVING)
              {
                carState = ADVANCING;
                stateStartTime = millis();
              }
            }
          }
          else
          {
            if (Distance2 > openingMaxDistance) openingMaxDistance = Distance2;
            if (Duration2 == 0) openingHadNoEcho = true;

            if (!beyond)
            {
              if (openingHits == 0) openingCandidateTime = millis();
              openingHits++;
            }
            else
            {
              openingHits = 0;
            }

            if (openingHits >= openingConfirmReadings)
            {
              Serial.print("Left opening #");
              Serial.print(openingCount);
              Serial.print(" ended | length: ");
              Serial.print(openingCandidateTime - openingStartTime);
              Serial.print(" ms | max: ");
              Serial.print(openingMaxDistance);
              Serial.print(" cm | since previous start: ");
              if (openingCount > 1)
              {
                Serial.print(openingStartTime - previousOpeningStartTime);
                Serial.print(" ms");
              }
              else
              {
                Serial.print("-");
              }
              if (openingHadNoEcho) Serial.print(" | WARNING: no-echo inside (bad reading?)");
              Serial.println();

              leftOpeningActive = false;
              openingHits = 0;
            }
          }
        }
        else
        {
          // The car is not driving straight: forget the wall and any opening that was being measured
          leftWallSeen = false;
          if (leftOpeningActive)
          {
            Serial.print("Left opening #");
            Serial.print(openingCount);
            Serial.println(" cancelled (the car stopped or turned)");
          }
          leftOpeningActive = false;
          openingHits = 0;
        }
      }
    }

    readFrontSensorNext = !readFrontSensorNext;
    lastSensorTime = millis();   // the gap is counted after the reading is finished
  }

  // -----------------------------------------------------
  // 2) CAR STATES
  // -----------------------------------------------------
  if (carState == DRIVING)
  {
    // Decide only when a fresh front reading has just arrived
    if (newFrontReading)
    {
      if (Distance1 >= frontClearDistance)
      {
        moveForward();   // also keeps the car centered using the left sensor
      }
      else if (Distance1 >= frontBackDistance)
      {
        isMovingForward = false;

        // Stop: all inputs = 0 while ENA and ENB stay ON (fast brake on L298N)
        analogWrite(ENA , ena);
        analogWrite(ENB , enb);

        digitalWrite(motor1A , 0);
        digitalWrite(motor2A , 0);

        digitalWrite(motor1B , 0);
        digitalWrite(motor2B , 0);

        carState = PAUSING;
        stateStartTime = millis();
      }
      else
      {
        moveBackward();

        carState = REVERSING;
        stateStartTime = millis();
      }
    }
  }
  else if (carState == ADVANCING)
  {
    // Left-hand rule: the left wall has just ended. Keep driving straight until the middle of the opening, then stop.
    bool frontClose = (newFrontReading && Distance1 < frontBackDistance);   // a wall right ahead: stop now (the turn is the same)

    if (newFrontReading && !frontClose)
    {
      moveForward();   // straight on (the left side is open, so there is no centering)
    }

    if (frontClose || millis() - stateStartTime >= openingAdvanceTime)
    {
      leftOpeningActive = false;
      openingHits = 0;
      isMovingForward = false;

      // Stop: all inputs = 0 while ENA and ENB stay ON (fast brake on L298N)
      analogWrite(ENA , ena);
      analogWrite(ENB , enb);

      digitalWrite(motor1A , 0);
      digitalWrite(motor2A , 0);

      digitalWrite(motor1B , 0);
      digitalWrite(motor2B , 0);

      openingTurnPending = true;
      carState = PAUSING;
      stateStartTime = millis();
    }
  }
  else if (carState == PAUSING)
  {
    if (millis() - stateStartTime >= pauseTime)
    {
      if (openingTurnPending)
      {
        openingTurnPending = false;

        if (Distance2 <= leftWallDistance)
        {
          // The opening is not there any more (false alarm): do not turn, the next front reading starts the car again
          Serial.println("Left-hand rule: no opening here, driving on");
          carState = DRIVING;
          return;
        }
      }

      bool turnRightNow = (Distance2 <= leftWallDistance);   // wall on the left -> right, left side open -> left

      // ---- Stuck detection ----
      // stateStartTime here = the moment the car stopped for this turn.
      if (turnRightNow != lastTurnWasRight && stateStartTime - lastTurnEndTime <= stuckGapTime)
      {
        quickTurnCount++;   // quick turn, opposite to the previous one
      }
      else
      {
        quickTurnCount = 1; // normal turn: start counting again
      }
      lastTurnWasRight = turnRightNow;

      // Printed once per turn: use the gap and count to tune stuckGapTime
      Serial.print("Turn: ");
      Serial.print(turnRightNow ? "right" : "left");
      Serial.print("  gap: ");
      Serial.print(stateStartTime - lastTurnEndTime);
      Serial.print(" ms  count: ");
      Serial.println(quickTurnCount);

      if (quickTurnCount >= stuckTurnLimit)
      {
        // Stuck: reverse first, then turn (ESCAPING_BACK -> ESCAPING_TURN)
        Serial.println("STUCK -> escape");
        quickTurnCount = 0;

        moveBackward();

        carState = ESCAPING_BACK;
        stateStartTime = millis();
      }
      else
      {
        if (turnRightNow)
        {
          turnRight();   // wall on the left -> turn right
        }
        else
        {
          turnLeft();    // left side is open -> turn left
        }

        carState = TURNING;
        stateStartTime = millis();
      }
    }
  }
  else if (carState == TURNING)
  {
    if (millis() - stateStartTime >= turnTime)
    {
      lastTurnEndTime = millis();
      carState = DRIVING;   // motors keep turning until the next front reading decides
    }
  }
  else if (carState == REVERSING)
  {
    if (millis() - stateStartTime >= backTime)
    {
      carState = DRIVING;   // motors keep reversing until the next front reading decides
    }
  }
  else if (carState == ESCAPING_BACK)
  {
    if (millis() - stateStartTime >= escapeBackTime)
    {
      if (escapeTurnRight)
      {
        turnRight();
      }
      else
      {
        turnLeft();
      }

      carState = ESCAPING_TURN;
      stateStartTime = millis();
    }
  }
  else if (carState == ESCAPING_TURN)
  {
    if (millis() - stateStartTime >= escapeTurnTime)
    {
      lastTurnWasRight = escapeTurnRight;
      lastTurnEndTime = millis();
      carState = DRIVING;   // motors keep turning until the next front reading decides
    }
  }
}


// =====================================================
//                   MOTOR FUNCTIONS
// =====================================================

void moveForward()
{
  if (!isMovingForward)
  {
    isMovingForward = true;
    forwardStartTime = millis();
  }

  int speedA = ena;   // left motor
  int speedB = enb;   // right motor

  // Keep the car centered with the left sensor (Sensor 2).
  // If Distance2 is bigger than leftOpeningDistance there is an opening on the left -> ignore it.
  if (Distance2 <= leftOpeningDistance)
  {
    // Where the car will be after leftLookAheadTime (with leftLookAheadTime = 0 this is just Distance2)
    int predictedDistance = Distance2 + leftDriftSpeed * leftLookAheadTime / 1000.0;
    int error = predictedDistance - leftTargetDistance;   // positive = too far from the wall, negative = too close

    if (error > leftDeadBand)
    {
      // Too far from the left wall -> lean left : slow the LEFT motor
      int steer = (error - leftDeadBand) * steerPerCm;
      steer = constrain(steer, 0, maxSteer);
      speedA = ena - steer;
    }
    else if (error < -leftDeadBand)
    {
      // Too close to the left wall -> lean right : slow the RIGHT motor
      int steer = (-error - leftDeadBand) * steerPerCm;
      steer = constrain(steer, 0, maxSteer);
      speedB = enb - steer;
    }
  }

  speedA = constrain(speedA, 0, 255);
  speedB = constrain(speedB, 0, 255);

  // Print only while a correction is active (helps you tune steerPerCm and maxSteer)
  if (speedA != ena || speedB != enb)
  {
    Serial.print("Steering  ENA: ");
    Serial.print(speedA);
    Serial.print("  ENB: ");
    Serial.println(speedB);
  }

  analogWrite(ENA , speedA);
  analogWrite(ENB , speedB);

  digitalWrite(motor1A , 0);
  digitalWrite(motor2A , 1);

  digitalWrite(motor1B , 0);
  digitalWrite(motor2B , 1);
}

void moveBackward()
{
  isMovingForward = false;

  analogWrite(ENA , ena);
  analogWrite(ENB , enb);

  digitalWrite(motor1A , 1);
  digitalWrite(motor2A , 0);

  digitalWrite(motor1B , 1);
  digitalWrite(motor2B , 0);
}

void turnRight()
{
  isMovingForward = false;

  analogWrite(ENA , ena);
  analogWrite(ENB , enb);

  digitalWrite(motor1A , 0);
  digitalWrite(motor2A , 1);

  digitalWrite(motor1B , 1);
  digitalWrite(motor2B , 0);
}

void turnLeft()
{
  isMovingForward = false;

  analogWrite(ENA , ena);
  analogWrite(ENB , enb);

  digitalWrite(motor1A , 1);
  digitalWrite(motor2A , 0);

  digitalWrite(motor1B , 0);
  digitalWrite(motor2B , 1);
}