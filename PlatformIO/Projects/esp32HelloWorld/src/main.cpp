#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

#define SERVOMIN 150
#define SERVOMAX 570

// Hip channels
#define FL 0
#define FR 1
#define BL 2
#define BR 3

// Shank channels
#define FL_SHANK 4
#define FR_SHANK 5
#define BL_SHANK 6
#define BR_SHANK 7

// Directions (1 = normal, -1 = inverted)
int dirFL = 1, dirFR = -1, dirBL = -1, dirBR = 1;
int dirFL_SHANK = 1, dirFR_SHANK = 1, dirBL_SHANK = 1, dirBR_SHANK = 1;

// Offsets
int offsetFL = 0, offsetFR = 0, offsetBL = 0, offsetBR = 0;
int offsetFL_SHANK = 45;  
int offsetFR_SHANK = 45;
int offsetBL_SHANK = 45;
int offsetBR_SHANK = 45;

// Safe limits
int HIP_MIN = 55;   
int HIP_MAX = 125;  
int SHANK_MIN = 60; 
int SHANK_MAX = 120;

// Convert angle → PCA9685 pulse
int angleToPulse(int ang) {
  return map(ang, 0, 180, SERVOMIN, SERVOMAX);
}

// Smooth multiple servos together
void movePairSmooth(uint8_t hipCh, uint8_t shankCh,
                    int hipTarget, int shankTarget,
                    int offsetHip, int dirHip,
                    int offsetShank, int dirShank,
                    int steps = 30, int stepDelay = 25) {

  static int current[16] = {90};

  // Targets
  int hipT = 90 + (hipTarget - 90) * dirHip + offsetHip;
  int shankT = 90 + (shankTarget - 90) * dirShank + offsetShank;
  hipT = constrain(hipT, 0, 180);
  shankT = constrain(shankT, 0, 180);

  int hipPos = current[hipCh];
  int shankPos = current[shankCh];

  for (int i = 0; i <= steps; i++) {
    int newHip = hipPos + (hipT - hipPos) * i / steps;
    int newShank = shankPos + (shankT - shankPos) * i / steps;

    pwm.setPWM(hipCh, 0, angleToPulse(newHip));
    pwm.setPWM(shankCh, 0, angleToPulse(newShank));
    delay(stepDelay);
  }

  current[hipCh] = hipT;
  current[shankCh] = shankT;
}

// Neutral pose
void standNeutral() {
  movePairSmooth(FL, FL_SHANK, 90, 90, offsetFL, dirFL, offsetFL_SHANK, dirFL_SHANK);
  movePairSmooth(FR, FR_SHANK, 90, 90, offsetFR, dirFR, offsetFR_SHANK, dirFR_SHANK);
  movePairSmooth(BL, BL_SHANK, 90, 90, offsetBL, dirBL, offsetBL_SHANK, dirBL_SHANK);
  movePairSmooth(BR, BR_SHANK, 90, 90, offsetBR, dirBR, offsetBR_SHANK, dirBR_SHANK);
}

// Walking step (diagonal gait, smooth + shank lift)
void stepForward() {
  // === Phase 1: FL + BR move forward, FR + BL back ===
  movePairSmooth(FL, FL_SHANK, HIP_MIN, SHANK_MIN, offsetFL, dirFL, offsetFL_SHANK, dirFL_SHANK);
  movePairSmooth(BR, BR_SHANK, HIP_MIN, SHANK_MIN, offsetBR, dirBR, offsetBR_SHANK, dirBR_SHANK);

  movePairSmooth(FR, FR_SHANK, HIP_MAX, SHANK_MAX, offsetFR, dirFR, offsetFR_SHANK, dirFR_SHANK);
  movePairSmooth(BL, BL_SHANK, HIP_MAX, SHANK_MAX, offsetBL, dirBL, offsetBL_SHANK, dirBL_SHANK);

  delay(200);

  // === Phase 2: FR + BL move forward, FL + BR back ===
  movePairSmooth(FR, FR_SHANK, HIP_MIN, SHANK_MIN, offsetFR, dirFR, offsetFR_SHANK, dirFR_SHANK);
  movePairSmooth(BL, BL_SHANK, HIP_MIN, SHANK_MIN, offsetBL, dirBL, offsetBL_SHANK, dirBL_SHANK);

  movePairSmooth(FL, FL_SHANK, HIP_MAX, SHANK_MAX, offsetFL, dirFL, offsetFL_SHANK, dirFL_SHANK);
  movePairSmooth(BR, BR_SHANK, HIP_MAX, SHANK_MAX, offsetBR, dirBR, offsetBR_SHANK, dirBR_SHANK);

  delay(200);
}

void setup() {
  Serial.begin(115200);
  pwm.begin();
  pwm.setPWMFreq(60);
  standNeutral();
  delay(1000);
}

void loop() {
  stepForward();
}
