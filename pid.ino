#include <Wire.h>
#include <math.h>

const int MotorPin1 = 18;
const int MotorPin2 = 19;

const int SDAPin = 21;
const int SCLPin = 22;

const int maxSpeed = 250;
const double degDeadZone = 0.5;

const double kPforward = 14.4;
const double kPbackward = 11.8;
const double kI = 1.5;
const float kD = 6.5;
const int kS = 20;
const double kG = 200;

const double g =  9.80665;
float integral = 0.0;

float gyroDeriv = 0.0;

const uint8_t MPU = 0x68;

double angleOffset = 0.0;
unsigned long lastTime = 0;

bool stop = false;
void runMotor(int pwr, int dir) {
  pwr = constrain(abs(pwr), 0.0, 250);
  dir = -dir;

  if (dir == 1) {
    analogWrite(MotorPin1, pwr);
    analogWrite(MotorPin2, 0);
  } else if (dir == -1) {
    analogWrite(MotorPin1, 0);
    analogWrite(MotorPin2, pwr);
  } else {
    analogWrite(MotorPin1, 0);
    analogWrite(MotorPin2, 0);
  }
}

bool readAccelAngle(float &angle) {
  Wire.beginTransmission(MPU);
  Wire.write(0x3b);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((int)0x68, 14, (int)true) != 14) {  // 0 means that it succeeded and we ask for 14 bytes for gyro data
    return false;
  }

  int16_t gyro[7];  //array of 7 signed 16 bit integers for gyro data
  for (int i = 0; i < 7; i++) {
    int hi = Wire.read();
    int lo = Wire.read();
    gyro[i] = (int16_t)((hi << 8) | lo);  //left 8 bits go to first gyro read, then right 8 bits go to second gyro read
  }

  float ax = gyro[0] / 16384.0;  //convert in terms of g's
  float ay = gyro[1] / 16384.0;
  // Serial.printf("ax:%.2f ay:%.2f az:%.2f\n",
  //             gyro[4] / 131.0, gyro[5] / 131.0, gyro[6] / 131.0);

  gyroDeriv = gyro[6] / 131.0;
  angle = atan2(ax, ay) * (180.0 / PI);
  if (angle > 0) {
    angle -= 180;
  } else if (angle < 0) {
    angle += 180;
  }
  return true;
}


void setup() {
  Serial.begin(115200);
  Serial.println("3");
  delay(1000);
  Serial.println("2");
  delay(1000);
  Serial.println("1");
  delay(1000);
  

  Wire.begin(SDAPin, SCLPin);
  Wire.beginTransmission(MPU);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);


  pinMode(MotorPin1, OUTPUT);
  pinMode(MotorPin2, OUTPUT);
  float startAngle;
  while (!readAccelAngle(startAngle)) {
    Serial.println("gyro failure");
    delay(100);
  }
  
  angleOffset = startAngle;
}

void loop() {
  float accelAngle;
  if (!readAccelAngle(accelAngle)) {
    Serial.println("gyro failure");
    runMotor(0, 0); 
    return;
  }

  while (Serial.available() > 0){
    char c = Serial.read();
    if(c == 's'){
      stop = true;
      Serial.println("stopped");
    } else if(c == 'g'){
      angleOffset = accelAngle;
      stop = false;
    }
  }
  if(stop){
    runMotor(0,0);
    return;
  }

  
  accelAngle = accelAngle - angleOffset;

  // Serial.println(accelAngle, 2);
  float direction = 0.0;
  int pwr = 0;
  float kP = 0.0;
  if(accelAngle > 0){
    kP = kPbackward;

  } else{
    kP = kPforward;
  }
    // Serial.println(kP);
  float output = kP * accelAngle + kD * gyroDeriv;

  if(abs(kD*gyroDeriv) < 3){
      output =  kP * accelAngle;
  }

  if(abs(kG * sin(accelAngle * PI/180)) > 6){
    output += kG * sin(accelAngle * PI/180);
    Serial.printf("kG:%.2f angle:%.2f kP:%.2f\n", kG * sin(accelAngle * PI/180), accelAngle, kP);
  }

  unsigned long time = micros();

  if(abs(accelAngle) > 0.2){
    float dt = 0;
    if(lastTime == 0){
      dt = 0;
    } else{
      dt = (time - lastTime) / 1e6;
    }
    lastTime = time;

    integral += dt * accelAngle;
    integral = constrain(integral, -40.0, 40.0);
  } else{
    integral = 0;
  }

  output += kI * integral;
  //Serial.println(kP);

  if (abs(accelAngle) > degDeadZone) {
    direction = (output > 0) ? 1 : -1;
    pwr = kS + abs(output);
  }


  runMotor(pwr, direction);
  delay(6);

}
