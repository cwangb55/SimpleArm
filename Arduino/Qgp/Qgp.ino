// QGP MotorShield V5.3SCH shows 
//   A0/A1 for Trig/Echo (but later I2C Address shows connection with A0/A1)
//   A4/A5 for SDA/SCL (I2C 0x60 for PCA9685 controling PWM, 0-7 for servo, 8-15 for DC Motor)
//   D10/D11/D12/D13 for PS2X ATT/CMD/DATA/CLK 
//   D8/D9 for Encoder 1, D6/D7 for 2, D3/D2 for 3, D5/D4 for 4
//   D0/D1 for RX/TX for WIFI/BT
//   12VIN converted to 5V via MP2307

#include "PS2X_lib.h"  //for v1.6
#include "QGPMaker_Encoder2.h" // adapted from original QGPMaker_Encoder.h by manufacturer
#include "QGPMaker_MotorShield.h"

// const int TRIG = 14; // D14=A0  
// const int ECHO = 15; // D15=A1

const int C_PER_R = 1440; // counts per rotation: 12 (base pulse per rotation/magnetic pairs) * 4 * 30 (gear ratio)
const double RM_PER_MC = 60000.0 / C_PER_R; // (rotation * millis) / (minute * counts)

inline double getRpm(QGPMaker_EncoderDeltaState state) {
  return RM_PER_MC * state.counts / state.millis;
}
inline double getR(QGPMaker_EncoderDeltaState state) {
    return state.counts / (double)C_PER_R;
}
QGPMaker_MotorShield afms = QGPMaker_MotorShield();
PS2X ps2x; // create PS2 Controller Class
QGPMaker_EncoderDeltaState encoderState;
QGPMaker_Encoder encoders[] = 
// current wiring for DC motors: FL 4 negative, FR 3 positive, BL 1 negative, BR 2 positive
  {QGPMaker_Encoder(4, C_PER_R), QGPMaker_Encoder(3, C_PER_R),
   QGPMaker_Encoder(1, C_PER_R), QGPMaker_Encoder(2, C_PER_R)}; // 1,2,3,4 for DC motor 1,2,3,4
double rotations[] = {0, 0, 0, 0};

// current wiring for DC motors: FL 4 negative, FR 3 positive, BL 1 negative, BR 2 positive
QGPMaker_DCMotor *motors[4];
const int SERVO_COUNT = 6; 
// const int SERVO_270_COUNT = 3;
QGPMaker_Servo *servos[SERVO_COUNT];
double angles[SERVO_COUNT];

#define BUFFER_SIZE 256
char buffer[BUFFER_SIZE];

void configGamepad() {
  while (true) {
    // CLK=13, CMD=11, ATT=10, DAT=12, pressures, rumble
    int error = ps2x.config_gamepad(13, 11, 10, 12, true, true);
    if (error == 0) {
      Serial.println("\nGamepad Configured!");
      break;
    }
    delay(100);
  } 
}
void configMotors() {
  for (int i=0; i<4; i++) {
    motors[i] = afms.getMotor(i+1);
  }
}
void configServos() {
  for (int i=0; i<SERVO_COUNT; i++) {
    servos[i] = afms.getServo(i); // , i < SERVO_270_COUNT ? 135 : 90);
  }
}
void setup() {
  Serial.begin(9600);
  // Serial.println("Qgp 0.1 Setting Up..."); // Use similar interface like Grbl
  // Gripper potentiometer  
  pinMode(A2, INPUT);
  pinMode(A3, INPUT);

  // // Ultrasound Sensor
  // pinMode(TRIG, OUTPUT);  
  // pinMode(ECHO, INPUT);  

  // Serial.println("Qgp 0.1 Start Motor Shield..."); // Use similar interface like Grbl
  afms.begin(50);
  // Serial.println("Qgp 0.1 Configure Gamepad..."); // Use similar interface like Grbl
  configGamepad();
  afms.begin(50); // why twice? see demo example PS2X_Test
  // Serial.println("Qgp 0.1 Config Motors..."); // Use similar interface like Grbl
  configMotors();
  // Serial.println("Qgp 0.1 Config Servos..."); // Use similar interface like Grbl
  configServos();

  Serial.println("Qgp 0.1 ['$' for help]"); // Use similar interface like Grbl
}

void clearMotors() {
  for (int i=0; i<4; i++) {
    motors[i]->run(RELEASE);
  }
}
void clearMotorStates() {
  for (int i=0; i<4; i++) {
    rotations[i] = 0;
    encoders[i].reset();
  }
}
void resetServos() {
  for (int i=0; i<SERVO_COUNT; i++) {
    servos[i]->writeServo(90);
  }
}


// current wiring for DC motors: FL 4 negative, FR 3 positive, BL 1 negative, BR 2 positive
void setMotors(int fl, int fr, int bl, int br) {
  // Serial.print("DEBUG Set Motors: "); // DEBUG ONLY
  // Serial.print(fl);
  // Serial.print(',');
  // Serial.print(fr);
  // Serial.print(',');
  // Serial.print(bl);
  // Serial.print(',');
  // Serial.println(br);
  motors[3]->run(fl<0? FORWARD : fl >0 ? BACKWARD : RELEASE);
  if (fl != 0) 
    motors[3]->setSpeed(fl < 0 ? -fl : fl);
  motors[2]->run(fr>0? FORWARD : fr <0 ? BACKWARD : RELEASE);
  if (fr != 0) 
    motors[2]->setSpeed(fr < 0 ? -fr : fr);
  motors[0]->run(bl>0? FORWARD : bl <0 ? BACKWARD : RELEASE);
  if (bl != 0) 
    motors[0]->setSpeed(bl < 0 ? -bl : bl);
  motors[1]->run(br<0? FORWARD : br >0 ? BACKWARD : RELEASE);
  if (br != 0) 
    motors[1]->setSpeed(br < 0 ? -br : br);
}
void loop() {
  // read command and handle it
  if (Serial.available()) {
    String str = Serial.readStringUntil('\n');
    // Serial.print("Got command ");
    // Serial.println(str);
    char c = str.charAt(0);
    if (c == '$') {
      if (str.length() == 1) {
        Serial.println("$X (reset)");
        Serial.println("$H (home)");
        Serial.println("? (status)");
        Serial.println("Sn=angle (move servo n to position angle)");
        Serial.println("M=fl,fr,bl,br (set dc motor speed for each wheel)");
        Serial.println("MGspeed (set dc motor speed (same for all wheels))");
        Serial.println("MTspeed (set dc motor to turn (right: positive speed, left: negative speedset)");
        Serial.println("MC (clear dc motor encoder state)");
      } else {
        c = str.charAt(1);
        if (c == 'H') {
          clearMotors();
          clearMotorStates();
          // resetServos(); // servo home positions not well defined
        } else if (c == 'X') {
          clearMotors();
        }
      }
    } else if (c == 'S') { // Change servo angle
      c = str.charAt(1);
      if (c == '=') { // set all servos at the same time
        str.toCharArray(buffer, BUFFER_SIZE, 2);       
        uint8_t index=0;
        for (char* token = strtok(buffer, ","); token != NULL && index < SERVO_COUNT; index++) {
          angles[index] = atof(token);
          token = strtok(NULL, ",");
        }        
        if (index < SERVO_COUNT) {
          Serial.print("Bad command: "); // DEBUG ONLY
          Serial.println(str);
        } else {
          for (uint8_t index=0; index < SERVO_COUNT; index++) {
            // Serial.print("Write servo ");
            // Serial.print(index);
            // Serial.print("=");
            // Serial.println(angles[index]);
            servos[index] -> writeServo(angles[index]);
          }
        }
      } else {
        int index = str.charAt(1) - '0'; // FIXME error handling
        if (str.charAt(2)=='=' && index >=0 && index < SERVO_COUNT) {
          double angle = str.substring(3).toDouble();
          servos[index] -> writeServo(angle);
        } else {
          Serial.print("Bad command: "); // DEBUG ONLY
          Serial.println(str);
        }
      }
    } else if (c == 'M') { // move: set speeds for the 4 DC motors
      c = str.charAt(1);
      if (c == '=') {
        String command = str.substring(2);
        command.toCharArray(buffer, BUFFER_SIZE);
        int fl, fr, bl, br;
        char *p = buffer;
        char *str1 = strtok_r(p, ",", &p);
        char *str2 = str1 == NULL ? NULL : strtok_r(p, ",", &p);
        char *str3 = str2 == NULL ? NULL : strtok_r(p, ",", &p);
        char *str4 = str3 == NULL ? NULL : p;
        if (str4 == NULL) {
          Serial.print("Bad command: "); // DEBUG ONLY
          Serial.println(str);
        } else {
          setMotors(atoi(str1), atoi(str2), atoi(str3), atoi(str4));
        }
      } else if (c == 'G') { // go: set same speed for all 4 DC motors
        int spd = str.substring(2).toInt();
        setMotors(spd, spd, spd, spd);
      } else if (c == 'T') { // turn right: positive speed ; turn left: negative speed
        int spd = str.substring(2).toInt();
        setMotors(spd, -spd, spd, -spd); // FL, FR, BL, BR; turn right if spd is positive
      } else if (c == 'C') { // clear rotation encoder state
        for (int i=0; i<4; i++) {
          rotations[i] = 0;
          encoders[i].reset();
        }
      }
    } else if (c == '?') {
      for (int i=0; i<SERVO_COUNT; i++) {
        Serial.print("|S");
        Serial.print(i);
        Serial.print('=');
        Serial.print(servos[i]->readDegrees());
      }
      for (int i=0; i<4; i++) {
        // current wiring for DC motors: FL 4 negative, FR 3 positive, BL 1 negative, BR 2 positive
        encoders[i].getState(&encoderState);
        Serial.print("|M");
        Serial.print(i);
        Serial.print('=');
        double rpm = getRpm(encoderState);
        Serial.print(i==0 || i==2 ? -rpm: rpm);
        Serial.print(',');
        rotations[i] += getR(encoderState);
        Serial.print(i==0 || i==2 ? -rotations[i] : rotations[i]);
      }
      Serial.println('|');
    }

  // // find ultrasonic ranger distance
  // if (modeRanger) {
  //   digitalWrite(TRIG, LOW);  
  //   delayMicroseconds(2);  
  //   digitalWrite(TRIG, HIGH);  
  //   delayMicroseconds(10);  
  //   digitalWrite(TRIG, LOW);
  //   unsigned long duration = pulseIn(ECHO, HIGH);  
  //   // report ultrasonic ranger duartion, distance can be calculated as duration*0.0343/2; where 0.0343 is sound speed, can be corrected with temperature sensor
  //   Serial.print("\tD=");
  //   Serial.print(duration);
  // }
  // if (modeGamepad) {
  //   // report gamepad state
  //   ps2x.read_gamepad(false, 0); // not sure about arguments boolean mortor1, byte motor2; demo PS2X_Test indicate motor2 is vibrate  
  //   Serial.print("\tP=");
  //   if (ps2x.Button(PSB_START))        //will be TRUE as long as button is pressed
  //     Serial.print("|S");
  //   if (ps2x.Button(PSB_SELECT))
  //     Serial.print("|E");
  //   if (ps2x.Button(PSB_TRIANGLE))
  //     Serial.print("|T");
  //   if (ps2x.Button(PSB_CIRCLE))
  //     Serial.print("|C");
  //   if (ps2x.Button(PSB_CROSS))
  //     Serial.print("|X");
  //   if (ps2x.Button(PSB_SQUARE))
  //     Serial.print("|Q");
  //   if (ps2x.Button(PSB_PAD_UP))
  //     Serial.print("|U");
  //   if (ps2x.Button(PSB_PAD_RIGHT))
  //     Serial.print("|R");
  //   if (ps2x.Button(PSB_PAD_LEFT))
  //     Serial.print("|L");
  //   if (ps2x.Button(PSB_PAD_DOWN))
  //     Serial.print("|D");
  //   if (ps2x.Button(PSB_L3))
  //     Serial.print("|L3");
  //   if (ps2x.Button(PSB_R3))
  //     Serial.print("|R3");
  //   if (ps2x.Button(PSB_L2))
  //     Serial.print("|L2");
  //   if (ps2x.Button(PSB_R2))
  //     Serial.print("|R2");
  //   if (ps2x.Button(PSB_L1))
  //     Serial.print("|L1");
  //   if (ps2x.Button(PSB_R1))
  //     Serial.print("|R1");
  //   // current wiring for DC motors: FL 4 negative, FR 3 positive, BL 1 negative, BR 2 positive
  //   byte analog = ((ps2x.Analog(PSS_LX)>>3)+1)>>1; // reduce resolution/range from [0, 255] to [0, 15]
  //   if (analog != 8) { // middle
  //     Serial.print("|LX");
  //     Serial.print(analog, DEC);
  //   }
  //   analog = ((ps2x.Analog(PSS_LY)>>3)+1)>>1;
  //   if (analog != 8) {
  //     Serial.print("|LY");
  //     Serial.print(analog, DEC);
  //   }
  //   analog = ((ps2x.Analog(PSS_RX)>>3)+1)>>1;
  //   if (analog != 8) {
  //     Serial.print("|RX");
  //     Serial.print(analog, DEC);
  //   }
  //   analog = ((ps2x.Analog(PSS_RY)>>3)+1)>>1;
  //   if (analog != 8) {
  //     Serial.print("|RY");
  //     Serial.print(analog, DEC);
  //   }
  // }

    Serial.println("ok");
  }

  delay(10);            
}
