#include <Pixy2.h>
Pixy2 pixy;

#include <Servo.h>
Servo motor1;
Servo motor2;
Servo motor3;

// Motor 1 (pin 6), Motor 2 (pin 9), and Motor 3 (pin 10)
byte Vert_Angle[3] = {87, 87, 92};

int targetX[1] = {171};
int targetY[1] = {138};

int Bot_Rad = 100;
int Top_Rad = 90;
int servoHorn = 24;
int controlLink = 120;
int neutHt = 135;

float servoPos[6] = {
  Bot_Rad*cos(radians(90)), Bot_Rad*sin(radians(90)), 
  Bot_Rad*cos(radians(210)), Bot_Rad*sin(radians(210)), 
  Bot_Rad*cos(radians(330)), Bot_Rad*sin(radians(330))
};

float platePos[6] = {
  Top_Rad*cos(radians(90)), Top_Rad*sin(radians(90)), 
  Top_Rad*cos(radians(210)), Top_Rad*sin(radians(210)), 
  Top_Rad*cos(radians(330)), Top_Rad*sin(radians(330))
};

int n = 0;
int prev_error_x = 0;
int prev_error_y = 0;
float int_x = 0;
float int_y = 0;

// ADDED: Software Acceleration / Output Limiting variables
float current_theta_roll = 0;
float current_theta_pitch = 0;
float servo_accel_limit = 0.20; // 0.0 to 1.0 (Lower = smoother glide, Higher = faster snap)
float max_tilt_radius = 0.25;   // Maximum combined tilt vector (radians)

float smoothed_x = 171;
float smoothed_y = 138;
float filter_weight = 0.80;

float K_prop = 0.0012; 
float K_int = 0.0000;
float K_der = 0.10;

unsigned long previousTime = 0;

void setup() {
    Serial.begin(115200);
    Serial.print(F("Starting...\n"));
  
    pixy.init();
    motor1.attach(6);
    motor2.attach(9);
    motor3.attach(10);
    
    motor1.write(Vert_Angle[0]);
    motor2.write(Vert_Angle[1]);
    motor3.write(Vert_Angle[2]);
}

void loop() {
  unsigned long currentTime = millis();
  unsigned long delta_t = currentTime - previousTime;

  if (delta_t >= 16) {
      pixy.ccc.getBlocks();
      
      if (pixy.ccc.numBlocks > 0) {
          
          int currentStop[2] = {targetX[n], targetY[n]};
          
          int raw_x = pixy.ccc.blocks[0].m_x;
          int raw_y = pixy.ccc.blocks[0].m_y;
          
          smoothed_x = (filter_weight * raw_x) + ((1.0 - filter_weight) * smoothed_x);
          smoothed_y = (filter_weight * raw_y) + ((1.0 - filter_weight) * smoothed_y);

          float error[2] = {smoothed_x - currentStop[0], currentStop[1] - smoothed_y};
          
          if (abs(error[0]) < 6) error[0] = 0;
          if (abs(error[1]) < 6) error[1] = 0;

          int_x = int_x + (error[0] * delta_t);
          int_y = int_y + (error[1] * delta_t);
          
          // 1. Calculate raw target tilts
          float target_roll = (K_prop*error[0]) + (K_int*int_x) + (K_der*(error[0]-prev_error_x));
          float target_pitch = (K_prop*error[1]) + (K_int*int_y) + (K_der*(error[1]-prev_error_y));

          // 2. Maestro Logic: NaN / INF Error Protections
          if (isnan(target_roll) || isinf(target_roll)) target_roll = 0;
          if (isnan(target_pitch) || isinf(target_pitch)) target_pitch = 0;

          // 3. Maestro Logic: Vector Magnitude Capping (Circular Limit)
          float tilt_mag = sqrt(sq(target_roll) + sq(target_pitch));
          if (tilt_mag > max_tilt_radius) {
              target_roll = target_roll * (max_tilt_radius / tilt_mag);
              target_pitch = target_pitch * (max_tilt_radius / tilt_mag);
          }

          // 4. Maestro Logic: Software Acceleration Limiting
          current_theta_roll = (servo_accel_limit * target_roll) + ((1.0 - servo_accel_limit) * current_theta_roll);
          current_theta_pitch = (servo_accel_limit * target_pitch) + ((1.0 - servo_accel_limit) * current_theta_pitch);

          // Update inverse kinematics to use the smoothly gliding current_theta variables
          float z[3] = {
            neutHt + platePos[0]*tan(current_theta_roll) + platePos[1]*tan(current_theta_pitch), 
            neutHt + platePos[2]*tan(current_theta_roll) + platePos[3]*tan(current_theta_pitch), 
            neutHt + platePos[4]*tan(current_theta_roll) + platePos[5]*tan(current_theta_pitch)
          }; 
          
          float L[3] = {
            sqrt(sq(platePos[0]-servoPos[0]) + sq(platePos[1]-servoPos[1]) + sq(z[0])),
            sqrt(sq(platePos[2]-servoPos[2]) + sq(platePos[3]-servoPos[3]) + sq(z[1])),
            sqrt(sq(platePos[4]-servoPos[4]) + sq(platePos[5]-servoPos[5]) + sq(z[2]))
          };

          float servoTheta[3] = {
            Vert_Angle[0] - degrees(acos(constrain((sq(L[0])+sq(servoHorn)-sq(controlLink))/(2*L[0]*servoHorn), -1.0, 1.0))),
            Vert_Angle[1] - degrees(acos(constrain((sq(L[1])+sq(servoHorn)-sq(controlLink))/(2*L[1]*servoHorn), -1.0, 1.0))),
            Vert_Angle[2] - degrees(acos(constrain((sq(L[2])+sq(servoHorn)-sq(controlLink))/(2*L[2]*servoHorn), -1.0, 1.0)))
          };
          
          motor1.write(servoTheta[0]);
          motor2.write(servoTheta[1]);
          motor3.write(servoTheta[2]);

          if (abs(error[0]) < 5 && abs(error[1]) < 5) {
            if (n == 0) {
                n = 0; 
            } else {
                n++;
            }
          }

          prev_error_x = error[0];
          prev_error_y = error[1];
      }
      
      previousTime = currentTime;
  }
}