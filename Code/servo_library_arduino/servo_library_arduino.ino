// Sources credit: 
// Stewart Platorm Geometry: https://www.youtube.com/watch?v=iaLedpMlEa4 
// Pixy 2 inspiration, max tilt limit idea  : https://www.youtube.com/watch?v=kAaYaZcpbLo&t=140s
// PID:  https://www.youtube.com/watch?v=UR0hOmjaHp0&t=14s 

#include <Servo.h>
Servo motor1;
Servo motor2;
Servo motor3;

// Servo neutral angles
byte Vert_Angle[3] = {87, 86, 87};

// Default center targets 
int targetX[1] = {320};
int targetY[1] = {180};

// Hardware dimensions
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
float prev_error_x = 0;
float prev_error_y = 0;

// Integral Accumulators
float sum_error_x = 0;
float sum_error_y = 0;
float max_integral = 2000.0; // prevent too much windup

// prevent plate from getting too steep
float max_tilt_radius = 0.12;   

// PID loop tuning values 
float K_prop = 0.00025; 
float K_der = 0.01;    
float K_int = 0.00002; 

int current_x = 320; 
int current_y = 180;

void setup() {
    Serial.begin(1000000);      //set super high baud rate
    Serial.setTimeout(5);       
    
    motor1.attach(6);    // set pins 
    motor2.attach(9);
    motor3.attach(10);
    
    motor1.write(Vert_Angle[0]);
    motor2.write(Vert_Angle[1]);
    motor3.write(Vert_Angle[2]);
}

void loop() {
  bool newFrameArrived = false;
  
  while (Serial.available() > 0) {                    //read serial messages sent by processing
      String rawData = Serial.readStringUntil('\n');
      int commaIndex = rawData.indexOf(',');          //detect comma position in transmitted string
      
      if (commaIndex > 0) {
          char prefix = rawData.charAt(0);            // check for B or T to know if target is sent or ball position
          int val1 = rawData.substring(1, commaIndex).toInt(); //check for x (2 arguments)
          int val2 = rawData.substring(commaIndex + 1).toInt(); // check for y (1 argument --> end)
          
          if (prefix == 'B') {   //if b, update ball position w new frame
              current_x = val1;
              current_y = val2;
              newFrameArrived = true; 
          } else if (prefix == 'T') {  // if t, update target
              targetX[0] = val1;
              targetY[0] = val2;
              // Reset the integral memory when a new target is set
              sum_error_x = 0;
              sum_error_y = 0;
          }
      }
  }

  if (newFrameArrived) {
      
      int currentStop[2] = {targetX[n], targetY[n]};
      
      // Calculate raw erro
      float raw_error_x = current_x - currentStop[0]; 
      float raw_error_y = currentStop[1] - current_y;   /// inverted y because of how processing displays y axis

      // add up error for the I term
      sum_error_x += raw_error_x;
      sum_error_y += raw_error_y;

      // use anti windup 
      sum_error_x = constrain(sum_error_x, -max_integral, max_integral);
      sum_error_y = constrain(sum_error_y, -max_integral, max_integral);

      // pid math calculations for roll (x) and pitch(y)
      float target_roll = (K_prop * raw_error_x) + (K_int * sum_error_x) + (K_der * (raw_error_x - prev_error_x));
      float target_pitch = (K_prop * raw_error_y) + (K_int * sum_error_y) + (K_der * (raw_error_y - prev_error_y));

      // tilt limit reference: https://www.youtube.com/watch?v=kAaYaZcpbLo&t=140s
      float tilt_mag = sqrt(sq(target_roll) + sq(target_pitch)); // find tilt and limit it if it is too high
      if (tilt_mag > max_tilt_radius) {
          target_roll = target_roll * (max_tilt_radius / tilt_mag);
          target_pitch = target_pitch * (max_tilt_radius / tilt_mag);
      }

      float z[3] = {
        neutHt + platePos[0]*tan(target_roll) + platePos[1]*tan(target_pitch), 
        neutHt + platePos[2]*tan(target_roll) + platePos[3]*tan(target_pitch), 
        neutHt + platePos[4]*tan(target_roll) + platePos[5]*tan(target_pitch)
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

      // Save the raw error for the next derivative calcualtion
      prev_error_x = raw_error_x;
      prev_error_y = raw_error_y;
  }
}