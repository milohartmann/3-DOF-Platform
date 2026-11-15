#include <Servo.h>
Servo motor1;
Servo motor2;
Servo motor3;

int Vert_Angle[3] = {87,87,92};

void setup() {
  // put your setup code here, to run once:
  motor1.attach(6);
  motor2.attach(9);
  motor3.attach(10);
  motor1.write(Vert_Angle[0]);
  motor2.write(Vert_Angle[1]);
  motor3.write(Vert_Angle[2]);
  delay(500);
  motor1.write(0);
  motor2.write(0);
  motor3.write(0);
  delay(500);
  motor1.write(90);
  motor2.write(90);
  motor3.write(90);
}

void loop() {
  // put your main code here, to run repeatedly:

}
