# Original ver. created by Alyssa Wang
# 
# Modified by Thomas Xanthos - 261202

#include "Arduino.h"
#include "Enes100.h"


int motor1pin1 = 11;
int motor1pin2 = 10;


int motor2pin1 = 6;
int motor2pin2 = 5;


bool stage = false;


#define TRIG_PIN 12
#define ECHO_PIN 13


void setup() {
   Serial.begin(9600);


   pinMode(motor1pin1, OUTPUT);
   pinMode(motor1pin2, OUTPUT);
   pinMode(motor2pin1, OUTPUT);
   pinMode(motor2pin2, OUTPUT);
   pinMode(TRIG_PIN, OUTPUT);
   pinMode(ECHO_PIN, INPUT);


   // Ensure motors start stopped
   setMotor1(0);
   setMotor2(0);




   Enes100.begin("Big Hero 8", DATA, 122, 1120);
   float x = Enes100.getX();
   float y = Enes100.getY();
   float theta = Enes100.getTheta();
   Enes100.println(x);
   Enes100.println(y);
   Enes100.println(theta);
   Enes100.println(Enes100.isVisible());
   Enes100.println(Enes100.isConnected());
}


void loop() {
   float x = Enes100.getX();
   float y = Enes100.getY();
   float theta = Enes100.getTheta();
   Enes100.println(x);
   Enes100.println(y);
   Enes100.println(theta);

   // Go to pylon
   if(!stage){
       faceUpOrDown(0.7, y, theta);
       theta = Enes100.getTheta();
       y = Enes100.getY();

       if (y > 1) {
          moveDown(0.3, y, 0.55);
       } else {
          moveUp(0.3, y, 1.45);
       }
       y = Enes100.getY();

       // Rotate OTV to face the exit side
       turnLeftOrRight(0.5, y, theta);
       theta = Enes100.getTheta();
       y = Enes100.getY();


       stage = true;
   }


   float distance = getDistance();
   Serial.println(distance);


   // Avoid obstacles and go to log
   if (distance > 0.03 || distance == -1.0) {
       setMotor1(255);
       setMotor2(255);
   } else {
       avoidObstacle(distance, y, theta);
       setMotor1(0);
       setMotor2(0);
   }
    delay(50);
}


void setMotor1(int speed) {
   if (speed > 0) {
       analogWrite(motor1pin1, speed);
       digitalWrite(motor1pin2, LOW);
   } else if (speed < 0) {
       digitalWrite(motor1pin1, LOW);
       analogWrite(motor1pin2, -speed);
   } else {
       digitalWrite(motor1pin1, LOW);
       digitalWrite(motor1pin2, LOW);
   }
}


void setMotor2(int speed) {
   if (speed > 0) {
       analogWrite(motor2pin1, speed);
       digitalWrite(motor2pin2, LOW);
   } else if (speed < 0) {
       digitalWrite(motor2pin1, LOW);
       analogWrite(motor2pin2, -speed);
   } else {
       digitalWrite(motor2pin1, LOW);
       digitalWrite(motor2pin2, LOW);
   }
}


float getDistance() {
   digitalWrite(TRIG_PIN, LOW);
   delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);
   delayMicroseconds(10);
   digitalWrite(TRIG_PIN, LOW);

   long duration = pulseIn(ECHO_PIN, HIGH, 30000);

   if (duration == 0) {
       return -1.0;
   }

   float distanceMeters = (duration * 0.0343) / 200.0;
   return distanceMeters;
}


void avoidObstacle(float distance, float y, float theta) {
   if (distance > 0 && distance <= 0.5) {
       faceUpOrDown(0.8, y, theta);
       y = Enes100.getY();
       theta = Enes100.getTheta();

       if (y > 1) {
           moveDown(0.2, y, 0.35);
       } else {
           moveUp(0.2, y, 1.45);
       }
       y = Enes100.getY();
       theta = Enes100.getTheta();
       delay(500);
       turnLeftOrRight(0.7, y, theta);
   }


   distance = getDistance();
   y = Enes100.getY();
   theta = Enes100.getTheta();

   if (distance > 0 && distance <= 0.5) {
       faceUpOrDown(0.8, y, theta);
       y = Enes100.getY();
       theta = Enes100.getTheta();

       if (y > 1) {
           moveDown(0.2, y, 1);
       } else {
           moveUp(0.2, y, 1);
       }
       theta = Enes100.getTheta();
       delay(500);
       turnLeftOrRight(0.7, y, theta);
   }
}


void moveUp(float tolerance, float y, float target) {
   while (y < target - tolerance) {
       setMotor1(-255);
       setMotor2(-255);
       y = Enes100.getY();
       delay(5);
   }
   setMotor1(0);
   setMotor2(0);
}


void moveDown(float tolerance, float y, float target) {
   while (y > target + tolerance) {
       setMotor1(255);
       setMotor2(255);
       y = Enes100.getY();
       delay(5);
   }
   setMotor1(0);
   setMotor2(0);
}


void turnLeftOrRight(float tolerance, float y, float theta) {


   float target = 0;


   float difference = angleDifference(target, theta);


   while (abs(difference) > tolerance) {


       if (difference > 0) {
           // increase theta (same convention as faceUpOrDown)
           setMotor1(180);
           setMotor2(-180);
       } else {
           // decrease theta
           setMotor1(-180);
           setMotor2(180);
       }


       theta = Enes100.getTheta();
       difference = angleDifference(target, theta);
       delay(5);
   }


   setMotor1(0);
   setMotor2(0);
}


void faceUpOrDown(float tolerance, float y, float theta) {
   float target = -1.57;
   if (y > 1) {
       if (theta < target - tolerance) {
           while (theta < target - tolerance) {
               setMotor1(255);
               setMotor2(-255);
               theta = Enes100.getTheta();
               delay(5);
           }
       } else if (theta > target + tolerance) {
           while (theta > target + tolerance) {
               setMotor1(-255);
               setMotor2(255);
               theta = Enes100.getTheta();
               delay(5);
           }
       }
       setMotor1(0);
       setMotor2(0);
   } else {
       target = 1.57;
       if (theta < target - tolerance) {
           while (theta < target - tolerance) {
               setMotor1(180);
               setMotor2(-180);
               theta = Enes100.getTheta();
               delay(5);
           }
       } else if (theta > target + tolerance) {
           while (theta > target + tolerance) {
               setMotor1(-180);
               setMotor2(180);
               theta = Enes100.getTheta();
               delay(5);
           }
       }
       setMotor1(0);
       setMotor2(0);
   }
}


float angleDifference(float target, float current) {
   float difference = target - current;


   while (difference > PI) {
       difference -= 2 * PI;
   }


   while (difference < -PI) {
       difference += 2 * PI;
   }


   return difference;
}
