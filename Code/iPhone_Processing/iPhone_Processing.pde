//References:
// video libary usage, pixel reading/computer vision from Chapter 16 of learning processing
// http://learningprocessing.com/videos/

import processing.video.*;
import processing.serial.*;

Capture video;
Serial arduinoPort;
color trackColor;       

// set default target to center of screen 
int targetX = 320; 
int targetY = 180;
boolean firstClick = true; 

void setup() {
  size(640, 360); 
  
  String[] cameras = Capture.list();         // check for camera availbility
  if (cameras.length > 0) {
    video = new Capture(this, 640, 360, cameras[1]);       // start up second phone camera and link to sketch
    video.start();                                          //start sending video frames
  }
  
  arduinoPort = new Serial(this, Serial.list()[0], 1000000); //assign baud rate and usb port, this provides program to serial for clean shutdown 
  trackColor = color(255, 0, 0);  // set track color to red until ball is clicked on
}

void draw() {
  if (video.available()) {        // check for a new frame
    video.read();                  //pull frame into video object
  }
  
  video.loadPixels();              //load pixels into an array for computer vision processing
  image(video, 0, 0);              //load new frame onto processing window 
  
  // Draw target center
  stroke(255, 0, 0, 150);          
  strokeWeight(2);
  noFill();
  ellipse(targetX, targetY, 30, 30);  //semi transparent target center drawn on target
  
  float avgX = 0;  // add up x and y coordinates of all matching pixles
  float avgY = 0;
  int count = 0;
// algorithm from https://www.youtube.com/watch?v=nCVZHROb_dE --> daniel schiffman computer vision processing tutorial 11.5
  for (int x = 0; x < video.width; x += 4) { // parse pixels in x direction w steps of 4
    for (int y = 0; y < video.height; y += 4) { // parse pixels in y direciton w steps of 4
      int loc = x + y * video.width;
      color currentColor = video.pixels[loc];
      
      float d = dist(red(currentColor), green(currentColor), blue(currentColor), red(trackColor), green(trackColor), blue(trackColor)); //gives rating as to how close colors are 
      
      if (d < 30) { // add to tally if color is pixel is close enough
        avgX += x;
        avgY += y;
        count++;
      }
    }
  }

  if (count > 50) { // if count is large enough (ball is present), find avg location of ball
    avgX = avgX / count;  // 
    avgY = avgY / count;
    
    // draw do on top of ball 
    fill(0, 255, 0);
    noStroke();
    ellipse(avgX, avgY, 16, 16);
    stroke(0, 255, 0);
    strokeWeight(1);
    
    // display current x and y value 
    fill(0, 250);
    noStroke();
    rect(10, 10, 250, 70, 5); 
    fill(255);
    textSize(20);
    text("Current X: " + int(avgX), 20, 40);
    text("Current Y: " + int(avgY), 20, 70);
    
    //transmit location with b for ball position over serial 
    arduinoPort.write("B" + int(avgX) + "," + int(avgY) + "\n");   
    
  } else {
    //ball is not detected
    fill(0, 250);
    noStroke();
    rect(10, 10, 280, 50, 5);
    fill(255, 50, 50);
    textSize(20);
    text("Target Not found ", 20, 40);
    
    // Send "B" target coordinates to have 0 error and level
    arduinoPort.write("B" + targetX + "," + targetY + "\n");
  }
}

void mousePressed() {     // define function for updating tracking (allows for seleceting target location and color on first click then only color calibration 
  int loc = mouseX + mouseY * video.width;    // if mouse is pressed, assign mouse inputs to pixel index
  trackColor = video.pixels[loc];        // grab color of clicked pixel  
  
  if (firstClick) {                      //don't update target location if mouse has already been clicked 
    targetX = mouseX;
    targetY = mouseY;
    firstClick = false;
    
    arduinoPort.write("T" + targetX + "," + targetY + "\n");    // assign t to coords and transmit updated target over serial
    
    println("New center X: " + targetX);
    println("New center Y: " + targetY);
  } else {
    println("Tracking color updated.");
  }
}
