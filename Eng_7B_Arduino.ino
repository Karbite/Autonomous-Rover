/*
Team name: Egypt Property Engineers
Team: Sumaya Elgharbaoui, Malia Lamb, Nathan Apelgren
Derrick Phung, Yuki Matsuoka, Greg Wollard, Tyler Peterson
Last edit: 3/19/2025
The rover is coded to follow a line first and then move on to
object tracking when it hits a thick, wide black line. The camera
will then get the position of the object and move towards it. The
rover will then grab the object and lift it up. The rover will then
stop any other actions and end.
*/

const int IR_left_sensor = 8;
const int IR_right_sensor = 9;
const int IR_mid_sensor = 4;
const int horizontal_claw_pin = A0;
const int vertical_claw_pin = A1;

int state = 0;
int vertical_claw_position = 95;

const int CENTER_X = 150;     // The x-position that represents the center of the camera's view
const int TARGET_WIDTH = 200; // The object's width when it is close enough to grab
const float Kp = 1.5;         // Proportional gain for turning control (used for feedback)
const int MAX_SPEED = 255;    // Maximum motor speed
const int MIN_SPEED = 50;     // Minimum motor speed (ensures the robot moves instead of stalling)
const int FORWARD_SPEED = 150; // Speed for moving forward when approaching the object
const int TURN_THRESHOLD = 5; // How close the object must be to the center before moving forward

 #include "CytronMotorDriver.h" // Controls the left and right drive motors
 #include <Pixy2.h>  // Allows communication with the Pixy2 camera
 #include <Servo.h>  // Controls the servo motor for the claw

CytronMD left_motor(PWM_DIR, 6, 7);
CytronMD right_motor(PWM_DIR, 3, 2);

Pixy2 pixy;
Servo horizontal_claw; // 50-120
Servo vertical_claw; // 95-120

/*
The function will assign pins to the sensors and servos.
It will make sure that the claw is open and it is at its
starting position. It will also turn on the camera to set
it up.
*/
void setup()
{
  // put your setup code here, to run once:
  Serial.begin(115200);
  pinMode(IR_left_sensor, INPUT);
  pinMode(IR_right_sensor, INPUT);
  pinMode(IR_mid_sensor, INPUT);
  horizontal_claw.attach(horizontal_claw_pin);  
  horizontal_claw.write(50);   // Start with the claw open
  vertical_claw.attach(vertical_claw_pin);
  vertical_claw.write(90); // Make the claw open
  pixy.init();     // Initialize Pixy2 camera
  Serial.flush();
}

// Sets the speed for the motors depending on values given
void turn_both(int left, int right)
{
  left_motor.setSpeed(left);
  right_motor.setSpeed(right);
}

/*
The function will make a rover follow a line. It uses
turn state to decide on its direction. Turn_state would
be the addition of left sensor values times 2 and the
right sensor. 0 and 3 of turn state would be to go 
straight, 1 would be to turn right, and 2 would be
to turn left. Depending on whether the middle sensor
detects black, the speed will vary. If the the sensor is
on black, the speed will be higher. If not the rover will
rotate instead of turning for precision and accuracy.
Once all 3 sensors detect black, it will move on to the
object tracking by changing state.
*/
void line_following()
{
  // Use 3 ir sensors
  int left_sensor = digitalRead(IR_left_sensor);
  int right_sensor = digitalRead(IR_right_sensor);
  int mid_sensor =  digitalRead(IR_mid_sensor);
  int turn_state = (left_sensor * 2) + right_sensor;

  // Turn state is used to go straight, left, or right
  switch(mid_sensor)
  {
    // Middle sensor doesn't detect black
    case 0:
      switch(turn_state)
      {
        case 0:
          turn_both(-150, 150);
          break;
        case 1:
          // Rotate to the right

          turn_both(110, 110);
          break;
        case 2:
          // Rotate to the left
          
          turn_both(-110, -110);
          break;
        case 3:
          turn_both(-130, 130);
          break; 
      }

      break;
    // Middle sensor detects black
    case 1:
      switch(turn_state)
      {
        case 0:
          turn_both(-160, 160);
          break;
        case 1:
          // Right sensor turns black and turn right
          // Right motor will slow down
          
          turn_both(-80, 120);
          break;
        case 2:
          // Left sensor turns black and turn left
          // Left motor will slow down
          
          turn_both(-120, 80);
          break;
        case 3:
          turn_both(0, 0);
          state = 1;
          break;
      }

      break;
    
    // Middle sensor doesn't get a value of 1 or 0
    default:
      turn_both(0, 0);
      break;
  }
}

// Fails on thin corners and tight turns, Passed basic test
// Used for preliminary testing only
/*
The function will make a rover follow a line. It uses
turn state to decide on its direction. Turn_state would
be the addition of left sensor values times 2 and the
right sensor. 0 and 3 of turn state would be to go 
straight, 1 would be to turn right, and 2 would be
to turn left. However, this time the middle sensor is 
not used so it only turns and doesn't rotate.
*/
void test_line_following()
{
  int left_sensor = digitalRead(IR_left_sensor);
  int right_sensor = digitalRead(IR_right_sensor);
  int turn_state = (left_sensor * 2) + right_sensor; 

  switch(turn_state)
  {
    case 0:
      turn_both(-60, 60);
      // print(0)
      break;
    case 1:
      turn_both(-160, 40);
      // print(1)
      break;
    case 2:
      turn_both(-40, 160);
      // print(2)
      break;
    case 3:
      turn_both(-200, 200);
      // print(3)
      break;
  }
}

/*
The function will get the signatures from the pixy cam and
its coordinates. It checks whether the object is at the center
and close enough. If it is, it will grab the object and end. Else
it will move forwards. If the object is to the right, it will turn
right first and the same process if the object is to the left.
*/
void track_object() {
    pixy.ccc.getBlocks();

    if (pixy.ccc.numBlocks)
    {
      int x_coord = pixy.ccc.blocks[0].m_x;
      int width = pixy.ccc.blocks[0].m_width;
      int x_error = x_coord - CENTER_X;
      int turn_speed = constrain(abs(x_error) * Kp, MIN_SPEED, MAX_SPEED);

      if (abs(x_error) <= TURN_THRESHOLD)
      {
        if (width < TARGET_WIDTH)
        {
          turn_both(-FORWARD_SPEED-70, FORWARD_SPEED+70);
        }
        else
        {
          state = 2;
        }
      }
      else if (x_error > 0)
      {
        turn_both(-turn_speed/2, turn_speed);
      }
      else
      {
        turn_both(-turn_speed, turn_speed/2);
      }
    }
    else
    {
      turn_both(0, 0);
    }
}

/*
The function will stop the motors and make the 
claw close. It will then lift the object and end.
*/
void grab_object() {
    turn_both(0, 0);
    horizontal_claw.write(120);
    delay(1000);
    vertical_claw.write(160);
    state = 3;
}

/*
The loop will call the necessary function based on what value
the state is. State will begin at 0 to be line following and
increment by 1 to get through all the processes.
*/
void loop()
{
  // put your main code here, to run repeatedly:
  switch(state)
  {
    case 0:
      line_following();
      break;
    case 1:
      track_object();
      break;
    case 2:
      grab_object();
      break;
  }
}
