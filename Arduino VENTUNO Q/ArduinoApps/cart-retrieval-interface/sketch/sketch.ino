         /////////////////////////////////////////////  
        //   AI-driven Shopping Cart Retrieval     //
       //        Robot | VENTUNO Q & ROS 2        //
      //       ------------------------          //
     //           (Arduino VENTUNO Q)           //           
    //             by Kutluhan Aktar           // 
   //                                         //
  /////////////////////////////////////////////

//
// Via ROS 2, adjust lift mechanism, control linear actuator, move chassis, and display custom YOLOv11 inference results on a web application.
//
// For more information:
// https://www.kutluhanaktar.com/projects/AI_driven_Shopping_Cart_Retrieval_Robot_VENTUNO_Q_ROS_2
//
//
// Connections
// Arduino VENTUNO Q :  
//                                Pololu DRV8835 Dual Motor Driver Shield
// D9      ------------------------ Motor_1 [Speed]
// D7      ------------------------ Motor_1 [Direction]
// D10     ------------------------ Motor_2 [Speed]
// D8      ------------------------ Motor_2 [Direction]
//                                L298N Dual Motor Driver Module
// D3      ------------------------ ENA [Speed]
// A0      ------------------------ IN1 [Direction]
// A1      ------------------------ IN2 [Direction]
// D6      ------------------------ ENB [Speed]
// A2      ------------------------ IN3 [Direction]
// A3      ------------------------ IN4 [Direction]
//                                TCRT5000 Infrared Sensor Module [First] 
// GND     ------------------------ GND
// 5V      ------------------------ VCC
// A4      ------------------------ OUT
//                                TCRT5000 Infrared Sensor Module [Second] 
// GND     ------------------------ GND
// 5V      ------------------------ VCC
// A5      ------------------------ OUT
//                                Keyes Anode RGB LED Module 
// 5V      ------------------------ V
// D2      ------------------------ R
// D4      ------------------------ B
// D13     ------------------------ G
//                                Micro Switch (A)
// D11     ------------------------ +
//                                Micro Switch (B)
// D12     ------------------------ +



// Include the required libraries:
#include <Arduino_RouterBridge_ROS.h>
#include <DRV8835MotorShield.h>

// Declare the micro DC gear motor class instance.
/*
  For both gear motors, the speed value should be between -400 and 400. The motors brake at 0 speed.
  Positive speeds correspond to motor current flowing from M*A to M*B. Negative speeds correspond to motor current flowing from M*B to M*A.
*/
DRV8835MotorShield gear_motors;

// Declare the TCRT5000 infrared sensor (optical reflective) pins.
#define infrared_sensor_1_pin    A4
#define infrared_sensor_2_pin    A5

// Define RGB LED pins.
int r_pin = D2,
    b_pin = D4,
    g_pin = D13;

// Define the micro switch pins.
#define m_switch_A               D11
#define m_switch_B               D12

/*
  Declare a struct containing robot operation states, chassis motor configurations, and gear motor configurations.
*/
struct robot{
  // Robot chassis.
  struct chassis{
    static constexpr int motor_num = 2;
    int EN[motor_num] = {D3, D6}; // ENA, ENB
    int IN[motor_num*2] = {A0, A1, A2, A3}; // IN1, IN2, IN3, IN4
    int speed[motor_num] = {120, 120};
    int latest_heading = 90,
        heading_cycle = 0,
        move_dir = 0;
    volatile boolean move = false,
                     change_heading = false,
                     move_timer = false,
                     change_heading_timer = false,
                     halt = false;
    unsigned long offset_count = 0;
    const unsigned long move_offset = 1000000 * 2;
    const unsigned long heading_offset[2] = {1000000 * 2, 1000000 * 4};
  } chassis;  
  
  // Lift mechanism.
  struct lift{
    float latest_pos = 0;
    volatile boolean move = false,
                     to_home = false,
                     to_preset = false,
                     move_timer = false,
                     marker_delay = false,
                     marker_timer = false;
    int move_dir = 0;
    static constexpr int preset_num = 4;
    const float preset_height[preset_num] = {0, 15, 20, 25};
    int target_preset = -1;
    unsigned long offset_count = 0,
                  marker_offset_count = 0;
    const unsigned long move_offset = 1000000 / 2,
                        marker_offset = 1000000 * 2;
    
  } lift;

  // Linear actuator.
  struct actuator{
    float latest_pos = 0;
    volatile boolean move = false,
                     to_home = false,
                     to_max = false,
                     move_timer = false;
    int move_dir = 0;
    unsigned long offset_count = 0;
    const unsigned long move_offset = 1000000 * 1;    
  } actuator;

};

// Define data holders.
struct robot robot;
int infrared_sensor_1_val, infrared_sensor_2_val;


void setup() {
  /*
    Initiate the Arduino Router ROS background Linux service to establish data transfer between Qualcomm Linux MPU and STM32 MCU.
  */
  Bridge.begin();
  /*
    Register the RPC callback by providing the associated functions to the MPU.
  */
  Bridge.provide("update_motors", updateMotors);
  Bridge.provide("update_lift", updateLift);
  Bridge.provide("update_actuator", updateActuator);
  Bridge.provide("update_cart_detection", updateDetection);
  
  // Initiate the integrated App Lab serial monitor for debugging once enabled.
  Serial.begin();

  // Register pin configurations.
  for(int i=0; i<robot.chassis.motor_num; i++) {
    pinMode(robot.chassis.EN[i], OUTPUT);
  }
  for(int i=0; i<robot.chassis.motor_num*2; i++) {
    pinMode(robot.chassis.IN[i], OUTPUT);
    digitalWrite(robot.chassis.IN[i], LOW);
  }  
  pinMode(infrared_sensor_1_pin, INPUT); pinMode(infrared_sensor_2_pin, INPUT);
  pinMode(r_pin, OUTPUT); pinMode(b_pin, OUTPUT); pinMode(g_pin, OUTPUT);
  digitalWrite(r_pin, HIGH); digitalWrite(b_pin, HIGH); digitalWrite(g_pin, HIGH);
  pinMode(m_switch_A, INPUT_PULLUP); pinMode(m_switch_B, INPUT_PULLUP);

}

void loop() {
  get_infrared_values(false);

  // Perform robot features counting microseconds to avoid using delays, which would cause runtime errors with the Arduino Router ROS service.
  robot_main(true);

  delay(20);

}

void get_infrared_values(boolean _debug){
  infrared_sensor_1_val = digitalRead(infrared_sensor_1_pin);
  infrared_sensor_2_val = digitalRead(infrared_sensor_2_pin);
  // To avoid detecting same markers consequtively, add some delay before sending data after first detection.
  if(robot.lift.marker_delay){
    // Init timer.
    if(robot.lift.marker_timer){
      robot.lift.marker_offset_count = micros();
      robot.lift.marker_timer = false;
    }
    // Stop new readings.
    if(micros() - robot.lift.marker_offset_count <= robot.lift.marker_offset){
      infrared_sensor_1_val = 0;
      infrared_sensor_2_val = 0;
    }else{
      robot.lift.marker_delay = false;
    }
  }
  // Start delay.
  if(infrared_sensor_1_val || infrared_sensor_2_val){
    robot.lift.marker_delay = true;
    robot.lift.marker_timer = true;
  }
  if(_debug){ Serial.print(infrared_sensor_1_val); Serial.print("\t\t"); Serial.print(infrared_sensor_2_val); Serial.print("\t\t"); }
}

void robot_chassis_operations(boolean _debug){
  // Stop movement if requested.
  if(robot.chassis.halt){
    l298n_motor_control("motor_1", "halt");
    l298n_motor_control("motor_2", "halt");
    robot.chassis.halt = false;
    if(_debug) Serial.println("[Chassis] Stopped!");
  }else{
    // Decide measurements and velocity by microseconds.
    if(robot.chassis.move){
      // Init timer.
      if(robot.chassis.move_timer){
        robot.chassis.offset_count = micros();
        robot.chassis.move_timer = false;
      }
      // Move motors accordingly.
      if(micros() - robot.chassis.offset_count <= robot.chassis.move_offset){
        if(robot.chassis.move_dir == 1){
          l298n_motor_control("motor_1", "forward");
          l298n_motor_control("motor_2", "forward");
          if(_debug) Serial.println("[Chassis] Moving forward!");
        }else if(robot.chassis.move_dir == 2){
          l298n_motor_control("motor_1", "backward");
          l298n_motor_control("motor_2", "backward");
          if(_debug) Serial.println("[Chassis] Moving backward!");
        }
      }else{
        // Clear configurations. 
        robot.chassis.move = false;
        robot.chassis.move_dir = 0;
        l298n_motor_control("motor_1", "halt");
        l298n_motor_control("motor_2", "halt");        
        if(_debug) Serial.println("[Chassis] Move completed!");
      }
    }
    // Decide robot heading changes by manually generated odometry data.
    if(robot.chassis.change_heading){
      // Init timer.
      if(robot.chassis.change_heading_timer){
        robot.chassis.offset_count = micros();
        robot.chassis.change_heading_timer = false;
      }
      // Change robot heading by moving motors accordingly.
      if(micros() - robot.chassis.offset_count <= robot.chassis.heading_offset[abs(robot.chassis.heading_cycle)]){
        if(robot.chassis.heading_cycle < 0){
          l298n_motor_control("motor_1", "backward");
          l298n_motor_control("motor_2", "forward");
          if(_debug) Serial.println("[Chassis] Turn clockwise!");
        }else if(robot.chassis.heading_cycle > 0){
          l298n_motor_control("motor_1", "forward");
          l298n_motor_control("motor_2", "backward");  
          if(_debug) Serial.println("[Chassis] Turn counter-clockwise!");
        }
      }else{
        // Clear configurations.
        robot.chassis.change_heading = false;
        robot.chassis.heading_cycle = 0;
        l298n_motor_control("motor_1", "halt");
        l298n_motor_control("motor_2", "halt");        
        if(_debug) Serial.println("[Chassis] Turn completed!");
      }
    }
  }
}

void robot_lift_operations(boolean _debug){
  // Homing.
  if(robot.lift.to_home == true) {
    gear_motors.setM1Speed(400);
    if(_debug) Serial.println("[Lift] Homing started!");
    if(!digitalRead(m_switch_A)){
      gear_motors.setM1Speed(0);
      robot.lift.to_home = false;
      if(_debug) Serial.println("[Lift] Homing completed!");
    }
    return;
  }
  // Moving to a preset height.
  if(robot.lift.to_preset == true){
    gear_motors.setM1Speed(-200);
    // Count markers until reaching the target preset height.
    if(infrared_sensor_1_val){
      robot.lift.target_preset--;
      if(_debug){ Serial.print("[Lift] Moving to preset: "); Serial.println(robot.lift.target_preset); }
      if(robot.lift.target_preset == 0){
        // Clear configurations.
        gear_motors.setM1Speed(0);
        robot.lift.to_preset = false;
        robot.lift.target_preset = -1;
        if(_debug){ Serial.print("[Lift] Moved to the preset!"); }
      }
    }
    return;
  }
  // Usual movement.
  if(robot.lift.move){
    // Init timer.
    if(robot.lift.move_timer){
      robot.lift.offset_count = micros();
      robot.lift.move_timer = false;
    }
    // Set direction.
    if(robot.lift.move_dir == 1){
      gear_motors.setM1Speed(200);
    }else if(robot.lift.move_dir == 2){
      gear_motors.setM1Speed(-200);
    }
    // Move by microseconds.
    if(micros() - robot.lift.offset_count > robot.lift.move_offset){
      // Clear configurations.
      gear_motors.setM1Speed(0);
      robot.lift.move = false;
      robot.lift.move_dir = 0;
      if(_debug) Serial.println("[Lift] Moved successfully!");
    }
  }
}

void robot_actuator_operations(boolean _debug){
  // Homing.
  if(robot.actuator.to_home == true) {
    gear_motors.setM2Speed(400);
    if(_debug) Serial.println("[Actuator] Homing started!");
    if(!digitalRead(m_switch_B)){
      gear_motors.setM2Speed(0);
      robot.actuator.to_home = false;
      if(_debug) Serial.println("[Actuator] Homing completed!");
    }
    return;
  }
  // Moving to the maximum position (extended).
  if(robot.actuator.to_max == true){
    gear_motors.setM2Speed(-400);
    // Once the marker detected stop the actuator.
    if(infrared_sensor_2_val){
      gear_motors.setM2Speed(0);
      robot.actuator.to_max = false;
      if(_debug){ Serial.print("[Actuator] Reached maximum extension."); }
      
    }
    return;
  }
  // Usual movement.
  if(robot.actuator.move){
    // Init timer.
    if(robot.actuator.move_timer){
      robot.actuator.offset_count = micros();
      robot.actuator.move_timer = false;
    }
    // Set direction.
    if(robot.actuator.move_dir == 1){
      gear_motors.setM2Speed(400);
    }else if(robot.actuator.move_dir == 2){
      gear_motors.setM2Speed(-400);
    }
    // Move by microseconds.
    if(micros() - robot.actuator.offset_count > robot.actuator.move_offset){
      // Clear configurations.
      gear_motors.setM2Speed(0);
      robot.actuator.move = false;
      robot.actuator.move_dir = 0;
      if(_debug) Serial.println("[Actuator] Moved successfully!");
    }
  }  
}

void robot_main(boolean _debug){
  robot_chassis_operations(_debug);
  robot_lift_operations(_debug);
  robot_actuator_operations(_debug);  
}

void l298n_motor_control(String motor, String _dir){
  if(motor == "motor_1"){
    analogWrite(robot.chassis.EN[0], robot.chassis.speed[0]);
    if(_dir == "forward"){
      digitalWrite(robot.chassis.IN[0], HIGH);
      digitalWrite(robot.chassis.IN[1], LOW);
    }else if(_dir == "backward"){
      digitalWrite(robot.chassis.IN[0], LOW);
      digitalWrite(robot.chassis.IN[1], HIGH);
    }else if(_dir == "halt"){
      digitalWrite(robot.chassis.IN[0], LOW);
      digitalWrite(robot.chassis.IN[1], LOW);
    }
  }else if(motor == "motor_2"){
    analogWrite(robot.chassis.EN[1], robot.chassis.speed[1]);
    if(_dir == "forward"){
      digitalWrite(robot.chassis.IN[2], HIGH);
      digitalWrite(robot.chassis.IN[3], LOW);
    }else if(_dir == "backward"){
      digitalWrite(robot.chassis.IN[2], LOW);
      digitalWrite(robot.chassis.IN[3], HIGH);
    }else if(_dir == "halt"){
      digitalWrite(robot.chassis.IN[2], LOW);
      digitalWrite(robot.chassis.IN[3], LOW);
    }
  }
}

void operation_signal(String color){
  // Clear.
  digitalWrite(r_pin, HIGH); digitalWrite(b_pin, HIGH); digitalWrite(g_pin, HIGH);
  // Show.
  if(color == "red"){
    digitalWrite(r_pin, LOW);
  }else if(color == "yellow"){
    digitalWrite(r_pin, LOW);
    digitalWrite(g_pin, LOW);
  }else if(color == "green"){
    digitalWrite(g_pin, LOW);
  }else if(color == "magenta"){
    digitalWrite(r_pin, LOW);
    digitalWrite(b_pin, LOW);
  }  
}


/*
  Functions specific to communicate with ROS 2 topics via the integrated Arduino Router Bridge ROS background Linux service.
*/

void updateMotors(float x, float y, float heading) {
  // Wait if chassis is moving already.
  if(robot.chassis.change_heading == false && robot.chassis.move == false){
    if(x == 0 && y == 0){
      robot.chassis.halt = true;
    }else{
      // Convert approximate speed values.
      float speed_val = 0.0;
      if(abs(x) > 0.0){
        speed_val = abs(x);
      }
      if(abs(y) > 0.0){
        speed_val = abs(y);
      }
      float scaled_speed = 100.0*speed_val;
      int req_speed = map((int)scaled_speed, 0, 150, 0, 255);
      for(int i=0; i<robot.chassis.motor_num; i++){
        robot.chassis.speed[i] = req_speed;
      }
      // Decide chassis movement pattern based on the given heading degree.
      if(robot.chassis.latest_heading != heading){
        robot.chassis.change_heading = true;
        robot.chassis.change_heading_timer = true;
        int header_diff = heading - robot.chassis.latest_heading;
        if(header_diff == 270) header_diff = 90;
        if(header_diff == -270) header_diff = -90;
        if(header_diff == 90){
          robot.chassis.heading_cycle = 1;
        }else if(header_diff == -90){
          robot.chassis.heading_cycle = -1;
        }else if(header_diff == 180){
          robot.chassis.heading_cycle = 2;
        }
        else if(header_diff == -180){
          robot.chassis.heading_cycle = -2;
        }
        robot.chassis.latest_heading = heading;
      }else{
        // Manual movement direction estimations.
        robot.chassis.move = true;
        robot.chassis.move_timer = true;
        if(x > 0.1 || y > 0.1){
          robot.chassis.move_dir = 1;
        }else if(x < -0.1 || y < -0.1){
          robot.chassis.move_dir = 2;
        }
      }
    }
  }
}

void updateLift(float _height){
  // Check whether preset requested.
  for(int i=0; i < robot.lift.preset_num; i++){
    if(_height == robot.lift.preset_height[i]){
      // Init procedure to go to the target preset height.
      robot.lift.to_home = true;
      robot.lift.to_preset = true;
      robot.lift.target_preset = i+1;
      robot.lift.latest_pos = _height;
      return;
     }
  }
  // Usual movement.
  robot.lift.move = true;
  robot.lift.move_timer = true;
  if(robot.lift.latest_pos - _height > 0){
    robot.lift.move_dir = 1;
  }else if(robot.lift.latest_pos - _height < 0){
    robot.lift.move_dir = 2;
  }
  robot.lift.latest_pos = _height;
}

void updateActuator(float _stroke){
  // Check whether position requested.
  if(_stroke == 0){
    robot.actuator.to_home = true;
  }else if(_stroke == 100){
    robot.actuator.to_home = true;
    robot.actuator.to_max = true;
  }else{
    // Usual movement
    robot.actuator.move = true;
    robot.actuator.move_timer = true;
    if(robot.actuator.latest_pos - _stroke > 0){
      robot.actuator.move_dir = 1;
    }else if(robot.actuator.latest_pos - _stroke < 0){
      robot.actuator.move_dir = 2;
    }
  }
  robot.actuator.latest_pos = _stroke;
}

void updateDetection(String _detected){
  // Obtain the detection result from the Edge Impulse ROS package, running the custom YOLO11 model for shopping cart detection.
  Serial.println("Edge Impulse ROS: " + _detected);
  if(_detected == "empty_cart"){
    operation_signal("green");
  }else if(_detected == "full_cart"){
    operation_signal("yellow");
  }
  else if(_detected == "person"){
    operation_signal("red");
  }
  else{
    operation_signal("magenta");
  } 
}