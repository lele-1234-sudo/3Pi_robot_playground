#include "Motors.h"         
#include "PID.h"            
#include "LineSensors.h"    ////状态机版本
#include "Kinematics.h"  
#include "Encoders.h"
#include "Magnetometer.h" 
#include "lcd.h"
#define BUZZER_PIN 6

#define SPEED_INTERVAL 5
#define ALPHA 0.7
#define PID_INTERVAL 10
Motors_c motors; 
LineSensors_c line_sensors; 
Magnetometer_c magnetometer;
Kinematics_c pose; 

PID_c left_pid;
PID_c right_pid;
long last_count_e0;
long last_count_e1;
extern volatile long count_e0;
extern volatile long count_e1;
float demand_left = 0.3;     //目标速度
float demand_right = 0.3;
float line_threshold = 0.1f;// 黑线阈值
float smooth_e0;
float smooth_e1;
int start_time;
int fourmini_time = 0;
float speed_e0 = 0.0;
float speed_e1 = 0.0;
unsigned long speed_last_time = 0;
unsigned long pid_last_time = 0;
LCD_c lcd(0,1,14,17,13,30);
void setup() {
  pinMode( BUZZER_PIN, OUTPUT );
  motors.initialise();

  line_sensors.initialiseForADC();
  magnetometer.initialise();

  setupEncoder0();
  setupEncoder1();
  left_pid.initialise(150,0.001,5);                   //////PID
  right_pid.initialise(150,0.001,5);
  pose.initialise(0, 0, 0);


  lcd.setMaxMinutes(4);
  lcd.startStopwatch();

  Serial.begin(9600);

  for (int i = 0; i < NUM_SENSORS; i++) {
    line_sensors.minimum[i] = 9999; 
    line_sensors.maximum[i] = 0;
  }
  start_time = millis();
//  fourmini_time = millis();

  last_count_e0 = count_e0;
  last_count_e1 = count_e1;
  speed_last_time = millis();
  pid_last_time = millis();
  smooth_e0 = 0.0;
  smooth_e1 = 0.0;
}

enum STATU{
  cali_mag = 0, //磁力
  cali_line, //线
  is_navigation,
  detected_mag,
  go_home,
  arrive_home,
};

bool is_rotate = 1;

enum STATU now_statu = cali_mag;
float detect_threshold = 5.5;       //磁铁
#define ANGLE_THRESHOLD 0.05f       // 角度阈值
#define DISTANCE_THRESHOLD 50.0f    // 距离阈值m)
#define TURN_THRESHOLD 0.03f        // 旋转完成阈值
#define TURN_GAIN 32.0f             // 旋转比例增益
float target_angle = 0.0f;
bool is_turning = false;

//声明
float mag_min[3] = { 9999, 9999, 9999 };
float mag_max[3] = { -9999, -9999, -9999 };
float mag_offset[3];
float mag_scale[3];
float mag_cal[3];
int place_x[] = {0,275,208,270,133,-13,84};////////////////准确的
int place_y[] = {0,-62,-245,-420,-388,-332,-160};///////// 准确的
//int place_x[] = {10,290,198,273,123,-23,124};
//int place_y[] = {10,-72,-245,-418,-368,-315,-140};

unsigned char goal_pose_index = 1;  // 从1点开始

float angle_difference(float source_angle, float target_angle);
void setTurn(float angle);
bool checkTurn();
void mag_calibrate();
void line_calibrate();
void navigation();
void detect_mag();
void push();
void gotohome();
void arrivehome();

void loop() {
  unsigned long current = millis();
  if (!lcd.timeRemaining()) {
    motors.setPWM(0, 0);
    while (1);
  }
  if (current - speed_last_time >= SPEED_INTERVAL) {
     unsigned long elapsed_time = current - speed_last_time;
     long delta_e0 = count_e0 - last_count_e0;
     long delta_e1 = count_e1 - last_count_e1;
     speed_e0 = (float)delta_e0 / elapsed_time;
     speed_e1 = (float)delta_e1 / elapsed_time;
     smooth_e0 = (ALPHA * speed_e0) + ((1.0 - ALPHA) * smooth_e0);
     smooth_e1 = (ALPHA * speed_e1) + ((1.0 - ALPHA) * smooth_e1);
     speed_last_time = current;
     last_count_e0 = count_e0;
     last_count_e1 = count_e1;
     pose.update();
   } 

  if (current - pid_last_time >= PID_INTERVAL) {
      float pwm_l = left_pid.update(demand_left, smooth_e1);
      float pwm_r = right_pid.update(demand_right, smooth_e0);
      motors.setPWM(pwm_l, pwm_r);
    pid_last_time = current;
  }
  if (now_statu == is_navigation) {//只在导航时检测磁铁检测黑线才能过
    detect_mag();
  }

  /////////////////////////////
  switch (now_statu){
    case cali_mag:
      mag_calibrate();
      break;
    case cali_line:
      line_calibrate();
      break;
    case is_navigation:
      navigation();
      break;
    case detected_mag:
      push();
      break;
    case go_home:
      gotohome();
      break;
    case arrive_home:
      arrivehome();
      break;
    default:
      break;
  }
}
  //////////////////////////
float angle_difference(float source_angle, float target_angle) {
  float error = target_angle - source_angle;
  while (error > M_PI){
    error -= 2 * M_PI;
  }
  while (error <= -M_PI) {
    error += 2 * M_PI;
  }
  return error;
}
void setTurn(float angle) {
  target_angle = angle;
  is_turning = true;
  demand_left = 0.0; 
  demand_right = 0.0;
}

bool checkTurn() {
  if (!is_turning) {
    return true;
  }
  float error = angle_difference(pose.theta, target_angle);
  if (fabs(error) < TURN_THRESHOLD) {
    motors.setPWM(0, 0);
    is_turning = false;
    //重置PID
    left_pid.reset();
    right_pid.reset();
    return true;
  }

  float turn_output = error * TURN_GAIN;

  demand_left = -turn_output;
  demand_right = turn_output;
  return false; // 旋转中
}
//实现
void mag_calibrate(){
  if((millis() - start_time) < 6*1000){
    motors.setPWM(-30, 30);
    
    magnetometer.getReadings();
      for (int i = 0; i < 3; i++) {
        float val = magnetometer.readings[i];
        if (val < mag_min[i]) mag_min[i] = val;
        if (val > mag_max[i]) mag_max[i] = val;
      }
    return;
  }
  motors.setPWM(0, 0);
  for (int i = 0; i < 3; i++) {
    mag_offset[i] = (mag_max[i] + mag_min[i]) / 2.0;
    mag_scale[i] = (mag_max[i] - mag_min[i]) / 2.0;
  }
  now_statu = cali_line;
  start_time = millis();
}

void line_calibrate(){
  if((millis() - start_time) <3*1000){
    motors.setPWM(30, -30);
    line_sensors.readSensorsADC();
    for (int i = 0; i < NUM_SENSORS; i++) {
      float val = line_sensors.readings[i];
      if (val < line_sensors.minimum[i]) line_sensors.minimum[i] = val;
      if (val > line_sensors.maximum[i]) line_sensors.maximum[i] = val;
    }
    return;
  }
  motors.setPWM(0, 0);
  now_statu = is_navigation;
  is_rotate = 1;
  start_time = millis();
}

void navigation(){
  float dx,dy;
  if(is_rotate){//旋转
    dy = place_y[goal_pose_index] - pose.y;
    dx = place_x[goal_pose_index] - pose.x;
    float target_theta = atan2(dy, dx);
    if (!is_turning) {
      setTurn(target_theta);
    }
    
    if (checkTurn()) {
      is_rotate = 0;
      demand_left = 0.3;
      demand_right = 0.3;
    }
    
  }else{//is_rotate=0直行
    dx = place_x[goal_pose_index] - pose.x;
    dy = place_y[goal_pose_index] - pose.y;
    float distance = sqrt(dx*dx + dy*dy);
    if(distance < DISTANCE_THRESHOLD){ //到
      motors.setPWM(0,0);
      if(goal_pose_index == 0){
        now_statu = arrive_home;
        return;
      }
      goal_pose_index = goal_pose_index + 1;
      if (goal_pose_index >= 7){
        goal_pose_index = 0;
      }
      is_rotate = 1;//下一个点要先转
      return;
    }
  }
    
      // 仅在直行时运行PID
    unsigned long current_time_nav = millis();//////////////////////////////////////////////////
    if (current_time_nav - pid_last_time >= PID_INTERVAL) {
      pid_last_time = current_time_nav;
      // 使用 3Pi.ino 的通道: left_pid -> smooth_e1, right_pid -> smooth_e0 
      float pwm_left = left_pid.update(demand_left, smooth_e1);
      float pwm_right = right_pid.update(demand_right, smooth_e0);
 
      pwm_left = constrain(pwm_left, -50, 50);
      pwm_right = constrain(pwm_right, -50, 50);
      motors.setPWM(pwm_left, pwm_right);////////////////////////////////////////////////////////
  }
 }


void detect_mag(){
   magnetometer.getReadings();
    for (int i = 0; i < 3; i++) {
      float raw = magnetometer.readings[i];
      mag_cal[i] = (raw - mag_offset[i]) / mag_scale[i];
    }
    float magnitude = sqrt(
      mag_cal[0] * mag_cal[0] +
      mag_cal[1] * mag_cal[1] +
      mag_cal[2] * mag_cal[2]
    );
    if (magnitude > detect_threshold) {
      tone(BUZZER_PIN, 1000, 200);
      motors.setPWM(0,0);
      now_statu = detected_mag;
 }
}

void push(){
  motors.setPWM(20.5, 18);
  line_sensors.calcCalibratedADC();
  bool left_on_line = line_sensors.calibrated[0] < line_threshold || line_sensors.calibrated[1] < line_threshold;
  bool right_on_line = line_sensors.calibrated[3] < line_threshold || line_sensors.calibrated[4] < line_threshold;
  bool any_on_line = left_on_line || right_on_line || line_sensors.calibrated[2] < line_threshold;
  if (any_on_line) {
      motors.setPWM(0, 0);
      tone(BUZZER_PIN, 1000, 200);
      now_statu = go_home;
  };
}
void gotohome(){
  goal_pose_index = 0;
  is_rotate = 1;
  now_statu = is_navigation;
}

void arrivehome() {
  delay(4*1000);
  goal_pose_index = 1;
  is_rotate = 1;
  now_statu = is_navigation;
}
