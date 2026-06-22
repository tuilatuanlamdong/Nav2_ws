// #include <Arduino.h>
// #include <math.h>
// #include <micro_ros_platformio.h>

// #include <rcl/rcl.h>
// #include <rclc/rclc.h>
// #include <rclc/executor.h>

// #include <geometry_msgs/msg/twist.h>
// #include <nav_msgs/msg/odometry.h>
// #include <std_msgs/msg/float32_multi_array.h>
// #include <rosidl_runtime_c/string_functions.h>

// // =====================================================
// // ENCODER PINS - GIỮ THEO FILE GỐC CỦA BẠN
// // =====================================================
// #define LEFT_A   18
// #define LEFT_B   19
// #define RIGHT_A  32
// #define RIGHT_B  33

// // =====================================================
// // BTS7960 MOTOR PINS - GIỮ THEO FILE GỐC
// // =====================================================
// #define LEFT_RPWM   26
// #define LEFT_LPWM   25

// #define RIGHT_RPWM  27
// #define RIGHT_LPWM  14

// // =====================================================
// // PWM CHANNELS
// // =====================================================
// #define LEFT_RPWM_CH   0
// #define LEFT_LPWM_CH   1
// #define RIGHT_RPWM_CH  2
// #define RIGHT_LPWM_CH  3

// #define PWM_FREQ  20000
// #define PWM_RES   8

// // Bản PID dùng PWM_MAX lớn hơn bản gốc
// #define PWM_MAX   220
// #define PWM_MIN   70

// // =====================================================
// // ROBOT PARAM - GIỮ THEO FILE GỐC
// // =====================================================
// #define WHEEL_RADIUS   0.10      // m, bánh đường kính 20cm
// #define WHEEL_BASE     0.50      // m, khoảng cách 2 bánh 50cm
// #define TICKS_PER_REV  5184.0    // tick / 1 vòng bánh

// #define WHEEL_CIRCUMFERENCE (2.0 * M_PI * WHEEL_RADIUS)

// // Giới hạn RPM an toàn
// #define MAX_TARGET_RPM 60.0

// // =====================================================
// // LOOP RATE
// // =====================================================
// #define PID_PERIOD_MS   20      // 50Hz
// #define ODOM_PERIOD_MS  33      // ~30Hz
// #define RPM_PUB_MS      200     // 5Hz debug RPM

// // Nếu mất cmd_vel quá 500ms thì dừng
// #define CMD_TIMEOUT_MS  500

// // micro-ROS baud
// #define MICRO_ROS_BAUD  921600

// // =====================================================
// // MOTOR DIRECTION
// // Nếu robot đi tới mà bị lùi thì đổi true/false
// // =====================================================
// bool LEFT_INVERT  = true;
// bool RIGHT_INVERT = true;

// // Nếu quay trái/phải bị ngược thì đổi 1.0 thành -1.0
// float TURN_SIGN = 1.0;

// // =====================================================
// // PID PARAMS - LẤY TỪ FILE PID CỦA BẠN
// // =====================================================
// float KP_LEFT  = 5.6;
// float KI_LEFT  = 6.0;
// float KD_LEFT  = 0.5;

// float KP_RIGHT = 5.6;
// float KI_RIGHT = 6.0;
// float KD_RIGHT = 0.5;

// // =====================================================
// // FEEDFORWARD MODEL
// // PWM = OFFSET + SLOPE * RPM
// // =====================================================
// float FF_OFFSET_LEFT  = 31.0;
// float FF_SLOPE_LEFT   = 2.5;

// float FF_OFFSET_RIGHT = 31.0;
// float FF_SLOPE_RIGHT  = 2.5;

// // =====================================================
// // RAMP + FILTER
// // =====================================================
// #define RPM_RAMP_PER_SEC 80.0
// #define RPM_FILTER_ALPHA 0.35
// #define INTEGRAL_LIMIT   80.0

// // =====================================================
// // ENCODER VARIABLES
// // =====================================================
// volatile int32_t left_ticks = 0;
// volatile int32_t right_ticks = 0;

// volatile uint8_t left_last_state = 0;
// volatile uint8_t right_last_state = 0;

// // Tick dùng cho PID
// int32_t last_left_pid_ticks = 0;
// int32_t last_right_pid_ticks = 0;

// // Tick dùng cho odom
// int32_t last_left_odom_ticks = 0;
// int32_t last_right_odom_ticks = 0;

// // =====================================================
// // RPM VARIABLES
// // =====================================================
// float left_rpm_raw = 0.0;
// float right_rpm_raw = 0.0;

// float left_rpm = 0.0;
// float right_rpm = 0.0;

// // Lệnh RPM đổi ra từ /cmd_vel
// float target_left_cmd_rpm = 0.0;
// float target_right_cmd_rpm = 0.0;

// // Target sau ramp
// float target_left_rpm = 0.0;
// float target_right_rpm = 0.0;

// // =====================================================
// // PID STATE
// // =====================================================
// float left_integral = 0.0;
// float right_integral = 0.0;

// float left_last_error = 0.0;
// float right_last_error = 0.0;

// int last_left_pwm = 0;
// int last_right_pwm = 0;

// unsigned long last_pid_time = 0;
// unsigned long last_cmd_time = 0;
// unsigned long last_rpm_pub_time = 0;

// // =====================================================
// // ODOM STATE
// // =====================================================
// double x_pos = 0.0;
// double y_pos = 0.0;
// double yaw = 0.0;

// double meter_per_tick = WHEEL_CIRCUMFERENCE / TICKS_PER_REV;
// unsigned long last_odom_time = 0;

// // =====================================================
// // CMD_VEL STATE
// // =====================================================
// float cmd_linear_x = 0.0;
// float cmd_angular_z = 0.0;

// // =====================================================
// // MICRO-ROS VARIABLES
// // =====================================================
// rcl_node_t node;
// rclc_support_t support;
// rcl_allocator_t allocator;
// rclc_executor_t executor;

// rcl_subscription_t cmd_sub;
// rcl_publisher_t odom_pub;
// rcl_publisher_t rpm_pub;
// rcl_timer_t odom_timer;

// geometry_msgs__msg__Twist cmd_msg;
// nav_msgs__msg__Odometry odom_msg;
// std_msgs__msg__Float32MultiArray rpm_msg;

// float rpm_data[10];

// // =====================================================
// // ENCODER DECODE X4
// // =====================================================
// int8_t decodeEncoder(uint8_t last_state, uint8_t new_state)
// {
//   if ((last_state == 0 && new_state == 1) ||
//       (last_state == 1 && new_state == 3) ||
//       (last_state == 3 && new_state == 2) ||
//       (last_state == 2 && new_state == 0))
//   {
//     return 1;
//   }

//   if ((last_state == 0 && new_state == 2) ||
//       (last_state == 2 && new_state == 3) ||
//       (last_state == 3 && new_state == 1) ||
//       (last_state == 1 && new_state == 0))
//   {
//     return -1;
//   }

//   return 0;
// }

// // =====================================================
// // LEFT ENCODER ISR
// // =====================================================
// void IRAM_ATTR leftISR()
// {
//   uint8_t a = digitalRead(LEFT_A);
//   uint8_t b = digitalRead(LEFT_B);
//   uint8_t state = (a << 1) | b;

//   // Bánh trái đi tới thì tick dương
//   left_ticks -= decodeEncoder(left_last_state, state);

//   left_last_state = state;
// }

// // =====================================================
// // RIGHT ENCODER ISR
// // =====================================================
// void IRAM_ATTR rightISR()
// {
//   uint8_t a = digitalRead(RIGHT_A);
//   uint8_t b = digitalRead(RIGHT_B);
//   uint8_t state = (a << 1) | b;

//   // Bánh phải đi tới thì tick dương
//   right_ticks += decodeEncoder(right_last_state, state);

//   right_last_state = state;
// }

// // =====================================================
// // MOTOR CONTROL BTS7960
// // =====================================================
// void rawSetMotor(int rpwm_ch, int lpwm_ch, int pwm)
// {
//   pwm = constrain(pwm, -PWM_MAX, PWM_MAX);

//   if (pwm > 0)
//   {
//     ledcWrite(rpwm_ch, pwm);
//     ledcWrite(lpwm_ch, 0);
//   }
//   else if (pwm < 0)
//   {
//     ledcWrite(rpwm_ch, 0);
//     ledcWrite(lpwm_ch, -pwm);
//   }
//   else
//   {
//     ledcWrite(rpwm_ch, 0);
//     ledcWrite(lpwm_ch, 0);
//   }
// }

// void setLeftMotor(int pwm)
// {
//   if (LEFT_INVERT)
//   {
//     pwm = -pwm;
//   }

//   rawSetMotor(LEFT_RPWM_CH, LEFT_LPWM_CH, pwm);
// }

// void setRightMotor(int pwm)
// {
//   if (RIGHT_INVERT)
//   {
//     pwm = -pwm;
//   }

//   rawSetMotor(RIGHT_RPWM_CH, RIGHT_LPWM_CH, pwm);
// }

// void stopMotors()
// {
//   setLeftMotor(0);
//   setRightMotor(0);

//   target_left_cmd_rpm = 0.0;
//   target_right_cmd_rpm = 0.0;

//   target_left_rpm = 0.0;
//   target_right_rpm = 0.0;

//   left_integral = 0.0;
//   right_integral = 0.0;

//   left_last_error = 0.0;
//   right_last_error = 0.0;

//   last_left_pwm = 0;
//   last_right_pwm = 0;
// }

// // =====================================================
// // PID FUNCTIONS
// // =====================================================
// float rampTarget(float current, float target, float dt)
// {
//   float max_delta = RPM_RAMP_PER_SEC * dt;
//   float diff = target - current;

//   if (diff > max_delta)
//   {
//     return current + max_delta;
//   }

//   if (diff < -max_delta)
//   {
//     return current - max_delta;
//   }

//   return target;
// }

// float computeFeedForward(float target_rpm, float offset, float slope)
// {
//   if (fabs(target_rpm) < 1.0)
//   {
//     return 0.0;
//   }

//   float sign = (target_rpm >= 0.0) ? 1.0 : -1.0;
//   return sign * (offset + slope * fabs(target_rpm));
// }

// int applyMinPwm(int pwm, float target_rpm)
// {
//   if (fabs(target_rpm) < 1.0)
//   {
//     return 0;
//   }

//   if (pwm > 0 && pwm < PWM_MIN)
//   {
//     pwm = PWM_MIN;
//   }

//   if (pwm < 0 && pwm > -PWM_MIN)
//   {
//     pwm = -PWM_MIN;
//   }

//   return pwm;
// }

// int computePID(
//   float target_rpm,
//   float measured_rpm,
//   float &integral,
//   float &last_error,
//   float kp,
//   float ki,
//   float kd,
//   float ff_offset,
//   float ff_slope,
//   float dt
// )
// {
//   if (fabs(target_rpm) < 1.0)
//   {
//     integral = 0.0;
//     last_error = 0.0;
//     return 0;
//   }

//   float error = target_rpm - measured_rpm;

//   // Chỉ tích phân khi lỗi không quá lớn, tránh integral bị quá đà
//   if (fabs(error) < 8.0)
//   {
//     integral += error * dt;
//     integral = constrain(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
//   }

//   float derivative = (error - last_error) / dt;
//   last_error = error;

//   float feedforward = computeFeedForward(target_rpm, ff_offset, ff_slope);
//   float correction = kp * error + ki * integral + kd * derivative;

//   float output = feedforward + correction;

//   int pwm = (int)output;
//   pwm = constrain(pwm, -PWM_MAX, PWM_MAX);
//   pwm = applyMinPwm(pwm, target_rpm);

//   return pwm;
// }

// // =====================================================
// // CMD_VEL CALLBACK
// // =====================================================
// void cmdVelCallback(const void * msgin)
// {
//   const geometry_msgs__msg__Twist * msg =
//     (const geometry_msgs__msg__Twist *)msgin;

//   cmd_linear_x = msg->linear.x;
//   cmd_angular_z = msg->angular.z;

//   last_cmd_time = millis();
// }

// // =====================================================
// // CMD_VEL -> TARGET RPM
// // =====================================================
// void updateTargetFromCmdVel()
// {
//   unsigned long now = millis();

//   if (now - last_cmd_time > CMD_TIMEOUT_MS)
//   {
//     target_left_cmd_rpm = 0.0;
//     target_right_cmd_rpm = 0.0;
//     return;
//   }

//   float v = cmd_linear_x;
//   float w = cmd_angular_z * TURN_SIGN;

//   // Differential drive:
//   // v_left  = v - w * L / 2
//   // v_right = v + w * L / 2
//   float v_left = v - w * WHEEL_BASE / 2.0;
//   float v_right = v + w * WHEEL_BASE / 2.0;

//   // m/s -> RPM
//   float rpm_left = (v_left / WHEEL_CIRCUMFERENCE) * 60.0;
//   float rpm_right = (v_right / WHEEL_CIRCUMFERENCE) * 60.0;

//   rpm_left = constrain(rpm_left, -MAX_TARGET_RPM, MAX_TARGET_RPM);
//   rpm_right = constrain(rpm_right, -MAX_TARGET_RPM, MAX_TARGET_RPM);

//   target_left_cmd_rpm = rpm_left;
//   target_right_cmd_rpm = rpm_right;
// }

// // =====================================================
// // UPDATE PID 50Hz
// // =====================================================
// void updatePID()
// {
//   unsigned long now = millis();

//   if (now - last_pid_time < PID_PERIOD_MS)
//   {
//     return;
//   }

//   float dt = (now - last_pid_time) / 1000.0;
//   last_pid_time = now;

//   if (dt <= 0.0)
//   {
//     return;
//   }

//   updateTargetFromCmdVel();

//   target_left_rpm = rampTarget(target_left_rpm, target_left_cmd_rpm, dt);
//   target_right_rpm = rampTarget(target_right_rpm, target_right_cmd_rpm, dt);

//   int32_t current_left_ticks;
//   int32_t current_right_ticks;

//   noInterrupts();
//   current_left_ticks = left_ticks;
//   current_right_ticks = right_ticks;
//   interrupts();

//   int32_t delta_left = current_left_ticks - last_left_pid_ticks;
//   int32_t delta_right = current_right_ticks - last_right_pid_ticks;

//   last_left_pid_ticks = current_left_ticks;
//   last_right_pid_ticks = current_right_ticks;

//   left_rpm_raw = ((float)delta_left / TICKS_PER_REV) * (60.0 / dt);
//   right_rpm_raw = ((float)delta_right / TICKS_PER_REV) * (60.0 / dt);

//   // Low-pass filter RPM
//   left_rpm = RPM_FILTER_ALPHA * left_rpm_raw + (1.0 - RPM_FILTER_ALPHA) * left_rpm;
//   right_rpm = RPM_FILTER_ALPHA * right_rpm_raw + (1.0 - RPM_FILTER_ALPHA) * right_rpm;

//   last_left_pwm = computePID(
//     target_left_rpm,
//     left_rpm,
//     left_integral,
//     left_last_error,
//     KP_LEFT,
//     KI_LEFT,
//     KD_LEFT,
//     FF_OFFSET_LEFT,
//     FF_SLOPE_LEFT,
//     dt
//   );

//   last_right_pwm = computePID(
//     target_right_rpm,
//     right_rpm,
//     right_integral,
//     right_last_error,
//     KP_RIGHT,
//     KI_RIGHT,
//     KD_RIGHT,
//     FF_OFFSET_RIGHT,
//     FF_SLOPE_RIGHT,
//     dt
//   );

//   setLeftMotor(last_left_pwm);
//   setRightMotor(last_right_pwm);
// }

// // =====================================================
// // PUBLISH /wheel_rpm
// //
// // data[0] = Cmd left RPM
// // data[1] = Cmd right RPM
// // data[2] = Target left RPM sau ramp
// // data[3] = Target right RPM sau ramp
// // data[4] = Measured left RPM
// // data[5] = Measured right RPM
// // data[6] = Raw left RPM
// // data[7] = Raw right RPM
// // data[8] = PWM left
// // data[9] = PWM right
// // =====================================================
// void publishWheelRpm()
// {
//   unsigned long now = millis();

//   if (now - last_rpm_pub_time < RPM_PUB_MS)
//   {
//     return;
//   }

//   last_rpm_pub_time = now;

//   rpm_data[0] = target_left_cmd_rpm;
//   rpm_data[1] = target_right_cmd_rpm;
//   rpm_data[2] = target_left_rpm;
//   rpm_data[3] = target_right_rpm;
//   rpm_data[4] = left_rpm;
//   rpm_data[5] = right_rpm;
//   rpm_data[6] = left_rpm_raw;
//   rpm_data[7] = right_rpm_raw;
//   rpm_data[8] = (float)last_left_pwm;
//   rpm_data[9] = (float)last_right_pwm;

//   rcl_publish(&rpm_pub, &rpm_msg, NULL);
// }

// // =====================================================
// // ODOM FUNCTIONS
// // =====================================================
// void yawToQuaternion(double yaw_angle, double &qx, double &qy, double &qz, double &qw)
// {
//   qx = 0.0;
//   qy = 0.0;
//   qz = sin(yaw_angle / 2.0);
//   qw = cos(yaw_angle / 2.0);
// }

// void updateOdom(double dt)
// {
//   int32_t current_left_ticks;
//   int32_t current_right_ticks;

//   noInterrupts();
//   current_left_ticks = left_ticks;
//   current_right_ticks = right_ticks;
//   interrupts();

//   int32_t delta_left_ticks = current_left_ticks - last_left_odom_ticks;
//   int32_t delta_right_ticks = current_right_ticks - last_right_odom_ticks;

//   last_left_odom_ticks = current_left_ticks;
//   last_right_odom_ticks = current_right_ticks;

//   double dl = delta_left_ticks * meter_per_tick;
//   double dr = delta_right_ticks * meter_per_tick;

//   double dc = (dl + dr) / 2.0;
//   double dyaw = (dr - dl) / WHEEL_BASE;

//   x_pos += dc * cos(yaw + dyaw / 2.0);
//   y_pos += dc * sin(yaw + dyaw / 2.0);
//   yaw += dyaw;

//   yaw = atan2(sin(yaw), cos(yaw));

//   double vx = dc / dt;
//   double wz = dyaw / dt;

//   double qx, qy, qz, qw;
//   yawToQuaternion(yaw, qx, qy, qz, qw);

//   unsigned long now_ms = millis();

//   odom_msg.header.stamp.sec = now_ms / 1000;
//   odom_msg.header.stamp.nanosec = (now_ms % 1000) * 1000000;

//   odom_msg.pose.pose.position.x = x_pos;
//   odom_msg.pose.pose.position.y = y_pos;
//   odom_msg.pose.pose.position.z = 0.0;

//   odom_msg.pose.pose.orientation.x = qx;
//   odom_msg.pose.pose.orientation.y = qy;
//   odom_msg.pose.pose.orientation.z = qz;
//   odom_msg.pose.pose.orientation.w = qw;

//   odom_msg.twist.twist.linear.x = vx;
//   odom_msg.twist.twist.linear.y = 0.0;
//   odom_msg.twist.twist.linear.z = 0.0;

//   odom_msg.twist.twist.angular.x = 0.0;
//   odom_msg.twist.twist.angular.y = 0.0;
//   odom_msg.twist.twist.angular.z = wz;
// }

// void odomTimerCallback(rcl_timer_t * timer, int64_t last_call_time)
// {
//   (void) last_call_time;

//   if (timer == NULL)
//   {
//     return;
//   }

//   unsigned long now = millis();

//   if (last_odom_time == 0)
//   {
//     last_odom_time = now;

//     noInterrupts();
//     last_left_odom_ticks = left_ticks;
//     last_right_odom_ticks = right_ticks;
//     interrupts();

//     return;
//   }

//   double dt = (now - last_odom_time) / 1000.0;

//   if (dt <= 0.0)
//   {
//     return;
//   }

//   last_odom_time = now;

//   updateOdom(dt);
//   rcl_publish(&odom_pub, &odom_msg, NULL);
// }

// // =====================================================
// // MESSAGE SETUP
// // =====================================================
// void setupOdomMessage()
// {
//   nav_msgs__msg__Odometry__init(&odom_msg);

//   rosidl_runtime_c__String__assign(&odom_msg.header.frame_id, "odom");
//   rosidl_runtime_c__String__assign(&odom_msg.child_frame_id, "base_link");

//   for (int i = 0; i < 36; i++)
//   {
//     odom_msg.pose.covariance[i] = 0.0;
//     odom_msg.twist.covariance[i] = 0.0;
//   }

//   // Covariance cơ bản robot 2D
//   odom_msg.pose.covariance[0] = 0.05;       // x
//   odom_msg.pose.covariance[7] = 0.05;       // y
//   odom_msg.pose.covariance[14] = 99999.0;   // z
//   odom_msg.pose.covariance[21] = 99999.0;   // roll
//   odom_msg.pose.covariance[28] = 99999.0;   // pitch
//   odom_msg.pose.covariance[35] = 0.10;      // yaw

//   odom_msg.twist.covariance[0] = 0.05;      // vx
//   odom_msg.twist.covariance[7] = 99999.0;
//   odom_msg.twist.covariance[14] = 99999.0;
//   odom_msg.twist.covariance[21] = 99999.0;
//   odom_msg.twist.covariance[28] = 99999.0;
//   odom_msg.twist.covariance[35] = 0.10;     // wz
// }

// void setupRpmMessage()
// {
//   std_msgs__msg__Float32MultiArray__init(&rpm_msg);

//   rpm_msg.data.data = rpm_data;
//   rpm_msg.data.size = 10;
//   rpm_msg.data.capacity = 10;
// }

// // =====================================================
// // SETUP
// // =====================================================
// void setup()
// {
//   // Chặn motor ngay khi ESP32 vừa chạy
//   pinMode(LEFT_RPWM, OUTPUT);
//   pinMode(LEFT_LPWM, OUTPUT);
//   pinMode(RIGHT_RPWM, OUTPUT);
//   pinMode(RIGHT_LPWM, OUTPUT);

//   digitalWrite(LEFT_RPWM, LOW);
//   digitalWrite(LEFT_LPWM, LOW);
//   digitalWrite(RIGHT_RPWM, LOW);
//   digitalWrite(RIGHT_LPWM, LOW);

//   // Encoder setup
//   pinMode(LEFT_A, INPUT_PULLUP);
//   pinMode(LEFT_B, INPUT_PULLUP);
//   pinMode(RIGHT_A, INPUT_PULLUP);
//   pinMode(RIGHT_B, INPUT_PULLUP);

//   left_last_state = (digitalRead(LEFT_A) << 1) | digitalRead(LEFT_B);
//   right_last_state = (digitalRead(RIGHT_A) << 1) | digitalRead(RIGHT_B);

//   attachInterrupt(digitalPinToInterrupt(LEFT_A), leftISR, CHANGE);
//   attachInterrupt(digitalPinToInterrupt(LEFT_B), leftISR, CHANGE);
//   attachInterrupt(digitalPinToInterrupt(RIGHT_A), rightISR, CHANGE);
//   attachInterrupt(digitalPinToInterrupt(RIGHT_B), rightISR, CHANGE);

//   noInterrupts();
//   last_left_pid_ticks = left_ticks;
//   last_right_pid_ticks = right_ticks;
//   last_left_odom_ticks = left_ticks;
//   last_right_odom_ticks = right_ticks;
//   interrupts();

//   // PWM setup
//   ledcSetup(LEFT_RPWM_CH, PWM_FREQ, PWM_RES);
//   ledcSetup(LEFT_LPWM_CH, PWM_FREQ, PWM_RES);
//   ledcSetup(RIGHT_RPWM_CH, PWM_FREQ, PWM_RES);
//   ledcSetup(RIGHT_LPWM_CH, PWM_FREQ, PWM_RES);

//   ledcAttachPin(LEFT_RPWM, LEFT_RPWM_CH);
//   ledcAttachPin(LEFT_LPWM, LEFT_LPWM_CH);
//   ledcAttachPin(RIGHT_RPWM, RIGHT_RPWM_CH);
//   ledcAttachPin(RIGHT_LPWM, RIGHT_LPWM_CH);

//   stopMotors();

//   // micro-ROS serial
//   Serial.begin(MICRO_ROS_BAUD);
//   set_microros_serial_transports(Serial);

//   delay(3000);

//   allocator = rcl_get_default_allocator();

//   rclc_support_init(&support, 0, NULL, &allocator);

//   rclc_node_init_default(
//     &node,
//     "esp32_pid_odom_node",
//     "",
//     &support
//   );

//   rclc_subscription_init_default(
//     &cmd_sub,
//     &node,
//     ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
//     "cmd_vel"
//   );

//   rclc_publisher_init_default(
//     &odom_pub,
//     &node,
//     ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
//     "odom"
//   );

//   rclc_publisher_init_default(
//     &rpm_pub,
//     &node,
//     ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
//     "wheel_rpm"
//   );

//   rclc_timer_init_default(
//     &odom_timer,
//     &support,
//     RCL_MS_TO_NS(ODOM_PERIOD_MS),
//     odomTimerCallback
//   );

//   rclc_executor_init(&executor, &support.context, 2, &allocator);

//   rclc_executor_add_subscription(
//     &executor,
//     &cmd_sub,
//     &cmd_msg,
//     &cmdVelCallback,
//     ON_NEW_DATA
//   );

//   rclc_executor_add_timer(&executor, &odom_timer);

//   setupOdomMessage();
//   setupRpmMessage();

//   last_pid_time = millis();
//   last_cmd_time = 0;
//   last_rpm_pub_time = millis();
// }

// // =====================================================
// // LOOP
// // =====================================================
// void loop()
// {
//   rclc_executor_spin_some(&executor, RCL_MS_TO_NS(2));

//   updatePID();
//   publishWheelRpm();

//   delay(1);
// }


#include <Arduino.h>
#include <math.h>
#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <rmw_microros/rmw_microros.h>

#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <rosidl_runtime_c/string_functions.h>

// =====================================================
// ENCODER PINS
// =====================================================
#define LEFT_A   18
#define LEFT_B   19
#define RIGHT_A  32
#define RIGHT_B  33

// =====================================================
// BTS7960 MOTOR PINS
// =====================================================
#define LEFT_RPWM   26
#define LEFT_LPWM   25

#define RIGHT_RPWM  27
#define RIGHT_LPWM  14

// =====================================================
// PWM CHANNELS
// =====================================================
#define LEFT_RPWM_CH   0
#define LEFT_LPWM_CH   1
#define RIGHT_RPWM_CH  2
#define RIGHT_LPWM_CH  3

#define PWM_FREQ  20000
#define PWM_RES   8

#define PWM_MAX   220
#define PWM_MIN   70

// =====================================================
// ROBOT PARAM
// =====================================================
#define WHEEL_RADIUS   0.10
#define WHEEL_BASE     0.50
#define TICKS_PER_REV  5184.0

#define WHEEL_CIRCUMFERENCE (2.0 * M_PI * WHEEL_RADIUS)
#define MAX_TARGET_RPM 60.0

// =====================================================
// LOOP RATE
// =====================================================
#define PID_PERIOD_MS   20      // 50Hz
#define ODOM_PERIOD_MS  33      // ~30Hz
#define RPM_PUB_MS      200     // 5Hz

#define CMD_TIMEOUT_MS  500
#define MICRO_ROS_BAUD  921600

// =====================================================
// MOTOR DIRECTION
// =====================================================
bool LEFT_INVERT  = true;
bool RIGHT_INVERT = true;

float TURN_SIGN = 1.0;

// =====================================================
// PID PARAMS
// =====================================================
float KP_LEFT  = 5.6;
float KI_LEFT  = 6.0;
float KD_LEFT  = 0.5;

float KP_RIGHT = 5.6;
float KI_RIGHT = 6.0;
float KD_RIGHT = 0.5;

// =====================================================
// FEEDFORWARD
// =====================================================
float FF_OFFSET_LEFT  = 31.0;
float FF_SLOPE_LEFT   = 2.5;

float FF_OFFSET_RIGHT = 31.0;
float FF_SLOPE_RIGHT  = 2.5;

#define RPM_RAMP_PER_SEC 80.0
#define RPM_FILTER_ALPHA 0.35
#define INTEGRAL_LIMIT   80.0

// =====================================================
// ENCODER VARIABLES
// =====================================================
volatile int32_t left_ticks = 0;
volatile int32_t right_ticks = 0;

volatile uint8_t left_last_state = 0;
volatile uint8_t right_last_state = 0;

int32_t last_left_pid_ticks = 0;
int32_t last_right_pid_ticks = 0;

int32_t last_left_odom_ticks = 0;
int32_t last_right_odom_ticks = 0;

// =====================================================
// RPM VARIABLES
// =====================================================
float left_rpm_raw = 0.0;
float right_rpm_raw = 0.0;

float left_rpm = 0.0;
float right_rpm = 0.0;

float target_left_cmd_rpm = 0.0;
float target_right_cmd_rpm = 0.0;

float target_left_rpm = 0.0;
float target_right_rpm = 0.0;

// =====================================================
// PID STATE
// =====================================================
float left_integral = 0.0;
float right_integral = 0.0;

float left_last_error = 0.0;
float right_last_error = 0.0;

int last_left_pwm = 0;
int last_right_pwm = 0;

unsigned long last_pid_time = 0;
unsigned long last_cmd_time = 0;
unsigned long last_rpm_pub_time = 0;

// =====================================================
// ODOM STATE
// =====================================================
double x_pos = 0.0;
double y_pos = 0.0;
double yaw = 0.0;

double meter_per_tick = WHEEL_CIRCUMFERENCE / TICKS_PER_REV;
unsigned long last_odom_time = 0;

// =====================================================
// CMD_VEL STATE
// =====================================================
float cmd_linear_x = 0.0;
float cmd_angular_z = 0.0;

// =====================================================
// MICRO-ROS VARIABLES
// =====================================================
rcl_node_t node;
rclc_support_t support;
rcl_allocator_t allocator;
rclc_executor_t executor;

rcl_subscription_t cmd_sub;
rcl_publisher_t odom_pub;
rcl_publisher_t rpm_pub;
rcl_timer_t odom_timer;

geometry_msgs__msg__Twist cmd_msg;
nav_msgs__msg__Odometry odom_msg;
std_msgs__msg__Float32MultiArray rpm_msg;

float rpm_data[10];

// =====================================================
// ENCODER DECODE X4
// =====================================================
int8_t decodeEncoder(uint8_t last_state, uint8_t new_state)
{
  if ((last_state == 0 && new_state == 1) ||
      (last_state == 1 && new_state == 3) ||
      (last_state == 3 && new_state == 2) ||
      (last_state == 2 && new_state == 0))
  {
    return 1;
  }

  if ((last_state == 0 && new_state == 2) ||
      (last_state == 2 && new_state == 3) ||
      (last_state == 3 && new_state == 1) ||
      (last_state == 1 && new_state == 0))
  {
    return -1;
  }

  return 0;
}

// =====================================================
// LEFT ENCODER ISR
// =====================================================
void IRAM_ATTR leftISR()
{
  uint8_t a = digitalRead(LEFT_A);
  uint8_t b = digitalRead(LEFT_B);
  uint8_t state = (a << 1) | b;

  left_ticks -= decodeEncoder(left_last_state, state);

  left_last_state = state;
}

// =====================================================
// RIGHT ENCODER ISR
// =====================================================
void IRAM_ATTR rightISR()
{
  uint8_t a = digitalRead(RIGHT_A);
  uint8_t b = digitalRead(RIGHT_B);
  uint8_t state = (a << 1) | b;

  right_ticks += decodeEncoder(right_last_state, state);

  right_last_state = state;
}

// =====================================================
// MOTOR CONTROL
// =====================================================
void rawSetMotor(int rpwm_ch, int lpwm_ch, int pwm)
{
  pwm = constrain(pwm, -PWM_MAX, PWM_MAX);

  if (pwm > 0)
  {
    ledcWrite(rpwm_ch, pwm);
    ledcWrite(lpwm_ch, 0);
  }
  else if (pwm < 0)
  {
    ledcWrite(rpwm_ch, 0);
    ledcWrite(lpwm_ch, -pwm);
  }
  else
  {
    ledcWrite(rpwm_ch, 0);
    ledcWrite(lpwm_ch, 0);
  }
}

void setLeftMotor(int pwm)
{
  if (LEFT_INVERT)
  {
    pwm = -pwm;
  }

  rawSetMotor(LEFT_RPWM_CH, LEFT_LPWM_CH, pwm);
}

void setRightMotor(int pwm)
{
  if (RIGHT_INVERT)
  {
    pwm = -pwm;
  }

  rawSetMotor(RIGHT_RPWM_CH, RIGHT_LPWM_CH, pwm);
}

void stopMotors()
{
  setLeftMotor(0);
  setRightMotor(0);

  target_left_cmd_rpm = 0.0;
  target_right_cmd_rpm = 0.0;

  target_left_rpm = 0.0;
  target_right_rpm = 0.0;

  left_integral = 0.0;
  right_integral = 0.0;

  left_last_error = 0.0;
  right_last_error = 0.0;

  last_left_pwm = 0;
  last_right_pwm = 0;
}

// =====================================================
// PID FUNCTIONS
// =====================================================
float rampTarget(float current, float target, float dt)
{
  float max_delta = RPM_RAMP_PER_SEC * dt;
  float diff = target - current;

  if (diff > max_delta)
  {
    return current + max_delta;
  }

  if (diff < -max_delta)
  {
    return current - max_delta;
  }

  return target;
}

float computeFeedForward(float target_rpm, float offset, float slope)
{
  if (fabs(target_rpm) < 1.0)
  {
    return 0.0;
  }

  float sign = (target_rpm >= 0.0) ? 1.0 : -1.0;
  return sign * (offset + slope * fabs(target_rpm));
}

int applyMinPwm(int pwm, float target_rpm)
{
  if (fabs(target_rpm) < 1.0)
  {
    return 0;
  }

  if (pwm > 0 && pwm < PWM_MIN)
  {
    pwm = PWM_MIN;
  }

  if (pwm < 0 && pwm > -PWM_MIN)
  {
    pwm = -PWM_MIN;
  }

  return pwm;
}

int computePID(
  float target_rpm,
  float measured_rpm,
  float &integral,
  float &last_error,
  float kp,
  float ki,
  float kd,
  float ff_offset,
  float ff_slope,
  float dt
)
{
  if (fabs(target_rpm) < 1.0)
  {
    integral = 0.0;
    last_error = 0.0;
    return 0;
  }

  float error = target_rpm - measured_rpm;

  if (fabs(error) < 8.0)
  {
    integral += error * dt;
    integral = constrain(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
  }

  float derivative = (error - last_error) / dt;
  last_error = error;

  float feedforward = computeFeedForward(target_rpm, ff_offset, ff_slope);
  float correction = kp * error + ki * integral + kd * derivative;

  float output = feedforward + correction;

  int pwm = (int)output;
  pwm = constrain(pwm, -PWM_MAX, PWM_MAX);
  pwm = applyMinPwm(pwm, target_rpm);

  return pwm;
}

// =====================================================
// CMD_VEL CALLBACK
// =====================================================
void cmdVelCallback(const void * msgin)
{
  const geometry_msgs__msg__Twist * msg =
    (const geometry_msgs__msg__Twist *)msgin;

  cmd_linear_x = msg->linear.x;
  cmd_angular_z = msg->angular.z;

  last_cmd_time = millis();
}

// =====================================================
// CMD_VEL -> TARGET RPM
// =====================================================
void updateTargetFromCmdVel()
{
  unsigned long now = millis();

  if (now - last_cmd_time > CMD_TIMEOUT_MS)
  {
    target_left_cmd_rpm = 0.0;
    target_right_cmd_rpm = 0.0;
    return;
  }

  float v = cmd_linear_x;
  float w = cmd_angular_z * TURN_SIGN;

  float v_left = v - w * WHEEL_BASE / 2.0;
  float v_right = v + w * WHEEL_BASE / 2.0;

  float rpm_left = (v_left / WHEEL_CIRCUMFERENCE) * 60.0;
  float rpm_right = (v_right / WHEEL_CIRCUMFERENCE) * 60.0;

  rpm_left = constrain(rpm_left, -MAX_TARGET_RPM, MAX_TARGET_RPM);
  rpm_right = constrain(rpm_right, -MAX_TARGET_RPM, MAX_TARGET_RPM);

  target_left_cmd_rpm = rpm_left;
  target_right_cmd_rpm = rpm_right;
}

// =====================================================
// UPDATE PID 50Hz
// =====================================================
void updatePID()
{
  unsigned long now = millis();

  if (now - last_pid_time < PID_PERIOD_MS)
  {
    return;
  }

  float dt = (now - last_pid_time) / 1000.0;
  last_pid_time = now;

  if (dt <= 0.0)
  {
    return;
  }

  updateTargetFromCmdVel();

  target_left_rpm = rampTarget(target_left_rpm, target_left_cmd_rpm, dt);
  target_right_rpm = rampTarget(target_right_rpm, target_right_cmd_rpm, dt);

  int32_t current_left_ticks;
  int32_t current_right_ticks;

  noInterrupts();
  current_left_ticks = left_ticks;
  current_right_ticks = right_ticks;
  interrupts();

  int32_t delta_left = current_left_ticks - last_left_pid_ticks;
  int32_t delta_right = current_right_ticks - last_right_pid_ticks;

  last_left_pid_ticks = current_left_ticks;
  last_right_pid_ticks = current_right_ticks;

  left_rpm_raw = ((float)delta_left / TICKS_PER_REV) * (60.0 / dt);
  right_rpm_raw = ((float)delta_right / TICKS_PER_REV) * (60.0 / dt);

  left_rpm = RPM_FILTER_ALPHA * left_rpm_raw + (1.0 - RPM_FILTER_ALPHA) * left_rpm;
  right_rpm = RPM_FILTER_ALPHA * right_rpm_raw + (1.0 - RPM_FILTER_ALPHA) * right_rpm;

  last_left_pwm = computePID(
    target_left_rpm,
    left_rpm,
    left_integral,
    left_last_error,
    KP_LEFT,
    KI_LEFT,
    KD_LEFT,
    FF_OFFSET_LEFT,
    FF_SLOPE_LEFT,
    dt
  );

  last_right_pwm = computePID(
    target_right_rpm,
    right_rpm,
    right_integral,
    right_last_error,
    KP_RIGHT,
    KI_RIGHT,
    KD_RIGHT,
    FF_OFFSET_RIGHT,
    FF_SLOPE_RIGHT,
    dt
  );

  setLeftMotor(last_left_pwm);
  setRightMotor(last_right_pwm);
}

// =====================================================
// PUBLISH /wheel_rpm
// =====================================================
void publishWheelRpm()
{
  unsigned long now = millis();

  if (now - last_rpm_pub_time < RPM_PUB_MS)
  {
    return;
  }

  last_rpm_pub_time = now;

  rpm_data[0] = target_left_cmd_rpm;
  rpm_data[1] = target_right_cmd_rpm;
  rpm_data[2] = target_left_rpm;
  rpm_data[3] = target_right_rpm;
  rpm_data[4] = left_rpm;
  rpm_data[5] = right_rpm;
  rpm_data[6] = left_rpm_raw;
  rpm_data[7] = right_rpm_raw;
  rpm_data[8] = (float)last_left_pwm;
  rpm_data[9] = (float)last_right_pwm;

  rcl_publish(&rpm_pub, &rpm_msg, NULL);
}

// =====================================================
// ODOM FUNCTIONS
// =====================================================
void yawToQuaternion(double yaw_angle, double &qx, double &qy, double &qz, double &qw)
{
  qx = 0.0;
  qy = 0.0;
  qz = sin(yaw_angle / 2.0);
  qw = cos(yaw_angle / 2.0);
}

void setOdomRosTimeStamp()
{
  int64_t time_ns = rmw_uros_epoch_nanos();

  odom_msg.header.stamp.sec = time_ns / 1000000000LL;
  odom_msg.header.stamp.nanosec = time_ns % 1000000000LL;
}

void updateOdom(double dt)
{
  int32_t current_left_ticks;
  int32_t current_right_ticks;

  noInterrupts();
  current_left_ticks = left_ticks;
  current_right_ticks = right_ticks;
  interrupts();

  int32_t delta_left_ticks = current_left_ticks - last_left_odom_ticks;
  int32_t delta_right_ticks = current_right_ticks - last_right_odom_ticks;

  last_left_odom_ticks = current_left_ticks;
  last_right_odom_ticks = current_right_ticks;

  double dl = delta_left_ticks * meter_per_tick;
  double dr = delta_right_ticks * meter_per_tick;

  double dc = (dl + dr) / 2.0;
  double dyaw = (dr - dl) / WHEEL_BASE;

  x_pos += dc * cos(yaw + dyaw / 2.0);
  y_pos += dc * sin(yaw + dyaw / 2.0);
  yaw += dyaw;

  yaw = atan2(sin(yaw), cos(yaw));

  double vx = dc / dt;
  double wz = dyaw / dt;

  double qx, qy, qz, qw;
  yawToQuaternion(yaw, qx, qy, qz, qw);

  // Quan trọng: timestamp ROS epoch từ micro-ROS, không dùng millis()
  setOdomRosTimeStamp();

  odom_msg.pose.pose.position.x = x_pos;
  odom_msg.pose.pose.position.y = y_pos;
  odom_msg.pose.pose.position.z = 0.0;

  odom_msg.pose.pose.orientation.x = qx;
  odom_msg.pose.pose.orientation.y = qy;
  odom_msg.pose.pose.orientation.z = qz;
  odom_msg.pose.pose.orientation.w = qw;

  odom_msg.twist.twist.linear.x = vx;
  odom_msg.twist.twist.linear.y = 0.0;
  odom_msg.twist.twist.linear.z = 0.0;

  odom_msg.twist.twist.angular.x = 0.0;
  odom_msg.twist.twist.angular.y = 0.0;
  odom_msg.twist.twist.angular.z = wz;
}

void odomTimerCallback(rcl_timer_t * timer, int64_t last_call_time)
{
  (void) last_call_time;

  if (timer == NULL)
  {
    return;
  }

  unsigned long now = millis();

  if (last_odom_time == 0)
  {
    last_odom_time = now;

    noInterrupts();
    last_left_odom_ticks = left_ticks;
    last_right_odom_ticks = right_ticks;
    interrupts();

    return;
  }

  double dt = (now - last_odom_time) / 1000.0;

  if (dt <= 0.0)
  {
    return;
  }

  last_odom_time = now;

  updateOdom(dt);
  rcl_publish(&odom_pub, &odom_msg, NULL);
}

// =====================================================
// MESSAGE SETUP
// =====================================================
void setupOdomMessage()
{
  nav_msgs__msg__Odometry__init(&odom_msg);

  rosidl_runtime_c__String__assign(&odom_msg.header.frame_id, "odom");
  rosidl_runtime_c__String__assign(&odom_msg.child_frame_id, "base_link");

  for (int i = 0; i < 36; i++)
  {
    odom_msg.pose.covariance[i] = 0.0;
    odom_msg.twist.covariance[i] = 0.0;
  }

  odom_msg.pose.covariance[0] = 0.05;
  odom_msg.pose.covariance[7] = 0.05;
  odom_msg.pose.covariance[14] = 99999.0;
  odom_msg.pose.covariance[21] = 99999.0;
  odom_msg.pose.covariance[28] = 99999.0;
  odom_msg.pose.covariance[35] = 0.10;

  odom_msg.twist.covariance[0] = 0.05;
  odom_msg.twist.covariance[7] = 99999.0;
  odom_msg.twist.covariance[14] = 99999.0;
  odom_msg.twist.covariance[21] = 99999.0;
  odom_msg.twist.covariance[28] = 99999.0;
  odom_msg.twist.covariance[35] = 0.10;
}

void setupRpmMessage()
{
  std_msgs__msg__Float32MultiArray__init(&rpm_msg);

  rpm_msg.data.data = rpm_data;
  rpm_msg.data.size = 10;
  rpm_msg.data.capacity = 10;
}

// =====================================================
// SETUP
// =====================================================
void setup()
{
  pinMode(LEFT_RPWM, OUTPUT);
  pinMode(LEFT_LPWM, OUTPUT);
  pinMode(RIGHT_RPWM, OUTPUT);
  pinMode(RIGHT_LPWM, OUTPUT);

  digitalWrite(LEFT_RPWM, LOW);
  digitalWrite(LEFT_LPWM, LOW);
  digitalWrite(RIGHT_RPWM, LOW);
  digitalWrite(RIGHT_LPWM, LOW);

  pinMode(LEFT_A, INPUT_PULLUP);
  pinMode(LEFT_B, INPUT_PULLUP);
  pinMode(RIGHT_A, INPUT_PULLUP);
  pinMode(RIGHT_B, INPUT_PULLUP);

  left_last_state = (digitalRead(LEFT_A) << 1) | digitalRead(LEFT_B);
  right_last_state = (digitalRead(RIGHT_A) << 1) | digitalRead(RIGHT_B);

  attachInterrupt(digitalPinToInterrupt(LEFT_A), leftISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEFT_B), leftISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_A), rightISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_B), rightISR, CHANGE);

  noInterrupts();
  last_left_pid_ticks = left_ticks;
  last_right_pid_ticks = right_ticks;
  last_left_odom_ticks = left_ticks;
  last_right_odom_ticks = right_ticks;
  interrupts();

  ledcSetup(LEFT_RPWM_CH, PWM_FREQ, PWM_RES);
  ledcSetup(LEFT_LPWM_CH, PWM_FREQ, PWM_RES);
  ledcSetup(RIGHT_RPWM_CH, PWM_FREQ, PWM_RES);
  ledcSetup(RIGHT_LPWM_CH, PWM_FREQ, PWM_RES);

  ledcAttachPin(LEFT_RPWM, LEFT_RPWM_CH);
  ledcAttachPin(LEFT_LPWM, LEFT_LPWM_CH);
  ledcAttachPin(RIGHT_RPWM, RIGHT_RPWM_CH);
  ledcAttachPin(RIGHT_LPWM, RIGHT_LPWM_CH);

  stopMotors();

  Serial.begin(MICRO_ROS_BAUD);
  set_microros_serial_transports(Serial);

  delay(3000);

  allocator = rcl_get_default_allocator();

  rclc_support_init(&support, 0, NULL, &allocator);

  // Quan trọng: đồng bộ thời gian ESP32 với micro-ROS Agent
  rmw_uros_sync_session(1000);

  rclc_node_init_default(
    &node,
    "esp32_pid_odom_node",
    "",
    &support
  );

  rclc_subscription_init_default(
    &cmd_sub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
    "cmd_vel"
  );

  rclc_publisher_init_default(
    &odom_pub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
    "odom"
  );

  rclc_publisher_init_default(
    &rpm_pub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
    "wheel_rpm"
  );

  rclc_timer_init_default(
    &odom_timer,
    &support,
    RCL_MS_TO_NS(ODOM_PERIOD_MS),
    odomTimerCallback
  );

  rclc_executor_init(&executor, &support.context, 2, &allocator);

  rclc_executor_add_subscription(
    &executor,
    &cmd_sub,
    &cmd_msg,
    &cmdVelCallback,
    ON_NEW_DATA
  );

  rclc_executor_add_timer(&executor, &odom_timer);

  setupOdomMessage();
  setupRpmMessage();

  last_pid_time = millis();
  last_cmd_time = 0;
  last_rpm_pub_time = millis();
}

// =====================================================
// LOOP
// =====================================================
void loop()
{
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(2));

  updatePID();
  publishWheelRpm();

  delay(1);
}