#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include <WiFi.h>
#include <Wire.h>
#include <math.h>
#include <string.h>

#include "OLED.h"
#include "battery_ctrl.h"
#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>

#include <std_msgs/msg/string.h>
#include <std_msgs/msg/float32.h>
#include <std_msgs/msg/u_int8_multi_array.h>
#include <geometry_msgs/msg/twist.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/magnetic_field.h>

#include "AK09918.h"
#include "ROS2.h"
#include "QMI8658.h"
#include "motor_driver.h"
#include "web_server.h"

#define ANSI_RED   "\033[31m"
#define ANSI_GRN   "\033[32m"
#define ANSI_YEL   "\033[33m"
#define ANSI_RST   "\033[0m"

static char WIFI_SSID[] = "pcmattthis";
static char WIFI_PASS[] = "mattthis46";
static IPAddress AGENT_IP(10, 42, 0, 1);
static constexpr uint16_t AGENT_PORT = 8888;

// ---------- ROS ----------
rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;

rcl_publisher_t pub_text;
rcl_subscription_t sub_ack;
rcl_subscription_t sub_cmd_vel;

rcl_publisher_t pub_imu;
rcl_publisher_t pub_mag;
rcl_publisher_t pub_lidar_raw;
rcl_publisher_t pub_batt_voltage;
rcl_publisher_t pub_batt_percent;

rcl_timer_t timer_text;
rclc_executor_t executor;

std_msgs__msg__String msg_out;
std_msgs__msg__String msg_in;
geometry_msgs__msg__Twist msg_cmd_vel;
sensor_msgs__msg__Imu msg_imu;
sensor_msgs__msg__MagneticField msg_mag;
std_msgs__msg__Float32 msg_batt_voltage;
std_msgs__msg__Float32 msg_batt_percent;
std_msgs__msg__UInt8MultiArray msg_lidar_raw;

static volatile bool ros_ready = false;

// ---------- LD06 batching ----------
static constexpr size_t LD06_FRAME_SIZE = 47;
static constexpr size_t BATCH_FRAMES = 10;               // 10 trames/message
static constexpr size_t LIDAR_QUEUE_DEPTH = 256;         // augmente le buffer
static constexpr size_t MAX_BATCH_PUBLISH_PER_LOOP = 4;  // évite de bloquer la loop

static QueueHandle_t lidar_frame_queue = nullptr;
static uint8_t lidar_raw_batch_buf[LD06_FRAME_SIZE * BATCH_FRAMES];

// stats debug
static volatile uint32_t lidar_frames_rx = 0;
static volatile uint32_t lidar_q_drop = 0;
static volatile uint32_t lidar_pub_ok = 0;
static volatile uint32_t lidar_pub_err = 0;

// ---------- HW ----------
AK09918 mag;
QMI8658 imu;

char out_buf[128];
char in_buf[256];

char imu_frame_id_buf[16] = "imu_link";
char mag_frame_id_buf[16] = "mag_link";

// ---------- Watchdog ----------
uint32_t last_cmd_vel_ms = 0;
static constexpr uint32_t CMD_VEL_TIMEOUT_MS = 50;

// ---------- LiDAR UART ----------
#define RX2_PIN 16

// ---------- Helpers ----------
static inline void set_stamp(builtin_interfaces__msg__Time* t, uint32_t ms) {
  t->sec = static_cast<int32_t>(ms / 1000UL);
  t->nanosec = static_cast<uint32_t>((ms % 1000UL) * 1000000UL);
}

static inline void set_ros_string(rosidl_runtime_c__String* s, char* buf, size_t cap) {
  s->data = buf;
  s->capacity = cap;
  s->size = 0;
}

static void ack_callback(const void* msgin) { (void)msgin; }

static void cmd_vel_callback(const void* msgin) {
  const geometry_msgs__msg__Twist* msg = (const geometry_msgs__msg__Twist*)msgin;
  last_cmd_vel_ms = millis();
  drive_from_twist(msg->linear.x, msg->angular.z);
}

static void timer_callback(rcl_timer_t* timer_CALLBACK, int64_t) {
  if (!timer_CALLBACK) return;
  static uint32_t counter = 0;
  snprintf(out_buf, sizeof(out_buf), "Hello over WiFi UDP #%lu", (unsigned long)counter++);
  msg_out.data.data = out_buf;
  msg_out.data.size = strlen(out_buf);
  msg_out.data.capacity = sizeof(out_buf);
  rcl_publish(&pub_text, &msg_out, nullptr);
}

static void wifi_connect() {
  Serial.print(ANSI_YEL "[WIFI]" ANSI_RST " Wifi Start");
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
    Serial.print(".");
  }
  Serial.println("");
  Serial.println(ANSI_GRN "[WIFI]" ANSI_RST " Connected !");
}

static void publish_imu_mag() {
  float acc_mg[3], gyro_dps[3];
  imu.read_sensor_data(acc_mg, gyro_dps);

  constexpr float MG_TO_MS2 = 9.80665f / 1000.0f;
  constexpr float DPS_TO_RADS = (float)M_PI / 180.0f;

  msg_imu.linear_acceleration.x = acc_mg[0] * MG_TO_MS2;
  msg_imu.linear_acceleration.y = acc_mg[1] * MG_TO_MS2;
  msg_imu.linear_acceleration.z = acc_mg[2] * MG_TO_MS2;

  msg_imu.angular_velocity.x = gyro_dps[0] * DPS_TO_RADS;
  msg_imu.angular_velocity.y = gyro_dps[1] * DPS_TO_RADS;
  msg_imu.angular_velocity.z = gyro_dps[2] * DPS_TO_RADS;

  msg_imu.orientation.w = 1.0;
  msg_imu.orientation.x = 0.0;
  msg_imu.orientation.y = 0.0;
  msg_imu.orientation.z = 0.0;

  msg_imu.orientation_covariance[0] = -1.0;
  msg_imu.angular_velocity_covariance[0] = -1.0;
  msg_imu.linear_acceleration_covariance[0] = -1.0;

  int16_t mrx, mry, mrz;
  if (mag.getRawData(&mrx, &mry, &mrz) == AK09918_ERR_OK) {
    constexpr float LSB_TO_T = 0.15f * 1e-6f;
    msg_mag.magnetic_field.x = mrx * LSB_TO_T;
    msg_mag.magnetic_field.y = mry * LSB_TO_T;
    msg_mag.magnetic_field.z = mrz * LSB_TO_T;
  } else {
    msg_mag.magnetic_field.x = 0;
    msg_mag.magnetic_field.y = 0;
    msg_mag.magnetic_field.z = 0;
  }
  msg_mag.magnetic_field_covariance[0] = -1.0;

  uint32_t now_ms = millis();
  set_stamp(&msg_imu.header.stamp, now_ms);
  set_stamp(&msg_mag.header.stamp, now_ms);

  rcl_publish(&pub_imu, &msg_imu, nullptr);
  rcl_publish(&pub_mag, &msg_mag, nullptr);
}

static void publish_battery() {
  inaDataUpdate();

  float voltage = loadVoltage_V;
  float percent = (voltage - 9.0f) / (12.6f - 9.0f) * 100.0f;
  if (percent > 100.0f) percent = 100.0f;
  if (percent < 0.0f) percent = 0.0f;

  msg_batt_voltage.data = voltage;
  msg_batt_percent.data = percent;

  rcl_publish(&pub_batt_voltage, &msg_batt_voltage, nullptr);
  rcl_publish(&pub_batt_percent, &msg_batt_percent, nullptr);
}

// ---------- LiDAR task ----------
// Frame format LD06: 0x54 0x2C + 45 bytes = 47 bytes
void lidarTask(void* pvParameters) {
  (void)pvParameters;

  static uint8_t frame[LD06_FRAME_SIZE];
  int idx = 0;

  for (;;) {
    int b = Serial2.read();
    if (b < 0) {
      vTaskDelay(1);
      continue;
    }

    if (idx == 0) {
      if ((uint8_t)b != 0x54) continue;
      frame[idx++] = (uint8_t)b;
      continue;
    }

    if (idx == 1) {
      if ((uint8_t)b != 0x2C) {
        idx = 0;
        continue;
      }
      frame[idx++] = (uint8_t)b;
      continue;
    }

    frame[idx++] = (uint8_t)b;
    if (idx < (int)LD06_FRAME_SIZE) continue;

    idx = 0;
    lidar_frames_rx++;

    if (lidar_frame_queue != nullptr) {
      if (xQueueSend(lidar_frame_queue, frame, 0) != pdTRUE) {
        lidar_q_drop++;
      }
    }
  }
}

// ---------- Setup ----------
void setup() {
  Serial.begin(115200);
  Serial2.begin(230400, SERIAL_8N1, RX2_PIN, -1);

  Wire.begin(32, 33);
  Wire.setClock(400000);
  delay(200);

  set_motor_A(0);
  set_motor_B(0);
  motor_init();

  OLED_init();
  ina219_init();

  lidar_frame_queue = xQueueCreate(LIDAR_QUEUE_DEPTH, LD06_FRAME_SIZE);
  if (lidar_frame_queue == nullptr) {
    Serial.println(ANSI_RED "[LIDAR]" ANSI_RST " Failed to create queue");
  }

  xTaskCreatePinnedToCore(lidarTask, "lidar", 4096, nullptr, 1, nullptr, 0);

  OLED_display("AK09918 INIT", 0, 0, 1);
  mag.initialize(AK09918_NORMAL);

  OLED_display("QMI8658 INIT", 0, 0, 1);
  imu.begin();

  OLED_display("WIFI...", 0, 0, 2);
  wifi_connect();
  set_microros_wifi_transports(WIFI_SSID, WIFI_PASS, AGENT_IP, AGENT_PORT);
  OLED_display("WIFI OK", 0, 0, 2);
  web_server_init();

  allocator = rcl_get_default_allocator();

  ROS2_rclc_support_init(&support, 0, nullptr, &allocator, 10);
  ROS2_node_create_default_rcl(&node, "esp32_microros_udp_node", "", &support, 10);

  ROS2_topic_create_publisher_type(&pub_text, "TEST_MICROROS", &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), 10);

  ROS2_topic_create_subscription_type(&sub_ack, "TEST_MICROROS_ACK", &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), 10);

  ROS2_topic_create_publisher_type(&pub_imu, "imu/data_raw", &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), 10);

  ROS2_topic_create_publisher_type(&pub_mag, "mag/data_raw", &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, MagneticField), 10);

  ROS2_topic_create_publisher_type(&pub_lidar_raw, "ldlidar_raw", &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8MultiArray), 10);

  ROS2_topic_create_publisher_type(&pub_batt_voltage, "battery/voltage", &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), 10);

  ROS2_topic_create_publisher_type(&pub_batt_percent, "battery/percent", &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), 10);

  rclc_subscription_init_default(&sub_cmd_vel, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel");

  rclc_timer_init_default(&timer_text, &support, RCL_MS_TO_NS(1000), timer_callback);
  rclc_executor_init(&executor, &support.context, 3, &allocator);

  msg_in.data.data = in_buf;
  msg_in.data.size = 0;
  msg_in.data.capacity = sizeof(in_buf);

  msg_lidar_raw.layout.dim.data = nullptr;
  msg_lidar_raw.layout.dim.size = 0;
  msg_lidar_raw.layout.dim.capacity = 0;
  msg_lidar_raw.layout.data_offset = 0;
  msg_lidar_raw.data.data = lidar_raw_batch_buf;
  msg_lidar_raw.data.size = 0;
  msg_lidar_raw.data.capacity = sizeof(lidar_raw_batch_buf);

  rclc_executor_add_timer(&executor, &timer_text);
  rclc_executor_add_subscription(&executor, &sub_ack, &msg_in, &ack_callback, ON_NEW_DATA);
  rclc_executor_add_subscription(&executor, &sub_cmd_vel, &msg_cmd_vel, &cmd_vel_callback, ON_NEW_DATA);

  set_ros_string(&msg_imu.header.frame_id, imu_frame_id_buf, sizeof(imu_frame_id_buf));
  msg_imu.header.frame_id.size = strlen(imu_frame_id_buf);

  set_ros_string(&msg_mag.header.frame_id, mag_frame_id_buf, sizeof(mag_frame_id_buf));
  msg_mag.header.frame_id.size = strlen(mag_frame_id_buf);

  ros_ready = true;
  Serial.println(ANSI_GRN "[SETUP]" ANSI_RST " OK AND FINISHED");
  OLED_display("ROS2 OK", 0, 0, 2);
}

// ---------- Loop ----------
void loop() {
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));

  uint32_t now = millis();

  // Drain queue and publish batches
  if (ros_ready && lidar_frame_queue != nullptr) {
    static uint8_t frame[LD06_FRAME_SIZE];
    size_t published_batches = 0;

    while (published_batches < MAX_BATCH_PUBLISH_PER_LOOP) {
      size_t n = 0;

      while (n < BATCH_FRAMES && xQueueReceive(lidar_frame_queue, frame, 0) == pdTRUE) {
        memcpy(&lidar_raw_batch_buf[n * LD06_FRAME_SIZE], frame, LD06_FRAME_SIZE);
        n++;
      }

      if (n == 0) break;

      msg_lidar_raw.data.size = n * LD06_FRAME_SIZE;
      rcl_ret_t rc = rcl_publish(&pub_lidar_raw, &msg_lidar_raw, nullptr);
      if (rc == RCL_RET_OK) lidar_pub_ok++;
      else lidar_pub_err++;

      published_batches++;
    }
  }

  // watchdog cmd_vel
  if (now - last_cmd_vel_ms > CMD_VEL_TIMEOUT_MS) {
    drive_from_twist(0.0f, 0.0f);
  }

  // IMU/MAG @200Hz
  static uint32_t last_pub_ms = 0;
  if (now - last_pub_ms >= 5) {
    last_pub_ms = now;
    publish_imu_mag();
  }

  // Battery @1Hz
  static uint32_t last_batt_pub_ms = 0;
  if (now - last_batt_pub_ms >= 1000) {
    last_batt_pub_ms = now;
    publish_battery();
  }

}