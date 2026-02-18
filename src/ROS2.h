//
// Created by mathis on 1/25/26.
//

#ifndef MICRO_ROS_ROVER_ROS2_H
#define MICRO_ROS_ROVER_ROS2_H

#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <std_msgs/msg/string.h>

int ROS2_rclc_support_init(rclc_support_t* support, int argc, char const * const* argv, rcl_allocator_t* allocator, short int TIMEOUT_MAX);

int ROS2_node_create_default_rcl(rcl_node_t *node, const char *name, const char *namespace_, rclc_support_t *support, short int TIMEOUT_MAX);

int ROS2_topic_create_publisher_type(rcl_publisher_t* publisher, const char *topic_name,  rcl_node_t* node, const rosidl_message_type_support_t* type_support,short int TIMEOUT_MAX);
int ROS2_topic_create_subscription_type(rcl_subscription_t* subscription, const char *topic_name, rcl_node_t* node, const rosidl_message_type_support_t* type_support,short int TIMEOUT_MAX);

#endif //MICRO_ROS_ROVER_ROS2_H