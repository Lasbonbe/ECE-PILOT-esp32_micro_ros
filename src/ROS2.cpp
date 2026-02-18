//
// Created by mathis on 1/25/26.
//
#include "ROS2.h"

int ROS2_rclc_support_init(rclc_support_t* support, const int argc, char const * const* argv, rcl_allocator_t* allocator, short int TIMEOUT_MAX) {
    if (rclc_support_init(support, argc, argv, allocator) != RCL_RET_OK) {
        Serial.println("rclc_support_init failed");
        while (TIMEOUT_MAX-- > 0) delay(10);
        return -1;
    }
    return 0;
}

int ROS2_node_create_default_rcl(rcl_node_t *node, const char *node_name, const char *namespace_, rclc_support_t *support, short int TIMEOUT_MAX) {
    if (rclc_node_init_default(node, node_name, namespace_, support) != RCL_RET_OK) {
        Serial.println("node_init failed");
        while (TIMEOUT_MAX-- > 0) delay(10);
        return -1;
    }
    return 0;
}

int ROS2_topic_create_publisher_type(rcl_publisher_t* publisher, const char *topic_name,  rcl_node_t* node, const rosidl_message_type_support_t* type_support,short int TIMEOUT_MAX) {
    if (rclc_publisher_init_default(publisher, node,type_support,topic_name) != RCL_RET_OK) {
        Serial.println("publisher_init failed");
        while (TIMEOUT_MAX-- > 0) delay(10);
        return -1;
    }
    return 0;
}

int ROS2_topic_create_subscription_type(rcl_subscription_t* subscription, const char *topic_name, rcl_node_t* node, const rosidl_message_type_support_t* type_support,short int TIMEOUT_MAX) {
    if (rclc_subscription_init_default(subscription, node, type_support, "TEST_MICROROS_ACK") != RCL_RET_OK) {
        Serial.println("subscription_init failed");
        while (TIMEOUT_MAX-- > 0) delay(10);
        return -1;
        }
    return 0;
}

#include "ROS2.h"
