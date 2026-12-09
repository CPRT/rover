#include "cdh_node.hpp"

#include "cdh_link.hpp"
#include "msgdefs.h"

#include <iomanip>
#include <iostream>

#include <arpa/inet.h>

namespace cdh_link {

struct TopicIdx {
  std::string topic;
  uint8_t apid;
  uint16_t seq;
};

TopicIdx drive_motors[8] = {
    {"/Left_front_wheel_joint", APID_FLDRSTATUSMSG, 0},
    {"/Right_front_wheel_joint", APID_FRDRSTATUSMSG, 0},
    {"/Left_back_wheel_joint", APID_RLDRSTATUSMSG, 0},
    {"/Right_back_wheel_joint", APID_RRDRSTATUSMSG, 0},
    {"/Left_front_wheel_arm_joint", APID_FLSWSTATUSMSG, 0},
    {"/Right_front_wheel_arm_joint", APID_FRSWSTATUSMSG, 0},
    {"/Left_back_wheel_arm_joint", APID_RLSWSTATUSMSG, 0},
    {"/Right_back_wheel_arm_joint", APID_RRSWSTATUSMSG, 0}};

CdhNode::CdhNode()
    : Node("cdh_node"),
      link1_(this->get_logger(), "900 MHz",
             std::bind(&CdhNode::recv_link1, this, std::placeholders::_1,
                       std::placeholders::_2, std::placeholders::_3,
                       std::placeholders::_4, std::placeholders::_5)),
      link2_(this->get_logger(), "2.4 GHz",
             std::bind(&CdhNode::recv_link2, this, std::placeholders::_1,
                       std::placeholders::_2, std::placeholders::_3,
                       std::placeholders::_4, std::placeholders::_5)),
      manager_(this, &link_900_, &link_2400_) {
  this->declareParameters();
  this->loadParameters();

  system_telemetry_sub_ =
      this->create_subscription<interfaces::msg::SystemTelemetry>(
          "/system_telemetry", 1,
          std::bind(&CdhNode::system_telemetry_cb, this,
                    std::placeholders::_1));

  for (TopicIdx motor : drive_motors) {
    drive_joint_subs_.push_back(
        this->create_subscription<ros_phoenix::msg::MotorStatus>(
            motor.topic + "/status", 1,
            [this, motor_apid = motor.apid, &motor_seq = motor.seq](
                const ros_phoenix::msg::MotorStatus::SharedPtr msg) {
              this->sendMsg(msg, motor_apid, motor_seq++);
            }));
  }

  joy_pub_ = this->create_publisher<sensor_msgs::msg::Joy>("/drive/joy",
                                                           rclcpp::QoS(1));

  throttle_pub_ = this->create_publisher<std_msgs::msg::Float32>(
      "/drive_throttle", rclcpp::QoS(1));

  this->link1_.open(kTm1Ip, kTm1Port, kTc1Port);
  this->link2_.open(kTm2Ip, kTm2Port, kTc2Port);
  RCLCPP_INFO(this->get_logger(), "CDH node started");
}

void CdhNode::system_telemetry_cb(
    const interfaces::msg::SystemTelemetry::SharedPtr msg) {
  this->sendMsg(msg, APID_SYSINFOMSG, sys_info_.seq++);
}

void CdhNode::recv_link1(uint8_t *payload, uint16_t len, PacketType type,
                         uint16_t apid, uint16_t seq) {
  if (type != PacketType::COMMAND) {
    RCLCPP_WARN(this->get_logger(),
                "[900 MHz] Received message type %u, expected "
                "PacketType::COMMAND (%u). Ignoring",
                type, PacketType::COMMAND);
    return;
  }
  this->processCmd(payload, len, apid, seq);
}
void CdhNode::recv_link2(uint8_t *payload, uint16_t len, PacketType type,
                         uint16_t apid, uint16_t seq) {
  if (type != PacketType::COMMAND) {
    RCLCPP_WARN(this->get_logger(),
                "[2.4 GHz] Received message type %u, expected "
                "PacketType::COMMAND (%u). Ignoring",
                type, PacketType::COMMAND);
    return;
  }
  this->processCmd(payload, len, apid, seq);
}
void CdhNode::processCmd(uint8_t *payload, uint16_t len, uint16_t apid,
                         uint16_t seq) {
  switch (apid) {
  case APID_DRIVECTRLCMD: {
    sensor_msgs::msg::Joy msg =
        CdhLink::deserROS<sensor_msgs::msg::Joy>(payload, len);
    if (joy_pub_) {
      joy_pub_->publish(msg);
    }
  } break;
  case APID_DRIVETHROTTLECMD: {
    std_msgs::msg::Float32 msg =
        CdhLink::deserROS<std_msgs::msg::Float32>(payload, len);
    if (throttle_pub_) {
      throttle_pub_->publish(msg);
    }
  }
  default:
    break;
  }
}

template <typename T>
void CdhNode::sendMsg(std::shared_ptr<T> msg, uint16_t apid, uint16_t seq) {
  this->link1_.sendMsg(msg, apid, seq);
  this->link2_.sendMsg(msg, apid, seq);
}

void CdhNode::declareParameters() {
  this->declare_parameter("tm1_port", 1234);
  this->declare_parameter("tm1_ip", std::string("127.0.0.1"));
  this->declare_parameter("tc1_port", 1235);
  this->declare_parameter("tm2_port", 1236);
  this->declare_parameter("tm2_ip", std::string("127.0.0.1"));
  this->declare_parameter("tc2_port", 1237);
}

void CdhNode::loadParameters() {
  this->get_parameter("tm1_port", kTm1Port);
  this->get_parameter("tm1_ip", kTm1Ip);
  this->get_parameter("tc1_port", kTc1Port);
  this->get_parameter("tm2_port", kTm2Port);
  this->get_parameter("tm2_ip", kTm2Ip);
  this->get_parameter("tc2_port", kTc2Port);
}

} // namespace cdh_link

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<cdh_link::CdhNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}