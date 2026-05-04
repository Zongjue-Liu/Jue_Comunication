#ifndef NHS_SENTRY_SERIAL__NHS_SENTRY_SERIAL_NODE_HPP_
#define NHS_SENTRY_SERIAL__NHS_SENTRY_SERIAL_NODE_HPP_

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "nhs_sentry_serial/protocol.hpp"
#include "nhs_sentry_serial/serial_port.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_msgs/msg/int8.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "std_msgs/msg/u_int16_multi_array.hpp"

namespace nhs_sentry_serial
{

class NhsSentrySerialNode : public rclcpp::Node
{
public:
  explicit NhsSentrySerialNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~NhsSentrySerialNode() override;

private:
  // read parameters from yaml so the serial device and target address can be changed without recompiling
  void getParams();

  // create publishers that keep the same topic naming style as the reference package
  void createPublisher();

  // create subscriptions for the commands that need to be packed and sent to the C board
  void createSubscription();

  // start the serial object and then keep a small worker thread reading frames
  bool initSerial();
  void receiveLoop();

  // wrappers for the send path, each callback fills a payload and then sends one packed frame
  bool sendFrame(PacketId id, const uint8_t * payload, uint8_t payload_len);
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
  void cmdGimbalJointCallback(const sensor_msgs::msg::JointState::SharedPtr msg);
  void cmdShootCallback(const std_msgs::msg::UInt8::SharedPtr msg);
  void sentryPostureCallback(const std_msgs::msg::UInt8::SharedPtr msg);

  // once a valid frame is received, dispatch by id and publish the converted ROS messages
  void handleFrame(const std::vector<uint8_t> & frame);
  void publishImuData(const ChassisImuPayload & payload);
  void publishGimbalData(const GimbalPayload & payload);
  void publishOdomData(const ChassisOdomPayload & payload);
  void publishGameStatus(const GameStatusPayload & payload);
  void publishRobotHp(const RobotHpPayload & payload);
  void publishSentryPostureFeedback(const SentryPosturePayload & payload);
  void sendHeartbeat();

  // helper conversion functions keep the unit scaling in one place
  static double protocolMilliDegreeToRad(int32_t value);
  static double protocolTenThousandToUnit(int32_t value);
  static int32_t radToMilliDegree(double value);
  static int32_t unitToTenThousand(double value);
  static int32_t linearToProtocol(double value);

  std::string device_name_;
  int baud_rate_;
  uint8_t target_address_;
  uint8_t default_gimbal_ctrl_mode_;
  std::atomic<bool> running_;
  uint8_t heartbeat_value_;
  std::chrono::steady_clock::time_point last_heartbeat_time_;

  std::unique_ptr<SerialPort> serial_port_;
  std::thread receive_thread_;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr gimbal_joint_state_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr robot_motion_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr game_status_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt16MultiArray>::SharedPtr robot_hp_pub_;
  rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr sentry_posture_feedback_pub_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr cmd_gimbal_joint_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr cmd_shoot_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sentry_posture_sub_;
};

}  // namespace nhs_sentry_serial

#endif  // NHS_SENTRY_SERIAL__NHS_SENTRY_SERIAL_NODE_HPP_
