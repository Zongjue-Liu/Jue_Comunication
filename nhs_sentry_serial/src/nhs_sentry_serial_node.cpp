#include "nhs_sentry_serial/nhs_sentry_serial_node.hpp"

#include <chrono>
#include <cstring>
#include <cmath>
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace nhs_sentry_serial
{

namespace
{

constexpr std::chrono::milliseconds RECEIVE_IDLE_SLEEP(2);
constexpr std::chrono::milliseconds HEARTBEAT_PERIOD(500);

template<typename T>
T payloadFromFrame(const std::vector<uint8_t> & frame)
{
  T payload{};
  if (frame.size() < sizeof(BcpHeader) + sizeof(T) + sizeof(Checksum)) {
    return payload;
  }

  std::memcpy(
    &payload,
    frame.data() + sizeof(BcpHeader),
    sizeof(T));
  return payload;
}

}  // namespace

NhsSentrySerialNode::NhsSentrySerialNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("nhs_sentry_serial_node", options),
  baud_rate_(115200),
  target_address_(static_cast<uint8_t>(DeviceAddress::SENTRY)),
  default_gimbal_ctrl_mode_(0),
  running_(true),
  heartbeat_value_(0),
  last_heartbeat_time_(std::chrono::steady_clock::now())
{
  getParams();
  createPublisher();
  createSubscription();

  if (!initSerial()) {
    RCLCPP_WARN(get_logger(), "Serial port was not opened at startup, receive loop will keep idling");
  }

  receive_thread_ = std::thread(&NhsSentrySerialNode::receiveLoop, this);
}

NhsSentrySerialNode::~NhsSentrySerialNode()
{
  running_.store(false);

  if (receive_thread_.joinable()) {
    receive_thread_.join();
  }

  if (serial_port_) {
    serial_port_->close();
  }
}

void NhsSentrySerialNode::getParams()
{
  device_name_ = declare_parameter<std::string>("device_name", "/dev/ttyUSB0");
  baud_rate_ = declare_parameter<int>("baud_rate", 115200);
  target_address_ = static_cast<uint8_t>(declare_parameter<int>("target_address", 0x03));
  default_gimbal_ctrl_mode_ = static_cast<uint8_t>(declare_parameter<int>("gimbal_ctrl_mode", 0));
}

void NhsSentrySerialNode::createPublisher()
{
  imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("serial/imu", 10);
  gimbal_joint_state_pub_ =
    create_publisher<sensor_msgs::msg::JointState>("serial/gimbal_joint_state", 10);
  robot_motion_pub_ = create_publisher<geometry_msgs::msg::Twist>("serial/robot_motion", 10);
  game_status_pub_ = create_publisher<std_msgs::msg::Int32MultiArray>("referee/game_status", 10);
  robot_hp_pub_ = create_publisher<std_msgs::msg::UInt16MultiArray>("referee/all_robot_hp", 10);
  sentry_posture_feedback_pub_ =
    create_publisher<std_msgs::msg::Int8>("/status/sentry_posture_feedback", 10);
}

void NhsSentrySerialNode::createSubscription()
{
  cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel", 10,
    std::bind(&NhsSentrySerialNode::cmdVelCallback, this, std::placeholders::_1));

  cmd_gimbal_joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
    "cmd_gimbal_joint", 10,
    std::bind(&NhsSentrySerialNode::cmdGimbalJointCallback, this, std::placeholders::_1));

  cmd_shoot_sub_ = create_subscription<std_msgs::msg::UInt8>(
    "cmd_shoot", 10,
    std::bind(&NhsSentrySerialNode::cmdShootCallback, this, std::placeholders::_1));

  sentry_posture_sub_ = create_subscription<std_msgs::msg::UInt8>(
    "manual/sentry_posture", 10,
    std::bind(&NhsSentrySerialNode::sentryPostureCallback, this, std::placeholders::_1));
}

bool NhsSentrySerialNode::initSerial()
{
  serial_port_ = std::make_unique<SerialPort>(device_name_, static_cast<uint32_t>(baud_rate_));
  return serial_port_->open();
}

void NhsSentrySerialNode::receiveLoop()
{
  while (rclcpp::ok() && running_.load()) {
    sendHeartbeat();

    if (!serial_port_ || !serial_port_->isOpen()) {
      std::this_thread::sleep_for(RECEIVE_IDLE_SLEEP);
      continue;
    }

    std::vector<uint8_t> head_byte;
    if (!serial_port_->receiveBytes(head_byte, 1)) {
      std::this_thread::sleep_for(RECEIVE_IDLE_SLEEP);
      continue;
    }

    if (head_byte[0] != HEAD) {
      continue;
    }

    std::vector<uint8_t> rest_of_header;
    if (!serial_port_->receiveBytes(rest_of_header, sizeof(BcpHeader) - 1)) {
      continue;
    }

    const uint8_t payload_len = rest_of_header[2];
    std::vector<uint8_t> payload_and_checksum;
    if (!serial_port_->receiveBytes(payload_and_checksum, static_cast<size_t>(payload_len) + sizeof(Checksum))) {
      continue;
    }

    std::vector<uint8_t> frame;
    frame.reserve(sizeof(BcpHeader) + payload_and_checksum.size());
    frame.push_back(head_byte[0]);
    frame.insert(frame.end(), rest_of_header.begin(), rest_of_header.end());
    frame.insert(frame.end(), payload_and_checksum.begin(), payload_and_checksum.end());

    if (!verifyFrame(frame)) {
      RCLCPP_WARN(get_logger(), "Received one invalid frame, checksum or length did not match");
      continue;
    }

    handleFrame(frame);
  }
}

bool NhsSentrySerialNode::sendFrame(PacketId id, const uint8_t * payload, uint8_t payload_len)
{
  if (!serial_port_) {
    return false;
  }

  if (!serial_port_->isOpen() && !serial_port_->open()) {
    RCLCPP_ERROR(get_logger(), "Serial port is not open, send failed");
    return false;
  }

  const auto frame = packFrame(
    static_cast<DeviceAddress>(target_address_),
    id,
    payload,
    payload_len);

  return serial_port_->sendBytes(frame);
}

void NhsSentrySerialNode::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  ChassisCtrlPayload payload{};
  payload.chassis_target_linear_x = linearToProtocol(msg->linear.x);
  payload.chassis_target_linear_y = linearToProtocol(msg->linear.y);
  payload.chassis_target_linear_z = linearToProtocol(msg->linear.z);
  payload.chassis_target_angular_x = unitToTenThousand(msg->angular.x);
  payload.chassis_target_angular_y = unitToTenThousand(msg->angular.y);
  payload.chassis_target_angular_z = unitToTenThousand(msg->angular.z);

  if (!sendFrame(PacketId::CHASSIS_CTRL, reinterpret_cast<const uint8_t *>(&payload), sizeof(payload))) {
    RCLCPP_WARN(get_logger(), "Failed to send chassis control frame");
  }
}

void NhsSentrySerialNode::cmdGimbalJointCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  GimbalPayload payload{};
  payload.gimbal_ctrl_mode = default_gimbal_ctrl_mode_;

  for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
    if (msg->name[i] == "gimbal_yaw_joint" || msg->name[i] == "yaw_joint") {
      payload.gimbal_yaw = radToMilliDegree(msg->position[i]);
    } else if (msg->name[i] == "gimbal_pitch_joint" || msg->name[i] == "pitch_joint") {
      payload.gimbal_pitch = radToMilliDegree(msg->position[i]);
    }
  }

  for (size_t i = 0; i < msg->name.size() && i < msg->velocity.size(); ++i) {
    if (msg->name[i] == "gimbal_yaw_joint" || msg->name[i] == "yaw_joint") {
      payload.gimbal_yaw_speed = radToMilliDegree(msg->velocity[i]);
    } else if (msg->name[i] == "gimbal_pitch_joint" || msg->name[i] == "pitch_joint") {
      payload.gimbal_pitch_speed = radToMilliDegree(msg->velocity[i]);
    }
  }

  if (!sendFrame(PacketId::GIMBAL, reinterpret_cast<const uint8_t *>(&payload), sizeof(payload))) {
    RCLCPP_WARN(get_logger(), "Failed to send gimbal frame");
  }
}

void NhsSentrySerialNode::cmdShootCallback(const std_msgs::msg::UInt8::SharedPtr msg)
{
  BarrelPayload payload{};
  payload.is_shoot = msg->data;
  payload.bullet_vel = 0;
  payload.remain_bullet = 0;

  if (!sendFrame(PacketId::BARREL, reinterpret_cast<const uint8_t *>(&payload), sizeof(payload))) {
    RCLCPP_WARN(get_logger(), "Failed to send barrel frame");
  }
}

void NhsSentrySerialNode::sentryPostureCallback(const std_msgs::msg::UInt8::SharedPtr msg)
{
  SentryPosturePayload payload{};
  payload.posture = msg->data;

  if (!sendFrame(
      PacketId::SENTRY_POSTURE_CMD,
      reinterpret_cast<const uint8_t *>(&payload),
      sizeof(payload)))
  {
    RCLCPP_WARN(get_logger(), "Failed to send sentry posture frame");
  }
}

void NhsSentrySerialNode::handleFrame(const std::vector<uint8_t> & frame)
{
  const auto id = static_cast<PacketId>(frame[2]);

  switch (id) {
    case PacketId::CHASSIS_IMU:
      publishImuData(payloadFromFrame<ChassisImuPayload>(frame));
      break;
    case PacketId::GIMBAL:
      publishGimbalData(payloadFromFrame<GimbalPayload>(frame));
      break;
    case PacketId::CHASSIS_ODOM:
      publishOdomData(payloadFromFrame<ChassisOdomPayload>(frame));
      break;
    case PacketId::GAME_STATUS:
      publishGameStatus(payloadFromFrame<GameStatusPayload>(frame));
      break;
    case PacketId::ROBOT_HP:
      publishRobotHp(payloadFromFrame<RobotHpPayload>(frame));
      break;
    case PacketId::SENTRY_POSTURE_FDB:
      publishSentryPostureFeedback(payloadFromFrame<SentryPosturePayload>(frame));
      break;
    default:
      RCLCPP_DEBUG(get_logger(), "Frame id 0x%02X is currently ignored", frame[2]);
      break;
  }
}

void NhsSentrySerialNode::publishImuData(const ChassisImuPayload & payload)
{
  sensor_msgs::msg::Imu msg;
  msg.header.stamp = now();
  msg.header.frame_id = "imu_link";

  const double roll = protocolMilliDegreeToRad(payload.chassis_imu_eul_rol);
  const double pitch = -protocolMilliDegreeToRad(payload.chassis_imu_eul_pit);
  const double yaw = protocolMilliDegreeToRad(payload.chassis_imu_eul_yaw);

  tf2::Quaternion q;
  q.setRPY(roll, pitch, yaw);
  msg.orientation = tf2::toMsg(q);

  msg.angular_velocity.x = protocolMilliDegreeToRad(payload.chassis_imu_angle_x);
  msg.angular_velocity.y = protocolMilliDegreeToRad(payload.chassis_imu_angle_y);
  msg.angular_velocity.z = protocolMilliDegreeToRad(payload.chassis_imu_angle_z);

  msg.linear_acceleration.x = protocolTenThousandToUnit(payload.chassis_imu_acc_x);
  msg.linear_acceleration.y = protocolTenThousandToUnit(payload.chassis_imu_acc_y);
  msg.linear_acceleration.z = protocolTenThousandToUnit(payload.chassis_imu_acc_z);

  imu_pub_->publish(msg);
}

void NhsSentrySerialNode::publishGimbalData(const GimbalPayload & payload)
{
  sensor_msgs::msg::JointState msg;
  msg.header.stamp = now();
  msg.name = {"yaw_joint", "pitch_joint"};
  msg.position = {
    protocolMilliDegreeToRad(payload.gimbal_yaw),
    protocolMilliDegreeToRad(payload.gimbal_pitch)};
  msg.velocity = {
    protocolMilliDegreeToRad(payload.gimbal_yaw_speed),
    protocolMilliDegreeToRad(payload.gimbal_pitch_speed)};

  gimbal_joint_state_pub_->publish(msg);
}

void NhsSentrySerialNode::publishOdomData(const ChassisOdomPayload & payload)
{
  geometry_msgs::msg::Twist msg;
  msg.linear.x = protocolTenThousandToUnit(payload.odom_velocity_x);
  msg.linear.y = protocolTenThousandToUnit(payload.odom_velocity_y);
  msg.angular.z = protocolTenThousandToUnit(payload.odom_angular_velocity);
  robot_motion_pub_->publish(msg);
}

void NhsSentrySerialNode::publishGameStatus(const GameStatusPayload & payload)
{
  std_msgs::msg::Int32MultiArray msg;
  msg.data = {
    static_cast<int32_t>(payload.game_type),
    static_cast<int32_t>(payload.game_progress),
    static_cast<int32_t>(payload.stage_remain_time)};
  game_status_pub_->publish(msg);
}

void NhsSentrySerialNode::publishRobotHp(const RobotHpPayload & payload)
{
  std_msgs::msg::UInt16MultiArray msg;
  msg.data = {
    payload.red_1_robot_hp,
    payload.red_2_robot_hp,
    payload.red_3_robot_hp,
    payload.red_4_robot_hp,
    payload.red_5_robot_hp,
    payload.red_7_robot_hp,
    payload.red_outpost_hp,
    payload.red_base_hp,
    payload.blue_1_robot_hp,
    payload.blue_2_robot_hp,
    payload.blue_3_robot_hp,
    payload.blue_4_robot_hp,
    payload.blue_5_robot_hp,
    payload.blue_7_robot_hp,
    payload.blue_outpost_hp,
    payload.blue_base_hp};
  robot_hp_pub_->publish(msg);
}

void NhsSentrySerialNode::publishSentryPostureFeedback(const SentryPosturePayload & payload)
{
  std_msgs::msg::Int8 msg;
  msg.data = static_cast<int8_t>(payload.posture);
  sentry_posture_feedback_pub_->publish(msg);
}

void NhsSentrySerialNode::sendHeartbeat()
{
  const auto now_time = std::chrono::steady_clock::now();
  if (now_time - last_heartbeat_time_ < HEARTBEAT_PERIOD) {
    return;
  }

  HeartbeatPayload payload{};
  payload.heartbeat = heartbeat_value_;

  if (sendFrame(PacketId::HEARTBEAT, reinterpret_cast<const uint8_t *>(&payload), sizeof(payload))) {
    heartbeat_value_ = heartbeat_value_ == 0 ? 1 : 0;
    last_heartbeat_time_ = now_time;
  }
}

double NhsSentrySerialNode::protocolMilliDegreeToRad(int32_t value)
{
  return static_cast<double>(value) / 1000.0 * M_PI / 180.0;
}

double NhsSentrySerialNode::protocolTenThousandToUnit(int32_t value)
{
  return static_cast<double>(value) / 10000.0;
}

int32_t NhsSentrySerialNode::radToMilliDegree(double value)
{
  return static_cast<int32_t>(value * 180.0 / M_PI * 1000.0);
}

int32_t NhsSentrySerialNode::unitToTenThousand(double value)
{
  return static_cast<int32_t>(value * 10000.0);
}

int32_t NhsSentrySerialNode::linearToProtocol(double value)
{
  return static_cast<int32_t>(value * 10000.0);
}

}  // namespace nhs_sentry_serial
