//这是定义我们的协议的代码

#ifndef NHS_SENTRY_SERIAL__PROTOCOL_HPP_
#define NHS_SENTRY_SERIAL__PROTOCOL_HPP_

//头文件，引入基础类型，让我能用uint8_t,int32_t等固定字节大小的类型，和std::vector<>这种字节数组
#include <cstdint>
#include <vector>

//命名空间，意思是这些东西都属于nhs_sentry_serial这个空间，避免和其他库的名字冲突
namespace nhs_sentry_serial
{

//常量和ID，这里是南海鲨 BCP 协议固定帧头，即我们每一帧都用0×FF开头
constexpr uint8_t HEAD = 0xFF;

//目标地址，来自《南海鲨串口通信数据协议》
enum class DeviceAddress : uint8_t
{
    MAINFOLD = 0x01,
    SENTRY_UP = 0x02,
    SENTRY_DOWN = 0x03,
    SENTRY = 0x03,
    STANDARD = 0x10,
};

//数据包定义，数据包 ID，来自《南海鲨串口通信数据协议》
  enum class PacketId : uint8_t
  {
    SENTRY_POSTURE_FDB = 0x06,
    CHASSIS_ODOM = 0x11,
    CHASSIS_CTRL = 0x12,
    CHASSIS_IMU = 0x13,
    SENTRY_POSTURE_CMD = 0x15,
    GIMBAL = 0x20,
    GAME_STATUS = 0x30,
    ROBOT_HP = 0x31,
    BARREL = 0x40,
    HEARTBEAT = 0xF0,
  };

//强制字节对齐，结构体里让编译器不要塞空字节，严格对齐
#pragma pack(push, 1)

 // BCP 通用帧头结构：HEAD | D_ADDR | ID | LEN
 //                =0×FF   d_addr  id   len  
  struct BcpHeader
  {
    uint8_t head;
    uint8_t d_addr;
    uint8_t id;
    uint8_t len;
  };

  // imu数据结构，来自协议里，0x13 chassis_imu，表示C 板上发 IMU
  struct ChassisImuPayload
  {
    int32_t chassis_imu_eul_yaw;
    int32_t chassis_imu_eul_pit;
    int32_t chassis_imu_eul_rol;
    int32_t chassis_imu_angle_x;
    int32_t chassis_imu_angle_y;
    int32_t chassis_imu_angle_z;
    int32_t chassis_imu_acc_x;
    int32_t chassis_imu_acc_y;
    int32_t chassis_imu_acc_z;
  };

  //来自协议里的 0x20 gimbal，云台状态/控制
  struct GimbalPayload
  {
    uint8_t gimbal_ctrl_mode;
    int32_t gimbal_yaw;
    int32_t gimbal_pitch;
    int32_t gimbal_roll;
    int32_t gimbal_yaw_speed;
    int32_t gimbal_pitch_speed;
    int32_t gimbal_roll_speed;
  };

  // 来自协议里的0x12 chassis_ctrl，底盘控制结构，MiniPC 下发底盘控制
  struct ChassisCtrlPayload
  {
    int32_t chassis_target_linear_x;
    int32_t chassis_target_linear_y;
    int32_t chassis_target_linear_z;
    int32_t chassis_target_angular_x;
    int32_t chassis_target_angular_y;
    int32_t chassis_target_angular_z;
  };

  //哨兵姿态结构，0x15 sentry_posture_cmd，MiniPC 下发哨兵姿态。
  // 取值来自旧通信 dispatch.py 和 posture_teleop.py：1=进攻，2=防御，3=移动。
  struct SentryPosturePayload
  {
    uint8_t posture;
  };

  struct HeartbeatPayload
  {
    uint8_t heartbeat;
  };

  // odom frame from the old protocol, used to publish chassis motion information
  struct ChassisOdomPayload
  {
    int32_t odom_velocity_x;
    int32_t odom_velocity_y;
    int32_t odom_angular_velocity;
    int32_t odom_position_x;
    int32_t odom_position_y;
    int32_t odom_angle;
  };

  // game status frame, the first two bytes are mode-like flags and the last one is remaining time
  struct GameStatusPayload
  {
    uint8_t game_type;
    uint8_t game_progress;
    uint16_t stage_remain_time;
  };

  // all robot hp frame from the old protocol
  struct RobotHpPayload
  {
    uint16_t red_1_robot_hp;
    uint16_t red_2_robot_hp;
    uint16_t red_3_robot_hp;
    uint16_t red_4_robot_hp;
    uint16_t red_5_robot_hp;
    uint16_t red_7_robot_hp;
    uint16_t red_outpost_hp;
    uint16_t red_base_hp;
    uint16_t blue_1_robot_hp;
    uint16_t blue_2_robot_hp;
    uint16_t blue_3_robot_hp;
    uint16_t blue_4_robot_hp;
    uint16_t blue_5_robot_hp;
    uint16_t blue_7_robot_hp;
    uint16_t blue_outpost_hp;
    uint16_t blue_base_hp;
  };

  // shooter frame, MiniPC usually only needs the first byte to tell C board to fire
  struct BarrelPayload
  {
    uint8_t is_shoot;
    int32_t bullet_vel;
    int16_t remain_bullet;
  };

  #pragma pack(pop)

  // 双累加校验结果，南海鲨协议最后有两个校验字节，SUM_CHECK | ADD_CHECK，所以这里用一个结构体保存它们
  struct Checksum
  {
    uint8_t sum_check;
    uint8_t add_check;
  };

  Checksum calculateChecksum(const std::vector<uint8_t> & bytes);


//函数声明，意思是给出一串字节，算出双累加校验
// 也就是从：底盘速度数据，变成：
// FF | D_ADDR | ID | LEN | DATA | SUM_CHECK | ADD_CHECK

  std::vector<uint8_t> packFrame(
    DeviceAddress address,
    PacketId id,
    const uint8_t * payload,
    uint8_t payload_len);

  bool verifyFrame(const std::vector<uint8_t> & frame);

  }  // namespace nhs_sentry_serial

  #endif  //NHS_SENTRY_SERIAL__PROTOCOL_HPP_
//防止这个头文件被重复包含，导致编译报错



