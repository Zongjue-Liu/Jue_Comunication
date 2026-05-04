//定义了一个SerialPort类，用于管理串口通信，
// open() 打开串口
//close() 关闭串口
//isOpen() 检查串口是否打开
//sendBytes() 发送一串字节
//receiveBytes() 按指定长度接收字节


//防止重复定义
#ifndef NHS_SENTRY_SERIAL__SERIAL_PORT_HPP_
#define NHS_SENTRY_SERIAL__SERIAL_PORT_HPP_

//标准库头文件
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

//ros2串口驱动库
#include "serial_driver/serial_driver.hpp"

//命名空间
namespace nhs_sentry_serial
{

//封装的串口类
class SerialPort
{
public:
  SerialPort(const std::string & device_name, uint32_t baud_rate);
  ~SerialPort();

  bool open();
  void close();
  bool isOpen() const;

  bool sendBytes(const std::vector<uint8_t> & data);
  bool receiveBytes(std::vector<uint8_t> & data, size_t size);

private:
  std::string device_name_;
  std::unique_ptr<IoContext> owned_ctx_;
  std::unique_ptr<drivers::serial_driver::SerialPortConfig> device_config_;
  std::unique_ptr<drivers::serial_driver::SerialDriver> serial_driver_;
  bool is_initialized_;
};

}  // namespace nhs_sentry_serial

#endif  // NHS_SENTRY_SERIAL__SERIAL_PORT_HPP_
