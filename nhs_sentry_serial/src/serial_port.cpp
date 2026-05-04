#include "nhs_sentry_serial/serial_port.hpp"


//
//构造函数：创建 IoContext、SerialDriver、SerialPortConfig，相当于把“串口工具”准
//备好
//open()：第一次调用时先 init_port()，然后真正 open()
//sendBytes()：如果串口没开，直接失败；开着就把 std::vector<uint8_t> 发出去
//receiveBytes()：循环读，直到读够你要的长度为止
namespace nhs_sentry_serial
{

SerialPort::SerialPort(const std::string & device_name, uint32_t baud_rate)
: device_name_(device_name),
  owned_ctx_(new IoContext(2)),
  serial_driver_(new drivers::serial_driver::SerialDriver(*owned_ctx_)),
  is_initialized_(false)
{
  using FlowControl = drivers::serial_driver::FlowControl;
  using Parity = drivers::serial_driver::Parity;
  using StopBits = drivers::serial_driver::StopBits;

  device_config_ = std::make_unique<drivers::serial_driver::SerialPortConfig>(
    baud_rate, FlowControl::NONE, Parity::NONE, StopBits::ONE);
}

SerialPort::~SerialPort()
{
  close();

  if (owned_ctx_) {
    owned_ctx_->waitForExit();
  }
}

bool SerialPort::open()
{
  try {
    if (!is_initialized_) {
      serial_driver_->init_port(device_name_, *device_config_);
      is_initialized_ = true;
    }

    if (!serial_driver_->port()->is_open()) {
      serial_driver_->port()->open();
    }

    return serial_driver_->port()->is_open();
  } catch (...) {
    return false;
  }
}

void SerialPort::close()
{
  try {
    if (serial_driver_ && serial_driver_->port()->is_open()) {
      serial_driver_->port()->close();
    }
  } catch (...) {
  }
}

bool SerialPort::isOpen() const
{
  if (!serial_driver_) {
    return false;
  }

  return serial_driver_->port()->is_open();
}

bool SerialPort::sendBytes(const std::vector<uint8_t> & data)
{
  if (!isOpen()) {
    return false;
  }

  if (data.empty()) {
    return true;
  }

  try {
    serial_driver_->port()->send(data);
    return true;
  } catch (...) {
    return false;
  }
}

bool SerialPort::receiveBytes(std::vector<uint8_t> & data, size_t size)
{
  if (!isOpen()) {
    return false;
  }

  data.assign(size, 0);

  try {
    size_t total_received = 0;

    while (total_received < size) {
      std::vector<uint8_t> chunk(size - total_received);
      const auto received = serial_driver_->port()->receive(chunk);

      if (received <= 0) {
        return false;
      }

      for (int i = 0; i < received; ++i) {
        data[total_received + static_cast<size_t>(i)] = chunk[static_cast<size_t>(i)];
      }
      total_received += static_cast<size_t>(received);
    }

    return true;
  } catch (...) {
    return false;
  }
}

}  // namespace nhs_sentry_serial
