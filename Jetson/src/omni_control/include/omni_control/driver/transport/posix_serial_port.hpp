#pragma once

#include <string>
#include "omni_control/driver/transport/serial_port.hpp"

namespace omni_control_driver
{

// POSIX termios 非阻塞串口实现，支持低延迟模式与文件排他锁。
class PosixSerialPort : public SerialPort
{
public:
  PosixSerialPort() = default;
  ~PosixSerialPort() override;

  bool open(const std::string & device, std::uint32_t baudrate, std::string & error) override;
  void close() override;
  bool isOpen() const noexcept override { return fd_ >= 0; }
  IoResult readSome(
    std::uint8_t * dst, std::size_t capacity, std::size_t & out_bytes, std::string & error) override;
  IoResult writeAll(const std::uint8_t * data, std::size_t len, std::string & error) override;

private:
  int fd_{-1};
  bool locked_{false};
};

}  // namespace omni_control_driver
