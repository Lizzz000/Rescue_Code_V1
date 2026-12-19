#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace omni_control_driver
{

// 串口传输层抽象接口，便于实机 POSIX 串口与单元测试 Mock 替换。
class SerialPort
{
public:
  enum class IoResult
  {
    Ok,
    WouldBlock,
    Interrupted,
    Failed
  };

  virtual ~SerialPort() = default;
  virtual bool open(const std::string & device, std::uint32_t baudrate, std::string & error) = 0;
  virtual void close() = 0;
  virtual bool isOpen() const noexcept = 0;
  virtual IoResult readSome(
    std::uint8_t * dst, std::size_t capacity, std::size_t & out_bytes, std::string & error) = 0;
  virtual IoResult writeAll(
    const std::uint8_t * data, std::size_t len, std::string & error) = 0;
};

}  // namespace omni_control_driver
