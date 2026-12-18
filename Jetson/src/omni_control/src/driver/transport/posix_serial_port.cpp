#include "omni_control/driver/transport/posix_serial_port.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>

namespace omni_control_driver
{

namespace
{
speed_t toBaudConst(std::uint32_t baudrate)
{
  switch (baudrate) {
    case 115200U: return B115200;
    case 230400U: return B230400;
    case 460800U: return B460800;
    case 921600U: return B921600;
#ifdef B1000000
    case 1000000U: return B1000000;
#endif
#ifdef B2000000
    case 2000000U: return B2000000;
#endif
    default: return B0;
  }
}
}  // namespace

PosixSerialPort::~PosixSerialPort()
{
  close();
}

bool PosixSerialPort::open(const std::string & device, std::uint32_t baudrate, std::string & error)
{
  close();
  const speed_t speed = toBaudConst(baudrate);
  if (speed == B0) {
    error = "unsupported baudrate: " + std::to_string(baudrate);
    return false;
  }
  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    error = std::string("open failed: ") + std::strerror(errno);
    return false;
  }
  if (::flock(fd_, LOCK_EX | LOCK_NB) != 0) {
    error = std::string("flock failed: ") + std::strerror(errno);
    close();
    return false;
  }
  termios tio{};
  if (::tcgetattr(fd_, &tio) != 0) {
    error = std::string("tcgetattr failed: ") + std::strerror(errno);
    close();
    return false;
  }
  ::cfmakeraw(&tio);
  tio.c_cflag |= (CLOCAL | CREAD | CS8);
  tio.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  ::cfsetispeed(&tio, speed);
  ::cfsetospeed(&tio, speed);
  if (::tcsetattr(fd_, TCSANOW, &tio) != 0) {
    error = std::string("tcsetattr failed: ") + std::strerror(errno);
    close();
    return false;
  }
  ::tcflush(fd_, TCIOFLUSH);
  return true;
}

void PosixSerialPort::close()
{
  if (fd_ >= 0) {
    ::flock(fd_, LOCK_UN);
    ::close(fd_);
    fd_ = -1;
  }
}

SerialPort::IoResult PosixSerialPort::readSome(
  std::uint8_t * dst, std::size_t capacity, std::size_t & out_bytes, std::string & error)
{
  out_bytes = 0U;
  if (fd_ < 0) {
    error = "port closed";
    return IoResult::Failed;
  }
  // VMIN=0, VTIME=0 时 Linux TTY 空读返回 0，不是 EAGAIN。先 poll，避免把空缓冲当成 EOF 关掉串口。
  pollfd pfd{};
  pfd.fd = fd_;
  pfd.events = POLLIN;
  const int ready = ::poll(&pfd, 1, 0);
  if (ready < 0) {
    if (errno == EINTR) {
      return IoResult::Interrupted;
    }
    error = std::string("poll failed: ") + std::strerror(errno);
    return IoResult::Failed;
  }
  if ((pfd.revents & (POLLERR | POLLNVAL)) != 0) {
    error = "serial poll error";
    return IoResult::Failed;
  }
  if (ready == 0) {
    return IoResult::WouldBlock;
  }
  if ((pfd.revents & POLLIN) == 0 && (pfd.revents & POLLHUP) != 0) {
    error = "serial hangup";
    return IoResult::Failed;
  }
  const ssize_t n = ::read(fd_, dst, capacity);
  if (n > 0) {
    out_bytes = static_cast<std::size_t>(n);
    return IoResult::Ok;
  }
  if (n == 0) {
    if ((pfd.revents & POLLHUP) != 0) {
      error = "serial EOF";
      return IoResult::Failed;
    }
    return IoResult::WouldBlock;
  }
  if (errno == EAGAIN || errno == EWOULDBLOCK) {
    return IoResult::WouldBlock;
  }
  if (errno == EINTR) {
    return IoResult::Interrupted;
  }
  error = std::string("read failed: ") + std::strerror(errno);
  return IoResult::Failed;
}

SerialPort::IoResult PosixSerialPort::writeAll(
  const std::uint8_t * data, std::size_t len, std::string & error)
{
  if (fd_ < 0) {
    error = "port closed";
    return IoResult::Failed;
  }
  std::size_t written = 0U;
  int poll_budget_ms = 10;
  while (written < len) {
    const ssize_t n = ::write(fd_, data + written, len - written);
    if (n > 0) {
      written += static_cast<std::size_t>(n);
      continue;
    }
    if (n < 0 && errno == EINTR) {
      continue;
    }
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      // 一个字节都没写出时可以下次再试。已经写出帧头就必须把这一帧写完。
      if (written == 0U) {
        return IoResult::WouldBlock;
      }
      if (poll_budget_ms <= 0) {
        error = "write timed out with a partial frame";
        return IoResult::Failed;
      }
      const int slice_ms = poll_budget_ms < 5 ? poll_budget_ms : 5;
      pollfd pfd{};
      pfd.fd = fd_;
      pfd.events = POLLOUT;
      const int ready = ::poll(&pfd, 1, slice_ms);
      poll_budget_ms -= slice_ms;
      if (ready < 0 && errno == EINTR) {
        continue;
      }
      if (ready < 0) {
        error = std::string("poll failed: ") + std::strerror(errno);
        return IoResult::Failed;
      }
      continue;
    }
    if (n == 0) {
      error = "serial write returned 0 bytes";
      return IoResult::Failed;
    }
    error = std::string("write failed: ") + std::strerror(errno);
    return IoResult::Failed;
  }
  return IoResult::Ok;
}

}  // namespace omni_control_driver
