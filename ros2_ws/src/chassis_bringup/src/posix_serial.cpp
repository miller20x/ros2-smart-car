#include "chassis_bringup/posix_serial.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace chassis_bringup
{

PosixSerial::PosixSerial()
: fd_(-1), timeout_ms_(50)
{
}

PosixSerial::~PosixSerial()
{
  close();
}

unsigned int PosixSerial::baudRateToSpeed(int baud_rate)
{
  switch (baud_rate) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: return B115200;
  }
}

bool PosixSerial::open(const std::string & port, int baud_rate, int timeout_ms)
{
  close();
  timeout_ms_ = timeout_ms;

  fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    last_error_ = std::string("open(") + port + ") failed: " + std::strerror(errno);
    return false;
  }

  struct termios tty;
  std::memset(&tty, 0, sizeof(tty));
  if (::tcgetattr(fd_, &tty) != 0) {
    last_error_ = std::string("tcgetattr failed: ") + std::strerror(errno);
    close();
    return false;
  }

  ::cfmakeraw(&tty);
  const speed_t speed = static_cast<speed_t>(baudRateToSpeed(baud_rate));
  ::cfsetispeed(&tty, speed);
  ::cfsetospeed(&tty, speed);

  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~CSIZE;
  tty.c_cflag |= CS8;
  tty.c_cflag &= ~PARENB;
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CRTSCTS;

  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;

  if (::tcsetattr(fd_, TCSANOW, &tty) != 0) {
    last_error_ = std::string("tcsetattr failed: ") + std::strerror(errno);
    close();
    return false;
  }

  ::tcflush(fd_, TCIOFLUSH);
  last_error_.clear();
  return true;
}

void PosixSerial::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool PosixSerial::isOpen() const
{
  return fd_ >= 0;
}

bool PosixSerial::readByte(uint8_t & byte)
{
  if (fd_ < 0) {
    return false;
  }

  struct pollfd pfd;
  pfd.fd = fd_;
  pfd.events = POLLIN;
  pfd.revents = 0;

  const int ret = ::poll(&pfd, 1, timeout_ms_);
  if (ret <= 0 || !(pfd.revents & POLLIN)) {
    return false;
  }

  const ssize_t n = ::read(fd_, &byte, 1);
  return n == 1;
}

ssize_t PosixSerial::write(const uint8_t * data, size_t len)
{
  std::lock_guard<std::mutex> lock(write_mutex_);
  if (fd_ < 0) {
    last_error_ = "serial port is not open";
    return -1;
  }

  size_t total_written = 0;
  while (total_written < len) {
    const ssize_t n = ::write(fd_, data + total_written, len - total_written);
    if (n > 0) {
      total_written += static_cast<size_t>(n);
    } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      struct pollfd pfd;
      pfd.fd = fd_;
      pfd.events = POLLOUT;
      pfd.revents = 0;
      if (::poll(&pfd, 1, timeout_ms_) <= 0) {
        last_error_ = "serial write timeout";
        return -1;
      }
    } else if (n < 0 && errno == EINTR) {
      continue;
    } else {
      last_error_ = std::string("serial write failed: ") + std::strerror(errno);
      return -1;
    }
  }
  return static_cast<ssize_t>(total_written);
}

}  // namespace chassis_bringup
