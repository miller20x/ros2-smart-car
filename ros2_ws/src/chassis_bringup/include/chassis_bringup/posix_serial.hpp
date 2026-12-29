#ifndef CHASSIS_BRINGUP_POSIX_SERIAL_HPP_
#define CHASSIS_BRINGUP_POSIX_SERIAL_HPP_

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>

namespace chassis_bringup
{

class PosixSerial
{
public:
  PosixSerial();
  ~PosixSerial();

  PosixSerial(const PosixSerial &) = delete;
  PosixSerial & operator=(const PosixSerial &) = delete;

  bool open(const std::string & port, int baud_rate, int timeout_ms = 50);
  void close();
  bool isOpen() const;

  // Reads a single byte with poll() timeout. Returns true if a byte was read.
  bool readByte(uint8_t & byte);

  // Thread-safe write of all len bytes. Returns number of bytes written, or -1 on error.
  ssize_t write(const uint8_t * data, size_t len);

  std::string lastError() const {return last_error_;}

private:
  static unsigned int baudRateToSpeed(int baud_rate);

  int fd_;
  int timeout_ms_;
  mutable std::mutex write_mutex_;
  std::string last_error_;
};

}  // namespace chassis_bringup

#endif  // CHASSIS_BRINGUP_POSIX_SERIAL_HPP_
