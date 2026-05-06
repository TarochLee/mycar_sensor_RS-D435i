#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <linux/videodev2.h>

namespace mycar_sensor_rs_d435i
{

struct V4l2Frame
{
  const uint8_t * data{nullptr};
  size_t bytes_used{0};
  uint32_t width{0};
  uint32_t height{0};
  uint32_t bytes_per_line{0};
  uint32_t size_image{0};
  uint32_t sequence{0};
};

class V4l2Device
{
public:
  V4l2Device() = default;
  ~V4l2Device();

  V4l2Device(const V4l2Device &) = delete;
  V4l2Device & operator=(const V4l2Device &) = delete;

  bool open_device(const std::string & device);
  bool configure(uint32_t width, uint32_t height, uint32_t fourcc, uint32_t fps);
  bool start_streaming(uint32_t buffer_count = 4);
  void stop_streaming();
  void close_device();

  bool read_frame(V4l2Frame & frame, int timeout_ms = 1000);
  void release_frame();

  bool is_open() const;
  std::string last_error() const;
  std::string device_path() const;
  uint32_t width() const;
  uint32_t height() const;
  uint32_t bytes_per_line() const;
  uint32_t size_image() const;

private:
  struct Buffer
  {
    void * start{nullptr};
    size_t length{0};
  };

  bool xioctl(unsigned long request, void * arg);
  void set_error(const std::string & msg);

  int fd_{-1};
  std::string device_path_;
  std::string last_error_;
  std::vector<Buffer> buffers_;
  bool streaming_{false};
  bool frame_outstanding_{false};
  v4l2_buffer active_buffer_{};

  uint32_t width_{0};
  uint32_t height_{0};
  uint32_t bytes_per_line_{0};
  uint32_t size_image_{0};
};

}  // namespace mycar_sensor_rs_d435i
