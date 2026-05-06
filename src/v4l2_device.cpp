#include "mycar_sensor_rs_d435i/v4l2_device.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/select.h>
#include <unistd.h>

namespace mycar_sensor_rs_d435i
{

V4l2Device::~V4l2Device()
{
  close_device();
}

bool V4l2Device::open_device(const std::string & device)
{
  close_device();
  fd_ = ::open(device.c_str(), O_RDWR | O_NONBLOCK, 0);
  if (fd_ < 0) {
    set_error("open failed for " + device + ": " + std::strerror(errno));
    return false;
  }
  device_path_ = device;
  return true;
}

bool V4l2Device::configure(uint32_t width, uint32_t height, uint32_t fourcc, uint32_t fps)
{
  if (fd_ < 0) {
    set_error("configure called while device is closed");
    return false;
  }

  v4l2_capability cap{};
  if (!xioctl(VIDIOC_QUERYCAP, &cap)) {
    set_error("VIDIOC_QUERYCAP failed: " + std::string(std::strerror(errno)));
    return false;
  }

  v4l2_format fmt{};
  fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  fmt.fmt.pix.width = width;
  fmt.fmt.pix.height = height;
  fmt.fmt.pix.pixelformat = fourcc;
  fmt.fmt.pix.field = V4L2_FIELD_NONE;

  if (!xioctl(VIDIOC_S_FMT, &fmt)) {
    set_error("VIDIOC_S_FMT failed: " + std::string(std::strerror(errno)));
    return false;
  }

  width_ = fmt.fmt.pix.width;
  height_ = fmt.fmt.pix.height;
  bytes_per_line_ = fmt.fmt.pix.bytesperline;
  size_image_ = fmt.fmt.pix.sizeimage;

  if (width_ != width || height_ != height) {
    std::ostringstream oss;
    oss << "device adjusted resolution from " << width << "x" << height
        << " to " << width_ << "x" << height_;
    set_error(oss.str());
    return false;
  }

  v4l2_streamparm parm{};
  parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  parm.parm.capture.timeperframe.numerator = 1;
  parm.parm.capture.timeperframe.denominator = fps;
  xioctl(VIDIOC_S_PARM, &parm);

  return true;
}

bool V4l2Device::start_streaming(uint32_t buffer_count)
{
  if (fd_ < 0) {
    set_error("start_streaming called while device is closed");
    return false;
  }

  v4l2_requestbuffers req{};
  req.count = buffer_count;
  req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  req.memory = V4L2_MEMORY_MMAP;

  if (!xioctl(VIDIOC_REQBUFS, &req)) {
    set_error("VIDIOC_REQBUFS failed: " + std::string(std::strerror(errno)));
    return false;
  }
  if (req.count < 2) {
    set_error("insufficient V4L2 buffers");
    return false;
  }

  buffers_.resize(req.count);
  for (uint32_t i = 0; i < req.count; ++i) {
    v4l2_buffer buf{};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = i;
    if (!xioctl(VIDIOC_QUERYBUF, &buf)) {
      set_error("VIDIOC_QUERYBUF failed: " + std::string(std::strerror(errno)));
      return false;
    }
    buffers_[i].length = buf.length;
    buffers_[i].start = ::mmap(nullptr, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, buf.m.offset);
    if (buffers_[i].start == MAP_FAILED) {
      set_error("mmap failed: " + std::string(std::strerror(errno)));
      buffers_[i].start = nullptr;
      return false;
    }
  }

  for (uint32_t i = 0; i < buffers_.size(); ++i) {
    v4l2_buffer buf{};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = i;
    if (!xioctl(VIDIOC_QBUF, &buf)) {
      set_error("VIDIOC_QBUF failed: " + std::string(std::strerror(errno)));
      return false;
    }
  }

  v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (!xioctl(VIDIOC_STREAMON, &type)) {
    set_error("VIDIOC_STREAMON failed: " + std::string(std::strerror(errno)));
    return false;
  }
  streaming_ = true;
  return true;
}

void V4l2Device::stop_streaming()
{
  if (fd_ >= 0 && streaming_) {
    if (frame_outstanding_) {
      release_frame();
    }
    v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    ::ioctl(fd_, VIDIOC_STREAMOFF, &type);
  }
  streaming_ = false;

  for (auto & b : buffers_) {
    if (b.start != nullptr) {
      ::munmap(b.start, b.length);
      b.start = nullptr;
      b.length = 0;
    }
  }
  buffers_.clear();
}

void V4l2Device::close_device()
{
  stop_streaming();
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool V4l2Device::read_frame(V4l2Frame & frame, int timeout_ms)
{
  if (fd_ < 0 || !streaming_) {
    set_error("read_frame called while stream is not active");
    return false;
  }

  if (frame_outstanding_) {
    release_frame();
  }

  fd_set fds;
  FD_ZERO(&fds);
  FD_SET(fd_, &fds);
  timeval tv{};
  tv.tv_sec = timeout_ms / 1000;
  tv.tv_usec = (timeout_ms % 1000) * 1000;

  const int r = ::select(fd_ + 1, &fds, nullptr, nullptr, &tv);
  if (r < 0) {
    if (errno == EINTR) {
      return false;
    }
    set_error("select failed: " + std::string(std::strerror(errno)));
    return false;
  }
  if (r == 0) {
    set_error("select timeout");
    return false;
  }

  v4l2_buffer buf{};
  buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  buf.memory = V4L2_MEMORY_MMAP;

  if (!xioctl(VIDIOC_DQBUF, &buf)) {
    if (errno == EAGAIN) {
      return false;
    }
    set_error("VIDIOC_DQBUF failed: " + std::string(std::strerror(errno)));
    return false;
  }

  if (buf.index >= buffers_.size()) {
    set_error("VIDIOC_DQBUF returned invalid buffer index");
    return false;
  }

  active_buffer_ = buf;
  frame_outstanding_ = true;
  frame.data = static_cast<const uint8_t *>(buffers_[buf.index].start);
  frame.bytes_used = buf.bytesused;
  frame.width = width_;
  frame.height = height_;
  frame.bytes_per_line = bytes_per_line_;
  frame.size_image = size_image_;
  frame.sequence = buf.sequence;
  return true;
}

void V4l2Device::release_frame()
{
  if (fd_ >= 0 && frame_outstanding_) {
    xioctl(VIDIOC_QBUF, &active_buffer_);
    frame_outstanding_ = false;
  }
}

bool V4l2Device::is_open() const { return fd_ >= 0; }
std::string V4l2Device::last_error() const { return last_error_; }
std::string V4l2Device::device_path() const { return device_path_; }
uint32_t V4l2Device::width() const { return width_; }
uint32_t V4l2Device::height() const { return height_; }
uint32_t V4l2Device::bytes_per_line() const { return bytes_per_line_; }
uint32_t V4l2Device::size_image() const { return size_image_; }

bool V4l2Device::xioctl(unsigned long request, void * arg)
{
  int r = -1;
  do {
    r = ::ioctl(fd_, request, arg);
  } while (r == -1 && errno == EINTR);
  return r != -1;
}

void V4l2Device::set_error(const std::string & msg)
{
  last_error_ = msg;
}

}  // namespace mycar_sensor_rs_d435i
