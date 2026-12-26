#include <chrono>
#include <cmath>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cerrno>
#include <cstring>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include "protocol.h"

class BaseDriver : public rclcpp::Node {
public:
  BaseDriver() : Node("base_driver") {
    port_ = declare_parameter<std::string>("port", "/dev/car_stm32");
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 50);
    debug_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>("wheel_debug", 50);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, [this](const geometry_msgs::msg::Twist & m) {send(m);});
    timer_ = create_wall_timer(std::chrono::milliseconds(10), [this]() {poll();});
  }
  ~BaseDriver() override {close_port();}

private:
  void open_port() {
    fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "无法打开 %s", port_.c_str());
      return;
    }
    termios t{};
    tcgetattr(fd_, &t);
    cfmakeraw(&t);                 // 关闭一切字符转换
    cfsetispeed(&t, B115200);      // 固件固定 115200
    cfsetospeed(&t, B115200);
    t.c_cflag |= CLOCAL | CREAD;
    t.c_cflag &= ~(CSTOPB | CRTSCTS);
    tcsetattr(fd_, TCSANOW, &t);
    tcflush(fd_, TCIOFLUSH);
    parser_ = {};
    have_seq_ = false;
    last_rx_ = now();
    RCLCPP_INFO(get_logger(), "已打开 %s", port_.c_str());
  }

  void close_port() {
    if (fd_ >= 0) {::close(fd_); fd_ = -1;}
  }

  void send(const geometry_msgs::msg::Twist & m) {
    if (fd_ < 0) {return;}
    Proto_Cmd_t c{static_cast<float>(m.linear.x), static_cast<float>(m.angular.z)};
    uint8_t frame[PROTO_MAX_FRAME];
    size_t n = Proto_Pack(frame, PROTO_TYPE_CMD, tx_seq_++, &c, sizeof(c));
    size_t done = 0;
    for (int retry = 0; done < n && retry < 5; ++retry) {      // 处理部分写
      ssize_t w = ::write(fd_, frame + done, n - done);
      if (w > 0) {done += static_cast<size_t>(w);} else if (errno != EAGAIN && errno != EINTR) {
        close_port();
        return;
      }
    }
    if (done < n) {RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "指令帧未发完");}
  }

  void poll() {
    if (fd_ < 0) {open_port(); return;}
    uint8_t buf[256];
    ssize_t n = ::read(fd_, buf, sizeof(buf));
    if (n < 0 && errno != EAGAIN && errno != EINTR) {close_port(); return;}
    for (ssize_t i = 0; i < n; ++i) {
      Proto_Frame_t f;
      if (Proto_Parse(&parser_, buf[i], &f)) {handle(f);}
    }
    // 拔线时 read 可能一直返回 0, 因此用"1 秒无有效帧"判断断线
    if ((now() - last_rx_).seconds() > 1.0) {
      RCLCPP_WARN(get_logger(), "1 秒未收到数据, 重新打开串口");
      close_port();
    }
  }

  void handle(const Proto_Frame_t & f) {
    last_rx_ = now();
    if (have_seq_) {lost_ += static_cast<uint8_t>(f.seq - last_seq_ - 1);}
    last_seq_ = f.seq;
    have_seq_ = true;
    if (f.type == PROTO_TYPE_ODOM && f.len == sizeof(Proto_Odom_t)) {
      Proto_Odom_t o;
      std::memcpy(&o, f.payload, sizeof(o));
      const float v[5] = {o.vx, o.wz, o.x, o.y, o.yaw};
      publish(v);
      if (o.status & (PROTO_ST_HSE_FAILED | PROTO_ST_IWDG_RESET)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "下位机状态 0x%02x", o.status);
      }
      if (lost_ || o.rx_lost) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "累计丢帧: 上行 %u, 下行 %u, CRC 错误 %u", lost_, o.rx_lost, parser_.crc_errors);
      }
    } else if (f.type == PROTO_TYPE_DEBUG && f.len == sizeof(Proto_Debug_t)) {
      std_msgs::msg::Float32MultiArray m;
      m.data.resize(6);
      std::memcpy(m.data.data(), f.payload, sizeof(Proto_Debug_t));
      debug_pub_->publish(m);
    }
  }

  void publish(const float * v) {
    nav_msgs::msg::Odometry o;
    o.header.stamp = now();
    o.header.frame_id = "odom";
    o.child_frame_id = "base_footprint";
    o.pose.pose.position.x = v[2];
    o.pose.pose.position.y = v[3];
    o.pose.pose.orientation.z = std::sin(v[4] / 2.0);
    o.pose.pose.orientation.w = std::cos(v[4] / 2.0);
    o.twist.twist.linear.x = v[0];
    o.twist.twist.angular.z = v[1];
    // 经验值, 需按实车标定
    o.pose.covariance[0] = o.pose.covariance[7] = 0.02;
    o.pose.covariance[35] = 0.05;
    o.twist.covariance[0] = 0.01;
    o.twist.covariance[35] = 0.03;
    o.pose.covariance[14] = o.pose.covariance[21] = o.pose.covariance[28] = 1e6;
    o.twist.covariance[7] = o.twist.covariance[14] = o.twist.covariance[21] = o.twist.covariance[28] = 1e6;
    odom_pub_->publish(o);

    geometry_msgs::msg::TransformStamped t;
    t.header = o.header;
    t.child_frame_id = o.child_frame_id;
    t.transform.translation.x = v[2];
    t.transform.translation.y = v[3];
    t.transform.rotation = o.pose.pose.orientation;
    tf_->sendTransform(t);
  }

  int fd_ = -1;
  uint8_t tx_seq_ = 0, last_seq_ = 0;
  bool have_seq_ = false;
  unsigned lost_ = 0;
  rclcpp::Time last_rx_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr debug_pub_;
  std::string port_;
  Proto_Parser_t parser_{};
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BaseDriver>());
  rclcpp::shutdown();
  return 0;
}
