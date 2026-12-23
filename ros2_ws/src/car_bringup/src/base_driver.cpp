#include <chrono>
#include <cmath>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cerrno>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include "protocol.h"

class BaseDriver : public rclcpp::Node {
public:
  BaseDriver() : Node("base_driver") {
    port_ = declare_parameter<std::string>("port", "/dev/car_stm32");
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 50);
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
    RCLCPP_INFO(get_logger(), "已打开 %s", port_.c_str());
  }

  void close_port() {
    if (fd_ >= 0) {::close(fd_); fd_ = -1;}
  }

  void send(const geometry_msgs::msg::Twist & m) {
    if (fd_ < 0) {return;}
    float v[2] = {static_cast<float>(m.linear.x), static_cast<float>(m.angular.z)};
    uint8_t frame[PROTO_MAX_FRAME];
    size_t n = Proto_Pack(frame, PROTO_TYPE_CMD, v);
    if (::write(fd_, frame, n) != static_cast<ssize_t>(n)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "串口写入失败");
    }
  }

  void poll() {
    if (fd_ < 0) {open_port(); return;}
    uint8_t buf[256];
    ssize_t n = ::read(fd_, buf, sizeof(buf));
    if (n < 0 && errno != EAGAIN && errno != EINTR) {close_port(); return;}
    for (ssize_t i = 0; i < n; ++i) {
      float v[5];
      if (Proto_Parse(&parser_, buf[i], v) == PROTO_TYPE_ODOM) {publish(v);}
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
