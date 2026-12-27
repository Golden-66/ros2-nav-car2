#include <chrono>
#include <cmath>
#include <cstdio>
#include <fcntl.h>
#include <string>
#include <termios.h>
#include <unistd.h>
#include <cerrno>
#include <cstring>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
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
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, [this](const geometry_msgs::msg::Twist & m) {send(m);});
    timer_ = create_wall_timer(std::chrono::milliseconds(10), [this]() {poll();});
    diag_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {publish_diagnostics();});
  }

  ~BaseDriver() override {
    /* 退出前主动发零速停车帧, 避免底盘依赖 500ms 超时滑行 */
    if (fd_ >= 0) {
      geometry_msgs::msg::Twist stop;
      send(stop);
    }
    close_port();
  }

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
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
      reconnect_cnt_++;
    }
  }

  void send(const geometry_msgs::msg::Twist & m) {
    if (fd_ < 0) {return;}
    Proto_Cmd_t c{static_cast<float>(m.linear.x), static_cast<float>(m.angular.z)};
    uint8_t frame[PROTO_MAX_FRAME];
    size_t n = Proto_Pack(frame, PROTO_TYPE_CMD, tx_seq_++, &c, sizeof(c));
    size_t done = 0;
    for (int retry = 0; done < n && retry < 5; ++retry) {      // 处理部分写
      ssize_t w = ::write(fd_, frame + done, n - done);
      if (w > 0) {
        done += static_cast<size_t>(w);
      } else if (errno != EAGAIN && errno != EINTR) {
        close_port();
        return;
      }
    }
    if (done < n) {RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "指令帧未发完");}
  }

  void poll() {
    if (fd_ < 0) {open_port(); return;}
    uint8_t buf[256];
    /* 循环读空当前缓冲区, 防止高频遥测下积压 */
    for (int iter = 0; iter < 4; ++iter) {
      ssize_t n = ::read(fd_, buf, sizeof(buf));
      if (n > 0) {
        for (ssize_t i = 0; i < n; ++i) {
          Proto_Frame_t f;
          if (Proto_Parse(&parser_, buf[i], &f)) {handle(f);}
        }
        if (static_cast<size_t>(n) < sizeof(buf)) {break;}
      } else if (n < 0 && errno != EAGAIN && errno != EINTR) {
        close_port();
        return;
      } else {
        break;
      }
    }
    // USB-TTL 拔线时 read 可能持续返回 0 (EOF), 统一以 1 秒无有效帧触发断线重连
    if ((now() - last_rx_).seconds() > 1.0) {
      RCLCPP_WARN(get_logger(), "1 秒未收到有效帧, 关闭并重连串口");
      close_port();
    }
  }

  void handle(const Proto_Frame_t & f) {
    last_rx_ = now();
    if (have_seq_) {
      uint8_t gap = static_cast<uint8_t>(f.seq - last_seq_ - 1);
      if (gap < 128) {lost_ += gap;}
    }
    last_seq_ = f.seq;
    have_seq_ = true;

    if (f.type == PROTO_TYPE_ODOM && f.len == sizeof(Proto_Odom_t)) {
      Proto_Odom_t o;
      std::memcpy(&o, f.payload, sizeof(o));
      mcu_status_ = o.status;
      mcu_rx_lost_ = o.rx_lost;
      const float v[5] = {o.vx, o.wz, o.x, o.y, o.yaw};
      publish(v);
      if (o.status & (PROTO_ST_HSE_FAILED | PROTO_ST_IWDG_RESET | PROTO_ST_STALL |
                      PROTO_ST_CAN_FAULT | PROTO_ST_OVERTEMP)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "下位机状态异常 0x%02x", o.status);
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
    } else if (f.type == PROTO_TYPE_METRICS && f.len == sizeof(Proto_Metrics_t)) {
      std::memcpy(&metrics_, f.payload, sizeof(metrics_));
      have_metrics_ = true;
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

  static diagnostic_msgs::msg::KeyValue kv(const std::string & k, const std::string & v) {
    diagnostic_msgs::msg::KeyValue item;
    item.key = k;
    item.value = v;
    return item;
  }

  void publish_diagnostics() {
    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = now();

    diagnostic_msgs::msg::DiagnosticStatus st;
    st.name = "car_base_serial_link";
    st.hardware_id = port_;

    if (fd_ < 0) {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      st.message = "Serial port disconnected";
    } else if (mcu_status_ & PROTO_ST_CAN_FAULT) {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      st.message = "CAN servo offline or Bus-Off latched";
    } else if (mcu_status_ & PROTO_ST_STALL) {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      st.message = "Motor current stall/overcurrent latched";
    } else if (mcu_status_ & PROTO_ST_OVERTEMP) {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      st.message = "Motor over-temperature latched";
    } else if (mcu_status_ & (PROTO_ST_HSE_FAILED | PROTO_ST_IWDG_RESET | PROTO_ST_UART_ERR)) {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      st.message = "MCU warning flags active";
    } else if (parser_.crc_errors > 0 || lost_ > 0 || mcu_rx_lost_ > 0 ||
               (have_metrics_ && (metrics_.can_errors > 0 || metrics_.can_bus_off_cnt > 0))) {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      st.message = "Serial or CAN bus errors observed";
    } else {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      st.message = "OK";
    }

    char hex_buf[16];
    std::snprintf(hex_buf, sizeof(hex_buf), "0x%02x", mcu_status_);
    st.values.push_back(kv("connected", fd_ >= 0 ? "true" : "false"));
    st.values.push_back(kv("reconnect_count", std::to_string(reconnect_cnt_)));
    st.values.push_back(kv("rx_lost_up", std::to_string(lost_)));
    st.values.push_back(kv("rx_lost_down", std::to_string(mcu_rx_lost_)));
    st.values.push_back(kv("crc_errors", std::to_string(parser_.crc_errors)));
    st.values.push_back(kv("mcu_status", hex_buf));
    st.values.push_back(kv("stall_latched", (mcu_status_ & PROTO_ST_STALL) ? "true" : "false"));
    st.values.push_back(kv("can_fault_latched", (mcu_status_ & PROTO_ST_CAN_FAULT) ? "true" : "false"));
    st.values.push_back(kv("overtemp_latched", (mcu_status_ & PROTO_ST_OVERTEMP) ? "true" : "false"));
    st.values.push_back(kv("iwdg_reset", (mcu_status_ & PROTO_ST_IWDG_RESET) ? "true" : "false"));
    st.values.push_back(kv("hse_failed", (mcu_status_ & PROTO_ST_HSE_FAILED) ? "true" : "false"));
    st.values.push_back(kv("rtos_mode", (mcu_status_ & PROTO_ST_RTOS) ? "true" : "false"));

    if (have_metrics_) {
      st.values.push_back(kv("dwt_samples", std::to_string(metrics_.samples)));
      st.values.push_back(kv("dwt_period_max_err_us", std::to_string(metrics_.period_max_err_us)));
      st.values.push_back(kv("dwt_wcet_us", std::to_string(metrics_.wcet_us)));
      st.values.push_back(kv("uart_hw_errors", std::to_string(metrics_.uart_errors)));
      st.values.push_back(kv("can_errors", std::to_string(metrics_.can_errors)));
      st.values.push_back(kv("can_bus_off_cnt", std::to_string(metrics_.can_bus_off_cnt)));
      st.values.push_back(kv("motor_temp_max_c", std::to_string(metrics_.motor_temp_max_c)));
      st.values.push_back(kv("stack_min_ctrl_words", std::to_string(metrics_.stack_min_ctrl)));
      st.values.push_back(kv("stack_min_comm_words", std::to_string(metrics_.stack_min_comm)));
      st.values.push_back(kv("stack_min_mon_words", std::to_string(metrics_.stack_min_mon)));
    }

    arr.status.push_back(st);
    diag_pub_->publish(arr);
  }

  int fd_ = -1;
  uint8_t tx_seq_ = 0, last_seq_ = 0;
  bool have_seq_ = false;
  bool have_metrics_ = false;
  unsigned lost_ = 0;
  unsigned reconnect_cnt_ = 0;
  uint16_t mcu_status_ = 0;
  uint16_t mcu_rx_lost_ = 0;
  Proto_Metrics_t metrics_{};
  rclcpp::Time last_rx_;
  std::string port_;
  Proto_Parser_t parser_{};
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr debug_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr diag_timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BaseDriver>());
  rclcpp::shutdown();
  return 0;
}
