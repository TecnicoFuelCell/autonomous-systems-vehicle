#include "imu_pub/imu_usb_node.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <functional>
#include <map>
#include <stdexcept>
#include <string>

#include <rclcpp_components/register_node_macro.hpp>

using namespace std::chrono_literals;

namespace imu_pub {

namespace {
std::string trim(const std::string& str) {
    std::string s = str;
    s.erase(s.begin(), std::find_if_not(s.begin(), s.end(),
        [](unsigned char ch) { return std::isspace(ch); }));
    s.erase(std::find_if_not(s.rbegin(), s.rend(),
        [](unsigned char ch) { return std::isspace(ch); }).base(), s.end());
    return s;
}

// Sets this node's logger level from its log_level parameter (debug, info,
// warn, error, fatal). Overrides --ros-args --log-level for this node.
void apply_log_level(rclcpp::Node & node)
{
    std::string level = node.declare_parameter<std::string>("log_level", "info");
    std::transform(level.begin(), level.end(), level.begin(),
        [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });

    static const std::map<std::string, rclcpp::Logger::Level> levels = {
        {"debug", rclcpp::Logger::Level::Debug},
        {"info", rclcpp::Logger::Level::Info},
        {"warn", rclcpp::Logger::Level::Warn},
        {"error", rclcpp::Logger::Level::Error},
        {"fatal", rclcpp::Logger::Level::Fatal},
    };
    auto it = levels.find(level);
    if (it == levels.end()) {
        RCLCPP_WARN(node.get_logger(),
            "Unknown log_level '%s' (valid: debug, info, warn, error, fatal); using info", level.c_str());
        node.get_logger().set_level(rclcpp::Logger::Level::Info);
        return;
    }
    node.get_logger().set_level(it->second);
}
} // namespace

ImuUsbNode::ImuUsbNode(const rclcpp::NodeOptions & options)
: Node("imu_usb_node", options)
{
    apply_log_level(*this);

    // can: IMU data comes from CANToPC via uart_reader, so this node stays idle.
    std::string imu_source = this->declare_parameter<std::string>("imu_source", "can");
    if (imu_source != "usb") {
        if (imu_source != "can") {
            RCLCPP_WARN(this->get_logger(),
                "Unknown imu_source '%s' (valid: can, usb); using can", imu_source.c_str());
        }
        RCLCPP_INFO(this->get_logger(), "imu_source is 'can'; IMU USB reader idle.");
        return;
    }

    // No /dev/ttyACM* default: guessing could open the CANToPC port and steal bytes from uart_reader.
    std::string device_path = this->declare_parameter<std::string>("imu_device_path", "");

    // Throw instead of calling rclcpp::shutdown(): this node shares a process
    // with the decoders, and shutdown would stop all of them.
    usb_fd_ = device_path.empty() ? -1 : open(device_path.c_str(), O_RDONLY | O_NOCTTY | O_NDELAY);
    if (usb_fd_ < 0) {
        RCLCPP_ERROR(this->get_logger(), "Failed to open IMU USB device '%s' (check imu_device_path)", device_path.c_str());
        throw std::runtime_error("Failed to open IMU USB device.");
    }
    RCLCPP_INFO(this->get_logger(), "IMU USB device opened read-only: %s", device_path.c_str());

    acc_pub_ = this->create_publisher<std_msgs::msg::String>(
        this->declare_parameter<std::string>("serial_acc_topic", "/vehicle_internal/serial/acc"), 10);
    gyro_pub_ = this->create_publisher<std_msgs::msg::String>(
        this->declare_parameter<std::string>("serial_gyro_topic", "/vehicle_internal/serial/gyro"), 10);
    mag_pub_ = this->create_publisher<std_msgs::msg::String>(
        this->declare_parameter<std::string>("serial_mag_topic", "/vehicle_internal/serial/mag"), 10);

    read_timer_ = this->create_wall_timer(5ms, std::bind(&ImuUsbNode::read_usb, this));
}

ImuUsbNode::~ImuUsbNode() {
    if (usb_fd_ >= 0) close(usb_fd_);
}

void ImuUsbNode::read_usb() {
    if (usb_fd_ < 0) return;

    char buf[256];
    ssize_t n;
    while ((n = read(usb_fd_, buf, sizeof(buf))) > 0) {
        line_buffer_.append(buf, buf + n);
        size_t pos;
        while ((pos = line_buffer_.find('\n')) != std::string::npos) {
            std::string line = line_buffer_.substr(0, pos);
            line_buffer_.erase(0, pos + 1);
            handle_line(line);
        }
    }
}

// The IMU board also prints CAN debug lines; only ACC/GYRO/MAG are forwarded.
void ImuUsbNode::handle_line(const std::string& line) {
    std::string trimmed = trim(line);
    if (trimmed.empty()) return;

    std_msgs::msg::String msg;
    if (trimmed.find("ACC:") == 0) {
        msg.data = trimmed.substr(4);
        acc_pub_->publish(msg);
    } else if (trimmed.find("GYRO:") == 0) {
        msg.data = trimmed.substr(5);
        gyro_pub_->publish(msg);
    } else if (trimmed.find("MAG:") == 0) {
        msg.data = trimmed.substr(4);
        mag_pub_->publish(msg);
    } else {
        RCLCPP_DEBUG(this->get_logger(), "Unknown USB line dropped: %s", trimmed.c_str());
    }
}

} // namespace imu_pub

RCLCPP_COMPONENTS_REGISTER_NODE(imu_pub::ImuUsbNode)
