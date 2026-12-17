#ifndef IMU_PUB_IMU_USB_NODE_HPP_
#define IMU_PUB_IMU_USB_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <string>

namespace imu_pub {

// Backup path for when CAN fails: reads ACC/GYRO/MAG lines straight from the IMU ESP32
// over USB and republishes them on the same topics uart_reader uses.
class ImuUsbNode : public rclcpp::Node
{
public:
    explicit ImuUsbNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
    ~ImuUsbNode();

private:
    void read_usb();
    void handle_line(const std::string& line);

    int usb_fd_{-1};

    std::string line_buffer_;

    rclcpp::TimerBase::SharedPtr read_timer_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr acc_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr gyro_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mag_pub_;
};

} // namespace imu_pub

#endif // IMU_PUB_IMU_USB_NODE_HPP_
