// Read-only Jetson observer. Each datagram is one complete JointState in canonical order.
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

struct Packet {
    int64_t stamp_ns;
    std::array<double,16> position;
};
static_assert(sizeof(Packet)==136);

int main(int argc, char **argv) {
    if (argc != 2) return 2;
    const int fd = std::stoi(argv[1]);
    std::array<std::string,16> names;
    for (int i=0;i<16;++i) {
        const std::string prefix = i<8 ? "openarm_left_" : "openarm_right_";
        names[i] = prefix + (i%8==7 ? "finger_joint1" : "joint"+std::to_string(i%8+1));
    }
    rclcpp::init(0,nullptr);
    auto opts = rclcpp::NodeOptions().start_parameter_services(false).start_parameter_event_publisher(false).enable_rosout(false);
    auto node = std::make_shared<rclcpp::Node>("act_readonly_joint_sampler",opts);
    auto sub = node->create_subscription<sensor_msgs::msg::JointState>("/follower/joint_states",
        rclcpp::SensorDataQoS().keep_last(1), [&](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
            if (msg->name.size()!=16 || msg->position.size()!=16) return;
            Packet packet{};
            packet.stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
            if (packet.stamp_ns<=0) return;
            for (size_t i=0;i<names.size();++i) {
                auto it=std::find(msg->name.begin(),msg->name.end(),names[i]);
                if (it==msg->name.end()) return;
                double value=msg->position[it-msg->name.begin()];
                if (!std::isfinite(value)) return;
                packet.position[i]=value;
            }
            send(fd,&packet,sizeof(packet),MSG_DONTWAIT|MSG_NOSIGNAL);
        });
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
