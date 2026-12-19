// Test-only Gazebo Harmonic -> D455 ROS topics. Ground truth is only logged to disk.
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <stdexcept>
#include <string>

#include <gz/msgs/contacts.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;

static double elapsed() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

static double stamp(const gz::msgs::Header &h) {
  return h.stamp().sec() + h.stamp().nsec() * 1e-9;
}

class Bridge : public rclcpp::Node {
  rclcpp::Publisher<Image>::SharedPtr depth;
  rclcpp::Publisher<Info>::SharedPtr info;
  std::ofstream truth{"truth.csv"}, contacts{"contacts.csv"}, frames{"frames.csv"};
  std::mutex lock;
  gz::transport::Node gz_node;

 public:
  Bridge() : Node("frontarc_gazebo_depth") {
    truth << std::fixed << std::setprecision(6) << "time,sim,x,y,z\n";
    contacts << std::fixed << std::setprecision(6) << "time,sim,surface,count\n";
    frames << std::fixed << std::setprecision(6) << "time,sim,centre_mm\n";
    const auto qos = rclcpp::SensorDataQoS().keep_last(1);
    depth = create_publisher<Image>("/camera/camera/depth/image_rect_raw", qos);
    info = create_publisher<Info>("/camera/camera/depth/camera_info", qos);
    const auto contact_topic = [](const std::string &model) {
      return "/world/default/model/" + model + "/link/link/sensor/contacts/contact";
    };
    if (!truth || !contacts || !frames ||
        !gz_node.Subscribe("/sitl/d455", &Bridge::image, this) ||
        !gz_node.Subscribe("/world/default/pose/info", &Bridge::poses, this) ||
        !gz_node.Subscribe(contact_topic("ground_plane"), &Bridge::ground, this))
      throw std::runtime_error("Gazebo subscriptions or evidence files unavailable");
    for (const auto *model : {"pillar", "front", "rear", "left", "right", "ceiling"}) {
      if (!gz_node.Subscribe(contact_topic(model), &Bridge::obstacle, this))
        throw std::runtime_error("Gazebo contact subscription failed");
    }
  }

  void image(const gz::msgs::Image &src) {
    constexpr unsigned w = 848, h = 480;
    if (src.width() != w || src.height() != h ||
        src.pixel_format_type() != gz::msgs::R_FLOAT32 || src.data().size() != w*h*4)
      throw std::runtime_error("Unexpected Gazebo depth format");
    Image dst;
    dst.header.frame_id = "camera_depth_optical_frame";
    // Hardware nodes use system time. Never publish simulated time onto /clock.
    dst.header.stamp = now();
    dst.width = w;
    dst.height = h;
    dst.encoding = "16UC1";
    dst.step = w * 2;
    dst.data.resize(w*h*2);
    for (unsigned i = 0; i < w*h; ++i) {
      float m;
      std::memcpy(&m, src.data().data() + i*4, 4);
      const unsigned mm = m >= 0.35f && m <= 10.f ? unsigned(m*1000.f + 0.5f) : 0;
      dst.data[2*i] = mm & 255;
      dst.data[2*i+1] = mm >> 8;
      if (i == (h/2)*w + w/2)
        frames << elapsed() << ',' << stamp(src.header()) << ',' << mm << std::endl;
    }
    Info intrinsics;
    intrinsics.header = dst.header;
    intrinsics.width = w;
    intrinsics.height = h;
    intrinsics.distortion_model = "plumb_bob";
    intrinsics.d.resize(5);
    const double f = w / (2 * std::tan(87 * M_PI / 360.0));
    const double cx = (w - 1) / 2.0, cy = (h - 1) / 2.0;
    intrinsics.k = {f,0,cx, 0,f,cy, 0,0,1};
    intrinsics.r = {1,0,0, 0,1,0, 0,0,1};
    intrinsics.p = {f,0,cx,0, 0,f,cy,0, 0,0,1,0};
    info->publish(intrinsics);
    depth->publish(dst);
  }

  void poses(const gz::msgs::Pose_V &msg) {
    for (const auto &pose : msg.pose()) {
      if (pose.name() != "frontarc") continue;
      const auto &p = pose.position();
      truth << elapsed() << ',' << stamp(msg.header()) << ','
            << p.x() << ',' << p.y() << ',' << p.z() << std::endl;
    }
  }

  void record(const gz::msgs::Contacts &msg, const char *surface) {
    if (!msg.contact_size()) return;
    std::lock_guard<std::mutex> guard(lock);
    contacts << elapsed() << ',' << stamp(msg.header()) << ','
             << surface << ',' << msg.contact_size() << std::endl;
  }

  void ground(const gz::msgs::Contacts &msg) { record(msg, "ground"); }
  void obstacle(const gz::msgs::Contacts &msg) { record(msg, "obstacle"); }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Bridge>());
  rclcpp::shutdown();
}
