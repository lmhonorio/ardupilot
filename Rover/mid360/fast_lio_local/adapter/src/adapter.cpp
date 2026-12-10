#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <cmath>
#include <cstring>
#include <map>
#include <stdexcept>

class Adapter : public rclcpp::Node {
  rclcpp::Publisher<livox_ros_driver2::msg::CustomMsg>::SharedPtr pub;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub;
  int scans_to_skip = 0;
  template<class T> static T get(const uint8_t* ptr) {T v; std::memcpy(&v,ptr,sizeof(v));return v;}
 public:
  Adapter():Node("mid360_lio_timing") {
    const auto stride = declare_parameter<int>("scan_stride", 1);
    if (stride < 1) throw std::invalid_argument("scan_stride must be positive");
    const auto qos = rclcpp::QoS(stride == 1 ? 40 : 2).reliable();
    pub=create_publisher<livox_ros_driver2::msg::CustomMsg>("/lio_test/livox",qos);
    sub=create_subscription<sensor_msgs::msg::PointCloud2>("/lio_test/points",qos,
      [this, stride](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {
        if (scans_to_skip > 0) {
          --scans_to_skip;
          return;
        }
        scans_to_skip = stride - 1;
        convert(*m);
      });
  }
  void convert(const sensor_msgs::msg::PointCloud2& m) {
    if(m.is_bigendian || m.point_step<26 || m.row_step<uint64_t(m.width)*m.point_step || m.data.size()!=uint64_t(m.height)*m.row_step)
      throw std::runtime_error("Invalid native Livox cloud layout");
    std::map<std::string,sensor_msgs::msg::PointField> f;
    for(const auto& field:m.fields)f[field.name]=field;
    for(const auto& name:{"x","y","z","intensity","tag","line","timestamp"}){
      const auto it=f.find(name); if(it==f.end() || it->second.count!=1)throw std::runtime_error("Missing Livox field");
      bool byte=std::string(name)=="tag" || std::string(name)=="line";
      bool stamp=std::string(name)=="timestamp";
      if(it->second.datatype!=(byte?2:stamp?8:7) || it->second.offset+(byte?1:stamp?8:4)>m.point_step)
        throw std::runtime_error("Unexpected Livox field format");
    }
    livox_ros_driver2::msg::CustomMsg out;
    out.header=m.header;out.timebase=uint64_t(m.header.stamp.sec)*1000000000ULL+m.header.stamp.nanosec;
    out.lidar_id=0;out.points.reserve(uint64_t(m.width)*m.height);
    const auto x=f.at("x").offset, y=f.at("y").offset, z=f.at("z").offset;
    const auto intensity_offset=f.at("intensity").offset, timestamp=f.at("timestamp").offset;
    const auto tag=f.at("tag").offset, line=f.at("line").offset;
    for(uint32_t row=0;row<m.height;++row)for(uint32_t col=0;col<m.width;++col){
      auto p=m.data.data()+row*m.row_step+col*m.point_step;
      // Driver PointCloud2 exports absolute nanoseconds as FLOAT64.
      // CustomMsg requires offset nanoseconds from this cloud's timebase.
      double absolute_ns=get<double>(p+timestamp);
      double t=absolute_ns-static_cast<double>(out.timebase);
      if(t<0 && t>=-512.0)t=0; // FLOAT64 rounding at epoch-scale nanoseconds
      if (!std::isfinite(t) || t < 0 || t > 500000000.0) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "Dropping MID360 scan: point time offset %.0f ns outside valid window", t);
        return;  // Only complete scans reach FAST-LIO.
      }
      livox_ros_driver2::msg::CustomPoint q;
      q.offset_time=static_cast<uint32_t>(std::llround(t));
      q.x=get<float>(p+x);q.y=get<float>(p+y);q.z=get<float>(p+z);
      const float intensity=get<float>(p+intensity_offset);
      if(!std::isfinite(q.x)||!std::isfinite(q.y)||!std::isfinite(q.z)||!std::isfinite(intensity))continue;
      q.reflectivity=static_cast<uint8_t>(std::max(0.f,std::min(255.f,intensity)));
      q.tag=*(p+tag);q.line=*(p+line);
      if(q.line>=4)throw std::runtime_error("MID360 line out of range");
      out.points.push_back(q);
    }
    out.point_num=out.points.size();pub->publish(out);
  }
};
int main(int argc,char** argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<Adapter>());}catch(const std::exception& e){fprintf(stderr,"timing_adapter: %s\n",e.what());return 1;}rclcpp::shutdown();}
