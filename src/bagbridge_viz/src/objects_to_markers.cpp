// Republishes tracked objects (object_msgs/Objects) and AR tags (ar_track_alvar_msgs/AlvarMarkers)
// as visualization_msgs/MarkerArray, so RViz and Foxglove can display them.

#include <ar_track_alvar_msgs/msg/alvar_markers.hpp>
#include <deque>
#include <format>
#include <functional>
#include <map>
#include <object_msgs/msg/objects.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace bagbridge_viz {

using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

namespace {

std::string label_name(int label) {
  using O = object_msgs::msg::Object;
  switch (label) {
    case O::HUMAN: return "human";
    case O::BIN: return "bin";
    case O::CHAIR: return "chair";
    case O::TABLE: return "table";
    case O::TELEVISION: return "tv";
    default: return "label " + std::to_string(label);
  }
}

std_msgs::msg::ColorRGBA color_for(const std::string& id, float alpha = 0.9F) {
  // Golden-angle hue spacing gives distinct colours for consecutive ids.
  const auto h = static_cast<float>(std::hash<std::string>{}(id) % 360) / 360.0F;
  const auto f = [&](float n) {
    const float k = std::fmod(n + h * 6.0F, 6.0F);
    return 1.0F - 0.75F * std::max(0.0F, std::min({k, 4.0F - k, 1.0F}));
  };
  std_msgs::msg::ColorRGBA c;
  c.r = f(5.0F);
  c.g = f(3.0F);
  c.b = f(1.0F);
  c.a = alpha;
  return c;
}

}  // namespace

class ObjectsToMarkers : public rclcpp::Node {
public:
  explicit ObjectsToMarkers(const rclcpp::NodeOptions& options) : rclcpp::Node("objects_to_markers", options) {
    const auto objects = declare_parameter<std::vector<std::string>>(
        "object_topics", std::vector<std::string>{"/object_tracker/objects"});
    const auto alvar = declare_parameter<std::vector<std::string>>("alvar_topics", std::vector<std::string>{});
    trail_length_ = static_cast<std::size_t>(declare_parameter<int>("trail_length", 60));
    lifetime_ = rclcpp::Duration::from_seconds(declare_parameter<double>("marker_lifetime", 1.0));

    // Mirror the publishers' reliability so we also work with bag playback defaults.
    const auto qos = rclcpp::QoS(10).reliable();
    for (const auto& topic : objects) {
      if (topic.empty()) continue;
      auto pub = create_publisher<MarkerArray>(topic + "/viz", qos);
      subs_.push_back(create_subscription<object_msgs::msg::Objects>(
          topic, qos, [this, topic, pub](const object_msgs::msg::Objects& m) { pub->publish(convert(topic, m)); }));
    }
    for (const auto& topic : alvar) {
      if (topic.empty()) continue;
      auto pub = create_publisher<MarkerArray>(topic + "/viz", qos);
      subs_.push_back(create_subscription<ar_track_alvar_msgs::msg::AlvarMarkers>(
          topic, qos, [this, pub](const ar_track_alvar_msgs::msg::AlvarMarkers& m) { pub->publish(convert(m)); }));
    }
    RCLCPP_INFO(get_logger(), "visualising %zu object and %zu AR tag topic(s) on <topic>/viz", objects.size(), alvar.size());
  }

private:
  MarkerArray convert(const std::string& topic, const object_msgs::msg::Objects& msg) {
    MarkerArray out;
    auto& trails = trails_[topic];
    for (const auto& o : msg.objects) {
      if (o.poses.empty()) continue;
      Marker base;
      base.header = o.header.frame_id.empty() ? msg.header : o.header;
      base.lifetime = lifetime_;
      base.pose.orientation.w = 1.0;
      const int id = static_cast<int>(std::hash<std::string>{}(o.id) & 0x7fffffff);
      const auto& p = o.poses.front().pose.position;
      const bool human = o.label == object_msgs::msg::Object::HUMAN;

      Marker body = base;
      body.ns = "body";
      body.id = id;
      body.type = human ? Marker::CYLINDER : Marker::CUBE;
      body.pose.position = p;
      body.pose.position.z = human ? 0.85 : 0.3;
      body.scale.x = body.scale.y = human ? 0.45 : 0.6;
      body.scale.z = human ? 1.7 : 0.6;
      body.color = color_for(o.id);
      out.markers.push_back(body);

      Marker text = base;
      text.ns = "label";
      text.id = id;
      text.type = Marker::TEXT_VIEW_FACING;
      text.pose.position = p;
      text.pose.position.z = 2.0;
      text.scale.z = 0.25;
      text.color.r = text.color.g = text.color.b = text.color.a = 1.0F;
      text.text = std::format("#{} {} {:.0f}%", o.id, label_name(o.label), o.confidence * 100.0F);
      out.markers.push_back(text);

      if (!o.twists.empty()) {
        Marker arrow = base;
        arrow.ns = "velocity";
        arrow.id = id;
        arrow.type = Marker::ARROW;
        arrow.scale.x = 0.06;
        arrow.scale.y = 0.12;
        arrow.color = body.color;
        const auto& v = o.twists.front().twist.linear;
        geometry_msgs::msg::Point tip = p;
        tip.x += v.x;
        tip.y += v.y;
        tip.z += v.z;
        arrow.points = {p, tip};
        out.markers.push_back(arrow);
      }

      auto& trail = trails[o.id];
      trail.push_back(p);
      while (trail.size() > trail_length_) trail.pop_front();
      Marker line = base;
      line.ns = "trail";
      line.id = id;
      line.type = Marker::LINE_STRIP;
      line.scale.x = 0.04;
      line.color = color_for(o.id, 0.6F);
      line.points.assign(trail.begin(), trail.end());
      if (line.points.size() >= 2) out.markers.push_back(line);
    }
    return out;
  }

  MarkerArray convert(const ar_track_alvar_msgs::msg::AlvarMarkers& msg) const {
    MarkerArray out;
    for (const auto& tag : msg.markers) {
      Marker m;
      m.header = tag.pose.header.frame_id.empty() ? tag.header : tag.pose.header;
      m.ns = "tag";
      m.id = static_cast<int>(tag.id);
      m.type = Marker::CUBE;
      m.pose = tag.pose.pose;
      m.scale.x = m.scale.y = 0.15;
      m.scale.z = 0.01;
      m.color.r = 1.0F;
      m.color.g = 0.85F;
      m.color.a = 1.0F;
      m.lifetime = lifetime_;
      out.markers.push_back(m);
      Marker t = m;
      t.ns = "tag_id";
      t.type = Marker::TEXT_VIEW_FACING;
      t.scale.z = 0.12;
      t.pose.position.z += 0.15;
      t.color.b = 1.0F;
      t.text = std::to_string(tag.id);
      out.markers.push_back(t);
    }
    return out;
  }

  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  std::map<std::string, std::map<std::string, std::deque<geometry_msgs::msg::Point>>> trails_;
  std::size_t trail_length_ = 60;
  rclcpp::Duration lifetime_{1, 0};
};

}  // namespace bagbridge_viz

RCLCPP_COMPONENTS_REGISTER_NODE(bagbridge_viz::ObjectsToMarkers)
