#include "CollisionChecker.h"
#include <collision_checker_msgs/CollisionArray.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <cmath>

namespace {
template<class T>
void assign(T& dst, const cnoid::Vector3& src) {
  dst.x = src.x();
  dst.y = src.y();
  dst.z = src.z();
}

class Node {
 public:
  Node(ros::NodeHandle& nh, const std::string& config)
      : checker_(config), q_(checker_.body().numJoints()) {
    qSub_ = nh.subscribe("collision_joint_states", 1, &Node::joints, this);
    posSub_ = nh.subscribe("collision_base_pos", 1, &Node::position, this);
    rpySub_ = nh.subscribe("collision_base_rpy", 1, &Node::orientation, this);
    pub_ = nh.advertise<collision_checker_msgs::CollisionArray>("self_collision", 1);
  }

  void update() {
    const auto& pairs = checker_.compute(q_, pos_, rpy_);
    msg_.collisions.resize(pairs.size());
    for (size_t i = 0; i < pairs.size(); ++i) {
      const auto& pair = pairs[i];
      auto& out = msg_.collisions[i];
      out.point1.header.frame_id = pair.link1->name();
      out.point2.header.frame_id = pair.link2->name();
      out.direction21.header.frame_id = "odom";
      assign(out.point1.point, pair.localp1);
      assign(out.point2.point, pair.localp2);
      assign(out.direction21.vector, pair.direction21);
      out.distance = pair.distance;
    }
    pub_.publish(msg_);
  }

 private:
  void joints(const sensor_msgs::JointState::ConstPtr& m) {
    if (m->position.size() != q_.size() || (!m->name.empty() && m->name.size() != q_.size())) return;
    std::vector<double> next(q_.size(), NAN);
    for (size_t i = 0; i < q_.size(); ++i) {
      auto* joint = m->name.empty() ? checker_.body().joint(i) : checker_.body().link(m->name[i]);
      if (!joint || joint->jointId() < 0 || !std::isfinite(m->position[i])) return;
      auto& dest = next.at(joint->jointId());
      if (std::isfinite(dest)) return;
      dest = m->position[i];
    }
    q_.swap(next);
    msg_.header.stamp = m->header.stamp;
  }
  void position(const geometry_msgs::PointStamped::ConstPtr& m) {
    const cnoid::Vector3 v(m->point.x, m->point.y, m->point.z);
    if (v.allFinite()) pos_ = v;
  }
  void orientation(const geometry_msgs::Vector3Stamped::ConstPtr& m) {
    const cnoid::Vector3 v(m->vector.x, m->vector.y, m->vector.z);
    if (v.allFinite()) rpy_ = v;
  }

  CollisionChecker checker_;
  std::vector<double> q_;
  cnoid::Vector3 pos_ = cnoid::Vector3::Zero();
  cnoid::Vector3 rpy_ = cnoid::Vector3::Zero();
  ros::Subscriber qSub_, posSub_, rpySub_;
  ros::Publisher pub_;
  collision_checker_msgs::CollisionArray msg_;
};
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "CollisionChecker");
  ros::NodeHandle nh;
  std::string config;
  if (!ros::param::get("~config_file", config)) {
    ROS_FATAL("~config_file is required");
    return 1;
  }
  try {
    Node node(nh, config);
    ros::WallRate rate(50);
    while (ros::ok()) {
      ros::spinOnce();
      node.update();
      rate.sleep();
    }
  } catch (const std::exception& e) {
    ROS_FATAL_STREAM(e.what());
    return 1;
  }
  return 0;
}
