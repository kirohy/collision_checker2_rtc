#pragma once

#include <cnoid/Body>
#include <memory>
#include <vector>

namespace Vclip { class Polyhedron; }

class CollisionChecker {
 public:
  struct Pair {
    cnoid::LinkPtr link1, link2;
    std::shared_ptr<Vclip::Polyhedron> mesh1, mesh2;
    double distance = 0;
    cnoid::Vector3 direction21 = cnoid::Vector3::UnitX();
    cnoid::Vector3 localp1 = cnoid::Vector3::Zero();
    cnoid::Vector3 localp2 = cnoid::Vector3::Zero();
  };

  explicit CollisionChecker(const std::string& config);
  const std::vector<Pair>& compute(const std::vector<double>& q, const cnoid::Vector3& pos,
                                   const cnoid::Vector3& rpy);
  const cnoid::Body& body() const { return *robot_; }

 private:
  cnoid::BodyPtr robot_;
  std::vector<Pair> pairs_;
};
