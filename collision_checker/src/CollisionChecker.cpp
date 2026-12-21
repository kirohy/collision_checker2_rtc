#include "CollisionChecker.h"
#include <choreonoid_qhull/choreonoid_qhull.h>
#include <choreonoid_vclip/choreonoid_vclip.h>
#include <cnoid/BodyLoader>
#include <cnoid/EigenUtil>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

CollisionChecker::CollisionChecker(const std::string& config) {
  std::ifstream input(config);
  if (!input) throw std::runtime_error("cannot open " + config);
  std::string model, pairs, line;
  while (std::getline(input, line)) {
    std::istringstream row(line);
    std::string key;
    row >> key;
    if (key == "model:") row >> model;
    if (key == "collision_pair:") std::getline(row, pairs);
  }
  if (model.find("file://") == 0) model.erase(0, 7);
  cnoid::BodyLoader loader;
  robot_ = loader.load(model);
  if (!robot_) throw std::runtime_error("cannot load " + model);
  choreonoid_qhull::convertAllCollisionToConvexHull(robot_);
  std::unordered_map<cnoid::Link*, std::shared_ptr<Vclip::Polyhedron>> meshes;
  for (int i = 0; i < robot_->numLinks(); ++i) {
    auto* link = robot_->link(i);
    meshes[link] = choreonoid_vclip::convertToVClipModel(link->collisionShape());
  }
  std::istringstream names(pairs);
  std::string name;
  while (names >> name) {
    auto colon = name.find(':');
    auto* a = robot_->link(name.substr(0, colon));
    auto* b = robot_->link(name.substr(colon + 1));
    if (!a || !b) {
      std::cerr << "Could not find robot link for " << name << std::endl;
      continue;
    }
    pairs_.push_back({a, b, meshes.at(a), meshes.at(b)});
  }
}

const std::vector<CollisionChecker::Pair>& CollisionChecker::compute(
    const std::vector<double>& q, const cnoid::Vector3& pos, const cnoid::Vector3& rpy) {
  for (int i = 0; i < robot_->numJoints(); ++i) robot_->joint(i)->q() = q.at(i);
  robot_->rootLink()->p() = pos;
  robot_->rootLink()->R() = cnoid::rotFromRpy(rpy.x(), rpy.y(), rpy.z());
  robot_->calcForwardKinematics();
  for (auto& pair : pairs_) {
    cnoid::Vector3 p1, p2;
    auto& a = *pair.link1;
    auto& b = *pair.link2;
    if (!choreonoid_vclip::computeDistance(pair.mesh1, a.p(), a.R(), pair.mesh2, b.p(), b.R(),
                                           pair.distance, p1, p2))
      std::cerr << "distance calculation failed for " << a.name() << ":" << b.name() << std::endl;
    // 干渉時は旧版と同じく距離だけ更新し、直前の近傍点と方向を保持する。
    if (pair.distance > 1e-6) {
      pair.direction21 = (a.T() * p1 - b.T() * p2).normalized();
      pair.localp1 = p1;
      pair.localp2 = p2;
    }
  }
  return pairs_;
}
