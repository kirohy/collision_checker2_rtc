#pragma once
#include <control_types/types.hpp>
#include <string>
namespace collision_checker_msgs
{
  struct CollisionIdl
  {
    std::string link1;
    control::Point3D point1;
    std::string link2;
    control::Point3D point2;
    control::Vector3D direction21;
    double distance;
  };
  struct TimedCollisionSeq
  {
    control::Time tm;
    control::Sequence<CollisionIdl> data;
  };
};
