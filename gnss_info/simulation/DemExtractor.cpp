// Author: Martin Pecka ( martin.pecka@cvut.cz )
// License: BSD

#include "DemExtractor.h"

// HACK: we need to access ODERayShape's private member geomID
#include <gazebo/physics/ode/ode_inc.h>
#include <gazebo/physics/ode/ODETypes.hh>
#define private public
#include <gazebo/physics/ode/ODERayShape.hh>
#undef private

#include <gazebo/physics/World.hh>
#include <gazebo/physics/ode/ODECollision.hh>
#include <gazebo/physics/PhysicsEngine.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/transport/Node.hh>

#include <gazebo/msgs/heightmapgeom.pb.h>

#include <cras_cpp_common/cloud.hpp>
#include <sensor_msgs/PointCloud2.h>

using namespace safe_exploration;
using namespace std;


DemExtractor::DemExtractor(gazebo::physics::WorldPtr &world, const std::string demComputeFunction, const bool publishDEM, const double nanRatio, const std::string demGanModel, const std::string demGanCheckpoint) :
    world(world), publishDem(publishDEM), nanRatio(nanRatio), demGanModel(""), demGanCheckpoint("") {
  this->demGenerator.reset(new dem_generation::DEMGenerator(demComputeFunction, 1.0, 0.5, nanRatio));
  this->demGenerator->setResolution(-0.66, 1.34, -0.225, 0.225, -10.0, 1.0, 0.1, 0.1);

  if (this->publishDem) {
    nh = ros::NodeHandle("~");
    pub = nh.advertise<dem_generation_msgs::dem_msg>("dem", 1000);
    msg.header.frame_id = "base_link";

    gazeboNode.reset(new gazebo::transport::Node());
    gazeboNode->Init(world->Name());

    gzPub = this->gazeboNode->Advertise<gazebo::msgs::HeightmapGeom>("~/dem", 10);
  }

  this->setDemGanModel(demGanModel, demGanCheckpoint);
}

void DemExtractor::setDemGanModel(const string& demGanModel, const string& demGanCheckpoint) {
  if (demGanModel == this->demGanModel && demGanCheckpoint == this->demGanCheckpoint)
    return;

  this->demGanModel = demGanModel;
  this->demGanCheckpoint = demGanCheckpoint;

  if (!demGanModel.empty()) {
    this->demGanExecutor.reset(new dem_generation::DemGanExecutor());
    this->demGanExecutor->loadModel(demGanModel, demGanCheckpoint);
    std::cout << "Using GAN DEM transform from " << demGanModel << std::endl;
  } else {
    this->demGanExecutor.reset();
    std::cout << "No GAN is used" << std::endl;
  }
}

const DEM& DemExtractor::getDEM(const ignition::math::Vector3d& center, const ignition::math::Vector3d& size, const flipper_control::Policy::INPUT_DATA& inputs) {
  sensor_msgs::PointCloud2 cloud;

  // the following line is essential; otherwise, ODE segfaults on null pointer dereference when searching for
  // a trimesh-trimesh collider
  this->world->Physics()->InitForThread();

  {
    auto ray = boost::dynamic_pointer_cast<gazebo::physics::ODERayShape> (
        world->Physics()->CreateShape("ray", gazebo::physics::CollisionPtr()));

    // important so that the ray doesn't collide with robot body
    dGeomID rayGeomID = ray->geomId;
    dGeomSetCollideBits(rayGeomID, ~GZ_SENSOR_COLLIDE & GZ_ALL_COLLIDE);

    ignition::math::Pose3d startPose, endPose;
    startPose.Rot() = ignition::math::Quaterniond::Identity;
    endPose.Rot() = ignition::math::Quaterniond::Identity;

    gazebo::physics::ModelPtr robot = world->ModelByName("NIFTi");
    ignition::math::Pose3d robotPose(robot->WorldPose());
    ignition::math::Vector3d robotRotation = robotPose.Rot().Euler();
    robotRotation.X() = robotRotation.Y() = 0; // cancel out roll and pitch
    robotPose.Rot() = ignition::math::Quaterniond::EulerToQuaternion(robotRotation);

    size_t numPoints = 0;
    for (double x = this->demGenerator->getXMin(); x <= this->demGenerator->getXMax(); x += this->demGenerator->getDEMResolutionX()/2)
      for (double y = this->demGenerator->getYMin(); y <= this->demGenerator->getYMax(); y += this->demGenerator->getDEMResolutionY() / 2)
        numPoints++;
    cloud.height = 1;
    cloud.width = numPoints;

    sensor_msgs::PointCloud2Modifier mod(cloud);
    mod.setPointCloud2FieldsByString(1, "xyz"); // also resizes the cloud

    cras::CloudIter cloudX(cloud, "x");
    cras::CloudIter cloudY(cloud, "y");
    cras::CloudIter cloudZ(cloud, "z");

    double rayStartHeight = this->demGenerator->getZMax();
    double rayEndHeight = this->demGenerator->getZMin();
    double rayIntersectionDistance;
    string entityName;
    numPoints = 0;

    for (double x = this->demGenerator->getXMin(); x <= this->demGenerator->getXMax(); x += this->demGenerator->getDEMResolutionX()/2)
    {
      for (double y = this->demGenerator->getYMin(); y <= this->demGenerator->getYMax(); y += this->demGenerator->getDEMResolutionY()/2)
      {
        startPose.Pos().Set(x, y, rayStartHeight);
        endPose.Pos().Set(x, y, rayEndHeight);

        ray->SetPoints(robotPose.CoordPositionAdd(startPose.Pos()), robotPose.CoordPositionAdd(endPose.Pos()));
        ray->GetIntersection(rayIntersectionDistance, entityName);

        if (!entityName.empty()) {
          *cloudX = static_cast<float>(x);
          *cloudY = static_cast<float>(y);
          *cloudZ = static_cast<float>(rayStartHeight - rayIntersectionDistance);
          ++numPoints;
          ++cloudX; ++cloudY; ++cloudZ;
        }
      }
    }
    mod.resize(numPoints);
  }

  const DEM& rawDem = this->demGenerator->pointCloud2DEM(cloud);

  if (this->demGanExecutor != nullptr) {
    if (inputs.find(flipper_control::PolicyDataSource::PITCH) == inputs.end()) {
      throw std::runtime_error("For DEM GAN executor, pitch is a required policy input.");
    }
    if (inputs.find(flipper_control::PolicyDataSource::FLIPPER_ANGLES) == inputs.end()) {
      throw std::runtime_error("For DEM GAN executor, flipper angles are a required policy input.");
    }

    const auto pitch = boost::any_cast<double>(inputs.at(flipper_control::PolicyDataSource::PITCH));
    const auto flippers =
        boost::any_cast<boost::reference_wrapper<const nifti_robot_driver_msgs::FlippersState> >(
            inputs.at(flipper_control::PolicyDataSource::FLIPPER_ANGLES));

    this->mutableDem = rawDem;
    this->demGanExecutor->transformDem(this->mutableDem, pitch, flippers);
  }

  const DEM& dem = (this->demGanExecutor != nullptr ? this->mutableDem : rawDem);

  if (this->publishDem) {
    msg.header.stamp = ros::Time::now();
    this->demGenerator->fillMsgMetadata(msg);

    msg.dem.resize(dem.getDemSize());
    msg.var.resize(dem.getDemSize());
    msg.points_counter.resize(dem.getDemSize());

    gazebo::msgs::HeightmapGeom gzMsg;
    gzMsg.set_width(dem.getCols());
    gzMsg.set_height(dem.getRows());
    gazebo::msgs::Set(gzMsg.mutable_size(), ignition::math::Vector3d(dem.getXMax() - dem.getXMin(),
                                                                     dem.getYMax() - dem.getYMin(),
                                                                     dem.getZMax() - dem.getZMin()));
    gazebo::msgs::Set(gzMsg.mutable_origin(), ignition::math::Vector3d(dem.getXMin(), dem.getYMin(), dem.getZMin()));

    const auto map = dem.getDEM();
    const auto var = dem.getVar();
    const auto counter = dem.getCounter();

    for (size_t i = 0; i < dem.getDemSize(); i++) {
      msg.dem[i] = map[i];
      msg.var[i] = var[i];
      msg.points_counter[i] = counter[i];

      gzMsg.add_heights(static_cast<float>(map[i]));
    }

    pub.publish(msg);
    gzPub->Publish(gzMsg);
  }

  return dem;
}
