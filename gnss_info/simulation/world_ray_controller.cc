#include <ignition/math/Pose3.hh>
#include <ignition/math/SphericalCoordinates.hh>
#include "gazebo/physics/physics.hh"
#include "gazebo/common/common.hh"
#include "gazebo/gazebo.hh"
// HACK: we need to access ODERayShape's private member geomID
#include <gazebo/physics/ode/ode_inc.h>
#include <gazebo/physics/ode/ODETypes.hh>
#define private public
#include <gazebo/physics/ode/ODERayShape.hh>
#undef private

#include <ros/ros.h>
#include <gnss_info_msgs/SatellitesPositions.h>
#include <gnss_info_msgs/SkyView.h>
#include <gnss_info_msgs/SatelliteSkyPosition.h>
#include <geographic_msgs/GeoPoint.h>
#include <geometry_msgs/Pose.h>
#include <cmath>

namespace gazebo
{

using namespace std;

class WorldRaysController : public WorldPlugin
{
    private: physics::WorldPtr world;
    private: ros::NodeHandle* rosNode;
    private: ros::Subscriber SatPosSub;
    private: ros::Publisher VisSatPosPub;
    private: ros::Publisher RobPosPub;
    private: ros::Publisher SkyViewPub;
    private: vector<ignition::math::Pose3d> renderSats;
    private: gz::math::SphericalCoordinates coords;
    private: ignition::math::Vector3d robPos;
    private: ignition::math::Vector3d robPosECEF;
    private: ignition::math::Vector3d robPosSpherical;
    private: ros::Timer publishTimer;
    private: boost::shared_ptr<gazebo::physics::ODERayShape> ray;

    public: void Load(physics::WorldPtr _parent, sdf::ElementPtr /*_sdf*/)
    {
        this->world = _parent;

        this->rosNode = new ros::NodeHandle("world_ray_controller");
        this->SatPosSub = this->rosNode->subscribe<gnss_info_msgs::SatellitesPositions>(
            "/satellite_positions", 10, &WorldRaysController::SatPosCB, this);

        this->VisSatPosPub = this->rosNode->advertise<gnss_info_msgs::SatellitesPositions>(
            "/visible_satellite_positions", 10);

        this->RobPosPub = this->rosNode->advertise<geometry_msgs::Pose>(
            "/robot_position_ecef", 10);

        this->SkyViewPub = this->rosNode->advertise<gnss_info_msgs::SkyView>(
            "/sky_view", 10);

        double x = this->rosNode->param("/robot_position/x", 0.0);
        double y = this->rosNode->param("/robot_position/y", 0.0);
        double z = this->rosNode->param("/robot_position/z", 0.7);
        robPos.Set(x, y, z);
        // cerr << "Robot Position: " << robPos << endl;


        const auto gzCoords = this->world->SphericalCoords();
        cout << "Reference coords:"
            << "\nLat: " << gzCoords->LatitudeReference()
            << "\nLon: " << gzCoords->LongitudeReference()
            << "\nEle: " << gzCoords->GetElevationReference()
            << "\nHea: " << gzCoords->HeadingOffset() << endl;
        this->coords.SetLatitudeReference(gzCoords->LatitudeReference());
        this->coords.SetLongitudeReference(gzCoords->LongitudeReference());
        this->coords.SetElevationReference(gzCoords->GetElevationReference());
        this->coords.SetHeadingOffset(gzCoords->HeadingOffset());
        this->robPosECEF = this->coords.PositionTransform(
            this->robPos,
            this->coords.LOCAL2, this->coords.ECEF);
        this->robPosSpherical = this->coords.PositionTransform(
            this->robPosECEF,
            this->coords.ECEF, this->coords.SPHERICAL);
        cerr << std::setprecision(std::numeric_limits<double>::digits10 + 1);
        cerr << "Robot Position local: " << this->robPos 
            << "\nRobot Position ECEF: " << this->robPosECEF
            << "\nRobot position Spherical: " << this->robPosSpherical << endl;

        ignition::math::Vector3d simEnd(3972333.340482479, 1021245.413622892, 4868439.193907659);
        ignition::math::Vector3d realEnd(3972338.59978194, 1021248.239575014, 4868447.078602483);
        ignition::math::Vector3d groundTruth((50.07640222 / 180) * M_PI, (14.41791814 / 180) * M_PI, 249.735);
        cerr << "Sim: " <<  this->coords.PositionTransform(simEnd, this->coords.ECEF, this->coords.LOCAL2)
            << "\nRel: " <<  this->coords.PositionTransform(realEnd, this->coords.ECEF, this->coords.LOCAL2)
            << "\nGrT: " << this->coords.PositionTransform(groundTruth, this->coords.SPHERICAL, this->coords.LOCAL2) << endl;

        this->publishTimer = this->rosNode->createTimer(ros::Duration(1.0),
            &WorldRaysController::PubRobPose, this);

        // Create a sphere model
        sdf::SDF sphereSDF;
        sphereSDF.SetFromString(
            "<sdf version='1.6'>"
            "  <model name='sat_sphere'>"
            "    <static>true</static>"
            "    <pose>" + std::to_string(robPos[0]) + " " +
                        std::to_string(robPos[1]) + " " +
                        std::to_string(0) + " 0 0 0" + "</pose>"
            "    <link name='link'>"
            "      <visual name='visual'>"
            "        <geometry>"
            "          <sphere><radius>0.7</radius></sphere>"
            "        </geometry>"
            "        <material>"
            "          <script>"
            "            <uri>file://media/materials/scripts/gazebo.material</uri>"
            "            <name>Gazebo/White</name>"
            "          </script>"
            "        </material>"
            "      </visual>"
            "    </link>"
            "  </model>"
            "</sdf>");

        sdf::ElementPtr model = sphereSDF.Root()->GetElement("model");
        model->GetAttribute("name")->SetFromString("robot");
            // "sat_sphere_" + std::to_string(reinterpret_cast<std::uintptr_t>(&pose)));
        this->world->InsertModelSDF(sphereSDF);

        this->ray = boost::dynamic_pointer_cast<gazebo::physics::ODERayShape> (
                world->Physics()->CreateShape("ray", gazebo::physics::CollisionPtr()));
        
        cerr << "Plugin loaded\n";
    }

    public: void SatPosCB(const gnss_info_msgs::SatellitesPositionsConstPtr &msg)
    {
        // the following line is essential; otherwise, ODE segfaults on null pointer dereference when searching for
        // a trimesh-trimesh collider
        this->world->Physics()->InitForThread();
        {
            // auto ray = boost::dynamic_pointer_cast<gazebo::physics::ODERayShape> (
            //     world->Physics()->CreateShape("ray", gazebo::physics::CollisionPtr()));

            ignition::math::Pose3d startPose, endPose;
            startPose.Rot() = ignition::math::Quaterniond::Identity;
            endPose.Rot() = ignition::math::Quaterniond::Identity;

            double rayIntersectionDistance;
            string entityName;

            gnss_info_msgs::SatellitesPositions visSats;
            visSats.header = msg->header;
            // cerr << "Start pose: " << startPose << endl;
            this->renderSats.clear();

            // message for sky_view
            gnss_info_msgs::SkyView skyView;
            skyView.header.frame_id = "wgs84";
            skyView.header.stamp = msg->header.stamp;
            skyView.reference_position.latitude = robPosSpherical.X() * 180 / M_PI;
            skyView.reference_position.longitude = robPosSpherical.Y() * 180 / M_PI;
            skyView.reference_position.altitude = robPosSpherical.Z();
            skyView.elevation_mask_deg = 5;

            for (const auto& sat : msg->satellites) {
                startPose.Pos() = this->robPos;
                ignition::math::Vector3d satPosECEF(sat.position.x, sat.position.y, sat.position.z);
                ignition::math::Vector3d satPos = this->coords.PositionTransform(
                    satPosECEF, this->coords.ECEF, this->coords.LOCAL2);
                endPose.Pos() = satPos;
                // cerr << "Sat: " << sat.satcat_id 
                //     << "\nSatPosECEF: " << satPosECEF
                //     << "\nSatPosENU: " << satPos << endl;

                this->ray->SetPoints(startPose.Pos(), endPose.Pos());
                this->ray->GetIntersection(rayIntersectionDistance, entityName);

                // cerr << "Intersection with: " << entityName << " at distance: " << rayIntersectionDistance << endl;
                // ignition::math::Vector3d visSatVec = endPose.Pos().Normalize() * 10;
                // ignition::math::Pose3d visSatPose(visSatVec, ignition::math::Quaterniond::Identity);
                // this->renderSats.push_back(visSatPose);

                if (entityName.empty()) {
                    visSats.satellites.push_back(sat);
                    visSats.satellites.back().position_covariance[0] = 0.0;

                } else if (entityName[0] != 'K') {
                    double alpha = 0;
                    while (!entityName.empty()) {
                        ignition::math::Vector3d direction = satPos - this->robPos;
                        ignition::math::Vector3d step = (rayIntersectionDistance + 0.1) * direction.Normalize();
                        startPose.Pos() += step;
                        this->ray->SetPoints(startPose.Pos(), endPose.Pos());
                        this->ray->GetIntersection(rayIntersectionDistance, entityName);
                        // cerr << "Repeated intersection with: " << entityName << " at distance: " << rayIntersectionDistance << endl;
                        alpha += 1;
                        if (entityName[0] == 'K') break;
                    }
                    if (entityName[0] == 'K') continue;

                    visSats.satellites.push_back(sat);
                    visSats.satellites.back().position_covariance[0] = max(0.0, min(10.0, alpha));
                } else {
                    continue;
                }

                // std::cerr << "Alpha: " << visSats.satellites.back().position_covariance[0] << std::endl;

                // sky_view message
                ignition::math::Vector3d relativeSatPos = endPose.Pos() - startPose.Pos();
                gnss_info_msgs::SatelliteSkyPosition satSkyPos = getSkyPos(relativeSatPos);
                satSkyPos.satcat_id = sat.satcat_id;
                skyView.satellites.push_back(satSkyPos);
            }

            // this->AddSpheres();

            // Publish the message
            this->VisSatPosPub.publish(visSats);
            this->SkyViewPub.publish(skyView);
        }
        
    }

    public: void PubRobPose(const ros::TimerEvent&)
    {
        geometry_msgs::Pose msg;
        msg.position.x = this->robPosECEF[0];
        msg.position.y = this->robPosECEF[1];
        msg.position.z = this->robPosECEF[2];

        this->RobPosPub.publish(msg);
    }

    public: gnss_info_msgs::SatelliteSkyPosition getSkyPos(ignition::math::Vector3d relativePos)
    {
        gnss_info_msgs::SatelliteSkyPosition skyPos;
        double x = relativePos.X();
        double y = relativePos.Y();
        double z = relativePos.Z();
        double azimuth = atan2(x, y);
        // Calculate elevation
        double hypotenuse = sqrt(x * x + y * y);
        double elevation = atan2(z, hypotenuse);

        // Convert radians to degrees
        azimuth = azimuth * 180 / M_PI;
        elevation = elevation * 180 / M_PI;

        // Normalize azimuth to be within the range [0, 360] degrees
        if (azimuth < 0) {
            azimuth += 360;
        }

        skyPos.azimuth_deg = azimuth;
        skyPos.elevation_deg = elevation;

        // cout << "Relative pose: " << relativePos
        //     << "\nazimuth: " << azimuth << "\televation: " << elevation << endl;

        return skyPos;
    }

    public: void AddSpheres()
    {
        for (const auto& pose : renderSats)
        {
            cerr << "Adding sat at " << pose << endl;
            // Create a sphere model
            sdf::SDF sphereSDF;
            sphereSDF.SetFromString(
                "<sdf version='1.6'>"
                "  <model name='sat_sphere'>"
                "    <static>true</static>"
                "    <pose>" + std::to_string(pose.X()) + " " +
                            std::to_string(pose.Y()) + " " +
                            std::to_string(pose.Z()) + " 0 0 0" + "</pose>"
                "    <link name='link'>"
                "      <visual name='visual'>"
                "        <geometry>"
                "          <sphere><radius>0.5</radius></sphere>"
                "        </geometry>"
                "        <material>"
                "          <script>"
                "            <uri>file://media/materials/scripts/gazebo.material</uri>"
                "            <name>Gazebo/White</name>"
                "          </script>"
                "        </material>"
                "      </visual>"
                "    </link>"
                "  </model>"
                "</sdf>");

            sdf::ElementPtr model = sphereSDF.Root()->GetElement("model");
            model->GetAttribute("name")->SetFromString(
                "sat_sphere_" + std::to_string(reinterpret_cast<std::uintptr_t>(&pose)));
            this->world->InsertModelSDF(sphereSDF);
        }
    }


};

// Register this plugin with the simulator
GZ_REGISTER_WORLD_PLUGIN(WorldRaysController)
}