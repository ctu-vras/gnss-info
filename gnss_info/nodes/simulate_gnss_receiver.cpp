// SPDX-License-Identifier: BSD-3-Clause
// SPDX-FileCopyrightText: Czech Technical University in Prague

/**
 * \file
 * An example node using IGSSatelliteMetadata to construct a list of all GNSS satellites that existed in a given
 * time instant. Then based on the predefined position of the virtual receiver, saves RINEX data about visible satellites.
 *
 * Published topics:
 * - `satellite_pos` (`gnss_info_msgs/SatellitesList`, latched): The list of all satellites for gazebo plugin.
 *
 * Parameters:
 * - `~time` (float, defaults to ros::Time::now() ): The reference time for which satellites should be looked up.
 */

#include <string>
#include <unordered_set>
#include <filesystem>

#include <cras_cpp_common/node_utils.hpp>
#include <ros/ros.h>

#include <gnsstk/Rinex3ObsBase.hpp>
#include <gnsstk/Rinex3ObsHeader.hpp>
#include <gnsstk/Rinex3ObsData.hpp>
#include <gnsstk/Rinex3ObsStream.hpp>
#include <gnsstk/RinexObsBase.hpp>
#include <gnsstk/RinexObsHeader.hpp>
#include <gnsstk/RinexObsData.hpp>
#include <gnsstk/RinexObsStream.hpp>
#include <gnsstk/NavLibrary.hpp>
#include <gnsstk/RinexNavDataFactory.hpp>
#include <gnsstk/TimeString.hpp>
#include <gnsstk/ENUUtil.hpp>
#include <gnsstk/BasicTimeSystemConverter.hpp>
#include <gnsstk/EphemerisRange.hpp>
#include <gnsstk/WGS84Ellipsoid.hpp>
#include <gnsstk/MultiFormatNavDataFactory.hpp>
#include <gnsstk/RawRange.hpp>
#include <gnss_info_msgs/SatellitesList.h>
#include <gnss_info_msgs/SatelliteInfo.h>
#include <gnss_info_msgs/SatellitePosition.h>
#include <gnss_info_msgs/SatellitesPositions.h>
#include <gnss_info_msgs/Enums.h>
#include <gnsstk_ros/constellations.h>
#include <gnsstk_ros/position.h>
#include <gnsstk_ros/time.h>
#include <cras_cpp_common/string_utils.hpp>


#include "gnss_info/DateTime.h"
#include "gnss_info/RinexDownloader.h"

using namespace std;
using namespace gnsstk;

static const string dts("%Y/%03j/%02H:%02M:%02S %P");

map<char, string> mapSelectedSysAndSigs
    (unordered_set<std::string> systems, unordered_set<std::string> signals)
{
    // map<SatelliteSystem, map<string, double>> defaultMap = {
    //     {SatelliteSystem::GPS,
    //         {
    //             {"L1", WAVELENGTH_GPS_L1},
    //             {"L2", WAVELENGTH_GPS_L2},
    //             {"L5", WAVELENGTH_GPS_L5}
    //         }
    //     },
    //     {SatelliteSystem::Galileo,
    //         {
    //             {"E1", WAVELENGTH_GALILEO_E1},
    //             {"E5", WAVELENGTH_GALILEO_E5},
    //             {"E5a", WAVELENGTH_GALILEO_E5a},
    //             {"E5b", WAVELENGTH_GALILEO_E5b},
    //             {"E6", WAVELENGTH_GALILEO_E6}
    //         }
    //     },
    //     {SatelliteSystem::BeiDou,
    //         {
    //             {"L1", WAVELENGTH_BEIDOU_L1},
    //             {"B1", WAVELENGTH_BEIDOU_B1},
    //             {"B2", WAVELENGTH_BEIDOU_B2},
    //             {"B2a", WAVELENGTH_BEIDOU_B2a},
    //             {"B2b", WAVELENGTH_BEIDOU_B2b},
    //             {"B3", WAVELENGTH_BEIDOU_B3}
    //         }
    //     },
    //     {SatelliteSystem::QZSS,
    //         {
    //             {"L1", WAVELENGTH_QZSS_L1},
    //             {"L2", WAVELENGTH_QZSS_L2},
    //             {"L5", WAVELENGTH_QZSS_L5},
    //             {"L6", WAVELENGTH_QZSS_L6}
    //         }
    //     },
    //     {SatelliteSystem::IRNSS,
    //         {
    //             {"S", WAVELENGTH_NAVIC_S},
    //             {"L5", WAVELENGTH_NAVIC_L5}
    //         }
    //     }
    // };

    map<char, string> systemSignalMap;

    if (systems.empty() && signals.empty()) {
        string supportedSystems = "GEJCI";
        for (const auto& supSys : supportedSystems) {
            map<char, string> sys = RinexObsID::validRinexTrackingCodes[supSys];
            string signalList = "";
            for (const auto& sig : sys) {
                if (supSys == 'I' && sig.first == '1') continue;
                signalList += sig.first;
            }
            systemSignalMap[supSys] = signalList;
        }
    } else {
        for (const auto& sig : signals) {
            char delimiter = '_';
            vector<string> tokens;
            istringstream str_stream(sig);
            string token;
            // Use std::getline to split the string
            while (getline(str_stream, token, delimiter)) {
                tokens.push_back(token);
            }
            
            char realSys;
            if (tokens[0].length() != 1) {
                if (RinexObsID::map3to1sys.find(tokens[0]) != RinexObsID::map3to1sys.end()) {
                    realSys = RinexObsID::map3to1sys[tokens[0]][0];
                }
            } else if (RinexObsID::map1to3sys.find(tokens[0]) != RinexObsID::map1to3sys.end()) {
                realSys = tokens[0][0];
            } else {
                cerr << "Unsupported system in signal definition " << sig << endl;
                continue;
            }

            char realSig;
            string tokenSig = tokens[1];
            if (tokenSig == "L1" || tokenSig == "E1") realSig = '1';
            else if (tokenSig == "L2" || tokenSig == "B1") realSig = '2';
            else if (tokenSig == "L5" || tokenSig == "E5a" || tokenSig == "B2a") realSig = '5';
            else if (tokenSig == "E6" || tokenSig == "L6" || tokenSig == "B3") realSig = '6';
            else if (tokenSig == "E5b" || tokenSig == "B2b") realSig = '7';
            else if (tokenSig == "E5" || tokenSig == "B2") realSig = '8';
            else if (tokenSig == "S") realSig = '9';
            else {
                cerr << "Unsupported signal in signal definition " << sig << endl;
                continue;
            }

            const auto foundSys = systemSignalMap.find(realSys);
            if (foundSys != systemSignalMap.end()) {
                // Expanding signal list for existing system
                cout << "Found: " << foundSys->second
                    << "\t expanding of " << realSig << endl;
                foundSys->second += realSig;
                cout << systemSignalMap.find(realSys)->second << endl;
            } else {
                // Storing first signal for this system
                systemSignalMap[realSys] = realSig;
            }
        }
        if (systems.empty()) {
            string supportedSystems = "GEJCI";
            for (const auto& supSys : supportedSystems) {
                map<char, string> sys = RinexObsID::validRinexTrackingCodes[supSys];
                if (systemSignalMap.find(supSys) != systemSignalMap.end()) continue;
                string signalList = "";
                for (const auto& sig : sys) {
                    if (supSys == 'I' && sig.first == '1') continue;
                    signalList += sig.first;
                }
                systemSignalMap[supSys] = signalList;
            }
        } else {
            string supportedSystems = "GEJCI";
            for (const auto& sys : systems) {
                char realSys;
                if (sys.length() != 1) {
                    if (RinexObsID::map3to1sys.find(sys) != RinexObsID::map3to1sys.end()) {
                        realSys = RinexObsID::map3to1sys[sys][0];
                    }
                } else if (RinexObsID::map1to3sys.find(sys) != RinexObsID::map1to3sys.end()) {
                    realSys = sys[0];
                } else {
                    cerr << "Unsupported system in system definition " << sys << endl;
                    continue;
                }

                if (supportedSystems.find(realSys) == string::npos) continue;

                if (systemSignalMap.find(realSys) == systemSignalMap.end()) {
                    string signalList = "";
                    for (const auto& sig : RinexObsID::validRinexTrackingCodes[realSys]) {
                        if (realSys == 'I' && sig.first == '1') continue;
                        signalList += sig.first;
                    }
                    systemSignalMap[realSys] = signalList;
                }
            }
        }
    }

    return systemSignalMap;
}

double doppler3D(double freq, Triple pr, Triple ps, Triple vr, Triple vs)
{
    Triple n = (pr - ps).unitVector();
    double vrn = vr.dot(n);
    double vsn = vs.dot(n);
    double scale = (C_MPS - vrn) / (C_MPS - vsn);
    double dopFreq = scale * freq;
    double shift = dopFreq - freq;
    // cout << "n: " << n
    //     << "\nvrn: " << vrn << "\tvsn: " << vsn
    //     << "\nscale: " << scale << "\tdF: " << dopFreq 
    //     << "\nshift: " << shift
    //     << "\nWiki: " << vsn / WAVELENGTH_GPS_L1 << endl;
    return shift;
}

double getRinexDatum(RinexObsType rot, gnss_info_msgs::SatellitePosition sat, Xvt robPos) {


}

string getCurrentDateUTC() {
    // Get current time from ROS
    ros::Time now = ros::Time::now();
    
    // Convert ROS time to time_t
    time_t now_time_t = (time_t)now.sec;

    // Convert time_t to tm as UTC
    tm *utc_tm = gmtime(&now_time_t);

    std::ostringstream oss;
    // Format date and time as yyyymmdd hhmmss
    oss << std::put_time(utc_tm, "%Y%m%d %H%M%S");
    // Append UTC time zone code
    oss << " UTC";

    return oss.str();
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "simulate_gnss_receiver");

    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");
    const auto params = cras::nodeParams(pnh);

    auto pub = nh.advertise<gnss_info_msgs::SatellitesPositions>("satellite_positions", 1, true);
    auto pubSatList = nh.advertise<gnss_info_msgs::SatellitesList>("satellites", 1, true);

    const auto time = params->getParam("/time", ros::Time::now());
    const auto onlySignals = params->getParam(
        "/only_signals", 
        std::unordered_set<std::string>()
        // Supported: 
        //  "GPS" or "G" + "_" +: "L1", "L2", "L5", 
        //  "GAL" or "E" + "_" +: "E1", "E5", "E5a", "E5b", "E6",
        //  "QZS" or "J" + "_" +: "L1", "L2", "L5", "L6",
        //  "BDS" or "C" + "_" +: "L1", "B1", "B2", "B2a", "B2b", "B3",
        //  "IRN" or "I" + "_" +: "S", "L5"
        );
    const auto onlySystems = params->getParam(
        "/only_systems", 
        std::unordered_set<std::string>()
        // Supported: "GPS" or "G", "GAL" or "E", 
        //            "QZS" or "J", "BDS" or "C", "IRN" or "I"
        );

    // Map with selected systems and their selected signals
    map<char, string> systemSignalMap = mapSelectedSysAndSigs(onlySystems, onlySignals);
    for (const auto& i : systemSignalMap) {
        cout << "System: " << i.first << "\tsignals: " << i.second << endl;
    }

    Triple xpos(3972335.8991, 1021246.6248, 4868439.6474);
    Triple xvel;        // 0
    // Preset position of the robot
    Xvt robPos;
    robPos.x = xpos;
    robPos.v = xvel;
    // robPos.health = Xvt::HealthStatus::Healthy;

    NavLibrary navLib;
    CorrectedEphemerisRange cer;
    WGS84Ellipsoid ellipsoid;
    CommonTime::tsConv = std::make_shared<BasicTimeSystemConverter>();
    ros::Time startTime = ros::Time::now();
    ros::Time offsetTime(time);
    // ros::Time offsetTime(startTime.sec);
    ros::Time diffTime(startTime.sec - offsetTime.sec);
    cout << "startTime: " << startTime
        << "\noffsetTime: " << offsetTime
        << "\ndiffTime: " << diffTime << endl;
    gnss_info::DateTime startDt(offsetTime);
    gnss_info::DateTime currentDt(startTime);
    cout << "startDt: " << startDt
        << "\ncurrentDt: " << currentDt << endl;

    // string url = cras::format("https://igs.bkg.bund.de/root_ftp/MGEX/BRDC/%04u/%03u/BRDC00WRD_S_%04u%03u0000_01D_MN.rnx.gz", dt.year, dt.yday, dt.year, dt.yday);
    // string url = cras::format("https://github.com/commaai/gnss-data-hourly/raw/master/%04u/%03u/hour%03u0.24n.gz", dt.year, dt.yday, dt.yday);
    string url = cras::format("https://igs.bkg.bund.de/root_ftp/IGS/BRDC/%04u/%03u/BRDC00WRD_R_%04u%03u0000_01D_MN.rnx.gz", startDt.year, startDt.yday, startDt.year, startDt.yday);
    // cout << "URL: " << url << endl;

    // string outputPath = cras::format("/home/truhlvac/Desktop/cache_simulator/%04u_%03u_hour%03u0.24n.gz", dt.year, dt.yday, dt.yday);
    string outputPath = cras::format("/home/truhlvac/Desktop/cache_simulator/BRDC00WRD_R_%04u%03u0000_01D_MN.rnx.gz", startDt.year, startDt.yday);
    string decompressedOutputPath = cras::format("/home/truhlvac/Desktop/cache_simulator/BRDC00WRD_R_%04u%03u0000_01D_MN.rnx", startDt.year, startDt.yday);

    if (gnss_info::RinexDownloader::downloadFile(url, outputPath)) {
        cout << "Download completed successfully.\n";
        if (gnss_info::RinexDownloader::decompressFile(outputPath, decompressedOutputPath)) {
            cout << "Decompression completed successfully.\n";
        } else {
            cout << "Decompression failed.\n";
            return 2;
        }
    } else {
        cout << "Download failed.\n";
        return 1;
    }

    NavDataFactoryPtr ndfp(make_shared<MultiFormatNavDataFactory>());
    navLib.addFactory(ndfp);
    // cout << "Before: " << ndfp->getFactoryFormats() << endl;
    if(!ndfp->addDataSource(decompressedOutputPath))
    // if(!ndfp->addDataSource("/home/truhlvac/catkin_ws/src/gnss-info-master/gnss_info/test/BRDC00WRD_R_20241230000_01D_MN.rnx"))
    {
        cout << "Could not add data source:\n" << decompressedOutputPath << endl;
        return 3;
    }
    // if(!ndfp->addDataSource("/home/truhlvac/catkin_ws/src/gnss-info-master/gnss_info/test/IGS0OPSRAP_20241210000_01D_15M_ORB.SP3"))
    // // if(!ndfp->addDataSource("/home/truhlvac/catkin_ws/src/gnss-info-master/gnss_info/test/BRDC00WRD_R_20241230000_01D_MN.rnx"))
    // {
    //     cout << "Could not add data source SP3" << endl;
    //     return 3;
    // }
    // cout << "After: " << ndfp->getFactoryFormats() << endl;
    cout << "Interval: (" << printTime(navLib.getInitialTime(), dts) << ", " << printTime(navLib.getFinalTime(), dts) << ")" << endl;

    auto automaticPublisher = [&pub, &pubSatList, &navLib, &diffTime, &systemSignalMap, &cer, &ellipsoid, &robPos](const ros::TimerEvent&) {
        using namespace std;
        using namespace gnsstk;
        ros::Time timeNow = ros::Time::now();
        // cout << "Time: " << time << endl;
        ros::Time time(timeNow.sec - diffTime.sec);
        gnss_info::DateTime dt(time);
        cout << "DT: " << dt << endl;
        // cout << "DT+" << dt+100 << endl;

        CommonTime ct;
        ct.set(convertCalendarToJD(dt.year, dt.month+1, dt.mday),
            convertTimeToSOD(dt.hour, dt.min, dt.sec), 0.0, TimeSystem::GPS);
        cout << "Ct when: " << printTime(ct, dts) << endl;
        set<SatID> sid_set = navLib.getIndexSet(navLib.getInitialTime(), navLib.getFinalTime());

        // message for gazebo
        gnss_info_msgs::SatellitesPositions msg;
        msg.header.frame_id = "wgs84";
        msg.header.stamp = time;

        // mesage for sky_view
        gnss_info_msgs::SatellitesList satListMsg;
        for (const auto& id : sid_set) {
            // Setup sky view message
            gnss_info_msgs::SatelliteInfo satInfoMsg;
            // Publish only selected systems
            char systemChar;
            switch (id.system)
            {
            case SatelliteSystem::GPS:
                systemChar = 'G';
                satInfoMsg.constellation = gnss_info_msgs::Enums::CONSTELLATION_GPS;
                break;
            case SatelliteSystem::Galileo:
                systemChar = 'E';
                satInfoMsg.constellation = gnss_info_msgs::Enums::CONSTELLATION_GALILEO;
                break;
            case SatelliteSystem::QZSS:
                systemChar = 'J';
                satInfoMsg.constellation = gnss_info_msgs::Enums::CONSTELLATION_QZSS;
                break;
            case SatelliteSystem::BeiDou:
                systemChar = 'C';
                satInfoMsg.constellation = gnss_info_msgs::Enums::CONSTELLATION_BEIDOU;
                break;
            case SatelliteSystem::IRNSS:
                systemChar = 'I';
                satInfoMsg.constellation = gnss_info_msgs::Enums::CONSTELLATION_NAVIC;
                break;
            default:
                systemChar = 'U';
                break;
            }
            if (systemSignalMap.find(systemChar) == systemSignalMap.end()) continue;
            NavSatelliteID nsid(id);
            Xvt xvt;
            double threshold = 1;
            double diff = 2000;
            double deltaTime = 0;
            double psuedorange = 0;
            bool rv = true;
            // cout << "Sat ID " << id << endl;
            Position rxPos(robPos);
            bool success;
            CommonTime transmitEst;
            tie(success, transmitEst) = RawRange::estTransmitFromReceive(rxPos, ct, navLib, id, ellipsoid);
            // cout << "Success: " << success 
            //     << "\nrxT: " << ct
            //     << "\ntxT: " << transmitEst
            //     << "\ndiT: " << ct.getSecondOfDay() - transmitEst.getSecondOfDay() << endl;;
            if (!navLib.getXvt(nsid, transmitEst, xvt)) { //  SVHealth::Healthy, NavValidityType::ValidOnly, NavSearchOrder::Nearest
                continue;
            }

            double range;
            Xvt rotatedSvXvt;
            tie(range, rotatedSvXvt) = RawRange::computeRange(rxPos, ct, xvt, transmitEst, ellipsoid, true);
            // while (diff > threshold && rv) {
            //     CommonTime copyCt = ct;
            //     // cout << "diff: " << diff << "\tdetla: " << deltaTime
            //     //     << "\trange: " << psuedorange 
            //     //     << "\ttime: " << copyCt << endl;
            //     copyCt.addSeconds(-deltaTime);
            //     rv = navLib.getXvt(nsid, copyCt, xvt, SVHealth::Healthy, NavValidityType::ValidOnly, NavSearchOrder::Nearest);
            //     if (!rv) break;

            //     double newRange = (xvt.getPos() - robPos.getPos()).mag();
            //     diff = abs(newRange - psuedorange);
            //     psuedorange = newRange;
            //     deltaTime = psuedorange / C_MPS;
            //     // cout << "diff: " << diff << "\tdetla: " << deltaTime
            //     //     << "\trange: " << psuedorange 
            //     //     << "\ttime: " << copyCt << endl;
            // }
            
            
            // id.dump(cout);
            // cout << "XVT: " << xvt << endl;
            // cout << "Rotated: " << rotatedSvXvt << endl;

            
            double compRange = cer.ComputeAtReceiveTime(ct, rxPos, id, navLib, NavSearchOrder::Nearest, SVHealth::Healthy, NavValidityType::ValidOnly, ellipsoid);
            // cout << "Range: " << range << "\nCange: " << compRange << endl;
            // range = cer.ComputeAtTransmitTime(ct, rxPos, id, navLib);
            // cout << "Range: " << range << endl;
            // double svrange = cer.ComputeAtTransmitSvTime(ct, range, rxPos, id, navLib);
            // cout << "SVRange: " << svrange << endl;


            // filling message for gazebo
            gnss_info_msgs::SatellitePosition satPos;
            satPos.position.x = xvt.getPos()[0];
            satPos.position.y = xvt.getPos()[1];
            satPos.position.z = xvt.getPos()[2];
            satPos.velocity.x = xvt.getVel()[0];
            satPos.velocity.y = xvt.getVel()[1];
            satPos.velocity.z = xvt.getVel()[2];
            satPos.satcat_id = id.id;               // Satellite PRN
            satPos.satcat_id += 1000* static_cast<int>(id.system);     // Satellite System
            satPos.velocity_covariance[0] = compRange;
            msg.satellites.push_back(satPos);

            // filling message for sky_view
            satInfoMsg.satcat_id = satPos.satcat_id;
            satInfoMsg.prn = string() + systemChar + to_string(id.id);
            satListMsg.satellites.push_back(satInfoMsg);
        }

        pub.publish(msg);
        pubSatList.publish(satListMsg);
    };

    ros::Timer timer = nh.createTimer(ros::Duration(0.5), automaticPublisher);


    Rinex3ObsStream rinStream(
        cras::format("/home/truhlvac/Desktop/cache_simulator/%04u_%03u_%02u-%02u_at_%04u_%03u_%02u-%02u.obs", 
            startDt.year, startDt.yday, startDt.hour, startDt.min, currentDt.year, currentDt.yday, currentDt.hour, currentDt.min), 
        ios::out|ios::trunc);
    Rinex3ObsHeader rinHead;
    rinHead.version = Rinex3ObsBase::currentVersion;
    rinHead.fileType = "O";
    rinHead.fileSysSat = SatID(SatelliteSystem::Mixed);

    rinHead.fileProgram = ros::this_node::getName();
    rinHead.fileAgency = "truhlvac_CTU";
    rinHead.date = getCurrentDateUTC();

    rinHead.markerName = "Non_Physical";
    rinHead.markerNumber = "1";

    rinHead.observer = "CTU";
    rinHead.agency = "Czech Technical University in Prague";

    rinHead.recNo = "1";
    rinHead.recType = "Non_Physical";
    rinHead.recVers = "1.0";

    rinHead.antNo = "1";
    rinHead.antType = "Non_Physical";

    CivilTime startCt(startDt.year, startDt.month, startDt.mday, startDt.hour, startDt.min, startDt.sec, TimeSystem::UTC);
    rinHead.firstObs = startCt;

    rinHead.sigStrengthUnit = "dbHz";

    string observationCodes = "CLDS";
    for (const auto& sys : systemSignalMap) {
        Rinex3ObsHeader::RinexObsVec rov;
        for (const auto& sig : sys.second) {
            char tc = RinexObsID::validRinexTrackingCodes[sys.first][sig][0];
            if (RinexObsID::validRinexTrackingCodes[sys.first][sig].find('C') != std::string::npos) {
                tc = 'C';
            }
            for (const auto& obs : observationCodes) {
                // Construct ObsID string from system + type + signal + code ("GC1P")
                RinexObsID roid(string() + sys.first + obs + sig + tc, Rinex3ObsBase::currentVersion);
                rov.push_back(roid);
            }
        }
        rinHead.mapObsTypes.insert(make_pair(string() + sys.first, rov));
    }

    rinHead.valid = Rinex3ObsHeader::allValid303;
    rinHead.validEoH = true;
    if (robPos.health == Xvt::HealthStatus::Healthy) {
        rinHead.antennaPosition = robPos.getPos();
        rinHead.antennaDeltaHEN = Triple();
        rinStream << rinHead;
    }
    // rinHead.dump(cout);
    map<SatID, map<char, double>> lastPhaseLock;

    auto visibleSatsCB = [&rinStream, &robPos, &lastPhaseLock, &rinHead, &systemSignalMap](const gnss_info_msgs::SatellitesPositionsConstPtr& msg) {
        // cout << "Robot: " << robPos << endl;
        // Return if Robot position is uninitialized
        if (robPos.health == Xvt::HealthStatus::Uninitialized) 
        {
            return;
        }

        Rinex3ObsData rinData;
        map<SatID, map<char, double>> newPhaseLock;

        // Time information to be written in the RinexData
        gnss_info::DateTime dt(msg->header.stamp);
        CommonTime ct;
        ct.set(convertCalendarToJD(dt.year, dt.month+1, dt.mday),
            convertTimeToSOD(dt.hour, dt.min, dt.sec), 0.0, TimeSystem::GPS);
        rinData.time = ct;
        rinData.epochFlag = 0;

        for (const auto& sat : msg->satellites) {
            // ID and position and velocity of the satellite from message
            uint prn = sat.satcat_id % 1000;
            uint sys = sat.satcat_id / 1000;
            SatID sid(prn, static_cast<SatelliteSystem>(sys));
            RinexSatID rsid(sid);
            cout << "Sat: ";
            rsid.dump(cout);
            cout << endl;
            Xvt xvt;
            xvt.x = Triple(sat.position.x, sat.position.y, sat.position.z);
            xvt.v = Triple(sat.velocity.x, sat.velocity.y, sat.velocity.z);
            // cout << "XVT: " << xvt << endl;

            // Find system string
            string systemString;
            switch (rsid.system)
            {
            case SatelliteSystem::GPS:
                systemString = "G";
                break;
            case SatelliteSystem::Galileo:
                systemString = "E";
                break;
            case SatelliteSystem::QZSS:
                systemString = "J";
                break;
            case SatelliteSystem::BeiDou:
                systemString = "C";
                break;
            case SatelliteSystem::IRNSS:
                systemString = "I";
                break;
            default:
                continue;
                break;
            }

            // Map for storing all RinexDatums for this SatID
            vector<RinexDatum> datumVec;

            string observationCodes = "CLDS";
            for (const auto& sig : systemSignalMap[systemString[0]]) {
                // Use correct frequencies for this signal
                const double wave = getWavelength(rsid.system, int(sig) - 48);
                const double freq = C_MPS / wave;

                // Calculations of all useful data
                double dop_freq = doppler3D(freq, robPos.getPos(), xvt.getPos(), robPos.getVel(), xvt.getVel());
                // cout << "Doppler: " << dop_freq << endl;
                // double range = (robPos.getPos() - xvt.getPos()).mag();
                double range = sat.velocity_covariance[0];
                // cout << "Range: " << range << endl;
                bool lossOfLock = true;
                double phase = range / wave;
                double phaseLocked = phase;
                if (lastPhaseLock.find(sid) != lastPhaseLock.end()) {
                    lossOfLock = false;
                    phaseLocked = lastPhaseLock[sid][sig];
                }
                newPhaseLock[sid][sig] = phaseLocked;
                double phaseIntegrated = phase - phaseLocked;
                // cout << "Phase modulo: " << phase << "\tlast: " << phaseLocked << "\tintegrated: " << phaseIntegrated << endl;
                // Calculated consts
                double signalStrength = (-635.64 * log(range) + 10754.07) - sat.position_covariance[0];
                // cout << "Signal strength: " << signalStrength << endl;

                for (const auto& code : observationCodes) {
                    RinexDatum rd;
                    switch (code)
                    {
                    case 'C':
                    case 'P':
                        rd.data = range;
                        break;
                    case 'D':
                        rd.data = dop_freq;
                        break;
                    case 'L':
                        rd.data = phaseIntegrated;
                        break;
                    case 'S':
                        rd.data = signalStrength;
                        break;
                    
                    default:
                        cerr << "Invalid datum code: " << code << endl;
                        break;
                    }
                    rd.lli = lossOfLock;
                    datumVec.push_back(rd);
                }
            }

            rinData.obs[rsid] = datumVec;
        }
        // cout << "Stored Data" << endl;
        rinData.numSVs = rinData.obs.size();
        rinStream << rinData;
        lastPhaseLock = newPhaseLock;

    };

    ros::Subscriber sub = nh.subscribe<gnss_info_msgs::SatellitesPositions>("visible_satellite_positions", 10, visibleSatsCB);


    auto robPosCB = [&robPos, &rinHead, &rinStream](const geometry_msgs::PoseConstPtr& msg) {

        if (robPos.health == Xvt::HealthStatus::Healthy) return;

        robPos.x[0] = msg->position.x;
        robPos.x[1] = msg->position.y;
        robPos.x[2] = msg->position.z;
        robPos.health = Xvt::HealthStatus::Healthy;

        rinHead.antennaPosition = robPos.getPos();
        rinHead.antennaDeltaHEN = Triple();

        rinStream << rinHead;
        cout << "POSITION CHANGED to: " << robPos.getPos() << endl;
    };

    ros::Subscriber subRobPos = nh.subscribe<geometry_msgs::Pose>("/robot_position_ecef", 10, robPosCB);

    cout << "ROS Spin" << endl;

   ros::spin();
}
