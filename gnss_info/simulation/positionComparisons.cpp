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
#include <gnsstk/PRSolution.hpp>
#include <gnsstk/SimpleTropModel.hpp>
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

using namespace std;
using namespace gnsstk;

int main(int argc, char** argv)
{
    CommonTime::tsConv = std::make_shared<BasicTimeSystemConverter>();

    PRSolution prs;

    ros::Time time(1714476230);
    gnss_info::DateTime dt(time);
    cout << "DT: " << dt << endl;
    // cout << "DT+" << dt+100 << endl;

    CommonTime ct;
    ct.set(convertCalendarToJD(dt.year, dt.month+1, dt.mday),
        convertTimeToSOD(dt.hour, dt.min, dt.sec), 0.0, TimeSystem::GPS);
    vector<SatID> sats;
    sats.push_back(SatID(16, SatelliteSystem::GPS));
    sats.push_back(SatID(18, SatelliteSystem::GPS));
    sats.push_back(SatID(23, SatelliteSystem::GPS));
    sats.push_back(SatID(26, SatelliteSystem::GPS));
    sats.push_back(SatID(13, SatelliteSystem::Galileo));
    // sats.push_back(SatID(14, SatelliteSystem::Galileo));
    sats.push_back(SatID(21, SatelliteSystem::Galileo));
    sats.push_back(SatID(26, SatelliteSystem::Galileo));
    cout << "Sats ok" << endl;
    for (const auto& sat : sats) {
        cout << sat << endl;
    }

    vector<double> ranges;
    // Real ranges
    // ranges.push_back(20811605.347);
    // ranges.push_back(20837155.395);
    // ranges.push_back(22281244.441);
    // ranges.push_back(20990107.490);
    // ranges.push_back(24300676.499);
    // // ranges.push_back(25045197.864);
    // ranges.push_back(25097084.721);
    // ranges.push_back(23502129.162);
    // Sim ranges
    ranges.push_back(20767506.24200);
    ranges.push_back(20793058.43800);
    ranges.push_back(22237144.09500);
    ranges.push_back(20946004.36000);
    ranges.push_back(24256575.25700);
    // ranges.push_back(25045197.864);
    ranges.push_back(25052982.92600);
    ranges.push_back(23458031.08600);
    cout << "Ranges ok" << endl;
    for (const auto& r : ranges) {
        cout << r << endl;
    }

    NavLibrary navLib;
    NavDataFactoryPtr ndfp(make_shared<RinexNavDataFactory>());
    navLib.addFactory(ndfp);
    // if(!ndfp->addDataSource(decompressedOutputPath))
    if(!ndfp->addDataSource("/home/truhlvac/Desktop/cache_simulator/treePartial/BRDC00WRD_R_20241210000_01D_MN.rnx"))
    {
        cout << "Could not add data source" << endl;
        return 3;
    }
    cout << "NavLib ok" << endl;
    // navLib.dump(cout, DumpDetail::OneLine);

    Matrix matrix(7, 4, 0.0);
    cout << "Matrix ok" << endl;

    vector<SatelliteSystem> systems;
    systems.push_back(SatelliteSystem::GPS);
    systems.push_back(SatelliteSystem::Galileo);
    prs.allowedGNSS = systems;
    cout << "Systems ok" << endl;
    for (const auto& sys : prs.allowedGNSS) {
        cout << convertSatelliteSystemToString(sys) << endl;
    }

    int ret = prs.PreparePRSolution(ct, sats, ranges, navLib, matrix);
    cout << ret << endl;
    cout << "Prepare solution: " << endl;
    for (int r = 0; r < matrix.rows(); r++) {
        for (int c = 0; c < matrix.cols(); c++) {
            cout << matrix(r, c) << "\t";
        }
        cout << "\n";
    }

    Matrix<double> mat(0,0,0.0);
    cout << "Mat: " << mat.rows() << endl;
    int iters = 100000;
    double limit = 1.0;
    Vector<double> residsOut;
    Vector<double> slopesOut;
    SimpleTropModel trop;
    int retSol = prs.SimplePRSolution(ct, sats, matrix, mat, &trop, iters, limit, residsOut, slopesOut);
    cout << retSol << "\titers: " << iters << "\tlimit: " << limit << endl;
    cout << "Resids: " << residsOut << endl;

    Vector<double> solution = prs.Solution;
    Matrix<double> covariance = prs.Covariance;
    cout << std::setprecision(std::numeric_limits<double>::digits10 + 1);
    cout << "Solution: " << prs.isValid() << "\n" << solution << endl;
    cout << "Covariance:\n" <<  covariance << endl;
}

