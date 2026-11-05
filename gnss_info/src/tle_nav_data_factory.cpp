// SPDX-License-Identifier: BSD-3-Clause
// SPDX-FileCopyrightText: Czech Technical University in Prague

#include <ctime>
#include <list>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <gnsstk/NavData.hpp>
#include <gnsstk/NavDataFactoryStoreCallback.hpp>
#include <gnsstk/NavDataFactoryWithStoreFile.hpp>
#include <gnsstk/NavLibrary.hpp>
#include <gnsstk/OrbitData.hpp>
#include <gnsstk/Position.hpp>

#include <cras_cpp_common/string_utils.hpp>
#include <gnss_info/cache.h>
#include <gnss_info/cache_index.h>
#include <gnss_info/vras_satdb_datasource.h>
#include <gnss_info_msgs/Enums.h>
#include <gnss_info_msgs/SatelliteInfo.h>
#include <gnsstk_ros/constellations.h>
#include <gnsstk_ros/time.h>
#include <ros/console.h>

#include "tle.h"  // NOLINT
#include "tle_nav_data_factory.h"  // NOLINT

namespace gnsstk
{

TLEOrbitData::TLEOrbitData(const tled_t& tle) : tle(tle)
{
}

bool TLEOrbitData::isSameData(const NavDataPtr& right) const
{
    const auto rhs = std::dynamic_pointer_cast<TLEOrbitData>(right);
    if (rhs == nullptr)
        return false;

    return NavData::isSameData(right) &&
        this->tle.name == rhs->tle.name &&
        this->tle.alias == rhs->tle.alias &&
        this->tle.satno == rhs->tle.satno &&
        this->tle.satclass == rhs->tle.satclass &&
        this->tle.desig == rhs->tle.desig &&
        this->tle.epoch.sec == rhs->tle.epoch.sec &&
        this->tle.epoch.time == rhs->tle.epoch.time &&
        this->tle.ndot == rhs->tle.ndot &&
        this->tle.nddot == rhs->tle.nddot &&
        this->tle.bstar == rhs->tle.bstar &&
        this->tle.etype == rhs->tle.etype &&
        this->tle.eleno == rhs->tle.eleno &&
        this->tle.inc == rhs->tle.inc &&
        this->tle.OMG == rhs->tle.OMG &&
        this->tle.ecc == rhs->tle.ecc &&
        this->tle.omg == rhs->tle.omg &&
        this->tle.M == rhs->tle.M &&
        this->tle.n == rhs->tle.n &&
        this->tle.rev == rhs->tle.rev;
}

std::list<std::string> TLEOrbitData::compare(const NavDataPtr& right) const
{
    auto res = NavData::compare(right);
    const auto rhs = std::dynamic_pointer_cast<TLEOrbitData>(right);
    if (rhs == nullptr)
    {
        res.emplace_back("CLASS");
        return res;
    }

    if (strcmp(this->tle.name, rhs->tle.name) != 0)
        res.emplace_back("name");
    if (strcmp(this->tle.alias, rhs->tle.alias) != 0)
        res.emplace_back("alias");
    if (strcmp(this->tle.satno, rhs->tle.satno) != 0)
        res.emplace_back("satno");
    if (this->tle.satclass != rhs->tle.satclass)
        res.emplace_back("satclass");
    if (strcmp(this->tle.desig, rhs->tle.desig) != 0)
        res.emplace_back("desig");
    if (this->tle.epoch.sec != rhs->tle.epoch.sec || this->tle.epoch.time != rhs->tle.epoch.time)
        res.emplace_back("epoch");
    if (this->tle.ndot != rhs->tle.ndot)
        res.emplace_back("ndot");
    if (this->tle.nddot != rhs->tle.nddot)
        res.emplace_back("nddot");
    if (this->tle.bstar != rhs->tle.bstar)
        res.emplace_back("bstar");
    if (this->tle.etype != rhs->tle.etype)
        res.emplace_back("etype");
    if (this->tle.eleno != rhs->tle.eleno)
        res.emplace_back("eleno");
    if (this->tle.inc != rhs->tle.inc)
        res.emplace_back("inc");
    if (this->tle.OMG != rhs->tle.OMG)
        res.emplace_back("OMG");
    if (this->tle.ecc != rhs->tle.ecc)
        res.emplace_back("ecc");
    if (this->tle.omg != rhs->tle.omg)
        res.emplace_back("omg");
    if (this->tle.M != rhs->tle.M)
        res.emplace_back("M");
    if (this->tle.n != rhs->tle.n)
        res.emplace_back("n");
    if (this->tle.rev != rhs->tle.rev)
        res.emplace_back("rev");

    return res;
}

NavDataPtr TLEOrbitData::clone() const
{
    return std::make_shared<TLEOrbitData>(this->tle);
}

bool TLEOrbitData::validate() const
{
    return true;
}

bool TLEOrbitData::getXvt(const CommonTime& when, Xvt& xvt, const ObsID& oid)
{
    const tle_t tleList{1, 1, &this->tle};

    double rs[6];
    const auto rosWhen = gnsstk_ros::convert(when);
    gtime_t gtime {rosWhen.sec, rosWhen.nsec * 1e-9};
    if (!tle_pos(utc2gpst(gtime), "", this->tle.satno, "", &tleList, nullptr, rs))
    {
        ROS_WARN_THROTTLE(1.0, "Failed to compute ECEF position of satellite %s (%s) at time %s.",
                          this->tle.satno, this->tle.name, cras::to_string(rosWhen).c_str());
        return false;
    }

    Position pos {rs, Position::CoordinateSystem::Cartesian};
    if (pos.radius() < pos.radiusEarth())
    {
        ROS_WARN_THROTTLE(1.0, "Invalid satellite position. Satellite %s (%s) is underground at time %s!",
                          this->tle.satno, this->tle.name, cras::to_string(rosWhen).c_str());
        return false;
    }

    xvt.x = Triple(rs[0], rs[1], rs[2]);
    xvt.v = Triple(rs[3], rs[4], rs[5]);
    xvt.frame = RefFrameRlz::WGS84G0;
    xvt.health = Xvt::Healthy;

    return true;
}

TLENavDataFactory::TLENavDataFactory()
{
    const ObsID obs {ObservationType::NavMsg, CarrierBand::Any, TrackingCode::Any};
    for (const auto& satSystem : SatelliteSystemIterator())
        this->supportedSignals.insert(NavSignalID(satSystem, obs, NavType::Any));
}

void TLENavDataFactory::addSatelliteInfo(
    const std::unordered_map<uint32_t, gnss_info_msgs::SatelliteInfo>& satelliteInfo)
{
    TLENavDataFactory::satelliteInfo.insert(satelliteInfo.begin(), satelliteInfo.end());
}

bool TLENavDataFactory::loadIntoMap(
    const std::string& filename, NavMessageMap& navMap, NavNearMessageMap& navNearMap, OffsetCvtMap& ofsMap)
{
    NavDataFactoryStoreCallback cb(this, navMap, navNearMap, ofsMap);
    return this->process(filename, cb);
}

bool TLENavDataFactory::process(const std::string& filename, NavDataFactoryCallback& cb)
{
    if (!this->procNavTypes.empty() && this->procNavTypes.count(NavMessageType::Almanac) == 0)
        return true;

    if (this->navValidity == NavValidityType::InvalidOnly)
        return true;

    tle_t tles{};
    if (!tle_read(filename.c_str(), &tles))
    {
        ROS_ERROR("Failed reading TLE file %s.", filename.c_str());
        return false;
    }

    const std::vector<tled_t> tlesVec(tles.data, tles.data + tles.n);
    std::free(tles.data);

    for (const auto& tle : tlesVec)
    {
        std::shared_ptr<TLEOrbitData> alm;
        if (!this->convertToOrbit(tle, alm))
            return false;
        if (alm != nullptr && !cb.process(alm))
            return false;
    }

    return true;
}

std::string TLENavDataFactory::getFactoryFormats() const
{
    if (this->procNavTypes.empty() || this->procNavTypes.count(NavMessageType::Almanac) > 0)
        return "TLE";
    return "";
}

bool TLENavDataFactory::convertToOrbit(const tled_t& navIn, std::shared_ptr<TLEOrbitData>& navOut)
{
    try
    {
        // Remove leading zeros from satno, otherwise it would be interpreted as octal.
        auto satno = std::string(navIn.satno);
        while (!satno.empty() && satno[0] == '0')
            satno = satno.substr(1);
        const auto satcatID = cras::parseUInt32(satno);
        if (TLENavDataFactory::satelliteInfo.find(satcatID) == TLENavDataFactory::satelliteInfo.cend())
            return true;

        const auto& info = TLENavDataFactory::satelliteInfo[satcatID];
        const auto satId = gnsstk_ros::satelliteInfoToSatID(info);
        if (!satId.has_value())
            return false;

        navOut = std::make_shared<TLEOrbitData>(navIn);
        navOut->signal.sat = navOut->signal.xmitSat = *satId;
        navOut->signal.system = satId->system;
        navOut->signal.obs = ObsID(ObservationType::NavMsg, CarrierBand::Any, TrackingCode::Any);
        navOut->signal.nav = NavType::Any;
        navOut->signal.messageType = NavMessageType::Almanac;
        ros::Time epoch(navIn.epoch.time, static_cast<uint32_t>(navIn.epoch.sec * 1e9));
        navOut->timeStamp = gnsstk_ros::convert(epoch);

        return true;
    }
    catch (const std::invalid_argument&)
    {
        return false;
    }
}

std::unordered_map<uint32_t, gnss_info_msgs::SatelliteInfo> TLENavDataFactory::satelliteInfo;

}
