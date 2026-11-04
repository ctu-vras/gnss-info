// SPDX-License-Identifier: BSD-3-Clause
// SPDX-FileCopyrightText: Czech Technical University in Prague

#pragma once

#include <list>
#include <memory>
#include <string>
#include <unordered_map>

#include <gnsstk/NavData.hpp>
#include <gnsstk/NavDataFactoryWithStoreFile.hpp>
#include <gnsstk/NavLibrary.hpp>
#include <gnsstk/OrbitData.hpp>

#include <gnss_info_msgs/SatelliteInfo.h>

#include "tle.h"  // NOLINT

namespace gnsstk
{

class TLEOrbitData : public OrbitData
{
public:
    explicit TLEOrbitData(const tled_t& tle);
    bool isSameData(const NavDataPtr& right) const override;
    std::list<std::string> compare(const NavDataPtr& right) const override;
    NavDataPtr clone() const override;
    bool validate() const override;
    bool getXvt(const CommonTime& when, Xvt& xvt, const ObsID& oid) override;

private:
    tled_t tle;
};

class TLENavDataFactory : public NavDataFactoryWithStoreFile
{
public:
    TLENavDataFactory();
    static void addSatelliteInfo(const std::unordered_map<uint32_t, gnss_info_msgs::SatelliteInfo>& satelliteInfo);
    bool loadIntoMap(const std::string& filename, NavMessageMap& navMap, NavNearMessageMap& navNearMap,
                     OffsetCvtMap& ofsMap) override;
    bool process(const std::string& filename, NavDataFactoryCallback& cb) override;
    std::string getFactoryFormats() const override;
    bool convertToOrbit(const tled_t& navIn, std::shared_ptr<TLEOrbitData>& navOut);

protected:
    static std::unordered_map<uint32_t, gnss_info_msgs::SatelliteInfo> satelliteInfo;
};

}
