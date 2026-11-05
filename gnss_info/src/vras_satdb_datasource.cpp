// SPDX-License-Identifier: BSD-3-Clause
// SPDX-FileCopyrightText: Czech Technical University in Prague

#include <ctime>
#include <experimental/filesystem>
#include <fstream>
#include <list>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include <gnsstk/MultiFormatNavDataFactory.hpp>
#include <gnsstk/NavLibrary.hpp>
#include <gnsstk/Position.hpp>

#include <cras_cpp_common/expected.hpp>
#include <cras_cpp_common/string_utils.hpp>
#include <gnss_info/cache.h>
#include <gnss_info/cache_index.h>
#include <gnss_info/nav_library_data_source.h>
#include <gnss_info/vras_satdb_datasource.h>
#include <gnss_info_msgs/Enums.h>
#include <gnss_info_msgs/SatelliteInfo.h>
#include <gnsstk_ros/constellations.h>
#include <ros/ros.h>

#include "tle.h"  // NOLINT
#include "tle_nav_data_factory.h"  // NOLINT

namespace fs = std::experimental::filesystem;

namespace gnss_info
{

struct VrasSatdbDataSourcePrivate
{
    std::pair<ros::Time, ros::Time> timeRange;
    std::unordered_set<std::string> constellations;
    std::unordered_set<DayIndex> loadedDays;

    std::string urlFormat {"https://satdb.hlix.eu/api/download/?satellite-name=%s&"
                           "start-date=%s&end-date=%s&before=3&after=3&format=tle"};

    size_t maxDownloadDays {1000u};
    fs::path cacheDir;

    std::unordered_map<std::string, std::string> satdbConstellations {
        {gnss_info_msgs::Enums::CONSTELLATION_GPS, "NAVSTAR"},
        {gnss_info_msgs::Enums::CONSTELLATION_GALILEO, "GSAT0"},
        {gnss_info_msgs::Enums::CONSTELLATION_BEIDOU, "BEIDOU"},
        {gnss_info_msgs::Enums::CONSTELLATION_GLONASS, "COSMOS"},
        {gnss_info_msgs::Enums::CONSTELLATION_NAVIC, "IRNSS"},
        {gnss_info_msgs::Enums::CONSTELLATION_QZSS, "QZS"},
    };

    fs::path getCacheFile(const DayIndex& day) const;
    cras::expected<bool, std::string> download(const DayIndex& day);
};

namespace
{

// Checks whether the cache file exists and actually contains some TLE data.
bool isCacheValid(const fs::path& file)
{
    if (!isCacheFileValid(file))
        return false;

    std::ifstream inFile(file.c_str());
    for (std::string line; std::getline(inFile, line);)
        if (line.size() > 1 && line[0] == '1' && line[1] == ' ')
            return true;
    return false;
}

}

fs::path VrasSatdbDataSourcePrivate::getCacheFile(const DayIndex& day) const
{
    const auto filename = cras::format("vras_satdb_%04u%02u%02u.tle", day.year, day.month, day.day);
    return this->cacheDir / filename;
}

cras::expected<bool, std::string> VrasSatdbDataSourcePrivate::download(const DayIndex& day)
{
    const auto startDate = cras::format("%04u-%02u-%02u", day.year, day.month, day.day);
    const DayIndex endDay(static_cast<ros::Time>(day) + ros::Duration::DAY);
    const auto endDate = cras::format("%04u-%02u-%02u", endDay.year, endDay.month, endDay.day);

    const auto cacheFile = this->getCacheFile(day);
    if (isCacheValid(cacheFile))
        return true;
    if (fs::exists(cacheFile))
    {
        ROS_ERROR("Cache file %s does not contain any TLE data, the file is going to be downloaded again.",
                  cacheFile.c_str());
        fs::remove(cacheFile);
    }

    std::stringstream ss;
    size_t numSatellites {0u};
    for (const auto& constallationAndPrefix : this->satdbConstellations)
    {
        const auto& prefix = constallationAndPrefix.second;
        const auto url = cras::format(this->urlFormat, prefix.c_str(), startDate.c_str(), endDate.c_str());
        ROS_INFO("Downloading orbits from %s.", url.c_str());
        auto maybeReadBuffer = gnss_info::download(url);

        if (!maybeReadBuffer.has_value())
            return cras::make_unexpected(maybeReadBuffer.error());

        auto& readBuffer = *maybeReadBuffer;
        for (std::string line; std::getline(readBuffer, line);)
        {
            // the line separator is eaten by getline() and has to be restored, otherwise the whole file would end up
            // on a single line and would not be parseable
            ss << line << std::endl;
            // increase the number of satellites on each TLE line starting with '1 '
            if (line.size() > 1 && line[0] == '1' && line[1] == ' ')
                numSatellites++;
        }
    }

    if (numSatellites == 0)
        return cras::make_unexpected("Determining satellite orbits failed.");

    try
    {
        std::ofstream outFile;
        outFile.open(cacheFile.c_str());
        outFile << ss.rdbuf();
    }
    catch (const std::exception& e)
    {
        return cras::make_unexpected(e.what());
    }

    ROS_DEBUG("Saved orbits to %s.", cacheFile.c_str());
    return true;
}

VrasSatdbDataSource::VrasSatdbDataSource(
    const std::unordered_map<uint32_t, gnss_info_msgs::SatelliteInfo>& satelliteInfo) :
        data(new VrasSatdbDataSourcePrivate)
{
    this->data->timeRange = std::make_pair(static_cast<ros::Time>(DayIndex(2025, 1, 1)), ros::Time::MAX);

    this->data->constellations =
    {
        gnss_info_msgs::Enums::CONSTELLATION_GPS,
        gnss_info_msgs::Enums::CONSTELLATION_GLONASS,
        gnss_info_msgs::Enums::CONSTELLATION_GALILEO,
        gnss_info_msgs::Enums::CONSTELLATION_BEIDOU,
    };

    this->data->cacheDir = getCacheDir();

    gnsstk::TLENavDataFactory::addSatelliteInfo(satelliteInfo);
    static auto registered {false};
    if (!registered)
    {
        gnsstk::NavDataFactoryPtr factory = std::make_shared<gnsstk::TLENavDataFactory>();
        gnsstk::MultiFormatNavDataFactory::addFactory(factory);
        registered = true;
    }
}

VrasSatdbDataSource::~VrasSatdbDataSource() = default;

std::pair<ros::Time, ros::Time> VrasSatdbDataSource::getTimeRange() const
{
    return this->data->timeRange;
}

std::unordered_set<std::string> VrasSatdbDataSource::getConstellations() const
{
    return this->data->constellations;
}

bool VrasSatdbDataSource::load(const ros::Time& time, const DataSourceLoadCb& cb)
{
    return this->load(time, time + ros::Duration::DAY, cb);
}

bool VrasSatdbDataSource::load(const ros::Time& startTime, const ros::Time& endTime, const DataSourceLoadCb& cb)
{
    auto endTime2 = endTime;
    if (endTime == ros::Time::MAX || (endTime - startTime) < ros::Duration::DAY)
        endTime2 = startTime + ros::Duration::DAY;

    std::list<DayIndex> days;
    for (auto time = startTime; time <= endTime2; time += ros::Duration::DAY)
        days.emplace_back(time);
    days.remove_if([this](const auto& day) {return this->data->loadedDays.count(day) > 0;});

    if (days.empty())
        return true;

    const auto numDays = days.size();
    if (numDays > 2 * this->data->maxDownloadDays)
    {
        ROS_ERROR("Not loading %zu orbits, it is too much.", numDays);
        return false;
    }

    size_t numToDownload {0u};
    for (const auto& day : days)
    {
        const auto file = this->data->getCacheFile(day);
        if (!isCacheValid(file))
            numToDownload++;
    }

    if (numToDownload > this->data->maxDownloadDays)
    {
        ROS_ERROR("Not downloading %zu orbits, it is too much.", numToDownload);
        return false;
    }

    if (numToDownload > 0)
    {
        const auto logLevel = (numToDownload < 10 ? ros::console::levels::Info : (
            numToDownload < 365 ? ros::console::levels::Warn : ros::console::levels::Error));
        ROS_LOG(logLevel, ROSCONSOLE_DEFAULT_NAME, "Satellite orbits for %zu day(s) are about to be downloaded.",
                numToDownload);
    }
    else
    {
        const auto logLevel = (numDays < 10 ? ros::console::levels::Info : (
            numDays < 365 ? ros::console::levels::Warn : ros::console::levels::Error));
        ROS_LOG(logLevel, ROSCONSOLE_DEFAULT_NAME, "Satellite orbits for %zu day(s) are about to be loaded.",
                numDays);
    }

    auto hadError {false};
    size_t numLoaded {0u};
    for (const auto& day : days)
    {
        const auto file = this->data->getCacheFile(day);
        if (!isCacheValid(file))
        {
            const auto maybeDownloaded = this->data->download(day);
            if (!maybeDownloaded.has_value())
            {
                ROS_ERROR("%s", maybeDownloaded.error().c_str());
                hadError = true;
                continue;
            }
        }

        if (!cb(file.string()))
        {
            ROS_ERROR("Error processing TLE data file %s.", file.c_str());
            hadError = true;
            continue;
        }

        numLoaded++;
        this->data->loadedDays.insert(day);
    }

    ROS_INFO("Successfully loaded orbits for %zu days.", numLoaded);
    return !hadError;
}

bool VrasSatdbDataSource::isPrecise() const
{
    return false;
}

bool VrasSatdbDataSource::isApproximate() const
{
    return true;
}

std::string VrasSatdbDataSource::getName() const
{
    return "CTU VRAS Satellite DB";
}

}
