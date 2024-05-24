// SPDX-License-Identifier: BSD-3-Clause
// SPDX-FileCopyrightText: Czech Technical University in Prague

#include <ctime>
#include <functional>

#include <gnss_info/DateTime.h>
#include <ros/time.h>

namespace gnss_info
{

DateTime::DateTime(const ros::Time& time)
{
    const time_t nowSec = time.sec;
    const auto t = *std::gmtime(&nowSec);
    this->year = t.tm_year + 1900;  // struct tm year is relative to year 1900
    this->month = t.tm_mon;
    this->mday = t.tm_mday;
    this->yday = t.tm_yday + 1;
    this->hour = t.tm_hour;
    this->min = t.tm_min;
    this->sec = t.tm_sec;
}

DateTime::DateTime(uint16_t year, uint8_t month, uint8_t mday, uint16_t yday, uint8_t hour, uint8_t min, uint8_t sec):
    year(year), month(month), mday(mday), yday(yday), hour(hour), min(min), sec(sec)
{
}

DateTime::operator ros::Time() const
{
    tm start{};
    start.tm_year = this->year - 1900;
    start.tm_yday = this->yday - 1;
    start.tm_hour = this->hour;
    start.tm_min = this->min;
    start.tm_sec = this->sec;
    return ros::Time(std::mktime(&start), 0);
}

bool DateTime::operator==(const DateTime& other) const
{
    return this->year == other.year && this->yday == other.yday && this->hour == other.hour && this->min == other.min && this->sec == other.sec;
}

bool DateTime::operator>(const DateTime& other) const
{
    if (this->year != other.year) return this->year > other.year;
    if (this->yday != other.yday) return this->yday > other.yday;
    if (this->hour != other.hour) return this->hour > other.hour;
    if (this->min != other.min) return this->min > other.min;
    return this->sec > other.sec;
}

// bool DateTime::operator<(const DateTime& other) const
// {
//     return other > this;
// }

DateTime DateTime::operator+(const long seconds) {
    // using namespace std::chrono;

    // Build a tm struct to use mktime
    std::tm timeinfo = {};
    timeinfo.tm_year = this->year - 1900; // tm_year is years since 1900
    timeinfo.tm_mon = this->month - 1;    // tm_mon is months since January [0-11]
    timeinfo.tm_mday = this->mday;
    timeinfo.tm_yday = this->yday - 1;
    timeinfo.tm_hour = this->hour;
    timeinfo.tm_min = this->min;
    timeinfo.tm_sec = this->sec;

    std::cout << "timeinfo: " << timeinfo.tm_yday << std::endl;

    // Convert to time_t and add seconds
    time_t rawtime = std::mktime(&timeinfo);
    rawtime += seconds;

    // Convert back to tm struct
    // localtime_r(&rawtime, &timeinfo);
    const auto t = *std::gmtime(&rawtime);

    std::cout << "timeinfo: " << t.tm_yday << std::endl;


    // Convert back to DateTime
    return DateTime{
        static_cast<uint16_t>(t.tm_year + 1900),
        static_cast<uint8_t>(t.tm_mon + 1),
        static_cast<uint8_t>(t.tm_mday),
        static_cast<uint16_t>(t.tm_yday + 1), // This may be incorrect after date manipulation
        static_cast<uint8_t>(t.tm_hour),
        static_cast<uint8_t>(t.tm_min),
        static_cast<uint8_t>(t.tm_sec)
    };
}

}