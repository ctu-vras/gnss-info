// SPDX-License-Identifier: BSD-3-Clause
// SPDX-FileCopyrightText: Czech Technical University in Prague

#pragma once

#include <functional>

#include <ros/time.h>

namespace gnss_info
{

/**
 * \brief Object that can be used as an index into an ftp server to download hourly data.
 */
struct DateTime
{
    uint16_t year;  //!< Year.
    uint8_t month;  //!< Month [0-11].
    uint8_t mday;   //!< Day of month [1-31].
    uint16_t yday;  //!< Day of year (starting with 1)[1-365].
    uint8_t hour;  //!< Hour [0-23].
    uint8_t min;  //!< Minutes [0-59].
    uint8_t sec;  //!< Seconds [0-59].

    /**
     * \brief Create an entry for the given time.
     * \param[in] time The time to create the entry for.
     */
    explicit DateTime(const ros::Time& time);

    /**
     * \brief Directly create an entry for the given hour.
     * \param[in] year The year to represent.
     * \param[in] month The month to represent (0-11).
     * \param[in] mday The day of month to represent (1-31).
     * \param[in] yday The day of year to represent (starting with 1).
     * \param[in] hour The hour to represent (0-23).
     * \param[in] min The minute to represent (0-59).
     * \param[in] sec The second to represent (0-59).
     */
    DateTime(uint16_t year, uint8_t month, uint8_t mday, uint16_t yday, uint8_t hour, uint8_t min, uint8_t sec);

    /**
     * \brief Convert the index to a representative ROS Time.
     */
    explicit operator ros::Time() const;

    /**
     * \brief Compare with another index.
     * \param[in] other The other index to compare.
     * \return Whether this index represents the same day.
     */
    bool operator==(const DateTime& other) const;

    /**
     * \brief Compare with another index.
     * \param[in] other The other index to compare.
     * \return Whether this index represents more future time.
     */
    bool operator>(const DateTime& other) const;

    /**
     * \brief Compare with another index.
     * \param[in] other The other index to compare.
     * \return Whether this index represents more past time.
     */
    // bool operator<(const DateTime& other) const;

    /**
     * \brief Add seconds to this time index.
     * \param[in] seconds Number of seconds to add.
     * \return new struct with added seconds.
     */
    DateTime operator+(const long seconds);


    std::string toString() const {
        std::stringstream stream;
        stream << std::setfill('0')
               << std::setw(4) << year << "-"  // Year with 4 digits
               << std::setw(2) << static_cast<int>(month+1) << "-"  // Month with 2 digits
               << std::setw(2) << static_cast<int>(mday) << " ("  // Day of month with 2 digits
               << std::setw(3) << yday << ") "   // Day of year with 3 digits
               << std::setw(2) << static_cast<int>(hour) << ":"  // Hour with 2 digits
               << std::setw(2) << static_cast<int>(min) << ":"   // Minute with 2 digits
               << std::setw(2) << static_cast<int>(sec);         // Second with 2 digits
        return stream.str();
    }

};

    inline std::ostream& operator<<(std::ostream& s, const DateTime& dt)
    {
        s << dt.toString();
        return s;
    }

}