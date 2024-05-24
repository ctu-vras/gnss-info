#pragma once

#include <string>

namespace gnss_info
{

class RinexDownloader {
public:
    static bool downloadFile(const std::string& url, const std::string& outputPath);
    static bool decompressFile(const std::string& inputPath, const std::string& outputPath);
};
}