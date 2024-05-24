
#include "gnss_info/RinexDownloader.h"
#include <curl/curl.h>
#include <zlib.h>
#include <iostream>
#include <fstream>
#include <vector>

namespace gnss_info
{

// Callback function for writing data received by curl
size_t write_data(void *ptr, size_t size, size_t nmemb, void *stream) {
    std::vector<unsigned char>* receiveBuffer = (std::vector<unsigned char>*)stream;
    receiveBuffer->insert(receiveBuffer->end(), (unsigned char*)ptr, (unsigned char*)ptr + size * nmemb);
    return size * nmemb;
}

bool RinexDownloader::downloadFile(const std::string& url, const std::string& outputPath) {
    CURL *curl;
    CURLcode res;
    curl = curl_easy_init();
    if (curl) {
        std::vector<unsigned char> receiveBuffer;

        curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
        curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, write_data);
        curl_easy_setopt(curl, CURLOPT_WRITEDATA, &receiveBuffer);
        curl_easy_setopt(curl, CURLOPT_FOLLOWLOCATION, 1L);

        res = curl_easy_perform(curl);
        if (res != CURLE_OK) {
            fprintf(stderr, "curl_easy_perform() failed: %s\n", curl_easy_strerror(res));
            curl_easy_cleanup(curl);
            return false;
        }

        std::ofstream file(outputPath, std::ios::out | std::ios::binary);
        if (file.is_open()) {
            file.write((const char*)&receiveBuffer[0], receiveBuffer.size());
            file.close();
        }

        curl_easy_cleanup(curl);
        return true;
    }
    return false;
}

bool RinexDownloader::decompressFile(const std::string& inputPath, const std::string& outputPath) {
    gzFile inFile = gzopen(inputPath.c_str(), "rb");
    if (!inFile) {
        std::cerr << "Could not open file for reading: " << inputPath << std::endl;
        return false;
    }

    std::ofstream outFile(outputPath, std::ios::out | std::ios::binary);
    if (!outFile.is_open()) {
        gzclose(inFile);
        std::cerr << "Could not open file for writing: " << outputPath << std::endl;
        return false;
    }

    char buffer[128];
    int num_read = 0;
    while ((num_read = gzread(inFile, buffer, sizeof(buffer))) > 0) {
        outFile.write(buffer, num_read);
    }

    gzclose(inFile);
    outFile.close();
    return true;
}

}