#include "updated_camera_localization.hpp"
#include <iostream>
#include <fstream>
#include <chrono>
#include <ctime>
#include <iomanip>
// Include the new JSON library
#include <nlohmann/json.hpp>
using json = nlohmann::json;

std::string getTimestamp() {
    auto now = std::chrono::system_clock::now();
    auto in_time_t = std::chrono::system_clock::to_time_t(now);
    std::tm bt{};
    
    // Windows-safe version of localtime 
    localtime_s(&bt, &in_time_t); 
    
    std::stringstream ss;
    ss << std::put_time(&bt, "%Y-%m-%d %X");
    return ss.str();
}

int main() {
    // Windows uses integer indices for cameras 
    int camera_index = 1; 
    Localizer arducam(camera_index, 0.096);


    std::ifstream file("field.json"); 
    if (file.is_open()) {
        try {
            json data = json::parse(file);
            for (const auto& tag : data["tags"]) {
                arducam.addTagToField(
                    tag["id"], tag["x"], tag["y"], tag["z"], 
                    tag["roll"], tag["pitch"], tag["yaw"]
                );
                std::cout << "Loaded Tag ID: " << tag["id"] << std::endl;
            }
        } catch (json::parse_error& e) {
            std::cerr << "JSON Parse Error: " << e.what() << std::endl;
        }
    } else {
        std::cerr << "WARNING: Could not open field.json! No tags loaded." << std::endl;
    }

    std::ofstream csv_file("localization_log.csv", std::ios::app);
    csv_file << "Timestamp,TagID,X,Y,Z,Roll,Pitch,Yaw\n";

    printf("Logging started. Press 'q' in the window to stop.\n");

    while (true) {
        auto poses = arducam.update(); 
        std::string ts = getTimestamp();

        if (!poses.empty()) {
            const auto& p = poses[0]; 
            printf("FUSED CAM GLOBAL POS -> X:%.2fm Y:%.2fm Z:%.2fm | R:%.1f P:%.1f Y:%.1f\n", 
                    p.x, p.y, p.z, p.roll, p.pitch, p.yaw);
            
            csv_file << ts << "," << p.id << "," << p.x << "," << p.y << "," 
                     << p.z << "," << p.roll << "," << p.pitch << "," << p.yaw << "\n";
        }
        csv_file.flush();

        if (cv::waitKey(1) == 'q') break;
    }
    csv_file.close();
    return 0;
}