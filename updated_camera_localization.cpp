#include "updated_camera_localization.hpp"
#include <iostream>
#include <fstream>
#include <chrono>
#include <ctime>
#include <iomanip>

std::string getTimestamp() {
    auto now = std::chrono::system_clock::now();
    auto in_time_t = std::chrono::system_clock::to_time_t(now);
    
    std::stringstream ss;
    ss << std::put_time(std::localtime(&in_time_t), "%Y-%m-%d %X");
    return ss.str();
}

int main() {
    std::string path = "/dev/v4l/by-id/usb-Arducam_Technology_Co.__Ltd._Arducam_OV9281_USB_Camera_UC762-video-index0";
    Localizer arducam(path, 0.096);

    // --- SETUP YOUR FIELD HERE ---
    // format: id, x, y, z, roll, pitch, yaw
    arducam.addTagToField(0,  0.0,   -1.553, 0.0, 0.0, 0.0, 0.0);
    arducam.addTagToField(1,  0.437, -1.553, 0.0, 0.0, 0.0, 0.0);
    arducam.addTagToField(2, -0.359, -1.553, 0.0, 0.0, 0.0, 0.0);

    std::ofstream csv_file("localization_log.csv", std::ios::app);
    // Added Roll and Pitch to the CSV header
    csv_file << "Timestamp,TagID,X,Y,Z,Roll,Pitch,Yaw\n";

    printf("Logging started. Press 'q' to stop.\n");

    while (true) {
        auto poses = arducam.update(); 
        std::string ts = getTimestamp();

        if (!poses.empty()) {
            const auto& p = poses[0]; 
            // Updated print statement to reflect full 3D orientation
            printf("FUSED CAM GLOBAL POS -> X:%.2fm Y:%.2fm Z:%.2fm | R:%.1f° P:%.1f° Y:%.1f°\n", 
                    p.x, p.y, p.z, p.roll, p.pitch, p.yaw);
            
            csv_file << ts << "," 
                     << p.id << ","  
                     << p.x << "," 
                     << p.y << "," 
                     << p.z << "," 
                     << p.roll << ","
                     << p.pitch << ","
                     << p.yaw << "\n";
        }
        csv_file.flush();

        if (cv::waitKey(1) == 'q') break;
    }
    csv_file.close();

    return 0;
}