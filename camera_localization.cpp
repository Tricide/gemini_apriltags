#include "camera_localization.hpp"
#include <iostream>

int main() {
    std::string path = "/dev/v4l/by-id/usb-Arducam_Technology_Co.__Ltd._Arducam_OV9281_USB_Camera_UC762-video-index0";
    
    // Initialize for a 10cm tag
    Localizer arducam(path, 0.096);

    while (true) {
        auto poses = arducam.update();

        for (const auto& p : poses) {
            printf("Tag [%d] -> Cam Pos: X:%.2fm Y:%.2fm Z:%.2fm | Yaw:%.1f°\n", 
                    p.id, p.x, p.y, p.z, p.yaw);
        }

        // Add a small delay or check for 'q' to exit
        if (cv::waitKey(1) == 'q') break;
    }

    return 0;
}