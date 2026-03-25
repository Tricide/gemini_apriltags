#include <iostream>
#include <opencv2/opencv.hpp>
#include <string>

extern "C" {
    #include "apriltag.h"
    #include "tagStandard41h12.h" // Updated header
    #include "apriltag_pose.h"
}

int main() {
    // 1. Initialize Detector with Tag41h12
    apriltag_family_t *tf = tagStandard41h12_create(); // Updated function
    apriltag_detector_t *td = apriltag_detector_create();
    apriltag_detector_add_family(td, tf);

    std::string camera_path = "/dev/v4l/by-id/usb-Arducam_Technology_Co.__Ltd._Arducam_OV9281_USB_Camera_UC762-video-index0";
    cv::VideoCapture cap(camera_path, cv::CAP_V4L);

    if (!cap.isOpened()) {
        std::cerr << "Error: Could not open Arducam" << std::endl;
        return -1;
    }

    cap.set(cv::CAP_PROP_FRAME_WIDTH, 1280);
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, 800);

    apriltag_detection_info_t info;
    info.tagsize = 0.100; 
    info.fx = 910.0;      
    info.fy = 910.0;      
    info.cx = 640.0;      
    info.cy = 400.0;      

    cv::Mat frame, gray;
    while (true) {
        cap >> frame;
        if (frame.empty()) break;

        cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);

        image_u8_t im = { .width = gray.cols, .height = gray.rows, 
                          .stride = gray.cols, .buf = gray.data };

        zarray_t *detections = apriltag_detector_detect(td, &im);

        for (int i = 0; i < zarray_size(detections); i++) {
            apriltag_detection_t *det;
            zarray_get(detections, i, &det);

            info.det = det;
            apriltag_pose_t pose;
            estimate_tag_pose(&info, &pose);

            // Translation (meters)
            double x = pose.t->data[0];
            double y = pose.t->data[1];
            double z = pose.t->data[2];

            printf("ID: %d | X: %.2f Y: %.2f Z: %.2f (meters)\n", det->id, x, y, z);
            cv::circle(frame, cv::Point(det->c[0], det->c[1]), 5, cv::Scalar(0, 255, 0), -1);
        }

        apriltag_detections_destroy(detections);
        cv::imshow("Arducam Localization", frame);
        if (cv::waitKey(1) == 'q') break;
    }

    apriltag_detector_destroy(td);
    tagStandard41h12_destroy(tf); // Updated cleanup
    return 0;
}