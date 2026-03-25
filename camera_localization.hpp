#ifndef LOCALIZER_HPP
#define LOCALIZER_HPP

#include <opencv2/opencv.hpp>
#include <vector>

extern "C" {
    #include "apriltag.h"
    #include "tag41h12.h"
    #include "apriltag_pose.h"
}

struct CameraPose {
    int id;
    double x, y, z;      // Meters
    double yaw, pitch, roll; // Degrees
};

class Localizer {
public:
    Localizer(std::string device_path, double tag_size_m) {
        // Initialize AprilTag 41h12
        tf = tag41h12_create();
        td = apriltag_detector_create();
        apriltag_detector_add_family(td, tf);

        // Open Arducam
        cap.open(device_path, cv::CAP_V4L);
        cap.set(cv::CAP_PROP_FRAME_WIDTH, 1280);
        cap.set(cv::CAP_PROP_FRAME_HEIGHT, 800);

        // Default Arducam OV9281 Params (Calibrate for better results!)
        info.tagsize = tag_size_m;
        info.fx = 905.3637659004593;
        info.fy = 906.3842532563963;
        info.cx = 639.2616477874562;
        info.cy = 402.8611879212059;

    }

    ~Localizer() {
        apriltag_detector_destroy(td);
        tag41h12_destroy(tf);
    }

    std::vector<CameraPose> update() {
        std::vector<CameraPose> results;
        cv::Mat frame, gray;
        
        if (!cap.read(frame)) return results;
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

            // Matrix Inversion for World Coordinates
            results.push_back(invertPose(pose, det->id));
            matd_destroy(pose.R);
            matd_destroy(pose.t);
        }

        apriltag_detections_destroy(detections);
        return results;
    }

private:
    apriltag_family_t *tf;
    apriltag_detector_t *td;
    apriltag_detection_info_t info;
    cv::VideoCapture cap;

    CameraPose invertPose(apriltag_pose_t &pose, int id) {
        // Rotation Matrix (R)
        double r00 = pose.R->data[0], r01 = pose.R->data[1], r02 = pose.R->data[2];
        double r10 = pose.R->data[3], r11 = pose.R->data[4], r12 = pose.R->data[5];
        double r20 = pose.R->data[6], r21 = pose.R->data[7], r22 = pose.R->data[8];

        // Translation Vector (t)
        double tx = pose.t->data[0], ty = pose.t->data[1], tz = pose.t->data[2];

        // World Position: P = -R^T * t
        CameraPose p;
        p.id = id;
        p.x = -(r00 * tx + r10 * ty + r20 * tz);
        p.y = -(r01 * tx + r11 * ty + r21 * tz);
        p.z = -(r02 * tx + r12 * ty + r22 * tz);

        // Simple Yaw extraction from rotation matrix
        p.yaw = atan2(r10, r00) * (180.0 / CV_PI);
        
        return p;
    }
};

#endif