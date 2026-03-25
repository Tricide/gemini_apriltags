#ifndef LOCALIZER_HPP
#define LOCALIZER_HPP

#include <opencv2/opencv.hpp>
#include <vector>
#include <map>
#include <cmath>

extern "C" {
    #include "apriltag.h"
    #include "tagStandard41h12.h"
    #include "apriltag_pose.h"
}

// Represents a position and 3D orientation in the world
struct WorldPose {
    double x, y, z, roll, pitch, yaw;
};

// Includes full 3D rotation for the camera
struct CameraPose {
    int id;
    double x, y, z, roll, pitch, yaw;
};

class Localizer {
public:
    Localizer(std::string device_path, double tag_size_m) {
        tf = tagStandard41h12_create();
        td = apriltag_detector_create();
        apriltag_detector_add_family(td, tf);

        cap.open(device_path, cv::CAP_V4L);
        cap.set(cv::CAP_PROP_FRAME_WIDTH, 1280);
        cap.set(cv::CAP_PROP_FRAME_HEIGHT, 800);

        // Your calibrated parameters
        info.tagsize = tag_size_m;
        info.fx = 905.3637659004593;
        info.fy = 906.3842532563963;
        info.cx = 639.2616477874562;
        info.cy = 402.8611879212059;

        // Build OpenCV Camera Matrix
        camMatrix = (cv::Mat_<double>(3, 3) << info.fx, 0, info.cx,
                                               0, info.fy, info.cy,
                                               0, 0, 1);
        distCoeffs = cv::Mat::zeros(4, 1, CV_64F); 
    }

    ~Localizer() {
        apriltag_detector_destroy(td);
        tagStandard41h12_destroy(tf);
    }

    // Updated to accept Roll and Pitch
    void addTagToField(int id, double x, double y, double z, double roll_deg, double pitch_deg, double yaw_deg) {
        field_map[id] = {x, y, z, roll_deg, pitch_deg, yaw_deg};
    }

    std::vector<CameraPose> update() {
        std::vector<CameraPose> results;
        cv::Mat frame, gray;
        
        if (!cap.read(frame)) return results;
        cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);

        image_u8_t im = { .width = gray.cols, .height = gray.rows, 
                          .stride = gray.cols, .buf = gray.data };

        zarray_t *detections = apriltag_detector_detect(td, &im);

        std::vector<cv::Point3f> objectPoints; 
        std::vector<cv::Point2f> imagePoints;  

        for (int i = 0; i < zarray_size(detections); i++) {
            apriltag_detection_t *det;
            zarray_get(detections, i, &det);
            
            if (field_map.find(det->id) == field_map.end()) continue;

            // --- Visualization ---
            for (int j = 0; j < 4; j++) {
                cv::line(frame, cv::Point(det->p[j][0], det->p[j][1]), 
                                cv::Point(det->p[(j+1)%4][0], det->p[(j+1)%4][1]), 
                                cv::Scalar(0, 255, 0), 2);
            }
            cv::putText(frame, "ID: " + std::to_string(det->id), 
                        cv::Point(det->c[0], det->c[1]), 
                        cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 0, 255), 2);

            // --- Math: 3D Rotation Matrix ---
            WorldPose tag = field_map[det->id];
            double r = tag.roll * (CV_PI / 180.0);
            double p = tag.pitch * (CV_PI / 180.0);
            double y_rad = tag.yaw * (CV_PI / 180.0);

            // Create Rotation Matrices for X, Y, and Z
            cv::Mat Rx = (cv::Mat_<double>(3, 3) << 1, 0, 0, 0, cos(r), -sin(r), 0, sin(r), cos(r));
            cv::Mat Ry = (cv::Mat_<double>(3, 3) << cos(p), 0, sin(p), 0, 1, 0, -sin(p), 0, cos(p));
            cv::Mat Rz = (cv::Mat_<double>(3, 3) << cos(y_rad), -sin(y_rad), 0, sin(y_rad), cos(y_rad), 0, 0, 0, 1);

            // Combined rotation: Z * Y * X
            cv::Mat R_tag = Rz * Ry * Rx;

            double s = info.tagsize;

            // Local corners (Z=0 plane)
            cv::Point3f local_p0(-s/2,  s/2, 0); // Bottom-left
            cv::Point3f local_p1( s/2,  s/2, 0); // Bottom-right
            cv::Point3f local_p2( s/2, -s/2, 0); // Top-right
            cv::Point3f local_p3(-s/2, -s/2, 0); // Top-left

            // Helper to apply 3D rotation and translation
            auto toGlobal = [&](cv::Point3f pt) {
                cv::Mat pt_mat = (cv::Mat_<double>(3, 1) << pt.x, pt.y, pt.z);
                cv::Mat global_mat = R_tag * pt_mat; // Rotate
                return cv::Point3f(
                    tag.x + global_mat.at<double>(0, 0),
                    tag.y + global_mat.at<double>(1, 0),
                    tag.z + global_mat.at<double>(2, 0)
                );
            };

            objectPoints.push_back(toGlobal(local_p0));
            objectPoints.push_back(toGlobal(local_p1));
            objectPoints.push_back(toGlobal(local_p2));
            objectPoints.push_back(toGlobal(local_p3));

            imagePoints.push_back(cv::Point2f(det->p[0][0], det->p[0][1]));
            imagePoints.push_back(cv::Point2f(det->p[1][0], det->p[1][1]));
            imagePoints.push_back(cv::Point2f(det->p[2][0], det->p[2][1]));
            imagePoints.push_back(cv::Point2f(det->p[3][0], det->p[3][1]));
        }

        if (objectPoints.size() >= 4) {
            cv::Mat rvec, tvec, R;
            cv::solvePnP(objectPoints, imagePoints, camMatrix, distCoeffs, rvec, tvec);
            cv::Rodrigues(rvec, R);

            cv::Mat R_inv = R.t();
            cv::Mat t_inv = -R_inv * tvec;

            CameraPose fused_pose;
            fused_pose.id = 999; 
            fused_pose.x = t_inv.at<double>(0);
            fused_pose.y = t_inv.at<double>(1);
            fused_pose.z = t_inv.at<double>(2);

            // Extract Euler Angles (Roll, Pitch, Yaw) from the inverted rotation matrix
            double sy = sqrt(R_inv.at<double>(0,0) * R_inv.at<double>(0,0) +  R_inv.at<double>(1,0) * R_inv.at<double>(1,0));
            bool singular = sy < 1e-6; 
            
            double cam_r, cam_p, cam_y;
            if (!singular) {
                cam_r = atan2(R_inv.at<double>(2,1), R_inv.at<double>(2,2));
                cam_p = atan2(-R_inv.at<double>(2,0), sy);
                cam_y = atan2(R_inv.at<double>(1,0), R_inv.at<double>(0,0));
            } else {
                cam_r = atan2(-R_inv.at<double>(1,2), R_inv.at<double>(1,1));
                cam_p = atan2(-R_inv.at<double>(2,0), sy);
                cam_y = 0;
            }

            fused_pose.roll = cam_r * (180.0 / CV_PI);
            fused_pose.pitch = cam_p * (180.0 / CV_PI);
            fused_pose.yaw = cam_y * (180.0 / CV_PI);

            results.push_back(fused_pose);
            cv::drawFrameAxes(frame, camMatrix, distCoeffs, rvec, tvec, 0.1);
        }

        apriltag_detections_destroy(detections);
        cv::imshow("AprilTag SolvePnP Fusion", frame);

        return results;
    }

private:
    apriltag_family_t *tf;
    apriltag_detector_t *td;
    apriltag_detection_info_t info;
    cv::VideoCapture cap;
    std::map<int, WorldPose> field_map;
    
    cv::Mat camMatrix;
    cv::Mat distCoeffs;
};

#endif