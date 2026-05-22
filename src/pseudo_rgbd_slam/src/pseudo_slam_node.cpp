#include <iostream>
#include <algorithm>
#include <fstream>
#include <chrono>
#include <vector>
#include <memory>
#include <mutex>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/path.hpp>

#include <cv_bridge/cv_bridge.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <tf2_ros/transform_broadcaster.h>

#include <Eigen/Dense>
#include <opencv2/opencv.hpp>

// Include ORB-SLAM2 headers
#include <System.h>
#include <MapPoint.h>

class PseudoSlamNode : public rclcpp::Node
{
public:
    PseudoSlamNode() : Node("pseudo_slam_node")
    {
        // Declare parameters
        this->declare_parameter<std::string>("vocab_file", "/home/atomic/Neural_SLAM/deps/ORB_SLAM2/Vocabulary/ORBvoc.txt");
        this->declare_parameter<std::string>("settings_file", "/home/atomic/Neural_SLAM/src/pseudo_rgbd_slam/config/TUM1.yaml");
        this->declare_parameter<bool>("use_viewer", true);

        std::string vocab_file = this->get_parameter("vocab_file").as_string();
        std::string settings_file = this->get_parameter("settings_file").as_string();
        bool use_viewer = this->get_parameter("use_viewer").as_bool();

        RCLCPP_INFO(this->get_logger(), "Vocabulary file: %s", vocab_file.c_str());
        RCLCPP_INFO(this->get_logger(), "Settings file: %s", settings_file.c_str());
        RCLCPP_INFO(this->get_logger(), "Viewer enabled: %s", use_viewer ? "true" : "false");

        // Initialize ORB-SLAM2
        RCLCPP_INFO(this->get_logger(), "Initializing ORB-SLAM2 System...");
        mpSLAM = std::make_unique<ORB_SLAM2::System>(
            vocab_file,
            settings_file,
            ORB_SLAM2::System::RGBD,
            use_viewer
        );
        RCLCPP_INFO(this->get_logger(), "ORB-SLAM2 initialized successfully.");

        // Publishers
        path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/camera/path", 10);
        map_points_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/camera/map_points", 10);

        // TF Broadcaster
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        // Set up Message Filters for Synchronizing RGB & Depth
        rgb_sub_.subscribe(this, "/camera/rgb/image_raw", rmw_qos_profile_sensor_data);
        depth_sub_.subscribe(this, "/camera/depth/image_raw", rmw_qos_profile_sensor_data);

        sync_ = std::make_unique<message_filters::Synchronizer<SyncPolicy>>(
            SyncPolicy(10), rgb_sub_, depth_sub_
        );
        sync_->registerCallback(
            std::bind(&PseudoSlamNode::GrabRGBD, this, std::placeholders::_1, std::placeholders::_2)
        );

        // Path message initialization
        path_msg_.header.frame_id = "map";

        RCLCPP_INFO(this->get_logger(), "Subscriptions set up. Ready to process RGB-D streams.");
    }

    ~PseudoSlamNode()
    {
        RCLCPP_INFO(this->get_logger(), "Shutting down ORB-SLAM2...");
        if (mpSLAM) {
            mpSLAM->Shutdown();
        }
        RCLCPP_INFO(this->get_logger(), "ORB-SLAM2 Shutdown complete.");
    }

private:
    void GrabRGBD(
        const sensor_msgs::msg::Image::ConstSharedPtr& msgRGB,
        const sensor_msgs::msg::Image::ConstSharedPtr& msgD)
    {
        // Convert ROS images to OpenCV formats
        cv_bridge::CvImageConstPtr cv_ptrRGB;
        try {
            cv_ptrRGB = cv_bridge::toCvShare(msgRGB, "bgr8");
        } catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge exception RGB: %s", e.what());
            return;
        }

        cv_bridge::CvImageConstPtr cv_ptrD;
        try {
            // Metric depth estimation published as 32FC1 (values in meters)
            cv_ptrD = cv_bridge::toCvShare(msgD, "32FC1");
        } catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge exception Depth: %s", e.what());
            return;
        }

        // Get Timestamp in seconds
        double timestamp = msgRGB->header.stamp.sec + msgRGB->header.stamp.nanosec * 1e-9;

        // Run C++ ORB-SLAM2 Tracking step
        cv::Mat Tcw = mpSLAM->TrackRGBD(cv_ptrRGB->image, cv_ptrD->image, timestamp);

        if (!Tcw.empty() && Tcw.rows == 4) {
            // Extract Camera Pose in World Coordinates (CV coordinates convention)
            cv::Mat Rcw = Tcw.rowRange(0, 3).colRange(0, 3);
            cv::Mat tcw = Tcw.rowRange(0, 3).col(3);
            cv::Mat Rwc = Rcw.t();
            cv::Mat twc = -Rwc * tcw;

            // --- Coordinate Transformation from Computer Vision (CV) to ROS ---
            // CV coordinate convention: X right, Y down, Z forward
            // ROS coordinate convention: X forward, Y left, Z up
            // Transformation matrix:
            // x_ros = z_cv
            // y_ros = -x_cv
            // z_ros = -y_cv
            float x_ros = twc.at<float>(2);
            float y_ros = -twc.at<float>(0);
            float z_ros = -twc.at<float>(1);

            // Compute ROS Camera Orientation (Rotation R_wc_ros = R_cv_ros * R_wc_cv * R_cv_ros^T)
            float r00 = Rwc.at<float>(0, 0); float r01 = Rwc.at<float>(0, 1); float r02 = Rwc.at<float>(0, 2);
            float r10 = Rwc.at<float>(1, 0); float r11 = Rwc.at<float>(1, 1); float r12 = Rwc.at<float>(1, 2);
            float r20 = Rwc.at<float>(2, 0); float r21 = Rwc.at<float>(2, 1); float r22 = Rwc.at<float>(2, 2);

            Eigen::Matrix3f R_ros;
            R_ros << r22, -r20, -r21,
                     -r02, r00, r01,
                     -r12, r10, r11;
            Eigen::Quaternionf q(R_ros);
            q.normalize();

            // Create PoseStamped message
            geometry_msgs::msg::PoseStamped pose;
            pose.header.stamp = msgRGB->header.stamp;
            pose.header.frame_id = "map";
            pose.pose.position.x = x_ros;
            pose.pose.position.y = y_ros;
            pose.pose.position.z = z_ros;
            pose.pose.orientation.x = q.x();
            pose.pose.orientation.y = q.y();
            pose.pose.orientation.z = q.z();
            pose.pose.orientation.w = q.w();

            // Append and publish path
            path_msg_.header.stamp = msgRGB->header.stamp;
            path_msg_.poses.push_back(pose);
            path_pub_->publish(path_msg_);

            // Broadcast TF Transform Map -> camera_link
            geometry_msgs::msg::TransformStamped transformStamped;
            transformStamped.header.stamp = msgRGB->header.stamp;
            transformStamped.header.frame_id = "map";
            transformStamped.child_frame_id = "camera_link";
            transformStamped.transform.translation.x = x_ros;
            transformStamped.transform.translation.y = y_ros;
            transformStamped.transform.translation.z = z_ros;
            transformStamped.transform.rotation.x = q.x();
            transformStamped.transform.rotation.y = q.y();
            transformStamped.transform.rotation.z = q.z();
            transformStamped.transform.rotation.w = q.w();
            tf_broadcaster_->sendTransform(transformStamped);

            // Publish Map Point Cloud
            PublishMapPoints(msgRGB->header.stamp);
        }
    }

    void PublishMapPoints(const rclcpp::Time& stamp)
    {
        std::vector<ORB_SLAM2::MapPoint*> vpMapPoints = mpSLAM->GetMap()->GetAllMapPoints();
        if (vpMapPoints.empty()) {
            return;
        }

        sensor_msgs::msg::PointCloud2 cloud_msg;
        cloud_msg.header.stamp = stamp;
        cloud_msg.header.frame_id = "map";

        // Define point cloud fields (x, y, z as float)
        sensor_msgs::PointCloud2Modifier modifier(cloud_msg);
        modifier.setPointCloud2FieldsByString(1, "xyz");
        modifier.resize(vpMapPoints.size());

        sensor_msgs::PointCloud2Iterator<float> iter_x(cloud_msg, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(cloud_msg, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(cloud_msg, "z");

        size_t valid_count = 0;
        for (auto pMP : vpMapPoints) {
            if (pMP && !pMP->isBad()) {
                cv::Mat pos = pMP->GetWorldPos();
                
                // CV Coordinates: pos(0) = X, pos(1) = Y, pos(2) = Z
                // Transform to ROS Coordinates
                *iter_x = pos.at<float>(2);      // x_ros = z_cv
                *iter_y = -pos.at<float>(0);     // y_ros = -x_cv
                *iter_z = -pos.at<float>(1);     // z_ros = -y_cv

                ++iter_x;
                ++iter_y;
                ++iter_z;
                valid_count++;
            }
        }

        // Resize to match actual active map point counts
        modifier.resize(valid_count);
        map_points_pub_->publish(cloud_msg);
    }

    // SLAM instance pointer
    std::unique_ptr<ORB_SLAM2::System> mpSLAM;

    // ROS Publishers
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_points_pub_;

    // ROS TF
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    // Message Filters
    message_filters::Subscriber<sensor_msgs::msg::Image> rgb_sub_;
    message_filters::Subscriber<sensor_msgs::msg::Image> depth_sub_;
    
    typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::Image, sensor_msgs::msg::Image> SyncPolicy;
    std::unique_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;

    // Active path
    nav_msgs::msg::Path path_msg_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PseudoSlamNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
