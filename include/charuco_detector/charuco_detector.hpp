////////////////////////////////////////////////////////////////////////////////
// BSD 3-Clause License

// Copyright (c) 2018, Carlos Miguel Correia da Costa
// All rights reserved.

// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:

// * Redistributions of source code must retain the above copyright notice, this
//   list of conditions and the following disclaimer.

// * Redistributions in binary form must reproduce the above copyright notice,
//   this list of conditions and the following disclaimer in the documentation
//   and/or other materials provided with the distribution.

// * Neither the name of the copyright holder nor the names of its
//   contributors may be used to endorse or promote products derived from
//   this software without specific prior written permission.

// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
// FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
// DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
// OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
////////////////////////////////////////////////////////////////////////////////
#ifndef CHARUCO_DETECTOR_HPP_
#define CHARUCO_DETECTOR_HPP_

/**\file charuco_detector.hpp
 * \brief Detector of ChArUco patterns
 *
 * @version 1.0
 * @author Carlos Miguel Correia da Costa
 */

// >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>   <includes>   <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<
// std includes
#include <algorithm>
#include <iostream>
#include <list>
#include <memory>
#include <string>
#include <vector>

// #include <ini/ini.h>
// #include <INIReader.h>
#include <unistd.h>
// external libs includes
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/aruco/charuco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/core/eigen.hpp>
#include <opencv2/imgproc.hpp>

// ros2 includes
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <image_transport/image_transport.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "rclcpp/rclcpp.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

// >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>   </includes>  <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<

// namespace charuco_detector {

class ChArUcoDetector : public rclcpp::Node
{
public:
  /*!
   * Constructor.
   */
  ChArUcoDetector();
  /*!
   * Destructor.
   */
  ~ChArUcoDetector();

  virtual void setupConfigurationFromParameterServer();
  virtual void startDetection();
  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & _msg);
  void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr & _msg);
  void applyMedianBlur(cv::Mat & image_in_out_);
  void applyDynamicRange(cv::Mat & image_in_out_);
  void applyBilateralFilter(cv::Mat & image_in_out_);
  void applyCLAHE(cv::Mat & image_in_out_);
  void applyAdaptiveThreshold(cv::Mat & image_in_out_);
  virtual bool detectChArUcoBoard(
    const cv::Mat & _image_grayscale, const cv::Mat & _camera_intrinsics,
    const cv::Mat & _camera_distortion_coefficients, cv::Vec3d & _camera_rotation_out,
    cv::Vec3d & _camera_translation_out, cv::InputOutputArray _image_with_detection_results,
    bool _show_rejected_markers);
  void fillPose(
    const cv::Vec3d & _camera_rotation, const cv::Vec3d & _camera_translation,
    geometry_msgs::msg::PoseStamped & _pose_in_out);
  void getCameraCalibrationCoefficient();

private:
  cv::Ptr<cv::aruco::DetectorParameters> detector_parameters_;
  cv::Ptr<cv::aruco::Dictionary> dictionary_;
  cv::Ptr<cv::aruco::CharucoBoard> board_;
  double squares_sides_size_m_;
  double markers_sides_size_m_;
  int number_of_bits_for_markers_sides_;
  int number_of_markers_;
  int number_of_squares_in_x_;
  int number_of_squares_in_y_;
  int dictionary_id_;
  bool use_median_blur_;
  int median_blur_k_size_;
  bool use_dynamic_range_;
  bool use_bilateral_filter_;
  int bilateral_filter_pixel_neighborhood_;
  double bilateral_filter_sigma_color_;
  double bilateral_filter_sigma_space_;
  int bilateral_filter_border_type_;
  bool use_clahe_;
  double clahe_clip_limit_;
  int clahe_size_x_;
  int clahe_size_y_;
  bool use_adaptive_threshold_;
  double adaptive_threshold_max_value_;
  int adaptive_threshold_method_;
  int adaptive_threshold_type_;
  int adaptive_threshold_block_size_;
  double adaptive_threshold_constant_offset_from_mean_;
  bool use_static_tf_broadcaster_;
  double tf_broadcaster_republish_rate_;
  int imageQueueSize;
  bool imageLatch;

  std::string file_path_;
  std::string sensor_frame_override_;
  std::string reference_frame_;
  std::string charuco_tf_frame_;
  std::string image_topic_;
  std::string camera_info_topic_;
  std::string image_results_publish_topic_;
  std::string charuco_pose_publish_topic_;

  std::vector<double> distortion;
  std::vector<double> intrinsic;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info_;
  cv::Mat camera_intrinsics_matrix;
  cv::Mat camera_distortion_coefficients_matrix;

  rclcpp::Node::SharedPtr node_handle_;
  rclcpp::Node::SharedPtr private_node_handle_;
  std::shared_ptr<image_transport::ImageTransport> image_transport_ptr_;
  image_transport::Subscriber image_subscriber_;
  std::shared_ptr<image_transport::ImageTransport> image_transport_results_ptr_;
  image_transport::Publisher image_results_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_subscriber_;
  // ros::Subscriber camera_info_subscriber_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr charuco_pose_publisher_;
  // ros::Publisher charuco_pose_publisher_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  geometry_msgs::msg::TransformStamped transform_stamped_;
  bool transform_stamped_valid_;

  // TF components
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
};

// }

#endif  //CHARUCO_DETECTOR_HPP_