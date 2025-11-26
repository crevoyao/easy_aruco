/* Copyright (c) 2012-2019 ImFusion GmbH, Munich, Germany. All rights reserved.
 */

#include "CharucoBoardDetector.h"
#include <cv_bridge/cv_bridge.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>


using namespace cv;
using namespace std;

void CharucoBoardDetector::startImpl() {
  nh.getParam("marker_size", markerSideLengthMeters);
  nh.getParam("square_size", squareSideLengthMeters);
  nh.getParam("square_number_x", squareNumberX);
  nh.getParam("square_number_y", squareNumberY);

  string dictionaryIdString;
  nh.getParam("dictionary", dictionaryIdString);
  const auto dictionaryId = arucoDictionaryIdFromString(dictionaryIdString);
  dictionary = aruco::getPredefinedDictionary(dictionaryId);

  detectorParams = aruco::DetectorParameters::create();

  board = cv::aruco::CharucoBoard::create(squareNumberX, squareNumberY,
                                          squareSideLengthMeters,
                                          markerSideLengthMeters, dictionary);

// std::cout << squareNumberX << " "  << squareNumberY << std::endl;
//   for(auto point: board->chessboardCorners)
//   {
//     std::cout << point << std::endl;
//   }
}
void CharucoBoardDetector::testdrawAxis(double x, double y,double z,cv::InputOutputArray image, cv::InputArray cameraMatrix, cv::InputArray distCoeffs,
              cv::InputArray rvec, cv::InputArray tvec, float length)
{
    CV_Assert(image.type() == CV_8UC3);
    CV_Assert(cameraMatrix.type() == CV_64F);
    CV_Assert(distCoeffs.type() == CV_64F || distCoeffs.empty());
    CV_Assert(rvec.type() == CV_64F);
    CV_Assert(tvec.type() == CV_64F);
    // 0.420, 0.275,-0.045 
    // Project points to image plane
   // double z= 0.420;
   // double y= 0.275;
   // double x=-0.045;
    std::vector<cv::Point3f> axisPoints;
    axisPoints.push_back(cv::Point3f(x,  y, z ));
    axisPoints.push_back(cv::Point3f(x + length, y, z));
    axisPoints.push_back(cv::Point3f(x, y + length, z));
    axisPoints.push_back(cv::Point3f(x, y, z + length));

    std::vector<cv::Point2f> imagePoints;
    cv::projectPoints(axisPoints, rvec, tvec, cameraMatrix, distCoeffs, imagePoints);
       cv::Mat R;
        cv::Rodrigues(rvec, R);

               // 4. Calculate the 3D point in the camera frame
               //     // Camera Point = R * World Point + T
        cv::Mat worldPoint = (cv::Mat_<double>(3, 1) << x, y, z); 
                        cv::Mat cameraPoint = R * worldPoint ;
                        cameraPoint += tvec.getMat();
    std::cout << "tst:" << imagePoints[0]<< std::endl;
    std::cout << "tst:" << cameraPoint<< std::endl;
    // Draw the axis lines
    cv::line(image, imagePoints[0], imagePoints[1], cv::Scalar(0, 0, 255), 3);
    cv::line(image, imagePoints[0], imagePoints[2], cv::Scalar(0, 255, 0), 3);
    cv::line(image, imagePoints[0], imagePoints[3], cv::Scalar(255, 0, 0), 3);
}
void CharucoBoardDetector::onImageImpl(const sensor_msgs::ImageConstPtr &img) {

  auto image = cv_bridge::toCvShare(img, sensor_msgs::image_encodings::RGB8);

  // detect markers and estimate pose
  vector<int> ids;
  vector<vector<Point2f>> corners, rejected;
  Vec3d rvec, tvec;
  aruco::detectMarkers(image->image, dictionary, corners, ids, detectorParams,
                       rejected);

  bool boardDetected = false;
  std::vector<cv::Point2f> charucoCorners;
  std::vector<int> charucoIds;
  if (!ids.empty()) {
    aruco::interpolateCornersCharuco(
        corners, ids, image->image, board, charucoCorners, charucoIds,
        cameraParameters->cameraMatrix, cameraParameters->distorsionCoeff);

    boardDetected = cv::aruco::estimatePoseCharucoBoard(
        charucoCorners, charucoIds, board, cameraParameters->cameraMatrix,
        cameraParameters->distorsionCoeff, rvec, tvec);
  }

  // publish to tf
  std_msgs::Header hdr;
  hdr.frame_id = referenceFrame;
  hdr.stamp = img->header.stamp;

  if (boardDetected) {
    tf2::Transform cameraToBoard =
        rotationAndTranslationVectorsToTransform(rvec, tvec, true);
    tf2::Transform cameraToWorld =
        rotationAndTranslationVectorsToTransform(rvec, tvec, false);
    if (referenceFrame != cameraFrame) {
      cameraToBoard = *cameraToReference * cameraToBoard;
    }

    geometry_msgs::TransformStamped cameraToBoardStamped;
    cameraToBoardStamped.header = hdr;
    cameraToBoardStamped.child_frame_id = "board";
    cameraToBoardStamped.transform = tf2::toMsg(cameraToBoard);

    geometry_msgs::TransformStamped cameraToWorldStamped;
    cameraToWorldStamped.header = hdr;
    cameraToWorldStamped.child_frame_id = "real_world";
    cameraToWorldStamped.transform = tf2::toMsg(cameraToWorld);

    broadcaster->sendTransform(cameraToBoardStamped);
    broadcaster->sendTransform(cameraToWorldStamped);
    //if(!sendTarget)
    //{
    //sendTarget = true;
    geometry_msgs::PoseStamped rePose,rePoseX;
    
    rePose.pose.position.x = 0;
    rePose.pose.position.y = 0;
    rePose.pose.position.z = 0;
    rePose.pose.orientation.x = 0;
    rePose.pose.orientation.y = 0;
    rePose.pose.orientation.z = 0;
    rePose.pose.orientation.w = 0;
    rePoseX.pose.position.x = 0.168;
    rePoseX.pose.position.y = 0;
    rePoseX.pose.position.z = 0;
    rePoseX.pose.orientation.x = 0;
    rePoseX.pose.orientation.y = 0;
    rePoseX.pose.orientation.z = 0;
    rePoseX.pose.orientation.w = 0;
    realWorldToTool(rePose,cameraToWorldStamped);
    realWorldToTool(rePoseX,cameraToWorldStamped);
    geometry_msgs::Twist targetInTool;
    targetInTool.linear.x = rePose.pose.position.x;
    targetInTool.linear.y = rePose.pose.position.y;
    targetInTool.linear.z = rePose.pose.position.z;
    targetInTool.angular.x = rePoseX.pose.position.x;
    targetInTool.angular.y = rePoseX.pose.position.y;
    targetInTool.angular.z = rePoseX.pose.position.z;
    realworld2Tool.publish(targetInTool);
    //}
  }

  // draw on debug image if anyone is interested in it
  if (debugImagePublisher.getNumSubscribers() > 0) {
    Mat imageOutput(image->image);

    if (boardDetected) {
    //   aruco::drawAxis(imageOutput, cameraParameters->cameraMatrix,
    //                   cameraParameters->distorsionCoeff, rvec, tvec,
    //                  squareSideLengthMeters * 0.75f);
    double x,y,z;
    x = 0.0;
    y = 0.0;
    z = 0.0;
      testdrawAxis(x,y,z,imageOutput, cameraParameters->cameraMatrix,
                    cameraParameters->distorsionCoeff, rvec, tvec,
                    squareSideLengthMeters * 0.75f);

    x = 0.168;
      testdrawAxis(x,y,z,imageOutput, cameraParameters->cameraMatrix,
                    cameraParameters->distorsionCoeff, rvec, tvec,
                    squareSideLengthMeters * 0.75f);
      // testdrawAxis(imageOutput, cameraParameters->cameraMatrix,
      //                 cameraParameters->distorsionCoeff, rvec, tvec,
      //                 squareSideLengthMeters * 0.75f);
    }

    cv_bridge::CvImage imageOutputBridge;
    imageOutputBridge.image = imageOutput;
    imageOutputBridge.header = img->header;
    imageOutputBridge.encoding = sensor_msgs::image_encodings::RGB8;

    debugImagePublisher.publish(imageOutputBridge.toImageMsg());
  }
}
void CharucoBoardDetector::realWorldToTool(geometry_msgs::PoseStamped &rePose,geometry_msgs::TransformStamped &cameraToWorld)
{
    geometry_msgs::TransformStamped tool2Camera;
    tool2Camera.header.frame_id = "tool0";
    tool2Camera.transform.translation.x = -0.04550429187271831;
    tool2Camera.transform.translation.y = -0.09701970629466662;
    tool2Camera.transform.translation.z = 0.030223854522875317;

    // Populate rotation (quaternion)
    tool2Camera.transform.rotation.w = 0.4957799656775739;
    tool2Camera.transform.rotation.x = -0.49706895303751986;
    tool2Camera.transform.rotation.y = 0.5059913976916162;
    tool2Camera.transform.rotation.z = 0.5010961853985839;


    rePose.header.frame_id = "real_world";
    // convert realworld to camera frame
    // std::cout << "inverse_tf:" << inverseTransform.transform.translation.x << "  " << inverseTransform.transform.translation.y << "  "  << inverseTransform.transform.translation.z << std::endl;
    tf2::doTransform(rePose, rePose, cameraToWorld);
    // std::cout << "camera_frame: "  << rePose.pose.position.x << "  " << rePose.pose.position.y << "  " << rePose.pose.position.z  << std::endl;
    // convert camera frame to tool0
    tf2::doTransform(rePose, rePose, tool2Camera);

}
