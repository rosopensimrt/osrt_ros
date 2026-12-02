#ifndef TFSERVER_H_FBK20220627
#define TFSERVER_H_FBK20220627

#include <string>
#include <vector>
/*#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <netinet/in.h>*/
// trying to make a class out of the example so I can use this upd server 

#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <ros/spinner.h>
#include <tf/transform_listener.h>
#include <sensor_msgs/Imu.h>
#include <map>
#include <memory>
#include <mutex>
#include "OrientationProvider.h"

class TfServer: public OrientationProvider {
 public:
	TfServer(std::vector<std::string> tf_names = {"a", "b", "c"}, std::string tf_frame_prefix = "not_set");
	~TfServer();
	bool receive();

	tf::TransformListener listener;
	//std::vector<double> output;
	void readTransform(std::string);
	std::vector<double> readTransformIntoOpensim(std::string);
	std::vector<std::string> tf_strs;
	std::string world_tf_reference = "/map";
	void set_world_reference(std::string);
	void set_tfs(std::vector<std::string> tf_names, std::string tf_frame_prefix);
	std::map<std::string,tf::StampedTransform> last_transforms;

	// Raw IMU data (added 2026-12-02): accelerometer [m/s^2] and gyroscope [rad/s] from the
	// sensor_msgs/Imu topic of each IMU are written into the _ax.._gz slots of the IMU logger.
	// Params (private, i.e. of the IK node): ~record_raw_imu (default true),
	// ~imu_topic_template (default "/ximu_{name}/imu", {name} = IMU name from the observation order).
	// Messages are handled on an own callback queue + spinner, independent of the IK loop.
	bool record_raw_imu = true;
	void set_imu_subscribers(const std::vector<std::string>& imu_names);
	void imuCallback(const sensor_msgs::ImuConstPtr& msg, const std::string& tf_name);
	ros::CallbackQueue imu_queue;
	std::unique_ptr<ros::AsyncSpinner> imu_spinner; // declared after imu_queue: destroyed first
	std::vector<ros::Subscriber> imu_subs;
	std::map<std::string, sensor_msgs::Imu> last_imu; // key: tf name, e.g. "imu/pelvis"
	std::map<std::string, std::string> imu_topic_of;  // key: tf name
	std::mutex imu_mutex;
	

};
#endif
