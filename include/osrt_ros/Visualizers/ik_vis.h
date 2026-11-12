#ifndef VISUALIZER_IK_HEADER_FBK_27052023
#define VISUALIZER_IK_HEADER_FBK_27052023
#include "OpenSimUtils.h"
#include "opensimrt_msgs/CommonTimed.h"
#include "opensimrt_msgs/PosVelAccTimed.h"
#include "osrt_ros/Visualizers/visualizer_common.h"
#include "ros/node_handle.h"
#include <tf2_ros/transform_broadcaster.h>

namespace Visualizers
{
	class IkVis:public Visualizers::VisualizerCommon
	{
		void callback(const opensimrt_msgs::CommonTimedConstPtr &msg_ik ); 
		void callback_filtered(const opensimrt_msgs::PosVelAccTimedConstPtr &msg_ik );
		void before_vis() {
			OpenSimRT::OpenSimUtils::removeActuators(*model);
			//Subscribers.
			sub = nh.subscribe<opensimrt_msgs::CommonTimed>("input", 1 ,&Visualizers::IkVis::callback, this);
			sub_filtered = nh.subscribe<opensimrt_msgs::PosVelAccTimed>("input_filtered",1, &Visualizers::IkVis::callback_filtered, this);

		};
		void after_vis() {
			visualizer->tf_prefix = "ik/";
			model_reset();
			// SYNC FIX (proposed, 2026-11-12): the ik/<body> TFs are used by the ID node to
			// place the CoP. ModelObserver stamps them with ros::Time::now(), but the filtered
			// angles belong to msg->time (one IK filter lag earlier). With
			// ~stamp_tfs_with_ik_data_time (default true) this node publishes the body TFs
			// itself with the data time and the observer only draws. false = old behaviour.
			nh.param<bool>("stamp_tfs_with_ik_data_time", stamp_tfs_with_ik_data_time, true);
			ROS_INFO_STREAM("stamp_tfs_with_ik_data_time: " << (stamp_tfs_with_ik_data_time ? "true (ik/ TFs at IK data time)" : "false (ik/ TFs at ros::Time::now(), old behaviour)"));
			if (stamp_tfs_with_ik_data_time)
			{
				tf_state = model->initSystem();
				visualizer->publish_transforms = false;
			}
		}
		void after_callback() {};
		// SYNC FIX helpers
		bool stamp_tfs_with_ik_data_time = true;
		SimTK::State tf_state;
		tf2_ros::TransformBroadcaster tf_broadcaster;
		ros::Time tf_stamp(const ros::Time& header_stamp, double ik_data_time);
		void publish_body_tfs(const std::vector<double>& q, const ros::Time& stamp);
	};

}

#endif
