#include "osrt_ros/Visualizers/ik_vis.h"
#include "opensimrt_msgs/PosVelAccTimed.h"
#include <geometry_msgs/TransformStamped.h>

void Visualizers::IkVis::callback(const opensimrt_msgs::CommonTimedConstPtr& msg)
{
	set_delay_from_header(msg->header.stamp);
	VisualizerCommon::callback(msg);
	// SYNC FIX: unfiltered IK angles belong to header.stamp
	if (stamp_tfs_with_ik_data_time)
		publish_body_tfs(msg->data, msg->header.stamp);
}
void Visualizers::IkVis::callback_filtered(const opensimrt_msgs::PosVelAccTimedConstPtr& msg)
{
	set_delay_from_header(msg->header.stamp);
	VisualizerCommon::callback_filtered(msg);
	// SYNC FIX: filtered angles belong to msg->time, not header.stamp
	if (stamp_tfs_with_ik_data_time)
		publish_body_tfs(msg->d0_data, tf_stamp(msg->header.stamp, msg->time));
}

// Same plausibility check as grf_lookup_time() in id_async.cpp
ros::Time Visualizers::IkVis::tf_stamp(const ros::Time& header_stamp, double ik_data_time)
{
	if (ik_data_time <= 0)
		return header_stamp;
	double lag = header_stamp.toSec() - ik_data_time;
	if (lag < 0 || lag > 5.0)
	{
		ROS_WARN_STREAM_ONCE("IK data time and header stamp differ by " << lag << " s. Stamping ik/ TFs with header stamp.");
		return header_stamp;
	}
	return ros::Time(ik_data_time);
}

// Same transforms as OpenSimRT::ModelObserver::update() publishes (frame "opensim_frame",
// child tf_prefix + body name), only with a chosen stamp instead of ros::Time::now().
void Visualizers::IkVis::publish_body_tfs(const std::vector<double>& q, const ros::Time& stamp)
{
	try {
		if (static_cast<int>(q.size()) != tf_state.getNQ())
		{
			ROS_ERROR_STREAM_ONCE("IK message has " << q.size() << " values but model has " << tf_state.getNQ() << " coordinates. Not publishing ik/ TFs.");
			return;
		}
		for (size_t i = 0; i < q.size(); i++)
			tf_state.updQ()[i] = q[i];
		model->realizePosition(tf_state);

		std::vector<geometry_msgs::TransformStamped> tfs;
		const auto& bodies = model->getBodySet();
		for (int i = 0; i < bodies.getSize(); ++i)
		{
			const OpenSim::Body& body = bodies.get(i);
			const SimTK::Transform X_GB = body.getTransformInGround(tf_state);
			const SimTK::Vec3& p = X_GB.p();
			const SimTK::Quaternion r = X_GB.R().convertRotationToQuaternion();
			geometry_msgs::TransformStamped t;
			t.header.stamp = stamp;
			t.header.frame_id = "opensim_frame";
			t.child_frame_id = visualizer->tf_prefix + body.getName();
			t.transform.translation.x = p[0];
			t.transform.translation.y = p[1];
			t.transform.translation.z = p[2];
			t.transform.rotation.w = r[0];
			t.transform.rotation.x = r[1];
			t.transform.rotation.y = r[2];
			t.transform.rotation.z = r[3];
			tfs.push_back(t);
		}
		tf_broadcaster.sendTransform(tfs);
	} catch (std::exception& e) {
		ROS_ERROR_STREAM_THROTTLE(5, "publish_body_tfs: " << e.what());
	}
}
