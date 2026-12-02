#!/usr/bin/env python3
"""Record the raw x-IMU3 messages of a trial into a rosbag (added 2026-12-02).

Every sensor_msgs/Imu message of every IMU (orientation, accelerometer [m/s^2], gyroscope [rad/s],
header.stamp = IMU time) is written at the native IMU rate, independent of the IK loop rate.
The bag is the full-rate backup of the acc/gyro columns in <trial>_imus_lower.sto.

Same services as the other recording nodes, so FlexBE drives it like them:
  ~set_name_and_path (opensimrt_msgs/SetFileNameSrv) -> <path>/<YYYY-mm-dd-HH-MM-SS><name>_imu_raw.bag
  ~start_recording, ~stop_recording, ~write_sto, ~clear_loggers (~clear) (std_srvs/Empty)
While recording, messages go straight to <file>.active; write_sto renames it to the final name.

Params:
  ~imu_list            IMU names; if empty: /rqt_acquisition/imu_list, then /ik/imu_observation_order
  ~imu_topic_template  default "/ximu_{name}/imu"
Topic "/imu_raw_recorder/info" (std_msgs/String, JSON) is written once per bag with the IMU list,
topics, model path, weight and height.
"""
import json
import os
import threading
from datetime import datetime

import rosbag
import rospy
from opensimrt_msgs.srv import SetFileNameSrv, SetFileNameSrvResponse
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from std_srvs.srv import Empty, EmptyResponse

SUFFIX = "_imu_raw.bag"


class ImuRawRecorder:
    def __init__(self):
        self.lock = threading.Lock()
        self.template = rospy.get_param("~imu_topic_template", "/ximu_{name}/imu")
        self.subs = {}
        self.bag = None
        self.recording = False
        self.count = {}
        self.final_name = "/tmp/" + datetime.now().strftime("%Y-%m-%d-%H-%M-%S") + SUFFIX
        self.subscribe()
        rospy.Service("~set_name_and_path", SetFileNameSrv, self.set_name_and_path)
        rospy.Service("~start_recording", Empty, self.start_recording)
        rospy.Service("~stop_recording", Empty, self.stop_recording)
        rospy.Service("~write_sto", Empty, self.write)
        rospy.Service("~clear_loggers", Empty, self.clear)
        rospy.Service("~clear", Empty, self.clear)
        rospy.on_shutdown(self.shutdown)

    @staticmethod
    def imu_names():
        for p in ("~imu_list", "/rqt_acquisition/imu_list", "/ik/imu_observation_order"):
            names = rospy.get_param(p, [])
            if names:
                return list(names)
        return []

    def subscribe(self):
        """(re)subscribe so the topics follow the IMU list of the current model"""
        names = self.imu_names()
        topics = {self.template.replace("{name}", n): n for n in names}
        for t in set(self.subs) - set(topics):
            self.subs.pop(t).unregister()
        for t in set(topics) - set(self.subs):
            self.subs[t] = rospy.Subscriber(t, Imu, self.callback, callback_args=t, queue_size=200, tcp_nodelay=True)
        if names:
            rospy.loginfo(f"imu_raw_recorder: recording {sorted(self.subs)}")
        else:
            rospy.logwarn("imu_raw_recorder: no IMU list yet (~imu_list, /rqt_acquisition/imu_list, /ik/imu_observation_order)")

    def callback(self, msg, topic):
        with self.lock:
            if self.recording and self.bag is not None:
                stamp = msg.header.stamp if msg.header.stamp.to_sec() > 0 else rospy.Time.now()
                self.bag.write(topic, msg, t=stamp)
                self.count[topic] = self.count.get(topic, 0) + 1

    def set_name_and_path(self, req):
        with self.lock:
            os.makedirs(req.path, exist_ok=True)
            self.final_name = os.path.join(req.path, datetime.now().strftime("%Y-%m-%d-%H-%M-%S") + req.name + SUFFIX)
            rospy.loginfo(f"imu_raw_recorder: next file {self.final_name}")
        return SetFileNameSrvResponse()

    def start_recording(self, req):
        self.subscribe()
        with self.lock:
            self._close()
            self._remove_active()
            self.count = {}
            self.bag = rosbag.Bag(self.final_name + ".active", "w")
            info = {"imu_list": self.imu_names(), "topics": sorted(self.subs),
                    "model_path": rospy.get_param("/rqt_acquisition/model_path", ""),
                    "weight": rospy.get_param("/rqt_acquisition/weight", -1),
                    "height": rospy.get_param("/rqt_acquisition/height", -1),
                    "units": "linear_acceleration m/s^2, angular_velocity rad/s, sensor frame; stamp = IMU time"}
            self.bag.write("/imu_raw_recorder/info", String(data=json.dumps(info)), t=rospy.Time.now())
            self.recording = True
            rospy.loginfo(f"imu_raw_recorder: started -> {self.final_name}.active")
        return EmptyResponse()

    def stop_recording(self, req):
        with self.lock:
            self.recording = False
            self._close()
            rospy.loginfo(f"imu_raw_recorder: stopped, messages per topic {self.count}")
        return EmptyResponse()

    def write(self, req):
        with self.lock:
            self.recording = False
            self._close()
            active = self.final_name + ".active"
            if os.path.exists(active):
                os.replace(active, self.final_name)
                rospy.loginfo(f"imu_raw_recorder: saved {self.final_name} ({sum(self.count.values())} messages)")
            else:
                rospy.logwarn("imu_raw_recorder: write_sto called but nothing was recorded")
        return EmptyResponse()

    def clear(self, req):
        with self.lock:
            self.recording = False
            self._close()
            self._remove_active()
            self.count = {}
        return EmptyResponse()

    def _close(self):
        if self.bag is not None:
            self.bag.close()
            self.bag = None

    def _remove_active(self):
        active = self.final_name + ".active"
        if os.path.exists(active):
            os.remove(active)
            rospy.logwarn(f"imu_raw_recorder: discarded unsaved {active}")

    def shutdown(self):
        with self.lock:
            self.recording = False
            self._close()  # an unsaved trial stays as <file>.active


if __name__ == "__main__":
    rospy.init_node("imu_raw_recorder")
    ImuRawRecorder()
    rospy.spin()
