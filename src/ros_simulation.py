#!/usr/bin/env python

import rospy
from std_msgs.msg import Float32, Float32MultiArray
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Quaternion, Vector3
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker, MarkerArray

from tensegrity_msgs.msg import TensegrityKin, CableActuator

import mujoco
import mujoco_viewer

import time
import os
import numpy as np
import numpy.linalg as la
from scipy.spatial.transform import Rotation as R
np.set_printoptions(precision=3, suppress=True, linewidth=100)

from utils import cap_name_to_geom_index, \
                           cap_geom_index_pairs, cap_index_pairs, cap_color, cap_index_to_tendon_pairs, \
                           cap_geom_index, cap_geom_index_flatground, \
                           base_idx, base_idx_flatground, \
                           obs_geom_index, obs_geom_index_flatground, \
                           geom_index_to_cap_name, geom_index_to_cap_name_flatground

class MujocoSimulation():
    def __init__(self, xml):
        # Simulation setup
        self.model = mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(self.model)
        # TODO: add viewer settings
        if VIZ:
            self.viewer = mujoco_viewer.MujocoViewer(self.model, self.data, width=1024, height=768)

        mujoco.mj_resetData(self.model, self.data) # reset state and time
        
        # member variables
        self.init_time = rospy.Time.now() # wall time
        self.time = 0 # simulation time
        self.ctrl = [0, 0, 0, 0, 0, 0]
        self.imu = None
        self.geom_xmat = None
        self.geom_xpos = None
        self.tendon_length = None
        self.contact = None
        self.sensor = None
        self.gt_base_path = Path()
        self.counter = 0
        self.R_imu2body = np.eye(3)
        
        # print all geom names
        for i in range(self.model.ngeom):
            print(f"{i:2d} {self.model.geom(i).name:20s}")

    def get_contact_vector(self, contacts, sensor, time):
        """ get contact vector from contacts
        Returns:
            _type_: 6x1 binary vector
        """
        v = [0,0,0,0,0,0]
        for con in contacts:
            if (con.geom1 in obs_geom_index_flatground) and (con.geom2 in cap_geom_index_flatground):
                # without contact speed filter
                # v[cap_geom_index_flatground.index(con.geom2)] = 1
                
                # use contact speed to remove outliers
                cap_name = f"linvel_{geom_index_to_cap_name_flatground.get(con.geom2)}"
                con_vel = sensor(cap_name).data.copy()
                if la.norm(con_vel) < 0.05:
                    v[cap_geom_index_flatground.index(con.geom2)] = 1
                    # print(f"[  Valid contact] v={la.norm(con_vel):6.3f} time={time:7.4f}")
                # else:
                #     print(f"[Invalid contact] v={la.norm(con_vel):6.3f}")
            # DEBUG: bypass issue on downslope scene whose geom1 and geom2 are switched
            if (con.geom1 in cap_geom_index_flatground) and (con.geom2 in obs_geom_index_flatground):
                cap_name = f"linvel_{geom_index_to_cap_name_flatground.get(con.geom1)}"
                con_vel = sensor(cap_name).data.copy()
                if la.norm(con_vel) < 0.05:
                    v[cap_geom_index_flatground.index(con.geom1)] = 1
        return v
    
    def ctrl_callback(self, msg):
        # set the simualtion variable
        self.ctrl = msg.data
    
    def step(self):
        self.time = self.data.time
        self.geom_xpos = self.data.geom_xpos
        self.geom_xmat = self.data.geom_xmat
        self.tendon_length = self.data.ten_length
        self.contact   = self.data.contact
        self.sensor   = self.data.sensor
        
        # Quaternion in format (w,x,y,z), the same as TUM dataset
        self.geom_xquat = np.array([np.roll(R.from_matrix(rot.reshape(3,3)).as_quat(), 1) for rot in self.geom_xmat])
        
        # IMU message
        imu_msg = Imu()
        imu_msg.header.stamp = self.init_time + rospy.Duration.from_sec(self.time)
        imu_msg.header.frame_id = "imu"
        gyro = self.data.sensor('gyro').data.copy()
        acc  = self.data.sensor('accelerometer').data.copy()
        imu_msg.angular_velocity = Vector3(*gyro)
        imu_msg.linear_acceleration = Vector3(*acc)
        # rospy.loginfo(f"[{acc[0]:6.3f}, {acc[1]:6.3f}, {acc[2]:6.3f}], norm {la.norm(acc):6.3f}")
        # simulation quaternion WXYZ, ROS XYZW
        # Set initial imu orientation
        imu_msg.orientation = Quaternion(0.24315431, 0.75327284, -0.35530059, -0.49720971)
        self.imu = imu_msg
        
        # Ground truth base pose message
        pose = PoseStamped()
        pose.header.stamp = self.init_time + rospy.Duration.from_sec(self.time)
        pose.header.frame_id = "odom"
        # IMU position, also origin of the body frame, first pose needed in DRIFT ros_comm.yaml
        pose.pose.position.x = self.geom_xpos[base_idx_flatground][0] 
        pose.pose.position.y = self.geom_xpos[base_idx_flatground][1] 
        pose.pose.position.z = self.geom_xpos[base_idx_flatground][2] 
        pose.pose.orientation.x = self.geom_xquat[base_idx_flatground][1]
        pose.pose.orientation.y = self.geom_xquat[base_idx_flatground][2]
        pose.pose.orientation.z = self.geom_xquat[base_idx_flatground][3]
        pose.pose.orientation.w = self.geom_xquat[base_idx_flatground][0]
        self.gt_base_pose = pose
        
        # save gt pose to file for benchmark
        if LOG_BASE_POSE:
            with open("gt_base_pose.txt", "a") as f:
                f.write(f"{pose.header.stamp.to_sec()} {pose.pose.position.x} {pose.pose.position.y} {pose.pose.position.z} {pose.pose.orientation.x} {pose.pose.orientation.y} {pose.pose.orientation.z} {pose.pose.orientation.w}\n")
        
        # save imu to file
        # if LOG_IMU:
        #     with open("imu.txt", "a") as f:
        #         f.write(f"{imu_msg.header.stamp.to_sec()} {acc[0]} {acc[1]} {acc[2]} {gyro[0]} {gyro[1]} {gyro[2]}\n")

        # Ground truth base path message
        self.gt_base_path.header.stamp = self.init_time + rospy.Duration.from_sec(self.time)
        self.gt_base_path.header.frame_id = "odom"
        self.gt_base_path.poses.append(pose)

        # Endcap coordinate in world frame
        t_endcap = self.geom_xpos[cap_geom_index_flatground].reshape((6,3,1))
        R_endcap = self.geom_xmat[cap_geom_index_flatground].reshape((6,3,3))
        X_endcap = np.array([np.vstack((np.hstack((R_endcap[i], t_endcap[i])),
                            np.array([0,0,0,1]))) for i in range(len(t_endcap))])
        
        # Base coordinate in world frame
        t_base = self.geom_xpos[base_idx_flatground].reshape((3,1))
        R_base = self.geom_xmat[base_idx_flatground].reshape((3,3))
        # X_base = np.vstack((np.hstack((R_base, t_base)), np.array([0,0,0,1])))
        
        # Endcap position in base frame: x_gt
        try:
            X_base_inv = np.vstack((np.hstack((R_base.T, -R_base.T @ t_base)), np.array([0,0,0,1])))
            X_base_ = np.array([X_base_inv @ X_endcap[i] for i in range(len(X_endcap))])
            x_gt = X_base_[:, :3, 3].reshape((6,3))
        except: 
            rospy.logerr("Singular matrix when solving X_base")
            rospy.ROSInterruptException
        try:
            R_imu = R.from_quat(np.roll(self.data.sensor('quat_IMU').data.copy(), -1)).as_matrix()
            p_imu = np.array(self.data.sensor('pos_IMU').data.copy())
        except:
            R_imu = np.eye(3)
            p_imu = np.zeros((3,))
            # rospy.logwarn("sensor data error")
        
        # Ground truth kinematics message
        kin_msg = TensegrityKin()
        kin_msg.header.stamp = self.init_time + rospy.Duration.from_sec(self.time)
        kin_msg.header.frame_id = "body"
        kin_msg.contact = self.get_contact_vector(self.contact, self.sensor, self.time)
        x_gt = self.R_imu2body @ x_gt.T
        x_gt = x_gt.T
        # endcap position in base_link frame, shape (6,3)
        kin_msg.kinematics = x_gt.flatten().tolist()
        
        # Endcap visualization in ROS
        for idx in range(6):
            vec_local = np.array(kin_msg.kinematics).reshape((6,3))[idx]
            vec_global = R_imu @ vec_local + p_imu
            
            marker = endcap_marker_array.markers[idx]
            marker.id = idx
            marker.header.stamp = self.init_time + rospy.Duration.from_sec(self.time)
            marker.header.frame_id = "odom"
            # marker.header.frame_id = "map"
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = vec_global[0]
            marker.pose.position.y = vec_global[1]
            marker.pose.position.z = vec_global[2]
            marker.pose.orientation.x = 0
            marker.pose.orientation.y = 0
            marker.pose.orientation.z = 0
            marker.pose.orientation.w = 1
            marker.scale.x = 0.1
            marker.scale.y = 0.1
            marker.scale.z = 0.1
            if kin_msg.contact[idx] == 1:
                marker.color.a = 1.0
                marker.color.r = 0
                marker.color.g = 1
                marker.color.b = 0
            else:
                marker.color.a = 1.0
                marker.color.r = 1
                marker.color.g = 0
                marker.color.b = 0
        
        # Publisher
        pub_time.publish(self.time)
        c = CableActuator()
        c.header.stamp = self.init_time + rospy.Duration.from_sec(self.time)
        c.length = self.tendon_length
        # Pub at 100 hz: 
        if self.counter % 10 == 0:
            pub_tendon_len.publish(c)
            pub_imu.publish(self.imu)
            pub_endcap_marker_array.publish(endcap_marker_array)
            # pub_gt_base_pose.publish(self.gt_base_pose)
            # pub_gt_base_path.publish(self.gt_base_path)
            pub_kin_gt.publish(kin_msg)
        
        if self.ctrl == [0, 0, 0, 0, 0, 0]:
            # init state, no control
            self.data.ctrl = np.array(self.ctrl[:6])
        else:
            # offset controller in simulation
            self.data.ctrl = np.array(self.ctrl[:6]) - 0.5

        mujoco.mj_step(self.model, self.data)
        self.counter += 1

if __name__ == '__main__':
    try:
        if os.path.exists("gt_base_pose.txt"):
            os.remove("gt_base_pose.txt")
        LOG_IMU = True
        LOG_BASE_POSE = True
        LOG_IMU_TENDON_CONTACT = True
        VIZ = True
        rospy.init_node('tensegrity_mujoco_simulation_publisher', anonymous=True)
        
        xml = open("../config/3prism_jonathan_steady_side.xml").read()
        # xml = open("../config/3prism_jonathan_steady_side_downslope.xml").read()
        # xml = open("../config/3prism_jonathan_steady_side_3imu.xml").read()
        simulation = MujocoSimulation(xml)
        
        endcap_marker_array = MarkerArray()
        for i in range(6):
            endcap_marker_array.markers.append(Marker())
        
        # ROS publishers
        pub_tendon_len = rospy.Publisher('/tendon_length', CableActuator, queue_size=100)
        pub_time = rospy.Publisher('/sim_time', Float32, queue_size=100)  
        pub_imu = rospy.Publisher('/vectornav/IMU', Imu, queue_size=100)
        # pub_gt_base_pose = rospy.Publisher('/pose_base_gt', PoseStamped, queue_size=100)
        # pub_gt_base_path = rospy.Publisher('/path_base_gt', Path, queue_size=100)
        pub_endcap_marker_array = rospy.Publisher('/endcap_markers_gt', MarkerArray, queue_size=100)
        pub_kin_gt = rospy.Publisher('/tensegrity_kin_gt', TensegrityKin, queue_size=100)     
           
        # ROS subscribers
        sub_ctrl_cmd = rospy.Subscriber('/ctrl_cmd', Float32MultiArray, simulation.ctrl_callback)
        
        # Main loop
        counter = 0
        while not rospy.is_shutdown():
            if (VIZ and simulation.viewer.is_alive) or not VIZ:
                tic = time.time()
                simulation.step()
                if VIZ and counter % 50 == 0: # 20Hz
                    simulation.viewer.render()
                counter += 1
                toc = time.time()
                # ROS method
                rospy.Rate(1000).sleep()
                # More accurate
                # time.sleep(max(1/1000 - (toc-tic), 0))
                if counter % 1000 == 0:
                    rospy.loginfo(f"Step time: {toc-tic:8.5f}")
        
    except rospy.ROSInterruptException or KeyboardInterrupt:
        if VIZ:
            simulation.viewer.close()
    
    finally:
        if VIZ:
            simulation.viewer.close()
