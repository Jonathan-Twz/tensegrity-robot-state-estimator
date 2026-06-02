#!/usr/bin/env python

import rospy
from std_msgs.msg import Float32, Float32MultiArray
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Quaternion, Vector3
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker, MarkerArray

from tensegrity_msgs.msg import TensegrityKin, CableActuator
from vicon_bridge.msg import Markers

import numpy as np
import numpy.linalg as la
np.set_printoptions(precision=3, suppress=True, linewidth=100)

from utils import cap_index_to_tendon_pairs
                        
from scipy.spatial.transform import Rotation as R
from scipy.optimize import minimize

class Reconstructor():
    def __init__(self) -> None:
        self.L_rod = 1.376
        self.corrected_cable_len = None
        # init endcap pos in base frame
        self.last_x = np.array([[-0.    , -0.    ,  0.688 ],
                                [ 0.    ,  0.    , -0.688 ],
                                [ 0.0442, -0.6186,  0.4216],
                                [ 0.2671,  0.524 , -0.312 ],
                                [-0.5254, -0.2666,  0.3107],
                                [ 0.6195, -0.0448, -0.4196]]).flatten()
        self.est_x = self.last_x.reshape((6, 3))
        self.d_offset = 0.0
        self.time = None
        self.contact_vec = None
    
    def callback_reconstruction(self, msg):
        self.corrected_cable_len = msg.length
        self.time = msg.header.stamp
        
        constraints = (
            # {'type': 'eq', 'fun': lambda x: la.norm(x[0:3] - x[3:6]) - self.L_rod},  # redundant constraint
            {'type': 'eq', 'fun': lambda x: la.norm(x[6:9] - x[9:12]) - self.L_rod},
            {'type': 'eq', 'fun': lambda x: la.norm(x[12:15] - x[15:18]) - self.L_rod},
            {'type': 'eq', 'fun': lambda x: x[0] - 0},
            {'type': 'eq', 'fun': lambda x: x[1] - 0},
            {'type': 'eq', 'fun': lambda x: x[2] - self.L_rod/2 + self.d_offset},
            {'type': 'eq', 'fun': lambda x: x[3] - 0},
            {'type': 'eq', 'fun': lambda x: x[4] - 0},
            {'type': 'eq', 'fun': lambda x: x[5] + self.L_rod/2 + self.d_offset},
            {'type': 'ineq', 'fun': self.ineqcons1},
            {'type': 'ineq', 'fun': self.ineqcons2},
            {'type': 'ineq', 'fun': self.ineqcons3},
            {'type': 'ineq', 'fun': self.ineqcons4},
            {'type': 'ineq', 'fun': self.ineqcons5},
            {'type': 'ineq', 'fun': self.ineqcons6}
        )
        
        bound_endcap_pos = [(-self.L_rod, self.L_rod)] * 18
        
        res = minimize(self.obj_func, self.last_x, constraints=constraints, bounds=bound_endcap_pos, 
                       method="SLSQP", options={'disp': False, 'ftol': 1e-4})
        if res.success:
            self.est_x = res.x.reshape((6, 3))
            self.last_x = res.x
            rospy.loginfo_once("Optimization success")
        else:
            rospy.logwarn("Optimization failed at time %.3f: %s" % (self.time.to_sec(), res.message))
            
        self.publish_kin()
        
    def callback_contact(self, msg):
        """ listen to kinematics topic (gt or mocap), and get the endcap contact vector.
        Args:
            msg (TensegrityKin): only contact vector are extracted out
        """
        # contact from the mocap z-position and velocity in real world robot
        # use simulation gt contact in simulation
        # TODO: should try with contact estimator
        self.contact_vec = msg.contact
        
    def publish_kin(self):
        """ publish TensegrityKin message to ROS, from self.time, self.contact and self.est_x.flatten()
        """
        kin_msg = TensegrityKin()
        kin_msg.header.stamp = self.time
        kin_msg.header.frame_id = "body"
        kin_msg.contact = self.contact_vec
        kin_msg.kinematics = self.est_x.flatten()
        pub_kin.publish(kin_msg)
        
    def obj_func(self, X):
        """objective function with input as X,
            as size of 18, representing 6 endcaps' position.
        """
        cost = 0
        for idx, (u, v) in enumerate(cap_index_to_tendon_pairs):
            upos = X[u*3:(u+1)*3]
            vpos = X[v*3:(v+1)*3]
            # cost between estimated and gt bar length
            l_est = la.norm(upos - vpos)
            # TODO: compensate the endcap radius
            # l_measured = self.corrected_cable_len[idx] + 0.762 # 0.175 #* (1+0.05*np.random.rand())
            l_measured = self.corrected_cable_len[idx]
            cost += (l_est - l_measured)**2
        return cost
    
    def ineqcons1(self, x):
        x_cap0, x_cap1 = x[0:3], x[3:6]
        x_cap2, x_cap3 = x[6:9], x[9:12]
        x_cap4, x_cap5 = x[12:15], x[15:18]
        c_0 = np.mean([x_cap0, x_cap1], axis=0) # shape (3,)
        c_1 = np.mean([x_cap2, x_cap3], axis=0)
        c_2 = np.mean([x_cap4, x_cap5], axis=0)
        v_cap01 = x_cap1 - x_cap0
        v_cap23 = x_cap3 - x_cap2
        v_cap45 = x_cap5 - x_cap4
        v_c01 = c_1 - c_0
        v_c12 = c_2 - c_1
        v_c20 = c_0 - c_2
        # cross product of two vectors dot v_cap23 should be negative
        return -np.cross(v_c01, v_c12) @ v_cap23
    
    def ineqcons2(self, x):
        x_cap0, x_cap1 = x[0:3], x[3:6]
        x_cap2, x_cap3 = x[6:9], x[9:12]
        x_cap4, x_cap5 = x[12:15], x[15:18]
        c_0 = np.mean([x_cap0, x_cap1], axis=0) # shape (3,)
        c_1 = np.mean([x_cap2, x_cap3], axis=0)
        c_2 = np.mean([x_cap4, x_cap5], axis=0)
        v_cap01 = x_cap1 - x_cap0
        v_cap23 = x_cap3 - x_cap2
        v_cap45 = x_cap5 - x_cap4
        v_c01 = c_1 - c_0
        v_c12 = c_2 - c_1
        v_c20 = c_0 - c_2
        # cross product of two vectors dot v_cap45 should be negative
        return -np.cross(v_c12, v_c20) @ v_cap45
    
    def ineqcons3(self, x):
        x_cap0, x_cap1 = x[0:3], x[3:6]
        x_cap2, x_cap3 = x[6:9], x[9:12]
        x_cap4, x_cap5 = x[12:15], x[15:18]
        c_0 = np.mean([x_cap0, x_cap1], axis=0) # shape (3,)
        c_1 = np.mean([x_cap2, x_cap3], axis=0)
        c_2 = np.mean([x_cap4, x_cap5], axis=0)
        v_cap01 = x_cap1 - x_cap0
        v_cap23 = x_cap3 - x_cap2
        v_cap45 = x_cap5 - x_cap4
        v_c01 = c_1 - c_0
        v_c12 = c_2 - c_1
        v_c20 = c_0 - c_2
        # cross product of two vectors dot v_cap01 should be negative
        return -np.cross(v_c20, v_c01) @ v_cap01
    
    def ineqcons4(self, x):
        x_cap0, x_cap1 = x[0:3], x[3:6]
        x_cap2, x_cap3 = x[6:9], x[9:12]
        x_cap4, x_cap5 = x[12:15], x[15:18]
        return (x_cap0 - x_cap4)@(x_cap5 - x_cap1)
    
    def ineqcons5(self, x):
        x_cap0, x_cap1 = x[0:3], x[3:6]
        x_cap2, x_cap3 = x[6:9], x[9:12]
        x_cap4, x_cap5 = x[12:15], x[15:18]
        return (x_cap2 - x_cap0)@(x_cap1 - x_cap3)
    
    def ineqcons6(self, x):
        x_cap0, x_cap1 = x[0:3], x[3:6]
        x_cap2, x_cap3 = x[6:9], x[9:12]
        x_cap4, x_cap5 = x[12:15], x[15:18]
        return (x_cap4 - x_cap2)@(x_cap3 - x_cap5)


if __name__ == "__main__":
    rospy.init_node("Tensegrity_shape_reconstruction")
    rate = rospy.Rate(100)
    re = Reconstructor()
    pub_kin = rospy.Publisher("/tensegrity_kin", TensegrityKin, queue_size=20)
    rospy.Subscriber("/tendon_length", CableActuator, re.callback_reconstruction)
    rospy.Subscriber("/tensegrity_kin_gt", TensegrityKin, re.callback_contact)
    
    rospy.spin()