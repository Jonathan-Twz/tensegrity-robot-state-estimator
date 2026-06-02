#!/usr/bin/env python

from std_msgs.msg import Float32, Float32MultiArray

import rospy
import time
import termios
import sys
import threading
import numpy as np
import tty
from select import select

def getKey(settings, timeout):
    tty.setraw(sys.stdin.fileno())
    # sys.stdin.read() returns a string on Linux
    rlist, _, _ = select([sys.stdin], [], [], timeout)
    if rlist:
        key = sys.stdin.read(1)
    else:
        key = ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

def interpolation(orig, dest, steps):
  return np.linspace(orig, dest, steps).tolist()

def get_wps(FPS = 20):
    L = 0.45
    S = 0.12
    TIME_PER_WP = 3
    wps = np.array([[L, S, L, L, L, S],
                    [S, L, L, L, S, L],
                    [L, L, S, S, L, L],
                ])
    wps_interpolated = []
    for i in range(wps.shape[0]):
        wps_interpolated.extend(interpolation(wps[i%wps.shape[0]-1], wps[(i+1)%wps.shape[0]-1], FPS*TIME_PER_WP))
    wps_interpolated = np.array(wps_interpolated)
    wps_interpolated = np.hstack((wps_interpolated, np.zeros((wps_interpolated.shape[0], 3)))) # shape (FPS*TIME_PER_WP*3, 9)
    return wps_interpolated

def get_wps_right(FPS = 20, turn_ratio = 1.0):
    # L  = 0.45
    # S  = 0.15
    
    # Ll = 0.3
    # Sl = 0.1
    L = 0.5
    S = 0.15
    Ll = 0.3
    Sl = 0.05
    Ll = Ll * turn_ratio
    Sl = Sl * turn_ratio
    
    TIME_PER_WP = 3
    wps = np.array([[L, S, L, Ll, Ll, Sl],
                    [S, L, L, Ll, Sl, Ll],
                    [L, L, S, Sl, Ll, Ll]
                ])
    wps_interpolated = []
    for i in range(wps.shape[0]):
        wps_interpolated.extend(interpolation(wps[i%wps.shape[0]-1], wps[(i+1)%wps.shape[0]-1], FPS*TIME_PER_WP))
    wps_interpolated = np.array(wps_interpolated)
    wps_interpolated = np.hstack((wps_interpolated, np.zeros((wps_interpolated.shape[0], 3)))) # shape (FPS*TIME_PER_WP*3, 9)
    return wps_interpolated

def get_wps_left(FPS = 20, turn_ratio=1):
    # L  = 0.45
    # S  = 0.15
    
    # Ll = 0.3
    # Sl = 0.1
    L = 0.5
    S = 0.15
    Ll = 0.3
    Sl = 0.05
    Ll = Ll * turn_ratio
    Sl = Sl * turn_ratio
    
    TIME_PER_WP = 3
    wps = np.array([[Ll, Sl, Ll, L, L, S],
                    [Sl, Ll, Ll, L, S, L],
                    [Ll, Ll, Sl, S, L, L]
                ])
    wps_interpolated = []
    for i in range(wps.shape[0]):
        wps_interpolated.extend(interpolation(wps[i%wps.shape[0]-1], wps[(i+1)%wps.shape[0]-1], FPS*TIME_PER_WP))
    wps_interpolated = np.array(wps_interpolated)
    wps_interpolated = np.hstack((wps_interpolated, np.zeros((wps_interpolated.shape[0], 3)))) # shape (FPS*TIME_PER_WP*3, 9)
    return wps_interpolated

class PublisherThread(threading.Thread):
    def __init__(self, fps=20):
        super(PublisherThread, self).__init__()
        self.publisher = rospy.Publisher('ctrl_cmd', Float32MultiArray, queue_size=100)
        self.msg = Float32MultiArray()
        self.msg.data = [0.5 for _ in range(9)]
        self.num_actuators = 9
        self.fps = fps
        self.turn_ratio = 1.0
        self.wps = get_wps(self.fps)
        self.wps_right = get_wps_right(self.fps, self.turn_ratio)
        self.wps_left = get_wps_left(self.fps, self.turn_ratio)
        self.condition = threading.Condition()
        self.done = False
        self.state = 'h'
        self.state_prev = 'h'
        self.start()

    def run(self):
        idx = 0
        while not self.done:
            tic = time.time()
            self.condition.acquire()
            # State: FORWARD / BACKWARD
            if self.state == 'w':
                self.msg.data = self.wps[idx]
                idx = (idx + 1) % self.wps.shape[0]
            elif self.state == 's':
                self.msg.data = self.wps[idx]
                idx = (idx - 1) % self.wps.shape[0]
            
            # State: FR/BR, FL/BL
            elif self.state == 'e':
                self.msg.data = self.wps_right[idx]
                idx = (idx + 1) % self.wps_right.shape[0]
            elif self.state == 'd':
                self.msg.data = self.wps_right[idx]
                idx = (idx - 1) % self.wps_right.shape[0]
            elif self.state == 'q':
                self.msg.data = self.wps_left[idx]
                idx = (idx + 1) % self.wps_left.shape[0]
            elif self.state == 'a':
                self.msg.data = self.wps_left[idx]
                idx = (idx - 1) % self.wps_left.shape[0]
            
            # State: Change turn ratio
            elif self.state == 'i':
                self.turn_ratio += 0.2
                self.turn_ratio = max(min(self.turn_ratio, 1.0), 0.2)
                self.wps_left = get_wps_left(self.fps, self.turn_ratio)
                self.wps_right = get_wps_right(self.fps, self.turn_ratio)
                if self.state_prev != 'i':
                    self.state = self.state_prev
                print(f"turn ratio: {self.turn_ratio}")
            elif self.state == 'k':
                self.turn_ratio -= 0.2
                self.turn_ratio = max(min(self.turn_ratio, 1.0), 0.2)
                self.wps_left = get_wps_left(self.fps, self.turn_ratio)
                self.wps_right = get_wps_right(self.fps, self.turn_ratio)
                if self.state_prev != 'i':
                    self.state = self.state_prev
                print(f"turn ratio: {self.turn_ratio}")
            
            # State: Move sinusoidally
            elif self.state == 'u':
                self.msg.data = [round(0.5 + 0.1*np.sin(time.time()*np.pi/2), 3) for _ in range(self.num_actuators)]
            # State: STAND
            elif self.state == 'h':
                self.msg.data = [0.5 for _ in range(self.num_actuators)]
            
            self.state_prev = self.state
            exec_time = time.time() - tic
            self.condition.wait(max(0, 1.0/self.fps - exec_time))
            self.condition.release()
            self.publisher.publish(self.msg)
            
    def update(self, key):
        self.condition.acquire()
        self.state = key
        self.condition.notify()
        self.condition.release()
        
    def stop(self):
        self.done = True
        self.join()

if __name__ == "__main__":
    print("Press 'w' to move forward")
    print("Press 's' to move backward")
    print("Press 'q' to turn FL")
    print("Press 'a' to turn BL")
    print("Press 'e' to turn FR")
    print("Press 'd' to turn BR")
    print("=====================")
    print("Press 'i' and 'k' to increase/decrease turn ratio")
    print("Press 'u' to move sinusoidally")
    print("Press 'h' to stand still")
    settings = termios.tcgetattr(sys.stdin)
    FPS_CTRL = 50
    FPS_KEYBOARD = 20
    print(f"FPS_CTRL: {FPS_CTRL}, FPS_READ_KEYBOARD: {FPS_KEYBOARD}")
    print("\nStanding up now...")
    rospy.init_node('tensegrity_keybaord_controller', anonymous=True)
    publisher_thread = PublisherThread(FPS_CTRL)
    try: 
        while not rospy.is_shutdown():
            tic = time.time()
            key = getKey(settings, 0.9*1.0/FPS_KEYBOARD)
            if key == "\x03":
                print("Exiting...")
                break
            if key:
                publisher_thread.update(key)
            exe_time = time.time() - tic
            time.sleep(max(0, 1.0/FPS_KEYBOARD - exe_time))
    
    except Exception as e:
        print(e)
    finally:
        publisher_thread.stop()