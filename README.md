<p align="center">
<!--   <img src="assets/figs/unidrive-logo.png" align="center" width="20%"> -->
  
  <h3 align="center"><strong>Tensegrity Robot Proprioceptive State Estimation with Geometric Constraints</strong></h3>

  <p align="center">
      <a href="https://jonathan-twz.github.io/" target='_blank'>Wenzhe Tong</a><sup>1</sup>&nbsp;&nbsp;&nbsp;
      <a href="https://tzuyuan.github.io/" target='_blank'>Tzu-Yuan Lin</a><sup>1</sup>&nbsp;&nbsp;&nbsp;
      <a href="https://www.linkedin.com/in/jonathanmi6/" target='_blank'>Jonathan Mi</a><sup>1</sup>&nbsp;&nbsp;&nbsp;
      <a href="https://www.linkedin.com/in/yicheng-jiang-635842213/?locale=en_US" target='_blank'>Yicheng Jiang</a><sup>1</sup>&nbsp;&nbsp;&nbsp;
      <a href="https://name.engin.umich.edu/people/ghaffari-maani/" target='_blank'>Maani Ghaffari</a><sup>1</sup>&nbsp;&nbsp;&nbsp;
      <a href="https://robotics.umich.edu/profile/xiaonan-sean-huang/" target='_blank'>Xiaonan Huang</a><sup>1</sup>
  <br />
  <sup>1</sup>University of Michigan, Ann Arbor&nbsp;&nbsp;&nbsp;
  </p>
</p>

<p align="center">
  <a href="https://arxiv.org/abs/2410.24226" target='_blank'>
    <img src="https://img.shields.io/badge/Paper-%F0%9F%93%83-slategray">
  </a>

  <!-- TODO: update project page -->
  <a href="https://github.com/Jonathan-Twz/tensegrity-robot-state-estimator" target='_blank'>
    <img src="https://img.shields.io/badge/Project-%F0%9F%94%97-lightblue">
  </a>

  <!-- TODO: update demo link -->
  <a href="https://github.com/Jonathan-Twz/tensegrity-robot-state-estimator" target='_blank'>
    <img src="https://img.shields.io/badge/Demo-%F0%9F%8E%AC-pink">
  </a>
  
  <!-- <a href="" target='_blank'>
    <img src="https://img.shields.io/badge/%E4%B8%AD%E8%AF%91%E7%89%88-%F0%9F%90%BC-red">
  </a> -->
  
  <!-- TODO: update visitor badge -->
  <a href="" target='_blank'>
    <img src="https://visitor-badge.laobi.icu/badge?page_id=Jonathan-Twz.tensegrity-robot-state-estimator&left_color=gray&right_color=firebrick">
  </a>
</p>

## About  

`tensegrity robot state estimator` is a novel framework designed to estimate the 3-bar tensegrity robot shape and pose. 
- To the best of our knowledge, this work is the first proprioceptive Invariant Extended Kalman Filter (InEKF) state estimator that can estimate both shape and pose of the 3-bar tensegrity robot.
- We introduced a measurement model tailored to the kinematics of tensegrity robots.
- We  incorporated geometric properties of the 3-bar tensegrity robot as constratins in the robot shape reconstruction process using constrained optimization.

## Framework
| <img src="assets/figs/state-estimation-framework.png" align="center" width="95%"> |
| :-: | 
| Both real-world or simulated IMU and cable length sensors are inputs into an optimization-based robot shape reconstruction algorithm. The reconstructed shape provides the positions of the robot’s endcaps in the body frame. Next, the computed kinematics, based on the contact points between the endcaps and ground, are utilized within a contact-aided Invariant EKF to estimate the robot pose. Finally, the global endcap positions are computed by transforming the reconstructed shape into the body pose within a global frame. |

## Requirments:
### Python 3.8+ with:
- mujoco == 2.3.3
- mujoco-python-viewer
- ROS1(noetic)

### Setup DRIFT submodule
- Follow the instructions in [DRIFT](./drift/README.md)

## How to run:

### Collect rosbag in simulation::
```bash
roscore

python src/ros_simulation.py

python src/ros_controller.py

rosbag record -a
```

### Run state estimation:
```bash
python src/ros_reconstruction.py

rosrun drift three_bar_tensegity

rosbag play --queue=1000 <bagfile> --clock
```

## Citation
If you find this work helpful for your research, please kindly consider citing our papers:

```bibtex
@article{tong2025tensegrity,
  title={Tensegrity robot proprioceptive state estimation with geometric constraints},
  author={Tong, Wenzhe and Lin, Tzu-Yuan and Mi, Jonathan and Jiang, Yicheng and Ghaffari, Maani and Huang, Xiaonan},
  journal={IEEE Robotics and Automation Letters},
  volume={10},
  number={4},
  pages={4069--4076},
  year={2025},
  publisher={IEEE}
}
```


## License

This work is under the <a rel="license" href="">MIT License</a>, while some specific implementations in this codebase might be with other licenses. Kindly refer to [LICENSE](assets/LICENSE) for a more careful check, if you are using our code for commercial matters.