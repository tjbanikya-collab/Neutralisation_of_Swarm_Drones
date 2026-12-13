Terminal 1
(QGroundControl)
cd ~/Downloads
./QGroundControl-x86_64.AppImage

terminal 2
(MicroXRCEAgent)
cd ~/uav_ws
source install/setup.bash
MicroXRCEAgent udp4 -p 8888


Terminal 3
(swarm drones)
cd ~/PX4-Autopilot 
export GZ_PARTITION=localhost && export GZ_IP=127.0.0.1 && PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 PX4_UXRCE_DDS_NS=px4_0 ./build/px4_sitl_default/bin/px4 -i 0

Terminal 4
(swarm drones)
cd ~/PX4-Autopilot 
export GZ_PARTITION=localhost && export GZ_IP=127.0.0.1 && PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 PX4_UXRCE_DDS_NS=px4_1 PX4_GZ_MODEL_POSE="2,0" ./build/px4_sitl_default/bin/px4 -i 1

Terminal 5
(swarm drones)
cd ~/PX4-Autopilot 
export GZ_PARTITION=localhost && export GZ_IP=127.0.0.1 && PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 PX4_UXRCE_DDS_NS=px4_2 PX4_GZ_MODEL_POSE="0,2" ./build/px4_sitl_default/bin/px4 -i 2

Terminal 6
(swarm drones)
cd ~/PX4-Autopilot 
export GZ_PARTITION=localhost && export GZ_IP=127.0.0.1 && PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 PX4_UXRCE_DDS_NS=px4_3 PX4_GZ_MODEL_POSE="2,2" ./build/px4_sitl_default/bin/px4 -i 3


Terminal 7
(enemy drones)
cd ~/PX4-Autopilot
export GZ_PARTITION=localhost && export GZ_IP=127.0.0.1 && PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 PX4_UXRCE_DDS_NS=px4_4 PX4_GZ_MODEL_POSE="40,40" ./build/px4_sitl_default/bin/px4 -i 4


Terminal 8
(python Node for swarm)
source /opt/ros/humble/setup.bash 
source ~/uav_ws/install/setup.bash 
cd ~/Algorithm/sitl_code/swarm_neutralisation
python3 code_swarm_go2.py

Terminal 9
(python Node for enemy)
source /opt/ros/humble/setup.bash 
source ~/uav_ws/install/setup.bash 
cd ~/Algorithm/sitl_code/swarm_neutralisation
python3 code_enemy_go2.py
