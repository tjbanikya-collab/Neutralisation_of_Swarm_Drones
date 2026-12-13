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
PX4_SIM_MODEL=gz_x500 PX4_UXRCE_DDS_NS=px4_0 ./build/px4_sitl_default/bin/px4 -i 0

Terminal 4
(swarm drones)
PX4_SIM_MODEL=gz_x500 PX4_UXRCE_DDS_NS=px4_1 PX4_GZ_MODEL_POSE="2,0" ./build/px4_sitl_default/bin/px4 -i 1

Terminal 5
(swarm drones)
PX4_SIM_MODEL=gz_x500 PX4_UXRCE_DDS_NS=px4_2 PX4_GZ_MODEL_POSE="0,2" ./build/px4_sitl_default/bin/px4 -i 2

Terminal 6
(swarm drones)
PX4_SIM_MODEL=gz_x500 PX4_UXRCE_DDS_NS=px4_3 PX4_GZ_MODEL_POSE="2,2" ./build/px4_sitl_default/bin/px4 -i 3

Terminal 7
(swarm drones)
PX4_SIM_MODEL=gz_x500 PX4_UXRCE_DDS_NS=px4_4 PX4_GZ_MODEL_POSE="1,1" ./build/px4_sitl_default/bin/px4 -i 4

Terminal 8
(enemy drone)
PX4_SIM_MODEL=gz_x500 PX4_UXRCE_DDS_NS=px4_5 PX4_GZ_MODEL_POSE="100,100" ./build/px4_sitl_default/bin/px4 -i 5


Terminal 9
(python Node for swarm)
source ~/uav_ws/install/setup.bash 
cd ~/Algorithm/sitl_code/try
python3 code_swarm_go2.py

Terminal 10
(python Node for enemy)
source ~/uav_ws/install/setup.bash 
cd ~/Algorithm/sitl_code/try
python3 code_enemy_go2.py
