#!/usr/bin/env python3

####################################
# Last update: 16/04/2025 16:00:50 #
####################################

#-----------------Follower (DroneID 4)------------------
import sys, os
import getpass

user = getpass.getuser()
sec_path_var = f'/home/{user}/swarm/{user}_ws/src'
sys.path.insert(0, sec_path_var)
sys.stdout = open(f'/home/{user}/swarm/{user}_ws/src/bhavya_tests/control_wifi.txt','w')

import formation_val
import math
from pymavlink import mavutil
from math import radians, cos, sin, sqrt, atan2
from time import sleep,time
import datetime
import subprocess
from wifi_sender_receiver import mavlink_sender_receiver # encryption module separated in xcrypt

#------- FCU connection ---------
fcu_addr =  '/dev/ttyACM0'
form_alt = formation_val.form_alt #formation altitude
#master_addr = 'udp:0.0.0.0:14555'
baud_rate = 57600
rfd_address = '/dev/ttyTHS1'

wifi_sender_receiver = mavlink_sender_receiver()
follower1 = wifi_sender_receiver.vehicle
follower1_id = follower1.target_system
wifi_sender_receiver.start_processes()

#------------- drone ID ----------------
#follower1_id = 4#current drone/self
#distance = {} #it will have distances calculated

#----------- formation1 Variables-----------
f1_distance = formation_val.f1_distance  #in right
f1_angle = formation_val.f1_angle #angular pos relative to leader
f1_min_pwm = formation_val.f1_min_pwm
f1_max_pwm = formation_val.f1_max_pwm

#----------- formation2 variables ---------------

f2_distance = formation_val.f2_distance
f2_angle = formation_val.f2_angle
f2_min_pwm = formation_val.f2_min_pwm
f2_max_pwm = formation_val.f2_max_pwm

#------------ formation3 variables ------------
f3_distance = formation_val.f3_distance
f3_angle = formation_val.f3_angle
f3_min_pwm = formation_val.f3_min_pwm
f3_max_pwm = formation_val.f3_max_pwm

#unchanged
tar_alt = formation_val.tar_alt
land_alt = formation_val.land_alt

master_height = formation_val.master_height

last_velocity = [0.0, 0.0, 0.0] #vx, vy, vz
last_global_pos = [0, 0, 0] #lat, lon, hdg
last_time_update  = time()

global_scale_factor = 1e7
local_scale_factor = 100

flight_mode = 4
#-------------- Functions -----------------------

def connect(connection_string):

    vehicle =  mavutil.mavlink_connection(connection_string)

    return vehicle

def arm(vehicle):
    #arm the drone
    vehicle.mav.command_long_send(vehicle.target_system, vehicle.target_component,mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
    
def VehicleMode(vehicle,mode):

    modes = ["STABILIZE", "ACRO", "ALT_HOLD", "AUTO", "GUIDED", "LOITER", "RTL", "CIRCLE","","LAND"]
    if mode in modes:
        mode_id = modes.index(mode)
    else:
        mode_id = 12
    vehicle.mav.set_mode_send(vehicle.target_system,mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,mode_id)
    
def drone_takeoff(vehicle, altitude):
    # Send MAVLink command to takeoff
    vehicle.mav.command_long_send(vehicle.target_system,vehicle.target_component,mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,0,0,0,0,0,0,0,altitude)

def get_home_location(vehicle):
    '''vehicle.mav.command_long_send(
        vehicle.target_system,
        vehicle.target_component,
        mavutil.mavlink.MAV_CMD_GET_HOME_POSITION,
        0,
        0,0,0,0,0,0,0
    )'''

    #msg = vehicle.recv_match(type ='HOME_POSITION', blocking = True, timeout = 1)
    msg = wifi_sender_receiver.get_self_data("HOME_POSITION")
    if msg:
        lat = msg.latitude / 1e7
        lon = msg.longitude / 1e7
        alt = msg.altitude / 1000
        return (lat, lon, alt)
    else:
        print("Home location not available \n")
        return (None, None, None)

def get_global_position(vehicle, home_lat, home_lon):
    if not hasattr(get_global_position, "last_position"):
        get_global_position.last_position = [home_lat, home_lon, 0]

    msg = wifi_sender_receiver.get_self_data("GLOBAL_POSITION_INT")
    print(f"Self global position {msg}")
    if msg:
        lat = msg.lat/1e7 # lat
        lon = msg.lon/1e7 # lon
        hdg = msg.hdg/1000  # alt
        get_global_position.last_position = [lat, lon, hdg]
        
    return get_global_position.last_position


def goto_waypoint(vehicle,latitude, longitude, altitude):
    msg = vehicle.mav.set_position_target_global_int_encode(
        time_boot_ms=10,
        target_system=vehicle.target_system,       # Target system (usually 1 for drones)
        target_component=vehicle.target_component,    # Target component (usually 1 for drones)
        coordinate_frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,  # Frame of reference for the coordinate system
        type_mask=0b0000111111111000,        # Bitmask to indicate which dimensions should be ignored (0b0000111111111000 means all ignored except position)
        lat_int=int(latitude * 1e7),       # Latitude in degrees * 1e7 (to convert to integer)
        lon_int=int(longitude * 1e7),      # Longitude in degrees * 1e7 (to convert to integer)
        alt=altitude,           # Altitude in meters (converted to millimeters)
        vx=0,                         # X velocity in m/s (not used)
        vy=0,                         # Y velocity in m/s (not used)
        vz=0,                         # Z velocity in m/s (not used)
        afx=0, afy=0, afz=0,                   # Accel x, y, z (not used)
        yaw=0, yaw_rate=0                       # Yaw and yaw rate (not used)
    )
    vehicle.mav.send(msg)


def relative_pos(leader_lat, leader_lon, distance_to_leader, leader_heading, angle_to_leader):
        # Convert heading to radians and calculate new heading
    EARTH_RADIUS = 6378137
    heading_rad = math.radians(leader_heading)
    new_heading_rad = heading_rad + math.radians(angle_to_leader)
    
    # Convert latitude and longitude to radians
    lat_rad = math.radians(leader_lat)
    lon_rad = math.radians(leader_lon)
    
    # Calculate the new latitude and longitude
    delta_lat = distance_to_leader * math.cos(new_heading_rad) / EARTH_RADIUS
    delta_lon = distance_to_leader * math.sin(new_heading_rad) / (EARTH_RADIUS * math.cos(lat_rad))
    
    new_lat_rad = lat_rad + delta_lat
    new_lon_rad = lon_rad + delta_lon
    
    # Convert the new latitude and longitude back to degrees
    new_lat = math.degrees(new_lat_rad)
    new_lon = math.degrees(new_lon_rad)
    
    return new_lat, new_lon

def set_wpnav_speed(vehicle, speed):
    """
    Modify the WPNAV_SPEED parameter.

    Args:
        vehicle: MAVLink vehicle connection object.
        speed: Desired speed in cm/s (e.g., 500 for 5 m/s).
    """
    # Send the parameter set command
    vehicle.mav.param_set_send(
        vehicle.target_system,          # Target system ID
        vehicle.target_component,       # Target component ID
        b'WPNAV_SPEED',                 # Parameter name (as bytes)
        float(speed),                   # New parameter value
        mavutil.mavlink.MAV_PARAM_TYPE_REAL32  # Data type of the parameter
    )

    print(f"Set WPNAV_SPEED to {speed} cm/s \n")

#################################################### POTENTIAL FIELD FUNCTION ######################################################################

def potential_field(current_lat, current_lon,position, goal_lat, goal_lon,d_goal, distance):
    # Constants

    k_att = 0.01       # Attractive force coefficient
    n=0.2
    repulsive_threshold = 8 # Distance threshold for repulsive force in meters
    cosine_current_lat = math.cos(current_lat)
    F_rep_x = {}
    F_rep_y = {}

    # drone_id = wifi_sender_receiver.received_mavlink_data.get('drone_ids', {})
    # leader_id = drone_id.get("leader")
    # followers_id = drone_id.get("followers")  
    t = datetime.datetime.now()
    print(t)
    # print(f"Leader id: {leader_id} Followers IDs: {followers_id}")


    if d_goal > 0.5:
        delta_x_goal = goal_lat - current_lat
        delta_y_goal = goal_lon - current_lon
        # F_att_x = k_att * delta_x_goal / distance["goal"] 
        # F_att_y = k_att * delta_y_goal * cosine_current_lat / distance["goal"] 
        F_att_x = k_att * delta_x_goal*d_goal **n
        F_att_y = k_att * delta_y_goal * cosine_current_lat*d_goal **n
        print(f'F_att_x, F_att_y = {F_att_x, F_att_y}, with desired goal dist:{d_goal} \n')
    else:
        F_att_x = 0
        F_att_y = 0
        print(f'F_att_x, F_att_y = {F_att_x, F_att_y}, with desired goal :{distance["goal"]} \n')

    # Check if any distance is below the repulsive threshold
    if any(float(dist) < repulsive_threshold for dist in distance.values()): 
        for id, dist in distance.items():
            if dist < repulsive_threshold and dist > 0:
                delta_x = position[id][0] - current_lat # lat difference
                delta_y = position[id][1] - current_lon  # lon difference
                
                # Repulsive force calculation
                F_rep_obs = -abs(math.tan((dist - 8) / 4))
                F_rep_x[id] = F_rep_obs * delta_x / dist
                F_rep_y[id] = F_rep_obs * delta_y * cosine_current_lat / dist
            else:
                F_rep_x[id] = 0
                F_rep_y[id] = 0
            
            print(f'F_rep_x[{id}], F_rep_y[{id}] = {F_rep_x[id]}, {F_rep_y[id]} \n')

    else:
        for id in distance.keys():
            F_rep_x[id] = 0
            F_rep_y[id] = 0
            print(f'F_rep_x[{id}], F_rep_y[{id}] = {F_rep_x[id]}, {F_rep_y[id]} \n')

    # Compute resultant forces
    F_x = F_att_x + sum(F_rep_x.values())
    F_y = F_att_y + sum(F_rep_y.values())

    F_net = math.sqrt(F_x**2 + F_y**2)
    print(f'F_net = {F_net} \n')

    # Check if any drone is too close
    close_check = any(dist <= 3 for dist in distance.values())

    # Velocity calculations
    if F_net > 0 and not close_check:
        v_max = 1
    elif F_net > 0 and close_check:
        v_max = 2
    else:
        v_max = 0

    v_north = (F_x * v_max / F_net) if F_net > 0 else 0
    v_east = (F_y * v_max / F_net) if F_net > 0 else 0

    print(f'v_north, v_east = {v_north, v_east} \n')
    
    return v_north, v_east

####################################################################################################################################################

def formation(angle_to_leader,distance_to_leader): #angle, distance relative to leader to maintain formation
    counter = 0
    while True:
        flag_avoided = False #
        position = {}  #stores position of all other drones
        drone_id = wifi_sender_receiver.received_mavlink_data.get('drone_ids', {})
        leader_id = drone_id.get("leader")
        followers_id = drone_id.get("followers")  
        print(f"Leader ID : {leader_id}")
        print(f"Followers IDs: {followers_id}")
        try:
            ######## leader ######
            leader_pos = wifi_sender_receiver.get_received_data(drone_id.get("leader"))["GLOBAL_POSITION_INT"]
            print(f'leader pos inside formation function: {leader_pos}')
            if leader_pos:
                counter+=1
                lat_lead = leader_pos.lat /global_scale_factor
                lon_lead = leader_pos.lon/global_scale_factor
                lead_yaw = leader_pos.hdg/local_scale_factor
                position[leader_id] = (lat_lead, lon_lead)
                print(f'Position dictionary of other drones: {position}')
                print(f"Leader Heading: {lead_yaw} deg.")
                goal_lat, goal_lon = relative_pos(lat_lead, lon_lead, distance_to_leader, lead_yaw, angle_to_leader )
                print(f'Goal location : {goal_lat, goal_lon}')
                ##### send msg to follower1 drone #############

                if counter==1:
                    set_wpnav_speed(follower1, 100)
                    sleep(0.1)
                    print("WPNAV speed changed.....Inside Formation function")
                    goto_waypoint(follower1,goal_lat, goal_lon,form_alt) #altitude 1
                    print("formation command sent.")
                    sleep(0.01)
            ######################### INSERTING COLLISION AVOIDANCE ALGORITHM #####################
                ###### Follower1 (self) #######
                msg2 = get_global_position(follower1, home_lat, home_lon)
                print(f'current position of self : {msg2}')
                distance = {}
                if msg2:
                    current_lat = msg2[0] # lat
                    current_lon = msg2[1] # lon
                d_goal= distance_between(current_lat, current_lon,goal_lat, goal_lon)    #this is distance["goal"]  (for purpose of collision avoidance algorithm)
                print(f'distance to goal location : {d_goal}')                   
                distance[leader_id] = distance_between(current_lat, current_lon, lat_lead, lon_lead)  # This is d_obs1 (for purpose of collision avoidance algorithm)
                print(f'distance to leader : {distance[leader_id]}')
                
                ###### other followers ######
                for id in followers_id:
                    follower_data= wifi_sender_receiver.get_received_data(id)["GLOBAL_POSITION_INT"]
                    print(follower_data)
                    if follower_data is not None:
                        print(f"follower data {follower_data}")
                        lat = follower_data.lat/1e7
                        lon = follower_data.lon/1e7
                        position[id] = (lat, lon)
                        print(position[id])
                        print(f'Position dictionary of other drones: {position}')
                        distance[id] = distance_between(current_lat, current_lon,lat,lon)
                        print(f'distance to follower {id} : {distance[id]}')
           
                while any(float(dist) < 8 for dist in distance.values()):
                    #flag_avoided = False
                    #follower_position = {}
                    ####### Leader ########
                    drone_id = wifi_sender_receiver.received_mavlink_data.get('drone_ids', {})
                    leader_id = drone_id.get("leader")
                    followers_id = drone_id.get("followers")  
                    print(f"Leader ID : {leader_id}")
                    print(f"Followers IDs: {followers_id}")
                    leader_pos = wifi_sender_receiver.get_received_data(drone_id.get("leader"))["GLOBAL_POSITION_INT"]
                    print(f"Leader pos inside Formation function for avoidance:{leader_pos}")
                    if leader_pos:
                        counter+=1
                        lat_lead = leader_pos.lat/1e7
                        lon_lead = leader_pos.lon/1e7
                        lead_yaw = leader_pos.hdg/100
                        position[leader_id] = (lat_lead, lon_lead)
                        print(f'Position dictionary of other drones: {position}')
                        goal_lat, goal_lon = relative_pos(lat_lead, lon_lead, distance_to_leader, lead_yaw, angle_to_leader )
                        print(f'Goal location : {goal_lat, goal_lon}')
                    
                    ##### Follower1 (Self) #####
                    msg2 = get_global_position(follower1, home_lat, home_lon)
                    distance = {}
                    if msg2:
                        current_lat = msg2[0] # lat
                        current_lon = msg2[1] # lon
                    d_goal = distance_between(current_lat, current_lon,goal_lat, goal_lon)    #this is distance["goal"]  (for purpose of collision avoidance algorithm)
                    print(f'distance to goal : {d_goal}')
                    distance[leader_id] = distance_between(current_lat, current_lon, lat_lead, lon_lead)  # This is d_obs1 (for purpose of collision avoidance algorithm)
                    print(f'distance to leader : {distance[leader_id]}')
                    
                    for id in followers_id:
                        follower_data= wifi_sender_receiver.get_received_data(id)["GLOBAL_POSITION_INT"]
                        print(follower_data) 
                        if follower_data is not None:
                            lat = follower_data.lat/1e7
                            lon = follower_data.lon/1e7
                            position[id] = (lat, lon)
                            print(f'current position of follower {id} : {position[id]}')
                            distance[id] = distance_between(current_lat, current_lon,lat,lon)
                            print(f'distance to follower {id} : {distance[id]}')
   
                    v_desired_x, v_desired_y = potential_field(current_lat, current_lon,position, goal_lat, goal_lon, d_goal, distance)
                    send_velocity_setpoint(follower1, v_desired_x, v_desired_y, 0)
                    sleep(0.01)
                    if all(float(dist) > 8 for dist in distance.values()):
                        flag_avoided = True
                        break 
                if flag_avoided == True:
                    goto_waypoint(follower1,goal_lat, goal_lon,form_alt)
                    sleep(0.01)
                    print("formation command sent.")           
            
            #######################################################################################
            if d_goal is not None:
                print(f"distance to formation: {d_goal:.2f} m.")
                if d_goal<=1:
                    sleep(1)
                    break

        except Exception as e:
            
            print(f"Exception: {e}")


def send_velocity_setpoint(vehicle, vx, vy, vz):

    # Send MAVLink command to set velocity
    vehicle.mav.set_position_target_local_ned_send(
        0,                          # time_boot_ms (not used)
        vehicle.target_system,       # target_system
        vehicle.target_component,    # target_component
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,  # frame
        0b0000111111000111,        # type_mask (only vx, vy, vz, yaw_rate)
        0, 0, 0,                    # position (not used)
        vx, vy, vz,                 # velocity in m/s
        0, 0, 0,                    # acceleration (not used)
        0, 0                        # yaw, yaw_rate (not used)
    )


def distance_between(current_lat, current_lon, leader_lat,leader_lon):    
    R = 6371000  # Earth radius in meters
    dlat = radians(current_lat - leader_lat)
    dlon = radians(current_lon - leader_lon)
    a = sin(dlat / 2)**2 + cos(radians(leader_lat)) * cos(radians(current_lat)) * sin(dlon / 2)**2
    c = 2 * atan2(sqrt(a), sqrt(1 - a))
    distance = R * c
    return distance 

def send_position_setpoint(vehicle, pos_x, pos_y, pos_z):

    # Send MAVLink command to set velocity
    vehicle.mav.set_position_target_local_ned_send(
        0,                          # time_boot_ms (not used)
        vehicle.target_system,       # target_system
        vehicle.target_component,    # target_component
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,  # frame
        0b110111111000,        # type_mask (only for postion)
        pos_x, pos_y, pos_z,   # position 
        0, 0, 0,                 # velocity in m/s (not used)
        0, 0, 0,                    # acceleration (not used)
        0, 0                        # yaw, yaw_rate (not used)0
    )

def geo_distance_components(lat1, lon1, lat2, lon2, tolerance, kp):
    # Earth's radius in meters
    R = 6378137

    # Convert degrees to radians
    lat1, lon1, lat2, lon2 = map(math.radians, [lat1, lon1, lat2, lon2])

    # Calculate differences
    delta_lat = lat2 - lat1
    delta_lon = lon2 - lon1

    # Normalize delta_lon to [-π, π]
    delta_lon = (delta_lon + math.pi) % (2 * math.pi) - math.pi

    # Debugging intermediate values
    mean_lat = (lat1 + lat2) / 2
    # North-South component (y): R * delta_lat
    y = R * delta_lat

    # East-West component (x): R * delta_lon * cos(mean_latitude)
    x = R * delta_lon * math.cos(mean_lat)

    print(f"x_dist_to_goal: {x:.2f}m, y_dist_to_goal: {y:.2f}m.")
    
    if abs(x) > tolerance :
        send_velocity_setpoint(follower1,last_velocity[0]*kp, last_velocity[1], 0)

    if abs(y) > tolerance:
        send_velocity_setpoint(follower1,last_velocity[0], last_velocity[1]*kp, 0) 
    else:
        pass        
    

def change_formation(angle_to_leader,distance_to_leader,form_alt,tar_alt):
    global last_velocity, last_time_update, last_global_pos, flight_mode, home_lat, home_lon, home_alt
    
    home_lat, home_lon, home_alt = get_home_location(follower1)
    lat,lon,_ = get_global_position(follower1, home_lat, home_lon)
    goto_waypoint(follower1,lat,lon,form_alt) #formation altitude
    #target_alt_check(follower1,form_alt)
    sleep(5)

    formation(angle_to_leader,distance_to_leader)
    nlat,nlon,_ = get_global_position(follower1, home_lat, home_lon)
    goto_waypoint(follower1,nlat,nlon,tar_alt) #final altitude
    #------ checkpoint for final altitude ------------------
    #target_alt_check(follower1,tar_alt)
    sleep(5)

def arming_check():
    #-------------------------------------arming checkpoint for follower from leader------------------------------
    while True:
        try:
            drone_id = wifi_sender_receiver.received_mavlink_data.get('drone_ids', {})
            print(drone_id)
            if drone_id:
                data = wifi_sender_receiver.get_received_data(drone_id.get("leader"))["DISTANCE_SENSOR"]#master_data(master,"DISTANCE_SENSOR")
                print(f'distance sensor reading : {data}')
                if data is not None:
                    alt = data.current_distance/local_scale_factor #rangefinder altitude (m.)
                    if alt >= master_height:
                        break

                print(f"Leader Altitude: {alt:.2f} m.")

        except Exception as e:
            print(f"Exception: {e}")


def target_alt_check(vehicle, height):
    #--------------------- checkpoint for target altitude --------------
    while True:
        try:
            msg = wifi_sender_receiver.get_self_data("DISTANCE_SENSOR") #rangefinder altitude
            if msg is not None:
                altitude = abs(msg.current_distance/local_scale_factor)
                print(f"Altitude: {altitude} m.")
                if altitude>(height-1):
                    sleep(1)
                    print("Target altitude reached.")
                    break
        except Exception as e:
            print(f"Exception: {e}")


def enable_data_stream(vehicle,stream_rate):

    # vehicle.wait_heartbeat()
    vehicle.mav.request_data_stream_send(
    vehicle.target_system, 
    vehicle.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_ALL,
    stream_rate,1)


def main():
    while True:
        change_formation(f1_angle,f1_distance,form_alt,tar_alt)
        sleep(10)
        
        change_formation(f2_angle, f2_distance, form_alt, tar_alt)
        sleep(10)
        
        change_formation(f3_angle, f3_distance, form_alt, tar_alt)
        sleep(10)
        
        change_formation(f1_angle,f1_distance,form_alt,tar_alt)
        sleep(10)
    

if __name__=="__main__":

    #-------------- arming and takeoff checkpoint
    arming_check()
    #---------- follower connection ---------
    # follower1 = connect(fcu_addr)#('tcp:127.0.0.1:5763')
    print("follower1 connected.")
    enable_data_stream(follower1,stream_rate=100)
    #----------guided mode ----------
    VehicleMode(follower1,"GUIDED")
    sleep(1)
    print("follower1 in GUIDED mode")

    #------- arm --------
    arm(follower1)
    sleep(1)
    print("arming the follower1")
    # #---------- guided takeoff -----------
    drone_takeoff(follower1,form_alt)
    sleep(10)
    print("taking off follower1")
    # target_alt_check(follower1,form_alt)
    #------------------- main ------------------
    main()


