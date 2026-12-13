#!/usr/bin/env python3 
import sys, os
import getpass

user = getpass.getuser()
sec_path = f'/home/{user}/swarm/{user}_ws/src/security'
sys.path.insert(0, sec_path)

import socket
import multiprocessing
from multiprocessing import Process, Manager, Value
from time import time, sleep, perf_counter
from pymavlink import mavutil
from pymavlink.dialects.v20 import v20 as mavlink #common 
from concurrent.futures import ThreadPoolExecutor
import logging
import redis
# from monitor import monitor_system_psutil, start_tshark_capture, start_tcpdump_capture
import json
import serial
from threading import Lock
import binascii
import datetime
import psutil
import getpass
import xcrypt

# === Create timestamped log directory ===
user = getpass.getuser()
print(user)
script_dir = os.path.dirname(os.path.abspath(__file__))
base_log_dir = os.path.join(script_dir, "wifi_logs")
timestamp = datetime.datetime.now().strftime("%d-%m-%Y_%H-%M-%S")
run_log_dir = os.path.join(base_log_dir, f"{timestamp}")
os.makedirs(run_log_dir, exist_ok=True)

# initialise redis client
r = redis.Redis()  

class mavlink_sender_receiver:
    
    @staticmethod 
    def setup_logger(name, log_file):
        logger = logging.getLogger(name)
        logger.setLevel(logging.INFO)
        handler = logging.FileHandler(log_file,'w+')
        handler.setFormatter(logging.Formatter('%(asctime)s, %(message)s'))
        logger.addHandler(handler)
        return logger 

    global thr_logger
    thr_logger = setup_logger('ThroughputLogger', os.path.join(run_log_dir, 'wifi_thr.log'))

    @staticmethod
    def throughput_logger(tx_bytes, rx_bytes, stop_flag, interval=1):
        start_time = time()
        total_tx = 0
        total_rx = 0

        thr_logger.info("Started throughput tracking (cumulative mode).")

        while not stop_flag.value:
            sleep(interval)
            with tx_bytes.get_lock():
                tx = tx_bytes.value
                tx_bytes.value = 0
            with rx_bytes.get_lock():
                rx = rx_bytes.value
                rx_bytes.value = 0

            total_tx += tx
            total_rx += rx
            elapsed = time() - start_time

            if elapsed > 0:
                avg_tx_rate = total_tx / elapsed
                avg_rx_rate = total_rx / elapsed
            else:
                avg_tx_rate = avg_rx_rate = 0

            thr_logger.info(
                f"[CUMULATIVE THROUGHPUT] TX total: {total_tx} B | RX total: {total_rx} B | "
                f"TX rate: {avg_tx_rate:.2f} B/s | RX rate: {avg_rx_rate:.2f} B/s | "
                f"Elapsed: {elapsed:.3f}s"
            )

            print(
                f"[CUMULATIVE THROUGHPUT] TX total: {total_tx} B | RX total: {total_rx} B | "
                f"TX rate: {avg_tx_rate:.2f} B/s | RX rate: {avg_rx_rate:.2f} B/s | "
                f"Elapsed: {elapsed:.3f}s"
            )
        

    def __init__(self): 
        
        # ports and baud rates for vehicle and RFD900x
        self.vehicle_address = '/dev/ttyACM0'
        self.vehicle_baud_rate = 57600
        self.listen_port = 14555
        self.broadcast_ip = "255.255.255.255"
        self.udp_socket = None
        self.vehicle = None
        self.mavlink_connection = None
        
        # drone IDs and data types
        self.valid_drone_ids = {2,4,5,6}
        self.valid_data_types = {
            "GLOBAL_POSITION_INT", "RC_CHANNELS", "DISTANCE_SENSOR",
            "HEARTBEAT", "HOME_POSITION", "GPS_RAW_INT", "ATTITUDE"
        }
        self.mav = mavlink.MAVLink(None)
        
        # throughput tracking
        self.tx_bytes = Value('i', 0)  # Shared counter for transmitted bytes
        self.rx_bytes = Value('i', 0)  # Shared counter for received bytes
        self.stop_flag = Value('b', False)  # Shared flag to stop the logger process
        
        # manager to handle shared data between processes
        self.manager = Manager() 
        self.received_mavlink_data = self.manager.dict()
        self.self_mavlink_data = self.manager.dict()
        
        # keep track of active drones
        self.last_seen = self.manager.dict()
        self.timeout = 2 

        # processes and threads
        self.receiver_process = None
        self.sender_process = None
        self.monitor_process = None
        self.throughput_process = None
        
        # signalling and concurrency
        self.stop_event = multiprocessing.Event()
        self.executor = ThreadPoolExecutor(max_workers=4)
        self.throughput_lock = Lock()
        
        # loggers
        self.sender_logger = self.setup_logger('SenderLogger', os.path.join(run_log_dir, 'wifi_sender.log'))
        self.receiver_logger = self.setup_logger('ReceiverLogger', os.path.join(run_log_dir, 'wifi_receiver.log'))     
        self.cpu_ram_logger = self.setup_logger('CPURAMLogger',os.path.join(run_log_dir, 'wifi_cpu_ram.log'))
        # self.iv_sender_logger = self.setup_logger('IVLoggerS',os.path.join(run_log_dir,'iv_sender.log'))
        # self.iv_receiver_logger = self.setup_logger('IVLoggerR',os.path.join(run_log_dir,'iv_receiver.log'))
        
        # create connections and other initialisations
        self.connect_to_vehicle()
        self.create_socket()
        self.create_mavlink_connection()
        self.enable_data_stream(100)
        self.initialise_self_shared_dictionary()
        # start_tshark_capture() # uncomment to start tshark capture
        # start_tcpdump_capture() # uncomment to start tcpdump capture
        
        self.self_drone_id  = self.vehicle.target_system
        print(f"System ID set to {self.self_drone_id}") 

################################################ VEHICLE AND SOCKET CREATION #########################################################
    
    def connect_to_vehicle(self):
        
        # conncet to vehicle
        self.vehicle = mavutil.mavlink_connection(self.vehicle_address, self.vehicle_baud_rate, source_system = 5) # change source_system for each drone
        if self.vehicle is None:
            raise Exception(f"Failed to connect to {self.vehicle_address}")
        self.sender_logger.info("Vehicle connected ")
        
        # wait for the first heartbeat
        self.vehicle.wait_heartbeat()
        print("Vehicle connected and heartbeat from vehicle received")
        self.sender_logger.info("Heartbeat from vehicle received ")
        
        return self.vehicle
        
    def create_socket(self):
        """Create a UDP socket and enable broadcasting."""
        self.udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_socket.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)  # Enable broadcasting
        print("Socket created and broadcasting enabled")
        self.sender_logger.info("Socket created and broadcasting enabled")
        
    def create_mavlink_connection(self):
        
        if self.mavlink_connection is None:
            
            self.mavlink_connection = mavutil.mavlink_connection(f"udp:0.0.0.0:{self.listen_port}")
            print(f"Listening on UDP port {self.listen_port}...")
            self.receiver_logger.info(f"Listening on UDP port {self.listen_port}...")
        
        if self.mavlink_connection is None:
            raise Exception(f"Failed to create MAVLink connection on port {self.listen_port}")
    
        
    def close_socket(self):
        """Close the UDP socket."""
        if self.udp_socket:
            self.udp_socket.close()
            self.sender_logger.info("Socket closed")
            self.receiver_logger.info("Socket closed")
        else:
            self.sender_logger.info("Socket already closed")
            self.receiver_logger.info("Socket already closed")
            
    ################################################ THROUGHPUT TRACKING #########################################################
    
    def track_throughput(self, num_bytes, direction="tx"):
        if direction == "tx":
            with self.tx_bytes.get_lock():
                self.tx_bytes.value += num_bytes
        else:
            with self.rx_bytes.get_lock():
                self.rx_bytes.value += num_bytes
                
    def monitor_system_psutil(self):
        self.cpu_ram_logger.info("Monitoring system usage started. ")
        while True:
            try:
                cpu_usage = psutil.cpu_percent(interval=1)
                memory_usage = psutil.virtual_memory().used // (1024*1024)  # Convert bytes to MB
                self.cpu_ram_logger.info(f"CPU Usage (%):{cpu_usage} %,Memory Usage in MB:{memory_usage}")
            except Exception as e:
                self.cpu_ram_logger.error(f"Exception in monitor_system_usage: {e}")
                   
    ################################################ SENDER ##################################################################
    
    def enable_data_stream(self,stream_rate):

        self.vehicle.wait_heartbeat()
        self.vehicle.mav.request_data_stream_send(
        self.vehicle.target_system, 
        self.vehicle.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_ALL,
        stream_rate,1)
    
    def initialise_self_shared_dictionary(self):
        
        for key in self.valid_data_types:
            self.self_mavlink_data[key] = None
            
    def get_self_data(self, key=None):
        
        if key in self.valid_data_types:
            return self.self_mavlink_data.get(key, None) # None for fallback if key not found
        return self.self_mavlink_data
    
    def broadcast_on_redis(self,message):
        
        """ Broadcasts the MAVLink message on Redis so that it can be shared with other processes
        that are not in the same process space or using a different interpretor. """
        r.set("self_drone_id",self.self_drone_id)  # Store the drone ID in Redis
        message_type = message.get_type()
        try:
            
            if message_type == "BAD_DATA" or message_type is None:
                pass
            
            elif message_type == "GLOBAL_POSITION_INT":

                data = {
                        "lat": message.lat,
                        "lon": message.lon,
                        "alt": message.alt,
                        "hdg": message.hdg
                        }
                r.set('self_gps', json.dumps(data))
                
            elif message_type == "ATTITUDE":
                r.set("self_yaw", message.yaw)
                
            elif message_type == "GPS_RAW_INT":
                r.set("sat_count", message.satellites_visible)
                
            else:
                pass
                
        except Exception as e:
            self.sender_logger.info(f"Error sending data to Redis: {e}")
        
        
    def send_mavlink_data(self, vehicle):
        
        xcrypt.mavshield_cipher_init()

        while True:
            
            # verify connection with vehicle and RFD900x
            if not self.vehicle:
                self.sender_logger.info("Reconnecting to vehicle")
                self.connect_to_vehicle()
            
            if not self.udp_socket:
                self.sender_logger.info("Recreating socket")
                self.create_socket()

            try:
                
                # fetch messages only from  predefined data types
                msg = vehicle.recv_match(type=list(self.valid_data_types), blocking=False)
                if not msg:
                    continue
                msg_type = msg.get_type()

                if msg_type == "BAD_DATA" or msg_type is None:
                    pass
                
                # update self_mavlink_data with the latest message
                self.self_mavlink_data[msg_type] = msg 
                
                # broadcast the data on redis
                # self.broadcast_on_redis(msg)
                
                #get sequence number of mavlink packet
                seq_num_e = msg.get_seq()
                
                # broadcast data  
                buf_e = msg.get_msgbuf()
                time_to_encrypt, vehicle_mav_data = xcrypt.mavshield_xcrypt_message(buf_e, seq_num_e) # for xcrypt
                self.udp_socket.sendto(vehicle_mav_data, (self.broadcast_ip, self.listen_port))  # Broadcasting to all drones
                self.track_throughput(len(vehicle_mav_data), direction="tx")
                self.sender_logger.info(f"Sent at {time()},Encryption time:{time_to_encrypt},Data sent: {msg}") # msg is unencrypted data
                
                sleep(0.01)
            except Exception as e:
                
                self.sender_logger.info(f"Error in send mavlink data: {e}")
            
                
    ############################################## RECEIVER ###############################################################
        
    def get_received_data(self, drone_id):
        
        if drone_id:
            
            return self.received_mavlink_data.get(drone_id)
        
        return self.received_mavlink_data
    
    def receive_mavlink_data(self):
        
        xcrypt.mavshield_cipher_init()
        
        while True : #not self.stop_event.is_set():
            
            try:
                
                if not self.mavlink_connection or self.mavlink_connection.fd is None:
                    
                    self.create_mavlink_connection()
                
                mavlink_data = self.mavlink_connection.recv_match(blocking=False) # timeout = 5
                
                recv_time = time()   
                              
                if mavlink_data: 
                    
                    raw_bytes = mavlink_data.get_msgbuf()
                                                                                             
                    ####################################### DECRYPTION ################################################
                    # MAVLink sequence number is the 5th byte (index 4).
                    if raw_bytes and raw_bytes[0] == 0xfd and len(raw_bytes) >= 5:
                        seq_num_d = raw_bytes[4]
                    else:
                        # Fallback for unexpected format
                        seq_num_d = 0 
                    
                    time_to_decrypt, rcv_data_bytes = xcrypt.mavshield_xcrypt_message(raw_bytes, seq_num_d) # for xcrypt
                    decoded_msg = self.mav.decode(rcv_data_bytes)

                    ####################################################################################################                    
                    
                    if decoded_msg:
            
                        drone_id = decoded_msg.get_srcSystem()  # Assuming this method extracts drone ID
                        # self.receiver_logger.info(f"Received at {recv_time}, ID {drone_id}, Decryption time {time_to_decrypt}, Decoded data {decoded_msg}")
                                                                                                                   
                    # Check if the drone ID is valid
                    if drone_id not in self.valid_drone_ids:
                        self.receiver_logger.warning(f"Received data from invalid drone ID: {drone_id}. Skipping...")
                        continue  # Skip processing if drone 
                    
                    if drone_id == self.self_drone_id:
                        pass
                    else:
                        self.track_throughput(len(raw_bytes), direction="rx")
                        self.receiver_logger.info(f"Received at {recv_time}, ID {drone_id}, Decryption time {time_to_decrypt}, Decoded data {decoded_msg}")

                     
                    if 'drone_ids' not in self.received_mavlink_data:
                        self.received_mavlink_data['drone_ids'] = self.manager.dict({"leader": None, "followers": []})

                    drone_ids = self.received_mavlink_data['drone_ids']
                    self.last_seen[drone_id] = time()
                    if drone_id == 2:
                        if drone_ids['leader'] != drone_id:
                            drone_ids['leader'] = drone_id
                            self.receiver_logger.info(f"Leader drone {drone_id} has connected.")
                    elif drone_id not in drone_ids['followers'] and drone_id != self.self_drone_id:
                        # Add the drone_id to followers list if not already present
                        drone_ids['followers'].append(drone_id)
                        self.receiver_logger.info(f"New follower drone {drone_id} has connected.")
                        
                    self.update_leader_and_followers()
                    self.executor.submit(self.process_mavlink_messages, decoded_msg)
                                           
                else: 
                    pass
                    
            except Exception as e:
                
                self.receiver_logger.info(f"Error in receive mavlink data: {e}")
                
    def process_mavlink_messages(self, mavlink_data):

        if mavlink_data is None:
            return

        mavlink_data_type = mavlink_data.get_type()
        drone_id = mavlink_data.get_srcSystem()
      
        self.initialise_shared_dictionary(drone_id)

        if mavlink_data_type == "GLOBAL_POSITION_INT":
            self.received_mavlink_data[drone_id]["GLOBAL_POSITION_INT"] = mavlink_data
               
        elif mavlink_data_type == "RC_CHANNELS":
            self.received_mavlink_data[drone_id]["RC_CHANNELS"] = mavlink_data
            
        elif mavlink_data_type == "DISTANCE_SENSOR":
            self.received_mavlink_data[drone_id]["DISTANCE_SENSOR"] = mavlink_data
            
        elif mavlink_data_type == "HEARTBEAT":
            self.received_mavlink_data[drone_id]["HEARTBEAT"] = mavlink_data
            
        else:
            pass 

    def initialise_shared_dictionary(self, drone_id):
        if drone_id not in self.received_mavlink_data:
            self.received_mavlink_data[drone_id] = self.manager.dict({ 
                "GLOBAL_POSITION_INT": None,
                "RC_CHANNELS": None,
                "DISTANCE_SENSOR": None,
                "HEARTBEAT":None,
                "drone_id": drone_id  # optional, remove if not needed
            })
        
        if 'drone_ids' not in self.received_mavlink_data:
            self.received_mavlink_data['drone_ids'] = self.manager.dict()

    def update_leader_and_followers(self):

        current_time = time()
        active_ids = []

        for drone_id in list(self.last_seen.keys()):
            if current_time - self.last_seen[drone_id] > self.timeout:
                del self.last_seen[drone_id]
                if drone_id in self.received_mavlink_data:
                    del self.received_mavlink_data[drone_id]
                self.receiver_logger.info(f"Drone {drone_id} timed out and was removed.")
            else:
                active_ids.append(drone_id)


        # all_drone_ids = [drone_id for drone_id in self.received_mavlink_data.keys() if drone_id != 'drone_ids']

        leader_id = 2 if 2 in active_ids else None # replace with all_drone_ids if not using timeout
        followers = [drone_id for drone_id in active_ids if drone_id != leader_id and drone_id != self.self_drone_id]

        # Convert to managed types
        drone_ids = self.manager.dict()
        drone_ids['leader'] = leader_id
        drone_ids['followers'] = self.manager.list(followers)
        self.received_mavlink_data['drone_ids'] = drone_ids

        # self.receiver_logger.info(f"Updated leader: {leader_id}, followers: {list(drone_ids['followers'])}")
    
    ############################################################ PROCESSES ##############################################################
    
    def start_sending(self):
        
        if not self.sender_process or not self.sender_process.is_alive():
            
            self.sender_process = multiprocessing.Process(target = self.send_mavlink_data, args = (self.vehicle,))
            self.sender_process.start()
            self.sender_logger.info("Started sending MAVLink messages...")

    def start_receiving(self):
        
        if not self.receiver_process or not self.receiver_process.is_alive():
            
            self.receiver_process = multiprocessing.Process(target=self.receive_mavlink_data)
            self.receiver_process.start()
            self.receiver_logger.info("Start receiving...")

    def start_monitoring(self):

        if not self.monitor_process or not self.monitor_process.is_alive():
            self.monitor_process = multiprocessing.Process(target=self.monitor_system_psutil)
            self.monitor_process.start()
            
    from multiprocessing import Process
    
    def start_throughput_tracking(self):
        
        if not self.throughput_process or not self.throughput_process.is_alive():
            self.throughput_process = Process(target=self.throughput_logger,args=(self.tx_bytes, self.rx_bytes, self.stop_flag))
            self.throughput_process.start()

            
    def start_processes(self):
        
        self.start_sending()
        self.start_receiving()
        self.start_monitoring()
        self.start_throughput_tracking()
        
    def stop_processes(self):
       
        self.stop_event.set()  # Set the stop event to stop the processs
       
        if self.receiver_process and self.receiver_process.is_alive():
            self.receiver_process.join()  # Wait for the process to finish
        if self.sender_process and self.sender_process.is_alive():
            self.sender_process.join()  # Wait for the process to finish
        if self.monitor_process and self.monitor_process.is_alive():
            self.monitor_process.join()  # Wait for the process to finish
            
        self.close_socket()
        self.vehicle.close()
        self.mavlink_connection.close()
        print("Processes have been stopped.")
        
def main():
    
    wifi_sender_receiver = mavlink_sender_receiver()

    try:
        
       wifi_sender_receiver.start_processes()

    except mavutil.mavlink.MAVError as e:
        print(f"Mavlink Error: {e}")

    except serial.serialutil.SerialException as e:
        print(f"serial error : {e}")

    except KeyboardInterrupt:
        print("Keyboard Interrupt, Stop...")
        
    except Exception as e:
        print(f"Exception occured:{e}")

    finally:
        
        wifi_sender_receiver.stop_processes()
        sys.exit(0)

if __name__ == "__main__":
    main()

   