#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import os
import subprocess
import signal
from std_srvs.srv import Trigger, TriggerResponse
from openclaw_ucar.srv import SaveMap, SaveMapResponse, ListMaps, ListMapsResponse, LoadMap, LoadMapResponse, DeleteMap, DeleteMapResponse

class MapManager:
    def __init__(self):
        rospy.init_node('map_manager')
        
        # Paths
        script_dir = os.path.dirname(os.path.realpath(__file__))
        self.maps_dir = os.path.join(script_dir, '..', 'maps')
        if not os.path.exists(self.maps_dir):
            os.makedirs(self.maps_dir)
            
        self.mapping_process = None
        self.map_server_process = None
        
        # Services
        rospy.Service('~list_maps', ListMaps, self.handle_list_maps)
        rospy.Service('~save_map', SaveMap, self.handle_save_map)
        rospy.Service('~start_mapping', Trigger, self.handle_start_mapping)
        rospy.Service('~load_map', LoadMap, self.handle_load_map)
        rospy.Service('~delete_map', DeleteMap, self.handle_delete_map)
        
        rospy.loginfo("Map Manager started. Directory: %s", self.maps_dir)
        rospy.spin()

    def handle_list_maps(self, req):
        files = os.listdir(self.maps_dir)
        maps = [f.replace('.yaml', '') for f in files if f.endswith('.yaml')]
        return ListMapsResponse(success=True, maps=maps)

    def handle_save_map(self, req):
        map_path = os.path.join(self.maps_dir, req.map_name)
        rospy.loginfo("Saving map to: %s", map_path)
        
        try:
            # Use rosrun map_server map_saver
            subprocess.check_call(["rosrun", "map_server", "map_saver", "-f", map_path])
            return SaveMapResponse(success=True, message="Map saved successfully.")
        except Exception as e:
            return SaveMapResponse(success=False, message=str(e))

    def handle_start_mapping(self, req):
        if self.mapping_process and self.mapping_process.poll() is None:
            return TriggerResponse(success=False, message="Mapping already in progress.")
        
        try:
            # Kill existing map server if any
            if self.map_server_process:
                self.map_server_process.send_signal(signal.SIGINT)
                self.map_server_process = None
                
            rospy.loginfo("Starting Mapping (Cartographer)...")
            # Launch mapping
            self.mapping_process = subprocess.Popen(["roslaunch", "ucar_map", "cartographer_start.launch"])
            return TriggerResponse(success=True, message="Mapping started.")
        except Exception as e:
            return TriggerResponse(success=False, message=str(e))

    def handle_load_map(self, req):
        map_path = os.path.join(self.maps_dir, req.map_name + ".yaml")
        if not os.path.exists(map_path):
            return LoadMapResponse(success=False, message="Map file not found.")
            
        try:
            # Stop mapping if running
            if self.mapping_process:
                self.mapping_process.send_signal(signal.SIGINT)
                self.mapping_process = None
                
            # Stop previous map server
            if self.map_server_process:
                self.map_server_process.send_signal(signal.SIGINT)
            
            rospy.loginfo("Loading map & starting navigation: %s", map_path)
            # Start map server and navigation stack (AMCL + Move Base)
            # We use roslaunch to start the custom dynamic navigation file
            cmd = ["roslaunch", "openclaw_ucar", "navigation_dynamic.launch", "map_file:=" + map_path]
            self.map_server_process = subprocess.Popen(cmd)
            return LoadMapResponse(success=True, message="Map loaded and Navigation started.")
        except Exception as e:
            return LoadMapResponse(success=False, message=str(e))

    def handle_delete_map(self, req):
        yaml_path = os.path.join(self.maps_dir, req.map_name + ".yaml")
        pgm_path = os.path.join(self.maps_dir, req.map_name + ".pgm")
        rospy.loginfo("Deleting map: %s", req.map_name)
        
        try:
            if os.path.exists(yaml_path): os.remove(yaml_path)
            if os.path.exists(pgm_path): os.remove(pgm_path)
            return DeleteMapResponse(success=True, message="Map deleted.")
        except Exception as e:
            return DeleteMapResponse(success=False, message=str(e))

if __name__ == '__main__':
    try:
        MapManager()
    except rospy.ROSInterruptException:
        pass
