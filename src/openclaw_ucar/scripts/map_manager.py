#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import os
import subprocess
import signal
from std_srvs.srv import Trigger, TriggerResponse, SetBool, SetBoolResponse
from openclaw_ucar.srv import SaveMap, SaveMapResponse, ListMaps, ListMapsResponse, LoadMap, LoadMapResponse, DeleteMap, DeleteMapResponse, ClearRegion, ClearRegionResponse
from openclaw_ucar.srv import SaveRoute, SaveRouteResponse, ListRoutes, ListRoutesResponse, LoadRoute, LoadRouteResponse, DeleteRoute, DeleteRouteResponse
from std_msgs.msg import String
import yaml
import json

class MapManager:
    def __init__(self):
        rospy.init_node('map_manager')
        
        # Paths
        script_dir = os.path.dirname(os.path.realpath(__file__))
        self.maps_dir = os.path.join(script_dir, '..', 'maps')
        self.routes_dir = os.path.join(script_dir, '..', 'routes')
        if not os.path.exists(self.maps_dir):
            os.makedirs(self.maps_dir)
        if not os.path.exists(self.routes_dir):
            os.makedirs(self.routes_dir)
            
        self.mapping_process = None
        self.map_server_process = None
        self.voice_direction_process = None
        self.heart_dance_process = None
        
        # Route State Publisher (Latched)
        self.active_route_pub = rospy.Publisher('/openclaw/active_route', String, queue_size=1, latch=True)
        
        # Services
        rospy.Service('~list_maps', ListMaps, self.handle_list_maps)
        rospy.Service('~save_map', SaveMap, self.handle_save_map)
        rospy.Service('~start_mapping', Trigger, self.handle_start_mapping)
        rospy.Service('~load_map', LoadMap, self.handle_load_map)
        rospy.Service('~delete_map', DeleteMap, self.handle_delete_map)
        rospy.Service('~clear_region', ClearRegion, self.handle_clear_region)
        rospy.Service('~toggle_voice_direction', SetBool, self.handle_toggle_voice_direction)
        rospy.Service('~toggle_heart_dance', SetBool, self.handle_toggle_heart_dance)
        
        # Route Services
        rospy.Service('~list_routes', ListRoutes, self.handle_list_routes)
        rospy.Service('~save_route', SaveRoute, self.handle_save_route)
        rospy.Service('~load_route', LoadRoute, self.handle_load_route)
        rospy.Service('~delete_route', DeleteRoute, self.handle_delete_route)
        
        rospy.loginfo("Map Manager started. Directory: %s", self.maps_dir)
        
        # Auto-load first map if available (Prioritize my_map)
        rospy.Timer(rospy.Duration(2.0), self._auto_load_timer_cb, oneshot=True)
        # Auto-load first route if available (after map load)
        # rospy.Timer(rospy.Duration(5.0), self._auto_load_route_timer_cb, oneshot=True)
        
        rospy.spin()

    def _auto_load_timer_cb(self, event):
        self._auto_load_first_map()

    def _auto_load_route_timer_cb(self, event):
        self._auto_load_first_route()

    def handle_list_maps(self, req):
        files = os.listdir(self.maps_dir)
        maps = [f.replace('.yaml', '') for f in files if f.endswith('.yaml')]
        return ListMapsResponse(success=True, maps=maps)

    def _auto_load_first_map(self):
        """Pick the first map (priority my_map) and load it automatically."""
        try:
            files = os.listdir(self.maps_dir)
            maps = sorted([f.replace('.yaml', '') for f in files if f.endswith('.yaml')])
            
            if maps:
                # Prioritize 'my_map' if available
                first_map = "my_map" if "my_map" in maps else maps[0]
                rospy.loginfo("Auto-loading map: %s", first_map)
                
                # Mock a request object for handle_load_map
                class MockRequest:
                    def __init__(self, name):
                        self.map_name = name
                
                self.handle_load_map(MockRequest(first_map))
            else:
                rospy.logwarn("No maps found in %s. Please create/scan a map first.", self.maps_dir)
        except Exception as e:
            rospy.logerr("Error during auto-load map: %s", str(e))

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
            # More aggressive cleanup of existing navigation nodes
            rospy.loginfo("Cleaning up old navigation processes...")
            try:
                subprocess.call(["pkill", "-f", "move_base"])
                subprocess.call(["pkill", "-f", "amcl"])
                subprocess.call(["pkill", "-f", "map_server"])
                rospy.sleep(1.0) # Grace period
            except: pass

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

    def handle_clear_region(self, req):
        yaml_path = os.path.join(self.maps_dir, req.map_name + ".yaml")
        pgm_path = os.path.join(self.maps_dir, req.map_name + ".pgm")
        if not os.path.exists(yaml_path) or not os.path.exists(pgm_path):
            return ClearRegionResponse(success=False, message="Map files not found.")
            
        try:
            with open(yaml_path, 'r') as f:
                map_info = yaml.safe_load(f)
            
            resolution = map_info.get('resolution', 0.05)
            origin = map_info.get('origin', [0, 0, 0])
            origin_x, origin_y = origin[0], origin[1]
            
            def get_pixel_bounds(width, height):
                c1 = int((req.x_min - origin_x)/resolution)
                c2 = int((req.x_max - origin_x)/resolution)
                r1 = int(height - 1 - (req.y_min - origin_y)/resolution)
                r2 = int(height - 1 - (req.y_max - origin_y)/resolution)
                c1, c2 = sorted([c1, c2])
                r1, r2 = sorted([r1, r2])
                c1 = max(0, min(width, c1))
                c2 = max(0, min(width, c2))
                r1 = max(0, min(height, r1))
                r2 = max(0, min(height, r2))
                return c1, r1, c2, r2

            try:
                import cv2
                img = cv2.imread(pgm_path, cv2.IMREAD_GRAYSCALE)
                if img is None: raise Exception("CV2 read None")
                height, width = img.shape
                c1, r1, c2, r2 = get_pixel_bounds(width, height)
                img[r1:r2, c1:c2] = 254
                cv2.imwrite(pgm_path, img)
            except Exception:
                from PIL import Image
                img = Image.open(pgm_path)
                width, height = img.size
                pixels = img.load()
                c1, r1, c2, r2 = get_pixel_bounds(width, height)
                for x in range(c1, c2):
                    for y in range(r1, r2):
                        pixels[x, y] = 254
                img.save(pgm_path)
            
            rospy.loginfo("Region cleared in map %s.", req.map_name)

            class AttrDict: pass
            req_load = AttrDict()
            req_load.map_name = req.map_name
            self.handle_load_map(req_load)
            
            return ClearRegionResponse(success=True, message="Map updated successfully. Reloading map to display changes.")
            
        except Exception as e:
            return ClearRegionResponse(success=False, message=str(e))

        except Exception as e:
            return ClearRegionResponse(success=False, message=str(e))

    # --- Route Management ---

    def handle_list_routes(self, req):
        try:
            files = os.listdir(self.routes_dir)
            routes = sorted([f.replace('.json', '') for f in files if f.endswith('.json')])
            return ListRoutesResponse(success=True, routes=routes)
        except Exception as e:
            return ListRoutesResponse(success=False, routes=[])

    def handle_save_route(self, req):
        try:
            file_path = os.path.join(self.routes_dir, req.route_name + ".json")
            # Validate JSON string
            data = json.loads(req.route_json)
            with open(file_path, 'w') as f:
                json.dump(data, f, indent=2)
            rospy.loginfo("Saved route: %s", req.route_name)
            return SaveRouteResponse(success=True, message="Route saved successfully.")
        except Exception as e:
            return SaveRouteResponse(success=False, message="Save error: " + str(e))

    def handle_load_route(self, req):
        try:
            file_path = os.path.join(self.routes_dir, req.route_name + ".json")
            if not os.path.exists(file_path):
                return LoadRouteResponse(success=False, message="Route file not found.")
            
            with open(file_path, 'r') as f:
                content = f.read()
            
            # Publish to active route topic
            self.active_route_pub.publish(content)
            rospy.loginfo("Loaded route: %s", req.route_name)
            return LoadRouteResponse(success=True, message="Route loaded and broadcasted.")
        except Exception as e:
            return LoadRouteResponse(success=False, message="Load error: " + str(e))

    def handle_delete_route(self, req):
        try:
            file_path = os.path.join(self.routes_dir, req.route_name + ".json")
            if os.path.exists(file_path):
                os.remove(file_path)
                return DeleteRouteResponse(success=True, message="Route deleted.")
            return DeleteRouteResponse(success=False, message="Route not found.")
        except Exception as e:
            return DeleteRouteResponse(success=False, message="Delete error: " + str(e))

    def _auto_load_first_route(self):
        """Find the first saved route and load it automatically."""
        try:
            files = os.listdir(self.routes_dir)
            routes = sorted([f.replace('.json', '') for f in files if f.endswith('.json')])
            if routes:
                first_route = routes[0]
                rospy.loginfo("Auto-loading route: %s", first_route)
                
                class MockRequest:
                    def __init__(self, name):
                        self.route_name = name
                
                self.handle_load_route(MockRequest(first_route))
            else:
                rospy.loginfo("No routes found to auto-load.")
        except Exception as e:
            rospy.logerr("Error auto-loading route: %s", str(e))

    def handle_toggle_voice_direction(self, req):
        enable = req.data
        rospy.loginfo("Toggle Voice Direction Detection: %s", enable)
        try:
            if enable:
                if self.voice_direction_process and self.voice_direction_process.poll() is None:
                    return SetBoolResponse(success=True, message="Voice direction detection already running.")
                
                # Make sure to kill any existing voice processes to prevent conflicts
                try:
                    subprocess.call(["pkill", "-f", "voice_control"])
                    rospy.sleep(0.5)
                except: pass
                
                rospy.loginfo("Starting Voice Direction Detection...")
                self.voice_direction_process = subprocess.Popen(["roslaunch", "xf_mic_asr_offline", "test_angle_detection.launch"])
                return SetBoolResponse(success=True, message="Voice direction detection started successfully.")
            else:
                if self.voice_direction_process:
                    self.voice_direction_process.send_signal(signal.SIGINT)
                    self.voice_direction_process = None
                
                # Aggressively kill to release USB resources immediately
                try:
                    subprocess.call(["pkill", "-f", "voice_control"])
                except: pass
                
                rospy.loginfo("Voice Direction Detection stopped.")
                return SetBoolResponse(success=True, message="Voice direction detection stopped successfully.")
        except Exception as e:
            rospy.logerr("Error toggling voice direction: %s", str(e))
            return SetBoolResponse(success=False, message=str(e))

    def handle_toggle_heart_dance(self, req):
        enable = req.data
        rospy.loginfo("Toggle Heart Dance: %s", enable)
        try:
            from geometry_msgs.msg import Twist
            if enable:
                if self.heart_dance_process and self.heart_dance_process.poll() is None:
                    return SetBoolResponse(success=True, message="Heart dance already running.")
                
                # Make sure to kill any existing dance processes to prevent conflicts
                try:
                    subprocess.call(["pkill", "-f", "heart_dance"])
                except: pass
                
                rospy.loginfo("Starting Heart Dance...")
                self.heart_dance_process = subprocess.Popen(["rosrun", "openclaw_ucar", "heart_dance.py"])
                return SetBoolResponse(success=True, message="Heart dance started! Enjoy the show!")
            else:
                if self.heart_dance_process:
                    self.heart_dance_process.send_signal(signal.SIGINT)
                    self.heart_dance_process = None
                
                try:
                    subprocess.call(["pkill", "-f", "heart_dance"])
                except: pass
                
                # Publish zero velocity to ensure it stops immediately
                stop_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
                rospy.sleep(0.1)
                stop_pub.publish(Twist())
                
                rospy.loginfo("Heart Dance stopped.")
                return SetBoolResponse(success=True, message="Heart dance stopped successfully.")
        except Exception as e:
            rospy.logerr("Error toggling heart dance: %s", str(e))
            return SetBoolResponse(success=False, message=str(e))

if __name__ == '__main__':
    try:
        MapManager()
    except rospy.ROSInterruptException:
        pass
