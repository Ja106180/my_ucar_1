#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Simple HTTP Server for OpenClaw Web Dashboard.
Hosts the 'www' directory on port 8080.
"""

import os
import sys
import rospy

# For Python 2/3 compatibility
if sys.version_info[0] < 3:
    import SimpleHTTPServer
    import SocketServer
    Handler = SimpleHTTPServer.SimpleHTTPRequestHandler
else:
    import http.server
    import socketserver
    Handler = http.server.SimpleHTTPRequestHandler

def main():
    rospy.init_node('web_host', anonymous=True)
    port = rospy.get_param('~port', 8000)
    
    # Get the directory of this script
    script_dir = os.path.dirname(os.path.realpath(__file__))
    # The 'www' directory is expected to be in the same package as the script
    # We navigate to the package root (one level up from scripts/) then to www/
    www_dir = os.path.join(script_dir, '..', 'www')
    
    if not os.path.exists(www_dir):
        rospy.logerr("Web Dashboard: 'www' directory not found at %s", www_dir)
        return

    os.chdir(www_dir)
    
    # Allow port reuse to avoid "address already in use" errors on restart
    try:
        if sys.version_info[0] < 3:
            SocketServer.TCPServer.allow_reuse_address = True
            httpd = SocketServer.TCPServer(("", port), Handler)
        else:
            socketserver.TCPServer.allow_reuse_address = True
            httpd = socketserver.TCPServer(("", port), Handler)
            
        rospy.loginfo("Web Dashboard hosted at http://<robot_ip>:%d", port)
        rospy.loginfo("Serving files from: %s", www_dir)
        
        # Run the server in a way that respects ROS shutdown
        while not rospy.is_shutdown():
            httpd.handle_request()
            
    except Exception as e:
        rospy.logerr("Web Dashboard Server failed: %s", str(e))

if __name__ == '__main__':
    main()
