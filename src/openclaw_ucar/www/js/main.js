/**
 * OpenClaw UCAR Web Dashboard - Main JS
 * Connects Web UI to ROS via rosbridge.
 */

const robotIP = window.location.hostname;
const ros = new ROSLIB.Ros({
    url: `ws://${robotIP}:9090`
});

// UI elements
const connStatus = document.getElementById('conn-status');
const robotPose = document.getElementById('robot-pose');
const videoFeed = document.getElementById('video-feed');

// ROS Topics
const cmdVelTopic = new ROSLIB.Topic({
    ros: ros,
    name: '/cmd_vel',
    messageType: 'geometry_msgs/Twist'
});

// Connection handling
ros.on('connection', () => {
    connStatus.textContent = '在线';
    connStatus.className = 'status-badge online';
    initializeDashboard();
});
ros.on('error', () => {
    connStatus.textContent = '连接错误';
    connStatus.className = 'status-badge offline';
});
ros.on('close', () => {
    connStatus.textContent = '离线';
    connStatus.className = 'status-badge offline';
});

// Movement state
let currentTwist = {
    linear: { x: 0, y: 0, z: 0 },
    angular: { x: 0, y: 0, z: 0 }
};
let moveInterval = null;
let activeJoysticks = 0;
const MAX_LINEAR = 0.5;  // m/s
const MAX_ANGULAR = 1.0; // rad/s

function initializeDashboard() {
    // A. Video Feed
    videoFeed.src = `http://${robotIP}:8080/stream?topic=/usb_cam/image_raw&type=mjpeg&width=640&height=480`;

    // B. Map Viewer
    const viewer = new ROS2D.Viewer({
        divID: 'map-canvas',
        width: document.getElementById('map-canvas').offsetWidth,
        height: document.getElementById('map-canvas').offsetHeight
    });

    const gridClient = new ROS2D.OccupancyGridClient({
        ros: ros,
        rootObject: viewer.scene,
        continuous: true
    });

    gridClient.on('change', () => {
        viewer.scaleToDimensions(gridClient.currentGrid.width, gridClient.currentGrid.height);
        viewer.shift(gridClient.currentGrid.pose.position.x, gridClient.currentGrid.pose.position.y);
    });

    // C. Click Navigation
    viewer.scene.addEventListener('stagemousedown', (event) => {
        const coords = viewer.scene.globalToRos(event.stageX, event.stageY);
        const goal = new ROSLIB.Message({
            header: { frame_id: 'map', stamp: { secs: 0, nsecs: 0 } },
            pose: {
                position: { x: coords.x, y: coords.y, z: 0 },
                orientation: { x: 0, y: 0, z: 0, w: 1 }
            }
        });
        new ROSLIB.Topic({ ros: ros, name: '/move_base_simple/goal', messageType: 'geometry_msgs/PoseStamped' }).publish(goal);
    });

    // D. Dual Joysticks (Mecanum Support)
    
    // Left Joystick: Translation (x, y)
    const managerLeft = nipplejs.create({
        zone: document.getElementById('joystick-left'),
        mode: 'static',
        position: { left: '50%', top: '50%' },
        color: '#00ffcc'
    });

    // Right Joystick: Rotation (z)
    const managerRight = nipplejs.create({
        zone: document.getElementById('joystick-right'),
        mode: 'static',
        position: { left: '50%', top: '50%' },
        color: '#ff3366'
    });

    const startHeartbeat = () => {
        if (!moveInterval) {
            moveInterval = setInterval(() => {
                cmdVelTopic.publish(new ROSLIB.Message(currentTwist));
            }, 50); // 20Hz
        }
    };

    const stopHeartbeat = () => {
        if (activeJoysticks <= 0 && moveInterval) {
            clearInterval(moveInterval);
            moveInterval = null;
            // Send final zero
            currentTwist.linear.x = 0;
            currentTwist.linear.y = 0;
            currentTwist.angular.z = 0;
            cmdVelTopic.publish(new ROSLIB.Message(currentTwist));
        }
    };

    managerLeft.on('start', () => { activeJoysticks++; startHeartbeat(); });
    managerLeft.on('move', (evt, data) => {
        if (data.vector) {
            currentTwist.linear.x = data.vector.y * MAX_LINEAR;
            currentTwist.linear.y = -data.vector.x * MAX_LINEAR;
        }
    });
    managerLeft.on('end', () => {
        currentTwist.linear.x = 0;
        currentTwist.linear.y = 0;
        activeJoysticks--;
        setTimeout(stopHeartbeat, 50);
    });

    managerRight.on('start', () => { activeJoysticks++; startHeartbeat(); });
    managerRight.on('move', (evt, data) => {
        if (data.vector) {
            // Corrected: Right turn = clockwise = negative angular.z in ROS
            currentTwist.angular.z = -data.vector.x * MAX_ANGULAR;
        }
    });
    managerRight.on('end', () => {
        currentTwist.angular.z = 0;
        activeJoysticks--;
        setTimeout(stopHeartbeat, 50);
    });

    // E. Buttons
    document.getElementById('btn-mirror-video').onclick = () => {
        videoFeed.classList.toggle('mirror');
    };

    document.getElementById('btn-clear-costmap').onclick = () => {
        new ROSLIB.Service({ ros: ros, name: '/move_base/clear_costmaps', serviceType: 'std_srvs/Empty' }).callService(new ROSLIB.ServiceRequest({}));
    };

    document.getElementById('btn-stop-nav').onclick = () => {
        cmdVelTopic.publish(new ROSLIB.Message({ linear: { x: 0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } }));
    };
}
