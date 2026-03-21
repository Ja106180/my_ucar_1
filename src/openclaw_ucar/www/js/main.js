/**
 * OpenClaw UCAR Web Dashboard - Main JS
 * Connects Web UI to ROS via rosbridge.
 */

// 1. 获取当前页面的 IP 地址 (假设网页就是从小车加载的)
const robotIP = window.location.hostname;
const ros = new ROSLIB.Ros({
    url: `ws://${robotIP}:9090` // Rosbridge 默认端口
});

// UI 元素引用
const connStatus = document.getElementById('conn-status');
const robotPose = document.getElementById('robot-pose');
const videoFeed = document.getElementById('video-feed');

// 2. 连接状态监听
ros.on('connection', () => {
    console.log('Connected to websocket server.');
    connStatus.textContent = '在线';
    connStatus.className = 'status-badge online';
    initializeDashboard();
});

ros.on('error', (error) => {
    console.log('Error connecting to websocket server: ', error);
    connStatus.textContent = '连接错误';
    connStatus.className = 'status-badge offline';
});

ros.on('close', () => {
    console.log('Connection to websocket server closed.');
    connStatus.textContent = '离线';
    connStatus.className = 'status-badge offline';
});

// 3. 初始化控制台组件
function initializeDashboard() {
    // A. 视频流 (Web Video Server 默认端口 8080)
    videoFeed.src = `http://${robotIP}:8080/stream?topic=/usb_cam/image_raw&type=mjpeg&width=640&height=480`;

    // B. 2D 地图显示 (ROS2DJS)
    const viewer = new ROS2D.Viewer({
        divID: 'map-canvas',
        width: document.getElementById('map-canvas').offsetWidth,
        height: document.getElementById('map-canvas').offsetHeight
    });

    // 订阅并渲染地图
    const gridClient = new ROS2D.OccupancyGridClient({
        ros: ros,
        rootObject: viewer.scene,
        continuous: true // 实时更新 (SLAM 模式)
    });

    // 自动缩放地图
    gridClient.on('change', () => {
        viewer.scaleToDimensions(gridClient.currentGrid.width, gridClient.currentGrid.height);
        viewer.shift(gridClient.currentGrid.pose.position.x, gridClient.currentGrid.pose.position.y);
    });

    // C. 点击导航 (NAV2DJS)
    // 注意: 这里假定已有 move_base 节点在运行
    const navGoalTopic = new ROSLIB.Topic({
        ros: ros,
        name: '/move_base_simple/goal',
        messageType: 'geometry_msgs/PoseStamped'
    });

    // 点击事件处理
    viewer.scene.addEventListener('stagemousedown', (event) => {
        const coords = viewer.scene.globalToRos(event.stageX, event.stageY);
        sendNavGoal(coords);
    });

    function sendNavGoal(coords) {
        const goal = new ROSLIB.Message({
            header: {
                frame_id: 'map',
                stamp: { secs: 0, nsecs: 0 }
            },
            pose: {
                position: { x: coords.x, y: coords.y, z: 0 },
                orientation: { x: 0, y: 0, z: 0, w: 1 }
            }
        });
        navGoalTopic.publish(goal);
        console.log("Nav Goal sent to:", coords.x, coords.y);
    }

    // D. 虚拟摇杆 (NippleJS)
    const cmdVelTopic = new ROSLIB.Topic({
        ros: ros,
        name: '/cmd_vel',
        messageType: 'geometry_msgs/Twist'
    });

    const joystickManager = nipplejs.create({
        zone: document.getElementById('joystick-zone'),
        mode: 'static',
        position: { left: '50%', top: '50%' },
        color: '#00ffcc'
    });

    joystickManager.on('move', (evt, data) => {
        const linear = data.distance / 100 * 0.5; // 最大速度 0.5
        const angular = -data.angle.radian + Math.PI / 2;
        
        const twist = new ROSLIB.Message({
            linear: {
                x: Math.cos(angular) * linear,
                y: Math.sin(angular) * linear,
                z: 0
            },
            angular: {
                x: 0, y: 0, z: -Math.sin(data.angle.radian - Math.PI/2) * 1.0
            }
        });
        // 简化后的差分/麦轮控制计算
        // 实际应用中可能需要更精确的角度映射
        cmdVelTopic.publish(twist);
    });

    joystickManager.on('end', () => {
        const stop = new ROSLIB.Message({
            linear: { x: 0, y: 0, z: 0 },
            angular: { x: 0, y: 0, z: 0 }
        });
        cmdVelTopic.publish(stop);
    });

    // E. 工具按钮
    document.getElementById('btn-clear-costmap').onclick = () => {
        const client = new ROSLIB.Service({
            ros: ros,
            name: '/move_base/clear_costmaps',
            serviceType: 'std_srvs/Empty'
        });
        client.callService(new ROSLIB.ServiceRequest({}), () => {
            console.log('Costmaps cleared');
        });
    };

    document.getElementById('btn-stop-nav').onclick = () => {
        const stopMsg = new ROSLIB.Message({
            linear: { x: 0, y: 0, z: 0 },
            angular: { x: 0, y: 0, z: 0 }
        });
        cmdVelTopic.publish(stopMsg);
    };

    // F. 订阅机器人位置
    const poseTopic = new ROSLIB.Topic({
        ros: ros,
        name: '/robot_pose', // 或通过 tfRepublisher 拿到
        messageType: 'geometry_msgs/Pose'
    });
    // 如果没有 /robot_pose，通常通过 tfRepublisher 处理，此处做简化
}

// 适配窗口大小
window.addEventListener('resize', () => {
    const canvas = document.getElementById('map-canvas');
    if (canvas) {
        // 更新 Canvas 尺寸...
    }
});
