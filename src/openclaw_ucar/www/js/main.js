window.onload = function () {
    console.log("RViz-style Dashboard initializing...");

    // 1. ROS Connection
    const ros = new ROSLIB.Ros({ url: 'ws://' + window.location.hostname + ':9090' });

    ros.on('connection', () => {
        console.log('Connected to ROS.');
        document.getElementById('conn-status').innerText = '在线';
        document.getElementById('conn-status').className = 'status-badge online';
        updateMapList();
    });

    ros.on('error', (err) => {
        document.getElementById('conn-status').innerText = '连接错误';
        document.getElementById('conn-status').className = 'status-badge offline';
    });

    ros.on('close', () => {
        document.getElementById('conn-status').innerText = '离线';
        document.getElementById('conn-status').className = 'status-badge offline';
    });

    // 2. Map Viewer
    const mapCanvas = document.getElementById('map-canvas');
    const viewer = new ROS2D.Viewer({
        divID: 'map-canvas',
        width: mapCanvas.offsetWidth,
        height: mapCanvas.offsetHeight,
        background: '#1a1a1a' // RViz-like dark grey
    });

    window.onresize = () => {
        viewer.width = mapCanvas.offsetWidth;
        viewer.height = mapCanvas.offsetHeight;
    };

    // Advanced Grid Client with better visuals
    const gridClient = new ROS2D.OccupancyGridClient({
        ros: ros,
        rootObject: viewer.scene,
        continuous: true,
        // Optional: palette logic can be added here if the library support it, 
        // but default OccupancyGrid usually follows RViz (white/grey/black)
    });

    gridClient.on('change', () => {
        viewer.scaleToDimensions(gridClient.currentGrid.width, gridClient.currentGrid.height);
        viewer.shift(gridClient.currentGrid.pose.position.x, gridClient.currentGrid.pose.position.y);
    });

    // 3. TF tracking & Robot Representation (The "RViz Car")
    const tfClient = new ROSLIB.TFClient({
        ros: ros,
        fixedFrame: 'map',
        angularThres: 0.01,
        transThres: 0.01,
        rate: 5.0
    });

    // Create a Robot Body (Rectangle)
    const carWidth = 0.22;  // m
    const carLength = 0.25; // m
    const robotBody = new createjs.Shape();
    robotBody.graphics.beginFill("rgba(0, 255, 204, 0.4)")
                      .beginStroke("#00ffcc")
                      .setStrokeStyle(0.02)
                      .drawRect(-carLength/2, -carWidth/2, carLength, carWidth);
    
    // Add a heading arrow on top of the car
    const robotHeading = new ROS2D.NavigationArrow({
        size: 0.15,
        strokeSize: 0.02,
        fillColor: createjs.Graphics.getRGB(0, 255, 255, 1),
        pulse: false
    });
    
    const robotContainer = new createjs.Container();
    robotContainer.addChild(robotBody);
    robotContainer.addChild(robotHeading);
    robotContainer.visible = false;
    viewer.scene.addChild(robotContainer);

    tfClient.subscribe('base_link', (tf) => {
        robotContainer.x = tf.translation.x;
        robotContainer.y = -tf.translation.y;
        robotContainer.rotation = viewer.scene.rosQuaternionToGlobalTheta(tf.rotation);
        robotContainer.visible = true;
        document.getElementById('robot-pose').innerText = `${tf.translation.x.toFixed(2)}, ${tf.translation.y.toFixed(2)}`;
    });

    // 4. Interactive Tools (Toggle Logic)
    let currentTool = 'none'; // 'pose', 'goal'
    
    const navGoalClient = new NAV2D.OccupancyGridClientNav({
        ros: ros,
        rootObject: viewer.scene,
        viewer: viewer,
        serverName: '/move_base',
        withOrientation: true
    });

    const initialPoseTopic = new ROSLIB.Topic({
        ros: ros,
        name: '/initialpose',
        messageType: 'geometry_msgs/PoseWithCovarianceStamped'
    });

    function setTool(tool) {
        // Toggle off if clicking the same button
        if (currentTool === tool) tool = 'none';
        currentTool = tool;

        // Update UI visuals
        document.getElementById('btn-pose-estimate').classList.toggle('btn-primary', tool === 'pose');
        document.getElementById('btn-nav-goal').classList.toggle('btn-primary', tool === 'goal');

        // Logic (For pose estimate, we handle it via a one-off map click listener)
        if (tool === 'pose') {
            console.log("Tool: Initial Pose Estimate active");
            viewer.scene.addEventListener('stagemousedown', onPoseClick);
        } else {
            viewer.scene.removeEventListener('stagemousedown', onPoseClick);
        }
    }

    function onPoseClick(event) {
        const pos = viewer.scene.globalToRos(event.stageX, event.stageY);
        const poseMsg = new ROSLIB.Message({
            header: { frame_id: 'map', stamp: { secs: 0, nsecs: 0 } },
            pose: {
                pose: {
                    position: { x: pos.x, y: pos.y, z: 0 },
                    orientation: { x: 0, y: 0, z: 0, w: 1 }
                },
                covariance: [0.25, 0, 0, 0, 0, 0, 0, 0.25, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.06]
            }
        });
        initialPoseTopic.publish(poseMsg);
        console.log("Initial Pose Sent:", pos);
        alert("初始位姿已发送！");
        setTool('none'); // Auto deactivate
    }

    document.getElementById('btn-pose-estimate').onclick = () => setTool('pose');
    document.getElementById('btn-nav-goal').onclick = () => setTool('goal');

    // 5. Dual Joystick & Speed Control
    const cmdVelTopic = new ROSLIB.Topic({ ros: ros, name: '/cmd_vel', messageType: 'geometry_msgs/Twist' });
    let moveVel = { x: 0, y: 0, r: 0 };
    let activeJoysticks = 0;
    
    const inputL = document.getElementById('input-linear');
    const inputA = document.getElementById('input-angular');

    const managerL = nipplejs.create({
        zone: document.getElementById('joystick-left'),
        mode: 'static', position: { left: '50%', top: '50%' }, color: '#00ffcc'
    });
    managerL.on('move', (evt, data) => {
        const dist = Math.min(data.distance / 75, 1.0);
        const max = parseFloat(inputL.value) || 0.2;
        moveVel.x = Math.cos(data.angle.radian) * dist * max;
        moveVel.y = Math.sin(data.angle.radian) * dist * max;
    });
    managerL.on('start', () => activeJoysticks++);
    managerL.on('end', () => { activeJoysticks--; if (activeJoysticks <= 0) { moveVel.x = 0; moveVel.y = 0; } });

    const managerR = nipplejs.create({
        zone: document.getElementById('joystick-right'),
        mode: 'static', position: { left: '50%', top: '50%' }, color: '#ff3366'
    });
    managerR.on('move', (evt, data) => {
        const dist = Math.min(data.distance / 75, 1.0);
        const max = parseFloat(inputA.value) || 1.0;
        moveVel.r = -Math.cos(data.angle.radian) * dist * max;
    });
    managerR.on('start', () => activeJoysticks++);
    managerR.on('end', () => { activeJoysticks--; if (activeJoysticks <= 0) moveVel.r = 0; });

    setInterval(() => {
        if (activeJoysticks > 0) {
            cmdVelTopic.publish(new ROSLIB.Message({
                linear: { x: moveVel.x, y: moveVel.y, z: 0 },
                angular: { x: 0, y: 0, z: moveVel.r }
            }));
        }
    }, 50);

    // 6. Camera & Buttons
    const video = document.getElementById('video-feed');
    video.src = 'http://' + window.location.hostname + ':8080/stream?topic=/usb_cam/image_raw';

    document.getElementById('btn-mirror-video').onclick = () => video.classList.toggle('mirror');
    document.getElementById('btn-clear-costmap').onclick = () => {
        new ROSLIB.Service({ ros: ros, name: '/move_base/clear_costmaps', serviceType: 'std_srvs/Empty' }).callService(new ROSLIB.ServiceRequest({}));
    };
    document.getElementById('btn-stop-nav').onclick = () => {
        cmdVelTopic.publish(new ROSLIB.Message({ linear: { x: 0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } }));
        new ROSLIB.Topic({ ros: ros, name: '/move_base/cancel', messageType: 'actionlib_msgs/GoalID' }).publish(new ROSLIB.Message({}));
        alert("导航已停止！");
    };

    // 7. Map Services
    function updateMapList() {
        const listSrv = new ROSLIB.Service({ ros: ros, name: '/map_manager/list_maps', serviceType: 'openclaw_ucar/ListMaps' });
        listSrv.callService(new ROSLIB.ServiceRequest({}), (res) => {
            if (res.success) {
                const select = document.getElementById('select-maps');
                select.innerHTML = '<option value="">-- 请选择 --</option>';
                res.maps.forEach(m => {
                    const opt = document.createElement('option');
                    opt.value = m; opt.innerText = m;
                    select.appendChild(opt);
                });
            }
        });
    }

    let isMapping = false;
    document.getElementById('btn-start-mapping').onclick = () => {
        new ROSLIB.Service({ ros: ros, name: '/map_manager/start_mapping', serviceType: 'std_srvs/Trigger' }).callService(new ROSLIB.ServiceRequest({}), (res) => {
            alert(res.message);
            isMapping = res.success;
            document.getElementById('btn-start-mapping').classList.toggle('btn-primary', isMapping);
        });
    };

    document.getElementById('btn-save-map').onclick = () => {
        const name = prompt("请输入地图名称：", "map_" + new Date().getHours() + new Date().getMinutes());
        if (name) {
            new ROSLIB.Service({ ros: ros, name: '/map_manager/save_map', serviceType: 'openclaw_ucar/SaveMap' }).callService(new ROSLIB.ServiceRequest({ map_name: name }), (res) => {
                alert(res.message);
                updateMapList();
            });
        }
    };

    document.getElementById('btn-load-map').onclick = () => {
        const name = document.getElementById('select-maps').value;
        if (name) {
            new ROSLIB.Service({ ros: ros, name: '/map_manager/load_map', serviceType: 'openclaw_ucar/LoadMap' }).callService(new ROSLIB.ServiceRequest({ map_name: name }), (res) => {
                alert(res.message);
                isMapping = false;
                document.getElementById('btn-start-mapping').classList.remove('btn-primary');
            });
        }
    };
};
