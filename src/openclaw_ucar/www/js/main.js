window.onload = function () {
    // 1. ROS Connection
    const ros = new ROSLIB.Ros({ url: 'ws://' + window.location.hostname + ':9090' });

    ros.on('connection', () => {
        console.log('Connected to websocket server.');
        document.getElementById('ros-status').innerText = '在线';
        document.getElementById('ros-status').className = 'status-badge online';
        updateMapList();
    });

    ros.on('error', (error) => {
        console.log('Error connecting to websocket server: ', error);
        document.getElementById('ros-status').innerText = '错误';
        document.getElementById('ros-status').className = 'status-badge offline';
    });

    ros.on('close', () => {
        console.log('Connection to websocket server closed.');
        document.getElementById('ros-status').innerText = '离线';
        document.getElementById('ros-status').className = 'status-badge offline';
    });

    // 2. Map Viewer (RViz Style)
    const viewer = new ROS2D.Viewer({
        divID: 'map-canvas',
        width: document.getElementById('map-canvas').offsetWidth,
        height: document.getElementById('map-canvas').offsetHeight
    });

    // Handle resizing
    window.onresize = () => {
        viewer.width = document.getElementById('map-canvas').offsetWidth;
        viewer.height = document.getElementById('map-canvas').offsetHeight;
    };

    const gridClient = new ROS2D.OccupancyGridClient({
        ros: ros,
        rootObject: viewer.scene,
        continuous: true
    });

    gridClient.on('change', () => {
        viewer.scaleToDimensions(gridClient.currentGrid.width, gridClient.currentGrid.height);
        viewer.shift(gridClient.currentGrid.pose.position.x, gridClient.currentGrid.pose.position.y);
    });

    // 3. Robot Pose Visualization (The Arrow)
    const tfClient = new ROSLIB.TFClient({
        ros: ros,
        fixedFrame: 'map',
        angularThres: 0.01,
        transThres: 0.01,
        rate: 10.0
    });

    const robotMarker = new ROS2D.NavigationArrow({
        size: 0.5,
        strokeSize: 0.05,
        fillColor: createjs.Graphics.getRGB(0, 255, 204, 0.8),
        pulse: true
    });
    robotMarker.visible = false;
    viewer.scene.addChild(robotMarker);

    tfClient.subscribe('base_link', (tf) => {
        robotMarker.x = tf.translation.x;
        robotMarker.y = -tf.translation.y;
        robotMarker.rotation = viewer.scene.rosQuaternionToGlobalTheta(tf.rotation);
        robotMarker.visible = true;
    });

    // 4. Interactive Tools (Pose Estimate & Nav Goal)
    let currentTool = 'none'; // 'pose' or 'goal'
    
    // Use NAV2D for goal interaction as it's robust
    const navGoalClient = new NAV2D.OccupancyGridClientNav({
        ros: ros,
        rootObject: viewer.scene,
        viewer: viewer,
        serverName: '/move_base'
    });

    // Custom 2D Pose Estimate tool
    const initialPoseTopic = new ROSLIB.Topic({
        ros: ros,
        name: '/initialpose',
        messageType: 'geometry_msgs/PoseWithCovarianceStamped'
    });

    function handleMapClick(event) {
        if (currentTool === 'pose') {
            // Very simplified: just publish position for now
            // In a full implementation, you'd handle drag for orientation
            const pos = viewer.scene.globalToRos(event.stageX, event.stageY);
            const msg = new ROSLIB.Message({
                header: { frame_id: 'map' },
                pose: {
                    pose: {
                        position: { x: pos.x, y: pos.y, z: 0 },
                        orientation: { x: 0, y: 0, z: 0, w: 1 }
                    },
                    covariance: [0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0]
                }
            });
            initialPoseTopic.publish(msg);
            setTool('none');
        }
    }
    // viewer.scene.addEventListener('stagemousedown', handleMapClick);

    function setTool(tool) {
        currentTool = tool;
        document.getElementById('btn-pose-estimate').className = (tool === 'pose' ? 'btn btn-primary' : 'btn');
        document.getElementById('btn-nav-goal').className = (tool === 'goal' ? 'btn btn-primary' : 'btn');
        
        // When goal is active, NAV2D handles everything.
        // When pose is active, we might need a custom mouseDown/Move/Up handler.
    }

    document.getElementById('btn-pose-estimate').onclick = () => setTool(currentTool === 'pose' ? 'none' : 'pose');
    document.getElementById('btn-nav-goal').onclick = () => setTool(currentTool === 'goal' ? 'none' : 'goal');

    // 5. Dual Joystick (Legacy from previous step but refined)
    const cmdVelTopic = new ROSLIB.Topic({ ros: ros, name: '/cmd_vel', messageType: 'geometry_msgs/Twist' });
    let moveVel = { x: 0, y: 0, r: 0 };
    let activeJoysticks = 0;

    const managerLeft = nipplejs.create({
        zone: document.getElementById('joystick-left'),
        mode: 'static', position: { left: '50%', top: '50%' }, color: '#00ffcc'
    });
    managerLeft.on('move', (evt, data) => {
        const dist = Math.min(data.distance / 75, 1.0);
        moveVel.x = Math.cos(data.angle.radian) * dist * 0.4;
        moveVel.y = Math.sin(data.angle.radian) * dist * 0.4;
    });
    managerLeft.on('start', () => activeJoysticks++);
    managerLeft.on('end', () => { activeJoysticks--; if (activeJoysticks === 0) { moveVel.x = 0; moveVel.y = 0; } });

    const managerRight = nipplejs.create({
        zone: document.getElementById('joystick-right'),
        mode: 'static', position: { left: '50%', top: '50%' }, color: '#ff3366'
    });
    managerRight.on('move', (evt, data) => {
        const dist = Math.min(data.distance / 75, 1.0);
        moveVel.r = -Math.cos(data.angle.radian) * dist * 1.0; 
    });
    managerRight.on('start', () => activeJoysticks++);
    managerRight.on('end', () => { activeJoysticks--; if (activeJoysticks === 0) moveVel.r = 0; });

    setInterval(() => {
        if (activeJoysticks > 0) {
            cmdVelTopic.publish(new ROSLIB.Message({
                linear: { x: moveVel.x, y: moveVel.y, z: 0 },
                angular: { x: 0, y: 0, z: moveVel.r }
            }));
        }
    }, 50);

    // 6. Camera Feed
    const videoFeed = document.getElementById('video-feed');
    videoFeed.src = 'http://' + window.location.hostname + ':8080/stream?topic=/usb_cam/image_raw';

    // 7. Map Management Services
    function updateMapList() {
        const listSrv = new ROSLIB.Service({ ros: ros, name: '/map_manager/list_maps', serviceType: 'openclaw_ucar/ListMaps' });
        listSrv.callService(new ROSLIB.ServiceRequest({}), (res) => {
            if (res.success) {
                const select = document.getElementById('select-maps');
                select.innerHTML = '<option value="">-- 请选择 --</option>';
                res.maps.forEach(m => {
                    const opt = document.createElement('option');
                    opt.value = m;
                    opt.innerText = m;
                    select.appendChild(opt);
                });
            }
        });
    }

    document.getElementById('btn-start-mapping').onclick = () => {
        new ROSLIB.Service({ ros: ros, name: '/map_manager/start_mapping', serviceType: 'std_srvs/Trigger' }).callService(new ROSLIB.ServiceRequest({}), (res) => {
            alert(res.message);
        });
    };

    document.getElementById('btn-save-map').onclick = () => {
        const name = prompt("请输入地图名称：", "my_map_" + new Date().getTime());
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
            });
        }
    };

    document.getElementById('btn-mirror-video').onclick = () => videoFeed.classList.toggle('mirror');
    document.getElementById('btn-clear-costmap').onclick = () => {
        new ROSLIB.Service({ ros: ros, name: '/move_base/clear_costmaps', serviceType: 'std_srvs/Empty' }).callService(new ROSLIB.ServiceRequest({}));
    };
    document.getElementById('btn-stop-nav').onclick = () => {
        cmdVelTopic.publish(new ROSLIB.Message({ linear: { x: 0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } }));
        new ROSLIB.Topic({ ros: ros, name: '/move_base/cancel', messageType: 'actionlib_msgs/GoalID' }).publish(new ROSLIB.Message({}));
    };
};
