window.onload = function () {
    console.log("RViz-style Dashboard (Extreme Robustness) initializing...");

    // 0. Global Error Notification (Helpful for debugging on Tablet)
    window.onerror = function(msg, url, line) {
        // alert("脚本运行出错: " + msg + "\n行号: " + line);
        console.error("JS Error:", msg, "at", line);
        return false;
    };

    // Helper for safe element access
    function safeUI(id, action) {
        const el = document.getElementById(id);
        if (el) action(el);
    }

    // 1. ROS Connection
    const ros = new ROSLIB.Ros({ url: 'ws://' + window.location.hostname + ':9090' });

    ros.on('connection', () => {
        console.log('Connected to ROS.');
        safeUI('conn-status', el => { el.innerText = '在线'; el.className = 'status-badge online'; });
        try { updateMapList(); } catch(e) { console.error(e); }
    });

    ros.on('error', (err) => {
        console.warn('ROS Connection Error:', err);
        safeUI('conn-status', el => { el.innerText = '连接错误'; el.className = 'status-badge offline'; });
    });

    ros.on('close', () => {
        console.log('Connection closed.');
        safeUI('conn-status', el => { el.innerText = '离线'; el.className = 'status-badge offline'; });
    });

    // 2. Map Viewer & Grid
    let viewer = null;
    try {
        const mapCanvas = document.getElementById('map-canvas');
        if (mapCanvas) {
            viewer = new ROS2D.Viewer({
                divID: 'map-canvas',
                width: mapCanvas.offsetWidth,
                height: mapCanvas.offsetHeight,
                background: '#1a1a1a'
            });

            window.addEventListener('resize', () => {
                viewer.width = mapCanvas.offsetWidth;
                viewer.height = mapCanvas.offsetHeight;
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
        }
    } catch(e) { console.error("Map Viewer Init Failed:", e); }

    // 3. TF tracking & Robot Representation
    try {
        if (viewer && typeof ROSLIB.TFClient !== 'undefined') {
            const tfClient = new ROSLIB.TFClient({
                ros: ros,
                fixedFrame: 'map',
                angularThres: 0.01,
                transThres: 0.01,
                rate: 5.0
            });

            const carWidth = 0.22;  
            const carLength = 0.25; 
            const robotContainer = new createjs.Container();
            
            // Body
            const robotBody = new createjs.Shape();
            robotBody.graphics.beginFill("rgba(0, 255, 204, 0.4)")
                              .beginStroke("#00ffcc")
                              .setStrokeStyle(0.02)
                              .drawRect(-carLength/2, -carWidth/2, carLength, carWidth);
            
            // Heading
            const robotHeading = new ROS2D.NavigationArrow({
                size: 0.15,
                strokeSize: 0.02,
                fillColor: createjs.Graphics.getRGB(0, 255, 255, 1),
                pulse: false
            });
            
            robotContainer.addChild(robotBody);
            robotContainer.addChild(robotHeading);
            robotContainer.visible = false;
            viewer.scene.addChild(robotContainer);

            tfClient.subscribe('base_link', (tf) => {
                robotContainer.x = tf.translation.x;
                robotContainer.y = -tf.translation.y;
                robotContainer.rotation = viewer.scene.rosQuaternionToGlobalTheta(tf.rotation);
                robotContainer.visible = true;
                safeUI('robot-pose', el => el.innerText = `${tf.translation.x.toFixed(2)}, ${tf.translation.y.toFixed(2)}`);
            });
        }
    } catch(e) { console.warn("Robot Viz Init Failed (likely missing TF or Map):", e); }

    // 4. Interactive Tools
    let currentTool = 'none';
    let navGoalClient = null;

    try {
        if (viewer && typeof NAV2D !== 'undefined') {
            navGoalClient = new NAV2D.OccupancyGridClientNav({
                ros: ros,
                rootObject: viewer.scene,
                viewer: viewer,
                serverName: '/move_base',
                withOrientation: true
            });
        }
    } catch(e) { console.error("Nav2D tools failed:", e); }

    const initialPoseTopic = new ROSLIB.Topic({
        ros: ros,
        name: '/initialpose',
        messageType: 'geometry_msgs/PoseWithCovarianceStamped'
    });

    function onPoseClick(event) {
        const pos = viewer.scene.globalToRos(event.stageX, event.stageY);
        const poseMsg = new ROSLIB.Message({
            header: { frame_id: 'map' },
            pose: {
                pose: {
                    position: { x: pos.x, y: pos.y, z: 0 },
                    orientation: { x: 0, y: 0, z: 0, w: 1 }
                },
                covariance: [0.25, 0, 0, 0, 0, 0, 0, 0.25, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.06]
            }
        });
        initialPoseTopic.publish(poseMsg);
        alert("初始位姿已发送！");
        setTool('none');
    }

    function setTool(tool) {
        if (currentTool === tool) tool = 'none';
        currentTool = tool;
        safeUI('btn-pose-estimate', el => el.classList.toggle('btn-primary', tool === 'pose'));
        safeUI('btn-nav-goal', el => el.classList.toggle('btn-primary', tool === 'goal'));
        
        if (viewer) {
            if (tool === 'pose') viewer.scene.addEventListener('stagemousedown', onPoseClick);
            else viewer.scene.removeEventListener('stagemousedown', onPoseClick);
        }
    }

    safeUI('btn-pose-estimate', el => el.onclick = () => setTool('pose'));
    safeUI('btn-nav-goal', el => el.onclick = () => setTool('goal'));

    // 5. Dual Joystick & Speed Control
    const cmdVelTopic = new ROSLIB.Topic({ ros: ros, name: '/cmd_vel', messageType: 'geometry_msgs/Twist' });
    let moveVel = { x: 0, y: 0, r: 0 };
    let activeJoysticks = 0;
    
    const inputL = document.getElementById('input-linear');
    const inputA = document.getElementById('input-angular');

    try {
        const leftZone = document.getElementById('joystick-left');
        if (leftZone && typeof nipplejs !== 'undefined') {
            const managerL = nipplejs.create({ zone: leftZone, mode: 'static', position: { left: '50%', top: '50%' }, color: '#00ffcc' });
            managerL.on('move', (evt, data) => {
                const dist = Math.min(data.distance / 75, 1.0);
                const max = (inputL ? parseFloat(inputL.value) : 0.2) || 0.2;
                // ROS: x = forward, y = left
                // NippleJS: 0 rad = right, PI/2 = up
                moveVel.x = Math.sin(data.angle.radian) * dist * max; // Up+ -> x+
                moveVel.y = -Math.cos(data.angle.radian) * dist * max; // Left+ -> y+
            });
            managerL.on('start', () => activeJoysticks++);
            managerL.on('end', () => { activeJoysticks--; if (activeJoysticks <= 0) { moveVel.x = 0; moveVel.y = 0; } });
        }

        const rightZone = document.getElementById('joystick-right');
        if (rightZone && typeof nipplejs !== 'undefined') {
            const managerR = nipplejs.create({ zone: rightZone, mode: 'static', position: { left: '50%', top: '50%' }, color: '#ff3366' });
            managerR.on('move', (evt, data) => {
                const dist = Math.min(data.distance / 75, 1.0);
                const max = (inputA ? parseFloat(inputA.value) : 1.0) || 1.0;
                moveVel.r = -Math.cos(data.angle.radian) * dist * max;
            });
            managerR.on('start', () => activeJoysticks++);
            managerR.on('end', () => { activeJoysticks--; if (activeJoysticks <= 0) moveVel.r = 0; });
        }
    } catch(e) { console.error("Joystick Init Failed:", e); }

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
    if (video) video.src = 'http://' + window.location.hostname + ':8080/stream?topic=/usb_cam/image_raw';

    safeUI('btn-mirror-video', el => el.onclick = () => video && video.classList.toggle('mirror'));
    safeUI('btn-clear-costmap', el => el.onclick = () => {
        new ROSLIB.Service({ ros: ros, name: '/move_base/clear_costmaps', serviceType: 'std_srvs/Empty' }).callService(new ROSLIB.ServiceRequest({}));
    });
    safeUI('btn-stop-nav', el => el.onclick = () => {
        cmdVelTopic.publish(new ROSLIB.Message({ linear: { x: 0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } }));
        new ROSLIB.Topic({ ros: ros, name: '/move_base/cancel', messageType: 'actionlib_msgs/GoalID' }).publish(new ROSLIB.Message({}));
    });

    // 7. Map Services
    function updateMapList() {
        try {
            const listSrv = new ROSLIB.Service({ ros: ros, name: '/map_manager/list_maps', serviceType: 'openclaw_ucar/ListMaps' });
            listSrv.callService(new ROSLIB.ServiceRequest({}), (res) => {
                if (res.success) {
                    safeUI('select-maps', select => {
                        select.innerHTML = '<option value="">-- 请选择 --</option>';
                        res.maps.forEach(m => {
                            const opt = document.createElement('option');
                            opt.value = m; opt.innerText = m;
                            select.appendChild(opt);
                        });
                    });
                }
            });
        } catch(e) { console.error("Map list update failed:", e); }
    }

    safeUI('btn-start-mapping', el => el.onclick = () => {
        new ROSLIB.Service({ ros: ros, name: '/map_manager/start_mapping', serviceType: 'std_srvs/Trigger' }).callService(new ROSLIB.ServiceRequest({}), (res) => {
            alert(res.message);
            if (res.success) el.classList.add('btn-primary');
        });
    });

    safeUI('btn-save-map', el => el.onclick = () => {
        const name = prompt("请输入地图名称：", "map_" + new Date().getHours() + new Date().getMinutes());
        if (name) {
            new ROSLIB.Service({ ros: ros, name: '/map_manager/save_map', serviceType: 'openclaw_ucar/SaveMap' }).callService(new ROSLIB.ServiceRequest({ map_name: name }), (res) => {
                alert(res.message);
                updateMapList();
            });
        }
    });

    safeUI('btn-load-map', el => el.onclick = () => {
        const name = document.getElementById('select-maps').value;
        if (name) {
            new ROSLIB.Service({ ros: ros, name: '/map_manager/load_map', serviceType: 'openclaw_ucar/LoadMap' }).callService(new ROSLIB.ServiceRequest({ map_name: name }), (res) => {
                alert(res.message);
                safeUI('btn-start-mapping', b => b.classList.remove('btn-primary'));
            });
        }
    });
};
