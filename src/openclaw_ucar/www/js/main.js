window.onload = function () {
    console.log("Dashboard initializing...");

    // Helper for safe element access
    function safeSetText(id, text) {
        const el = document.getElementById(id);
        if (el) el.innerText = text;
    }

    function safeSetClass(id, cls) {
        const el = document.getElementById(id);
        if (el) el.className = cls;
    }

    // 1. ROS Connection
    const ros = new ROSLIB.Ros({ url: 'ws://' + window.location.hostname + ':9090' });

    ros.on('connection', () => {
        console.log('Connected to websocket server.');
        safeSetText('conn-status', '在线');
        safeSetClass('conn-status', 'status-badge online');
        try { updateMapList(); } catch(e) { console.error(e); }
    });

    ros.on('error', (error) => {
        console.warn('ROS Connection Error: ', error);
        safeSetText('conn-status', '连接错误');
        safeSetClass('conn-status', 'status-badge offline');
    });

    ros.on('close', () => {
        console.log('Connection closed.');
        safeSetText('conn-status', '离线');
        safeSetClass('conn-status', 'status-badge offline');
    });

    // 2. Map Viewer
    const mapCanvas = document.getElementById('map-canvas');
    if (!mapCanvas) {
        console.error("Map canvas not found!");
        return;
    }

    const viewer = new ROS2D.Viewer({
        divID: 'map-canvas',
        width: mapCanvas.offsetWidth,
        height: mapCanvas.offsetHeight
    });

    window.onresize = () => {
        viewer.width = mapCanvas.offsetWidth;
        viewer.height = mapCanvas.offsetHeight;
    };

    let gridClient = null;
    try {
        gridClient = new ROS2D.OccupancyGridClient({
            ros: ros,
            rootObject: viewer.scene,
            continuous: true
        });

        gridClient.on('change', () => {
            viewer.scaleToDimensions(gridClient.currentGrid.width, gridClient.currentGrid.height);
            viewer.shift(gridClient.currentGrid.pose.position.x, gridClient.currentGrid.pose.position.y);
        });
    } catch(e) {
        console.error("Failed to init Map Grid:", e);
    }

    // 3. TF tracking
    try {
        const tfClient = new ROSLIB.TFClient({
            ros: ros,
            fixedFrame: 'map',
            angularThres: 0.01,
            transThres: 0.01,
            rate: 5.0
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
            safeSetText('robot-pose', `${tf.translation.x.toFixed(2)}, ${tf.translation.y.toFixed(2)}`);
        });
    } catch(e) {
        console.warn("TF tracking not available (yet):", e);
    }

    // 4. Interactive Tools
    try {
        const navGoalClient = new NAV2D.OccupancyGridClientNav({
            ros: ros,
            rootObject: viewer.scene,
            viewer: viewer,
            serverName: '/move_base'
        });
    } catch(e) { console.error("NavGoal init failed:", e); }

    // 5. Dual Joystick & Speed Control
    const cmdVelTopic = new ROSLIB.Topic({ ros: ros, name: '/cmd_vel', messageType: 'geometry_msgs/Twist' });
    let moveVel = { x: 0, y: 0, r: 0 };
    let activeJoysticks = 0;
    let maxLinear = 0.2;
    let maxAngular = 1.0;

    const sliderLinear = document.getElementById('slider-linear');
    const sliderAngular = document.getElementById('slider-angular');
    
    if (sliderLinear) {
        sliderLinear.oninput = () => {
            maxLinear = parseFloat(sliderLinear.value);
            safeSetText('val-linear', maxLinear.toFixed(2));
        };
    }
    if (sliderAngular) {
        sliderAngular.oninput = () => {
            maxAngular = parseFloat(sliderAngular.value);
            safeSetText('val-angular', maxAngular.toFixed(2));
        };
    }

    const leftZone = document.getElementById('joystick-left');
    if (leftZone) {
        const managerLeft = nipplejs.create({
            zone: leftZone, mode: 'static', position: { left: '50%', top: '50%' }, color: '#00ffcc'
        });
        managerLeft.on('move', (evt, data) => {
            const dist = Math.min(data.distance / 75, 1.0);
            moveVel.x = Math.cos(data.angle.radian) * dist * maxLinear;
            moveVel.y = Math.sin(data.angle.radian) * dist * maxLinear;
        });
        managerLeft.on('start', () => activeJoysticks++);
        managerLeft.on('end', () => { activeJoysticks--; if (activeJoysticks === 0) { moveVel.x = 0; moveVel.y = 0; } });
    }

    const rightZone = document.getElementById('joystick-right');
    if (rightZone) {
        const managerRight = nipplejs.create({
            zone: rightZone, mode: 'static', position: { left: '50%', top: '50%' }, color: '#ff3366'
        });
        managerRight.on('move', (evt, data) => {
            const dist = Math.min(data.distance / 75, 1.0);
            moveVel.r = -Math.cos(data.angle.radian) * dist * maxAngular; 
        });
        managerRight.on('start', () => activeJoysticks++);
        managerRight.on('end', () => { activeJoysticks--; if (activeJoysticks === 0) moveVel.r = 0; });
    }

    setInterval(() => {
        if (activeJoysticks > 0) {
            cmdVelTopic.publish(new ROSLIB.Message({
                linear: { x: moveVel.x, y: moveVel.y, z: 0 },
                angular: { x: 0, y: 0, z: moveVel.r }
            }));
        }
    }, 50);

    // 6. Map Management Services
    function updateMapList() {
        const listSrv = new ROSLIB.Service({ ros: ros, name: '/map_manager/list_maps', serviceType: 'openclaw_ucar/ListMaps' });
        listSrv.callService(new ROSLIB.ServiceRequest({}), (res) => {
            if (res.success) {
                const select = document.getElementById('select-maps');
                if (!select) return;
                select.innerHTML = '<option value="">-- 请选择 --</option>';
                res.maps.forEach(m => {
                    const opt = document.createElement('option');
                    opt.value = m; opt.innerText = m;
                    select.appendChild(opt);
                });
            }
        });
    }

    const bindBtn = (id, func) => {
        const btn = document.getElementById(id);
        if (btn) btn.onclick = func;
    };

    bindBtn('btn-start-mapping', () => {
        new ROSLIB.Service({ ros: ros, name: '/map_manager/start_mapping', serviceType: 'std_srvs/Trigger' }).callService(new ROSLIB.ServiceRequest({}), (res) => { alert(res.message); });
    });

    bindBtn('btn-save-map', () => {
        const name = prompt("请输入地图名称：", "map_" + new Date().getHours() + new Date().getMinutes());
        if (name) {
            new ROSLIB.Service({ ros: ros, name: '/map_manager/save_map', serviceType: 'openclaw_ucar/SaveMap' }).callService(new ROSLIB.ServiceRequest({ map_name: name }), (res) => { alert(res.message); updateMapList(); });
        }
    });

    bindBtn('btn-load-map', () => {
        const name = document.getElementById('select-maps').value;
        if (name) {
            new ROSLIB.Service({ ros: ros, name: '/map_manager/load_map', serviceType: 'openclaw_ucar/LoadMap' }).callService(new ROSLIB.ServiceRequest({ map_name: name }), (res) => { alert(res.message); });
        }
    });

    // 7. UI Utils
    const videoFeed = document.getElementById('video-feed');
    if (videoFeed) {
        videoFeed.src = 'http://' + window.location.hostname + ':8080/stream?topic=/usb_cam/image_raw';
        bindBtn('btn-mirror-video', () => videoFeed.classList.toggle('mirror'));
    }

    bindBtn('btn-clear-costmap', () => {
        new ROSLIB.Service({ ros: ros, name: '/move_base/clear_costmaps', serviceType: 'std_srvs/Empty' }).callService(new ROSLIB.ServiceRequest({}));
    });

    bindBtn('btn-stop-nav', () => {
        cmdVelTopic.publish(new ROSLIB.Message({ linear: { x: 0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } }));
        new ROSLIB.Topic({ ros: ros, name: '/move_base/cancel', messageType: 'actionlib_msgs/GoalID' }).publish(new ROSLIB.Message({}));
    });
};
