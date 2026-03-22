window.onload = function () {
    console.log("ROS3D RViz Dashboard initializing...");

    // 0. Robustness Helpers
    function safeUI(id, action) {
        const el = document.getElementById(id);
        if (el) action(el);
    }

    // 1. ROS Connection
    const ros = new ROSLIB.Ros({ url: 'ws://' + window.location.hostname + ':9090' });

    ros.on('connection', () => {
        console.log('Connected to ROS.');
        safeUI('conn-status', el => { el.innerText = '在线'; el.className = 'status-badge online'; });
        updateMapList();
    });

    ros.on('error', (err) => {
        safeUI('conn-status', el => { el.innerText = '连接错误'; el.className = 'status-badge offline'; });
    });

    ros.on('close', () => {
        safeUI('conn-status', el => { el.innerText = '离线'; el.className = 'status-badge offline'; });
    });

    // 2. ROS3D Viewer (RViz WebGL Engine)
    const mapCanvas = document.getElementById('map-canvas');
    const viewer = new ROS3D.Viewer({
        divID: 'map-canvas',
        width: mapCanvas.offsetWidth,
        height: mapCanvas.offsetHeight,
        antialias: true,
        background: '#111111',
        cameraPose: { x: 0, y: 0, z: 15 }, // Top-down start
        displayTips: false
    });

    window.addEventListener('resize', () => {
        viewer.resize(mapCanvas.offsetWidth, mapCanvas.offsetHeight);
    });

    // 3. RViz Visual Elements
    // Grid (Standard RViz floor)
    const grid = new ROS3D.Grid({
        num_cells: 20,
        color: '#222222',
        lineWidth: 1
    });
    viewer.addObject(grid);

    // TF Client
    const tfClient = new ROSLIB.TFClient({
        ros: ros,
        angularThres: 0.01,
        transThres: 0.01,
        rate: 5.0,
        fixedFrame: 'map'
    });

    // Occupancy Grid (Map)
    const gridClient = new ROS3D.OccupancyGridClient({
        ros: ros,
        tfClient: tfClient,
        rootObject: viewer.scene,
        continuous: true,
        color: { r: 255, g: 255, b: 255, a: 1.0 }, // RViz standard look
        opacity: 0.8
    });

    // Laser Scan (Real-time Lidar Points) - THE RVIZ LOOK
    const laserClient = new ROS3D.LaserScan({
        ros: ros,
        tfClient: tfClient,
        rootObject: viewer.scene,
        topic: '/scan',
        material: { size: 0.12, color: 0xff3366, transparent: true, opacity: 0.8 } // Polished glowing dots
    });

    // 4. Robot Representation (Premium 3D Model)
    const carWidth = 0.22;  
    const carLength = 0.25; 
    const robotBox = new THREE.Mesh(
        new THREE.BoxGeometry(carLength, carWidth, 0.1),
        new THREE.MeshBasicMaterial({ color: 0x00ffcc, transparent: true, opacity: 0.4 })
    );
    const boxEdges = new THREE.EdgesGeometry(robotBox.geometry);
    const boxLines = new THREE.LineSegments(boxEdges, new THREE.LineBasicMaterial({ color: 0x00ffcc, linewidth: 2 }));
    
    // Axes Helper (RViz standard X-Red, Y-Green, Z-Blue)
    const axes = new THREE.AxesHelper(0.4);
    
    // Heading Arrow (Yellow-ish for visibility)
    const arrow = new THREE.ArrowHelper(
        new THREE.Vector3(1, 0, 0),
        new THREE.Vector3(0, 0, 0.06),
        0.2,
        0xffcc00
    );

    const robotContainer = new THREE.Object3D();
    robotContainer.add(robotBox);
    robotContainer.add(boxLines);
    robotContainer.add(axes);
    robotContainer.add(arrow);
    robotContainer.visible = false;
    viewer.scene.add(robotContainer);

    // 4b. Trajectory (Pose History)
    const trailMaxPoints = 100;
    const trailGeometry = new THREE.BufferGeometry();
    const trailPositions = new Float32Array(trailMaxPoints * 3);
    trailGeometry.addAttribute('position', new THREE.BufferAttribute(trailPositions, 3));
    const trailMaterial = new THREE.LineBasicMaterial({ color: 0x00ffcc, transparent: true, opacity: 0.6, linewidth: 2 });
    const trailLine = new THREE.Line(trailGeometry, trailMaterial);
    trailLine.frustumCulled = false;
    viewer.scene.add(trailLine);

    let trailHistory = [];
    let lastPose = { x: 0, y: 0 };

    // Subscribe to robot pose via TF
    tfClient.subscribe('base_link', (tf) => {
        robotContainer.position.set(tf.translation.x, tf.translation.y, 0.05);
        robotContainer.quaternion.set(tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w);
        robotContainer.visible = true;
        safeUI('robot-pose', el => el.innerText = `${tf.translation.x.toFixed(2)}, ${tf.translation.y.toFixed(2)}`);

        // Trajectory Update Logic
        const distSq = Math.pow(tf.translation.x - lastPose.x, 2) + Math.pow(tf.translation.y - lastPose.y, 2);
        if (distSq > 0.01) { // Only update if moved > 10cm
            trailHistory.push(new THREE.Vector3(tf.translation.x, tf.translation.y, 0.02));
            if (trailHistory.length > trailMaxPoints) trailHistory.shift();
            
            const posAttr = trailLine.geometry.attributes.position;
            for (let i = 0; i < trailMaxPoints; i++) {
                if (i < trailHistory.length) {
                    posAttr.array[i * 3] = trailHistory[i].x;
                    posAttr.array[i * 3 + 1] = trailHistory[i].y;
                    posAttr.array[i * 3 + 2] = trailHistory[i].z;
                } else if (trailHistory.length > 0) {
                    posAttr.array[i * 3] = trailHistory[trailHistory.length - 1].x;
                    posAttr.array[i * 3 + 1] = trailHistory[trailHistory.length - 1].y;
                    posAttr.array[i * 3 + 2] = trailHistory[trailHistory.length - 1].z;
                }
            }
            posAttr.needsUpdate = true;
            lastPose = { x: tf.translation.x, y: tf.translation.y };
        }
    });

    // 5. Interactive Navigation Tools
    const initialPoseTopic = new ROSLIB.Topic({
        ros: ros,
        name: '/initialpose',
        messageType: 'geometry_msgs/PoseWithCovarianceStamped'
    });

    const moveBaseGoal = new ROSLIB.Topic({
        ros: ros,
        name: '/move_base_simple/goal',
        messageType: 'geometry_msgs/PoseStamped'
    });

    let currentTool = 'none';
    
    // Manual click-to-nav implementation for ROS3D
    function handleMapClick(event) {
        if (currentTool === 'none') return;

        // ROS3D coordinates are already in World space
        const intersects = viewer.selectableObjects.children.filter(o => o.name === 'map');
        // Note: For simplicity, we use a simple floor intersection or just the viewer's built-in tools if available
        // But ROS3DJS selection is tricky. We'll use a direct Ground Plane for selection.
        
        const mouse = new THREE.Vector2();
        mouse.x = (event.layerX / mapCanvas.offsetWidth) * 2 - 1;
        mouse.y = -(event.layerY / mapCanvas.offsetHeight) * 2 + 1;

        const raycaster = new THREE.Raycaster();
        raycaster.setFromCamera(mouse, viewer.camera);
        
        // Raycast against Z=0 plane
        const planeZ = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
        const target = new THREE.Vector3();
        raycaster.ray.intersectPlane(planeZ, target);

        if (currentTool === 'pose') {
            const msg = new ROSLIB.Message({
                header: { frame_id: 'map' },
                pose: {
                    pose: {
                        position: { x: target.x, y: target.y, z: 0 },
                        orientation: { x: 0, y: 0, z: 0, w: 1 }
                    },
                    covariance: [0.25, 0, 0, 0, 0, 0, 0, 0.25, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.06]
                }
            });
            initialPoseTopic.publish(msg);
            alert("初始位姿已发送！");
        } else if (currentTool === 'goal') {
            const msg = new ROSLIB.Message({
                header: { frame_id: 'map' },
                pose: {
                    position: { x: target.x, y: target.y, z: 0 },
                    orientation: { x: 0, y: 0, z: 0, w: 1 }
                }
            });
            moveBaseGoal.publish(msg);
            alert("导航目标已发送！");
        }
        setTool('none');
    }

    mapCanvas.addEventListener('mousedown', handleMapClick);

    function setTool(tool) {
        if (currentTool === tool) tool = 'none';
        currentTool = tool;
        safeUI('btn-pose-estimate', el => el.classList.toggle('btn-primary', tool === 'pose'));
        safeUI('btn-nav-goal', el => el.classList.toggle('btn-primary', tool === 'goal'));
    }

    safeUI('btn-pose-estimate', el => el.onclick = () => setTool('pose'));
    safeUI('btn-nav-goal', el => el.onclick = () => setTool('goal'));

    // 6. Dual Joystick & Speed Control (Kept from Previous)
    const cmdVelTopic = new ROSLIB.Topic({ ros: ros, name: '/cmd_vel', messageType: 'geometry_msgs/Twist' });
    let moveVel = { x: 0, y: 0, r: 0 };
    let activeJoysticks = 0;
    
    const inputL = document.getElementById('input-linear');
    const inputA = document.getElementById('input-angular');

    try {
        const leftZone = document.getElementById('joystick-left');
        if (leftZone) {
            const managerL = nipplejs.create({ zone: leftZone, mode: 'static', position: { left: '50%', top: '50%' }, color: '#00ffcc' });
            managerL.on('move', (evt, data) => {
                const dist = Math.min(data.distance / 75, 1.0);
                const max = (inputL ? parseFloat(inputL.value) : 0.2) || 0.2;
                moveVel.x = Math.sin(data.angle.radian) * dist * max;
                moveVel.y = -Math.cos(data.angle.radian) * dist * max;
            });
            managerL.on('start', () => activeJoysticks++);
            managerL.on('end', () => { 
                activeJoysticks--; 
                moveVel.x = 0; 
                moveVel.y = 0; 
                if (activeJoysticks <= 0) sendStop();
            });
        }

        const rightZone = document.getElementById('joystick-right');
        if (rightZone) {
            const managerR = nipplejs.create({ zone: rightZone, mode: 'static', position: { left: '50%', top: '50%' }, color: '#ff3366' });
            managerR.on('move', (evt, data) => {
                const dist = Math.min(data.distance / 75, 1.0);
                const max = (inputA ? parseFloat(inputA.value) : 1.0) || 1.0;
                moveVel.r = -Math.cos(data.angle.radian) * dist * max;
            });
            managerR.on('start', () => activeJoysticks++);
            managerR.on('end', () => { 
                activeJoysticks--; 
                moveVel.r = 0; 
                if (activeJoysticks <= 0) sendStop();
            });
        }
    } catch(e) { console.error("Joystick error:", e); }

    function sendStop() {
        cmdVelTopic.publish(new ROSLIB.Message({
            linear: { x: 0, y: 0, z: 0 },
            angular: { x: 0, y: 0, z: 0 }
        }));
    }

    setInterval(() => {
        if (activeJoysticks > 0) {
            cmdVelTopic.publish(new ROSLIB.Message({
                linear: { x: moveVel.x, y: moveVel.y, z: 0 },
                angular: { x: 0, y: 0, z: moveVel.r }
            }));
        }
    }, 50);

    // 7. Video & Services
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

    // 8. Map Management
    function updateMapList() {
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
    }

    safeUI('btn-start-mapping', el => el.onclick = () => {
        new ROSLIB.Service({ ros: ros, name: '/map_manager/start_mapping', serviceType: 'std_srvs/Trigger' }).callService(new ROSLIB.ServiceRequest({}), (res) => { alert(res.message); if(res.success) el.classList.add('btn-primary'); });
    });
    safeUI('btn-save-map', el => el.onclick = () => {
        const name = prompt("请输入地图名称：", "map_" + new Date().getHours() + new Date().getMinutes());
        if (name) new ROSLIB.Service({ ros: ros, name: '/map_manager/save_map', serviceType: 'openclaw_ucar/SaveMap' }).callService(new ROSLIB.ServiceRequest({ map_name: name }), (res) => { alert(res.message); updateMapList(); });
    });
    safeUI('btn-load-map', el => el.onclick = () => {
        const name = document.getElementById('select-maps').value;
        if (name) new ROSLIB.Service({ ros: ros, name: '/map_manager/load_map', serviceType: 'openclaw_ucar/LoadMap' }).callService(new ROSLIB.ServiceRequest({ map_name: name }), (res) => { alert(res.message); safeUI('btn-start-mapping', b => b.classList.remove('btn-primary')); });
    });
};
