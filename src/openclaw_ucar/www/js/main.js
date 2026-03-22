window.onload = function () {
    console.log("ROS3D RViz Dashboard (Advanced Interaction) initializing...");

    function safeUI(id, action) {
        const el = document.getElementById(id);
        if (el) action(el);
    }

    // 1. ROS Connection
    const ros = new ROSLIB.Ros({ url: 'ws://' + window.location.hostname + ':9090' });
    ros.on('connection', () => {
        safeUI('conn-status', el => { el.innerText = '在线'; el.className = 'status-badge online'; });
        updateMapList();
    });
    ros.on('error', () => safeUI('conn-status', el => { el.innerText = '连接错误'; el.className = 'status-badge offline'; }));
    ros.on('close', () => safeUI('conn-status', el => { el.innerText = '离线'; el.className = 'status-badge offline'; }));

    // 2. ROS3D Viewer
    const mapCanvas = document.getElementById('map-canvas');
    const viewer = new ROS3D.Viewer({
        divID: 'map-canvas',
        width: mapCanvas.offsetWidth,
        height: mapCanvas.offsetHeight,
        antialias: true,
        background: '#111111',
        cameraPose: { x: 0, y: 0, z: 15 },
        displayTips: false
    });

    window.addEventListener('resize', () => viewer.resize(mapCanvas.offsetWidth, mapCanvas.offsetHeight));

    // 3. RViz Layers
    const grid = new ROS3D.Grid({ num_cells: 20, color: '#222222', lineWidth: 1 });
    viewer.addObject(grid);

    const tfClient = new ROSLIB.TFClient({
        ros: ros,
        angularThres: 0.01,
        transThres: 0.01,
        rate: 5.0,
        fixedFrame: 'map'
    });

    new ROS3D.OccupancyGridClient({
        ros: ros,
        tfClient: tfClient,
        rootObject: viewer.scene,
        continuous: true,
        color: { r: 255, g: 255, b: 255, a: 1.0 },
        opacity: 0.8
    });

    new ROS3D.LaserScan({
        ros: ros,
        tfClient: tfClient,
        rootObject: viewer.scene,
        topic: '/lidar/scan',
        material: { size: 0.12, color: 0xff3366, transparent: true, opacity: 0.8 }
    });

    // 4. Robot & Trajectory
    const robotBox = new THREE.Mesh(
        new THREE.BoxGeometry(0.25, 0.22, 0.1),
        new THREE.MeshBasicMaterial({ color: 0x00ffcc, transparent: true, opacity: 0.4 })
    );
    const boxLines = new THREE.LineSegments(
        new THREE.EdgesGeometry(robotBox.geometry),
        new THREE.LineBasicMaterial({ color: 0x00ffcc, linewidth: 2 })
    );
    const axes = new THREE.AxesHelper(0.4);
    const arrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 0, 0.06), 0.2, 0xffcc00);

    const robotContainer = new THREE.Object3D();
    robotContainer.add(robotBox, boxLines, axes, arrow);
    robotContainer.visible = false;
    viewer.scene.add(robotContainer);

    // Trajectory
    const trailLine = new THREE.Line(
        new THREE.BufferGeometry().addAttribute('position', new THREE.BufferAttribute(new Float32Array(300), 3)),
        new THREE.LineBasicMaterial({ color: 0x00ffcc, transparent: true, opacity: 0.6, linewidth: 2 })
    );
    trailLine.frustumCulled = false;
    viewer.scene.add(trailLine);

    let trailHistory = [];
    let lastPose = { x: 0, y: 0 };

    tfClient.subscribe('base_link', (tf) => {
        robotContainer.position.set(tf.translation.x, tf.translation.y, 0.05);
        robotContainer.quaternion.set(tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w);
        robotContainer.visible = true;
        safeUI('robot-pose', el => el.innerText = `${tf.translation.x.toFixed(2)}, ${tf.translation.y.toFixed(2)}`);

        if (Math.pow(tf.translation.x - lastPose.x, 2) + Math.pow(tf.translation.y - lastPose.y, 2) > 0.01) {
            trailHistory.push(new THREE.Vector3(tf.translation.x, tf.translation.y, 0.02));
            if (trailHistory.length > 100) trailHistory.shift();
            const posAttr = trailLine.geometry.attributes.position;
            for (let i = 0; i < 100; i++) {
                const pt = trailHistory[i] || trailHistory[trailHistory.length - 1] || new THREE.Vector3();
                posAttr.array[i * 3] = pt.x; posAttr.array[i * 3 + 1] = pt.y; posAttr.array[i * 3 + 2] = pt.z;
            }
            posAttr.needsUpdate = true;
            lastPose = { x: tf.translation.x, y: tf.translation.y };
        }
    });

    // 5. RViz Interactive Logic (Drag-to-Orient)
    let currentTool = 'none';
    let isDragging = false;
    let dragStartPos = null;
    let dragCurrentPos = null;
    
    // Interactive Arrow
    const interactionArrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 0, 0), 0.5, 0x00ff00);
    interactionArrow.visible = false;
    viewer.scene.add(interactionArrow);

    const initialPoseTopic = new ROSLIB.Topic({ ros: ros, name: '/initialpose', messageType: 'geometry_msgs/PoseWithCovarianceStamped' });
    const goalTopic = new ROSLIB.Topic({ ros: ros, name: '/move_base_simple/goal', messageType: 'geometry_msgs/PoseStamped' });

    function getMousePos(event) {
        const rect = mapCanvas.getBoundingClientRect();
        const mouse = new THREE.Vector2(
            ((event.clientX - rect.left) / mapCanvas.offsetWidth) * 2 - 1,
            -((event.clientY - rect.top) / mapCanvas.offsetHeight) * 2 + 1
        );
        const raycaster = new THREE.Raycaster();
        raycaster.setFromCamera(mouse, viewer.camera);
        const target = new THREE.Vector3();
        raycaster.ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0, 0, 1), 0), target);
        return target;
    }

    mapCanvas.addEventListener('mousedown', (e) => {
        if (currentTool === 'none') return;
        
        // Prevent map from moving when we are using a tool
        e.stopPropagation();
        e.preventDefault();
        
        isDragging = true;
        dragStartPos = getMousePos(e);
        dragStartPos.z = 0.1;
        
        interactionArrow.position.copy(dragStartPos);
        interactionArrow.setDirection(new THREE.Vector3(1, 0, 0));
        interactionArrow.visible = true;
    });

    window.addEventListener('mousemove', (e) => {
        if (!isDragging) return;
        e.preventDefault();
        dragCurrentPos = getMousePos(e);
        const dir = new THREE.Vector3().subVectors(dragCurrentPos, dragStartPos);
        dir.z = 0; // Keep in XY plane
        if (dir.length() > 0.05) {
            interactionArrow.setDirection(dir.normalize());
            interactionArrow.setLength(Math.max(0.5, dir.length()));
        }
    });

    window.addEventListener('mouseup', (e) => {
        if (!isDragging) return;
        isDragging = false;
        interactionArrow.visible = false;
        
        const finalPos = dragStartPos;
        const dir = new THREE.Vector3().subVectors(getMousePos(e), dragStartPos);
        dir.z = 0;
        let yaw = 0;
        if (dir.length() > 0.05) yaw = Math.atan2(dir.y, dir.x);
        
        const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), yaw);

        if (currentTool === 'pose') {
            initialPoseTopic.publish(new ROSLIB.Message({
                header: { frame_id: 'map' },
                pose: {
                    pose: {
                        position: { x: finalPos.x, y: finalPos.y, z: 0 },
                        orientation: { x: q.x, y: q.y, z: q.z, w: q.w }
                    },
                    covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.06]
                }
            }));
        } else if (currentTool === 'goal') {
            goalTopic.publish(new ROSLIB.Message({
                header: { frame_id: 'map' },
                pose: {
                    header: { frame_id: 'map' },
                    pose: {
                        position: { x: finalPos.x, y: finalPos.y, z: 0 },
                        orientation: { x: q.x, y: q.y, z: q.z, w: q.w }
                    }
                }
            }));
        }
        setTool('none');
    });

    function setTool(tool) {
        if (currentTool === tool) tool = 'none';
        currentTool = tool;
        safeUI('btn-pose-estimate', el => el.classList.toggle('btn-primary', tool === 'pose'));
        safeUI('btn-nav-goal', el => el.classList.toggle('btn-primary', tool === 'goal'));
    }

    safeUI('btn-pose-estimate', el => el.onclick = () => setTool('pose'));
    safeUI('btn-nav-goal', el => el.onclick = () => setTool('goal'));

    // 6. Dual Joystick
    const cmdVelTopic = new ROSLIB.Topic({ ros: ros, name: '/cmd_vel', messageType: 'geometry_msgs/Twist' });
    let moveVel = { x: 0, y: 0, r: 0 };
    let activeJoysticks = 0;
    
    const inputL = document.getElementById('input-linear');
    const inputA = document.getElementById('input-angular');

    try {
        const lZone = document.getElementById('joystick-left');
        if (lZone) {
            const managerL = nipplejs.create({ zone: lZone, mode: 'static', position: { left: '50%', top: '50%' }, color: '#00ffcc' });
            managerL.on('move', (evt, data) => {
                const dist = Math.min(data.distance / 75, 1.0);
                const max = (inputL ? parseFloat(inputL.value) : 0.2) || 0.2;
                moveVel.x = Math.sin(data.angle.radian) * dist * max;
                moveVel.y = -Math.cos(data.angle.radian) * dist * max;
            });
            managerL.on('start', () => activeJoysticks++);
            managerL.on('end', () => { activeJoysticks--; moveVel.x = 0; moveVel.y = 0; if (activeJoysticks <= 0) sendStop(); });
        }
        const rZone = document.getElementById('joystick-right');
        if (rZone) {
            const managerR = nipplejs.create({ zone: rZone, mode: 'static', position: { left: '50%', top: '50%' }, color: '#ff3366' });
            managerR.on('move', (evt, data) => {
                const dist = Math.min(data.distance / 75, 1.0);
                const max = (inputA ? parseFloat(inputA.value) : 1.0) || 1.0;
                moveVel.r = -Math.cos(data.angle.radian) * dist * max;
            });
            managerR.on('start', () => activeJoysticks++);
            managerR.on('end', () => { activeJoysticks--; moveVel.r = 0; if (activeJoysticks <= 0) sendStop(); });
        }
    } catch(e) { console.error(e); }

    function sendStop() { cmdVelTopic.publish(new ROSLIB.Message({ linear: { x: 0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } })); }

    setInterval(() => {
        if (activeJoysticks > 0) {
            cmdVelTopic.publish(new ROSLIB.Message({ linear: { x: moveVel.x, y: moveVel.y, z: 0 }, angular: { x: 0, y: 0, z: moveVel.r } }));
        }
    }, 50);

    // 7. Video & Services
    const video = document.getElementById('video-feed');
    if (video) video.src = 'http://' + window.location.hostname + ':8080/stream?topic=/usb_cam/image_raw';

    safeUI('btn-mirror-video', el => el.onclick = () => video && video.classList.toggle('mirror'));
    safeUI('btn-lock-map', el => el.onclick = () => {
        const isLocked = el.classList.toggle('btn-active');
        const controls = viewer.cameraControls || viewer.cameraControl; // Try both standard names
        if (controls) {
            controls.enabled = !isLocked;
            // Some versions use these:
            controls.userRotate = !isLocked;
            controls.userPan = !isLocked;
            controls.userZoom = !isLocked;
        }
        el.innerText = isLocked ? "解锁视角" : "锁定视角";
    });
    safeUI('btn-stop-nav', el => el.onclick = () => {
        cmdVelTopic.publish(new ROSLIB.Message({ linear: { x: 0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } }));
        new ROSLIB.Topic({ ros: ros, name: '/move_base/cancel', messageType: 'actionlib_msgs/GoalID' }).publish(new ROSLIB.Message({}));
    });

    // 8. Map Management
    function updateMapList() {
        new ROSLIB.Service({ ros: ros, name: '/map_manager/list_maps', serviceType: 'openclaw_ucar/ListMaps' }).callService(new ROSLIB.ServiceRequest({}), (res) => {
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
    safeUI('btn-delete-map', el => el.onclick = () => {
        const name = document.getElementById('select-maps').value;
        if (name && confirm("确定要删除地图 [" + name + "] 吗？")) {
            new ROSLIB.Service({ ros: ros, name: '/map_manager/delete_map', serviceType: 'openclaw_ucar/DeleteMap' }).callService(new ROSLIB.ServiceRequest({ map_name: name }), (res) => { alert(res.message); updateMapList(); });
        }
    });
};
