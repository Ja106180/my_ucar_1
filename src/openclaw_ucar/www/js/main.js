window.onload = function () {
    console.log("ROS3D RViz Dashboard (High Stability) initializing...");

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

    // 3. Event Management & View Control State

    // 此函数接管底层的 OrbitControls 状态，在启用拖拽工具时暂停操作
    function updateCameraControls() {
        if (viewer.cameraControls) {
            // 如果存在，禁用旋转/平移/缩放能力（锁定或是启用了拖拽工具时）
            const shouldDisable = (typeof currentTool !== 'undefined' && currentTool !== 'none');
            viewer.cameraControls.userRotate = !shouldDisable;
            viewer.cameraControls.userPan = !shouldDisable;
            viewer.cameraControls.userZoom = !shouldDisable;
            
            // 兼容有些版本的 OrbitControls 有 enabled 属性
            if (viewer.cameraControls.hasOwnProperty('enabled')) {
                viewer.cameraControls.enabled = !shouldDisable;
            }
        }
    }

    // 4. RViz Layers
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

    // Robot & Trajectory
    const robotBox = new THREE.Mesh(
        new THREE.BoxGeometry(0.25, 0.22, 0.1),
        new THREE.MeshBasicMaterial({ color: 0x00ffcc, transparent: true, opacity: 0.4 })
    );
    const boxLines = new THREE.LineSegments(new THREE.EdgesGeometry(robotBox.geometry), new THREE.LineBasicMaterial({ color: 0x00ffcc, linewidth: 2 }));
    const axes = new THREE.AxesHelper(0.4);
    const arrowHelper = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 0, 0.06), 0.2, 0xffcc00);

    const robotContainer = new THREE.Object3D();
    robotContainer.add(robotBox, boxLines, axes, arrowHelper);
    robotContainer.visible = false;
    viewer.scene.add(robotContainer);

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

    // 5. RViz Interaction (PRO DRAG & MAP CLEANUP)
    let currentTool = 'none';
    let isDragging = false;
    let dragStartPos = null;
    
    let rectMesh = null; // 框选修图的红色半透明网格
    const clearRegionClient = new ROSLIB.Service({ ros: ros, name: '/map_manager/clear_region', serviceType: 'openclaw_ucar/ClearRegion' });

    // Thicker Arrow for visibility
    const interactionArrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 0, 0.15), 0.6, 0x00ff00, 0.2, 0.1);
    interactionArrow.line.material.linewidth = 4;
    interactionArrow.visible = false;
    viewer.scene.add(interactionArrow);

    const initialPoseTopic = new ROSLIB.Topic({ ros: ros, name: '/initialpose', messageType: 'geometry_msgs/PoseWithCovarianceStamped' });
    const goalTopic = new ROSLIB.Topic({ ros: ros, name: '/move_base_simple/goal', messageType: 'geometry_msgs/PoseStamped' });

    function getMousePos(event) {
        const rect = mapCanvas.getBoundingClientRect();
        // 兼容 TouchEvent 和 MouseEvent/PointerEvent，防止算出 undefined 导致 NaN 崩溃
        const clientX = event.clientX !== undefined ? event.clientX : (event.touches && event.touches.length > 0 ? event.touches[0].clientX : 0);
        const clientY = event.clientY !== undefined ? event.clientY : (event.touches && event.touches.length > 0 ? event.touches[0].clientY : 0);

        const mouse = new THREE.Vector2(
            ((clientX - rect.left) / mapCanvas.offsetWidth) * 2 - 1,
            -((clientY - rect.top) / mapCanvas.offsetHeight) * 2 + 1
        );
        const raycaster = new THREE.Raycaster();
        raycaster.setFromCamera(mouse, viewer.camera);
        const target = new THREE.Vector3(NaN, NaN, NaN); // 默认填入 NaN 以便外围拦截毒药坐标
        raycaster.ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0, 0, 1), 0), target);
        return target;
    }

    // 采用 pointerdown 并在捕获阶段(true)拦截，阻止到底层 OrbitControls
    mapCanvas.addEventListener('pointerdown', (e) => {
        if (currentTool === 'none') return;
        
        // 核心病根解法：切断底层接收鼠标事件
        e.stopPropagation();
        e.preventDefault();
        
        const pos = getMousePos(e);
        // 全面毒药拦截：防止 NaN 或 Infinity（比如除0）坐标，这会导致后端序列化 null 使整个连接崩溃断开
        if (!isFinite(pos.x) || !isFinite(pos.y)) {
            console.warn("点击坐标异常(Infinity/NaN)，拦截。");
            return;
        }

        isDragging = true;
        dragStartPos = pos;
        dragStartPos.z = 0.15;
        
        if (currentTool === 'clear_noise') {
            if (!rectMesh) {
                const geo = new THREE.PlaneGeometry(1, 1);
                const mat = new THREE.MeshBasicMaterial({ color: 0xff3366, transparent: true, opacity: 0.4, side: THREE.DoubleSide });
                rectMesh = new THREE.Mesh(geo, mat);
                rectMesh.position.z = 0.1;
                viewer.scene.add(rectMesh);
            }
            rectMesh.scale.set(0.001, 0.001, 1);
            rectMesh.position.set(pos.x, pos.y, 0.1);
            rectMesh.visible = true;
            return;
        }

        interactionArrow.position.copy(dragStartPos);
        interactionArrow.setDirection(new THREE.Vector3(1, 0, 0));
        interactionArrow.setLength(0.6);
        // 使用原生更稳妥的上色方式
        if (interactionArrow.line && interactionArrow.line.material) {
            interactionArrow.line.material.color.setHex(0x00ff00);
        }
        if (interactionArrow.cone && interactionArrow.cone.material) {
            interactionArrow.cone.material.color.setHex(0x00ff00);
        }
        interactionArrow.visible = true;
    }, true);

    window.addEventListener('pointermove', (e) => {
        if (!isDragging) return;
        e.stopPropagation();
        e.preventDefault();

        const dragCurrentPos = getMousePos(e);
        if (!isFinite(dragCurrentPos.x) || !isFinite(dragCurrentPos.y)) return;

        if (currentTool === 'clear_noise' && rectMesh) {
            const width = Math.abs(dragCurrentPos.x - dragStartPos.x);
            const height = Math.abs(dragCurrentPos.y - dragStartPos.y);
            rectMesh.scale.set(Math.max(width, 0.02), Math.max(height, 0.02), 1);
            rectMesh.position.x = (dragStartPos.x + dragCurrentPos.x) / 2;
            rectMesh.position.y = (dragStartPos.y + dragCurrentPos.y) / 2;
            return;
        }

        const dir = new THREE.Vector3().subVectors(dragCurrentPos, dragStartPos);
        dir.z = 0;
        
        // 只有拖动长度足够长，才改变方向，避免方向在鼠标轻微抖动时归零
        if (dir.length() > 0.02) {
            interactionArrow.setDirection(dir.normalize());
            interactionArrow.setLength(Math.max(0.6, dir.length()));
        }
    }, true);

    window.addEventListener('pointerup', (e) => {
        if (!isDragging) return;
        e.stopPropagation();
        e.preventDefault();
        
        isDragging = false;
        interactionArrow.visible = false;
        
        const endPos = getMousePos(e);
        if (!isFinite(endPos.x) || !isFinite(endPos.y)) {
            if (rectMesh) rectMesh.visible = false;
            setTool('none');
            return;
        }

        if (currentTool === 'clear_noise') {
            if (rectMesh) rectMesh.visible = false;
            const mapSelect = document.getElementById('select-maps');
            const mapName = mapSelect ? mapSelect.value : null;
            if (!mapName) {
                alert("请先在左侧选择当前正在使用的地图名称再进行清理！");
                setTool('none');
                return;
            }
            const x_min = Math.min(dragStartPos.x, endPos.x);
            const x_max = Math.max(dragStartPos.x, endPos.x);
            const y_min = Math.min(dragStartPos.y, endPos.y);
            const y_max = Math.max(dragStartPos.y, endPos.y);

            if (Math.abs(x_max - x_min) < 0.1 || Math.abs(y_max - y_min) < 0.1) {
                console.log("框选面积太小，忽略清理");
            } else {
                console.log(`发送地图区域清除指令：X(${x_min.toFixed(2)}~${x_max.toFixed(2)}) Y(${y_min.toFixed(2)}~${y_max.toFixed(2)})`);
                const req = new ROSLIB.ServiceRequest({ map_name: mapName, x_min: x_min, y_min: y_min, x_max: x_max, y_max: y_max });
                clearRegionClient.callService(req, (res) => {
                    alert("操 作 完 成: \n" + res.message);
                });
            }
            setTool('none');
            return;
        }

        const dir = new THREE.Vector3().subVectors(endPos, dragStartPos);
        dir.z = 0;
        let yaw = Math.atan2(dir.y, dir.x);
        if (dir.length() < 0.02) yaw = 0;

        const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), yaw);

        // 构造严谨完整的 ROS Header，防某些版本的 rosbridge_server 缺少 stamp 或 seq 参数导致 Python 后端崩溃抛出异常
        const rosHeader = { seq: 0, stamp: { secs: 0, nsecs: 0 }, frame_id: 'map' };

        if (currentTool === 'pose') {
            initialPoseTopic.publish(new ROSLIB.Message({
                header: rosHeader,
                pose: {
                    pose: { position: { x: dragStartPos.x, y: dragStartPos.y, z: 0 }, orientation: { x: q.x, y: q.y, z: q.z, w: q.w } },
                    covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.06]
                }
            }));
            console.log("-> 已发送 2D 位姿估计");
        } else if (currentTool === 'goal') {
            goalTopic.publish(new ROSLIB.Message({
                header: rosHeader,
                // 致命 Bug 修复点：移除了层层嵌套的错误，严格遵循 geometry_msgs/PoseStamped 结构
                pose: { position: { x: dragStartPos.x, y: dragStartPos.y, z: 0 }, orientation: { x: q.x, y: q.y, z: q.z, w: q.w } }
            }));
            console.log("-> 已发送 2D 导航目标");
        }
        setTool('none'); // 发完自动归位
    }, true);

    function setTool(tool) {
        if (currentTool === tool) tool = 'none';
        currentTool = tool;
        safeUI('btn-pose-estimate', el => el.classList.toggle('btn-primary', tool === 'pose'));
        safeUI('btn-nav-goal', el => el.classList.toggle('btn-primary', tool === 'goal'));
        safeUI('btn-clear-noise', el => {
            if (tool === 'clear_noise') {
                el.style.backgroundColor = '#ff3366';
                el.style.color = '#ffffff';
            } else {
                el.style.backgroundColor = '';
                el.style.color = '#ff3366';
            }
        });
        updateCameraControls(); // 每次切换工具，就去同步刷新底层相机的锁定状态
    }

    safeUI('btn-pose-estimate', el => el.onclick = () => setTool('pose'));
    safeUI('btn-nav-goal', el => el.onclick = () => setTool('goal'));
    safeUI('btn-clear-noise', el => el.onclick = () => setTool('clear_noise'));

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
    setInterval(() => { if (activeJoysticks > 0) cmdVelTopic.publish(new ROSLIB.Message({ linear: { x: moveVel.x, y: moveVel.y, z: 0 }, angular: { x: 0, y: 0, z: moveVel.r } })); }, 50);

    // 7. Video & Services
    const video = document.getElementById('video-feed');
    if (video) video.src = 'http://' + window.location.hostname + ':8080/stream?topic=/usb_cam/image_raw';
    safeUI('btn-mirror-video', el => el.onclick = () => video && video.classList.toggle('mirror'));
    
    safeUI('btn-stop-nav', el => el.onclick = () => {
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
