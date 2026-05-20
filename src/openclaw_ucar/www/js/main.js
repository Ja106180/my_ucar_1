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
        updateRouteList();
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

    window.addEventListener('load', () => {
        setTimeout(updateMapList, 1500); 
        setTimeout(updateRouteList, 1500);
    });

    // 3. Event Management & View Control State

    // 废弃直接修改 OrbitControls 的旧方式，改用原生的顶级透明蒙层来 100% 物理级拦截鼠标事件
    const toolOverlay = document.createElement('div');
    toolOverlay.style.position = 'absolute';
    toolOverlay.style.top = '0';
    toolOverlay.style.left = '0';
    toolOverlay.style.width = '100%';
    toolOverlay.style.height = '100%';
    toolOverlay.style.zIndex = '9999';
    toolOverlay.style.display = 'none';
    toolOverlay.style.cursor = 'crosshair';
    // 根治绝招：告诉浏览器禁止原生滚动行为，确保所有的手指拖拽信号全数传递给 JS，不再发生“中途断联瘫痪”导致画完没反应卡在屏幕上
    toolOverlay.style.touchAction = 'none';
    // 确保 mapCanvas 能完美包裹住这个绝对定位蒙层
    mapCanvas.style.position = 'relative';
    mapCanvas.appendChild(toolOverlay);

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
        
        // --- 巡航系统：核心穿越监听逻辑 ---
        if (isPatrolling && currentPatrolIndex < patrolPoints.length) {
            const target = patrolPoints[currentPatrolIndex];
            const dist = Math.hypot(tf.translation.x - target.x, tf.translation.y - target.y);
            
            // 为了实现“不到0.5秒不停顿”的穿越效果，设置阈值0.4米。即没等它死死停住，直接发下个点
            if (dist < 0.4) {
                currentPatrolIndex++;
                if (currentPatrolIndex < patrolPoints.length) {
                    const nextTarget = patrolPoints[currentPatrolIndex];
                    goalTopic.publish(new ROSLIB.Message({
                        header: { seq: 0, stamp: { secs: 0, nsecs: 0 }, frame_id: 'map' },
                        pose: { position: { x: nextTarget.x, y: nextTarget.y, z: 0 }, orientation: { x: nextTarget.qx, y: nextTarget.qy, z: nextTarget.qz, w: nextTarget.qw } }
                    }));
                    console.log(`[巡航系统] 顺利打卡第 ${currentPatrolIndex} 个点，无缝奔向第 ${currentPatrolIndex + 1} 个点...`);
                } else {
                    isPatrolling = false; // 扫荡完毕
                    console.log("[巡航系统] 到达终点，收工！");
                    const tip = document.createElement('div');
                    tip.innerText = "✅ 全自动巡航任务圆满完成！";
                    tip.style.cssText = "position:fixed;top:10%;left:50%;transform:translateX(-50%);background:#4caf50;color:#fff;padding:10px 20px;border-radius:5px;z-index:100000;box-shadow:0 2px 10px rgba(0,0,0,0.5);";
                    document.body.appendChild(tip);
                    setTimeout(() => tip.remove(), 4000);
                }
            }
        }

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

    // --- 6. Hierarchical Navigation Route (层级导航) ---
    let currentRouteData = { goals: [] };
    let labelingState = 'none'; // 'goal', 'waypoint'
    let currentGoal = null;
    const routeVisualGroup = new THREE.Object3D();
    viewer.scene.add(routeVisualGroup);

    const listRoutesSrv = new ROSLIB.Service({ ros: ros, name: '/map_manager/list_routes', serviceType: 'openclaw_ucar/ListRoutes' });
    const saveRouteSrv = new ROSLIB.Service({ ros: ros, name: '/map_manager/save_route', serviceType: 'openclaw_ucar/SaveRoute' });
    const loadRouteSrv = new ROSLIB.Service({ ros: ros, name: '/map_manager/load_route', serviceType: 'openclaw_ucar/LoadRoute' });
    const deleteRouteSrv = new ROSLIB.Service({ ros: ros, name: '/map_manager/delete_route', serviceType: 'openclaw_ucar/DeleteRoute' });
    const executeGoalSrv = new ROSLIB.Service({ ros: ros, name: '/route_skill_node/execute_goal', serviceType: 'openclaw_ucar/ExecuteGoal' });

    // Helper to create 3D text sprites
    function makeTextSprite(message, parameters) {
        if (parameters === undefined) parameters = {};
        const fontface = parameters.hasOwnProperty("fontface") ? parameters["fontface"] : "Arial";
        const fontsize = parameters.hasOwnProperty("fontsize") ? parameters["fontsize"] : 32;
        const canvas = document.createElement('canvas');
        const context = canvas.getContext('2d');
        context.font = "Bold " + fontsize + "px " + fontface;
        const metrics = context.measureText(message);
        const textWidth = metrics.width;
        
        canvas.width = textWidth + 10;
        canvas.height = fontsize + 10;
        context.font = "Bold " + fontsize + "px " + fontface;
        context.fillStyle = "rgba(0, 255, 204, 1.0)"; // OpenClaw Cyan
        context.fillText(message, 5, fontsize);
        
        const texture = new THREE.Texture(canvas);
        texture.needsUpdate = true;
        const spriteMaterial = new THREE.SpriteMaterial({ map: texture });
        const sprite = new THREE.Sprite(spriteMaterial);
        sprite.scale.set(0.5, 0.25, 1);
        return sprite;
    }

    function drawRouteVisuals() {
        while(routeVisualGroup.children.length > 0) routeVisualGroup.remove(routeVisualGroup.children[0]);
        
        // Draw all saved goals
        const allGoals = [...currentRouteData.goals];
        // CRITICAL: Also draw the goal currently being labeled for real-time feedback
        if (currentGoal && currentGoal.pose) {
            allGoals.push(currentGoal);
        }

        if (allGoals.length === 0) return;

        const sphereGeo = new THREE.SphereGeometry(0.1, 12, 12);
        const goalMat = new THREE.MeshBasicMaterial({ color: 0x00ffcc });
        const wpMat = new THREE.MeshBasicMaterial({ color: 0xffaa00 });
        const lineMat = new THREE.LineBasicMaterial({ color: 0x00ffcc, linewidth: 1, transparent: true, opacity: 0.5 });

        allGoals.forEach((g, gIdx) => {
            const positions = [];
            const goalLetter = g.name ? g.name.toUpperCase() : "?";

            // Add waypoints
            g.waypoints.forEach((wp, wIdx) => {
                const mesh = new THREE.Mesh(sphereGeo, wpMat);
                mesh.position.set(wp.x, wp.y, 0.05);
                routeVisualGroup.add(mesh);
                positions.push(wp.x, wp.y, 0.05);

                // Add Waypoint Number Label (e.g. "1")
                const label = makeTextSprite((wIdx+1).toString(), { fontsize: 24 });
                label.position.set(wp.x, wp.y, 0.25);
                label.scale.set(0.3, 0.15, 1);
                routeVisualGroup.add(label);
            });

            // Add goal
            if (g.pose) {
                const gMesh = new THREE.Mesh(sphereGeo, goalMat);
                gMesh.position.set(g.pose.x, g.pose.y, 0.05);
                routeVisualGroup.add(gMesh);
                positions.push(g.pose.x, g.pose.y, 0.05);

                // Add Goal Letter Label (e.g. "A")
                const gLabel = makeTextSprite(goalLetter, { fontsize: 40 });
                gLabel.position.set(g.pose.x, g.pose.y, 0.35);
                routeVisualGroup.add(gLabel);
            }

            // Create line sequence
            if (positions.length > 3) {
                const geo = new THREE.BufferGeometry();
                const posArray = new Float32Array(positions);
                if (geo.setAttribute) geo.setAttribute('position', new THREE.BufferAttribute(posArray, 3));
                else if (geo.addAttribute) geo.addAttribute('position', new THREE.BufferAttribute(posArray, 3));
                routeVisualGroup.add(new THREE.Line(geo, lineMat));
            }
        });
    }

    function showPrompt(html, actions) {
        const box = document.createElement('div');
        box.className = 'modal-prompt';
        box.style.cssText = "position:fixed;top:50%;left:50%;transform:translate(-50%,-50%);background:#222;border:2px solid #00ffcc;padding:25px;z-index:100001;color:#fff;border-radius:10px;text-align:center;box-shadow:0 0 20px rgba(0,255,204,0.3);";
        box.innerHTML = html;
        document.body.appendChild(box);

        Object.keys(actions).forEach(id => {
            const btn = box.querySelector('#' + id);
            if (btn) btn.onclick = () => { document.body.removeChild(box); actions[id](); };
        });
    }

    function startRouteLabeling() {
        currentRouteData = { goals: [] };
        drawRouteVisuals();
        labelingState = 'goal';
        setTool('route_label');
        alert("【开始路线标点】\n1. 请在地图上点击标出第一个主目标点 (A)\n2. 标好后会提示您是否添加辅助导航点");
    }

    // 7. Multi-point Patrol (多点无缝巡航)
    let patrolPoints = [];
    let isPatrolling = false;
    let currentPatrolIndex = 0;
    const patrolGroup = new THREE.Object3D(); // 存巡航线路及点
    viewer.scene.add(patrolGroup);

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

    // 采用蒙层(toolOverlay)接收所有的点击动作，直接饿死底层的 OrbitControls
    toolOverlay.addEventListener('pointerdown', (e) => {
        if (currentTool === 'none') return;
        
        e.stopPropagation();
        e.preventDefault();
        // 绑定指针，即便手掌滑动过快出了屏幕，也能稳定触回发 pointerup / pointercancel
        if (toolOverlay.setPointerCapture) toolOverlay.setPointerCapture(e.pointerId);
        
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
        if (currentTool === 'route_label') {
            interactionArrow.visible = (labelingState === 'goal');
        } else {
            interactionArrow.visible = true;
        }
    });

    toolOverlay.addEventListener('pointermove', (e) => {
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
    });

    toolOverlay.addEventListener('pointerup', (e) => {
        if (!isDragging) return;
        e.stopPropagation();
        e.preventDefault();
        
        isDragging = false;
        
        const endPos = getMousePos(e);
        if (!isFinite(endPos.x) || !isFinite(endPos.y)) {
            if (rectMesh) rectMesh.visible = false;
            interactionArrow.visible = false;
            setTool('none');
            return;
        }

        if (currentTool === 'clear_noise') {
            const mapSelect = document.getElementById('select-maps');
            const mapName = mapSelect ? mapSelect.value : null;
            if (!mapName) {
                if (rectMesh) rectMesh.visible = false;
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
                if (rectMesh) rectMesh.visible = false;
                setTool('none');
            } else {
                // 定制原生 DOM 弹窗：绕过某些平板/工控机系统屏幕对自带 confirm 弹窗的屏蔽（自带被屏蔽的话就成了直接保存了）
                const box = document.createElement('div');
                box.style.position = 'fixed';
                box.style.top = '50%';
                box.style.left = '50%';
                box.style.transform = 'translate(-50%, -50%)';
                box.style.background = '#222';
                box.style.border = '2px solid #ff3366';
                box.style.padding = '25px';
                box.style.zIndex = '100000';
                box.style.color = '#fff';
                box.style.borderRadius = '10px';
                box.style.boxShadow = '0 0 20px rgba(0,0,0,0.8)';
                box.style.minWidth = '300px';
                box.style.textAlign = 'center';
                
                box.innerHTML = `
                    <h3 style="color:#ff3366; margin-top:0;">⚠️ 地图修编确认</h3>
                    <p style="font-size:16px;">您即将永久擦除红色框选的这一块区域信息！<br/>操作不可逆，请确认是否继续？</p>
                    <div style="display:flex; justify-content:space-around; margin-top:25px;">
                        <button id="btn-cancel-clear" class="btn" style="flex:1; margin-right:10px;">点错了取消</button>
                        <button id="btn-confirm-clear" class="btn btn-danger" style="flex:1; margin-left:10px;">马上清除</button>
                    </div>
                `;
                document.body.appendChild(box);

                document.getElementById('btn-cancel-clear').onclick = () => {
                    document.body.removeChild(box);
                    if (rectMesh) rectMesh.visible = false;
                    setTool('none');
                };

                document.getElementById('btn-confirm-clear').onclick = () => {
                    document.body.removeChild(box);
                    if (rectMesh) rectMesh.visible = false;
                    
                    console.log(`下发地图清理指令：X(${x_min.toFixed(2)}~${x_max.toFixed(2)}) Y(${y_min.toFixed(2)}~${y_max.toFixed(2)})`);
                    const req = new ROSLIB.ServiceRequest({ map_name: mapName, x_min: x_min, y_min: y_min, x_max: x_max, y_max: y_max });
                    clearRegionClient.callService(req, (res) => {
                        // 使用悬浮气泡替换原生 Alert
                        const tip = document.createElement('div');
                        tip.innerText = "执行结果: \n" + res.message;
                        tip.style.position = 'fixed';
                        tip.style.top = '10%'; tip.style.left = '50%'; tip.style.transform = 'translateX(-50%)';
                        tip.style.background = '#4caf50'; tip.style.color = '#fff';
                        tip.style.padding = '10px 20px'; tip.style.borderRadius = '5px'; tip.style.zIndex='100000';
                        document.body.appendChild(tip);
                        setTimeout(() => document.body.removeChild(tip), 3000);
                    });
                    setTool('none');
                };
            }
            return;
        }

        interactionArrow.visible = false;

        const dir = new THREE.Vector3().subVectors(endPos, dragStartPos);
        dir.z = 0;
        let yaw = Math.atan2(dir.y, dir.x);
        if (dir.length() < 0.02) yaw = 0;

        const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), yaw);

        // 构造严谨完整的 ROS Header，防某些版本的 rosbridge_server 缺少 stamp 或 seq 参数导致 Python 后端崩溃抛出异常
        const rosHeader = { seq: 0, stamp: { secs: 0, nsecs: 0 }, frame_id: 'map' };

        if (currentTool === 'patrol_add') {
            patrolPoints.push({
                x: dragStartPos.x, y: dragStartPos.y,
                qx: q.x, qy: q.y, qz: q.z, qw: q.w
            });
            drawPatrolRoute();
            // 不调用 setTool('none')，保持画点模式，允许疯狂咔咔连续画！
            return;
        }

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
        if (currentTool === 'route_label') {
            const dir = new THREE.Vector3().subVectors(endPos, dragStartPos);
            dir.z = 0;
            let yaw = Math.atan2(dir.y, dir.x);
            if (dir.length() < 0.02) yaw = 0;
            const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), yaw);

            if (labelingState === 'goal') {
                const goalName = String.fromCharCode(65 + currentRouteData.goals.length); // A, B, C...
                currentGoal = { name: goalName.toLowerCase(), pose: { x: dragStartPos.x, y: dragStartPos.y, z: 0, qx: q.x, qy: q.y, qz: q.z, qw: q.w }, waypoints: [] };
                drawRouteVisuals(); // Show the new goal point
                
                showPrompt(`<h3>📍 目标点 ${goalName} 已标定</h3><p>是否需要为 ${goalName} 点添加辅助导航点？<br/>(让小车先绕路经过某些点，最终再到达 ${goalName})</p>
                    <div style="display:flex;gap:10px;margin-top:20px;">
                        <button id="p-add-wp" class="btn btn-primary" style="flex:1">需要添加辅助点</button>
                        <button id="p-next-goal" class="btn" style="flex:1">不需要，标下一个主点</button>
                        <button id="p-finish" class="btn" style="flex:1;background:#4caf50;color:#fff;border:none;">全部标完并保存</button>
                    </div>`, {
                    'p-add-wp': () => { labelingState = 'waypoint'; },
                    'p-next-goal': () => { currentRouteData.goals.push(currentGoal); currentGoal = null; drawRouteVisuals(); labelingState = 'goal'; },
                    'p-finish': () => { currentRouteData.goals.push(currentGoal); currentGoal = null; finalizeRoute(); }
                });
            } else if (labelingState === 'waypoint') {
                currentGoal.waypoints.push({ x: dragStartPos.x, y: dragStartPos.y, z: 0, qx: 0, qy: 0, qz: 0, qw: 1 });
                drawRouteVisuals();
                const wpIdx = currentGoal.waypoints.length;
                showPrompt(`<h3>✨ 辅助点 ${wpIdx} 已添加</h3><p>您想继续为 ${currentGoal.name.toUpperCase()} 添加辅助点，还是结束？</p>
                    <div style="display:flex;gap:10px;margin-top:20px;">
                        <button id="p-wp-cont" class="btn btn-primary" style="flex:1">继续添加</button>
                        <button id="p-wp-done" class="btn" style="flex:1">结束该组辅助点</button>
                    </div>`, {
                    'p-wp-cont': () => { labelingState = 'waypoint'; },
                    'p-wp-done': () => { 
                        const finishedName = currentGoal ? currentGoal.name.toUpperCase() : "";
                        currentRouteData.goals.push(currentGoal); 
                        currentGoal = null;
                        drawRouteVisuals();
                        showPrompt(`<h3>主点 ${finishedName} 的分组已完成</h3><p>还要继续在地图上标下一个大点（如点位B）吗？</p>
                            <div style="display:flex;gap:10px;margin-top:20px;">
                                <button id="p-go-next" class="btn btn-primary" style="flex:1">标下一个主点</button>
                                <button id="p-go-finish" class="btn" style="flex:1;background:#4caf50;color:#fff;border:none;">标完了，保存路线</button>
                            </div>`, {
                            'p-go-next': () => { labelingState = 'goal'; },
                            'p-go-finish': () => { finalizeRoute(); }
                        });
                    }
                });
            }
            interactionArrow.visible = false;
            return;
        }

        setTool('none'); // 发完自动归位
    });

    // 保底机制：手指滑出范围或者被系统异常中断抓走拖拽信号时，主动取消，绝不让工具卡在屏幕上
    toolOverlay.addEventListener('pointercancel', (e) => {
        if (!isDragging) return;
        isDragging = false;
        if (rectMesh) rectMesh.visible = false;
        interactionArrow.visible = false;
        setTool('none');
    });

    function drawPatrolRoute() {
        // 先脱去旧衣裳
        while(patrolGroup.children.length > 0) {
            patrolGroup.remove(patrolGroup.children[0]);
        }
        if (patrolPoints.length === 0) return;

        // 1. 三度高光连线 (BufferGeometry 确保兼容各种版本的 Three.js)
        const geometry = new THREE.BufferGeometry();
        const positions = new Float32Array(patrolPoints.length * 3);
        patrolPoints.forEach((pt, i) => {
            positions[i*3] = pt.x;
            positions[i*3+1] = pt.y;
            positions[i*3+2] = 0.05;
        });
        
        // 核心兼容性修复：旧版本 Three.js 用 addAttribute，新版本用 setAttribute
        if (geometry.setAttribute) {
            geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
        } else if (geometry.addAttribute) {
            geometry.addAttribute('position', new THREE.BufferAttribute(positions, 3));
        }
        
        const lineMaterial = new THREE.LineBasicMaterial({ color: 0xffaa00, linewidth: 3 });
        patrolGroup.add(new THREE.Line(geometry, lineMaterial));

        // 2. 在每个坐标打卡插小旗（球体）
        const sphereGeo = new THREE.SphereGeometry(0.12, 16, 16);
        const matNormal = new THREE.MeshBasicMaterial({ color: 0xffaa00 });
        const matEnd = new THREE.MeshBasicMaterial({ color: 0xff3366 });

        patrolPoints.forEach((pt, index) => {
            // 最后一个目的地是显眼的粉红色
            const sphere = new THREE.Mesh(sphereGeo, index === patrolPoints.length - 1 ? matEnd : matNormal);
            sphere.position.set(pt.x, pt.y, 0.05);
            patrolGroup.add(sphere);
        });
    }

    function setTool(tool) {
        if (currentTool === tool) tool = 'none';
        currentTool = tool;
        safeUI('btn-pose-estimate', el => el.classList.toggle('btn-primary', tool === 'pose'));
        safeUI('btn-nav-goal', el => el.classList.toggle('btn-primary', tool === 'goal'));
        safeUI('btn-patrol-add', el => el.classList.toggle('btn-primary', tool === 'patrol_add'));
        safeUI('btn-clear-noise', el => {
            if (tool === 'clear_noise') {
                el.style.backgroundColor = '#ff3366';
                el.style.color = '#ffffff';
            } else {
                el.style.backgroundColor = '';
                el.style.color = '#ff3366';
            }
        });

        // 核心隔离逻辑：只需改变事件拦截蒙层的显示状态，彻底解决底层地图跟着走的问题
        if (tool !== 'none') {
            toolOverlay.style.display = 'block';
        } else {
            toolOverlay.style.display = 'none';
        }
    }

    safeUI('btn-pose-estimate', el => el.onclick = () => setTool('pose'));
    safeUI('btn-nav-goal', el => el.onclick = () => setTool('goal'));
    safeUI('btn-clear-noise', el => el.onclick = () => setTool('clear_noise'));
    safeUI('btn-patrol-add', el => el.onclick = () => setTool('patrol_add'));

    safeUI('btn-route-label', el => el.onclick = startRouteLabeling);

    function updateRouteList() {
        listRoutesSrv.callService(new ROSLIB.ServiceRequest({}), (res) => {
            if (res.success) {
                safeUI('select-routes', select => {
                    select.innerHTML = '<option value="">-- 选择已有路线 --</option>';
                    res.routes.forEach(r => {
                        const opt = document.createElement('option');
                        opt.value = r; opt.innerText = r;
                        select.appendChild(opt);
                    });
                });
            }
        });
    }

    function finalizeRoute() {
        setTool('none');
        labelingState = 'none';
        const name = prompt("请输入此导航路线组的名称：", "route_" + new Date().getHours() + new Date().getMinutes());
        if (name) {
            saveRouteSrv.callService(new ROSLIB.ServiceRequest({ route_name: name, route_json: JSON.stringify(currentRouteData) }), (res) => {
                alert(res.message);
                if (res.success) {
                    updateRouteList(); // Refresh list after saving
                }
            });
        }
    }

    safeUI('btn-load-route', el => el.onclick = () => {
        const name = document.getElementById('select-routes').value;
        if (name) loadRouteSrv.callService(new ROSLIB.ServiceRequest({ route_name: name }), res => alert(res.message));
    });

    safeUI('btn-delete-route', el => el.onclick = () => {
        const name = document.getElementById('select-routes').value;
        if (name && confirm("确定要删除路线 [" + name + "] 吗？")) {
            deleteRouteSrv.callService(new ROSLIB.ServiceRequest({ route_name: name }), res => { alert(res.message); updateRouteList(); });
        }
    });

    safeUI('btn-execute-goal', el => el.onclick = () => {
        const goalName = document.getElementById('input-goal-name').value;
        if (!goalName) { alert("司令，请输入要执行的目标名称（如 A, B 或 C）"); return; }
        executeGoalSrv.callService(new ROSLIB.ServiceRequest({ goal_name: goalName }), res => {
            if (res.success) document.getElementById('btn-execute-goal').innerHTML = "🚀 运行中...";
            else alert("启动失败: " + res.message);
        });
    });

    safeUI('btn-patrol-clear', el => el.onclick = () => {
        isPatrolling = false;
        patrolPoints = [];
        drawPatrolRoute();
    });

    safeUI('btn-patrol-start', el => el.onclick = () => {
        if (patrolPoints.length === 0) {
            alert("司令，路线还没画呢！请先点击【地图落子标点】在图上布防！");
            return;
        }
        setTool('none'); // 先立刻让出工具焦点，防误画
        isPatrolling = true;
        currentPatrolIndex = 0;
        
        // 引擎点火，直接向后端倾泻第一发精确制导弹药
        const first = patrolPoints[0];
        goalTopic.publish(new ROSLIB.Message({
            header: { seq: 0, stamp: { secs: 0, nsecs: 0 }, frame_id: 'map' },
            pose: { position: { x: first.x, y: first.y, z: 0 }, orientation: { x: first.qx, y: first.qy, z: first.qz, w: first.qw } }
        }));
        console.log("[巡航系统] 🚀 引擎点火！自动驾驶向着第 1 个点破浪...");
    });

    // 6. Dual Joystick & Keyboard Control
    const cmdVelTopic = new ROSLIB.Topic({ ros: ros, name: '/cmd_vel', messageType: 'geometry_msgs/Twist' });
    let moveVel = { x: 0, y: 0, r: 0 };
    let activeJoysticks = 0;
    const inputL = document.getElementById('input-linear');
    const inputA = document.getElementById('input-angular');

    // 键盘控制状态
    const keysPressed = {};
    window.addEventListener('keydown', (e) => { keysPressed[e.key.toLowerCase()] = true; });
    window.addEventListener('keyup', (e) => { keysPressed[e.key.toLowerCase()] = false; });

    // Subscribe to Active Route for Visualization
    const activeRouteSub = new ROSLIB.Topic({ ros: ros, name: '/openclaw/active_route', messageType: 'std_msgs/String' });
    activeRouteSub.subscribe((msg) => {
        try {
            const data = JSON.parse(msg.data);
            currentRouteData = data;
            drawRouteVisuals();
            console.log("-> 自动驾驶路线已同步并渲染完毕");
        } catch(e) { console.error("解析路线数据失败:", e); }
    });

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
            managerL.on('end', () => { activeJoysticks--; moveVel.x = 0; moveVel.y = 0; });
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
            managerR.on('end', () => { activeJoysticks--; moveVel.r = 0; });
        }
    } catch(e) { console.error(e); }

    function sendStop() { cmdVelTopic.publish(new ROSLIB.Message({ linear: { x: 0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } })); }
    
    let isMoving = false;
    setInterval(() => {
        let kbX = 0, kbY = 0;
        // 只有当焦点不在输入框时才响应键盘
        if (document.activeElement.tagName !== 'INPUT' && document.activeElement.tagName !== 'TEXTAREA') {
            const maxL = (inputL ? parseFloat(inputL.value) : 0.2) || 0.2;
            if (keysPressed['w'] || keysPressed['arrowup']) kbX += maxL;
            if (keysPressed['s'] || keysPressed['arrowdown']) kbX -= maxL;
            if (keysPressed['a'] || keysPressed['arrowleft']) kbY += maxL;
            if (keysPressed['d'] || keysPressed['arrowright']) kbY -= maxL;
        }

        const currentMoving = (activeJoysticks > 0 || kbX !== 0 || kbY !== 0);

        if (currentMoving) {
            cmdVelTopic.publish(new ROSLIB.Message({
                linear: { x: moveVel.x + kbX, y: moveVel.y + kbY, z: 0 },
                angular: { x: 0, y: 0, z: moveVel.r }
            }));
            isMoving = true;
        } else if (isMoving) {
            sendStop();
            isMoving = false;
        }
    }, 50);

    // 7. Video & Services
    const video = document.getElementById('video-feed');
    if (video) video.src = 'http://' + window.location.hostname + ':8080/stream?topic=/usb_cam/image_raw';
    safeUI('btn-mirror-video', el => el.onclick = () => video && video.classList.toggle('mirror'));
    
    safeUI('btn-stop-nav', el => el.onclick = () => {
        isPatrolling = false; // 同步掐断前端持续不断的分发心跳机制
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

    // 9. Voice Interaction (VAD / Direction Detection)
    const toggleVoiceSrv = new ROSLIB.Service({
        ros: ros,
        name: '/map_manager/toggle_voice_direction',
        serviceType: 'std_srvs/SetBool'
    });

    let isVoiceActive = false;

    safeUI('btn-toggle-voice', el => {
        el.onclick = () => {
            const nextState = !isVoiceActive;
            el.disabled = true;
            el.innerText = nextState ? "正在启动..." : "正在关闭...";
            
            toggleVoiceSrv.callService(new ROSLIB.ServiceRequest({ data: nextState }), (res) => {
                el.disabled = false;
                if (res.success) {
                    isVoiceActive = nextState;
                    if (isVoiceActive) {
                        el.innerText = "🛑 关闭语音方位检测";
                        el.classList.add("btn-danger");
                        safeUI('voice-awake-status', statusEl => {
                            statusEl.innerText = '已启动 (休眠中)';
                            statusEl.className = 'status-badge online';
                            statusEl.style.background = '#238636';
                        });
                    } else {
                        el.innerText = "开启语音方位检测";
                        el.classList.remove("btn-danger");
                        safeUI('voice-awake-status', statusEl => {
                            statusEl.innerText = '未启动';
                            statusEl.className = 'status-badge offline';
                            statusEl.style.background = '';
                        });
                        safeUI('voice-awake-angle', angleEl => {
                            angleEl.innerText = '--';
                        });
                    }
                } else {
                    alert("操作失败: " + res.message);
                    el.innerText = isVoiceActive ? "🛑 关闭语音方位检测" : "开启语音方位检测";
                }
            });
        };
    });

    // Subscribe to Awake Flag (1 = awake, 0 = sleep)
    const awakeFlagTopic = new ROSLIB.Topic({
        ros: ros,
        name: '/awake_flag',
        messageType: 'std_msgs/Int8'
    });
    awakeFlagTopic.subscribe((msg) => {
        if (!isVoiceActive) return;
        safeUI('voice-awake-status', el => {
            if (msg.data === 1) {
                el.innerText = '已唤醒';
                el.className = 'status-badge online';
                el.style.background = '#e6a23c'; // Orange-gold for awake status
            } else {
                el.innerText = '已启动 (休眠中)';
                el.className = 'status-badge online';
                el.style.background = '#238636'; // Standard active green
            }
        });
    });

    // Subscribe to Awake Angle
    const awakeAngleTopic = new ROSLIB.Topic({
        ros: ros,
        name: '/mic/awake/angle',
        messageType: 'std_msgs/Int32'
    });
    awakeAngleTopic.subscribe((msg) => {
        if (!isVoiceActive) return;
        safeUI('voice-awake-angle', el => {
            el.innerText = msg.data + '°';
        });
    });

    // 10. 520 Heart Dance Controller
    const toggleHeartDanceSrv = new ROSLIB.Service({
        ros: ros,
        name: '/map_manager/toggle_heart_dance',
        serviceType: 'std_srvs/SetBool'
    });

    let isHeartActive = false;
    let heartInterval = null;
    let currentVisualMode = 'galaxy'; // 'galaxy', 'balloons', 'bounce'
    let modeInterval = null;
    let spawnInterval = null;
    let bounceParticles = [];
    let bounceAnimationId = null;

    function startFloatingHearts() {
        if (spawnInterval) return;
        let overlay = document.getElementById('hearts-overlay');
        if (!overlay) {
            overlay = document.createElement('div');
            overlay.id = 'hearts-overlay';
            overlay.style.position = 'fixed';
            overlay.style.top = '0';
            overlay.style.left = '0';
            overlay.style.width = '100vw';
            overlay.style.height = '100vh';
            overlay.style.pointerEvents = 'none';
            overlay.style.zIndex = '99999';
            overlay.style.overflow = 'hidden';
            overlay.style.opacity = '1';
            overlay.style.background = 'radial-gradient(circle, rgba(255, 51, 102, 0.15) 0%, rgba(123, 44, 191, 0.08) 60%, rgba(0, 0, 0, 0) 90%)';
            overlay.style.transition = 'opacity 1.5s ease-out, background 1.5s ease-in-out';
            document.body.appendChild(overlay);
        }
        
        // Inject rich CSS keyframe animations (heartBeat, colorShift, balloonSway)
        let styleNode = document.getElementById('heart-dance-style');
        if (!styleNode) {
            styleNode = document.createElement('style');
            styleNode.id = 'heart-dance-style';
            styleNode.innerHTML = `
                @keyframes heartBeat {
                    0% { transform: translate(-50%, -50%) scale(0.92); filter: drop-shadow(0 0 15px rgba(255, 51, 102, 0.6)) drop-shadow(0 0 30px rgba(255, 102, 153, 0.4)); }
                    100% { transform: translate(-50%, -50%) scale(1.12); filter: drop-shadow(0 0 35px rgba(255, 51, 102, 0.9)) drop-shadow(0 0 60px rgba(255, 51, 102, 0.6)); }
                }
                @keyframes colorShift {
                    0% { color: #ff3366; text-shadow: 0 0 12px #ff3366, 0 0 25px rgba(255,51,102,0.5); }
                    50% { color: #ff99bb; text-shadow: 0 0 22px #ff99bb, 0 0 40px #ff3366; }
                    100% { color: #ffcc00; text-shadow: 0 0 18px #ffcc00, 0 0 30px #ffffff; }
                }
                @keyframes balloonSway {
                    0% { margin-left: -20px; transform: rotate(-5deg); }
                    100% { margin-left: 20px; transform: rotate(5deg); }
                }
            `;
            document.head.appendChild(styleNode);
        }

        // Central glowing pulsing heart card
        let centerHeart = document.createElement('div');
        centerHeart.id = 'center-pulse-heart';
        centerHeart.style.position = 'absolute';
        centerHeart.style.top = '50%';
        centerHeart.style.left = '50%';
        centerHeart.style.transform = 'translate(-50%, -50%)';
        centerHeart.style.textAlign = 'center';
        centerHeart.style.userSelect = 'none';
        centerHeart.style.pointerEvents = 'none';
        centerHeart.style.zIndex = '9999';
        centerHeart.style.transition = 'opacity 1s ease-out';
        centerHeart.style.opacity = '0';
        centerHeart.style.animation = 'heartBeat 1.0s infinite alternate ease-in-out';
        
        centerHeart.innerHTML = `
            <div style="font-size: 220px; color: #ff3366; position: relative; line-height: 1;">
                ❤
                <div style="position: absolute; top: 46%; left: 50%; transform: translate(-50%, -50%); font-size: 34px; font-weight: bold; color: #ffffff; text-shadow: 0 0 15px rgba(255, 51, 102, 1), 0 0 30px rgba(255, 51, 102, 0.8); width: 220px; font-family: 'Microsoft YaHei', sans-serif; letter-spacing: 5px;">
                    小玲
                </div>
            </div>
        `;
        overlay.appendChild(centerHeart);
        
        setTimeout(() => {
            centerHeart.style.opacity = '1';
        }, 100);

        // 5 Seconds Stage-Show Mode Switcher! (Galaxy -> Balloons -> Bounce)
        currentVisualMode = 'galaxy';
        modeInterval = setInterval(() => {
            if (currentVisualMode === 'galaxy') {
                currentVisualMode = 'balloons';
                stopBounceEngine();
                overlay.style.background = 'radial-gradient(circle, rgba(255, 102, 153, 0.12) 0%, rgba(255, 51, 102, 0.05) 60%, rgba(0, 0, 0, 0) 90%)';
            } else if (currentVisualMode === 'balloons') {
                currentVisualMode = 'bounce';
                overlay.style.background = 'radial-gradient(circle, rgba(123, 44, 191, 0.15) 0%, rgba(255, 51, 102, 0.05) 60%, rgba(0, 0, 0, 0) 90%)';
                startBounceEngine();
            } else {
                currentVisualMode = 'galaxy';
                stopBounceEngine();
                overlay.style.background = 'radial-gradient(circle, rgba(255, 51, 102, 0.15) 0%, rgba(123, 44, 191, 0.08) 60%, rgba(0, 0, 0, 0) 90%)';
            }
        }, 5000);
        
        // Spawn loop for galaxy and balloon particles
        const pool = ['❤', '💖', '💗', '💕', '🌹', '🌸', '✨', '✨', '小玲', '小玲'];
        spawnInterval = setInterval(() => {
            if (currentVisualMode === 'galaxy') {
                spawnGalaxyParticle(pool, overlay);
            } else if (currentVisualMode === 'balloons') {
                spawnBalloonParticle(overlay);
            }
        }, 70);

        window.addEventListener('mousemove', triggerCursorTrail);
    }

    function spawnGalaxyParticle(pool, overlay) {
        const heart = document.createElement('div');
        const item = pool[Math.floor(Math.random() * pool.length)];
        heart.innerText = item;
        heart.className = 'galaxy-pt';
        
        heart.style.position = 'absolute';
        heart.style.left = Math.random() * 100 + 'vw';
        heart.style.top = Math.random() * 100 + 'vh';
        heart.style.opacity = '0';
        heart.style.transform = 'scale(0.1) rotate(0deg)';
        
        if (item === '小玲') {
            heart.style.fontSize = (Math.random() * 16 + 24) + 'px';
            heart.style.fontWeight = 'bold';
            heart.style.animation = 'colorShift 2.5s infinite alternate ease-in-out';
            heart.style.fontFamily = "'Microsoft YaHei', sans-serif";
        } else if (item === '✨') {
            heart.style.fontSize = (Math.random() * 16 + 16) + 'px';
            heart.style.color = '#ffcc00';
            heart.style.textShadow = '0 0 10px #ffcc00, 0 0 20px #ffffff';
        } else {
            heart.style.fontSize = (Math.random() * 22 + 20) + 'px';
            heart.style.color = '#ff3366';
            heart.style.textShadow = '0 0 8px rgba(255, 51, 102, 0.6)';
        }
        
        heart.style.userSelect = 'none';
        heart.style.pointerEvents = 'none';
        
        const duration = Math.random() * 2.5 + 3.0;
        heart.style.transition = 'all ' + duration + 's cubic-bezier(0.1, 0.5, 0.2, 1)';
        overlay.appendChild(heart);
        
        setTimeout(() => {
            heart.style.opacity = Math.random() * 0.7 + 0.3;
            const dx = Math.random() * 400 - 200;
            const dy = Math.random() * 400 - 200;
            const scale = Math.random() * 1.3 + 0.6;
            const rot = Math.random() * 720 - 360;
            heart.style.transform = 'translate(' + dx + 'px, ' + dy + 'px) scale(' + scale + ') rotate(' + rot + 'deg)';
        }, 30);
        
        setTimeout(() => {
            heart.style.transition = 'opacity 0.8s ease-out';
            heart.style.opacity = '0';
            setTimeout(() => heart.remove(), 800);
        }, (duration - 0.8) * 1000);
    }

    function spawnBalloonParticle(overlay) {
        const balloon = document.createElement('div');
        balloon.className = 'balloon-pt';
        
        const models = [
            { text: '🎈 小玲', size: 48, color: '#ff3366', shadow: '0 0 15px rgba(255, 51, 102, 0.6)' },
            { text: '💖', size: 68, color: '#ff6699', shadow: '0 0 20px rgba(255, 102, 153, 0.7)' },
            { text: '🌸', size: 58, color: '#ff99bb', shadow: '0 0 15px rgba(255, 153, 187, 0.5)' },
            { text: '💕', size: 62, color: '#ff0055', shadow: '0 0 25px rgba(255, 0, 85, 0.6)' }
        ];
        const m = models[Math.floor(Math.random() * models.length)];
        
        balloon.innerText = m.text;
        balloon.style.position = 'absolute';
        balloon.style.bottom = '-100px';
        balloon.style.left = Math.random() * 100 + 'vw';
        balloon.style.fontSize = m.size + 'px';
        balloon.style.color = m.color;
        balloon.style.textShadow = m.shadow;
        balloon.style.fontWeight = 'bold';
        balloon.style.fontFamily = "'Microsoft YaHei', sans-serif";
        balloon.style.userSelect = 'none';
        balloon.style.pointerEvents = 'none';
        
        balloon.style.animation = 'balloonSway ' + (Math.random() * 1.5 + 2.0) + 's infinite alternate ease-in-out';
        
        const duration = Math.random() * 3.0 + 4.5;
        balloon.style.transition = 'top ' + duration + 's cubic-bezier(0.25, 0.46, 0.45, 0.94), opacity ' + duration + 's ease-in-out';
        overlay.appendChild(balloon);
        
        setTimeout(() => {
            balloon.style.top = '-150px';
            balloon.style.opacity = '1';
        }, 50);
        
        setTimeout(() => {
            balloon.remove();
        }, duration * 1000 + 100);
    }

    function startBounceEngine() {
        const overlay = document.getElementById('hearts-overlay');
        if (!overlay) return;
        
        stopBounceEngine();
        
        const items = ['❤', '💖', '✨', '🌹', '小玲', '🌸', '💗', '💕', '小玲', '✨'];
        const count = 25;
        const w = window.innerWidth;
        const h = window.innerHeight;
        
        for (let i = 0; i < count; i++) {
            const el = document.createElement('div');
            const chosen = items[i % items.length];
            el.innerText = chosen;
            el.style.position = 'absolute';
            el.style.zIndex = '9998';
            el.style.userSelect = 'none';
            el.style.pointerEvents = 'none';
            
            if (chosen === '小玲') {
                el.style.fontSize = (Math.random() * 12 + 28) + 'px';
                el.style.color = '#ff3366';
                el.style.fontWeight = 'bold';
                el.style.animation = 'colorShift 3s infinite alternate ease-in-out';
                el.style.fontFamily = "'Microsoft YaHei', sans-serif";
            } else if (chosen === '✨') {
                el.style.fontSize = (Math.random() * 10 + 20) + 'px';
                el.style.color = '#ffcc00';
                el.style.textShadow = '0 0 10px #ffcc00, 0 0 20px #ffffff';
            } else {
                el.style.fontSize = (Math.random() * 15 + 25) + 'px';
                el.style.color = '#ff3366';
                el.style.textShadow = '0 0 12px rgba(255, 51, 102, 0.7)';
            }
            
            el.style.transition = 'transform 0.1s ease-out';
            overlay.appendChild(el);
            
            const px = Math.random() * (w - 200) + 50;
            const py = Math.random() * (h - 200) + 50;
            
            const vx = (Math.random() * 3 + 2.5) * (Math.random() > 0.5 ? 1 : -1);
            const vy = (Math.random() * 3 + 2.5) * (Math.random() > 0.5 ? 1 : -1);
            
            bounceParticles.push({
                el: el,
                x: px,
                y: py,
                vx: vx,
                vy: vy,
                size: chosen === '小玲' ? 120 : 50
            });
        }
        
        updateBounce();
    }

    function updateBounce() {
        if (currentVisualMode !== 'bounce') return;
        const w = window.innerWidth;
        const h = window.innerHeight;
        
        bounceParticles.forEach(p => {
            p.x += p.vx;
            p.y += p.vy;
            
            if (p.x < 10) {
                p.x = 10;
                p.vx = -p.vx;
                p.el.style.transform = 'scale(1.25)';
                setTimeout(() => { p.el.style.transform = 'scale(1)'; }, 100);
            } else if (p.x > w - p.size) {
                p.x = w - p.size;
                p.vx = -p.vx;
                p.el.style.transform = 'scale(1.25)';
                setTimeout(() => { p.el.style.transform = 'scale(1)'; }, 100);
            }
            
            if (p.y < 10) {
                p.y = 10;
                p.vy = -p.vy;
                p.el.style.transform = 'scale(1.25)';
                setTimeout(() => { p.el.style.transform = 'scale(1)'; }, 100);
            } else if (p.y > h - 80) {
                p.y = h - 80;
                p.vy = -p.vy;
                p.el.style.transform = 'scale(1.25)';
                setTimeout(() => { p.el.style.transform = 'scale(1)'; }, 100);
            }
            
            p.el.style.left = p.x + 'px';
            p.el.style.top = p.y + 'px';
        });
        
        bounceAnimationId = requestAnimationFrame(updateBounce);
    }

    function stopBounceEngine() {
        if (bounceAnimationId) {
            cancelAnimationFrame(bounceAnimationId);
            bounceAnimationId = null;
        }
        bounceParticles.forEach(p => {
            p.el.style.transition = 'opacity 0.5s ease-out';
            p.el.style.opacity = '0';
            setTimeout(() => p.el.remove(), 500);
        });
        bounceParticles = [];
    }

    function triggerCursorTrail(e) {
        const overlay = document.getElementById('hearts-overlay');
        if (!overlay) return;
        
        for (let i = 0; i < 2; i++) {
            const trail = document.createElement('div');
            const items = ['❤', '💖', '✨', '🌹', '小玲'];
            const chosen = items[Math.floor(Math.random() * items.length)];
            
            trail.innerText = chosen;
            trail.style.position = 'absolute';
            trail.style.left = (e.clientX + (Math.random() * 20 - 10)) + 'px';
            trail.style.top = (e.clientY + (Math.random() * 20 - 10)) + 'px';
            trail.style.fontSize = (chosen === '小玲' ? '16px' : (Math.random() * 12 + 10) + 'px');
            
            if (chosen === '小玲') {
                trail.style.color = '#ff99bb';
                trail.style.fontWeight = 'bold';
                trail.style.textShadow = '0 0 6px #ff3366';
                trail.style.fontFamily = "'Microsoft YaHei', sans-serif";
            } else if (chosen === '✨') {
                trail.style.color = '#ffcc00';
                trail.style.textShadow = '0 0 6px #ffcc00';
            } else {
                trail.style.color = '#ff3366';
                trail.style.textShadow = '0 0 5px rgba(255, 51, 102, 0.6)';
            }
            
            trail.style.pointerEvents = 'none';
            trail.style.zIndex = '100000';
            trail.style.transition = 'all 1.0s cubic-bezier(0.1, 0.8, 0.3, 1)';
            trail.style.transform = 'scale(1)';
            overlay.appendChild(trail);
            
            setTimeout(() => {
                trail.style.transform = 'translateY(' + (Math.random() * -60 - 20) + 'px) translateX(' + (Math.random() * 60 - 30) + 'px) scale(0.2) rotate(' + (Math.random() * 180) + 'deg)';
                trail.style.opacity = '0';
            }, 30);
            
            setTimeout(() => {
                trail.remove();
            }, 1000);
        }
    }

    function stopFloatingHearts() {
        window.removeEventListener('mousemove', triggerCursorTrail);
        if (modeInterval) {
            clearInterval(modeInterval);
            modeInterval = null;
        }
        if (spawnInterval) {
            clearInterval(spawnInterval);
            spawnInterval = null;
        }
        stopBounceEngine();
        const overlay = document.getElementById('hearts-overlay');
        if (overlay) {
            overlay.style.transition = 'opacity 2.0s ease-out';
            overlay.style.opacity = '0';
            setTimeout(() => {
                overlay.remove();
            }, 2000);
        }
    }

    safeUI('btn-heart-dance', el => {
        el.onclick = () => {
            const nextState = !isHeartActive;
            el.disabled = true;
            el.innerText = nextState ? "正在唤醒爱心舞..." : "正在停止...";
            
            toggleHeartDanceSrv.callService(new ROSLIB.ServiceRequest({ data: nextState }), (res) => {
                el.disabled = false;
                if (res.success) {
                    isHeartActive = nextState;
                    if (isHeartActive) {
                        el.innerText = "💖 小玲专属之舞进行中 (点击停止) 💖";
                        el.style.background = "linear-gradient(135deg, #ff0055 0%, #ff3366 100%)";
                        startFloatingHearts();
                    } else {
                        el.innerText = "开启 520 爱心舞";
                        el.style.background = "linear-gradient(135deg, #ff3366 0%, #ff6699 100%)";
                        stopFloatingHearts();
                    }
                } else {
                    alert("开启浪漫之舞失败: " + res.message);
                    el.innerText = isHeartActive ? "💖 小玲专属之舞进行中 (点击停止) 💖" : "开启 520 爱心舞";
                }
            });
        };
    });
};
