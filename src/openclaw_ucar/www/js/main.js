// ============================================
// OpenClaw UCAR Web Console - Main Application
// ROS1 + Canvas-based Map Visualization
// ============================================

let ros = null;
let canvas = null;
let ctx = null;
let mapData = null;
let robotPose = { x: 0, y: 0, theta: 0 };
let scanData = null;
let currentTool = 'none';
let mapScale = 1.0;
let mapOffsetX = 0;
let mapOffsetY = 0;
let isEstopActive = false;

// Canvas绘制参数
const GRID_COLOR = 'rgba(200, 200, 200, 0.3)';
const GRID_SIZE = 1.0; // 1米网格
const ROBOT_COLOR = '#00ffcc';
const ROBOT_SIZE = 0.3;
const LASER_COLOR = '#ff6b6b';
const PATH_COLOR = '#4ecdc4';

// ============================================
// 初始化
// ============================================
window.onload = function() {
    console.log("OpenClaw UCAR Web Console initializing...");
    
    // 初始化Canvas
    canvas = document.getElementById('mapCanvas');
    ctx = canvas.getContext('2d');
    resizeCanvas();
    window.addEventListener('resize', resizeCanvas);
    
    // 初始化ROS连接
    initROS();
    
    // 初始化事件监听
    initEventListeners();
    
    // 初始化摇杆
    initJoystick();
    
    // 启动渲染循环
    setInterval(render, 50); // 20Hz
};

// ============================================
// Canvas管理
// ============================================
function resizeCanvas() {
    const wrapper = document.querySelector('.canvas-wrapper');
    if (wrapper) {
        canvas.width = wrapper.clientWidth;
        canvas.height = wrapper.clientHeight;
    }
}

function render() {
    // 清空画布
    ctx.fillStyle = '#ffffff';
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    
    if (mapData) {
        drawMap();
        drawGrid();
        drawRobot();
        if (scanData) drawLaserScan();
    } else {
        drawLoadingMessage();
    }
}

function drawLoadingMessage() {
    ctx.fillStyle = 'rgba(0, 0, 0, 0.5)';
    ctx.font = '16px Arial';
    ctx.fillText('等待地图数据...', 20, 40);
}

// ============================================
// 地图绘制 (RViz风格)
// ============================================
function drawMap() {
    if (!mapData || !mapData.data) return;
    
    const width = mapData.info.width;
    const height = mapData.info.height;
    const resolution = mapData.info.resolution;
    
    // 计算缩放因子
    const scaleX = canvas.width / (width * resolution);
    const scaleY = canvas.height / (height * resolution);
    mapScale = Math.min(scaleX, scaleY) * 0.95;
    
    // 计算偏移
    mapOffsetX = (canvas.width - width * resolution * mapScale) / 2;
    mapOffsetY = (canvas.height - height * resolution * mapScale) / 2;
    
    // 绘制栅格地图
    const imageData = ctx.createImageData(width, height);
    const data = imageData.data;
    
    for (let i = 0; i < mapData.data.length; i++) {
        const value = mapData.data[i];
        let r, g, b, a;
        
        if (value === -1) {
            // 未知区域 - 深灰色
            r = 128; g = 128; b = 128; a = 255;
        } else if (value === 0) {
            // 自由空间 - 白色
            r = 255; g = 255; b = 255; a = 255;
        } else if (value === 100) {
            // 障碍物 - 黑色
            r = 0; g = 0; b = 0; a = 255;
        } else {
            // 中间值 - 灰度渐变
            const gray = Math.floor(255 * (1 - value / 100));
            r = gray; g = gray; b = gray; a = 255;
        }
        
        const idx = i * 4;
        data[idx] = r;
        data[idx + 1] = g;
        data[idx + 2] = b;
        data[idx + 3] = a;
    }
    
    // 创建临时canvas用于缩放
    const tempCanvas = document.createElement('canvas');
    tempCanvas.width = width;
    tempCanvas.height = height;
    const tempCtx = tempCanvas.getContext('2d');
    tempCtx.putImageData(imageData, 0, 0);
    
    // 绘制到主canvas
    ctx.drawImage(
        tempCanvas,
        mapOffsetX,
        mapOffsetY,
        width * resolution * mapScale,
        height * resolution * mapScale
    );
}

// ============================================
// 网格线绘制
// ============================================
function drawGrid() {
    if (!mapData) return;
    
    const width = mapData.info.width;
    const height = mapData.info.height;
    const resolution = mapData.info.resolution;
    
    ctx.strokeStyle = GRID_COLOR;
    ctx.lineWidth = 1;
    
    // 竖线
    for (let x = 0; x <= width; x += GRID_SIZE / resolution) {
        const screenX = mapOffsetX + x * resolution * mapScale;
        ctx.beginPath();
        ctx.moveTo(screenX, mapOffsetY);
        ctx.lineTo(screenX, mapOffsetY + height * resolution * mapScale);
        ctx.stroke();
    }
    
    // 横线
    for (let y = 0; y <= height; y += GRID_SIZE / resolution) {
        const screenY = mapOffsetY + y * resolution * mapScale;
        ctx.beginPath();
        ctx.moveTo(mapOffsetX, screenY);
        ctx.lineTo(mapOffsetX + width * resolution * mapScale, screenY);
        ctx.stroke();
    }
}

// ============================================
// 机器人绘制
// ============================================
function drawRobot() {
    if (!mapData) return;
    
    const resolution = mapData.info.resolution;
    const screenX = mapOffsetX + robotPose.x / resolution * mapScale;
    const screenY = mapOffsetY + (mapData.info.height * resolution - robotPose.y) / resolution * mapScale;
    
    // 绘制机器人轮廓 (矩形)
    ctx.save();
    ctx.translate(screenX, screenY);
    ctx.rotate(robotPose.theta);
    
    // 机器人主体
    ctx.fillStyle = 'rgba(0, 255, 204, 0.3)';
    ctx.strokeStyle = ROBOT_COLOR;
    ctx.lineWidth = 2;
    const robotScreenSize = ROBOT_SIZE / resolution * mapScale;
    ctx.fillRect(-robotScreenSize / 2, -robotScreenSize / 2, robotScreenSize, robotScreenSize);
    ctx.strokeRect(-robotScreenSize / 2, -robotScreenSize / 2, robotScreenSize, robotScreenSize);
    
    // 方向箭头
    ctx.fillStyle = ROBOT_COLOR;
    ctx.beginPath();
    ctx.moveTo(robotScreenSize / 2, 0);
    ctx.lineTo(robotScreenSize / 2 + 10, -5);
    ctx.lineTo(robotScreenSize / 2 + 10, 5);
    ctx.closePath();
    ctx.fill();
    
    ctx.restore();
    
    // 显示坐标
    updatePoseDisplay();
}

// ============================================
// 激光扫描绘制
// ============================================
function drawLaserScan() {
    if (!scanData || !scanData.ranges) return;
    
    const resolution = mapData.info.resolution;
    const robotScreenX = mapOffsetX + robotPose.x / resolution * mapScale;
    const robotScreenY = mapOffsetY + (mapData.info.height * resolution - robotPose.y) / resolution * mapScale;
    
    ctx.fillStyle = LASER_COLOR;
    
    for (let i = 0; i < scanData.ranges.length; i++) {
        const range = scanData.ranges[i];
        if (range < scanData.range_min || range > scanData.range_max) continue;
        
        const angle = scanData.angle_min + i * scanData.angle_increment + robotPose.theta;
        const x = robotPose.x + range * Math.cos(angle);
        const y = robotPose.y + range * Math.sin(angle);
        
        const screenX = mapOffsetX + x / resolution * mapScale;
        const screenY = mapOffsetY + (mapData.info.height * resolution - y) / resolution * mapScale;
        
        // 根据距离着色
        const intensity = Math.max(0, 1 - range / scanData.range_max);
        ctx.fillStyle = `rgba(255, ${Math.floor(100 * intensity)}, ${Math.floor(100 * intensity)}, 0.6)`;
        
        ctx.beginPath();
        ctx.arc(screenX, screenY, 2, 0, Math.PI * 2);
        ctx.fill();
    }
}

// ============================================
// ROS连接和订阅
// ============================================
function initROS() {
    ros = new ROSLIB.Ros({
        url: 'ws://' + window.location.hostname + ':9090'
    });
    
    ros.on('connection', function() {
        console.log('Connected to ROS.');
        updateStatus('在线', '#28a745');
        document.getElementById('loading').style.display = 'none';
        
        // 订阅地图
        subscribeToMap();
        
        // 订阅里程计
        subscribeToOdom();
        
        // 订阅激光扫描
        subscribeToScan();
        
        // 更新地图列表
        updateMapList();
    });
    
    ros.on('error', function(error) {
        console.log('Error connecting to ROS:', error);
        updateStatus('连接错误', '#dc3545');
    });
    
    ros.on('close', function() {
        console.log('Connection to ROS closed.');
        updateStatus('离线', '#dc3545');
    });
}

function subscribeToMap() {
    const mapTopic = new ROSLIB.Topic({
        ros: ros,
        name: '/map',
        messageType: 'nav_msgs/OccupancyGrid'
    });
    
    mapTopic.subscribe(function(message) {
        mapData = message;
        console.log('Map received:', mapData.info.width, 'x', mapData.info.height);
    });
}

function subscribeToOdom() {
    const odomTopic = new ROSLIB.Topic({
        ros: ros,
        name: '/odom',
        messageType: 'nav_msgs/Odometry'
    });
    
    odomTopic.subscribe(function(message) {
        robotPose.x = message.pose.pose.position.x;
        robotPose.y = message.pose.pose.position.y;
        
        // 四元数转欧拉角
        const q = message.pose.pose.orientation;
        robotPose.theta = Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
    });
}

function subscribeToScan() {
    const scanTopic = new ROSLIB.Topic({
        ros: ros,
        name: '/scan',
        messageType: 'sensor_msgs/LaserScan'
    });
    
    scanTopic.subscribe(function(message) {
        scanData = message;
    });
}

// ============================================
// 事件监听
// ============================================
function initEventListeners() {
    // Canvas点击事件
    canvas.addEventListener('click', onCanvasClick);
    canvas.addEventListener('wheel', onCanvasWheel, { passive: false });
    canvas.addEventListener('mousemove', onCanvasMouseMove);
    
    // 按钮事件
    document.getElementById('btn-estop').addEventListener('click', triggerEstop);
    document.getElementById('btn-resume').addEventListener('click', resumeEstop);
    document.getElementById('btn-stop').addEventListener('click', stopRobot);
    document.getElementById('btn-reset-view').addEventListener('click', resetView);
    document.getElementById('btn-cancel-nav').addEventListener('click', cancelNavigation);
    document.getElementById('btn-start-mapping').addEventListener('click', startMapping);
    document.getElementById('btn-save-map').addEventListener('click', saveMap);
    document.getElementById('btn-mode-pose').addEventListener('click', setToolPose);
    document.getElementById('btn-mode-goal').addEventListener('click', setToolGoal);
    document.getElementById('map-select').addEventListener('change', loadMap);
}

function onCanvasClick(event) {
    if (!mapData) return;
    
    const rect = canvas.getBoundingClientRect();
    const clickX = event.clientX - rect.left;
    const clickY = event.clientY - rect.top;
    
    // 转换为世界坐标
    const resolution = mapData.info.resolution;
    const worldX = (clickX - mapOffsetX) / mapScale * resolution;
    const worldY = mapData.info.height * resolution - (clickY - mapOffsetY) / mapScale * resolution;
    
    if (currentTool === 'pose') {
        publishInitialPose(worldX, worldY);
    } else if (currentTool === 'goal') {
        publishGoal(worldX, worldY);
    }
}

function onCanvasWheel(event) {
    event.preventDefault();
    const zoomFactor = event.deltaY > 0 ? 0.9 : 1.1;
    mapScale *= zoomFactor;
    mapScale = Math.max(0.1, Math.min(mapScale, 10));
}

function onCanvasMouseMove(event) {
    if (!mapData) return;
    
    const rect = canvas.getBoundingClientRect();
    const clickX = event.clientX - rect.left;
    const clickY = event.clientY - rect.top;
    
    const resolution = mapData.info.resolution;
    const worldX = (clickX - mapOffsetX) / mapScale * resolution;
    const worldY = mapData.info.height * resolution - (clickY - mapOffsetY) / mapScale * resolution;
    
    // 更新鼠标位置显示
    const modeText = document.getElementById('mode-text');
    if (currentTool === 'pose') {
        modeText.textContent = `模式: 设置位姿 (${worldX.toFixed(2)}, ${worldY.toFixed(2)})`;
    } else if (currentTool === 'goal') {
        modeText.textContent = `模式: 设置目标 (${worldX.toFixed(2)}, ${worldY.toFixed(2)})`;
    } else {
        modeText.textContent = `模式: 浏览 (${worldX.toFixed(2)}, ${worldY.toFixed(2)})`;
    }
}

// ============================================
// 工具函数
// ============================================
function setToolPose() {
    currentTool = currentTool === 'pose' ? 'none' : 'pose';
    document.getElementById('btn-mode-pose').style.background = currentTool === 'pose' ? '#007bff' : '#f8f9fa';
    document.getElementById('btn-mode-pose').style.color = currentTool === 'pose' ? 'white' : '#2c3e50';
}

function setToolGoal() {
    currentTool = currentTool === 'goal' ? 'none' : 'goal';
    document.getElementById('btn-mode-goal').style.background = currentTool === 'goal' ? '#007bff' : '#f8f9fa';
    document.getElementById('btn-mode-goal').style.color = currentTool === 'goal' ? 'white' : '#2c3e50';
}

function publishInitialPose(x, y) {
    const initialPoseTopic = new ROSLIB.Topic({
        ros: ros,
        name: '/initialpose',
        messageType: 'geometry_msgs/PoseWithCovarianceStamped'
    });
    
    const pose = new ROSLIB.Message({
        header: {
            frame_id: 'map',
            stamp: { secs: Math.floor(Date.now() / 1000), nsecs: 0 }
        },
        pose: {
            pose: {
                position: { x: x, y: y, z: 0 },
                orientation: { x: 0, y: 0, z: 0, w: 1 }
            },
            covariance: [0.25, 0, 0, 0, 0, 0, 0, 0.25, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.06]
        }
    });
    
    initialPoseTopic.publish(pose);
    showStatus('初始位姿已发送', 'success');
    currentTool = 'none';
}

function publishGoal(x, y) {
    const goalTopic = new ROSLIB.Topic({
        ros: ros,
        name: '/move_base_simple/goal',
        messageType: 'geometry_msgs/PoseStamped'
    });
    
    const goal = new ROSLIB.Message({
        header: {
            frame_id: 'map',
            stamp: { secs: Math.floor(Date.now() / 1000), nsecs: 0 }
        },
        pose: {
            position: { x: x, y: y, z: 0 },
            orientation: { x: 0, y: 0, z: 0, w: 1 }
        }
    });
    
    goalTopic.publish(goal);
    showStatus('导航目标已发送', 'success');
    currentTool = 'none';
}

function stopRobot() {
    const cmdVelTopic = new ROSLIB.Topic({
        ros: ros,
        name: '/cmd_vel',
        messageType: 'geometry_msgs/Twist'
    });
    
    const twist = new ROSLIB.Message({
        linear: { x: 0, y: 0, z: 0 },
        angular: { x: 0, y: 0, z: 0 }
    });
    
    cmdVelTopic.publish(twist);
    showStatus('机器人已停止', 'info');
}

function resetView() {
    mapScale = 1.0;
    mapOffsetX = 0;
    mapOffsetY = 0;
}

function cancelNavigation() {
    const cancelTopic = new ROSLIB.Topic({
        ros: ros,
        name: '/move_base/cancel',
        messageType: 'actionlib_msgs/GoalID'
    });
    
    cancelTopic.publish(new ROSLIB.Message({}));
    showStatus('导航已取消', 'info');
}

function triggerEstop() {
    isEstopActive = true;
    updateEstopUI();
    showStatus('急停已激活', 'error');
}

function resumeEstop() {
    if (confirm('确认恢复使能？')) {
        isEstopActive = false;
        updateEstopUI();
        showStatus('已恢复使能', 'success');
    }
}

function updateEstopUI() {
    const estopMsg = document.getElementById('estop-active-msg');
    const btnEstop = document.getElementById('btn-estop');
    const btnResume = document.getElementById('btn-resume');
    
    if (isEstopActive) {
        estopMsg.style.display = 'block';
        btnEstop.style.display = 'none';
        btnResume.style.display = 'block';
        document.body.style.borderTop = '4px solid red';
    } else {
        estopMsg.style.display = 'none';
        btnEstop.style.display = 'block';
        btnResume.style.display = 'none';
        document.body.style.borderTop = 'none';
    }
}

function updatePoseDisplay() {
    document.getElementById('val-x').textContent = robotPose.x.toFixed(2);
    document.getElementById('val-y').textContent = robotPose.y.toFixed(2);
    document.getElementById('val-yaw').textContent = (robotPose.theta * 180 / Math.PI).toFixed(1);
}

function updateStatus(text, color) {
    const statusEl = document.getElementById('val-status');
    statusEl.textContent = text;
    statusEl.style.color = color;
}

function showStatus(msg, type) {
    let toast = document.getElementById('toast-msg');
    if (!toast) {
        toast = document.createElement('div');
        toast.id = 'toast-msg';
        toast.style.position = 'fixed';
        toast.style.top = '70px';
        toast.style.right = '20px';
        toast.style.padding = '10px 20px';
        toast.style.borderRadius = '8px';
        toast.style.color = '#fff';
        toast.style.zIndex = '9999';
        toast.style.fontWeight = 'bold';
        toast.style.boxShadow = '0 4px 6px rgba(0,0,0,0.2)';
        document.body.appendChild(toast);
    }
    toast.textContent = msg;
    toast.style.backgroundColor = type === 'error' ? '#dc3545' : type === 'success' ? '#28a745' : '#007bff';
    toast.style.display = 'block';
    
    if (toast.timeoutId) clearTimeout(toast.timeoutId);
    toast.timeoutId = setTimeout(() => { toast.style.display = 'none'; }, 3000);
}

// ============================================
// 地图管理
// ============================================
function updateMapList() {
    try {
        const listSrv = new ROSLIB.Service({
            ros: ros,
            name: '/map_manager/list_maps',
            serviceType: 'openclaw_ucar/ListMaps'
        });
        
        listSrv.callService(new ROSLIB.ServiceRequest({}), function(res) {
            if (res.success) {
                const select = document.getElementById('map-select');
                select.innerHTML = '<option value="">-- 请选择 --</option>';
                res.maps.forEach(m => {
                    const opt = document.createElement('option');
                    opt.value = m;
                    opt.innerText = m;
                    select.appendChild(opt);
                });
            }
        });
    } catch(e) {
        console.error('Map list update failed:', e);
    }
}

function loadMap() {
    const mapName = document.getElementById('map-select').value;
    if (!mapName) return;
    
    try {
        const loadSrv = new ROSLIB.Service({
            ros: ros,
            name: '/map_manager/load_map',
            serviceType: 'openclaw_ucar/LoadMap'
        });
        
        loadSrv.callService(new ROSLIB.ServiceRequest({ map_name: mapName }), function(res) {
            showStatus(res.message, res.success ? 'success' : 'error');
        });
    } catch(e) {
        console.error('Load map failed:', e);
    }
}

function startMapping() {
    try {
        const startSrv = new ROSLIB.Service({
            ros: ros,
            name: '/map_manager/start_mapping',
            serviceType: 'std_srvs/Trigger'
        });
        
        startSrv.callService(new ROSLIB.ServiceRequest({}), function(res) {
            showStatus(res.message, res.success ? 'success' : 'error');
            if (res.success) {
                document.getElementById('btn-start-mapping').style.background = '#28a745';
                document.getElementById('btn-start-mapping').style.color = 'white';
            }
        });
    } catch(e) {
        console.error('Start mapping failed:', e);
    }
}

function saveMap() {
    const mapName = prompt('请输入地图名称：', 'map_' + new Date().getHours() + new Date().getMinutes());
    if (!mapName) return;
    
    try {
        const saveSrv = new ROSLIB.Service({
            ros: ros,
            name: '/map_manager/save_map',
            serviceType: 'openclaw_ucar/SaveMap'
        });
        
        saveSrv.callService(new ROSLIB.ServiceRequest({ map_name: mapName }), function(res) {
            showStatus(res.message, res.success ? 'success' : 'error');
            if (res.success) {
                updateMapList();
            }
        });
    } catch(e) {
        console.error('Save map failed:', e);
    }
}

// ============================================
// 摇杆控制
// ============================================
function initJoystick() {
    const joystickZone = document.getElementById('joystick');
    if (!joystickZone || typeof nipplejs === 'undefined') return;
    
    const manager = nipplejs.create({
        zone: joystickZone,
        mode: 'static',
        position: { left: '50%', top: '50%' },
        color: '#00ffcc'
    });
    
    let moveVel = { x: 0, y: 0, r: 0 };
    let activeJoysticks = 0;
    
    manager.on('move', (evt, data) => {
        const dist = Math.min(data.distance / 75, 1.0);
        const maxLinear = 0.5;
        moveVel.x = Math.cos(data.angle.radian) * dist * maxLinear;
        moveVel.y = Math.sin(data.angle.radian) * dist * maxLinear;
    });
    
    manager.on('start', () => activeJoysticks++);
    manager.on('end', () => {
        activeJoysticks--;
        if (activeJoysticks <= 0) {
            moveVel.x = 0;
            moveVel.y = 0;
        }
    });
    
    // 定时发送速度命令
    setInterval(() => {
        if (activeJoysticks > 0 && !isEstopActive) {
            const cmdVelTopic = new ROSLIB.Topic({
                ros: ros,
                name: '/cmd_vel',
                messageType: 'geometry_msgs/Twist'
            });
            
            cmdVelTopic.publish(new ROSLIB.Message({
                linear: { x: moveVel.x, y: moveVel.y, z: 0 },
                angular: { x: 0, y: 0, z: moveVel.r }
            }));
        }
    }, 50);
}

// ============================================
// 硬件控制函数
// ============================================
function consolePushrod(action) {
    showStatus('推杆 ' + (action === 'open' ? '打开' : '关闭'), 'info');
}

function consoleGripper(mm) {
    showStatus('夹爪设置为 ' + mm + 'mm', 'info');
}

// ============================================
// 浮动面板管理
// ============================================
function toggleFloatingPanel(panelId) {
    const panel = document.getElementById(panelId);
    const backdrop = document.getElementById('fp-backdrop');
    
    if (panel.classList.contains('open')) {
        panel.classList.remove('open');
        backdrop.classList.remove('open');
    } else {
        // 关闭其他面板
        document.querySelectorAll('.fp-panel.open').forEach(p => {
            p.classList.remove('open');
        });
        
        panel.classList.add('open');
        backdrop.classList.add('open');
    }
}

function closeAllFloatingPanels() {
    document.querySelectorAll('.fp-panel').forEach(p => {
        p.classList.remove('open');
    });
    document.getElementById('fp-backdrop').classList.remove('open');
}

function closeUnlockedPanels() {
    closeAllFloatingPanels();
}
