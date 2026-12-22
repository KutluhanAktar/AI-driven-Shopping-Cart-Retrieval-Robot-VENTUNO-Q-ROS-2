// --- STATE VARIABLES ---
    let ros = null;
    let cmdVelPublisher = null;
    let liftPublisher = null;
    let actuatorPublisher = null;
	
    let driveMode = 'manual';

    // Lifting Mechanism State
    let forkliftState = { height: 0.0, up: 0.2, down: -0.2 };
    let forkliftPreset = { grd: 0.0, emp_st: 15.0, load_st: 20.0, max: 25.0 };
	
	// Actuator State
    let linearStroke = 0;

    // Simulated/Real SLAM Pose Data
    let robotPose = { x: 0, y: 0, theta: 0 };

    // Live SLAM OccupancyGrid Cache
    let slamMapData = null; 
    const PIXELS_PER_METER = 40;

    // Map Canvas Pan & Zoom State
    let mapScale = 1.0;
    let mapPan = { x: 0, y: 0 };
    let isDraggingMap = false;
    let dragStart = { x: 0, y: 0 };

    // Initialize Page & Canvas
    window.onload = function() {
      initCanvas();
      setupKeyListeners();
      obtain_EI_result_link(9095, false);
      obtain_ROS_server(9090);
      connectROS();
      startRenderLoop();
    };

    // Logging Utility
    function logMsg(tag, msg, colorStyle = "color: var(--text-slate-300);") {
      const term = document.getElementById('terminal-log');
      const time = new Date().toLocaleTimeString([], { hour12: false, hour: '2-digit', minute: '2-digit', second: '2-digit' });
      const div = document.createElement('div');
      div.innerHTML = `<span style="color: var(--text-slate-500);">[${time}]</span> <span style="${colorStyle}">${tag}</span> ${msg}`;
      term.appendChild(div);
      term.scrollTop = term.scrollHeight;
    }

    function clearLog() {
      document.getElementById('terminal-log').innerHTML = '';
    }

    function obtain_EI_result_link(port, _debug){
	  if(_debug){
		 $('#vision-container > img').attr("src", `http://192.168.1.21:${port}/stream?topic=/edgeimpulse_detector/debug_image_reliable&width=640&height=480`);
	  }else{
		$('#vision-container > img').attr("src", `http://${window.location.hostname}:${port}/stream?topic=/edgeimpulse_detector/debug_image_reliable&width=640&height=480`);
	  }
    }

    function obtain_ROS_server(port){
      $('#ws-url').attr("value", `ws://${window.location.hostname}:${port}`);
    }

    // --- ROS 2 CONNECTION HANDLER ---
    function connectROS() {
      const url = document.getElementById('ws-url').value;
      const statusDot = document.getElementById('ros-status-dot');
      const connBtn = document.getElementById('btn-connect');

      if (ros && ros.isConnected) {
        ros.close();
        return;
      }

      try {
        ros = new ROSLIB.Ros({ url: url });

        ros.on('connection', function() {
          statusDot.className = "status-dot";
          statusDot.style.background = "var(--emerald-500)";
          statusDot.style.boxShadow = "0 0 8px var(--emerald-500)";
          connBtn.textContent = "Disconnect";
          connBtn.style.background = "var(--alert-red-dark)";
          connBtn.style.color = "#ffffff";
          logMsg("[ROS2]", "Connected to rosbridge websocket", "color: var(--emerald-400); font-weight: bold;");
          setupROSTopics();
        });

        ros.on('error', function(error) {
          statusDot.className = "status-dot";
          statusDot.style.background = "var(--alert-red)";
          logMsg("[ERR]", "ROS Connection error", "color: var(--alert-red);");
        });

        ros.on('close', function() {
          statusDot.className = "status-dot pulse";
          statusDot.style.background = "#eab308";
          statusDot.style.boxShadow = "none";
          connBtn.textContent = "Connect";
          connBtn.style.background = "var(--bg-slate-800)";
          connBtn.style.color = "var(--text-slate-200)";
          logMsg("[ROS2]", "Disconnected from rosbridge websocket", "color: var(--amber-400);");
        });
      } catch (err) {
        logMsg("[SYS]", "Operating in web preview mode", "color: var(--text-slate-500);");
      }
    }

    function toggleROSConnection() {
      connectROS();
    }

    // --- ROS 2 TOPIC PUBLISHERS & SUBSCRIBERS ---
    function initRosPublishers() {
      if (!ros) return;
      
      cmdVelPublisher = new ROSLIB.Topic({
        ros: ros,
        name: '/cmd_vel',
        messageType: 'geometry_msgs/msg/Twist'
      });

      liftPublisher = new ROSLIB.Topic({
        ros: ros,
        name: '/lift/cmd',
        messageType: 'std_msgs/msg/Float32'
      });

      actuatorPublisher = new ROSLIB.Topic({
        ros: ros,
        name: '/actuator/cmd',
        messageType: 'std_msgs/msg/Float32'
      });
    }
	
    function setupROSTopics() {
      if (!ros) return;

      // 1. Subscriber: /map (Live SLAM OccupancyGrid)
      const mapTopic = new ROSLIB.Topic({
        ros: ros,
        name: '/map',
        messageType: 'nav_msgs/msg/OccupancyGrid',
        throttle_rate: 200 
      });

      mapTopic.subscribe(function(message) {
        processOccupancyGrid(message);
      });

      // 2. Subscriber: /odom (Robot Odometry Pose)
      const odomTopic = new ROSLIB.Topic({
        ros: ros,
        name: '/odom',
        messageType: 'nav_msgs/msg/Odometry',
        throttle_rate: 50
      });

      odomTopic.subscribe(function(message) {
        robotPose.x = message.pose.pose.position.x;
        robotPose.y = message.pose.pose.position.y;
        
        const q = message.pose.pose.orientation;
        const siny_cosp = 2 * (q.w * q.z + q.x * q.y);
        const cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z);
        const odomTheta = Math.atan2(siny_cosp, cosy_cosp);

        if (!(q.w === 1 && q.z === 0 && q.x === 0 && q.y === 0)) {
          robotPose.theta = odomTheta;
        }

        updatePoseUI();
      });
      
      // 3. Initialize Publishers
      initRosPublishers();

      logMsg("[ROS2]", "Subscribed to /map and /odom", "color: var(--cyber-400);");
      logMsg("[ROS2]", "Initialized publishers for /cmd_vel, /lift/cmd, /actuator/cmd", "color: var(--cyber-400);");
    }

    function processOccupancyGrid(msg) {
      const width = msg.info.width;
      const height = msg.info.height;
      const resolution = msg.info.resolution;
      const originX = msg.info.origin.position.x;
      const originY = msg.info.origin.position.y;
      const data = msg.data;

      if (!width || !height || !data) return;

      let offCanvas = slamMapData ? slamMapData.offscreenCanvas : document.createElement('canvas');
      if (offCanvas.width !== width || offCanvas.height !== height) {
        offCanvas.width = width;
        offCanvas.height = height;
      }

      const offCtx = offCanvas.getContext('2d');
      const imgData = offCtx.createImageData(width, height);
      const pixels = imgData.data;

      for (let row = 0; row < height; row++) {
        const canvasRow = height - 1 - row;
        for (let col = 0; col < width; col++) {
          const rosIdx = row * width + col;
          const pixelIdx = (canvasRow * width + col) * 4;
          const val = data[rosIdx];

          if (val === -1) {
            pixels[pixelIdx]     = 15;
            pixels[pixelIdx + 1] = 23;
            pixels[pixelIdx + 2] = 42;
            pixels[pixelIdx + 3] = 0; 
          } else if (val === 0) {
            pixels[pixelIdx]     = 30;
            pixels[pixelIdx + 1] = 41;
            pixels[pixelIdx + 2] = 59;
            pixels[pixelIdx + 3] = 180;
          } else {
            const intensity = Math.min(255, Math.floor((val / 100) * 255));
            pixels[pixelIdx]     = 56;  
            pixels[pixelIdx + 1] = 189; 
            pixels[pixelIdx + 2] = 248; 
            pixels[pixelIdx + 3] = Math.max(160, intensity);
          }
        }
      }

      offCtx.putImageData(imgData, 0, 0);

      slamMapData = { width, height, resolution, originX, originY, offscreenCanvas: offCanvas };
    }

    // --- LINEAR DRIVE CONTROLS ---
    function getLinearSpeed() {
      return parseFloat(document.getElementById('slider-linear').value);
    }

    function updateSpeedLabels() {
      document.getElementById('linear-val').textContent = getLinearSpeed().toFixed(2) + " m/s";
    }

    function transfer_robot_movement(mapX, mapY, heading) {
      if (heading !== undefined) {
        robotPose.theta = heading;
      }

      if (ros && ros.isConnected) {
        if (!cmdVelPublisher) initRosPublishers();

        const twist = new ROSLIB.Message({
          linear: { x: mapX, y: mapY, z: heading },
          angular: { x: 0.0, y: 0.0, z: 0.0 }
        });

        cmdVelPublisher.publish(twist);
        logMsg("[ROBOT MOVE ROS]", `Published /cmd_vel -> Map X: ${mapX.toFixed(2)} | Map Y: ${mapY.toFixed(2)}`, "color: var(--cyber-400);");
      } else {
        simulateMovement(mapX, mapY);
        logMsg("[ROBOT MOVE SIM]", `Map X: ${mapX.toFixed(2)} m/s | Map Y: ${mapY.toFixed(2)} m/s`, "color: var(--amber-400);");
      }	
    }

    // --- LIFT MECHANISM CONTROLS ---
    function adjustForkliftHeight(direction) {
      if (direction == "up" && forkliftState.height >= forkliftPreset.max - .1) { forkliftState.height = forkliftPreset.max; return; }
      if (direction == "down" && forkliftState.height <= forkliftPreset.grd + .1) { forkliftState.height = forkliftPreset.grd; return; }
      forkliftState.height += forkliftState[direction];
      transfer_lifting_controls(direction);
    }

    function setForkliftHeightPreset(preset) {
      forkliftState.height = forkliftPreset[preset];
      transfer_lifting_controls(preset);
    }

    function transfer_lifting_controls(command) {
      const current_height = forkliftState.height;
      document.getElementById('forklift-height-val').textContent = current_height.toFixed(2) + " cm";

      if (ros && ros.isConnected) {
        if (!liftPublisher) initRosPublishers();
        const msg = new ROSLIB.Message({ data: parseFloat(current_height.toFixed(2)) });
        liftPublisher.publish(msg);
        logMsg("[CART LIFT ROS]", `Published /lift/cmd -> Height: ${current_height.toFixed(2)} cm`, "color: var(--cyber-400);");
      }
    }

    // --- LINEAR ACTUATOR CONTROLS ---
    function setActuatorStroke(val, set=true) {
      linearStroke = Math.max(0, Math.min(100, parseInt(val)));
      document.getElementById('slider-actuator').value = linearStroke;
      document.getElementById('actuator-stroke-val').textContent = `${linearStroke}% ${linearStroke === 0 ? '(Retracted)' : (linearStroke === 100 ? '(Fully Extended)' : '')}`;
      if(set) transfer_actuator_stroke("move");
    }

    function adjustActuatorStroke(delta) {
      setActuatorStroke(linearStroke + delta);
    }

    function triggerEjectCartSequence() {
      setActuatorStroke(100, false);
      transfer_actuator_stroke("eject");
    }

    function triggerActuatorHome() {
      setActuatorStroke(0, false);
      transfer_actuator_stroke("home");
    }

    function transfer_actuator_stroke(command) {
      if (ros && ros.isConnected) {
        if (!actuatorPublisher) initRosPublishers();
		// Pass the stroke value to the associated ROS 2 topic.
        const msg = new ROSLIB.Message({ data: parseFloat(linearStroke) });
        actuatorPublisher.publish(msg);
        logMsg("[ACTUATOR ROS]", `Published /actuator/cmd -> Stroke: ${linearStroke}% [${command}]`, "color: var(--emerald-400);");
      }
    }

    function triggerEmergencyStop() {
      transfer_robot_movement(0, 0);
      logMsg("[E-STOP]", "Emergency stop triggered!", "color: var(--alert-red); font-weight: bold;");
	  // Close the page and terminate the ROS websocket connection.
	  setTimeout(() => {
		window.location.href = "https://docs.arduino.cc/tutorials/ventuno-q/getting-started-ros2/";
      }, 100);
    }

    // Keyboard Teleop Bindings
    function setupKeyListeners() {
      const activeKeys = {};

      window.addEventListener('keydown', (e) => {
        if (e.repeat || driveMode !== 'manual') return;
        const key = e.key.toLowerCase();

        if (['w', 'a', 's', 'd', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright', ' '].includes(key)) {
          e.preventDefault();
        }

        activeKeys[key] = true;
        handleKeyTeleop(activeKeys);
      });

      window.addEventListener('keyup', (e) => {
        const key = e.key.toLowerCase();
        delete activeKeys[key];
        handleKeyTeleop(activeKeys);
      });
    }

    function handleKeyTeleop(keys) {
      let mapX = 0; 
      let mapY = 0; 

      document.getElementById('key-w').classList.toggle('active-key', !!(keys['w'] || keys['arrowup']));
      document.getElementById('key-s').classList.toggle('active-key', !!(keys['s'] || keys['arrowdown']));
      document.getElementById('key-a').classList.toggle('active-key', !!(keys['a'] || keys['arrowleft']));
      document.getElementById('key-d').classList.toggle('active-key', !!(keys['d'] || keys['arrowright']));
      document.getElementById('key-space').classList.toggle('active-key', !!keys[' ']);

      if (keys[' ']) {
        transfer_robot_movement(0, 0, undefined);
        return;
      }

      if (keys['w'] || keys['arrowup']) mapY += getLinearSpeed();    
      if (keys['s'] || keys['arrowdown']) mapY -= getLinearSpeed();  
      if (keys['a'] || keys['arrowleft']) mapX -= getLinearSpeed();  
      if (keys['d'] || keys['arrowright']) mapX += getLinearSpeed(); 

      let heading = undefined;
      if (mapX !== 0 || mapY !== 0) {
        heading = Math.atan2(mapY, mapX);
      }

      transfer_robot_movement(mapX, mapY, heading);
    }

    function setDriveMode(mode) {
      driveMode = mode;
      const manualBtn = document.getElementById('mode-manual-btn');
      const autoBtn = document.getElementById('mode-auto-btn');

      if (mode === 'manual' && !$("#mode-manual-btn").hasClass("active")) {
        manualBtn.className = "mode-btn active";
        autoBtn.className = "mode-btn";
        logMsg("[MODE]", `Drive Mode set to: ${mode.toUpperCase()}`, "color: var(--cyber-400);");
      } else if ((mode === 'auto' && !$("#mode-auto-btn").hasClass("active"))) {
        autoBtn.className = "mode-btn active";
        manualBtn.className = "mode-btn";
        logMsg("[MODE]", `Drive Mode set to: ${mode.toUpperCase()}`, "color: var(--cyber-400);");
        alert("🤖 Coming soon! Working on the object detection model and odometry improvements!");
      }
    }

    // --- SLAM MAP CANVAS RENDERER & INTERACTION ---
    const canvas = document.getElementById('slam-canvas');
    const ctx = canvas.getContext('2d');

    function initCanvas() {
      const container = document.getElementById('map-container');

      function resize() {
        canvas.width = container.clientWidth;
        canvas.height = container.clientHeight;
        renderMap();
      }

      window.addEventListener('resize', resize);
      resize();

      container.addEventListener('mousedown', (e) => {
        isDraggingMap = true;
        dragStart = { x: e.clientX - mapPan.x, y: e.clientY - mapPan.y };
      });

      window.addEventListener('mousemove', (e) => {
        if (!isDraggingMap) return;
        mapPan.x = e.clientX - dragStart.x;
        mapPan.y = e.clientY - dragStart.y;
        renderMap();
      });

      window.addEventListener('mouseup', () => isDraggingMap = false);

      container.addEventListener('wheel', (e) => {
        e.preventDefault();
        const zoomFactor = e.deltaY < 0 ? 1.15 : 0.85;
        mapScale = Math.min(Math.max(0.2, mapScale * zoomFactor), 10.0);
        renderMap();
      });
    }

    function resetMapTransform() {
      mapScale = 1.0;
      mapPan = { x: 0, y: 0 };
      renderMap();
    }

    function renderMap() {
      if (!canvas) return;
      const w = canvas.width;
      const h = canvas.height;

      ctx.clearRect(0, 0, w, h);
      ctx.save();

      ctx.translate(w / 2 + mapPan.x, h / 2 + mapPan.y);
      ctx.scale(mapScale, mapScale);

      const gridSize = PIXELS_PER_METER;
      const mapExtent = 1200;

      ctx.strokeStyle = "rgba(51, 65, 85, 0.35)";
      ctx.lineWidth = 1 / mapScale;

      for (let x = -mapExtent; x <= mapExtent; x += gridSize) {
        ctx.beginPath(); ctx.moveTo(x, -mapExtent); ctx.lineTo(x, mapExtent); ctx.stroke();
      }
      for (let y = -mapExtent; y <= mapExtent; y += gridSize) {
        ctx.beginPath(); ctx.moveTo(-mapExtent, y); ctx.lineTo(mapExtent, y); ctx.stroke();
      }

      if (slamMapData && slamMapData.offscreenCanvas) {
        ctx.imageSmoothingEnabled = false;
        const mapWidthPx  = slamMapData.width  * slamMapData.resolution * PIXELS_PER_METER;
        const mapHeightPx = slamMapData.height * slamMapData.resolution * PIXELS_PER_METER;
        const drawX = slamMapData.originX * PIXELS_PER_METER;
        const drawY = -(slamMapData.originY * PIXELS_PER_METER) - mapHeightPx;
        ctx.drawImage(slamMapData.offscreenCanvas, drawX, drawY, mapWidthPx, mapHeightPx);
      } else {
        ctx.fillStyle = "rgba(30, 41, 59, 0.8)";
        ctx.fillRect(-160, -180, 20, 200);
        ctx.fillRect(100, -100, 150, 20);
        ctx.fillRect(-220, 120, 300, 20);

        drawCartIcon(-80, -60, "Cart #01");
        drawCartIcon(140, 80, "Cart #04");
      }

      ctx.strokeStyle = "rgba(148, 163, 184, 0.5)";
      ctx.lineWidth = 1.5 / mapScale;
      ctx.beginPath();
      ctx.moveTo(-8, 0); ctx.lineTo(8, 0);
      ctx.moveTo(0, -8); ctx.lineTo(0, 8);
      ctx.stroke();

      const rx = robotPose.x * PIXELS_PER_METER;
      const ry = -robotPose.y * PIXELS_PER_METER;

      ctx.save();
      ctx.translate(rx, ry);
      ctx.rotate(-robotPose.theta);

      ctx.beginPath();
      ctx.arc(0, 0, 14, 0, Math.PI * 2);
      ctx.fillStyle = "rgba(6, 182, 212, 0.25)";
      ctx.fill();
      ctx.strokeStyle = "#22d3ee";
      ctx.lineWidth = 2.5;
      ctx.stroke();

      ctx.beginPath();
      ctx.moveTo(0, 0); ctx.lineTo(20, 0);
      ctx.strokeStyle = "#22d3ee";
      ctx.lineWidth = 3;
      ctx.stroke();

      ctx.restore();
      ctx.restore();
    }

    function drawCartIcon(x, y, label) {
      ctx.fillStyle = "#f59e0b";
      ctx.fillRect(x - 8, y - 8, 16, 16);
      ctx.font = "10px monospace";
      ctx.fillStyle = "#94a3b8";
      ctx.fillText(label, x - 18, y - 12);
    }

    function simulateMovement(mapX, mapY) {
      robotPose.x += mapX * 0.05;
      robotPose.y += mapY * 0.05;
      updatePoseUI();
    }

    function updatePoseUI() {
      document.getElementById('pose-x').textContent = robotPose.x.toFixed(2) + " m";
      document.getElementById('pose-y').textContent = robotPose.y.toFixed(2) + " m";
      const degrees = (robotPose.theta * (180 / Math.PI)) % 360;
      document.getElementById('pose-theta').textContent = degrees.toFixed(1) + "°";
      renderMap();
    }

    function startRenderLoop() {
      function loop() {
        renderMap();
        requestAnimationFrame(loop);
      }
      requestAnimationFrame(loop);
    }

    function toggleFullscreen(elementId) {
      const elem = document.getElementById(elementId);
      if (!document.fullscreenElement) {
        elem.requestFullscreen().catch(err => alert(`Error trying to enable full-screen mode: ${err.message}`));
      } else {
        document.exitFullscreen();
      }
    }