import processing.serial.*;

Serial myPort;
String portName = "COM5"; 

//校准参数
float ax_bias = 0.0685;    // X轴偏移
float ay_bias = 0.0060;    // Y轴偏移
float az_bias = 0.9424;    // Z轴偏移

//倾斜补偿参数
float tilt_comp_x = 0.0;   // X轴倾斜补偿
float tilt_comp_y = 0.0;   // Y轴倾斜补偿

//静止检测
boolean isStationary = false;
float stationaryThreshold = 0.015; //静止检测阈值
int stationaryCount = 0;

float ax_prev = 0, ay_prev = 0;
  
float minAccel = 0.015; // 最小加速度阈值
float heading = 0.0;    // 当前航向角（使用陀螺仪）
PVector arrowPos;       //箭头位置

// 传感器数据
float ax = 0.0, ay = 0.0;
float distLeft = 0.0, distRight = 0.0, distFront = 0.0;

float gx = 0.0, gy = 0.0, gz = 0.0;  // 陀螺仪数据

// 轨迹相关变量
PVector position;       // 当前估算位置
PVector velocity;       // 当前估算速度
ArrayList<PVector> trail; // 轨迹点集合
float dt = 0.05;        // 时间步长
float scale = 40.0;     // 位移缩放系数

//平滑滤波
float alpha = 0.3;      //增加滤波强度30新，70旧
float filteredAx = 0, filteredAy = 0;//优化数据

// 避障显示
String obstacleCmd = "";

//运动阈值
float motionThreshold = 0.08;

void setup() {
  size(800, 600);
  smooth();
  
    // 初始化串口
  try {
    myPort = new Serial(this, portName, 115200);
    myPort.bufferUntil('\n');
    println("串口连接成功！");
  } catch (Exception e) {
    println("串口连接失败: " + e);
  }

  position = new PVector(width/2, height/2);
  velocity = new PVector(0, 0);
  trail = new ArrayList<PVector>();
  
  //初始化箭头方向
  arrowPos = new PVector(100, height - 100);
  
  //字体设置
  PFont font = createFont("Arial", 14);
  textFont(font);
}

void draw() { 
  
  background(20, 25, 30);
  
  drawGrid();
  drawTrail();
  drawDirectionArrow();
  drawObstacleInfo();
  displaySensorData();
}

//绘制网格背景
void drawGrid() {
  stroke(40);
  strokeWeight(1);
  
  //水平线
  for (int i = 0; i < height; i += 20) {
    line(0, i, width, i);
  }
  
  //垂直线
  for (int i = 0; i < width; i += 20) {
    line(i, 0, i, height);
  }
  
  //中心
  stroke(255, 100);
  strokeWeight(2);
  line(width/2, 0, width/2, height);
  line(0, height/2, width, height/2);
}

//绘制运动轨迹
void drawTrail() {
  //转换及速度坐标系
  float cosH = cos(heading);
  float sinH = sin(heading);
  
  //旋转加速度
  float ax_world = ax * cosH - ay * sinH;
  float ay_world = ax * sinH + ay * cosH;
  
  //Y轴翻转
  ay_world = -ay_world;
  
  // 使用转换后的加速度
  float currentAx = ax_world;
  float currentAy = ay_world;
  
  if (abs(currentAx) < 0.01) currentAx = 0;
  if (abs(currentAy) < 0.01) currentAy = 0;
  
  //低通滤波
  filteredAx = filteredAx * (1 - alpha) + currentAx * alpha;
  filteredAy = filteredAy * (1 - alpha) + currentAy * alpha;
  
  //过滤滤波后的微小值
  if (abs(filteredAx) < 0.02) filteredAx = 0;
  if (abs(filteredAy) < 0.02) filteredAy = 0;
  
  float totalAccel = sqrt(filteredAx*filteredAx + filteredAy*filteredAy);
  
  if (totalAccel > motionThreshold) {
    velocity.x += filteredAx * scale * dt;
    velocity.y += filteredAy * scale * dt; 
    isStationary = false;
    velocity.mult(0.99);//阻尼轻微
  } else {
    velocity.mult(0.99999);//强阻尼
    isStationary = true;
  }
  
  //当速度很小时直接停止
  if (velocity.mag() < 0.2) {  // 降低阈值
    velocity.set(0, 0);
  }
  
  //更新位置
  position.add(PVector.mult(velocity, dt));
  
  //边界限制
  position.x = constrain(position.x, 50, width - 50);
  position.y = constrain(position.y, 50, height - 50);
  
  //添加到轨迹
  trail.add(new PVector(position.x, position.y));
  
  // 限制轨迹长度
  if (trail.size() > 800) {
    trail.remove(0);
  }
  
  //绘制轨迹线
  if (trail.size() > 1) {
    strokeWeight(2);
    noFill();
    
    beginShape();
    for (int i = 0; i < trail.size(); i++) {
      PVector p = trail.get(i);
      float alphaVal = map(i, 0, trail.size(), 50, 255);
      stroke(50, 150, 255, alphaVal);
      vertex(p.x, p.y);
    }
    endShape();
  }
  
  //绘制当前位置点
  fill(255, 50, 50);
  noStroke();
  ellipse(position.x, position.y, 12, 12);
  
  //绘制速度向量
  if (velocity.mag() > 0.5) {
    stroke(255, 200, 50, 150);
    strokeWeight(2);
    line(position.x, position.y, 
         position.x + velocity.x * 10, 
         position.y + velocity.y * 10);
  }
}
//绘制罗盘旋转逻辑
void drawDirectionArrow() {
  pushMatrix();
  translate(arrowPos.x, arrowPos.y);
  
  //计算旋转
  heading += gz * dt * 0.1;
  rotate(heading);
  
  //绘制指南针范围
  fill(30, 40, 50, 200);
  stroke(100, 150, 200);
  strokeWeight(2);
  ellipse(0, 0, 120, 120);
  
  //绘制N S E W
  drawCompassMarks();
  
  //绘制箭头
  fill(50, 200, 150);
  noStroke();
  beginShape();
  vertex(-30, -10);
  vertex(30, -10);
  vertex(30, 10);
  vertex(-30, 10);
  vertex(-30, -10);
  endShape();
  fill(50, 200, 150);
  triangle(30, -20, 30, 20, 60, 0);
  fill(255);
  ellipse(0, 0, 8, 8);
  
  popMatrix();
}

//绘制指南针
void drawCompassMarks() {
  fill(255);
  textAlign(CENTER, CENTER);
  textSize(12);
  pushMatrix();
  rotate(-heading);
  text("N", 0, -45);
  text("S", 0, 45);
  text("E", 45, 0);
  text("W", -45, 0);
  popMatrix();
}

//显示雷达测距
void drawObstacleInfo() {
  //左侧雷达显示
  fill(100,200,100,150);
  ellipse(100, 100, distLeft * 2, distLeft * 2);
  fill(255);
  textAlign(CENTER, CENTER);
  text("Left: " + nf(distLeft, 0, 1) + "cm", 100, 100);
  //右侧雷达显示
  fill(200, 100, 100, 150);
  ellipse(width - 100, 100, distRight * 2, distRight * 2);
  fill(255);
  text("Right: " + nf(distRight, 0,1) + "cm", width - 100, 100);

  //安全区域指示
  stroke(255,50,50,100);
  strokeWeight(2);
  noFill();
  if (distLeft < 30 || distRight < 30) {
    ellipse(width/2, height/2, 200, 200);
  }
}

//传感器数据
void displaySensorData() {
  fill(220);
  textSize(14);
  textAlign(LEFT);
  
  //左侧数据面板（加速度，修正加速度，速度，判断静止，运动阈值，总加速度，尺度）
  text("Acceleration (g):", 20, height - 180);
  text("  X: " + nf(ax, 1, 3), 40, height - 160);
  text("  Y: " + nf(ay, 1, 3), 40, height - 140);
  
  text("Filtered Acc (g):", 20, height - 110);
  text("  X: " + nf(filteredAx, 1, 3), 40, height - 90);
  text("  Y: " + nf(filteredAy, 1, 3), 40, height - 70);
  
  text("Velocity:", 20, height - 40);
  text("  Vx: " + nf(velocity.x, 1, 2), 40, height - 20);
  text("  Vy: " + nf(velocity.y, 1, 2), 40, height);
  
  text("Stationary: " + isStationary, 200, height - 180);
  text("Motion Thr: " + nf(motionThreshold, 1, 3), 200, height - 160);
  text("Total Accel: " + nf(sqrt(ax*ax+ay*ay), 1, 3), 200, height - 140);
  text("Scale: " + scale, 200, height - 120);
  
  //右侧控制信息
  textAlign(RIGHT);
  text("Trail points: " + trail.size(), width - 20, height - 30);
  text("Velocity: " + nf(velocity.mag(), 1, 2), width - 20, height - 50);
  text("Press R: Reset trail", width - 20, height - 70);
  text("Press C: Clear trail", width - 20, height - 90);
  text("Press +/-: Adjust threshold", width - 20, height - 110);
}

//串口数据解析
void serialEvent(Serial p) {
  try {
    String inString = p.readStringUntil('\n');
    if (inString != null) {
      inString = trim(inString);
      
      String[] data = split(inString, ',');
      
      if (data.length >= 10) { 
        //只读两个轴
        distFront = parseFloatSafe(data[0]);
        distLeft = parseFloatSafe(data[1]);
        distRight = parseFloatSafe(data[2]);
        float ax_raw = parseFloatSafe(data[3]);
        float ay_raw = parseFloatSafe(data[4]);
        
        //校准
        ax = ax_raw - ax_bias;
        ay = ay_raw - ay_bias;
        
        // 过滤微小值
        if (abs(ax) < 0.03) ax = 0;
        if (abs(ay) < 0.03) ay = 0;
        
        gx = parseFloatSafe(data[6]);
        gy = parseFloatSafe(data[7]);
        gz = parseFloatSafe(data[8]);
        
        gz = constrain(gz, -500, 500) * 0.0314; //转化为弧度

        //避障指令
        if (data.length > 9) {
          obstacleCmd = data[9].trim();
        }
        
        //约束加速度值范围
        ax = constrain(ax, -2, 2);
        ay = constrain(ay, -2, 2);
      }
    }
  } catch (Exception e) {
    println("Serial error: " + e);
  }
}

//浮点数读取
float parseFloatSafe(String s) {
  try {
    return Float.parseFloat(s.trim());
  } catch (Exception e) {
    return 0.0;
  }
}

void keyPressed() {
  // 重置位置速度
  if (key == 'r' || key == 'R') {
    position.set(width/2, height/2);
    velocity.set(0, 0);
    trail.clear();
    filteredAx = 0;
    filteredAy = 0;
    println("位置已重置到中心！");
  }
  
  // 清除轨迹
  if (key == 'c' || key == 'C') {
    trail.clear();
    println("轨迹已清除！");
  }
  
  // 调整运动阈值
  if (key == '+' || key == '=') {
    motionThreshold += 0.01;
    motionThreshold = constrain(motionThreshold, 0.01, 0.2);
    println("运动阈值: " + motionThreshold);
  }
  
  if (key == '-' || key == '_') {
    motionThreshold -= 0.01;
    motionThreshold = constrain(motionThreshold, 0.01, 0.2);
    println("运动阈值: " + motionThreshold);
  }
  
  //调整整尺度
  if (key == ']') {
    scale += 5;
    scale = constrain(scale, 10, 100);
    println("缩放系数: " + scale);
  }
  
  if (key == '[') {
    scale -= 5;
    scale = constrain(scale, 10, 100);
    println("缩放系数: " + scale);
  }
}
