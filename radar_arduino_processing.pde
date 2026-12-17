import processing.serial.*;

final int BAUD = 115200;
String PORT_NAME = "";

final int HIST_N = 400;
final float BEAM_DEG = 15;
final float[] RANGES = {50, 100, 200, 400};
final int BLIP_FADE_MS = 8000;

final color BG = color(6, 12, 10);
final color PANEL = color(12, 22, 18);
final color EDGE = color(30, 70, 50);
final color GRID = color(0, 110, 60);
final color DIM = color(110, 170, 135);
final color TEXT_C = color(215, 255, 230);
final color GREEN = color(60, 255, 140);
final color AMBER = color(255, 196, 60);
final color RED = color(255, 70, 70);

Serial port;
String[] ports;
int portIdx = -1;
String portStatus = "Connecting...";
int connectMs = 0;
int lastReconnectMs = 0;
boolean sentHello = false;

boolean paused = false;
int rangeIdx = 2;
float alarmCm = 30;
float tempC = 20;
float soundSpeed = 343.4;
int pingInterval = 80;

float lastCm = -1;
float lastRaw = -1;
float lastEchoUs = -1;
int lastConf = -1;
int lastMsgMs = 0;

int lastAngle = 90;
int sweepDir = 1;

float shownCm = -1;

boolean detected = false;
int hitStreak = 0;
int missStreak = 0;
final int HIT_NEED = 3;
final int MISS_NEED = 6;

float[] hist = new float[HIST_N];
int histHead = 0;
int histCount = 0;

float[] blipCm = new float[181];
int[] blipMs = new int[181];

float sessionMin, sessionMax, sessionSum;
int sessionN = 0;
int detections = 0;

int msgCount = 0;
int rateStartMs = 0;
float msgRate = 0;

boolean logging = false;
PrintWriter logFile;
String logName = "";
int lastFlushMs = 0;

boolean showHelp = true;

PFont mono, monoBold;

void settings() {
  fullScreen();
  smooth(8);
}

void setup() {
  surface.setTitle("ULTRASONIC RADAR");
  frameRate(60);
  mono = createFont("Monospaced", 14, true);
  monoBold = createFont("Monospaced.bold", 14, true);
  textFont(mono);
  resetAll();
  rateStartMs = millis();
  connect();
}

void resetAll() {
  for (int i = 0; i < HIST_N; i++) hist[i] = -1;
  for (int i = 0; i <= 180; i++) {
    blipCm[i] = -1;
    blipMs[i] = 0;
  }
  histHead = 0;
  histCount = 0;
  sessionMin = 1e9;
  sessionMax = 0;
  sessionSum = 0;
  sessionN = 0;
  detections = 0;
  detected = false;
  hitStreak = 0;
  missStreak = 0;
}

void draw() {
  background(BG);

  if (port == null && millis() - lastReconnectMs > 3000) {
    lastReconnectMs = millis();
    portIdx = -1;
    connect();
  }

  pollSerial();

  if (port != null && !sentHello && millis() - connectMs > 2000) {
    send("H");
    sentHello = true;
  }

  if (logging && logFile != null && millis() - lastFlushMs > 1000) {
    logFile.flush();
    lastFlushMs = millis();
  }

  updateRate();

  boolean dataOk = hasData();

  shownCm = lastCm > 0 ? lastCm : -1;

  boolean alarm = dataOk && detected && lastCm > 0 && lastCm < alarmCm && !paused;

  float pad = 24;
  float topH = 48;
  float leftW = width * 0.56;

  drawHeader(dataOk, topH);
  drawRadar(pad, topH + pad, leftW - pad * 1.5, height - topH - pad * 2, dataOk);

  float rx = leftW + pad * 0.5;
  float rw = width - rx - pad;
  float y = topH + pad;

  float readH = height * 0.30;
  drawReadout(rx, y, rw, readH, dataOk, alarm);
  y += readH + pad * 0.6;

  float graphH = height * 0.27;
  drawGraph(rx, y, rw, graphH);
  y += graphH + pad * 0.6;

  drawStats(rx, y, rw, height - y - pad);

  if (alarm) {
    float pulse = 0.5 + 0.5 * sin(millis() * 0.012);
    noFill();
    stroke(255, 40, 40, 120 + 135 * pulse);
    strokeWeight(8);
    rect(4, 4, width - 8, height - 8, 12);
  }
}

void panel(float x, float y, float w, float h, String title) {
  noStroke();
  fill(PANEL);
  rect(x, y, w, h, 14);
  stroke(EDGE);
  strokeWeight(1);
  noFill();
  rect(x, y, w, h, 14);
  if (title != null) {
    fill(DIM);
    textFont(monoBold);
    textSize(13);
    textAlign(LEFT, TOP);
    text(title, x + 16, y + 12);
    textFont(mono);
  }
}

void connect() {
  closePort();
  ports = Serial.list();
  if (ports.length == 0) {
    portStatus = "NO SERIAL PORTS FOUND";
    return;
  }
  if (portIdx < 0 || portIdx >= ports.length) {
    portIdx = PORT_NAME.length() > 0 ? findPort(PORT_NAME) : autoPick();
    if (portIdx < 0) portIdx = ports.length - 1;
  }
  try {
    port = new Serial(this, ports[portIdx], BAUD);
    port.clear();
    connectMs = millis();
    sentHello = false;
    lastMsgMs = 0;
    portStatus = ports[portIdx];
  }
  catch (Exception e) {
    port = null;
    portStatus = "CONNECTION FAILED";
  }
}

void closePort() {
  if (port != null) {
    try {
      port.stop();
    }
    catch (Exception e) {
    }
    port = null;
  }
}

int findPort(String name) {
  for (int i = 0; i < ports.length; i++) {
    if (ports[i].equals(name)) return i;
  }
  return -1;
}

int autoPick() {
  for (int i = 0; i < ports.length; i++) {
    String p = ports[i];
    if (p.contains("usbmodem") || p.contains("usbserial") || p.contains("ttyACM") || p.contains("ttyUSB") || p.startsWith("COM")) {
      if (!p.equals("COM1")) return i;
    }
  }
  return -1;
}

void nextPort() {
  ports = Serial.list();
  if (ports.length == 0) {
    portStatus = "NO SERIAL PORTS";
    return;
  }
  portIdx = (portIdx + 1) % ports.length;
  connect();
}

void send(String s) {
  if (port != null) {
    try {
      port.write(s + "\n");
    }
    catch (Exception e) {
    }
  }
}

void pollSerial() {
  if (port == null) return;
  try {
    while (port.available() > 0) {
      String line = port.readStringUntil('\n');
      if (line == null) break;
      line = trim(line);
      if (line.length() > 0) parseLine(line);
    }
  }
  catch (Exception e) {
    closePort();
    portStatus = "DISCONNECTED - RETRYING";
  }
}

float safeFloat(String v) {
  float f = float(trim(v));
  return Float.isNaN(f) ? -1 : f;
}

void parseLine(String s) {
  String[] p = split(s, ',');
  if (p.length >= 4 && p[0].equals("D")) {
    int a = int(safeFloat(p[1]));
    float cm = safeFloat(p[2]);
    float raw = safeFloat(p[3]);
    lastEchoUs = p.length >= 5 ? safeFloat(p[4]) : -1;
    lastConf = p.length >= 6 ? int(safeFloat(p[5])) : -1;
    if (a >= 0) handleData(a, cm, raw);
  } else if (p.length >= 5 && p[0].equals("I")) {
    paused = trim(p[3]).equals("1");
    float t = safeFloat(p[4]);
    if (t > -100) tempC = t;
    soundSpeed = (p.length >= 6 && safeFloat(p[5]) > 0) ? safeFloat(p[5]) : 331.3 + 0.606 * tempC;
    if (p.length >= 7 && safeFloat(p[6]) > 0) pingInterval = int(safeFloat(p[6]));
  }
}

void handleData(int a, float cm, float raw) {
  a = constrain(a, 0, 180);
  if (a != lastAngle) sweepDir = a > lastAngle ? 1 : -1;
  lastAngle = a;

  lastMsgMs = max(1, millis());
  msgCount++;
  lastCm = cm;
  lastRaw = raw;

  boolean hit = cm > 0 && cm <= radarRange() && (lastConf < 0 || lastConf >= 60);
  if (hit) {
    hitStreak++;
    missStreak = 0;
    if (!detected && hitStreak >= HIT_NEED) {
      detected = true;
      detections++;
    }
  } else {
    missStreak++;
    hitStreak = 0;
    if (detected && missStreak >= MISS_NEED) detected = false;
  }

  hist[histHead] = cm;
  histHead = (histHead + 1) % HIST_N;
  if (histCount < HIST_N) histCount++;

  if (cm > 0) {
    blipCm[a] = cm;
    blipMs[a] = millis();
    sessionMin = min(sessionMin, cm);
    sessionMax = max(sessionMax, cm);
    sessionSum += cm;
    sessionN++;
  } else {
    blipCm[a] = -1;
  }

  if (logging && logFile != null) {
    logFile.println(millis() + "," + a + "," + nf(cm, 0, 1) + "," + nf(raw, 0, 1) + "," + int(lastEchoUs) + "," + lastConf + "," + (detected ? 1 : 0));
  }
}

boolean hasData() {
  return lastMsgMs > 0 && millis() - lastMsgMs < 1500;
}

void updateRate() {
  int now = millis();
  if (now - rateStartMs >= 1000) {
    msgRate = msgCount * 1000.0 / (now - rateStartMs);
    msgCount = 0;
    rateStartMs = now;
  }
}

float radarRange() {
  return RANGES[rangeIdx];
}

color distColor(float cm) {
  if (cm < alarmCm) return RED;
  if (cm < alarmCm * 2) return AMBER;
  return GREEN;
}

String timestamp() {
  return nf(year(), 4) + nf(month(), 2) + nf(day(), 2) + "_" + nf(hour(), 2) + nf(minute(), 2) + nf(second(), 2);
}

void toggleLog() {
  if (!logging) {
    logName = "radar_log_" + timestamp() + ".csv";
    logFile = createWriter(logName);
    logFile.println("ms,angle_deg,distance_cm,raw_cm,echo_us,confidence_pct,detected");
    logging = true;
    lastFlushMs = millis();
  } else {
    logFile.flush();
    logFile.close();
    logging = false;
  }
}

void exit() {
  if (logging && logFile != null) {
    logFile.flush();
    logFile.close();
  }
  closePort();
  super.exit();
}

void drawHeader(boolean dataOk, float h) {
  noStroke();
  fill(10, 20, 15);
  rect(0, 0, width, h);
  stroke(EDGE);
  line(0, h, width, h);

  boolean connected = port != null;
  color dot = !connected ? RED : dataOk ? GREEN : AMBER;
  float blink = dataOk ? 0.6 + 0.4 * sin(millis() * 0.01) : 1;
  noStroke();
  fill(red(dot), green(dot), blue(dot), 255 * blink);
  ellipse(24, h / 2, 12, 12);

  fill(TEXT_C);
  textFont(monoBold);
  textSize(18);
  textAlign(LEFT, CENTER);
  text("ULTRASONIC RADAR", 42, h / 2);

  textFont(mono);
  textSize(13);
  fill(DIM);
  String state = !connected ? "DISCONNECTED" : dataOk ? "LIVE" : "WAITING FOR DATA";
  text(state + "  |  " + portStatus + " @ " + BAUD, 250, h / 2);

  textAlign(RIGHT, CENTER);
  text("ANGLE " + lastAngle + "°  |  TEMP " + nf(tempC, 0, 1) + " C  |  RANGE " + int(radarRange()) + " cm  |  " + nf(msgRate, 0, 1) + " Hz  |  PING " + pingInterval + " ms" + (logging ? "  |  REC" : ""), width - 20, h / 2);
  if (logging && (millis() / 500) % 2 == 0) {
    fill(RED);
    noStroke();
    ellipse(width - 12, h / 2, 8, 8);
  }
}

void drawRadar(float x, float y, float w, float h, boolean dataOk) {
  panel(x, y, w, h, "RADAR  -  SWEEPING 0 TO 180 DEG");

  float R = min(w * 0.46, h * 0.78);
  float cx = x + w / 2;
  float cy = y + h - 50;

  noStroke();
  fill(4, 20, 12);
  arc(cx, cy, 2 * R, 2 * R, PI, TWO_PI, PIE);

  textSize(12);
  for (int i = 1; i <= 4; i++) {
    float r = R * i / 4.0;
    noFill();
    stroke(GRID, i == 4 ? 200 : 110);
    strokeWeight(i == 4 ? 2 : 1);
    arc(cx, cy, 2 * r, 2 * r, PI, TWO_PI);
    noStroke();
    fill(DIM);
    textAlign(LEFT, BOTTOM);
    text(int(radarRange() * i / 4.0) + " cm", cx + 6, cy - r - 2);
  }

  stroke(GRID, 160);
  strokeWeight(1);
  line(cx - R, cy, cx + R, cy);

  textAlign(CENTER, CENTER);
  for (int a = 0; a <= 180; a += 30) {
    float rad = radians(a);
    stroke(GRID, 70);
    line(cx, cy, cx + R * cos(rad), cy - R * sin(rad));
    noStroke();
    fill(DIM);
    text(a + "°", cx + (R + 24) * cos(rad), cy - (R + 16) * sin(rad));
  }

  if (alarmCm < radarRange()) {
    float ar = alarmCm / radarRange() * R;
    noFill();
    stroke(255, 160, 0, 140);
    strokeWeight(2);
    for (float a = 180; a < 360; a += 6) {
      arc(cx, cy, ar * 2, ar * 2, radians(a), radians(a + 3));
    }
  }

  // fading sweep trail behind the beam
  float live = dataOk && !paused ? 1 : 0.35;
  strokeWeight(3);
  for (int i = 1; i <= 24; i++) {
    float ta = lastAngle - sweepDir * i * 1.5;
    if (ta < 0 || ta > 180) break;
    float t = radians(ta);
    stroke(60, 255, 140, 110 * live * (1 - i / 24.0));
    line(cx, cy, cx + R * cos(t), cy - R * sin(t));
  }

  // detected objects, fading over time
  int now = millis();
  for (int a = 0; a <= 180; a++) {
    float c = blipCm[a];
    if (c <= 0 || c > radarRange()) continue;
    int age = now - blipMs[a];
    if (age > BLIP_FADE_MS) continue;
    float al = map(age, 0, BLIP_FADE_MS, 255, 0);
    float r = c / radarRange() * R;
    float t = radians(a);
    float px = cx + r * cos(t);
    float py = cy - r * sin(t);
    stroke(255, 40, 40, al * 0.35);
    strokeWeight(4);
    line(px, py, cx + R * cos(t), cy - R * sin(t));
    noStroke();
    color dc = distColor(c);
    fill(red(dc), green(dc), blue(dc), al);
    ellipse(px, py, 10, 10);
  }

  // beam
  float th = radians(lastAngle);
  float half = radians(BEAM_DEG / 2);
  noStroke();
  fill(60, 255, 140, dataOk ? 35 : 12);
  arc(cx, cy, 2 * R, 2 * R, -th - half, -th + half, PIE);
  stroke(60, 255, 140, dataOk ? 230 : 80);
  strokeWeight(3);
  line(cx, cy, cx + R * cos(th), cy - R * sin(th));

  // current reading
  if (dataOk && shownCm > 0 && shownCm <= radarRange()) {
    float r = shownCm / radarRange() * R;
    float bx = cx + r * cos(th);
    float by = cy - r * sin(th);
    color c = distColor(shownCm);
    float glow = 0.5 + 0.5 * sin(millis() * 0.008);
    noStroke();
    for (int g = 4; g >= 1; g--) {
      fill(red(c), green(c), blue(c), detected ? 25 * g * glow : 10 * g);
      ellipse(bx, by, 14 + g * 10, 14 + g * 10);
    }
    fill(c);
    ellipse(bx, by, 16, 16);

    fill(TEXT_C);
    textFont(monoBold);
    textSize(15);
    textAlign(LEFT, CENTER);
    text(nf(shownCm, 0, 1) + " cm", bx + 22, by);
    textFont(mono);
  }

  noStroke();
  fill(GREEN);
  rectMode(CENTER);
  rect(cx, cy + 10, 44, 18, 4);
  rectMode(CORNER);
  fill(BG);
  textSize(11);
  textAlign(CENTER, CENTER);
  text("HC-SR04", cx, cy + 10);
}

void drawReadout(float x, float y, float w, float h, boolean dataOk, boolean alarm) {
  panel(x, y, w, h, "DISTANCE");

  String big;
  color c;
  if (paused) {
    big = "PAUSED";
    c = AMBER;
  } else if (!dataOk) {
    big = "NO DATA";
    c = color(150);
  } else if (shownCm < 0) {
    big = "NO ECHO";
    c = color(150);
  } else {
    big = nf(shownCm, 0, 1) + " cm";
    c = distColor(shownCm);
  }

  fill(c);
  textFont(monoBold);
  textSize(min(72, h * 0.30));
  textAlign(LEFT, TOP);
  text(big, x + 16, y + 34);

  String badge;
  color bc;
  if (!dataOk || paused) {
    badge = "STANDBY";
    bc = color(120);
  } else if (alarm) {
    badge = "TOO CLOSE";
    bc = RED;
  } else if (detected) {
    badge = "OBJECT DETECTED";
    bc = GREEN;
  } else {
    badge = "AREA CLEAR";
    bc = color(90, 150, 120);
  }
  textSize(14);
  float bw = textWidth(badge) + 28;
  noStroke();
  fill(red(bc), green(bc), blue(bc), 40);
  rect(x + w - bw - 16, y + 12, bw, 30, 15);
  stroke(bc);
  noFill();
  rect(x + w - bw - 16, y + 12, bw, 30, 15);
  fill(bc);
  textAlign(CENTER, CENTER);
  text(badge, x + w - bw / 2 - 16, y + 26);
  textFont(mono);

  float ly = y + 34 + min(72, h * 0.30) + 12;
  textSize(13);
  textAlign(LEFT, TOP);
  fill(DIM);
  String rawTxt = lastRaw > 0 ? nf(lastRaw, 0, 1) + " cm" : "--";
  String echoTxt = lastEchoUs > 0 ? nf(lastEchoUs, 0, 0) + " us" : "--";
  text("ANGLE " + lastAngle + "°     RAW " + rawTxt + "     ECHO TIME t = " + echoTxt + "     v = " + nf(soundSpeed, 0, 1) + " m/s", x + 16, ly);

  fill(TEXT_C);
  textFont(monoBold);
  text("d = v x t / 2", x + 16, ly + 22);
  textFont(mono);
  if (lastEchoUs > 0) {
    fill(DIM);
    float calc = soundSpeed * lastEchoUs / 1e6 / 2 * 100;
    text("  = " + nf(soundSpeed, 0, 1) + " x " + nf(lastEchoUs / 1e6, 0, 6) + " / 2 = " + nf(calc, 0, 1) + " cm", x + 150, ly + 22);
  }

  float barY = y + h - 52;
  float barW = w - 32;
  fill(DIM);
  text("SIGNAL QUALITY", x + 16, barY - 18);
  noStroke();
  fill(20, 40, 30);
  rect(x + 16, barY, barW * 0.45, 10, 5);
  if (lastConf >= 0 && dataOk) {
    fill(lastConf >= 67 ? GREEN : lastConf >= 34 ? AMBER : RED);
    rect(x + 16, barY, barW * 0.45 * lastConf / 100.0, 10, 5);
  }

  float px = x + 16 + barW * 0.5;
  float pw = barW * 0.5;
  fill(DIM);
  text("PROXIMITY  (ALARM < " + int(alarmCm) + " cm)", px, barY - 18);
  noStroke();
  fill(20, 40, 30);
  rect(px, barY, pw, 10, 5);
  if (dataOk && shownCm > 0) {
    fill(distColor(shownCm));
    rect(px, barY, pw * (1 - constrain(shownCm / radarRange(), 0, 1)), 10, 5);
  }
  float mx = px + pw * (1 - constrain(alarmCm / radarRange(), 0, 1));
  stroke(255, 160, 0);
  strokeWeight(2);
  line(mx, barY - 4, mx, barY + 14);
}

float histAt(int k) {
  return hist[(histHead - histCount + k + HIST_N) % HIST_N];
}

void drawGraph(float x, float y, float w, float h) {
  panel(x, y, w, h, "DISTANCE OVER TIME  (LAST " + HIST_N + " READINGS)");

  float gx = x + 50;
  float gy = y + 36;
  float gw = w - 66;
  float gh = h - 52;

  textSize(11);
  textAlign(RIGHT, CENTER);
  for (int i = 0; i <= 4; i++) {
    float yy = gy + gh - gh * i / 4.0;
    stroke(28, 56, 42);
    strokeWeight(1);
    line(gx, yy, gx + gw, yy);
    noStroke();
    fill(DIM);
    text(int(radarRange() * i / 4.0), gx - 8, yy);
  }

  float ty = gy + gh - constrain(alarmCm / radarRange(), 0, 1) * gh;
  stroke(255, 160, 0, 160);
  strokeWeight(1.5);
  for (float xx = gx; xx < gx + gw; xx += 10) line(xx, ty, min(xx + 5, gx + gw), ty);

  if (histCount < 2) return;

  float step = gw / (HIST_N - 1);
  float startX = gx + gw - (histCount - 1) * step;

  noStroke();
  fill(60, 255, 140, 28);
  beginShape();
  boolean open = false;
  for (int k = 0; k < histCount; k++) {
    float v = histAt(k);
    float xx = startX + k * step;
    if (v > 0) {
      float yy = gy + gh - constrain(v / radarRange(), 0, 1) * gh;
      if (!open) {
        vertex(xx, gy + gh);
        open = true;
      }
      vertex(xx, yy);
    } else if (open) {
      vertex(xx - step, gy + gh);
      endShape(CLOSE);
      beginShape();
      open = false;
    }
  }
  if (open) vertex(startX + (histCount - 1) * step, gy + gh);
  endShape(CLOSE);

  strokeWeight(2);
  for (int k = 1; k < histCount; k++) {
    float a = histAt(k - 1);
    float b = histAt(k);
    if (a <= 0 || b <= 0) continue;
    stroke(distColor(b));
    float x0 = startX + (k - 1) * step;
    float x1 = startX + k * step;
    float y0 = gy + gh - constrain(a / radarRange(), 0, 1) * gh;
    float y1 = gy + gh - constrain(b / radarRange(), 0, 1) * gh;
    line(x0, y0, x1, y1);
  }
}

void drawStats(float x, float y, float w, float h) {
  panel(x, y, w, h, showHelp ? "SESSION  |  CONTROLS (H TO HIDE)" : "SESSION  (H FOR CONTROLS)");

  float avg = sessionN > 0 ? sessionSum / sessionN : -1;
  float sd = 0;
  int n = 0;
  float m = 0;
  for (int k = 0; k < histCount; k++) {
    float v = histAt(k);
    if (v > 0) {
      m += v;
      n++;
    }
  }
  if (n > 1) {
    m /= n;
    for (int k = 0; k < histCount; k++) {
      float v = histAt(k);
      if (v > 0) sd += sq(v - m);
    }
    sd = sqrt(sd / (n - 1));
  }

  textSize(14);
  textAlign(LEFT, TOP);
  fill(TEXT_C);
  float sx = x + 16;
  float sy = y + 38;
  text("MIN         " + (sessionN > 0 ? nf(sessionMin, 0, 1) + " cm" : "--"), sx, sy);
  text("MAX         " + (sessionN > 0 ? nf(sessionMax, 0, 1) + " cm" : "--"), sx, sy + 22);
  text("AVERAGE     " + (sessionN > 0 ? nf(avg, 0, 1) + " cm" : "--"), sx, sy + 44);
  text("SPREAD (SD) " + (n > 1 ? nf(sd, 0, 2) + " cm" : "--"), sx, sy + 66);
  text("READINGS    " + sessionN, sx, sy + 88);
  text("DETECTIONS  " + detections, sx, sy + 110);
  fill(DIM);
  text("LOG  " + (logging ? logName : "OFF"), sx, sy + 136);

  if (!showHelp) return;

  String[] lines = {
    "SPACE       PAUSE / RESUME",
    "UP / DOWN   TEMPERATURE +/- 1 C",
    "LEFT/RIGHT  ALARM -/+ 5 cm",
    "+ / -       RADAR RANGE",
    "[ / ]       SWEEP SPEED -/+ 10 ms",
    "R           RESET",
    "L           CSV LOG",
    "C           SCREENSHOT",
    "O           NEXT SERIAL PORT"
  };
  float hx = x + w * 0.5;
  textSize(13);
  fill(150, 200, 170);
  for (int i = 0; i < lines.length; i++) {
    text(lines[i], hx, sy + i * 20);
  }
}

void keyPressed() {
  if (key == CODED) {
    if (keyCode == UP) {
      tempC = min(60, tempC + 1);
      soundSpeed = 331.3 + 0.606 * tempC;
      send("T" + nf(tempC, 0, 1));
    } else if (keyCode == DOWN) {
      tempC = max(-40, tempC - 1);
      soundSpeed = 331.3 + 0.606 * tempC;
      send("T" + nf(tempC, 0, 1));
    } else if (keyCode == LEFT) {
      alarmCm = max(5, alarmCm - 5);
    } else if (keyCode == RIGHT) {
      alarmCm = min(radarRange(), alarmCm + 5);
    }
    return;
  }

  switch (Character.toLowerCase(key)) {
  case ' ':
    send("P" + (paused ? 0 : 1));
    break;
  case 'r':
    send("R");
    resetAll();
    break;
  case '+':
  case '=':
    rangeIdx = min(rangeIdx + 1, RANGES.length - 1);
    break;
  case '-':
  case '_':
    rangeIdx = max(rangeIdx - 1, 0);
    alarmCm = min(alarmCm, radarRange());
    break;
  case '[':
    pingInterval = max(40, pingInterval - 10);
    send("N" + pingInterval);
    break;
  case ']':
    pingInterval = min(1000, pingInterval + 10);
    send("N" + pingInterval);
    break;
  case 'h':
    showHelp = !showHelp;
    break;
  case 'l':
    toggleLog();
    break;
  case 'c':
    saveFrame("radar-####.png");
    break;
  case 'o':
    nextPort();
    break;
  }
}