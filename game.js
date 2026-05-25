// QWOP game - physics-based runner
const canvas = document.getElementById('canvas');
const ctx = canvas.getContext('2d');

const W = canvas.width;
const H = canvas.height;

const GROUND_Y = 340;
const GRAVITY = 0.5;
const FRICTION = 0.85;
const TORQUE = 0.04;
const MAX_ANGULAR = 0.25;
const DT = 1;

// --- Physics helpers ---
function clamp(v, mn, mx) { return Math.max(mn, Math.min(mx, v)); }
function dist(a, b) { return Math.hypot(a.x - b.x, a.y - b.y); }

class Vec { constructor(x, y) { this.x = x; this.y = y; } }

// Rigid body represented as angle + angular velocity
// Position comes from constraint solving
class Segment {
  constructor(x, y, len, angle, color) {
    this.x = x; this.y = y;         // root position (pivot)
    this.len = len;
    this.angle = angle;             // radians, 0 = pointing right
    this.av = 0;                    // angular velocity
    this.color = color;
    this.minAngle = -Math.PI;
    this.maxAngle = Math.PI;
  }
  tip() {
    return { x: this.x + Math.cos(this.angle) * this.len, y: this.y + Math.sin(this.angle) * this.len };
  }
  draw(w) {
    const tip = this.tip();
    ctx.save();
    ctx.strokeStyle = this.color;
    ctx.lineWidth = w || 8;
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.moveTo(this.x, this.y);
    ctx.lineTo(tip.x, tip.y);
    ctx.stroke();
    // Joint circle
    ctx.fillStyle = this.color;
    ctx.beginPath();
    ctx.arc(this.x, this.y, (w || 8) / 2, 0, Math.PI * 2);
    ctx.fill();
    ctx.restore();
  }
}

// --- Runner state ---
let runner, keys, gameState, cameraX, distance, fallen, fallTimer;

const THIGH_LEN = 48;
const CALF_LEN = 44;
const TORSO_LEN = 60;
const ARM_LEN = 36;
const FOREARM_LEN = 30;
const HEAD_R = 14;

function initRunner() {
  // Torso bottom (hip) position
  const hipX = 200, hipY = GROUND_Y - THIGH_LEN - CALF_LEN - 10;

  // Each limb: angle relative to parent or world
  runner = {
    hipX: hipX,
    hipY: hipY,
    hipVX: 0,
    hipVY: 0,

    // Left leg
    lThigh: new Segment(0, 0, THIGH_LEN, Math.PI / 2 + 0.2, '#4ecdc4'),
    lCalf:  new Segment(0, 0, CALF_LEN,  Math.PI / 2 + 0.1, '#45b7aa'),

    // Right leg
    rThigh: new Segment(0, 0, THIGH_LEN, Math.PI / 2 - 0.2, '#ff6b6b'),
    rCalf:  new Segment(0, 0, CALF_LEN,  Math.PI / 2 - 0.1, '#ee5a5a'),

    // Torso (upward from hip)
    torso:   new Segment(0, 0, TORSO_LEN, -Math.PI / 2, '#f7dc6f'),
    torsoAV: 0,
    torsoAngle: -Math.PI / 2,

    // Head is drawn at torso tip
    // Arms (from shoulders)
    lArm:     new Segment(0, 0, ARM_LEN,    Math.PI / 2, '#4ecdc4'),
    lForearm: new Segment(0, 0, FOREARM_LEN, Math.PI / 2 + 0.3, '#45b7aa'),
    rArm:     new Segment(0, 0, ARM_LEN,    Math.PI / 2, '#ff6b6b'),
    rForearm: new Segment(0, 0, FOREARM_LEN, Math.PI / 2 - 0.3, '#ee5a5a'),

    // Foot contact
    lFootOnGround: false,
    rFootOnGround: false,
  };

  // Angle limits
  runner.lThigh.minAngle = 0.1;  runner.lThigh.maxAngle = Math.PI - 0.1;
  runner.rThigh.minAngle = 0.1;  runner.rThigh.maxAngle = Math.PI - 0.1;
  runner.lCalf.minAngle  = -Math.PI + 0.2; runner.lCalf.maxAngle  = Math.PI - 0.2;
  runner.rCalf.minAngle  = -Math.PI + 0.2; runner.rCalf.maxAngle  = Math.PI - 0.2;
}

function updateSegmentPositions() {
  const r = runner;
  // Place hip
  r.lThigh.x = r.hipX; r.lThigh.y = r.hipY;
  r.rThigh.x = r.hipX; r.rThigh.y = r.hipY;

  // Left chain
  let lt = r.lThigh.tip();
  r.lCalf.x = lt.x; r.lCalf.y = lt.y;

  // Right chain
  let rt = r.rThigh.tip();
  r.rCalf.x = rt.x; r.rCalf.y = rt.y;

  // Torso (upward)
  r.torso.x = r.hipX; r.torso.y = r.hipY;
  r.torso.angle = r.torsoAngle;
  let shoulder = r.torso.tip();

  // Arms from shoulders (offset left/right slightly)
  const sw = 8;
  r.lArm.x = shoulder.x - sw; r.lArm.y = shoulder.y;
  r.rArm.x = shoulder.x + sw; r.rArm.y = shoulder.y;

  let la = r.lArm.tip();
  r.lForearm.x = la.x; r.lForearm.y = la.y;
  let ra = r.rArm.tip();
  r.rForearm.x = ra.x; r.rForearm.y = ra.y;
}

function applyAngularPhysics(seg, torqueInput) {
  seg.av += torqueInput;
  seg.av = clamp(seg.av, -MAX_ANGULAR, MAX_ANGULAR);
  seg.av *= 0.92; // damping
  seg.angle += seg.av;
  seg.angle = clamp(seg.angle, seg.minAngle, seg.maxAngle);
  if (seg.angle === seg.minAngle || seg.angle === seg.maxAngle) seg.av *= -0.3;
}

function groundCollision() {
  const r = runner;
  r.lFootOnGround = false;
  r.rFootOnGround = false;

  // Left foot
  let lf = r.lCalf.tip();
  if (lf.y >= GROUND_Y) {
    let pen = lf.y - GROUND_Y;
    // Push hip up
    r.hipY -= pen * 0.5;
    r.hipVY *= -0.3;
    r.hipVX *= FRICTION;
    r.lFootOnGround = true;
    // Friction propulsion from foot contact
    r.hipVX += (keys.q ? -0.15 : 0) + (keys.w ? 0.15 : 0);
  }

  // Right foot
  let rf = r.rCalf.tip();
  if (rf.y >= GROUND_Y) {
    let pen = rf.y - GROUND_Y;
    r.hipY -= pen * 0.5;
    r.hipVY *= -0.3;
    r.hipVX *= FRICTION;
    r.rFootOnGround = true;
    r.hipVX += (keys.o ? -0.15 : 0) + (keys.p ? 0.15 : 0);
  }

  // Hip floor collision
  if (r.hipY > GROUND_Y - 10) {
    r.hipY = GROUND_Y - 10;
    r.hipVY = 0;
  }
}

function checkFallen() {
  const r = runner;
  // Head position
  let shoulder = r.torso.tip();
  let headY = shoulder.y - HEAD_R;
  // Torso too tilted or head near ground
  let ta = Math.abs(r.torsoAngle + Math.PI / 2);
  if (headY > GROUND_Y - HEAD_R * 2 || ta > 1.3) {
    return true;
  }
  return false;
}

function update() {
  if (gameState !== 'playing') return;
  const r = runner;

  // Torso physics - passive sway + active stabilization
  r.torsoAV += -0.005 * Math.sin(r.torsoAngle + Math.PI / 2); // gravity torque
  r.torsoAV *= 0.95;
  // Key influence on arms which counter-balance torso slightly
  if (keys.q || keys.o) r.torsoAV -= 0.003;
  if (keys.w || keys.p) r.torsoAV += 0.003;
  r.torsoAV = clamp(r.torsoAV, -0.08, 0.08);
  r.torsoAngle += r.torsoAV;
  r.torsoAngle = clamp(r.torsoAngle, -Math.PI / 2 - 0.8, -Math.PI / 2 + 0.8);

  // Q: left thigh forward (decrease angle toward vertical)
  // W: left calf
  // O: right thigh
  // P: right calf
  applyAngularPhysics(r.lThigh, keys.q ?  TORQUE : -TORQUE * 0.15);
  applyAngularPhysics(r.lCalf,  keys.w ?  TORQUE : -TORQUE * 0.1);
  applyAngularPhysics(r.rThigh, keys.o ? -TORQUE :  TORQUE * 0.15);
  applyAngularPhysics(r.rCalf,  keys.p ? -TORQUE :  TORQUE * 0.1);

  // Arms swing opposite to legs naturally
  applyAngularPhysics(r.lArm,     keys.o ?  TORQUE * 0.4 : -TORQUE * 0.1);
  applyAngularPhysics(r.rArm,     keys.q ? -TORQUE * 0.4 :  TORQUE * 0.1);
  applyAngularPhysics(r.lForearm, 0);
  applyAngularPhysics(r.rForearm, 0);

  // Hip dynamics
  r.hipVY += GRAVITY;
  r.hipX += r.hipVX;
  r.hipY += r.hipVY;

  // Air resistance
  r.hipVX *= 0.99;

  updateSegmentPositions();
  groundCollision();

  // Keep runner above ground
  if (r.hipY > GROUND_Y - 5) r.hipY = GROUND_Y - 5;

  // Update camera
  cameraX = Math.max(0, r.hipX - 200);

  // Distance
  distance = Math.max(0, (r.hipX - 200) / 60);

  // Check fallen
  if (checkFallen()) {
    fallTimer--;
    if (fallTimer <= 0) {
      gameState = 'fallen';
    }
  } else {
    fallTimer = 60;
  }
}

// --- Drawing ---
function drawGround() {
  // Track
  ctx.fillStyle = '#2c3e50';
  ctx.fillRect(0, GROUND_Y, W, H - GROUND_Y);

  // Lane lines
  ctx.strokeStyle = '#fff';
  ctx.lineWidth = 2;
  ctx.setLineDash([20, 30]);
  ctx.beginPath();
  ctx.moveTo(0, GROUND_Y);
  ctx.lineTo(W, GROUND_Y);
  ctx.stroke();
  ctx.setLineDash([]);

  // Distance markers
  ctx.fillStyle = '#aaa';
  ctx.font = '11px Courier New';
  for (let m = 0; m < 200; m++) {
    let wx = 200 + m * 60; // world x for each meter
    let sx = wx - cameraX;
    if (sx < -10 || sx > W + 10) continue;
    ctx.fillText(m + 'm', sx - 8, GROUND_Y + 18);
    ctx.strokeStyle = '#555';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(sx, GROUND_Y);
    ctx.lineTo(sx, GROUND_Y + 8);
    ctx.stroke();
  }
}

function drawRunner() {
  const r = runner;
  const ox = -cameraX;

  ctx.save();
  ctx.translate(ox, 0);

  // Draw back leg first (behind body)
  r.rThigh.draw(10);
  r.rCalf.draw(9);

  // Torso
  r.torso.draw(12);

  // Back arm
  r.rArm.draw(7);
  r.rForearm.draw(6);

  // Front leg
  r.lThigh.draw(10);
  r.lCalf.draw(9);

  // Front arm
  r.lArm.draw(7);
  r.lForearm.draw(6);

  // Head
  let shoulder = r.torso.tip();
  ctx.fillStyle = '#f5cba7';
  ctx.strokeStyle = '#d4a574';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.arc(shoulder.x, shoulder.y - HEAD_R, HEAD_R, 0, Math.PI * 2);
  ctx.fill();
  ctx.stroke();

  // Eyes (direction indicator)
  ctx.fillStyle = '#333';
  ctx.beginPath();
  ctx.arc(shoulder.x + 5, shoulder.y - HEAD_R - 2, 3, 0, Math.PI * 2);
  ctx.fill();

  // Foot contact indicators
  if (r.lFootOnGround) {
    let lf = r.lCalf.tip();
    ctx.fillStyle = 'rgba(78,205,196,0.4)';
    ctx.beginPath();
    ctx.ellipse(lf.x, GROUND_Y, 15, 5, 0, 0, Math.PI * 2);
    ctx.fill();
  }
  if (r.rFootOnGround) {
    let rf = r.rCalf.tip();
    ctx.fillStyle = 'rgba(255,107,107,0.4)';
    ctx.beginPath();
    ctx.ellipse(rf.x, GROUND_Y, 15, 5, 0, 0, Math.PI * 2);
    ctx.fill();
  }

  ctx.restore();
}

function drawStartLine() {
  const sx = 200 - cameraX;
  ctx.strokeStyle = '#e94560';
  ctx.lineWidth = 3;
  ctx.setLineDash([5, 5]);
  ctx.beginPath();
  ctx.moveTo(sx, GROUND_Y - 80);
  ctx.lineTo(sx, GROUND_Y);
  ctx.stroke();
  ctx.setLineDash([]);
  ctx.fillStyle = '#e94560';
  ctx.font = '12px Courier New';
  ctx.fillText('START', sx - 18, GROUND_Y - 85);
}

function render() {
  ctx.clearRect(0, 0, W, H);

  // Sky gradient
  let grad = ctx.createLinearGradient(0, 0, 0, GROUND_Y);
  grad.addColorStop(0, '#0d1b2a');
  grad.addColorStop(1, '#1b3a5c');
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, W, GROUND_Y);

  drawGround();
  drawStartLine();
  drawRunner();

  // Overlay for fallen
  if (gameState === 'fallen') {
    ctx.fillStyle = 'rgba(0,0,0,0.5)';
    ctx.fillRect(0, 0, W, H);
  }
}

function updateUI() {
  document.getElementById('distance').textContent = distance.toFixed(1) + ' m';
  document.getElementById('keyQ').className = 'key' + (keys.q ? ' active' : '');
  document.getElementById('keyW').className = 'key' + (keys.w ? ' active' : '');
  document.getElementById('keyO').className = 'key' + (keys.o ? ' active' : '');
  document.getElementById('keyP').className = 'key' + (keys.p ? ' active' : '');
}

function showMessage(title, sub) {
  const m = document.getElementById('message');
  m.innerHTML = `<h2>${title}</h2><p>${sub}</p>`;
  m.style.display = 'block';
}

function hideMessage() {
  document.getElementById('message').style.display = 'none';
}

function startGame() {
  initRunner();
  keys = { q: false, w: false, o: false, p: false };
  cameraX = 0;
  distance = 0;
  fallen = false;
  fallTimer = 60;
  gameState = 'playing';
  hideMessage();
}

function loop() {
  update();
  render();
  updateUI();

  if (gameState === 'fallen') {
    showMessage('FELL DOWN', `Distance: ${distance.toFixed(1)}m — Press R to restart`);
  }

  requestAnimationFrame(loop);
}

// --- Input ---
document.addEventListener('keydown', e => {
  const k = e.key.toLowerCase();
  if (gameState === 'idle') {
    startGame();
    return;
  }
  if (k === 'r') { startGame(); return; }
  if (k === 'q') keys.q = true;
  if (k === 'w') keys.w = true;
  if (k === 'o') keys.o = true;
  if (k === 'p') keys.p = true;
  e.preventDefault();
});

document.addEventListener('keyup', e => {
  const k = e.key.toLowerCase();
  if (k === 'q') keys.q = false;
  if (k === 'w') keys.w = false;
  if (k === 'o') keys.o = false;
  if (k === 'p') keys.p = false;
});

// --- Init ---
gameState = 'idle';
keys = { q: false, w: false, o: false, p: false };
cameraX = 0;
distance = 0;
fallTimer = 60;
initRunner();
updateSegmentPositions();
showMessage('QWOP', 'Press any key to start');
loop();
