/**
 * skeleton3d.js  —  Full-Body Gait Skeleton (Three.js r128)
 * ──────────────────────────────────────────────────────────
 * Renders a complete human skeleton: head, neck, spine, ribcage,
 * shoulders, upper/lower arms, hands, pelvis, and both legs.
 *
 * Sensor-driven segments (BNO055):
 *   S0 Pelvis   S1 L Thigh   S2 R Thigh
 *   S3 L Calf   S4 R Calf
 *   S5 L Foot   S6 R Foot
 *
 * Upper body (torso, arms, head) is static but parented to the
 * pelvis group, so it follows pelvis rotation naturally.
 *
 * Interaction: drag to orbit, scroll to zoom, touch supported.
 */

class GaitSkeleton {
  constructor(containerId) {
    this.container = document.getElementById(containerId);
    if (!this.container) return;

    this._initScene();
    this._buildFullBody();
    this._addLighting();
    this._addFloor();
    this._startRenderLoop();
    this._handleResize();
  }

  // ═══════════════════════════════════════════════════════════
  //  Scene Initialisation
  // ═══════════════════════════════════════════════════════════
  _initScene() {
    const w = this.container.clientWidth  || 300;
    const h = this.container.clientHeight || 400;

    this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.setSize(w, h);
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type    = THREE.PCFSoftShadowMap;
    this.container.appendChild(this.renderer.domElement);

    this.scene = new THREE.Scene();
    this.scene.fog = new THREE.FogExp2(0x070B14, 0.06);

    this.camera = new THREE.PerspectiveCamera(45, w / h, 0.05, 60);
    this.camera.position.set(0, 1.1, 4.0);
    this.camera.lookAt(0, 0.9, 0);

    // Orbit state
    this._drag  = { active: false, lastX: 0, lastY: 0 };
    this._orbit = { azimuth: 0, elevation: 0.04, radius: 4.0 };
    this._setupOrbitControls();
  }

  // ═══════════════════════════════════════════════════════════
  //  Body Dimensions  (approximate adult, metres)
  // ═══════════════════════════════════════════════════════════
  get DIM() {
    return {
      // Lower body
      thigh:      0.44,
      calf:       0.41,
      footLen:    0.20,
      footH:      0.05,
      pelvisH:    0.14,
      pelvisHW:   0.17,   // half-width of pelvis bar
      // Upper body
      lumbar:     0.14,   // lower spine
      thorax:     0.24,   // upper spine / ribcage height
      thoraxHW:   0.15,   // half-width of ribcage bar (shoulders)
      neck:       0.09,
      headR:      0.105,
      shoulderHW: 0.19,   // half-width to shoulder joint
      upperArm:   0.29,
      lowerArm:   0.25,
      handR:      0.045,
      // Radii for cylinders / spheres
      boneR:      0.022,
      jointR:     0.038,
      spineR:     0.028,
    };
  }

  // ═══════════════════════════════════════════════════════════
  //  Materials
  // ═══════════════════════════════════════════════════════════
  _mat(hex, emissiveIntensity = 0.1, shininess = 60) {
    return new THREE.MeshPhongMaterial({
      color: hex, emissive: hex,
      emissiveIntensity, shininess,
    });
  }
  _jointMat(hex) {
    return new THREE.MeshPhongMaterial({
      color: hex, emissive: hex,
      emissiveIntensity: 0.30, shininess: 100,
    });
  }
  _ghostMat(hex) {
    return new THREE.MeshPhongMaterial({
      color: hex, emissive: hex, emissiveIntensity: 0.06,
      transparent: true, opacity: 0.55, shininess: 30,
    });
  }

  // ═══════════════════════════════════════════════════════════
  //  Geometry Primitives
  // ═══════════════════════════════════════════════════════════
  _cyl(length, mat, rTop, rBot) {
    const r1 = rTop ?? this.DIM.boneR;
    const r2 = rBot ?? r1 * 0.88;
    const geo = new THREE.CylinderGeometry(r1, r2, length, 10);
    const m = new THREE.Mesh(geo, mat);
    m.castShadow = true;
    return m;
  }
  _sphere(r, mat) {
    const geo = new THREE.SphereGeometry(r, 14, 10);
    const m = new THREE.Mesh(geo, mat);
    m.castShadow = true;
    return m;
  }
  _box(w, h, d, mat) {
    const geo = new THREE.BoxGeometry(w, h, d);
    const m = new THREE.Mesh(geo, mat);
    m.castShadow = true;
    return m;
  }

  // Helper: add a cylinder segment along Y between two points within a group
  _addBone(group, length, yOffset, mat, rTop, rBot) {
    const b = this._cyl(length, mat, rTop, rBot);
    b.position.y = yOffset;
    group.add(b);
    return b;
  }

  // Helper: add a sphere joint at a position within a group
  _addJoint(group, x, y, z, r, mat) {
    const j = this._sphere(r, mat);
    j.position.set(x, y, z);
    group.add(j);
    return j;
  }

  // ═══════════════════════════════════════════════════════════
  //  Build Full Skeleton
  // ═══════════════════════════════════════════════════════════
  _buildFullBody() {
    const D = this.DIM;

    // ── Colour palette ───────────────────────────────────────
    const C = {
      // Sensor-driven segments
      pelvisMesh: 0x7B8FA8,
      legBone:    0x4FC3F7,
      calfBone:   0x29B6F6,
      foot:       0xFF8A65,
      // Static upper body
      spine:      0x78909C,
      thorax:     0x546E7A,
      arm:        0x607D8B,
      hand:       0x78909C,
      head:       0x90A4AE,
      // Joints
      hipJt:      0x00E5AA,
      kneeJt:     0x26C6DA,
      ankleJt:    0xFFA726,
      shoulderJt: 0x66BB6A,
      elbowJt:    0x81C784,
      wristJt:    0xA5D6A7,
      neckJt:     0xB0BEC5,
    };

    // ── Root: pelvis group ────────────────────────────────────
    // Y-position: total leg height above floor
    const floorY = 0.0;
    const pelvisY = floorY + D.calf + D.thigh;

    this.pelvisGroup = new THREE.Group();
    this.pelvisGroup.position.set(0, pelvisY, 0);
    this.scene.add(this.pelvisGroup);

    // Pelvis bar mesh
    const pelvisBar = this._box(D.pelvisHW * 2, D.pelvisH, 0.11, this._mat(C.pelvisMesh, 0.12));
    this.pelvisGroup.add(pelvisBar);

    // Pelvis hip joints (left / right)
    this._addJoint(this.pelvisGroup, -D.pelvisHW, 0, 0, D.jointR * 1.1, this._jointMat(C.hipJt));
    this._addJoint(this.pelvisGroup,  D.pelvisHW, 0, 0, D.jointR * 1.1, this._jointMat(C.hipJt));

    // ── Upper Body (spine → head) — parented to pelvisGroup ──
    this._buildUpperBody(D, C);

    // ── Left Leg ──────────────────────────────────────────────
    this.lLegGroup  = this._buildLeg(D, C, 'L');
    // ── Right Leg ─────────────────────────────────────────────
    this.rLegGroup  = this._buildLeg(D, C, 'R');
  }

  _buildUpperBody(D, C) {
    // Lumbar spine (lower back)
    this.lumbarGroup = new THREE.Group();
    this.lumbarGroup.position.set(0, D.pelvisH * 0.5 + D.lumbar * 0.5, 0);
    const lumbarBone = this._cyl(D.lumbar, this._mat(C.spine, 0.1), D.spineR, D.spineR * 1.1);
    this.lumbarGroup.add(lumbarBone);
    this.pelvisGroup.add(this.lumbarGroup);

    // Thoracic spine + ribcage block
    this.thoraxGroup = new THREE.Group();
    this.thoraxGroup.position.set(0, D.lumbar, 0);
    this.lumbarGroup.add(this.thoraxGroup);

    // Spine cylinder through thorax
    const thoraxSpine = this._cyl(D.thorax, this._mat(C.spine, 0.1), D.spineR * 0.9, D.spineR);
    thoraxSpine.position.y = D.thorax * 0.5;
    this.thoraxGroup.add(thoraxSpine);

    // Ribcage silhouette (ghost box)
    const ribcage = this._box(D.thoraxHW * 2.6, D.thorax * 0.9, 0.16, this._ghostMat(C.thorax));
    ribcage.position.y = D.thorax * 0.45;
    this.thoraxGroup.add(ribcage);

    // Shoulder bar
    const shoulderBar = this._box(D.shoulderHW * 2, 0.05, 0.09, this._mat(C.thorax, 0.1));
    shoulderBar.position.y = D.thorax;
    this.thoraxGroup.add(shoulderBar);

    // Shoulder joints
    this._addJoint(this.thoraxGroup, -D.shoulderHW, D.thorax, 0, D.jointR, this._jointMat(C.shoulderJt));
    this._addJoint(this.thoraxGroup,  D.shoulderHW, D.thorax, 0, D.jointR, this._jointMat(C.shoulderJt));

    // ── Left Arm ─────────────────────────────────────────────
    this._buildArm(D, C, 'L');
    // ── Right Arm ────────────────────────────────────────────
    this._buildArm(D, C, 'R');

    // Neck
    this.neckGroup = new THREE.Group();
    this.neckGroup.position.set(0, D.thorax, 0);
    this.thoraxGroup.add(this.neckGroup);
    const neckBone = this._cyl(D.neck, this._mat(C.spine, 0.1), D.spineR * 0.85, D.spineR * 0.9);
    neckBone.position.y = D.neck * 0.5;
    this.neckGroup.add(neckBone);
    this._addJoint(this.neckGroup, 0, 0, 0, D.jointR * 0.8, this._jointMat(C.neckJt));

    // Head
    this.headGroup = new THREE.Group();
    this.headGroup.position.set(0, D.neck, 0);
    this.neckGroup.add(this.headGroup);
    const headSphere = this._sphere(D.headR, this._mat(C.head, 0.08, 30));
    headSphere.position.y = D.headR;
    this.headGroup.add(headSphere);
    // Eye dots
    const eyeGeo = new THREE.SphereGeometry(0.014, 6, 4);
    const eyeMat = new THREE.MeshPhongMaterial({ color: 0x4FC3F7, emissive: 0x4FC3F7, emissiveIntensity: 0.6 });
    [-0.038, 0.038].forEach(x => {
      const eye = new THREE.Mesh(eyeGeo, eyeMat);
      eye.position.set(x, D.headR * 0.9, D.headR * 0.85);
      this.headGroup.add(eye);
    });
  }

  _buildArm(D, C, side) {
    const sign = side === 'L' ? -1 : 1;
    const armMat   = this._mat(C.arm, 0.08);
    const elbowMat = this._jointMat(C.elbowJt);
    const wristMat = this._jointMat(C.wristJt);
    const handMat  = this._mat(C.hand, 0.1);

    // Upper arm group — hangs from shoulder
    const upperArmGroup = new THREE.Group();
    upperArmGroup.position.set(sign * D.shoulderHW, D.thorax, 0);
    // Slight natural droop: arms hang down and slightly forward
    upperArmGroup.rotation.z = sign * 0.12;   // slight outward lean
    upperArmGroup.rotation.x = 0.08;          // slight forward
    this.thoraxGroup.add(upperArmGroup);

    const upperArm = this._cyl(D.upperArm, armMat, D.boneR * 1.1, D.boneR);
    upperArm.position.y = -D.upperArm * 0.5;
    upperArmGroup.add(upperArm);

    // Elbow joint
    const elbowGroup = new THREE.Group();
    elbowGroup.position.set(0, -D.upperArm, 0);
    upperArmGroup.add(elbowGroup);
    this._addJoint(elbowGroup, 0, 0, 0, D.jointR * 0.85, elbowMat);

    // Slight bend at elbow (natural resting)
    elbowGroup.rotation.x = -0.25;

    // Lower arm
    const lowerArm = this._cyl(D.lowerArm, armMat, D.boneR, D.boneR * 0.85);
    lowerArm.position.y = -D.lowerArm * 0.5;
    elbowGroup.add(lowerArm);

    // Wrist joint
    const wristGroup = new THREE.Group();
    wristGroup.position.set(0, -D.lowerArm, 0);
    elbowGroup.add(wristGroup);
    this._addJoint(wristGroup, 0, 0, 0, D.jointR * 0.7, wristMat);

    // Hand
    const handSphere = this._sphere(D.handR, handMat);
    handSphere.position.y = -D.handR;
    wristGroup.add(handSphere);
  }

  _buildLeg(D, C, side) {
    const sign  = side === 'L' ? -1 : 1;
    const thighMat = this._mat(C.legBone, 0.14);
    const calfMat  = this._mat(C.calfBone, 0.12);
    const footMat  = this._mat(C.foot, 0.14);
    const kneeJMat  = this._jointMat(C.kneeJt);
    const ankleJMat = this._jointMat(C.ankleJt);

    // ── Hip pivot (child of pelvisGroup) ─────────────────────
    const hipPivot = new THREE.Group();
    hipPivot.position.set(sign * D.pelvisHW, 0, 0);
    this.pelvisGroup.add(hipPivot);

    // ── Thigh group (sensor-driven rotation applied here) ────
    const thighGroup = new THREE.Group();
    hipPivot.add(thighGroup);

    const thighBone = this._cyl(D.thigh, thighMat, D.boneR * 1.15, D.boneR * 0.95);
    thighBone.position.y = -D.thigh * 0.5;
    thighGroup.add(thighBone);

    // ── Knee pivot ───────────────────────────────────────────
    const kneePivot = new THREE.Group();
    kneePivot.position.set(0, -D.thigh, 0);
    thighGroup.add(kneePivot);
    this._addJoint(kneePivot, 0, 0, 0, D.jointR, kneeJMat);

    // ── Calf group ────────────────────────────────────────────
    const calfGroup = new THREE.Group();
    kneePivot.add(calfGroup);

    const calfBone = this._cyl(D.calf, calfMat, D.boneR * 0.95, D.boneR * 0.75);
    calfBone.position.y = -D.calf * 0.5;
    calfGroup.add(calfBone);

    // ── Ankle pivot ───────────────────────────────────────────
    const anklePivot = new THREE.Group();
    anklePivot.position.set(0, -D.calf, 0);
    calfGroup.add(anklePivot);
    this._addJoint(anklePivot, 0, 0, 0, D.jointR * 0.85, ankleJMat);

    // ── Foot group ────────────────────────────────────────────
    const footGroup = new THREE.Group();
    anklePivot.add(footGroup);

    const footBox = this._box(D.footLen * 0.42, D.footH, D.footLen, footMat);
    footBox.position.set(0, -D.footH * 0.5, D.footLen * 0.28);
    footGroup.add(footBox);

    // Toe cap
    const toeCap = this._sphere(D.footH * 0.7, footMat);
    toeCap.position.set(0, -D.footH * 0.5, D.footLen * 0.78);
    footGroup.add(toeCap);

    // Heel
    const heel = this._sphere(D.footH * 0.65, this._mat(C.foot, 0.1));
    heel.position.set(0, -D.footH * 0.5, -D.footLen * 0.22);
    footGroup.add(heel);

    // Store refs for quaternion updates
    if (side === 'L') {
      this.lHipPivot   = hipPivot;
      this.lThighGroup = thighGroup;
      this.lKneePivot  = kneePivot;
      this.lCalfGroup  = calfGroup;
      this.lAnklePivot = anklePivot;
      this.lFootGroup  = footGroup;
    } else {
      this.rHipPivot   = hipPivot;
      this.rThighGroup = thighGroup;
      this.rKneePivot  = kneePivot;
      this.rCalfGroup  = calfGroup;
      this.rAnklePivot = anklePivot;
      this.rFootGroup  = footGroup;
    }
  }

  // ═══════════════════════════════════════════════════════════
  //  Update from Sensor Quaternions
  // ═══════════════════════════════════════════════════════════
  /**
   * @param {Object} quats  { "0":[w,x,y,z], "1":[...], ... }
   *
   * Strategy: convert each sensor's world quaternion into a
   * local rotation relative to its parent's world quaternion.
   */
  updateFromQuaternions(quats) {
    if (!quats) return;

    // ── Per-sensor axis corrections ──────────────────────────
    // BNO055 [w, x, y, z] → Three.js Quaternion(x, y, z, w)
    // with axis remapping based on physical sensor mounting.
    //
    // S0  Pelvis:      X=left,  Y=up,      Z=forward  → negate qx
    // S1–S4 Thigh/Calf: X=right, Y=down,    Z=forward  → negate qy
    // S5–S6 Feet:      X=right, Y=forward,  Z=up       → swap qy↔qz, negate qy

    const pelvisQ = (raw) => {
      if (!raw || raw.length < 4) return null;
      return new THREE.Quaternion(-raw[1], raw[2], -raw[3], raw[0]);
    };
    const limbQ = (raw) => {
      if (!raw || raw.length < 4) return null;
      return new THREE.Quaternion(raw[1], -raw[2], raw[3], raw[0]);
    };
    const footQ = (raw) => {
      if (!raw || raw.length < 4) return null;
      return new THREE.Quaternion(raw[1], raw[3], -raw[2], raw[0]);
    };

    const q0 = pelvisQ(quats['0']);
    const q1 = limbQ(quats['1']);
    const q2 = limbQ(quats['2']);
    const q3 = limbQ(quats['3']);
    const q4 = limbQ(quats['4']);
    const q5 = footQ(quats['5']);
    const q6 = footQ(quats['6']);

    // S0 — Pelvis: world rotation applied to root
    if (q0) {
      this.pelvisGroup.quaternion.copy(q0);
    }

    // Helper: get world quaternion of a Three.js object
    const worldQ = (obj) => {
      const wq = new THREE.Quaternion();
      obj.getWorldQuaternion(wq);
      return wq;
    };

    // S1 — L Thigh: q_local = q_parent_inv * q_sensor
    if (q1) {
      const qParent = worldQ(this.lHipPivot);
      this.lThighGroup.quaternion.copy(qParent.clone().invert().multiply(q1));
    }

    // S2 — R Thigh
    if (q2) {
      const qParent = worldQ(this.rHipPivot);
      this.rThighGroup.quaternion.copy(qParent.clone().invert().multiply(q2));
    }

    // S3 — L Calf
    if (q3) {
      const qParent = worldQ(this.lKneePivot);
      this.lCalfGroup.quaternion.copy(qParent.clone().invert().multiply(q3));
    }

    // S4 — R Calf
    if (q4) {
      const qParent = worldQ(this.rKneePivot);
      this.rCalfGroup.quaternion.copy(qParent.clone().invert().multiply(q4));
    }

    // S5 — L Foot
    if (q5) {
      const qParent = worldQ(this.lAnklePivot);
      this.lFootGroup.quaternion.copy(qParent.clone().invert().multiply(q5));
    }

    // S6 — R Foot
    if (q6) {
      const qParent = worldQ(this.rAnklePivot);
      this.rFootGroup.quaternion.copy(qParent.clone().invert().multiply(q6));
    }
  }

  // ═══════════════════════════════════════════════════════════
  //  Lighting
  // ═══════════════════════════════════════════════════════════
  _addLighting() {
    // Ambient — cool blue fill
    this.scene.add(new THREE.AmbientLight(0x253050, 1.4));

    // Key light — front-left, warm
    const key = new THREE.DirectionalLight(0x90C8FF, 2.2);
    key.position.set(2, 5, 3);
    key.castShadow = true;
    key.shadow.mapSize.width  = 1024;
    key.shadow.mapSize.height = 1024;
    key.shadow.camera.near = 0.5;
    key.shadow.camera.far  = 15;
    key.shadow.camera.left = key.shadow.camera.bottom = -3;
    key.shadow.camera.right = key.shadow.camera.top   =  3;
    this.scene.add(key);

    // Fill — right side teal
    const fill = new THREE.DirectionalLight(0x00E5AA, 0.5);
    fill.position.set(-3, 3, -1);
    this.scene.add(fill);

    // Rim — back glow
    const rim = new THREE.DirectionalLight(0x7B8FA8, 0.6);
    rim.position.set(0, 2, -4);
    this.scene.add(rim);

    // Under glow — subtle
    const under = new THREE.PointLight(0x1A3A5A, 0.8, 4);
    under.position.set(0, 0, 0);
    this.scene.add(under);
  }

  // ═══════════════════════════════════════════════════════════
  //  Floor
  // ═══════════════════════════════════════════════════════════
  _addFloor() {
    // Grid lines
    const grid = new THREE.GridHelper(5, 20, 0x1A2A4A, 0x0D1826);
    grid.position.y = 0;
    this.scene.add(grid);

    // Subtle reflective floor plane
    const planeGeo = new THREE.PlaneGeometry(5, 5);
    const planeMat = new THREE.MeshPhongMaterial({
      color: 0x0D1826, transparent: true, opacity: 0.35,
      shininess: 20, emissive: 0x050A14, emissiveIntensity: 0.5,
    });
    const plane = new THREE.Mesh(planeGeo, planeMat);
    plane.rotation.x = -Math.PI / 2;
    plane.receiveShadow = true;
    this.scene.add(plane);

    // Foot shadow circles
    const shadowGeo = new THREE.CircleGeometry(0.09, 12);
    const shadowMat = new THREE.MeshBasicMaterial({ color: 0x000000, transparent: true, opacity: 0.35 });
    this.lFootShadow = new THREE.Mesh(shadowGeo, shadowMat);
    this.lFootShadow.rotation.x = -Math.PI / 2;
    this.lFootShadow.position.set(-0.17, 0.002, 0);
    this.scene.add(this.lFootShadow);

    this.rFootShadow = new THREE.Mesh(shadowGeo.clone(), shadowMat.clone());
    this.rFootShadow.rotation.x = -Math.PI / 2;
    this.rFootShadow.position.set( 0.17, 0.002, 0);
    this.scene.add(this.rFootShadow);
  }

  // ═══════════════════════════════════════════════════════════
  //  Orbit Controls  (mouse + touch)
  // ═══════════════════════════════════════════════════════════
  _setupOrbitControls() {
    const el = this.renderer.domElement;

    // Mouse
    el.addEventListener('mousedown', e => {
      this._drag.active = true;
      this._drag.lastX  = e.clientX;
      this._drag.lastY  = e.clientY;
      e.preventDefault();
    });
    window.addEventListener('mouseup',   () => { this._drag.active = false; });
    window.addEventListener('mousemove', e => {
      if (!this._drag.active) return;
      const dx = e.clientX - this._drag.lastX;
      const dy = e.clientY - this._drag.lastY;
      this._orbit.azimuth   += dx * 0.006;
      this._orbit.elevation  = Math.max(-0.5, Math.min(1.0,
        this._orbit.elevation - dy * 0.005));
      this._drag.lastX = e.clientX;
      this._drag.lastY = e.clientY;
      this._updateCamera();
    });
    el.addEventListener('wheel', e => {
      this._orbit.radius = Math.max(1.5, Math.min(9,
        this._orbit.radius + e.deltaY * 0.006));
      this._updateCamera();
      e.preventDefault();
    }, { passive: false });

    // Touch
    let lastTouchDist = 0;
    el.addEventListener('touchstart', e => {
      if (e.touches.length === 1) {
        this._drag.active = true;
        this._drag.lastX  = e.touches[0].clientX;
        this._drag.lastY  = e.touches[0].clientY;
      } else if (e.touches.length === 2) {
        lastTouchDist = Math.hypot(
          e.touches[0].clientX - e.touches[1].clientX,
          e.touches[0].clientY - e.touches[1].clientY);
      }
      e.preventDefault();
    }, { passive: false });
    el.addEventListener('touchmove', e => {
      if (e.touches.length === 1 && this._drag.active) {
        const dx = e.touches[0].clientX - this._drag.lastX;
        const dy = e.touches[0].clientY - this._drag.lastY;
        this._orbit.azimuth   += dx * 0.006;
        this._orbit.elevation  = Math.max(-0.5, Math.min(1.0,
          this._orbit.elevation - dy * 0.005));
        this._drag.lastX = e.touches[0].clientX;
        this._drag.lastY = e.touches[0].clientY;
        this._updateCamera();
      } else if (e.touches.length === 2) {
        const dist = Math.hypot(
          e.touches[0].clientX - e.touches[1].clientX,
          e.touches[0].clientY - e.touches[1].clientY);
        this._orbit.radius = Math.max(1.5, Math.min(9,
          this._orbit.radius - (dist - lastTouchDist) * 0.01));
        lastTouchDist = dist;
        this._updateCamera();
      }
      e.preventDefault();
    }, { passive: false });
    el.addEventListener('touchend', () => { this._drag.active = false; });
  }

  _updateCamera() {
    const { azimuth, elevation, radius } = this._orbit;
    const cosEl = Math.cos(elevation);
    this.camera.position.set(
      radius * Math.sin(azimuth) * cosEl,
      0.9 + radius * Math.sin(elevation),
      radius * Math.cos(azimuth) * cosEl
    );
    this.camera.lookAt(0, 0.9, 0);
  }

  // ═══════════════════════════════════════════════════════════
  //  Render Loop
  // ═══════════════════════════════════════════════════════════
  _startRenderLoop() {
    const animate = () => {
      requestAnimationFrame(animate);
      this.renderer.render(this.scene, this.camera);
    };
    animate();
  }

  // ═══════════════════════════════════════════════════════════
  //  Resize Handler
  // ═══════════════════════════════════════════════════════════
  _handleResize() {
    const ro = new ResizeObserver(() => {
      const w = this.container.clientWidth;
      const h = this.container.clientHeight;
      if (w === 0 || h === 0) return;
      this.camera.aspect = w / h;
      this.camera.updateProjectionMatrix();
      this.renderer.setSize(w, h);
    });
    ro.observe(this.container);
  }
}
