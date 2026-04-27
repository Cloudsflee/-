import * as THREE from "./vendor/three/three.module.js";
import { OrbitControls } from "./vendor/three/jsm/controls/OrbitControls.js";
import { STLLoader } from "./vendor/three/jsm/loaders/STLLoader.js";

const DEG2RAD = Math.PI / 180;
const RAD2DEG = 180 / Math.PI;

function clamp(value, min, max) {
  return Math.min(max, Math.max(min, value));
}

function toFixed3(v) {
  return Number(v).toFixed(3);
}

function heatColor(t) {
  const x = clamp(t, 0, 1);
  const c = new THREE.Color();
  if (x < 0.33) {
    const k = x / 0.33;
    c.setRGB(0.18 + 0.24 * k, 0.45 + 0.4 * k, 0.85 - 0.25 * k);
  } else if (x < 0.66) {
    const k = (x - 0.33) / 0.33;
    c.setRGB(0.42 + 0.5 * k, 0.86 - 0.18 * k, 0.62 - 0.38 * k);
  } else {
    const k = (x - 0.66) / 0.34;
    c.setRGB(0.92, 0.68 - 0.5 * k, 0.24 - 0.12 * k);
  }
  return c;
}

class TeachingDemoApp {
  constructor() {
    this.config = null;
    this.jointDefs = new Map();
    this.jointNodes = new Map();
    this.jointContents = new Map();
    this.axisHelpers = new Map();
    this.jointAngles = {};
    this.jointUi = new Map();
    this.lessonItems = [];
    this.currentLessonIndex = 0;
    this.autoLessonTimer = null;
    this.motion = null;

    this.scene = null;
    this.camera = null;
    this.renderer = null;
    this.controls = null;
    this.gridHelper = null;
    this.robotFrame = null;
    this.rigRoot = null;
    this.modelOrigin = new THREE.Vector3();
    this.loader = new STLLoader();
    this.modelBaseCandidates = [];

    this.partRecords = [];
    this.feaRecords = [];
    this.fea = {
      enabled: false,
      running: true,
      load: 50,
      exaggeration: 120,
      maxStress: 0,
      maxDisp: 0,
      safetyFactor: 0,
      risk: "LOW"
    };
    this.feaHistory = [];
    this.lastHistoryPush = 0;
    this.lastFeaUpdate = 0;

    this.dom = {};
  }

  async init() {
    this.cacheDom();
    this.bindStaticUi();
    await this.loadConfig();
    this.initScene();
    await this.buildRobot();
    this.buildJointUi();
    this.buildLessonsUi();
    this.populateCalibrationUi();
    this.applyJointAngles();
    this.updateEefReadout();
    this.refreshFeaTexts();
    this.drawFeaChart();
    this.animate(0);
    this.log("Teaching demo initialized");
  }

  cacheDom() {
    this.dom.viewport = document.getElementById("viewport");
    this.dom.logs = document.getElementById("logs");
    this.dom.jointControls = document.getElementById("jointControls");
    this.dom.lessonList = document.getElementById("lessonList");
    this.dom.lessonSpeech = document.getElementById("lessonSpeech");
    this.dom.eefPos = document.getElementById("eefPos");
    this.dom.originText = document.getElementById("originText");
    this.dom.modeText = document.getElementById("modeText");
    this.dom.ikX = document.getElementById("ikX");
    this.dom.ikY = document.getElementById("ikY");
    this.dom.ikZ = document.getElementById("ikZ");
    this.dom.ikStatus = document.getElementById("ikStatus");
    this.dom.chart = document.getElementById("feaChart");
    this.dom.feaLoad = document.getElementById("feaLoad");
    this.dom.feaLoadText = document.getElementById("feaLoadText");
    this.dom.feaExaggeration = document.getElementById("feaExaggeration");
    this.dom.feaExaggerationText = document.getElementById("feaExaggerationText");
    this.dom.metricStress = document.getElementById("metricStress");
    this.dom.metricDisp = document.getElementById("metricDisp");
    this.dom.metricSf = document.getElementById("metricSf");
    this.dom.metricRisk = document.getElementById("metricRisk");
    this.dom.toggleAxes = document.getElementById("toggleAxes");
    this.dom.toggleGrid = document.getElementById("toggleGrid");

    this.dom.calibJoint = document.getElementById("calibJoint");
    this.dom.pivotX = document.getElementById("pivotX");
    this.dom.pivotY = document.getElementById("pivotY");
    this.dom.pivotZ = document.getElementById("pivotZ");
    this.dom.axisX = document.getElementById("axisX");
    this.dom.axisY = document.getElementById("axisY");
    this.dom.axisZ = document.getElementById("axisZ");

    this.dom.btnDemo = document.getElementById("btnDemo");
    this.dom.btnReset = document.getElementById("btnReset");
    this.dom.btnPrevLesson = document.getElementById("btnPrevLesson");
    this.dom.btnNextLesson = document.getElementById("btnNextLesson");
    this.dom.btnAutoLesson = document.getElementById("btnAutoLesson");
    this.dom.btnSolveIK = document.getElementById("btnSolveIK");
    this.dom.btnSolveFK = document.getElementById("btnSolveFK");
    this.dom.btnRunFea = document.getElementById("btnRunFea");
    this.dom.btnPauseFea = document.getElementById("btnPauseFea");
    this.dom.btnApplyFrame = document.getElementById("btnApplyFrame");
    this.dom.btnWriteSelectedJ = document.getElementById("btnWriteSelectedJ");
  }

  bindStaticUi() {
    this.dom.btnReset.addEventListener("click", () => this.resetPose());
    this.dom.btnDemo.addEventListener("click", () => this.runOneClickDemo());
    this.dom.btnPrevLesson.addEventListener("click", () => this.stepLesson(-1));
    this.dom.btnNextLesson.addEventListener("click", () => this.stepLesson(1));
    this.dom.btnAutoLesson.addEventListener("click", () => this.toggleAutoLesson());
    this.dom.btnSolveIK.addEventListener("click", () => this.solveIkFromUi());
    this.dom.btnSolveFK.addEventListener("click", () => this.solveFkToUi());
    this.dom.btnRunFea.addEventListener("click", () => this.runFea());
    this.dom.btnPauseFea.addEventListener("click", () => this.toggleFeaAnimation());

    this.dom.feaLoad.addEventListener("input", () => {
      this.fea.load = Number(this.dom.feaLoad.value);
      this.refreshFeaTexts();
      this.fea.enabled = true;
      this.updateFeaVisual(performance.now());
    });
    this.dom.feaExaggeration.addEventListener("input", () => {
      this.fea.exaggeration = Number(this.dom.feaExaggeration.value);
      this.refreshFeaTexts();
      this.fea.enabled = true;
      this.updateFeaVisual(performance.now());
    });

    this.dom.toggleAxes.addEventListener("change", () => {
      const visible = this.dom.toggleAxes.checked;
      for (const helper of this.axisHelpers.values()) {
        helper.visible = visible;
      }
    });
    this.dom.toggleGrid.addEventListener("change", () => {
      if (this.gridHelper) {
        this.gridHelper.visible = this.dom.toggleGrid.checked;
      }
    });

    this.dom.calibJoint.addEventListener("change", () => this.syncCalibrationInputs());
    this.dom.btnApplyFrame.addEventListener("click", () => this.applyCalibration());
    this.dom.btnWriteSelectedJ.addEventListener("click", () => this.writeSelectedJoint());

    window.addEventListener("resize", () => this.onResize());
  }

  async loadConfig() {
    const url = `./joints.json?v=20260424-teach4`;
    const res = await fetch(url, { cache: "no-store" });
    if (!res.ok) {
      throw new Error(`Failed to load joints.json (${res.status})`);
    }
    this.config = await res.json();
    this.modelBaseCandidates = this.computeModelBaseCandidates();
    this.updateOriginText();
    this.log("Config loaded", {
      joints: this.config.joints.length,
      parts: this.config.parts.length,
      modelBaseCandidates: this.modelBaseCandidates
    });
  }

  computeModelBaseCandidates() {
    const seen = new Set();
    const result = [];
    const push = (value) => {
      if (typeof value !== "string") {
        return;
      }
      let path = value.trim();
      if (!path) {
        return;
      }
      if (!path.endsWith("/")) {
        path += "/";
      }
      if (seen.has(path)) {
        return;
      }
      seen.add(path);
      result.push(path);
    };

    if (Array.isArray(this.config?.modelBasePathCandidates)) {
      for (const candidate of this.config.modelBasePathCandidates) {
        push(candidate);
      }
    }

    push(this.config?.modelBasePath);
    push("./models/raw/");
    push("../models/raw/");
    push("/models/raw/");
    push("/web/models/raw/");
    push("/teach_front/web/models/raw/");
    return result;
  }

  initScene() {
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0xe8f0f8);
    this.scene.fog = new THREE.Fog(0xe8f0f8, 700, 1800);

    this.camera = new THREE.PerspectiveCamera(
      45,
      this.dom.viewport.clientWidth / this.dom.viewport.clientHeight,
      0.1,
      6000
    );
    this.camera.position.set(280, 250, 430);

    this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.setSize(this.dom.viewport.clientWidth, this.dom.viewport.clientHeight);
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.dom.viewport.appendChild(this.renderer.domElement);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.target.set(100, 140, 120);

    this.gridHelper = new THREE.GridHelper(900, 30, 0x5b7ea1, 0xbecfe2);
    this.gridHelper.position.y = -2;
    this.scene.add(this.gridHelper);

    const worldAxes = new THREE.AxesHelper(140);
    this.scene.add(worldAxes);

    const hemi = new THREE.HemisphereLight(0xffffff, 0x9fb6cf, 0.7);
    this.scene.add(hemi);

    const key = new THREE.DirectionalLight(0xffffff, 0.95);
    key.position.set(300, 420, 240);
    key.castShadow = true;
    key.shadow.mapSize.set(2048, 2048);
    key.shadow.camera.near = 50;
    key.shadow.camera.far = 1200;
    key.shadow.camera.left = -450;
    key.shadow.camera.right = 450;
    key.shadow.camera.top = 450;
    key.shadow.camera.bottom = -450;
    this.scene.add(key);

    const fill = new THREE.DirectionalLight(0xb8ddff, 0.5);
    fill.position.set(-280, 190, -220);
    this.scene.add(fill);
  }

  async buildRobot() {
    this.disposeRobot();
    this.modelOrigin.copy(this.computeModelOrigin());

    this.robotFrame = new THREE.Group();
    this.robotFrame.position.copy(this.modelOrigin).multiplyScalar(-1);
    this.scene.add(this.robotFrame);

    this.rigRoot = new THREE.Group();
    this.robotFrame.add(this.rigRoot);

    for (const rawDef of this.config.joints) {
      const def = this.normalizeJoint(rawDef);
      this.jointDefs.set(def.name, def);
      this.jointAngles[def.name] = def.defaultDeg;

      const parentContent = def.parent ? this.jointContents.get(def.parent) : this.rigRoot;
      if (!parentContent) {
        this.log("Joint parent missing", { joint: def.name, parent: def.parent });
        continue;
      }

      const pivot = new THREE.Vector3().fromArray(def.pivot).sub(this.modelOrigin);
      const node = new THREE.Group();
      node.name = `${def.name}_node`;
      node.position.copy(pivot);
      parentContent.add(node);

      const content = new THREE.Group();
      content.name = `${def.name}_content`;
      content.position.copy(pivot).multiplyScalar(-1);
      node.add(content);

      const axisHelper = this.createAxisHelper(def.axis);
      axisHelper.visible = this.dom.toggleAxes.checked;
      node.add(axisHelper);

      this.jointNodes.set(def.name, node);
      this.jointContents.set(def.name, content);
      this.axisHelpers.set(def.name, axisHelper);
    }

    const targetGroups = new Map();
    targetGroups.set("base", this.rigRoot);
    for (const def of this.jointDefs.values()) {
      targetGroups.set(def.target, this.jointContents.get(def.name));
    }

    const loadJobs = [];
    for (const part of this.config.parts) {
      for (const file of part.files) {
        loadJobs.push(this.loadPartMesh(part, file, targetGroups));
      }
    }
    await Promise.all(loadJobs);
    this.validateBaseParts();
    this.fitCameraToRobot();
  }

  normalizeJoint(raw) {
    const axis = Array.isArray(raw.axis) ? raw.axis : [0, 1, 0];
    const axisVec = new THREE.Vector3(axis[0], axis[1], axis[2]);
    if (axisVec.lengthSq() < 1e-8) {
      axisVec.set(0, 1, 0);
    } else {
      axisVec.normalize();
    }
    return {
      name: raw.name,
      target: raw.target,
      parent: raw.parent || null,
      pivot: raw.pivot.slice(0, 3),
      axis: axisVec,
      minDeg: Number(raw.minDeg),
      maxDeg: Number(raw.maxDeg),
      defaultDeg: Number(raw.defaultDeg ?? 0),
      rawRef: raw
    };
  }

  computeModelOrigin() {
    const originName = this.config.originJoint || "J1";
    const originDef = this.config.joints.find((j) => j.name === originName) || this.config.joints[0];
    const pivot = Array.isArray(originDef?.pivot) ? originDef.pivot : [0, 0, 0];
    const px = Number(pivot[0]) || 0;
    const py = Number(pivot[1]) || 0;
    const pz = Number(pivot[2]) || 0;
    const mode = String(this.config.originMode || "j1_ground").toLowerCase();

    if (mode === "j1_pivot") {
      return new THREE.Vector3(px, py, pz);
    }
    if (mode === "custom" && Array.isArray(this.config.origin) && this.config.origin.length >= 3) {
      return new THREE.Vector3(
        Number(this.config.origin[0]) || 0,
        Number(this.config.origin[1]) || 0,
        Number(this.config.origin[2]) || 0
      );
    }
    return new THREE.Vector3(px, 0, pz);
  }

  updateOriginText() {
    if (!this.dom.originText) {
      return;
    }
    const mode = String(this.config?.originMode || "j1_ground").toLowerCase();
    if (mode === "j1_pivot") {
      this.dom.originText.textContent = "原点 = J1旋转轴心";
      return;
    }
    if (mode === "custom") {
      this.dom.originText.textContent = "原点 = 自定义坐标原点";
      return;
    }
    this.dom.originText.textContent = "原点 = J1轴线与地面交点";
  }

  validateBaseParts() {
    const fixed = this.partRecords.find((r) => String(r.mesh?.name || "").toLowerCase() === "base_fixed.stl");
    const rotary = this.partRecords.find((r) => String(r.mesh?.name || "").toLowerCase() === "base_rotary.stl");
    if (!fixed || !rotary) {
      this.log("Base part check", "base_fixed or base_rotary missing");
      return;
    }
    const fs = new THREE.Box3().setFromObject(fixed.mesh).getSize(new THREE.Vector3());
    const rs = new THREE.Box3().setFromObject(rotary.mesh).getSize(new THREE.Vector3());
    const similar =
      Math.abs(fs.x - rs.x) < 0.8 &&
      Math.abs(fs.y - rs.y) < 0.8 &&
      Math.abs(fs.z - rs.z) < 0.8;
    if (similar) {
      this.log("Warning: base_fixed and base_rotary look identical");
    } else {
      this.log("Base parts verified distinct", {
        baseFixed: [toFixed3(fs.x), toFixed3(fs.y), toFixed3(fs.z)],
        baseRotary: [toFixed3(rs.x), toFixed3(rs.y), toFixed3(rs.z)]
      });
    }
  }

  createAxisHelper(axisVec) {
    const group = new THREE.Group();
    const mat = new THREE.LineBasicMaterial({ color: 0x1d4f84 });
    const geom = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(0, -85, 0),
      new THREE.Vector3(0, 140, 0)
    ]);
    const line = new THREE.Line(geom, mat);
    line.name = "axisLine";
    group.add(line);

    const cone = new THREE.Mesh(
      new THREE.ConeGeometry(4.2, 14, 10),
      new THREE.MeshBasicMaterial({ color: 0x1d4f84 })
    );
    cone.position.y = 140;
    cone.name = "axisCone";
    group.add(cone);

    const dot = new THREE.Mesh(
      new THREE.SphereGeometry(4, 12, 12),
      new THREE.MeshBasicMaterial({ color: 0xe8590c })
    );
    dot.name = "axisPivot";
    group.add(dot);

    group.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), axisVec.clone().normalize());
    return group;
  }

  async loadPartMesh(part, file, targetGroups) {
    const parent = targetGroups.get(part.target);
    if (!parent) {
      this.log("Target group missing", { part: part.name, target: part.target });
      return;
    }
    const assetVersion = String(this.config.assetVersion || "20260424-teach4");
    const baseCandidates =
      Array.isArray(this.modelBaseCandidates) && this.modelBaseCandidates.length > 0
        ? this.modelBaseCandidates
        : ["./models/raw/"];
    const failures = [];

    for (const basePath of baseCandidates) {
      const url = `${basePath}${file}?v=${encodeURIComponent(assetVersion)}`;
      try {
        const geometry = await this.loader.loadAsync(encodeURI(url));
        geometry.computeVertexNormals();

        const material = new THREE.MeshStandardMaterial({
          color: new THREE.Color(part.color || "#9aa9ba"),
          metalness: 0.12,
          roughness: 0.56,
          vertexColors: true
        });
        const mesh = new THREE.Mesh(geometry, material);
        mesh.castShadow = true;
        mesh.receiveShadow = true;
        mesh.name = file;
        parent.add(mesh);

        const record = this.createPartRecord(mesh, part);
        this.partRecords.push(record);
        if (record.feaActive) {
          this.feaRecords.push(record);
        }
        return;
      } catch (err) {
        failures.push({ url, error: String(err) });
      }
    }

    this.log("STL load failed", { file, failures });
  }

  createPartRecord(mesh, part) {
    const posAttr = mesh.geometry.getAttribute("position");
    const norAttr = mesh.geometry.getAttribute("normal");
    const count = posAttr.count;

    const colors = new Float32Array(count * 3);
    const baseColor = new THREE.Color(part.color || "#9aa9ba");
    for (let i = 0; i < count; i += 1) {
      colors[i * 3] = baseColor.r;
      colors[i * 3 + 1] = baseColor.g;
      colors[i * 3 + 2] = baseColor.b;
    }
    mesh.geometry.setAttribute("color", new THREE.BufferAttribute(colors, 3));

    const bbox = new THREE.Box3().setFromBufferAttribute(posAttr);
    const center = new THREE.Vector3();
    const size = new THREE.Vector3();
    bbox.getCenter(center);
    bbox.getSize(size);

    const originalPos = Float32Array.from(posAttr.array);
    const normals = Float32Array.from(norAttr.array);
    const stressBasis = new Float32Array(count);
    const sx = Math.max(1e-6, size.x * 0.5);
    const sy = Math.max(1e-6, size.y);
    const sz = Math.max(1e-6, size.z * 0.5);
    for (let i = 0; i < count; i += 1) {
      const p = i * 3;
      const x = originalPos[p];
      const y = originalPos[p + 1];
      const z = originalPos[p + 2];
      const gy = (y - bbox.min.y) / sy;
      const gx = Math.abs((x - center.x) / sx);
      const gz = Math.abs((z - center.z) / sz);
      stressBasis[i] = clamp(0.2 + gy * 0.5 + gx * 0.15 + gz * 0.15, 0, 1);
    }

    const feaWeight = Number(part.feaWeight || 0);
    const feaActive =
      feaWeight > 0 &&
      /(link_bc|link_cd|link_c_axis|gripper_bracket|link_triangle)/i.test(mesh.name);

    return {
      mesh,
      part,
      baseColor,
      feaWeight,
      feaActive,
      originalPos,
      normals,
      stressBasis
    };
  }

  disposeRobot() {
    if (this.robotFrame) {
      this.scene.remove(this.robotFrame);
    }
    this.jointDefs.clear();
    this.jointNodes.clear();
    this.jointContents.clear();
    this.axisHelpers.clear();
    this.partRecords = [];
    this.feaRecords = [];
  }

  buildJointUi() {
    this.dom.jointControls.innerHTML = "";
    this.jointUi.clear();
    for (const def of this.config.joints) {
      const card = document.createElement("div");
      card.className = "joint-card";

      const head = document.createElement("div");
      head.className = "joint-head";

      const nameEl = document.createElement("span");
      nameEl.className = "joint-name";
      nameEl.textContent = `${def.name} 轴`;

      const valueEl = document.createElement("span");
      valueEl.className = "joint-value";
      valueEl.textContent = `${toFixed3(this.jointAngles[def.name] || 0)} deg`;

      head.append(nameEl, valueEl);

      const input = document.createElement("input");
      input.type = "range";
      input.min = String(def.minDeg);
      input.max = String(def.maxDeg);
      input.step = "0.1";
      input.value = String(def.defaultDeg ?? 0);
      input.addEventListener("input", () => {
        this.setJointAngle(def.name, Number(input.value), { mode: "手动拖动关节" });
      });

      card.append(head, input);
      this.dom.jointControls.appendChild(card);
      this.jointUi.set(def.name, { input, valueEl });
    }
  }

  buildLessonsUi() {
    this.dom.lessonList.innerHTML = "";
    this.lessonItems = [];
    (this.config.lessons || []).forEach((lesson, idx) => {
      const item = document.createElement("div");
      item.className = "lesson-item";
      item.innerHTML = `
        <p class="lesson-title">${lesson.id} · ${lesson.title}</p>
        <p class="lesson-sub">目标点: (${lesson.target.x}, ${lesson.target.y}, ${lesson.target.z})</p>
      `;
      item.addEventListener("click", () => this.applyLesson(idx));
      this.dom.lessonList.appendChild(item);
      this.lessonItems.push(item);
    });
    this.applyLesson(0, false);
  }

  applyLesson(index, animate = true) {
    const lessons = this.config.lessons || [];
    if (!lessons.length) {
      return;
    }
    const idx = ((index % lessons.length) + lessons.length) % lessons.length;
    this.currentLessonIndex = idx;
    const lesson = lessons[idx];

    for (let i = 0; i < this.lessonItems.length; i += 1) {
      this.lessonItems[i].classList.toggle("active", i === idx);
    }

    this.dom.lessonSpeech.textContent = lesson.speech;
    this.dom.ikX.value = lesson.target.x;
    this.dom.ikY.value = lesson.target.y;
    this.dom.ikZ.value = lesson.target.z;
    this.fea.load = Number(lesson.load);
    this.dom.feaLoad.value = String(this.fea.load);
    this.refreshFeaTexts();

    if (animate) {
      this.animateToAngles(lesson.angles, 900);
    } else {
      for (const [k, v] of Object.entries(lesson.angles)) {
        this.setJointAngle(k, Number(v), { syncUi: true, applyNow: false });
      }
      this.applyJointAngles();
      this.updateEefReadout();
    }
    this.dom.modeText.textContent = `教学流程 - ${lesson.title}`;
  }

  stepLesson(direction) {
    this.applyLesson(this.currentLessonIndex + direction);
  }

  toggleAutoLesson() {
    if (this.autoLessonTimer) {
      clearInterval(this.autoLessonTimer);
      this.autoLessonTimer = null;
      this.dom.btnAutoLesson.textContent = "自动播放";
      this.log("Auto lesson stopped");
      return;
    }
    this.applyLesson(this.currentLessonIndex + 1);
    this.autoLessonTimer = setInterval(() => {
      this.applyLesson(this.currentLessonIndex + 1);
    }, 3500);
    this.dom.btnAutoLesson.textContent = "停止自动播放";
    this.log("Auto lesson started");
  }

  runOneClickDemo() {
    this.dom.modeText.textContent = "一键教学演示";
    this.fea.enabled = true;
    this.fea.running = true;
    this.dom.feaLoad.value = "82";
    this.dom.feaExaggeration.value = "165";
    this.fea.load = 82;
    this.fea.exaggeration = 165;
    this.refreshFeaTexts();
    this.applyLesson(1);
    setTimeout(() => this.applyLesson(2), 1600);
    setTimeout(() => this.applyLesson(3), 3200);
    setTimeout(() => {
      this.solveIkFromUi();
      this.log("One-click demo sequence complete");
    }, 4700);
  }

  setJointAngle(name, value, options = {}) {
    const def = this.jointDefs.get(name);
    if (!def) {
      return;
    }
    const v = clamp(Number(value), def.minDeg, def.maxDeg);
    this.jointAngles[name] = v;

    const ui = this.jointUi.get(name);
    if (ui && options.syncUi !== false) {
      ui.input.value = String(v);
      ui.valueEl.textContent = `${toFixed3(v)} deg`;
    }

    if (options.applyNow !== false) {
      this.applyJointAngles();
      this.updateEefReadout();
    }
    if (options.mode) {
      this.dom.modeText.textContent = options.mode;
    }
  }

  resetPose() {
    for (const def of this.jointDefs.values()) {
      this.setJointAngle(def.name, def.defaultDeg, { syncUi: true, applyNow: false });
    }
    this.applyJointAngles();
    this.updateEefReadout();
    this.dom.modeText.textContent = "手动控制";
    this.log("Robot reset to default pose");
  }

  applyJointAngles() {
    for (const def of this.jointDefs.values()) {
      const node = this.jointNodes.get(def.name);
      if (!node) {
        continue;
      }
      const angle = this.jointAngles[def.name] || 0;
      node.quaternion.setFromAxisAngle(def.axis, angle * DEG2RAD);
      const ui = this.jointUi.get(def.name);
      if (ui) {
        ui.valueEl.textContent = `${toFixed3(angle)} deg`;
      }
    }
  }

  animateToAngles(targetAngles, durationMs) {
    const from = {};
    const to = {};
    for (const def of this.jointDefs.values()) {
      from[def.name] = this.jointAngles[def.name] || 0;
      const target = Object.prototype.hasOwnProperty.call(targetAngles, def.name)
        ? Number(targetAngles[def.name])
        : from[def.name];
      to[def.name] = clamp(target, def.minDeg, def.maxDeg);
    }
    this.motion = {
      start: performance.now(),
      duration: Math.max(120, Number(durationMs) || 800),
      from,
      to
    };
  }

  stepMotion(now) {
    if (!this.motion) {
      return;
    }
    const t = clamp((now - this.motion.start) / this.motion.duration, 0, 1);
    const s = t * t * (3 - 2 * t);
    for (const def of this.jointDefs.values()) {
      const from = this.motion.from[def.name];
      const to = this.motion.to[def.name];
      this.jointAngles[def.name] = from + (to - from) * s;
      const ui = this.jointUi.get(def.name);
      if (ui) {
        ui.input.value = String(this.jointAngles[def.name]);
      }
    }
    this.applyJointAngles();
    this.updateEefReadout();
    if (t >= 1) {
      this.motion = null;
    }
  }

  computeFk(angles) {
    const l1 = Number(this.config.linkage?.activeLinkLengthMm?.J2 || 135);
    const l2 = Number(this.config.linkage?.activeLinkLengthMm?.J3 || 145);
    const baseH = Number(this.config.linkage?.baseHeightMm || 88.5);

    const t1 = (angles.J1 || 0) * DEG2RAD;
    const t2 = (angles.J2 || 0) * DEG2RAD;
    const t3 = (angles.J3 || 0) * DEG2RAD;

    const planar = l1 * Math.cos(t2) + l2 * Math.cos(t2 + t3);
    const x = planar * Math.cos(t1);
    const y = planar * Math.sin(t1);
    const z = baseH + l1 * Math.sin(t2) + l2 * Math.sin(t2 + t3);
    return { x, y, z };
  }

  solveIk(target) {
    const l1 = Number(this.config.linkage?.activeLinkLengthMm?.J2 || 135);
    const l2 = Number(this.config.linkage?.activeLinkLengthMm?.J3 || 145);
    const baseH = Number(this.config.linkage?.baseHeightMm || 88.5);
    const x = Number(target.x);
    const y = Number(target.y);
    const z = Number(target.z);

    const t1 = Math.atan2(y, x);
    const r = Math.sqrt(x * x + y * y);
    const zz = z - baseH;

    let c3 = (r * r + zz * zz - l1 * l1 - l2 * l2) / (2 * l1 * l2);
    if (c3 < -1.02 || c3 > 1.02) {
      return { ok: false, message: "目标超出工作空间，建议减小半径或高度" };
    }
    c3 = clamp(c3, -1, 1);
    const s3 = Math.sqrt(Math.max(0, 1 - c3 * c3));
    const t3 = -Math.atan2(s3, c3);
    const t2 = Math.atan2(zz, r) - Math.atan2(l2 * Math.sin(t3), l1 + l2 * Math.cos(t3));
    const t4 = -0.65 * (t2 + t3);

    const solved = {
      J1: t1 * RAD2DEG,
      J2: t2 * RAD2DEG,
      J3: t3 * RAD2DEG,
      J4: t4 * RAD2DEG
    };

    const clamped = {};
    let clipped = false;
    for (const def of this.jointDefs.values()) {
      const raw = solved[def.name] ?? this.jointAngles[def.name] ?? 0;
      const limited = clamp(raw, def.minDeg, def.maxDeg);
      if (Math.abs(limited - raw) > 1e-6) {
        clipped = true;
      }
      clamped[def.name] = limited;
    }

    return {
      ok: true,
      clipped,
      angles: clamped
    };
  }

  solveIkFromUi() {
    const target = {
      x: Number(this.dom.ikX.value),
      y: Number(this.dom.ikY.value),
      z: Number(this.dom.ikZ.value)
    };
    const result = this.solveIk(target);
    if (!result.ok) {
      this.dom.ikStatus.textContent = `逆解失败: ${result.message}`;
      this.dom.modeText.textContent = "逆解失败";
      this.log("IK failed", target);
      return;
    }
    this.animateToAngles(result.angles, 900);
    this.dom.ikStatus.textContent = result.clipped
      ? "逆解完成（部分角度触发机械限位裁剪）"
      : "逆解完成（已更新 J1~J4）";
    this.dom.modeText.textContent = "逆解驱动";
    this.log("IK solved", result.angles);
  }

  solveFkToUi() {
    const fk = this.computeFk(this.jointAngles);
    this.dom.ikX.value = fk.x.toFixed(1);
    this.dom.ikY.value = fk.y.toFixed(1);
    this.dom.ikZ.value = fk.z.toFixed(1);
    this.dom.ikStatus.textContent = `正解完成: X=${fk.x.toFixed(1)}, Y=${fk.y.toFixed(1)}, Z=${fk.z.toFixed(1)}`;
    this.dom.modeText.textContent = "正解计算";
    this.log("FK solved", fk);
  }

  updateEefReadout() {
    const fk = this.computeFk(this.jointAngles);
    this.dom.eefPos.textContent = `X ${fk.x.toFixed(1)} | Y ${fk.y.toFixed(1)} | Z ${fk.z.toFixed(1)}`;
  }

  refreshFeaTexts() {
    this.dom.feaLoadText.textContent = `${this.fea.load}%`;
    this.dom.feaExaggerationText.textContent = `${this.fea.exaggeration}%`;
  }

  runFea() {
    this.fea.enabled = true;
    this.fea.running = true;
    this.dom.modeText.textContent = "有限元演示";
    this.updateFeaVisual(performance.now());
    this.log("FEA simulation started", {
      load: this.fea.load,
      exaggeration: this.fea.exaggeration
    });
  }

  toggleFeaAnimation() {
    this.fea.running = !this.fea.running;
    this.dom.btnPauseFea.textContent = this.fea.running ? "暂停形变动画" : "恢复形变动画";
    this.log(this.fea.running ? "FEA animation resumed" : "FEA animation paused");
  }

  updateFeaVisual(nowMs) {
    if (!this.fea.enabled) {
      return;
    }
    if (nowMs - this.lastFeaUpdate < 45) {
      return;
    }
    this.lastFeaUpdate = nowMs;
    const t = nowMs * 0.001;
    const loadFactor = this.fea.load / 100;
    const ex = this.fea.exaggeration / 100;
    const jFactor =
      0.4 +
      Math.abs(this.jointAngles.J2 || 0) / 140 +
      Math.abs(this.jointAngles.J3 || 0) / 160 +
      Math.abs(this.jointAngles.J4 || 0) / 180;
    const pulse = this.fea.running ? 0.66 + 0.34 * Math.sin(t * 2.6) : 1;

    let maxStress = 0;
    let maxDisp = 0;
    for (const record of this.feaRecords) {
      const { mesh, stressBasis, normals, originalPos, feaWeight } = record;
      const posAttr = mesh.geometry.getAttribute("position");
      const colorAttr = mesh.geometry.getAttribute("color");
      const pos = posAttr.array;
      const col = colorAttr.array;

      for (let i = 0; i < stressBasis.length; i += 1) {
        const base = stressBasis[i] * (0.35 + 0.65 * loadFactor) * feaWeight * jFactor;
        const dynamic = this.fea.running ? 0.08 * Math.sin(t * 4 + i * 0.031) : 0;
        const stress = clamp(base + dynamic, 0, 1);
        const color = heatColor(stress);
        const k = i * 3;
        col[k] = color.r;
        col[k + 1] = color.g;
        col[k + 2] = color.b;

        const disp = stress * ex * pulse * 1.75;
        pos[k] = originalPos[k] + normals[k] * disp;
        pos[k + 1] = originalPos[k + 1] + normals[k + 1] * disp;
        pos[k + 2] = originalPos[k + 2] + normals[k + 2] * disp;

        if (stress > maxStress) {
          maxStress = stress;
        }
        if (disp > maxDisp) {
          maxDisp = disp;
        }
      }

      posAttr.needsUpdate = true;
      colorAttr.needsUpdate = true;
    }

    this.fea.maxStress = 70 + maxStress * 380;
    this.fea.maxDisp = 0.12 + maxDisp * 0.035;
    this.fea.safetyFactor = clamp(3.3 - maxStress * 2.65, 0.55, 3.3);
    this.fea.risk =
      this.fea.safetyFactor > 2.2
        ? "LOW"
        : this.fea.safetyFactor > 1.4
          ? "MEDIUM"
          : this.fea.safetyFactor > 0.9
            ? "HIGH"
            : "CRITICAL";

    this.dom.metricStress.textContent = `${this.fea.maxStress.toFixed(1)} MPa`;
    this.dom.metricDisp.textContent = `${this.fea.maxDisp.toFixed(3)} mm`;
    this.dom.metricSf.textContent = this.fea.safetyFactor.toFixed(2);
    this.dom.metricRisk.textContent = this.fea.risk;
    this.dom.metricRisk.style.color =
      this.fea.risk === "LOW"
        ? "#3a8f46"
        : this.fea.risk === "MEDIUM"
          ? "#d9841f"
          : this.fea.risk === "HIGH"
            ? "#cf5f0b"
            : "#c92a2a";

    if (nowMs - this.lastHistoryPush > 420) {
      this.lastHistoryPush = nowMs;
      this.feaHistory.push({
        stress: this.fea.maxStress,
        disp: this.fea.maxDisp
      });
      if (this.feaHistory.length > 90) {
        this.feaHistory.shift();
      }
      this.drawFeaChart();
    }
  }

  drawFeaChart() {
    const canvas = this.dom.chart;
    const ctx = canvas.getContext("2d");
    const width = canvas.width;
    const height = canvas.height;
    ctx.clearRect(0, 0, width, height);

    ctx.fillStyle = "#f7fbff";
    ctx.fillRect(0, 0, width, height);

    const pad = { l: 34, r: 12, t: 14, b: 22 };
    const w = width - pad.l - pad.r;
    const h = height - pad.t - pad.b;
    ctx.strokeStyle = "#d3dfec";
    ctx.lineWidth = 1;
    ctx.strokeRect(pad.l, pad.t, w, h);

    for (let i = 1; i <= 3; i += 1) {
      const y = pad.t + (h * i) / 4;
      ctx.beginPath();
      ctx.moveTo(pad.l, y);
      ctx.lineTo(pad.l + w, y);
      ctx.stroke();
    }

    const stressMax = 480;
    const dispMax = 1.2;
    ctx.fillStyle = "#587797";
    ctx.font = "11px Segoe UI";
    ctx.fillText("Stress MPa", 4, 12);
    ctx.fillText("Disp mm", width - 56, 12);

    if (!this.feaHistory.length) {
      return;
    }

    const n = this.feaHistory.length;
    ctx.lineWidth = 2;
    ctx.strokeStyle = "#d9480f";
    ctx.beginPath();
    for (let i = 0; i < n; i += 1) {
      const x = pad.l + (i / Math.max(1, n - 1)) * w;
      const y = pad.t + h * (1 - clamp(this.feaHistory[i].stress / stressMax, 0, 1));
      if (i === 0) {
        ctx.moveTo(x, y);
      } else {
        ctx.lineTo(x, y);
      }
    }
    ctx.stroke();

    ctx.strokeStyle = "#1c7ed6";
    ctx.beginPath();
    for (let i = 0; i < n; i += 1) {
      const x = pad.l + (i / Math.max(1, n - 1)) * w;
      const y = pad.t + h * (1 - clamp(this.feaHistory[i].disp / dispMax, 0, 1));
      if (i === 0) {
        ctx.moveTo(x, y);
      } else {
        ctx.lineTo(x, y);
      }
    }
    ctx.stroke();
  }

  populateCalibrationUi() {
    this.dom.calibJoint.innerHTML = "";
    for (const def of this.jointDefs.values()) {
      const option = document.createElement("option");
      option.value = def.name;
      option.textContent = def.name;
      this.dom.calibJoint.appendChild(option);
    }
    this.syncCalibrationInputs();
  }

  syncCalibrationInputs() {
    const name = this.dom.calibJoint.value || this.config.joints[0].name;
    const def = this.jointDefs.get(name);
    if (!def) {
      return;
    }
    this.dom.pivotX.value = toFixed3(def.pivot[0]);
    this.dom.pivotY.value = toFixed3(def.pivot[1]);
    this.dom.pivotZ.value = toFixed3(def.pivot[2]);
    this.dom.axisX.value = toFixed3(def.axis.x);
    this.dom.axisY.value = toFixed3(def.axis.y);
    this.dom.axisZ.value = toFixed3(def.axis.z);
  }

  applyCalibration() {
    const name = this.dom.calibJoint.value;
    const def = this.jointDefs.get(name);
    if (!def) {
      return;
    }
    const pivot = [
      Number(this.dom.pivotX.value),
      Number(this.dom.pivotY.value),
      Number(this.dom.pivotZ.value)
    ];
    const axis = new THREE.Vector3(
      Number(this.dom.axisX.value),
      Number(this.dom.axisY.value),
      Number(this.dom.axisZ.value)
    );
    if (axis.lengthSq() < 1e-8) {
      this.log("Axis vector invalid, ignored", { joint: name });
      return;
    }
    axis.normalize();

    def.pivot = pivot;
    def.axis.copy(axis);
    if (def.rawRef) {
      def.rawRef.pivot = pivot.slice(0, 3);
      def.rawRef.axis = [axis.x, axis.y, axis.z];
    }

    this.recomputeJointFrames();
    this.applyJointAngles();
    this.updateEefReadout();

    const helper = this.axisHelpers.get(name);
    if (helper) {
      helper.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), axis);
    }
    this.log("Joint frame applied", {
      joint: name,
      pivot,
      axis: [toFixed3(axis.x), toFixed3(axis.y), toFixed3(axis.z)]
    });
    this.dom.modeText.textContent = "关节标定";
  }

  recomputeJointFrames() {
    if (this.robotFrame) {
      this.modelOrigin.copy(this.computeModelOrigin());
      this.robotFrame.position.copy(this.modelOrigin).multiplyScalar(-1);
    }
    for (const def of this.jointDefs.values()) {
      const node = this.jointNodes.get(def.name);
      const content = this.jointContents.get(def.name);
      if (!node || !content) {
        continue;
      }
      const pivot = new THREE.Vector3().fromArray(def.pivot).sub(this.modelOrigin);
      node.position.copy(pivot);
      content.position.copy(pivot).multiplyScalar(-1);
    }
  }

  writeSelectedJoint() {
    const name = this.dom.calibJoint.value;
    const def = this.jointDefs.get(name);
    if (!def) {
      return;
    }
    const payload = {
      name: def.name,
      target: def.target,
      parent: def.parent,
      axis: [Number(def.axis.x.toFixed(6)), Number(def.axis.y.toFixed(6)), Number(def.axis.z.toFixed(6))],
      pivot: def.pivot.map((v) => Number(v.toFixed(4))),
      minDeg: def.minDeg,
      maxDeg: def.maxDeg,
      defaultDeg: Number((this.jointAngles[def.name] ?? def.defaultDeg).toFixed(4))
    };
    const text = JSON.stringify(payload, null, 2);

    try {
      if (navigator.clipboard && navigator.clipboard.writeText) {
        navigator.clipboard.writeText(text).catch(() => {});
      }
    } catch (err) {
      this.log("Clipboard write failed", String(err));
    }

    const blob = new Blob([text], { type: "application/json;charset=utf-8" });
    const href = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = href;
    a.download = `${def.name}.json`;
    a.click();
    URL.revokeObjectURL(href);

    this.log("Write Selected J done", payload);
  }

  fitCameraToRobot() {
    const box = new THREE.Box3();
    for (const record of this.partRecords) {
      box.expandByObject(record.mesh);
    }
    if (box.isEmpty()) {
      return;
    }
    const size = new THREE.Vector3();
    const center = new THREE.Vector3();
    box.getSize(size);
    box.getCenter(center);
    const radius = Math.max(size.x, size.y, size.z) * 0.9;
    this.camera.position.set(center.x + radius, center.y + radius * 0.7, center.z + radius * 1.15);
    this.controls.target.copy(center);
    this.controls.update();
  }

  onResize() {
    if (!this.renderer || !this.camera) {
      return;
    }
    const w = this.dom.viewport.clientWidth;
    const h = this.dom.viewport.clientHeight;
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  }

  animate(now) {
    requestAnimationFrame((t) => this.animate(t));
    this.stepMotion(now);
    if (this.fea.enabled) {
      this.updateFeaVisual(now);
    }
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }

  log(message, detail) {
    const time = new Date();
    const hh = String(time.getHours()).padStart(2, "0");
    const mm = String(time.getMinutes()).padStart(2, "0");
    const ss = String(time.getSeconds()).padStart(2, "0");
    const prefix = `[${hh}:${mm}:${ss}]`;
    const line =
      detail !== undefined
        ? `${prefix} ${message} ${typeof detail === "string" ? detail : JSON.stringify(detail)}`
        : `${prefix} ${message}`;
    this.dom.logs.textContent = `${line}\n${this.dom.logs.textContent}`.slice(0, 12000);
  }
}

const app = new TeachingDemoApp();
app.init().catch((err) => {
  const logEl = document.getElementById("logs");
  if (logEl) {
    logEl.textContent = `[BOOT ERROR] ${String(err)}\n${logEl.textContent}`;
  }
  // eslint-disable-next-line no-console
  console.error(err);
});
