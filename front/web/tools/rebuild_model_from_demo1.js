"use strict";

const fs = require("fs");
const path = require("path");

const TARGET_ORDER = ["base", "j1", "j2", "j3", "j4"];
const LINK_TARGET_MAP = {
  base_link: "base",
  link1: "j1",
  link2: "j2",
  link3: "j3",
  link4: "j4"
};
const TARGET_LINK_MAP = Object.fromEntries(
  Object.entries(LINK_TARGET_MAP).map(([link, target]) => [target, link])
);
const TARGET_PARENT_DEFAULT = {
  j1: "base",
  j2: "j1",
  j3: "j1",
  j4: "j2"
};
const TARGET_COLORS = {
  base: "#7e8a97",
  j1: "#4e79a7",
  j2: "#f28e2b",
  j3: "#59a14f",
  j4: "#e15759"
};
const TARGET_FEA_WEIGHT = {
  base: 0.04,
  j1: 0.08,
  j2: 0.78,
  j3: 0.9,
  j4: 0.66
};
const STAMP = new Date().toISOString().replace(/[-:TZ.]/g, "").slice(0, 14);

function readText(filePath) {
  return fs.readFileSync(filePath, "utf8");
}

function readJson(filePath) {
  return JSON.parse(readText(filePath));
}

function writeJson(filePath, value) {
  fs.writeFileSync(filePath, `${JSON.stringify(value, null, 2)}\n`, "utf8");
}

function ensureDir(dirPath) {
  if (!fs.existsSync(dirPath)) {
    fs.mkdirSync(dirPath, { recursive: true });
  }
}

function parseTagAttr(tagText, attrName, fallback = "") {
  const re = new RegExp(`${attrName}="([^"]*)"`, "i");
  const m = String(tagText || "").match(re);
  return m ? m[1] : fallback;
}

function toNumber(value, fallback = 0) {
  const n = Number(value);
  return Number.isFinite(n) ? n : fallback;
}

function parseVec3(text, fallback = [0, 0, 0]) {
  const tokens = String(text || "")
    .trim()
    .split(/\s+/)
    .map((v) => Number(v));
  if (tokens.length < 3 || tokens.some((v) => !Number.isFinite(v))) {
    return [...fallback];
  }
  return [tokens[0], tokens[1], tokens[2]];
}

function vecAdd(a, b) {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

function vecSub(a, b) {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

function vecLen(v) {
  return Math.hypot(v[0], v[1], v[2]);
}

function vecNorm(v, fallback = [0, 0, 1]) {
  const l = vecLen(v);
  if (!Number.isFinite(l) || l < 1e-12) {
    return [...fallback];
  }
  return [v[0] / l, v[1] / l, v[2] / l];
}

function roundVec(v, digits = 6) {
  const scale = 10 ** digits;
  return v.map((n) => Math.round(toNumber(n, 0) * scale) / scale);
}

function mat3Identity() {
  return [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1]
  ];
}

function mat3Mul(a, b) {
  const out = mat3Identity();
  for (let r = 0; r < 3; r += 1) {
    for (let c = 0; c < 3; c += 1) {
      out[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
    }
  }
  return out;
}

function mat3MulVec(m, v) {
  return [
    m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
    m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
    m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2]
  ];
}

function rpyToMat3(rpy) {
  const [roll, pitch, yaw] = rpy.map((v) => toNumber(v, 0));
  const cx = Math.cos(roll);
  const sx = Math.sin(roll);
  const cy = Math.cos(pitch);
  const sy = Math.sin(pitch);
  const cz = Math.cos(yaw);
  const sz = Math.sin(yaw);

  // URDF rpy uses fixed-axis XYZ => R = Rz(yaw) * Ry(pitch) * Rx(roll)
  const rx = [
    [1, 0, 0],
    [0, cx, -sx],
    [0, sx, cx]
  ];
  const ry = [
    [cy, 0, sy],
    [0, 1, 0],
    [-sy, 0, cy]
  ];
  const rz = [
    [cz, -sz, 0],
    [sz, cz, 0],
    [0, 0, 1]
  ];
  return mat3Mul(rz, mat3Mul(ry, rx));
}

function dominantAxisName(vec) {
  const v = vecNorm(vec, [0, 0, 1]);
  const abs = v.map((n) => Math.abs(n));
  let idx = 0;
  if (abs[1] > abs[idx]) idx = 1;
  if (abs[2] > abs[idx]) idx = 2;
  return idx === 0 ? "x" : idx === 1 ? "y" : "z";
}

function parseUrdf(urdfText) {
  const links = [];
  const joints = [];

  const linkRe = /<link\b[^>]*name="([^"]+)"[^>]*>([\s\S]*?)<\/link>/gi;
  let linkMatch = null;
  while ((linkMatch = linkRe.exec(urdfText))) {
    const name = linkMatch[1];
    const body = linkMatch[2] || "";
    const meshTag = body.match(/<mesh\b[^>]*filename="([^"]+)"[^>]*\/?>/i);
    const colorTag = body.match(/<color\b[^>]*rgba="([^"]+)"[^>]*\/?>/i);
    links.push({
      name,
      meshFilename: meshTag ? meshTag[1] : "",
      colorRgba: colorTag ? colorTag[1] : ""
    });
  }

  const jointRe = /<joint\b[^>]*name="([^"]+)"[^>]*type="([^"]+)"[^>]*>([\s\S]*?)<\/joint>/gi;
  let jointMatch = null;
  while ((jointMatch = jointRe.exec(urdfText))) {
    const name = jointMatch[1];
    const type = jointMatch[2];
    const body = jointMatch[3] || "";
    const originTag = body.match(/<origin\b[^>]*\/?>/i)?.[0] || "";
    const axisTag = body.match(/<axis\b[^>]*\/?>/i)?.[0] || "";
    const limitTag = body.match(/<limit\b[^>]*\/?>/i)?.[0] || "";
    const parentTag = body.match(/<parent\b[^>]*\/?>/i)?.[0] || "";
    const childTag = body.match(/<child\b[^>]*\/?>/i)?.[0] || "";
    joints.push({
      name,
      type,
      parent: parseTagAttr(parentTag, "link", ""),
      child: parseTagAttr(childTag, "link", ""),
      originXyz: parseVec3(parseTagAttr(originTag, "xyz", "0 0 0"), [0, 0, 0]),
      originRpy: parseVec3(parseTagAttr(originTag, "rpy", "0 0 0"), [0, 0, 0]),
      axis: parseVec3(parseTagAttr(axisTag, "xyz", "0 0 1"), [0, 0, 1]),
      limitLower: toNumber(parseTagAttr(limitTag, "lower", "0"), 0),
      limitUpper: toNumber(parseTagAttr(limitTag, "upper", "0"), 0)
    });
  }

  const childLinks = new Set(joints.map((j) => j.child));
  const root = links.find((link) => !childLinks.has(link.name))?.name || links[0]?.name || "base_link";

  return { links, joints, root };
}

function resolveInvalidJointAxes(model) {
  const warnings = [];
  if (!model || !Array.isArray(model.joints)) {
    return warnings;
  }

  const byParent = new Map();
  for (const joint of model.joints) {
    const parent = String(joint?.parent || "");
    if (!byParent.has(parent)) byParent.set(parent, []);
    byParent.get(parent).push(joint);
  }

  const globalValidAxis = model.joints.find((joint) => vecLen(joint.axis) >= 1e-10)?.axis || [0, 0, 1];

  for (const joint of model.joints) {
    if (vecLen(joint.axis) >= 1e-10) {
      continue;
    }

    const siblings = byParent.get(String(joint.parent || "")) || [];
    const sibling = siblings.find((item) => item !== joint && vecLen(item.axis) >= 1e-10);
    const inferred = sibling ? [...sibling.axis] : [...globalValidAxis];
    const source = sibling ? `sibling:${sibling.name}` : "global_valid_axis";
    const raw = Array.isArray(joint.axis) ? [...joint.axis] : [0, 0, 0];

    joint.axis = inferred;
    warnings.push({
      type: "invalid_axis_inferred",
      joint: joint.name,
      parent: joint.parent,
      child: joint.child,
      axisRaw: raw,
      inferredFrom: source,
      inferredAxis: [...inferred]
    });
  }

  return warnings;
}

function solveWorldKinematics(model) {
  const linkWorld = new Map();
  const jointWorld = new Map();
  const childJointsByParent = new Map();

  for (const joint of model.joints) {
    if (!childJointsByParent.has(joint.parent)) {
      childJointsByParent.set(joint.parent, []);
    }
    childJointsByParent.get(joint.parent).push(joint);
  }

  linkWorld.set(model.root, {
    R: mat3Identity(),
    t: [0, 0, 0]
  });

  const queue = [model.root];
  while (queue.length > 0) {
    const parentLink = queue.shift();
    const parentTf = linkWorld.get(parentLink);
    if (!parentTf) continue;

    const outgoing = childJointsByParent.get(parentLink) || [];
    for (const joint of outgoing) {
      const Rorigin = rpyToMat3(joint.originRpy);
      const axisLocal = vecNorm(joint.axis, [0, 0, 1]);
      const axisParent = vecNorm(mat3MulVec(Rorigin, axisLocal), [0, 0, 1]);
      const pivotWorld = vecAdd(parentTf.t, mat3MulVec(parentTf.R, joint.originXyz));
      const axisWorld = vecNorm(mat3MulVec(parentTf.R, axisParent), [0, 0, 1]);
      const childR = mat3Mul(parentTf.R, Rorigin);
      const childT = [...pivotWorld];

      if (!linkWorld.has(joint.child)) {
        linkWorld.set(joint.child, { R: childR, t: childT });
        queue.push(joint.child);
      }

      jointWorld.set(joint.name, {
        pivotWorld,
        axisParent,
        axisWorld,
        childR,
        childT
      });
    }
  }

  return { linkWorld, jointWorld };
}

function parsePackageMeshPath(filename) {
  const text = String(filename || "");
  const pkg = text.match(/^package:\/\/[^/]+\/(.+)$/i);
  if (pkg) return pkg[1];
  return text.replace(/^\.\/+/, "");
}

function readVec3FromBuffer(buffer, offset) {
  return [
    buffer.readFloatLE(offset + 0),
    buffer.readFloatLE(offset + 4),
    buffer.readFloatLE(offset + 8)
  ];
}

function writeVec3ToBuffer(buffer, offset, vec) {
  buffer.writeFloatLE(vec[0], offset + 0);
  buffer.writeFloatLE(vec[1], offset + 4);
  buffer.writeFloatLE(vec[2], offset + 8);
}

function transformBinaryStl(inputPath, outputPath, R, t) {
  const src = fs.readFileSync(inputPath);
  if (src.length < 84) {
    throw new Error(`Invalid STL (too small): ${inputPath}`);
  }
  const triCount = src.readUInt32LE(80);
  const expected = 84 + triCount * 50;
  if (expected !== src.length) {
    throw new Error(`Unsupported STL format (expected binary facets): ${inputPath}`);
  }

  const out = Buffer.from(src);
  const headerText = Buffer.from(`demo1 globalized from ${path.basename(inputPath)}`, "ascii");
  out.fill(0, 0, 80);
  headerText.copy(out, 0, 0, Math.min(80, headerText.length));

  let off = 84;
  for (let i = 0; i < triCount; i += 1) {
    const normal = readVec3FromBuffer(src, off);
    const normalOut = vecNorm(mat3MulVec(R, normal), [0, 0, 1]);
    writeVec3ToBuffer(out, off, normalOut);
    off += 12;

    for (let v = 0; v < 3; v += 1) {
      const p = readVec3FromBuffer(src, off);
      const q = vecAdd(mat3MulVec(R, p), t);
      writeVec3ToBuffer(out, off, q);
      off += 12;
    }
    off += 2; // attribute byte count
  }
  fs.writeFileSync(outputPath, out);
}

function linkByNameMap(links) {
  const map = new Map();
  links.forEach((item) => map.set(item.name, item));
  return map;
}

function mapByTarget(items, key = "target") {
  const map = new Map();
  (Array.isArray(items) ? items : []).forEach((item) => {
    const target = String(item?.[key] || "").trim().toLowerCase();
    if (!target) return;
    map.set(target, item);
  });
  return map;
}

function targetFromLink(linkName) {
  return LINK_TARGET_MAP[String(linkName || "").trim()] || "";
}

function linkFromTarget(target) {
  return TARGET_LINK_MAP[String(target || "").trim().toLowerCase()] || "";
}

function defaultParentTarget(target) {
  return TARGET_PARENT_DEFAULT[String(target || "").trim().toLowerCase()] || "base";
}

function buildFrontConfig({ oldFront, model, jointInfoByTarget, transformedMeshByTarget }) {
  const oldJointByTarget = mapByTarget(oldFront.joints || []);
  const oldPartByTarget = mapByTarget(oldFront.parts || []);

  const joints = [];
  for (const target of TARGET_ORDER) {
    if (target === "base") continue;
    const old = oldJointByTarget.get(target) || {};
    const info = jointInfoByTarget[target];
    const pivotMm = info ? roundVec(info.pivotWorld.map((n) => n * 1000), 4) : [0, 0, 0];
    const axisWorld = info ? vecNorm(info.axisWorld, [0, 0, 1]) : [0, 0, 1];
    const dominant = dominantAxisName(axisWorld);
    const name = String(old.name || target.toUpperCase());
    const parentTarget = String(info?.parentTarget || old.parentTarget || defaultParentTarget(target)).toLowerCase();

    joints.push({
      ...old,
      name,
      target,
      parentTarget,
      axis: dominant,
      pivot: pivotMm,
      pivotAdjust: Array.isArray(old.pivotAdjust) ? old.pivotAdjust : [0, 0, 0],
      closureEnabled: false,
      closureParentTarget: "",
      urdfJointName: String(info?.jointName || ""),
      urdfParentLink: String(info?.parentLink || ""),
      urdfChildLink: String(info?.childLink || ""),
      urdfAxisWorld: roundVec(axisWorld, 6),
      min: Number.isFinite(Number(old.min)) ? Number(old.min) : 0,
      max: Number.isFinite(Number(old.max)) ? Number(old.max) : 1000,
      guardMin: Number.isFinite(Number(old.guardMin)) ? Number(old.guardMin) : 180,
      guardMax: Number.isFinite(Number(old.guardMax)) ? Number(old.guardMax) : 820,
      minDeg: Number.isFinite(Number(old.minDeg)) ? Number(old.minDeg) : -120,
      maxDeg: Number.isFinite(Number(old.maxDeg)) ? Number(old.maxDeg) : 120,
      defaultPos: Number.isFinite(Number(old.defaultPos)) ? Number(old.defaultPos) : 500,
      defaultTime: Number.isFinite(Number(old.defaultTime)) ? Number(old.defaultTime) : 300
    });
  }

  const parts = TARGET_ORDER.map((target) => {
    const oldPart = oldPartByTarget.get(target) || {};
    const file = transformedMeshByTarget[target];
    return {
      target,
      color: String(oldPart.color || TARGET_COLORS[target] || "#8aa0b3"),
      files: file ? [file] : []
    };
  });

  const parentAxisByTarget = {};
  const axisByTarget = {};
  joints.forEach((joint) => {
    const info = jointInfoByTarget[joint.target];
    const axis = vecNorm(info?.axisWorld || [0, 0, 1], [0, 0, 1]);
    parentAxisByTarget[joint.target] = roundVec(axis, 6);
    axisByTarget[joint.target] = dominantAxisName(axis);
  });

  const next = {
    ...oldFront,
    note: `refactored from Demo1 URDF @ ${new Date().toISOString()}`,
    parts,
    joints,
    assemblyLock: {
      ...(oldFront.assemblyLock || {}),
      enabled: true,
      disableCouplings: true,
      autoInferPivots: false,
      source: "Demo1/urdf/Try.SLDASM.urdf + Demo1/urdf/Try.SLDASM.csv",
      note: "URDF-based model hierarchy. parentTarget and axis are bound to Demo1 export."
    },
    motionLocks: {
      axisByTarget,
      parentAxisByTarget
    },
    urdfModel: {
      source: "Demo1/urdf/Try.SLDASM.urdf",
      csv: "Demo1/urdf/Try.SLDASM.csv",
      rootLink: model.root,
      generatedAt: new Date().toISOString()
    }
  };

  if (!Array.isArray(next.modelBasePathCandidates) || next.modelBasePathCandidates.length === 0) {
    next.modelBasePathCandidates = ["./raw/", "../models/raw/", "/models/raw/", "/front/models/raw/"];
  }

  if (next.physicalKinematics && typeof next.physicalKinematics === "object" && next.physicalKinematics.joints) {
    Object.keys(next.physicalKinematics.joints).forEach((key) => {
      const entry = next.physicalKinematics.joints[key];
      if (!entry || typeof entry !== "object") return;
      const target = String(entry.target || key || "").trim().toLowerCase();
      const hit = joints.find((j) => j.target === target);
      if (hit) {
        entry.pivot = [...hit.pivot];
      }
    });
  }

  return next;
}

function buildTeachConfig({ oldTeach, model, jointInfoByTarget, transformedMeshByTarget }) {
  const oldPartByTarget = mapByTarget(oldTeach.parts || []);
  const oldJointByTarget = mapByTarget(oldTeach.joints || []);

  const targetToJointName = {
    j1: "J1",
    j2: "J2",
    j3: "J3",
    j4: "J4"
  };

  const joints = [];
  for (const target of TARGET_ORDER) {
    if (target === "base") continue;
    const old = oldJointByTarget.get(target) || {};
    const info = jointInfoByTarget[target];
    const axis = vecNorm(info?.axisWorld || old.axis || [0, 0, 1], [0, 0, 1]);
    const pivot = info ? roundVec(info.pivotWorld.map((n) => n * 1000), 4) : [0, 0, 0];
    const parentTarget = String(info?.parentTarget || defaultParentTarget(target)).toLowerCase();
    joints.push({
      name: String(old.name || targetToJointName[target] || target.toUpperCase()),
      target,
      parent: parentTarget === "base" ? null : String(targetToJointName[parentTarget] || parentTarget.toUpperCase()),
      axis: roundVec(axis, 6),
      pivot,
      minDeg: Number.isFinite(Number(old.minDeg)) ? Number(old.minDeg) : -120,
      maxDeg: Number.isFinite(Number(old.maxDeg)) ? Number(old.maxDeg) : 120,
      defaultDeg: Number.isFinite(Number(old.defaultDeg)) ? Number(old.defaultDeg) : 0
    });
  }

  const parts = TARGET_ORDER.map((target) => {
    const oldPart = oldPartByTarget.get(target) || {};
    return {
      name: String(oldPart.name || target.toUpperCase()),
      target,
      color: String(oldPart.color || TARGET_COLORS[target] || "#8aa0b3"),
      feaWeight: Number.isFinite(Number(oldPart.feaWeight))
        ? Number(oldPart.feaWeight)
        : Number(TARGET_FEA_WEIGHT[target] || 0.5),
      files: transformedMeshByTarget[target] ? [transformedMeshByTarget[target]] : []
    };
  });

  return {
    ...oldTeach,
    meta: {
      ...(oldTeach.meta || {}),
      name: "Robot Teaching Assistant Demo (URDF Refactored)",
      version: "2.0.0",
      buildDate: new Date().toISOString().slice(0, 10),
      sourceUrdf: "Demo1/urdf/Try.SLDASM.urdf"
    },
    assetVersion: `demo1-${STAMP}`,
    modelBasePath: "./models/raw/",
    originJoint: "J1",
    originMode: "j1_ground",
    parts,
    joints,
    urdfModel: {
      source: "Demo1/urdf/Try.SLDASM.urdf",
      csv: "Demo1/urdf/Try.SLDASM.csv",
      rootLink: model.root,
      generatedAt: new Date().toISOString()
    }
  };
}

function run() {
  const projectRoot = path.resolve(__dirname, "..", "..", "..");
  const demo1Dir = path.join(projectRoot, "Demo1");
  const urdfPath = path.join(demo1Dir, "urdf", "Try.SLDASM.urdf");
  const csvPath = path.join(demo1Dir, "urdf", "Try.SLDASM.csv");
  const meshRoot = demo1Dir;

  const frontWebRoot = path.resolve(__dirname, "..");
  const frontRawDir = path.join(frontWebRoot, "raw");
  const frontUrdfDir = path.join(frontWebRoot, "urdf");
  const frontJointsPath = path.join(frontWebRoot, "joints.json");

  const teachWebRoot = path.join(projectRoot, "teach_front", "web");
  const teachRawDir = path.join(teachWebRoot, "models", "raw");
  const teachJointsPath = path.join(teachWebRoot, "joints.json");

  ensureDir(frontRawDir);
  ensureDir(frontUrdfDir);
  ensureDir(teachRawDir);

  const model = parseUrdf(readText(urdfPath));
  const axisWarnings = resolveInvalidJointAxes(model);
  const solved = solveWorldKinematics(model);
  const linkByName = linkByNameMap(model.links);

  const transformedMeshByTarget = {};
  const transformedMeshByLink = {};
  for (const [linkName, target] of Object.entries(LINK_TARGET_MAP)) {
    const link = linkByName.get(linkName);
    const tf = solved.linkWorld.get(linkName);
    if (!link || !tf || !link.meshFilename) continue;
    const relative = parsePackageMeshPath(link.meshFilename);
    const inputPath = path.join(meshRoot, relative);
    const outputName = `demo1_global_${linkName}.STL`;
    const frontOut = path.join(frontRawDir, outputName);
    const teachOut = path.join(teachRawDir, outputName);
    transformBinaryStl(inputPath, frontOut, tf.R, tf.t);
    fs.copyFileSync(frontOut, teachOut);
    transformedMeshByTarget[target] = outputName;
    transformedMeshByLink[linkName] = outputName;
  }

  const jointInfoByTarget = {};
  for (const joint of model.joints) {
    const target = targetFromLink(joint.child);
    if (!target) continue;
    const kin = solved.jointWorld.get(joint.name);
    if (!kin) continue;
    const parentTarget = targetFromLink(joint.parent) || "base";
    jointInfoByTarget[target] = {
      jointName: joint.name,
      parentLink: joint.parent,
      childLink: joint.child,
      parentTarget,
      pivotWorld: kin.pivotWorld,
      axisParent: kin.axisParent,
      axisWorld: kin.axisWorld,
      limitLower: joint.limitLower,
      limitUpper: joint.limitUpper
    };
  }

  const oldFront = readJson(frontJointsPath);
  const oldTeach = readJson(teachJointsPath);
  const nextFront = buildFrontConfig({
    oldFront,
    model,
    jointInfoByTarget,
    transformedMeshByTarget
  });
  const nextTeach = buildTeachConfig({
    oldTeach,
    model,
    jointInfoByTarget,
    transformedMeshByTarget
  });

  writeJson(frontJointsPath, nextFront);
  writeJson(teachJointsPath, nextTeach);

  fs.copyFileSync(urdfPath, path.join(frontUrdfDir, "Demo1.Try.SLDASM.urdf"));
  fs.copyFileSync(csvPath, path.join(frontUrdfDir, "Demo1.Try.SLDASM.csv"));

  const modelJson = {
    generatedAt: new Date().toISOString(),
    source: {
      urdf: "Demo1/urdf/Try.SLDASM.urdf",
      csv: "Demo1/urdf/Try.SLDASM.csv"
    },
    warnings: axisWarnings,
    rootLink: model.root,
    links: model.links.map((link) => {
      const tf = solved.linkWorld.get(link.name);
      return {
        name: link.name,
        target: targetFromLink(link.name),
        meshFilename: link.meshFilename,
        transformedMesh: transformedMeshByLink[link.name] || "",
        colorRgba: link.colorRgba,
        worldOriginM: tf ? roundVec(tf.t, 6) : [0, 0, 0]
      };
    }),
    joints: model.joints.map((joint) => {
      const kin = solved.jointWorld.get(joint.name);
      return {
        name: joint.name,
        type: joint.type,
        parent: joint.parent,
        child: joint.child,
        target: targetFromLink(joint.child),
        parentTarget: targetFromLink(joint.parent) || "base",
        originXyzM: roundVec(joint.originXyz, 6),
        originRpyRad: roundVec(joint.originRpy, 6),
        axisLocal: roundVec(vecNorm(joint.axis, [0, 0, 1]), 6),
        axisParent: roundVec(kin ? kin.axisParent : [0, 0, 1], 6),
        axisWorld: roundVec(kin ? kin.axisWorld : [0, 0, 1], 6),
        pivotWorldM: roundVec(kin ? kin.pivotWorld : [0, 0, 0], 6),
        limitLower: toNumber(joint.limitLower, 0),
        limitUpper: toNumber(joint.limitUpper, 0)
      };
    })
  };
  writeJson(path.join(frontUrdfDir, "demo1_model.json"), modelJson);

  if (axisWarnings.length > 0) {
    console.warn("Axis warning: some URDF joints have zero axis and were inferred from siblings/global valid axis.");
    axisWarnings.forEach((item) => {
      console.warn(
        `- ${item.joint} (${item.parent} -> ${item.child}) axisRaw=${JSON.stringify(item.axisRaw)} inferred=${JSON.stringify(item.inferredAxis)} from=${item.inferredFrom}`
      );
    });
  }
  console.log("Demo1 model rebuild finished.");
  console.log(`- front joints: ${frontJointsPath}`);
  console.log(`- teach joints: ${teachJointsPath}`);
  console.log(`- transformed STL prefix: demo1_global_*.STL`);
}

if (require.main === module) {
  try {
    run();
  } catch (error) {
    console.error(`rebuild_model_from_demo1 failed: ${String(error?.stack || error)}`);
    process.exit(1);
  }
}
