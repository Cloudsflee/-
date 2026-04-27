const DEG2RAD = Math.PI / 180;
const RAD2DEG = 180 / Math.PI;

function toFinite(value, fallback = 0) {
  const n = Number(value);
  return Number.isFinite(n) ? n : fallback;
}

function clamp(value, min, max) {
  return Math.max(min, Math.min(max, value));
}

function clampInt(value, min, max) {
  const n = Math.round(toFinite(value, min));
  return Math.max(min, Math.min(max, n));
}

const DEFAULT_DEMO_ARM_MODEL = Object.freeze({
  baseHeight: 86,
  link2: 135,
  link3: 145,
  tool: 70,
  wristPitchDeg: 0
});

const DEFAULT_PSEUDO_FEA_MODEL = Object.freeze({
  yieldStressMpa: 210,
  dynamicGain: 0.35,
  payloadScale: 1,
  sections: {
    j2: { leverMm: 135, strengthArea: 90, compliance: 0.011 },
    j3: { leverMm: 145, strengthArea: 78, compliance: 0.014 },
    j4: { leverMm: 70, strengthArea: 64, compliance: 0.019 }
  }
});

function forwardKinematics(modelInput = {}, jointDegInput = {}) {
  const model = {
    baseHeight: toFinite(modelInput.baseHeight, DEFAULT_DEMO_ARM_MODEL.baseHeight),
    link2: Math.max(1, toFinite(modelInput.link2, DEFAULT_DEMO_ARM_MODEL.link2)),
    link3: Math.max(1, toFinite(modelInput.link3, DEFAULT_DEMO_ARM_MODEL.link3)),
    tool: Math.max(0, toFinite(modelInput.tool, DEFAULT_DEMO_ARM_MODEL.tool))
  };

  const j1 = toFinite(jointDegInput.j1, 0);
  const j2 = toFinite(jointDegInput.j2, 0);
  const j3 = toFinite(jointDegInput.j3, 0);
  const j4 = toFinite(jointDegInput.j4, 0);

  const t1 = j1 * DEG2RAD;
  const t2 = j2 * DEG2RAD;
  const t23 = (j2 + j3) * DEG2RAD;
  const t234 = (j2 + j3 + j4) * DEG2RAD;

  const radial =
    model.link2 * Math.cos(t2) +
    model.link3 * Math.cos(t23) +
    model.tool * Math.cos(t234);
  const y =
    model.baseHeight +
    model.link2 * Math.sin(t2) +
    model.link3 * Math.sin(t23) +
    model.tool * Math.sin(t234);

  return {
    tcp: {
      x: radial * Math.cos(t1),
      y,
      z: radial * Math.sin(t1)
    }
  };
}

function inverseKinematics(modelInput = {}, targetInput = {}, options = {}) {
  const model = {
    baseHeight: toFinite(modelInput.baseHeight, DEFAULT_DEMO_ARM_MODEL.baseHeight),
    link2: Math.max(1, toFinite(modelInput.link2, DEFAULT_DEMO_ARM_MODEL.link2)),
    link3: Math.max(1, toFinite(modelInput.link3, DEFAULT_DEMO_ARM_MODEL.link3)),
    tool: Math.max(0, toFinite(modelInput.tool, DEFAULT_DEMO_ARM_MODEL.tool)),
    wristPitchDeg: toFinite(modelInput.wristPitchDeg, DEFAULT_DEMO_ARM_MODEL.wristPitchDeg)
  };

  const target = {
    x: toFinite(targetInput.x, 0),
    y: toFinite(targetInput.y, model.baseHeight),
    z: toFinite(targetInput.z, 0)
  };

  const elbow = String(options.elbow || "down").toLowerCase() === "up" ? "up" : "down";
  const wristPitchDeg = toFinite(options.wristPitchDeg, model.wristPitchDeg);
  const wristPitch = wristPitchDeg * DEG2RAD;

  const yaw = Math.atan2(target.z, target.x);
  const radial = Math.hypot(target.x, target.z);
  const planarY = target.y - model.baseHeight;
  const wristX = radial - model.tool * Math.cos(wristPitch);
  const wristY = planarY - model.tool * Math.sin(wristPitch);

  const l2 = model.link2;
  const l3 = model.link3;
  const dist2 = wristX * wristX + wristY * wristY;
  const dist = Math.sqrt(Math.max(0, dist2));
  const minReach = Math.abs(l2 - l3);
  const maxReach = l2 + l3;
  const reachable = dist >= minReach - 1e-6 && dist <= maxReach + 1e-6;

  const c3Raw = (dist2 - l2 * l2 - l3 * l3) / (2 * l2 * l3);
  const c3 = clamp(c3Raw, -1, 1);
  const s3Mag = Math.sqrt(Math.max(0, 1 - c3 * c3));
  const s3 = elbow === "up" ? s3Mag : -s3Mag;

  const theta3 = Math.atan2(s3, c3);
  const theta2 = Math.atan2(wristY, wristX) - Math.atan2(l3 * s3, l2 + l3 * c3);
  const theta4 = wristPitch - theta2 - theta3;

  const jointDeg = {
    j1: yaw * RAD2DEG,
    j2: theta2 * RAD2DEG,
    j3: theta3 * RAD2DEG,
    j4: theta4 * RAD2DEG
  };

  const fk = forwardKinematics(model, jointDeg);
  const error = {
    x: target.x - fk.tcp.x,
    y: target.y - fk.tcp.y,
    z: target.z - fk.tcp.z
  };

  return {
    reachable,
    minReach,
    maxReach,
    dist,
    jointDeg,
    errorNorm: Math.hypot(error.x, error.y, error.z)
  };
}

function calcNodeStress(model, section, payloadN, angleDeg, couplingDeg = 0) {
  const absAngle = Math.abs(toFinite(angleDeg, 0));
  const absCoupling = Math.abs(toFinite(couplingDeg, 0));
  const angleFactor = 1 + 0.75 * Math.sin((absAngle * Math.PI) / 180) ** 2;
  const dynamicFactor = 1 + model.dynamicGain * (absCoupling / 120);

  const pseudoMoment = payloadN * section.leverMm * angleFactor * dynamicFactor;
  const stressMpa = pseudoMoment / section.strengthArea;
  const stressRatio = stressMpa / model.yieldStressMpa;
  const deformationMm = (payloadN * section.leverMm * section.compliance * angleFactor) / 100;

  return {
    stressMpa,
    stressRatio,
    deformationMm
  };
}

function evaluatePseudoFea(modelInput = {}, input = {}) {
  const model = {
    yieldStressMpa: Math.max(1, toFinite(modelInput.yieldStressMpa, DEFAULT_PSEUDO_FEA_MODEL.yieldStressMpa)),
    dynamicGain: clamp(toFinite(modelInput.dynamicGain, DEFAULT_PSEUDO_FEA_MODEL.dynamicGain), 0, 2),
    payloadScale: Math.max(0, toFinite(modelInput.payloadScale, DEFAULT_PSEUDO_FEA_MODEL.payloadScale)),
    sections: DEFAULT_PSEUDO_FEA_MODEL.sections
  };

  const payloadNewton = Math.max(0, toFinite(input.payloadNewton, 0)) * model.payloadScale;
  const joints = input.jointDeg || {};
  const j1 = toFinite(joints.j1, 0);
  const j2 = toFinite(joints.j2, 0);
  const j3 = toFinite(joints.j3, 0);
  const j4 = toFinite(joints.j4, 0);

  const byTarget = {
    j2: calcNodeStress(model, model.sections.j2, payloadNewton, j2, j3),
    j3: calcNodeStress(model, model.sections.j3, payloadNewton, j2 + j3, j4),
    j4: calcNodeStress(model, model.sections.j4, payloadNewton, j2 + j3 + j4, j1)
  };

  const maxRatio = Math.max(byTarget.j2.stressRatio, byTarget.j3.stressRatio, byTarget.j4.stressRatio);
  const maxStressMpa = Math.max(byTarget.j2.stressMpa, byTarget.j3.stressMpa, byTarget.j4.stressMpa);
  const totalDeformationMm = byTarget.j2.deformationMm + byTarget.j3.deformationMm + byTarget.j4.deformationMm;

  return {
    byTarget,
    summary: {
      maxRatio,
      maxStressMpa,
      totalDeformationMm
    }
  };
}

function metricToneColor(ratio) {
  const r = clamp(toFinite(ratio, 0), 0, 1);
  if (r < 0.42) return "ok";
  if (r < 0.75) return "warn";
  return "bad";
}

function feaBadgeTone(maxRatio) {
  const r = toFinite(maxRatio, 0);
  if (r < 0.45) return "ok";
  if (r < 0.8) return "warn";
  return "bad";
}

function setBadge(el, text, tone) {
  if (!el) return;
  el.textContent = text;
  el.className = `badge tone-${tone || "neutral"}`;
}

function setMeter(fillEl, ratio, tone) {
  if (!fillEl) return;
  const r = clamp(toFinite(ratio, 0), 0, 1);
  fillEl.style.width = `${(r * 100).toFixed(1)}%`;
  if (tone === "ok") fillEl.style.background = "#32c46d";
  else if (tone === "warn") fillEl.style.background = "#f0a31f";
  else if (tone === "bad") fillEl.style.background = "#e34f45";
  else fillEl.style.background = "#9ab0cc";
}

function fmt(n, d = 3) {
  return toFinite(n, 0).toFixed(d);
}

function normalizeGuards(minRaw, maxRaw) {
  const a = clampInt(minRaw, 0, 1000);
  const b = clampInt(maxRaw, 0, 1000);
  return { min: Math.min(a, b), max: Math.max(a, b) };
}

function readInputNumber(id, fallback = 0) {
  const el = document.getElementById(id);
  return toFinite(el ? el.value : fallback, fallback);
}

function update() {
  const alerts = [];

  const ik = inverseKinematics(
    DEFAULT_DEMO_ARM_MODEL,
    {
      x: readInputNumber("ikX", 0),
      y: readInputNumber("ikY", 0),
      z: readInputNumber("ikZ", 0)
    },
    {
      elbow: document.getElementById("ikElbow")?.value || "down",
      wristPitchDeg: readInputNumber("ikWristPitch", 0)
    }
  );

  const ikReachBadge = document.getElementById("ikReachBadge");
  const ikReachText = document.getElementById("ikReachText");
  const ikReachTone = ik.reachable ? "ok" : "bad";
  setBadge(ikReachBadge, ik.reachable ? "IK reachable" : "IK unreachable", ikReachTone);
  if (ikReachText) {
    ikReachText.textContent = `dist=${fmt(ik.dist, 2)} mm | range=[${fmt(ik.minReach, 2)}, ${fmt(ik.maxReach, 2)}]`;
  }
  if (!ik.reachable) {
    alerts.push({ tone: "bad", text: "IK target is outside workspace." });
  }

  const ikErrorNorm = Math.max(0, readInputNumber("ikErrorNorm", ik.errorNorm));
  const ikErrorRatio = clamp(ikErrorNorm / 40, 0, 1);
  const ikErrorTone = metricToneColor(ikErrorRatio);
  setBadge(document.getElementById("ikErrorBadge"), `IK error ${ikErrorTone.toUpperCase()}`, ikErrorTone);
  const ikErrorText = document.getElementById("ikErrorText");
  if (ikErrorText) {
    ikErrorText.textContent = `ratio=error/40=${fmt(ikErrorRatio, 3)} (0.42/0.75 thresholds)`;
  }
  setMeter(document.getElementById("ikErrorFill"), ikErrorRatio, ikErrorTone);
  if (ikErrorTone !== "ok") {
    alerts.push({
      tone: ikErrorTone,
      text: `IK tracking error tone is ${ikErrorTone} (error=${fmt(ikErrorNorm, 2)} mm).`
    });
  }

  const fea = evaluatePseudoFea(DEFAULT_PSEUDO_FEA_MODEL, {
    payloadNewton: readInputNumber("feaPayload", 0),
    jointDeg: {
      j1: readInputNumber("feaJ1", 0),
      j2: readInputNumber("feaJ2", 0),
      j3: readInputNumber("feaJ3", 0),
      j4: readInputNumber("feaJ4", 0)
    }
  });
  const maxRatio = fea.summary.maxRatio;
  const feaTone = feaBadgeTone(maxRatio);
  setBadge(document.getElementById("feaBadge"), `Pseudo-FEA ${feaTone.toUpperCase()}`, feaTone);
  const feaText = document.getElementById("feaText");
  if (feaText) {
    feaText.textContent =
      `maxRatio=${fmt(maxRatio, 3)} | maxStress=${fmt(fea.summary.maxStressMpa, 2)} MPa | deformation=${fmt(fea.summary.totalDeformationMm, 3)} mm`;
  }
  if (feaTone !== "ok") {
    alerts.push({
      tone: feaTone,
      text: `Pseudo-FEA max ratio ${fmt(maxRatio, 3)} is in ${feaTone} zone.`
    });
  }

  const feaBody = document.querySelector("#feaTable tbody");
  if (feaBody) {
    feaBody.innerHTML = "";
    ["j2", "j3", "j4"].forEach((k) => {
      const row = document.createElement("tr");
      const node = fea.byTarget[k];
      row.innerHTML = `<td>${k}</td><td>${fmt(node.stressRatio, 3)}</td><td>${fmt(node.stressMpa, 2)}</td><td>${fmt(node.deformationMm, 3)}</td>`;
      feaBody.appendChild(row);
    });
  }

  const guards = normalizeGuards(readInputNumber("guardMin", 0), readInputNumber("guardMax", 1000));
  const cmd = clampInt(readInputNumber("guardCmd", 500), 0, 1000);
  const clamped = clampInt(cmd, guards.min, guards.max);
  const guardTone = clamped === cmd ? "ok" : "warn";
  setBadge(document.getElementById("guardBadge"), clamped === cmd ? "Within guard" : "Guard clamped", guardTone);
  const guardText = document.getElementById("guardText");
  if (guardText) {
    guardText.textContent = `command=${cmd} -> applied=${clamped} | guard=[${guards.min}, ${guards.max}]`;
  }
  if (clamped !== cmd) {
    alerts.push({ tone: "warn", text: `Servo command was clamped by guard range (${cmd} -> ${clamped}).` });
  }

  const shiftMm = Math.max(0, readInputNumber("pivotShift", 0));
  const limitMm = Math.max(5, toFinite(readInputNumber("pivotLimit", 280), 280));
  const skipped = shiftMm > limitMm;
  const pivotTone = skipped ? "warn" : "ok";
  setBadge(document.getElementById("pivotBadge"), skipped ? "shift_too_large (skipped)" : "pivot update applied", pivotTone);
  const pivotText = document.getElementById("pivotText");
  if (pivotText) {
    pivotText.textContent = `shift=${fmt(shiftMm, 2)} mm | limit=${fmt(limitMm, 2)} mm`;
  }
  if (skipped) {
    alerts.push({ tone: "warn", text: "Auto pivot infer skipped because shift exceeds maxAutoShiftMm." });
  }

  const trendErrorNorm = Math.max(0, readInputNumber("trendError", 0));
  const trendRatioNorm = Math.max(0, readInputNumber("trendRatio", 0));
  const trendDefNorm = Math.max(0, readInputNumber("trendDef", 0));

  const nErr = trendErrorNorm / 40;
  const nRatio = trendRatioNorm;
  const nDef = trendDefNorm / 18;

  const errTone = nErr < 1 ? "ok" : "warn";
  const ratioTone = nRatio < 1 ? "ok" : "warn";
  const defTone = nDef < 1 ? "ok" : "warn";

  setMeter(document.getElementById("trendErrorFill"), Math.min(nErr, 1), errTone);
  setMeter(document.getElementById("trendRatioFill"), Math.min(nRatio, 1), ratioTone);
  setMeter(document.getElementById("trendDefFill"), Math.min(nDef, 1), defTone);

  const trendErrorText = document.getElementById("trendErrorText");
  const trendRatioText = document.getElementById("trendRatioText");
  const trendDefText = document.getElementById("trendDefText");
  if (trendErrorText) trendErrorText.textContent = `norm=${fmt(nErr, 3)}`;
  if (trendRatioText) trendRatioText.textContent = `norm=${fmt(nRatio, 3)}`;
  if (trendDefText) trendDefText.textContent = `norm=${fmt(nDef, 3)}`;

  if (nErr >= 1 || nRatio >= 1 || nDef >= 1) {
    alerts.push({
      tone: "warn",
      text: "At least one trend metric crossed the chart warn line (normalized value >= 1.0)."
    });
  }

  const feed = document.getElementById("alertFeed");
  if (feed) {
    feed.innerHTML = "";
    if (alerts.length === 0) {
      const li = document.createElement("li");
      li.className = "alert-ok";
      li.textContent = "No warning is currently triggered.";
      feed.appendChild(li);
    } else {
      alerts.forEach((item) => {
        const li = document.createElement("li");
        li.className = item.tone === "bad" ? "alert-bad" : item.tone === "warn" ? "alert-warn" : "alert-ok";
        li.textContent = item.text;
        feed.appendChild(li);
      });
    }
  }
}

function boot() {
  const inputs = document.querySelectorAll("input, select");
  inputs.forEach((el) => {
    el.addEventListener("input", update);
    el.addEventListener("change", update);
  });
  update();
}

boot();
