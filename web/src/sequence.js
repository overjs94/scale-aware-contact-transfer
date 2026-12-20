import { createPlayer, verified } from "./sequence-scene.js";
import { cyclesView } from "./cycles.js";

const el = id => document.getElementById(id);
const taskBar = el("tasks"), solver = el("solver"), mode = el("mode"), play = el("play"), seek = el("seek");
const source = "https://github.com/overjs94/scale-aware-contact-transfer/blob/feat/conic-contact-validation/docs/validation/sequence-cito/";
const names = {"ci-ddp":"CI-DDP", ipopt:"IPOPT"};
const variants = {execution:"Feedforward · μ 0.9", admittance:"Admittance · μ 0.9", material:"Admittance · μ 0.8"};
const label = s => s.replaceAll("_"," ");
const verdict = ok => ok ? "Pass" : "Fail";
const mark = ok => ok ? "pass" : "fail";
const time = s => s.toFixed(2) + " s";
let trials, task, player, generation = 0, frame, position = 0, clip;
const cycles = cyclesView(el("view"), "../../cycles/", shot => {
  if (clip?.id === el("view").querySelector(".cycles-view").dataset.recording) {
    go(shot.time_s, true);
    pause();
  }
});

function button(text, onClick) {
  const b = document.createElement("button");
  b.textContent = text;
  b.onclick = onClick;
  return b;
}

function metric(run) {
  const m = run.metrics;
  if (task === "box") return ["Hinge error", (m.hinge_error_rad * 180 / Math.PI).toFixed(4) + "°"];
  if (task === "assembly") return ["Lateral error", (m.lateral_error_m * 1000).toFixed(4) + " mm"];
  return ["Final error", ((m.final_position_error_m ?? m[0]) * 1000).toFixed(4) + " mm"];
}

function results(study, run, lift) {
  const info = study.summary[run.solver];
  el("platform").textContent = lift ? "Docked lift · 60 mm" : "Three Panda arms";
  el("name").textContent = study.label;
  el("pass").textContent = "Physics " + verdict(run.passed);
  el("pass").className = mark(run.passed);
  const actuators = task === "mix" ? "RBY1 and RB5 use position servos." : "RBY1 uses position servos and Panda uses torque commands.";
  el("control").textContent = lift ? actuators + " " + (run.control === "admittance"
    ? "Tip force errors adjust motion within 6 mm." : "Planned loads provide feedforward.") +
      (run.mode === "material" ? " Tip friction was changed to match planning." : "")
    : "Torque control with joint impedance, planned reactions and hybrid motion–force feedback.";
  el("stats").replaceChildren();
  for (const [title, value] of [[metric(run)[0],metric(run)[1]],["Interval CPU",info.repeat_cpu_s.toFixed(2)+" s"]]) {
    const cell = document.createElement("div");
    cell.append(document.createElement("small"),document.createElement("strong"));
    cell.firstChild.textContent = title;
    cell.lastChild.textContent = value;
    el("stats").append(cell);
  }
  const failed = Object.entries(run.loads || {}).filter(([,v]) => !v.passed).map(([k]) => label(k));
  const outcome = {panel:"The jig takes the load and all tools release.",box:"The passive lid opens on a free box.",
    assembly:"Insertion depth " + (1000 * run.metrics.insertion_depth_m).toFixed(3) + " mm. The gripper releases the leg."};
  el("outcome").textContent = lift ? "Minimum retention " + (100*run.retention).toFixed(2) + "% (required >95%). " +
    (failed.length ? "Load limit exceeded at " + failed.join(", ") + "." : "All measured load checks pass.") : outcome[task];
  el("outcome").className = mark(run.passed);
  el("quantity").textContent = metric(run)[0];
  el("pair").replaceChildren();
  for (const other of study.runs.filter(r => r.mode === run.mode)) {
    const data = study.summary[other.solver];
    const row = el("pair").insertRow();
    if (other === run) row.className = "selected";
    row.insertCell().append(button(names[other.solver], null));
    row.onclick = () => { if (other !== run) select(task,other.solver,other.mode); };
    row.insertCell().textContent = data.repeat_cpu_s.toFixed(2);
    row.insertCell().textContent = data.objective.toFixed(7);
    row.insertCell().textContent = metric(other)[1];
    const check = row.insertCell();
    check.textContent = verdict(other.passed);
    check.className = mark(other.passed);
  }
  el("loads").hidden = !lift;
  el("limits").replaceChildren();
  for (const [id, values] of Object.entries(run.loads || {})) {
    const row = el("limits").insertRow();
    row.insertCell().textContent = label(id);
    row.insertCell().textContent = values.peak_force_violation_N.toFixed(4);
    row.insertCell().textContent = values.peak_moment_violation_Nm.toFixed(4);
    const check = row.insertCell();
    check.textContent = verdict(values.passed);
    check.className = mark(values.passed);
  }
  const count = run.intervals.filter(i => i.method === "restricted_cito").length;
  el("policy").textContent = "Planning passed for all " + run.intervals.length + " intervals. " +
    (run.intervals.length-count) + " fixed-mode TO intervals and " + count +
    " restricted CITO " + (count === 1 ? "interval." : "intervals.") + " Select an interval to inspect its midpoint.";
  el("command").textContent = "python tools/run_sequence.py --task " + task + " --backend " + run.solver +
    " --mode " + run.mode + " --output outputs/" + run.id;
  el("trace").href = "data/" + run.id + ".json";
  el("proof").href = source + task + "/" + run.solver + "/" + run.mode + ".json";
  const still = "stills/" + study.poster + "-" + study.posterIndex + ".jpg";
  el("still").href = el("preview").src = still;
  el("caption").textContent = "Cycles reference · CI-DDP · " + (lift ? variants.material : "Hybrid feedback") +
    " · " + study.at + " s. Open the full frame.";
  el("preview").alt = study.label + " · " + el("caption").textContent;
  el("poster").hidden = study.poster !== run.id;
  el("poster").src = still;
}

function pause() {
  cancelAnimationFrame(frame);
  frame = null;
  play.textContent = position >= +seek.max ? "Replay" : "Play";
}

function go(t, photo=false) {
  if (!photo) cycles.interactive();
  position = Math.min(t, +seek.max);
  player.show(position);
  seek.value = position;
  el("clock").textContent = time(position) + " / " + time(+seek.max);
  const current = clip.keyframes.findLastIndex(k => k.time <= position+.0005);
  Array.from(el("keys").children).forEach((b,i) => b.setAttribute("aria-current",String(i === current)));
}

play.onclick = () => {
  if (frame) return pause();
  if (cycles.visible) go(0);
  if (position >= +seek.max) go(0);
  play.textContent = "Pause";
  const start = performance.now() - 1000 * position;
  function tick(now) {
    go(Math.max(0,(now-start)/1000));
    if (position >= +seek.max) pause();
    else frame = requestAnimationFrame(tick);
  }
  frame = requestAnimationFrame(tick);
};
seek.oninput = () => { go(+seek.value); pause(); };
el("camera").onclick = () => player.reset();
solver.onchange = mode.onchange = () => select(task,solver.value,mode.value);

async function select(key, backend, variant) {
  const showStill = !task || task !== key || cycles.visible;
  cycles.load(null);
  const seq = ++generation;
  const current = () => generation === seq;
  const initialTime = task === key ? position : 0;
  task = key;
  pause();
  const study = trials[key], lift = !!study.runs[0].loads;
  const options = lift ? variants : {execution:"Hybrid motion–force"};
  const run = study.runs.find(r => r.solver === backend && r.mode === variant);
  if (!run) throw Error("Unavailable trial");
  for (const b of taskBar.children) b.setAttribute("aria-pressed",String(b.value === key));
  mode.replaceChildren(...Object.entries(options).map(([v,s]) => new Option(s,v)));
  mode.value = variant;
  mode.disabled = !lift;
  solver.value = backend;
  history.replaceState(null,"","?" + new URLSearchParams({task:key,solver:backend,mode:variant}) + location.hash);
  play.disabled = seek.disabled = true;
  el("keys").replaceChildren();
  el("intervals").replaceChildren();
  el("clock").textContent = "";
  el("camera").hidden = true;
  el("status").textContent = "Loading replay…";
  const canvas = document.querySelector("canvas");
  canvas.style.visibility = "hidden";
  canvas.removeAttribute("data-run");
  results(study,run,lift);
  let verifiedClip;
  try {
    const bytes = await verified(el("trace").href,run.clip_sha256);
    if (!current()) return;
    const data = JSON.parse(new TextDecoder().decode(bytes));
    if (data.id !== run.id || data.provenance.plan_id !== run.plan_id) throw Error("Plan identity mismatch");
    verifiedClip = data;
    player ??= createPlayer(canvas);
    await player.load(key,data,current);
    if (!current()) return;
    clip = data;
    seek.max = data.times.at(-1);
    data.keyframes.forEach((k,i) => {
      const b = button("K"+i, () => { go(k.time); pause(); });
      b.title = "K" + i + " · " + label(k.id) + " · " + time(k.time);
      b.setAttribute("aria-label",b.title);
      el("keys").append(b);
    });
    run.intervals.forEach((row,i) => {
      const implicit = row.method === "restricted_cito";
      const b = button("K"+i+" → K"+(i+1)+(implicit ? " · CITO" : " · TO"),
        () => { go((data.keyframes[i].time+data.keyframes[i+1].time)/2); pause(); });
      if (implicit) b.className = "implicit";
      b.title = "Objective " + row.cost.toFixed(7);
      el("intervals").append(b);
    });
    go(initialTime);
    pause();
    el("camera").hidden = play.disabled = seek.disabled = false;
    canvas.style.visibility = "visible";
    canvas.dataset.run = run.id;
    el("poster").hidden = true;
    el("status").textContent = "3D · MuJoCo " + data.provenance.engine;
    cycles.load(data,showStill,run.clip_sha256);
  } catch (error) {
    if (!current()) return;
    if (verifiedClip) {
      clip = null;
      cycles.load(verifiedClip,true,run.clip_sha256);
    }
    el("status").textContent = "3D unavailable · see data below";
    console.error(error);
  }
}

async function start() {
  trials = await (await fetch("trials.json")).json();
  for (const [key,study] of Object.entries(trials)) {
    const b = button(study.label, () => select(key,solver.value, study.runs[0].loads ? mode.value : "execution"));
    b.value = key;
    taskBar.append(b);
  }
  const params = new URLSearchParams(location.search);
  const key = params.get("task") || "panel";
  if (!Object.hasOwn(trials,key)) throw Error("Unknown task");
  await select(key, params.get("solver") || "ci-ddp", params.get("mode") || "execution");
}

start().catch(error => { el("status").textContent = error.message; console.error(error); });
