import * as THREE from "three";
import {activeWrenches, disturbedObject} from "./disturbance.js";

const ns = "http://www.w3.org/2000/svg";
function glyph(tag,attrs) {
  const node = document.createElementNS(ns,tag);
  for (const [name,value] of Object.entries(attrs)) node.setAttribute(name,value);
  return node;
}

// The path tracer exports its exact camera-to-world transform in metres.
// Project the measured application point and world-frame wrench onto that still.
function arrows(svg, data, shot, frame) {
  svg.replaceChildren();
  const [width,height] = shot.resolution;
  svg.setAttribute("viewBox", "0 0 " + width + " " + height);
  const view = new THREE.Matrix4().set(...shot.camera_world.flat()).invert();
  const project = p => {
    const v = p.clone().applyMatrix4(view);
    const scale = -width * shot.lens_mm / (36 * v.z);
    return new THREE.Vector2(width/2+scale*v.x, height/2-scale*v.y);
  };
  const labels = [];
  for (const {pulse,force,moment} of activeWrenches(data.external_disturbances || [],frame.time_s)) {
    const pose = disturbedObject(data.objects || [],pulse.body)?.poses?.[frame.index];
    if (!pose) continue;
    const origin = new THREE.Vector3().fromArray(pulse.point_body_m || [0,0,0])
      .applyQuaternion(new THREE.Quaternion().fromArray(pose,3)).add(new THREE.Vector3().fromArray(pose));
    for (const [xyz,color,unit] of [[force,"#ef4d16","N"],[moment,"#8053f1","N·m"]]) {
      const v = new THREE.Vector3(...xyz);
      if (v.length() < 1e-6) continue;
      labels.push(v.length().toFixed(2) + " " + unit);
      const start = project(origin);
      const d = project(origin.clone().addScaledVector(v,.05/v.length())).sub(start);
      svg.append(glyph("circle",{cx:start.x,cy:start.y,r:5,fill:color,stroke:"white"}));
      if (d.length() < .001) continue;
      const line = glyph("path",{d:"M0 0H62 M50 -8L62 0L50 8",fill:"none",stroke:color,
        "stroke-linecap":"round","stroke-linejoin":"round","stroke-width":5,
        transform:"translate("+start.x+" "+start.y+") rotate("+d.angle()*180/Math.PI+")"});
      svg.append(line);
    }
  }
  return labels.join(" · ");
}

export function cyclesView(box, base, onPhoto, embedded=false) {
  const root = document.createElement("div");
  root.className = "cycles-view";
  root.hidden = true;
  const image = document.createElement("img"), svg = glyph("svg",{"aria-hidden":true});
  image.draggable = false;
  const caption = document.createElement("a");
  caption.target = "_blank";
  caption.rel = "noopener";
  root.append(image,svg,caption);
  const toggle = document.createElement("button");
  toggle.className = "cycles-switch";
  toggle.hidden = true;
  toggle.type = "button";
  box.append(root,toggle);
  let revision=0, wanted=false, frame=null;
  function interactive() {
    wanted=false;
    root.hidden=true;
    box.classList.remove("show-cycles");
    toggle.textContent="Cycles still";
    toggle.setAttribute("aria-pressed","false");
  }
  function photo() {
    wanted=true;
    if (!frame) return;
    onPhoto(frame);
    root.hidden=false;
    box.classList.add("show-cycles");
    toggle.textContent="Interactive 3D";
    toggle.setAttribute("aria-pressed","true");
  }
  toggle.onclick=()=>root.hidden?photo():interactive();
  async function load(data, show=true, sha=null) {
    const current=++revision;
    frame=null;
    interactive();
    toggle.hidden=true;
    if (!data || data.live || !/^[a-zA-Z0-9_-]+$/.test(data.id)) return;
    wanted=show;
    try {
      const url=base+data.id+".json";
      const response=await fetch(url);
      if (!response.ok) return;
      const shot=await response.json();
      if (current!==revision) return;
      const f=shot.frames[0];
      if (shot.recording_id!==data.id || (sha && shot.recording_sha256!==sha) ||
          data.times[f.index]!==f.time_s || shot.engine!=="Blender Cycles") return;
      image.alt="Blender Cycles at "+f.time_s.toFixed(3)+" s · "+data.id;
      image.src=base+f.file;
      await image.decode();
      if (current!==revision) return;
      const loads=arrows(svg,data,shot,f);
      caption.textContent="Blender Cycles · "+f.time_s.toFixed(2)+" s"+(loads?" · "+loads:"")+" ↗";
      caption.href=base+f.file;
      frame=f;
      root.dataset.recording=data.id;
      toggle.hidden=embedded;
      if (wanted) photo();
    } catch (error) {
      if (current===revision) console.warn("Cycles still unavailable",error);
    }
  }
  return {load, interactive, photo, get frame(){return frame;}, get visible(){return !root.hidden;}};
}
