import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { createStudio } from "./studio.js";
import { applyRecordedPose, disposeModel, loadURDFModel } from "./urdf-view.js";

async function request(url) {
  const response = await fetch(url);
  if (!response.ok) throw Error("Unavailable asset " + url);
  return response;
}

export async function verified(url, digest) {
  const bytes = await (await request(url)).arrayBuffer();
  const hash = await crypto.subtle.digest("SHA-256", bytes);
  const hex = Array.from(new Uint8Array(hash), v => v.toString(16).padStart(2,"0")).join("");
  if (hex !== digest) throw Error("Mismatched recording or mesh " + url);
  return bytes;
}

const buffers = new Map();
async function unpack(key, entry) {
  const bytes = await verified("mesh/" + key + ".bin", entry.sha256);
  const stream = new Response(bytes).body.pipeThrough(new DecompressionStream("gzip"));
  const data = await new Response(stream).arrayBuffer();
  if (data.byteLength !== entry.bytes) throw Error("Unexpected mesh size");
  return Object.entries(entry.assets).map(([url, asset]) => [url, { data, parts: asset.parts }]);
}

async function meshLibrary(keys) {
  const catalog = await (await request("mesh/manifest.json")).json();
  const groups = await Promise.all(keys.map(key => {
    if (!buffers.has(key)) buffers.set(key, unpack(key, catalog[key]).catch(e => { buffers.delete(key); throw e; }));
    return buffers.get(key);
  }));
  const assets = new Map(groups.flat());
  return (url, material) => {
    const asset = assets.get(url);
    if (!asset) throw Error("Missing packed visual " + url);
    const group = new THREE.Group();
    for (const part of asset.parts) {
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(asset.data, ...part.xyz), 3));
      if (part.normals) {
        geometry.setAttribute("normal", new THREE.BufferAttribute(new Int8Array(asset.data, ...part.normals), 3, true));
      } else geometry.computeVertexNormals();
      const color = part.color ? new THREE.Color(...part.color) : material?.color || 0x444c52;
      group.add(new THREE.Mesh(geometry, new THREE.MeshStandardMaterial({color, side: THREE.DoubleSide})));
    }
    return group;
  };
}

export function createPlayer(canvas) {
  const renderer = new THREE.WebGLRenderer({canvas, antialias:true});
  renderer.setPixelRatio(Math.min(devicePixelRatio, 1.5));
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(38, 1, .025, 50);
  camera.up.set(0,0,1);
  const controls = new OrbitControls(camera, canvas);
  controls.maxPolarAngle = Math.PI * .49;
  controls.minDistance = .12;
  controls.maxDistance = 9;
  const sun = new THREE.DirectionalLight(), rim = new THREE.DirectionalLight();
  sun.position.set(3,-2,5);
  rim.position.set(-2,3,2);
  scene.add(sun, rim, new THREE.HemisphereLight(0xffffff, 0xcbd8d8, .45));
  const gl = renderer.getContext();
  const debug = gl.getExtension("WEBGL_debug_renderer_info");
  const software = !!debug && /swiftshader|llvmpipe/i.test(gl.getParameter(debug.UNMASKED_RENDERER_WEBGL));
  const studio = createStudio(scene, renderer, sun, rim, software);
  studio.set("studio");
  let task, group, models, times;
  let updating = false;
  const draw = () => { if (group && !updating) renderer.render(scene, camera); };
  controls.addEventListener("change", draw);

  function reset() {
    const lift = task === "mix" || task === "rby";
    const azimuth = THREE.MathUtils.degToRad(({mix:-60, rby:-47, panel:-43, assembly:-32, box:-56})[task] ?? -43);
    const elevation = THREE.MathUtils.degToRad(lift ? 20 : 25);
    const distance = (lift ? 2.83 : task === "box" ? 3.12 : 2.82) * Math.max(1, 1.46 / camera.aspect);
    controls.target.set(...(lift ? [.36,.1,.74] : [0,0,.39]));
    const offset = new THREE.Vector3(Math.cos(azimuth)*Math.cos(elevation),
      Math.sin(azimuth)*Math.cos(elevation), Math.sin(elevation));
    camera.position.copy(controls.target).addScaledVector(offset, distance);
    updating = true;
    controls.update();
    updating = false;
    draw();
  }
  function resize() {
    const {clientWidth:w,clientHeight:h} = canvas;
    if (!w || !h) return;
    renderer.setSize(w,h,false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    reset();
  }
  new ResizeObserver(resize).observe(canvas.parentElement);
  resize();

  async function load(key, clip, current) {
    if (task !== key) {
      const components = key === "mix" ? ["visual-rby1_mobile","visual-rb5"]
        : key === "rby" ? ["visual-rby1_mobile","visual-panda"] : ["visual-panda","robotiq_2f85"];
      const visual = await meshLibrary(components);
      if (!current()) return;
      const robots = await Promise.all(clip.instances.map(spec =>
        loadURDFModel("../../" + spec.manifest, "visual", visual)));
      if (!current()) { robots.forEach(disposeModel); return; }
      disposeModel(group);
      group = new THREE.Group();
      robots.forEach((robot,i) => {
        studio.materialize(robot, clip.instances[i].role, "visual");
        group.add(robot);
      });
      for (const fixture of clip.environment) {
        const mesh = new THREE.Mesh(new THREE.BoxGeometry(...fixture.size),
          new THREE.MeshStandardMaterial({color:fixture.color, roughness:.47, metalness:.25}));
        mesh.position.fromArray(fixture.position);
        mesh.quaternion.fromArray(fixture.quaternion_xyzw);
        mesh.castShadow = mesh.receiveShadow = true;
        group.add(mesh);
      }
      task = key;
      reset();
      scene.add(group);
    }
    models = clip.instances.map((spec,i) => ({
      robot: group.children[i],
      data: {...spec, q: clip.q.map(row => spec.q_indices.map(idx => row[idx]))}
    }));
    times = clip.times;
  }
  function show(t) {
    // Keyframe samples can be closer together than the normal display step.
    let lo = 0, hi = times.length - 1;
    while (lo+1 < hi) {
      const mid = (lo+hi) >> 1;
      if (times[mid] <= t) lo = mid;
      else hi = mid;
    }
    const f = THREE.MathUtils.clamp((t-times[lo]) / (times[hi]-times[lo]), 0, 1);
    for (const {robot,data} of models) applyRecordedPose(robot,data,lo+f);
    draw();
  }
  return {load, show, reset};
}
