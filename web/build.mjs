import { build } from "esbuild";
import { cp, mkdir, rm, readFile, readdir, writeFile } from "node:fs/promises";
import { libraryEntry } from "./src/library.js";
const here = new URL(".", import.meta.url);
await rm(new URL("dist", here), { recursive: true, force: true });
await mkdir(new URL("dist", here), { recursive: true });
await build({
  entryPoints: [new URL("src/app.js", here).pathname],
  bundle: true, minify: true, format: "esm",
  outfile: new URL("dist/app.js", here).pathname,
});
await build({entryPoints:[new URL('src/comparison.js',here).pathname],bundle:true,minify:true,format:'esm',outfile:new URL('dist/comparison.js',here).pathname});
for (const file of ["index.html", "style.css", "cycles.css", "robustness-comparison.html", "comparison.css"])
  await cp(new URL("src/" + file, here), new URL("dist/" + file, here));
await cp(new URL("src/evaluation", here), new URL("dist/evaluation", here), { recursive: true });
await build({
  entryPoints: [new URL("src/sequence.js", here).pathname],
  bundle: true, minify: true, format: "esm",
  outfile: new URL("dist/evaluation/sequences/sequence.js", here).pathname,
});
await cp(new URL("data", here), new URL("dist/data", here), { recursive: true });
await cp(new URL("cycles", here), new URL("dist/cycles", here), { recursive: true });
const readJSON = async path => JSON.parse(await readFile(new URL(path,here),"utf8"));
const library = (await readJSON("data/index.json")).models;
const runs = await readJSON("src/evaluation/sequences/trials.json");
const files = new Set(await readdir(new URL("dist/cycles/",here)));
const frames = [];
async function register(id,category,title,detail,link) {
  if (!files.has(id+".json")) return;
  const shot = await readJSON("dist/cycles/"+id+".json");
  if (shot.recording_id!==id || !files.has(shot.frames[0].file)) throw Error("Invalid Cycles frame "+id);
  frames.push({id,category,title,detail,link,...shot.frames[0]});
}
for (const model of library) {
  const entry=libraryEntry(model);
  await register(model.id,entry.category,entry.title,entry.detail,"../../?model="+encodeURIComponent(model.id));
}
for (const [task,study] of Object.entries(runs)) for (const row of study.runs) {
  const material = row.point_mu ? " · μ "+row.point_mu : "";
  const title = study.label+" · "+row.solver.toUpperCase();
  const detail = row.control.replaceAll("_"," ")+material+" · "+(row.passed?"Physics pass":"Physics fail");
  await register(row.id,"solver",title,detail,"../sequences/?"+new URLSearchParams({task,solver:row.solver,mode:row.mode}));
}
await writeFile(new URL("dist/cycles/index.json",here), JSON.stringify(frames)+"\n");
await cp(new URL("models", here), new URL("dist/models", here), { recursive: true });
await cp(new URL("node_modules/three/LICENSE", here), new URL("dist/THREE-LICENSE.txt", here));
await cp(new URL("URDF-LOADER-LICENSE.txt", here), new URL("dist/URDF-LOADER-LICENSE.txt", here));
console.log("Built contact-transfer viewer.");
