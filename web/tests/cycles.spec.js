import {test, expect} from "@playwright/test";
import {readFileSync} from "node:fs";
import {createHash} from "node:crypto";

const file = path => readFileSync("dist/"+path);
const read = path => JSON.parse(file(path));
const hash = path => createHash("sha256").update(file(path)).digest("hex");
const catalog = read("cycles/index.json");
const cases = read("evaluation/sequences/trials.json");
const paths = new Map(read("data/index.json").models.map(m=>[m.id,"data/"+m.id+".json"]));
for(const study of Object.values(cases)) for(const r of study.runs)
  paths.set(r.id,"evaluation/sequences/data/"+r.id+".json");

test("each Cycles frame belongs to its own source, sample and calibrated camera", () => {
  expect(catalog.map(r=>r.id).sort()).toEqual([...paths.keys()].sort());
  for(const row of catalog) {
    const data = read(paths.get(row.id));
    const shot = read("cycles/"+row.id+".json");
    expect(shot.recording_id).toBe(data.id);
    expect(shot.recording_sha256).toBe(hash(paths.get(row.id)));
    expect(shot.engine).toBe("Blender Cycles");
    expect(shot.frames).toHaveLength(1);
    expect(shot.frames[0].index).toBe(row.index);
    expect(shot.times[0]).toBe(data.times[row.index]);
    expect(shot.frames[0].time_s).toBe(row.time_s);
    expect(shot.frames[0].sha256).toBe(hash("cycles/"+row.file));
    expect(Math.hypot(...shot.camera_world.slice(0,3).map(r=>r[3]))).toBeGreaterThan(.01);
  }
  const studio=read("cycles/studio/studio.json");
  for(const map of [studio.environment,...Object.values(studio.maps)])
    expect(hash("cycles/studio/"+map.file)).toBe(map.sha256);
  const dir="cycles/mix-demo/";
  const demo=read(dir+"mix-trace.json");
  expect(hash(dir+demo.movie.file)).toBe(demo.movie.sha256);
  expect(demo.movie.sample_indices).toEqual(demo.indices);
  expect(demo.indices).toHaveLength(17);
  for (const frame of demo.frames) expect(hash(dir+frame.file)).toBe(frame.sha256);
});

test("gallery links solver-specific measurements on mobile", async ({page})=>{
  await page.setViewportSize({width:390,height:830});
  await page.goto("/evaluation/gallery/");
  await expect(page.locator("#cards article")).toHaveCount(paths.size);
  await page.getByRole("button",{name:"Solver trials"}).click();
  await expect(page.locator("#cards article")).toHaveCount(18);
  await page.locator("#search").fill("mix-ci-ddp-material");
  await expect(page.locator("#cards article")).toHaveCount(1);
  await expect(page.locator("#cards article>a")).toHaveAttribute("href",/task=mix&solver=ci-ddp&mode=material/);
  await expect.poll(()=>page.locator("#cards img").evaluate(img=>img.naturalWidth)).toBe(720);
  expect(await page.evaluate(()=>document.documentElement.scrollWidth)).toBeLessThanOrEqual(390);
});

test("Cycles still and interactive timeline use the same recorded disturbance",async({page})=>{
  await page.route("https://raw.githubusercontent.com/**",route=>route.abort());
  await page.goto("/?model=research_source_margin_on_slow_up4");
  const photo = page.locator(".cycles-view");
  await expect(photo).toBeVisible();
  await expect(photo.locator("svg path").first()).toBeAttached();
  await expect(photo.locator("a")).toContainText("N");
  await page.locator(".cycles-switch").click();
  await expect(photo).toBeHidden();
  await page.locator(".cycles-switch").click();
  await expect(photo).toBeVisible();
  await page.locator("#play").click();
  await expect(photo).toBeHidden();
});
