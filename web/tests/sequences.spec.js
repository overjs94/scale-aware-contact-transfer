import { test, expect } from "@playwright/test";
import { readFileSync } from "node:fs";
import { createHash } from "node:crypto";

const directory = "dist/evaluation/sequences/";
const raw = path => readFileSync(directory + path);
const read = path => JSON.parse(raw(path));
const digest = path => createHash("sha256").update(raw(path)).digest("hex");
const trials = read("trials.json");

test("18 native traces, models, packed visuals and Cycles provenance", () => {
  expect(Object.keys(trials)).toEqual(["panel","box","assembly","mix","rby"]);
  for (const [task, study] of Object.entries(trials)) {
    const mixed = ["rby","mix"].includes(task);
    expect(study.runs.length).toBe(mixed ? 6 : 2);
    const still = "stills/" + study.poster + "-" + study.posterIndex;
    const info = read(still + ".json");
    expect(digest(still + ".jpg")).toBe(info.sha256);
    for (const run of study.runs) {
      const path = "data/" + run.id + ".json";
      expect(digest(path)).toBe(run.clip_sha256);
      const clip = read(path);
      expect(clip.provenance.plan_id).toBe(run.plan_id);
      const proof = JSON.parse(readFileSync("../docs/validation/sequence-cito/" + task + "/" + run.solver + "/" + run.mode + ".json"));
      expect(clip.provenance.execution_sha256).toBe(proof.execution_sha256);
      expect(proof.execution_passed).toBe(run.passed);
      if (study.poster === run.id) {
        expect(info.recording_sha256).toBe(run.clip_sha256);
        expect(info.execution_sha256).toBe(clip.provenance.execution_sha256);
        expect(clip.times[study.posterIndex]).toBe(study.at);
      }
      expect(clip.q.length).toBe(clip.times.length);
      expect(clip.times.every((x,i) => !i || x > clip.times[i-1])).toBeTruthy();
      expect(clip.keyframes.length).toBe(run.intervals.length+1);
      expect(clip.instances.flatMap(s=>s.q_indices)).toEqual(clip.q[0].map((_,i)=>i));
      expect(run.intervals.reduce((v,r) => v+r.cost,0)).toBeCloseTo(study.summary[run.solver].objective,7);
      if (mixed) {
        expect(run.point_mu).toBe(proof.native_point_mu);
        expect(run.control).toBe(proof.control);
      }
    }
  }
  for (const [id,group] of Object.entries(read("mesh/manifest.json"))) {
    expect(digest("mesh/"+id+".bin")).toBe(group.sha256);
    for (const file of group.licenses) expect(raw("../../models/"+file).length).toBeGreaterThan(100);
  }
});

test("3D sequence player uses local visual meshes, solver selection and measured load diagnostics", async ({page}) => {
  test.setTimeout(300000);
  const errors = [];
  page.on("pageerror", e => errors.push(e.message));
  page.on("response", response => {
    if (response.status() >= 400 || !response.url().includes("127.0.0.1")) errors.push(response.url());
  });
  await page.setViewportSize({width:1080,height:800});
  const ready = id => expect(page.locator("canvas")).toHaveAttribute("data-run", id);
  await page.goto("/evaluation/sequences/");
  await ready("panel-ci-ddp-execution");
  await expect(page.locator("#mode")).toBeDisabled();
  await page.locator("#keys button").nth(3).click();
  await expect(page.locator("#clock")).toContainText("13.00 s");
  await page.locator("#solver").selectOption("ipopt");
  await ready("panel-ipopt-execution");
  await expect(page.locator("#clock")).toContainText("13.00 s");
  await page.locator("#play").click();
  await expect(page.locator("#play")).toHaveText("Pause");
  await page.locator("#play").click();
  for (const task of ["box","assembly","rby","mix"]) {
    await page.locator("#tasks button[value="+task+"]").click();
    await ready(task+"-ipopt-execution");
    await expect(page.locator("#intervals .implicit")).toHaveCount(task==="box"?0:1);
  }
  await expect(page.locator("#pass")).toHaveText("Physics Fail");
  await page.locator("#mode").selectOption("material");
  await ready("mix-ipopt-material");
  await expect(page.locator("#outcome")).toContainText("92.05%");
  await expect(page.locator("#limits")).toContainText("0.0387");
  await page.locator("#pair button").first().click();
  await ready("mix-ci-ddp-material");
  await expect(page.locator("#pass")).toHaveText("Physics Pass");
  await expect(page).toHaveURL(/task=mix&solver=ci-ddp&mode=material/);
  await page.locator("#mode").selectOption("admittance");
  await ready("mix-ci-ddp-admittance");
  await expect(page.locator("#pass")).toHaveText("Physics Fail");
  await page.setViewportSize({width:375,height:820});
  expect(await page.evaluate(()=>document.documentElement.scrollWidth)).toBeLessThanOrEqual(375);
  expect(errors).toEqual([]);
});
