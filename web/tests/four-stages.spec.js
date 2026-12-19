import {test,expect} from '@playwright/test';

for(const width of [390,1440]){
  test('measured clamshell and matched comparisons at '+width,async({page})=>{
    const errors=[];
    page.on('pageerror',e=>errors.push(e.message));
    await page.setViewportSize({width,height:900});
    await page.goto('/evaluation/');
    await page.getByRole('link',{name:'Four-stage study'}).click();
    await expect(page.locator('#results')).toBeVisible();
    await expect(page.locator('#selection tr')).toHaveCount(5);
    await expect(page.locator('#decomposition tr')).toHaveCount(2);
    for(const i of [0,1]){
      await page.locator('[data-frame="'+i+'"]').click();
      const img=page.locator('#box');
      await img.evaluate(node=>node.decode());
      expect(await img.evaluate(node=>node.naturalWidth)).toBe(1600);
      const path=await page.locator('#metadata').getAttribute('href');
      const source=await (await page.request.get('/evaluation/four-stages/'+path)).json();
      expect(source.recording_id).toBe('clamshell');
      await expect(page.locator('#time')).toContainText(source.time_s.toFixed(2));
    }
    await expect(page.locator('.watch')).toHaveAttribute('href','../../?model=clamshell');
    await page.locator('[data-task="assembly"]').click();
    await expect(page.locator('#cones tr')).toHaveCount(4);
    await expect(page.locator('#cones')).toContainText('Rejected');
    await page.locator('#study').selectOption('csqp');
    await expect(page.locator('#benchmarks')).toContainText('Unmatched');
    for(const k of ['source','target','box-target','assembly-target','insertion','hinge','lift']){
      await page.locator('#study').selectOption(k);
      expect(await page.locator('#benchmarks tr').count()).toBeGreaterThan(1);
      expect(await page.evaluate(()=>document.documentElement.scrollWidth)).toBeLessThanOrEqual(width);
    }
    expect(errors).toEqual([]);
  });
}

test('replay the two-tray box with pinned Panda and Robotiq visuals',async({page})=>{
  test.skip(!process.env.CT_VISUAL_CACHE,'Integration test requires the pinned visual asset cache');
  const {join,basename}=await import('node:path');
  const {readFile}=await import('node:fs/promises');
  const loaded=new Set();
  await page.route('https://raw.githubusercontent.com/**',async route=>{
    const name=basename(new URL(route.request().url()).pathname);
    const dae=name.endsWith('.dae');
    const path=join(process.env.CT_VISUAL_CACHE,dae?'visual-panda':'robotiq_2f85/assets',name);
    const body=await readFile(path);
    loaded.add(name);
    await route.fulfill({body,contentType:dae?'application/xml':'application/octet-stream',
      headers:{'Access-Control-Allow-Origin':'*'}});
  });
  await page.goto('/?model=clamshell');
  await expect(page.locator('#geometry-status')).toHaveAttribute('data-model','clamshell');
  await expect(page.locator('#geometry-status')).toHaveAttribute('data-state','ready');
  await expect(page.locator('#geometry-mode')).toHaveValue('visual');
  expect(loaded.has('link0.dae') && loaded.has('driver.stl')).toBe(true);
});
