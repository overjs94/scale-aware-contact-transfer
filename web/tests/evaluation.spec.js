import { test, expect } from '@playwright/test';

for (const width of [390, 1440]) {
  test('measured stills, source failures and unmatched solver timings at '+width+'px', async ({page})=>{
    await page.setViewportSize({width, height:900});
    const errors = [];
    page.on('pageerror', e=>errors.push(e.message));
    await page.goto('/evaluation/?task=assembly&frame=0');
    await expect(page.locator('#taskTitle')).toHaveText('Table leg insertion');
    await expect(page.locator('#photo')).toHaveAttribute('src', /assembly-434.jpg$/);
    const evidence = await (await page.request.get('/evaluation/evidence.json')).json();
    for (const [task,frames] of Object.entries(evidence.gallery)) {
      await page.locator('[data-task="'+task+'"]').click();
      for (const [i,f] of frames.entries()) {
        await page.locator('#frames button').nth(i).click();
        const img = page.locator('#photo');
        await img.evaluate(el=>el.decode());
        expect(await img.evaluate(el=>el.naturalWidth)).toBe(1600);
        await expect(img).toHaveAttribute('src','./stills/'+f.file+'.jpg');
        await expect(page.locator('#metadata')).toHaveAttribute('href','./stills/'+f.file+'.json');
        await expect(page.locator('#replay')).toHaveAttribute('href','../?model=research_full_'+task);
        await expect(page).toHaveURL(new RegExp('task='+task+'&frame='+i+'$'));
        expect(await page.evaluate(()=>document.documentElement.scrollWidth)).toBeLessThanOrEqual(width);
      }
    }
    await expect(page.locator('#sourceResults')).toContainText('0 / 10');
    await expect(page.locator('#timings .comparison')).toHaveCount(6);
    await expect(page.locator('#timings .comparison').last()).toContainText('unmatched');
    await page.locator('#timings summary').last().click();
    await expect(page.locator('#timings .comparison').last().locator('p').last()).toContainText('0.481622');
    await expect(page.locator('#panelResults tr')).toHaveCount(4);
    expect(errors).toEqual([]);
  });
}
