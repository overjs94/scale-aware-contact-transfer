const byId = id => document.getElementById(id);
const tasks = {
  panel: ['01', 'Panel reorientation', 'An edge gripper and two spherical tips lift a free panel, rotate it and transfer the load to a four-post jig.', '1 gripper · 2 point contacts'],
  box: ['02', 'Free box opening', 'Two arms support the moving box while the third opens its passive hinged lid. The box base is free to move.', '2 grippers · 1 point contact'],
  assembly: ['03', 'Table leg insertion', 'Two arms stabilize the tabletop while a gripper aligns and inserts the leg. Fixed cradle pads mark the initial supports.', '2 grippers · 1 point contact']
};
const phases = {
  lift:'Lift', reorient:'Reorient', opening:'Open lid', open_done:'Hold open',
  align_leg:'Align tenon', insert_leg:'Insert leg'
};
const labels = {
  base:'Baseline', expand:'SX expansion', 'expand-spral':'SX + SPRAL',
  minimum_acceleration:'Minimum acceleration', fddp:'FDDP'
};
const stage = {source:'III-B · Source',target:'III-C · Target',cito:'IV · CITO'};
const taskNames = {panel:'Panel', box:'Box', assembly:'Assembly'};

function displayTask(data, task, index) {
  const [number, title, description, roles] = tasks[task];
  byId('number').textContent = 'Task ' + number + ' / 03   ·   3 Panda arms';
  byId('taskTitle').textContent = title;
  byId('description').textContent = description;
  byId('roles').textContent = roles;
  byId('replay').href = '../?model=research_full_' + task;
  for (const button of document.querySelectorAll('#tasks button')) {
    button.setAttribute('aria-pressed', String(button.dataset.task === task));
    button.onclick = () => displayTask(data,button.dataset.task,1);
  }
  const frames = data.gallery[task];
  const selector = byId('frames');
  selector.replaceChildren();
  frames.forEach((frame,i) => {
    const button = document.createElement('button');
    button.textContent = phases[frame.phase];
    const time = document.createElement('span');
    time.textContent = frame.time.toFixed(3)+' s';
    button.append(time);
    button.onclick = () => showFrame(i);
    selector.append(button);
  });
  function showFrame(i) {
    const frame = frames[i];
    const path = './stills/'+frame.file;
    byId('photo').alt = title+' · '+phases[frame.phase]+' at '+frame.time.toFixed(3)+' seconds';
    byId('photo').src = path+'.jpg';
    byId('full').href = path+'.jpg';
    byId('metadata').href = path+'.json';
    byId('stamp').textContent = 'Cycles  /  MuJoCo sample '+frame.sample;
    Array.from(selector.children).forEach((b,k)=>b.setAttribute('aria-pressed',String(k===i)));
    const url = new URL(location.href);
    url.searchParams.set('task',task);
    url.searchParams.set('frame',String(i));
    history.replaceState(null,'',url);
  }
  showFrame(index);
}

function drawComparison(d) {
  const node = document.createElement('div');
  const profiles = Object.entries(d.profiles);
  const maximum = Math.max(...profiles.map(([,p])=>p.seconds?.median || 0));
  const detail = [];
  for (const [name,group] of profiles) {
    const line = document.createElement('div');
    line.className = 'line';
    line.textContent = labels[name];
    const count = document.createElement('span');
    count.textContent = group.passed+'/'+d.rounds+' passed';
    line.append(count);
    node.append(line);
    if (!group.passed) continue;
    const bar = document.createElement('div');
    bar.className = 'bar '+name;
    const track = document.createElement('span');
    const fill = document.createElement('i');
    fill.style.width = (100*group.seconds.median/maximum)+'%';
    track.append(fill);
    const value = document.createElement('b');
    value.textContent = group.seconds.median.toFixed(3)+' s';
    const speed = document.createElement('small');
    speed.textContent = name===d.baseline ? 'reference' : group.matched
      ? group.wall_speedup.toFixed(2)+'×' : 'unmatched';
    const metric = d.metric==='rho'?'ρ':'J';
    const p = document.createElement('p');
    p.textContent = labels[name]+' · '+group.seconds.low.toFixed(3)+'–'+group.seconds.high.toFixed(3)
      +' s · median '+metric+' = '+group[d.metric].median.toFixed(9)+'.';
    detail.push(p);
    bar.append(track,value,speed);
    node.append(bar);
  }
  const details = document.createElement('details');
  const heading = document.createElement('summary');
  heading.textContent = stage[d.stage]+' · '+taskNames[d.task]+' K'+d.index+
    (d.stage==='cito'?' → K'+(d.index+1):'');
  details.append(heading,...detail);
  // Keep the bars visible while the numerical detail is collapsed.
  const block = document.createElement('div');
  block.className = 'comparison';
  block.append(details,node);
  byId('timings').append(block);
}

function row(id,values) {
  const tr = byId(id).insertRow();
  for (const value of values) {
    const cell = tr.insertCell();
    cell.textContent = value;
    if (value==='Pass') cell.className='pass';
  }
}

function draw(data) {
  const params = new URL(location.href).searchParams;
  const task = params.get('task');
  displayTask(data,Object.hasOwn(tasks,task)?task:'panel',params.get('frame')==='0'?0:1);
  for (const group of data.timings) drawComparison(group);
  for (const p of data.panel) {
    row('panelResults',[labels[p.seed] || 'Archived plan',p.seed?'K'+p.index+' → K'+(p.index+1):'Unchanged',
      p.peak_mm.toFixed(3)+' mm',p.final_mm.toFixed(4)+' mm',p.support_N.toFixed(2)+' N',
      p.passed && p.released ? 'Pass' : 'Fail']);
  }
  const g = data.grasp;
  byId('grasp').textContent = 'In a separate '+Math.round(g.mass_kg*1000)+' g block test, the same finger commands produced '
    +(1000*g.pads_on.drop_m).toFixed(3)+' mm of drop with pad contact and '
    +(1000*g.pads_off.drop_m).toFixed(3)+' mm with pad contact disabled over '+Math.round(g.duration_s*1000)+' ms.';
  for (const [key,label] of Object.entries(taskNames)) {
    row('sourceResults',[label,data.sources[key+'/representative'].join(' / '),
      data.sources[key+'/functional_sites']?.join(' / ') || 'Not used']);
  }
  document.querySelector('section.hero').hidden = false;
  byId('status').hidden = true;
}

try {
  const response = await fetch('./evidence.json');
  if (!response.ok) throw Error('Evidence HTTP '+response.status);
  draw(await response.json());
} catch (error) {
  byId('status').textContent = 'Could not load the evidence file. Reload this page to retry.';
  console.error(error);
}
