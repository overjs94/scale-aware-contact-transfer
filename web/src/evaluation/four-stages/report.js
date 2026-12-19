const el = id => document.getElementById(id);
const label = {panel:'Panel',box:'Box',assembly:'Assembly',clamshell:'Equal-depth box',panel_csqp:'Panel · CSQP seed'};
const profile = {base:'Baseline', expand:'SX expansion', spral:'SPRAL', 'expand-spral':'SX + SPRAL',
  minimum_acceleration:'Minimum acceleration', ddp:'DDP', fddp:'FDDP', csqp:'CSQP'};
const title = {'box-target':'Box · target K0','assembly-target':'Assembly · target K0',
  source:'Panel · source K0',target:'Panel · target K0',lift:'Panel · lift K1–2',
  csqp:'Panel · CSQP lift K1–2',hinge:'Box · opening K4–5',insertion:'Assembly · K5–6'};
const verdict = passed => passed ? 'Pass' : 'Fail';
function writeRows(id, rows) {
  const body = el(id);
  body.replaceChildren();
  for(const row of rows) {
    const tr = body.insertRow();
    for(const cell of row) tr.insertCell().textContent = cell;
  }
}
function buttons(selector, key, select, initial) {
  const nodes = Array.from(document.querySelectorAll(selector));
  nodes.forEach(node=>node.addEventListener('click',()=>{
    nodes.forEach(b=>b.setAttribute('aria-pressed', String(b===node)));
    select(node.dataset[key]);
  }));
  nodes[initial].click();
}
function show(data) {
  const {box, runs, solvers, capacity, replay, search} = data;
  buttons('[data-frame]', 'frame', i=>{
    const f=data.frames[i];
    el('box').src=f.file+'.jpg';
    el('original').href=f.file+'.jpg';
    el('time').textContent='Cycles · '+f.time.toFixed(2)+' s';
    el('metadata').href=f.file+'.json';
  },1);
  for(const [name,x] of [['Final hinge angle',box.angle.toFixed(2)+'°'],['Target error',box.error.toFixed(2)+'°'],
    ['Duration',box.duration.toFixed(2)+' s'], ['Execution',verdict(box.passed)]]){
    const row=document.createElement('div');
    for(const tag of ['dt','dd']){
      const entry=document.createElement(tag);
      entry.textContent=tag==='dt'?name:x;
      row.append(entry);
    }
    el('measurements').append(row);
  }
  const a=box.ablation;
  el('ablation').textContent='With identical motor inputs for the first '+(1000*a.duration_s).toFixed(0)+
    ' ms, the box base dropped '+(1000*a.on.drop_m).toFixed(2)+' mm with contact and '+
    (1000*a.off.drop_m).toFixed(2)+' mm with robot–object contact disabled. This test covers initial support.';
  writeRows('selection',runs.map(r=>[label[r.run],r.types,r.count,r.rejected,r.pruned,r.complete,r.cost.toFixed(3),verdict(r.passed)]));
  const {exhaustive,bounded,best_bound:best}=search.searches;
  const total=values=>values.reduce((x,y)=>x+y,0).toFixed(6);
  writeRows('decomposition',exhaustive.accepted_candidates.map(c=>[
    c.types.join(''),total(c.keyframe_costs),total(c.transition_costs),c.objective.toFixed(6)]));
  el('discrete').textContent='All three search orders selected '+best.selected_types.join('')+
    ' on the panel with a CSQP seed. Exhaustive search requested '+exhaustive.accepted_interval_requests+
    ' accepted intervals. Input-order and best-bound searches requested '+bounded.accepted_interval_requests+
    ' and '+best.accepted_interval_requests+', respectively. This comparison shares validated stage records.';
  buttons('[data-task]', 'task', task=>{
    const rows=capacity[task];
    el('basis').textContent=label[task]+' · K'+rows[0].key+' · fixed arm assignment';
    const showMargin=x=>x==null?'Rejected':x.toFixed(6);
    writeRows('cones',rows.map(r=>[r.types,showMargin(r.clarabel),showMargin(r.scs),
      r.clarabel!=null && r.scs!=null ? Math.abs(r.clarabel-r.scs).toExponential(1) : '—',r.selected?'Yes':'—']));
  },0);
  for(const key of Object.keys(solvers)) el('study').add(new Option(title[key],key));
  function update(){
    const group=solvers[el('study').value];
    el('metric').textContent=group.metric==='rho'?'Median ρ':'Median objective';
    writeRows('benchmarks',Object.entries(group.profiles).map(([k,r])=>[
      profile[k],r.passed+' / '+group.rounds, r.seconds?r.seconds.median.toFixed(2)+' s':'—',
      r[group.metric]?.median.toFixed(8)??'—', !r.matched?'Unmatched':k===group.baseline?'Reference':r.wall_speedup.toFixed(2)+'×']));
  }
  el('study').addEventListener('change',update);
  update();
  el('replay').textContent='Replacing only the panel lift with the CSQP-initialized solution '+(replay.passed?'passed':'failed')+
    ' the '+replay.duration.toFixed(3)+' s MuJoCo run. Final position error was '+replay.error_mm.toFixed(3)+
    ' mm. All other intervals were revalidated from the archive.';
}
try {
  const res=await fetch('report.json');
  if(!res.ok) throw Error('Report unavailable');
  show(await res.json());
  el('status').hidden=true;
  el('results').hidden=false;
} catch(error) {
  el('status').textContent='Could not load the study. Please reload the page.';
  throw error;
}
