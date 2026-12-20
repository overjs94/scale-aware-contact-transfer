const q = id => document.getElementById(id);
const groups = {all:"All",paper:"Primary tasks",solver:"Solver trials",embodiment:"Embodiments",diagnostic:"Diagnostics"};
const params = new URLSearchParams(location.search);
let active = Object.hasOwn(groups,params.get("group")) ? params.get("group") : "all";
q("search").value = params.get("q") || "";

function item(tag,text) {
  const e=document.createElement(tag);
  if (text) e.textContent=text;
  return e;
}

function card(row) {
  const article=item("article");
  const link=item("a");
  link.href=row.link;
  const img=item("img");
  img.alt="";
  img.loading="lazy";
  img.src="../../cycles/"+row.file;
  link.append(img,item("h2",row.title),item("p",row.detail));
  const footer=item("div");
  const time=item("span",row.time_s.toFixed(2)+" s");
  const photo=item("a","Image ↗");
  photo.href=img.src;
  const info=item("a","Record");
  info.href="../../cycles/"+row.id+".json";
  footer.append(time,photo,info);
  article.append(link,footer);
  return article;
}

async function init() {
  const rows=await (await fetch("../../cycles/index.json")).json();
  const order=Object.keys(groups);
  rows.sort((a,b)=>order.indexOf(a.category)-order.indexOf(b.category));
  function render(){
    const term=q("search").value.trim().toLowerCase();
    const filtered=rows.filter(r=>(active==="all"||active===r.category) &&
      [r.title,r.detail,r.id].join(" ").toLowerCase().includes(term));
    for (const b of q("tabs").children) b.setAttribute("aria-pressed",String(b.value===active));
    q("cards").replaceChildren(...filtered.map(card));
    q("count").textContent=filtered.length+" of "+rows.length+" recordings";
    const url=new URL(location.href);
    url.searchParams.set("group",active);
    if(term)url.searchParams.set("q",term);else url.searchParams.delete("q");
    history.replaceState(null,"",url);
  }
  for (const [id,label] of Object.entries(groups)) {
    const b=item("button",label);
    b.value=id;
    b.onclick=()=>{active=id;render();};
    q("tabs").append(b);
  }
  q("search").oninput=render;
  render();
}
init().catch(()=>{q("count").textContent="The recording index could not be loaded.";});
