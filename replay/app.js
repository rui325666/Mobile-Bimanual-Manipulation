"use strict";

const el = id => document.getElementById(id);
const params = new URLSearchParams(location.search);
let zh = params.get("lang") === "zh";
const t = (en, cn) => zh ? cn : en;
const tasks = ["door", "warehouse", "kitchen"];
const policies = ["π₀.₅","ForceVLA","LingBot-VLA + Touch"];
const stats = {
  door: {
    count: 100, start: 210,
    question: ["The right hand has opened the door. Can the left hand keep it moving while the base drives through?",
               "右手已经把门推开。底盘向前通行时，左手能否接过来，继续把门推住？"],
    name: ["Door traversal","开门通行"],
    labels: [["Open","开门"], ["Handoff","换手"], ["Passage","通行"]],
    scores: [[14,6,4],[18,16,8],[20,16,12]],
    jumps: [[0,"Start","开始"],[191,"First pad contact","指垫接触"],[242,"Handle","压把手"],[480,"Doorway","通过门框"]],
    note: ["ForceVLA and LingBot-VLA + Touch each reached handoff in 16 trials. The robot then cleared the doorway in 8 of those trials with ForceVLA and 12 with LingBot-VLA + Touch.",
           "ForceVLA 和 LingBot-VLA + Touch 各有 16 次完成换手。之后，前者有 8 次穿过门框，后者有 12 次。"]
  },
  warehouse: {
    count: 120, start: 850,
    question: ["The grippers have closed around the bin. The shelf may still support it. When do the hands take its weight?",
               "两个夹爪已经合拢，箱子却可能还支在货架上。双手什么时候才真正承担了箱子的重量？"],
    name: ["Bin transfer","货架搬箱"],
    labels: [["Grasp","抓取"],["Extract","抽出"],["Carry","搬运"],["Place","放置"]],
    scores: [[8,6,3,3],[7,6,5,5],[17,9,8,6]],
    jumps: [[0,"Start","开始"],[758,"Rim contact","夹住箱沿"],[1140,"Extraction","抽出料箱"],[1800,"Turn","转向"],[3190,"Release","松开"]],
    note: ["LingBot-VLA + Touch grasped the bin in 17 trials. Nine reached extraction and six ended in placement. ForceVLA made seven grasps and five placements.",
           "LingBot-VLA + Touch 有 17 次抓住箱子，9 次抽出箱子，6 次完成放置。ForceVLA 抓住了 7 次，放置成功 5 次。"]
  },
  kitchen: {
    count: 100, start: 1270,
    question: ["The fingers have slipped off the rack handle. When contact returns, does the rack start moving again?",
               "指尖从碗篮把手上滑脱。触觉信号再次出现时，碗篮是否也会重新向外移动？"],
    name: ["Dishwasher","洗碗机取盘"],
    labels: [["Open","开门"],["Pull rack","拉篮"],["Lift","取盘"],["Close","关门"],["Finish","完成"]],
    scores: [[20,11,5,1,1],[20,19,2,12,2],[20,15,4,2,2]],
    jumps: [[0,"Start","开始"],[235,"Door handle","门把手"],[1260,"Upper rack","上层碗篮"],[1840,"Plate grasp","取盘"],[3030,"Countertop","台面"]],
    note: ["All policies opened the door every time. ForceVLA extended the rack in 19 trials but securely lifted the plate in only two. The robot could close the door even after failing to lift the plate.",
           "三种策略每次都能开门。ForceVLA 有 19 次拉篮达标，只有 2 次稳稳提起盘子。即使取盘失败，机器人仍可能关上门。"]
  }
};
let task = tasks.includes(params.get("task")) ? params.get("task") : "warehouse";
let comparison = task;
let archive = "door";
let current = stats[task].start;
let anim = 0;
let data = window.replays[task];
const sensor = el("sensor-video");
const hero = el("overview");
const chart = el("chart");
const metric = el("metric");
const scrub = el("scrub");
const reduce = matchMedia("(prefers-reduced-motion: reduce)").matches;
const languageNodes = Array.from(document.querySelectorAll("[data-zh]"));
for (const node of languageNodes) node.dataset.en = node.textContent;

function createTabs(id, callback) {
  for (const key of tasks) {
    const button = document.createElement("button");
    button.dataset.task = key;
    button.type = "button";
    button.onclick = () => callback(key);
    el(id).append(button);
  }
}
function highlightTabs(id, selected) {
  for (const button of el(id).children) {
    const key = button.dataset.task;
    button.textContent = t(...stats[key].name);
    button.setAttribute("aria-pressed", String(key === selected));
  }
}
function refreshLabels() {
  for (const name of ["overview-tabs", "replay-tabs"]) highlightTabs(name,task);
  const n = stats[task].count;
  el("question").textContent=t(...stats[task].question);
  el("overview-count").textContent = t(n+" demonstrations", n+" 条示教");
  el("moments").replaceChildren();
  for (const [frame, en, cn] of stats[task].jumps) {
    const button=document.createElement("button");
    const time=document.createElement("b");
    time.textContent=clock(frame / data.fps);
    button.append(time, t(en,cn));
    button.type="button";
    button.onclick=()=>jump(frame);
    el("moments").append(button);
  }
}
function updateMediaLabel(v,button) {
  const paused = v.paused || v.ended;
  button.textContent = paused ? "▶" : "Ⅱ";
  button.setAttribute("aria-label", paused ? t("Play","播放") : t("Pause","暂停"));
}
function loadTask(key) {
  const first = !hero.hasAttribute("src");
  const playOverview = first ? !reduce : !hero.paused;
  sensor.pause();
  hero.pause();
  task=key;
  data=window.replays[key];
  current=stats[key].start;
  scrub.max=data.frames-1;
  sensor.src="media/"+key+"-sensors.mp4";
  el("download-episode").href=sensor.src;
  el("media-error").hidden = true;
  sensor.onloadedmetadata=()=>{
    sensor.playbackRate=Number(el("speed").value);
    jump(current);
  };
  hero.src="media/"+key+"-exterior.mp4";
  el("full-demo").href="media/"+key+".mp4";
  if (playOverview) hero.play().catch(()=>updateMediaLabel(hero, el("motion")));
  else hero.onloadedmetadata=()=>{if (hero.paused) hero.currentTime = key==="door"?2:8};
  refreshLabels();
  setSignal();
  renderFrame(current);
  comparison=key;
  showStages();
}
function clock(s) {
  return String(Math.floor(s/60)).padStart(2,"0")+":"+String(Math.floor(s)%60).padStart(2,"0");
}
function jump(i) {
  sensor.pause();
  const frame = Math.max(0,Math.min(Math.round(i), data.frames-1));
  // Seek inside the desired 1/30 s sample, away from the decoding boundary.
  if (sensor.readyState>=1) sensor.currentTime = (frame+0.25)/data.fps;
  renderFrame(frame);
}
let signal, maxY,minY, precision;
let points=[];
function setSignal() {
  const mode=metric.value;
  el("joint").hidden = mode !== "arm";
  const j = el("joint").selectedIndex;
  signal=mode==="arm" ? data.arm.map(row=>[row[j],row[j+7]]) : data[mode];
  precision=(mode==="arm" || mode==="grip") ? 3 : 2;
  const all=signal.flat();
  minY=Math.min(0, ...all);
  maxY=Math.max(0, ...all);
  const unit=10**Math.floor(Math.log10(Math.max(.0001, maxY-minY)))/10;
  maxY=Math.ceil(maxY/unit)*unit;
  minY=Math.floor(minY/unit)*unit;
  if (maxY===minY) maxY=minY+1;
  resizePlot();
}
const ctx=chart.getContext("2d");
const left=42, right=7, topPad=13, bottom=24;
let w,h;
const px = i=>left+i*(w-left-right)/(data.frames-1);
const py = y=>topPad+(maxY-y)*(h-topPad-bottom)/(maxY-minY);

function resizePlot() {
  w=chart.clientWidth;
  h=chart.clientHeight;
  const ratio=window.devicePixelRatio || 1;
  chart.width=Math.round(w*ratio);
  chart.height=Math.round(h*ratio);
  ctx.scale(ratio,ratio);
  points=[0,1].map(side=>{
    const path = new Path2D();
    signal.forEach((s,i)=>path.lineTo(px(i),py(s[side])));
    return path;
  });
  renderFrame(current);
}
function plot() {
  ctx.clearRect(0,0,w,h);
  ctx.font="11px monospace";
  ctx.textAlign="right";
  ctx.lineWidth=1;
  ctx.strokeStyle="#314450";
  ctx.fillStyle="#b2c7d1";
  for (let i=0;i<=3;i++) {
    const y=minY+i*(maxY-minY)/3;
    const cy=py(y);
    ctx.beginPath();
    ctx.moveTo(left,cy);
    ctx.lineTo(w-right,cy);
    ctx.stroke();
    ctx.fillText(y.toFixed(maxY-minY>=20 ? 0 : 2),left-7,cy+4);
  }
  for (let i=0;i<=3;i++) {
    ctx.textAlign=["left","center","center","right"][i];
    const frame=i*(data.frames-1)/3;
    ctx.fillText(clock(frame/data.fps),px(frame),h-5);
  }
  const x=px(current);
  ctx.strokeStyle="#e3ecef";
  ctx.beginPath();
  ctx.moveTo(x,2);
  ctx.lineTo(x,h-bottom);
  ctx.stroke();
  ctx.lineWidth=1.35;
  points.forEach((path,i)=>{
    ctx.strokeStyle=ctx.fillStyle=i?"#ffbf75":"#72d9d5";
    ctx.stroke(path);
    ctx.beginPath();
    ctx.arc(x,py(signal[current][i]),3.8,0,Math.PI*2);
    ctx.fill();
  });
}
function renderFrame(i) {
  current=Math.min(data.frames-1,Math.max(0,i));
  const row=signal[current];
  el("lv").textContent=row[0].toFixed(precision);
  el("rv").textContent=row[1].toFixed(precision);
  el("lift").textContent=data.lift[current].toFixed(3);
  el("finger-data").textContent=data.fingers[current].map(n=>n.toFixed(1)).join(" / ");
  el("frame").textContent=t("Frame ","帧 ")+current+" / "+(data.frames-1);
  el("time").textContent=clock(current/data.fps)+" / "+clock(data.frames/data.fps);
  scrub.value=current;
  plot();
}
function onVideoFrame(_,info) {
  if (sensor.paused) return;
  renderFrame(Math.round((info ? info.mediaTime : sensor.currentTime)*data.fps));
  anim=sensor.requestVideoFrameCallback ? sensor.requestVideoFrameCallback(onVideoFrame) : requestAnimationFrame(onVideoFrame);
}
function stopFrame() {
  if (sensor.cancelVideoFrameCallback) sensor.cancelVideoFrameCallback(anim);
  else cancelAnimationFrame(anim);
}
function selectFrame(ev) {
  const x=ev.clientX-chart.getBoundingClientRect().left;
  jump((x-left)/(w-left-right)*(data.frames-1));
}
chart.onpointerdown=e=>{chart.setPointerCapture(e.pointerId);selectFrame(e)};
chart.onpointermove=e=>{if(chart.hasPointerCapture(e.pointerId))selectFrame(e)};
chart.onpointerup=e=>chart.releasePointerCapture(e.pointerId);
scrub.oninput=()=>jump(Number(scrub.value));
el("prev").onclick=()=>jump(current-1);
el("next").onclick=()=>jump(current+1);
metric.onchange=setSignal;
el("joint").onchange=setSignal;
el("speed").onchange=()=>{sensor.playbackRate=Number(el("speed").value)};
sensor.onplay=()=>{stopFrame();onVideoFrame()};
sensor.onpause=stopFrame;
sensor.onended=()=>renderFrame(data.frames-1);
sensor.onerror=()=>{el("media-error").hidden=false};
for(const [video,button] of [[sensor,el("play")],[hero,el("motion")]]) {
  for(const event of ["play","pause","ended"])video.addEventListener(event,()=>updateMediaLabel(video,button));
  button.onclick=()=>{
    if(video.paused){
      if(video===sensor && current===data.frames-1) jump(0);
      video.play().catch(()=>{el("media-error").hidden=false});
    } else video.pause();
  };
}
function showTotals(){
  policies.forEach((policy,i)=>{
    const row=document.createElement("tr");
    const head=document.createElement("th");
    head.scope="row";head.textContent=policy;row.append(head);
    for(const key of tasks){
      const counts=stats[key].scores.map(s=>s[s.length-1]);
      const col=document.createElement("td");
      if(counts[i]===Math.max(...counts))col.className="winner";
      col.innerHTML="<b>"+5*counts[i]+"%</b> <small>"+counts[i]+"/20</small>";
      row.append(col);
    }
    el("scores").append(row);
  });
}
function showStages() {
  highlightTabs("stage-tabs",comparison);
  const st=stats[comparison];
  el("finding").textContent=t(...st.note);
  const target=el("stage");
  target.replaceChildren();
  target.style.gridTemplateColumns="minmax(60px,1.55fr) repeat("+st.labels.length+",1fr)";
  target.append(document.createElement("span"));
  for(const labels of st.labels){
    const header=document.createElement("span");
    header.className="stage-title";header.textContent=t(...labels);target.append(header);
  }
  st.scores.forEach((values,i)=>{
    const name=document.createElement("span");
    name.className="name";name.textContent=policies[i];target.append(name);
    for(const count of values){
      const cell=document.createElement("div");
      cell.className="scale";
      cell.innerHTML="<i style='opacity:"+(count/20)*.47+";width:"+5*count+"%'></i><b>"+count+"</b>";
      target.append(cell);
    }
  });
  el("stage-note").textContent=comparison==="kitchen" ?
    t("Each column counts an independent event in 20 trials.","每列独立统计 20 次试验中的对应事件。") :
    t("Trials reaching each successive stage out of 20 starts.","20 次试验中依次到达各阶段的次数。");
}
const examples = {
  door: {
    clips: [
      ["30k","The run timed out.","达到时间上限，未通过。"],
      ["30k","The base cleared the doorway.","底盘通过门框。"],
      ["35k + 5k","The base cleared the doorway.","底盘通过门框。"]
    ],
    note:["Look for the handoff from right to left. The clips start at different points in each run.",
          "留意右手推门后，左手如何接替。三段录像起始时刻可能不同。"]
  },
  warehouse: {
    clips: [
      ["60k","The grippers closed without the rim.","夹爪闭合，未抓住箱沿。"],
      ["60k","The bin reached the target shelf.","箱子放上了目标货架。"],
      ["60k","The bin fell during transfer.","搬运过程中箱子掉落。"]
    ],
    note:["Compare the fingers with the rim, then check whether the bin follows the hands. The three clips cover different intervals.",
          "先比较指尖与箱沿的位置，再看箱子是否跟着手移动。三段录像截取的区间不同。"]
  },
  kitchen: {
    clips: [
      ["40k","Plate placement, door initially open.","放盘片段，起始时门已打开。"],
      ["40k","Plate placement excerpt.","放盘片段。"],
      ["60k","Plate placement, door initially open.","放盘片段，起始时门已打开。"]
    ],
    note:["Each 4.6 s excerpt aligns the first plate–counter contact at 3.0 s. The clips alone do not establish full-task completion.",
          "三段放盘录像各长 4.6 秒，都在第 3.0 秒首次触台。只看片段无法判断整个任务是否完成。"]
  }
};
const players = [];
function groupedLabel() {
  const playing = players.some(v=>!v.paused && !v.ended);
  el("together").textContent=playing ? t("Ⅱ  Pause all","Ⅱ  全部暂停") : t("▶  Play all from start","▶  三段从头播放");
}
function startClip(v) {
  if(!v.hasAttribute("src"))v.src=v.dataset.source;
  v.controls=true;
  v.nextElementSibling.hidden=true;
  v.play().catch(error=>{
    if (error.name!=="AbortError"){
      v.controls=false;
      v.nextElementSibling.hidden=false;
      v.closest("article").querySelector("p").textContent=t("Open the video using the link above.","请点击上方链接直接查看。");
    }
  });
}
function labelClips() {
  highlightTabs("policy-tabs",archive);
  el("clip-note").textContent=t(...examples[archive].note);
  players.forEach((v,i)=>{
    const [label,en,cn]=examples[archive].clips[i];
    const article=v.closest("article");
    article.querySelector("p").textContent=t(en,cn);
    const name=policies[i]+" · "+t(...stats[archive].name);
    article.querySelector("a").textContent=label+" ↗";
    article.querySelector("a").setAttribute("aria-label",name+" "+label);
    v.setAttribute("aria-label",name);
    v.nextElementSibling.setAttribute("aria-label",t("Play ","播放 ")+name);
  });
  groupedLabel();
}
function loadClips(key) {
  archive=key;
  for(const v of players) v.pause();
  players.length=0;
  el("policy-players").replaceChildren();
  ["pi05","force","touch"].forEach((id,i)=>{
    const path=key==="door"&&id==="force"?"media/passage.mp4":"media/policies/"+key+"-"+id+".mp4";
    const article=document.createElement("article");
    article.innerHTML='<div class="row"><h3></h3><a target="_blank" rel="noopener"></a></div>'+
      '<div class="policy-picture"><video muted playsinline preload="none"></video><button type="button" class="start-clip"><span>▶</span></button></div><p></p>';
    article.querySelector("h3").textContent=policies[i];
    article.querySelector("a").href=path;
    const v=article.querySelector("video");
    v.dataset.source=path;
    v.poster="media/posters/"+key+"-"+id+".jpg";
    v.nextElementSibling.onclick=()=>startClip(v);
    for(const event of ["play","pause","ended"])v.addEventListener(event,groupedLabel);
    players.push(v);
    el("policy-players").append(article);
  });
  labelClips();
}
el("together").onclick=()=>{
  if(players.some(v=>!v.paused && !v.ended)){
    for (const video of players) video.pause();
  }else{
    for (const video of players){
      if(video.readyState)video.currentTime=0;
      startClip(video);
    }
  }
};
function translate() {
  document.documentElement.lang=zh?"zh-CN":"en";
  for(const node of languageNodes)node.textContent=node.dataset[zh?"zh":"en"];
  const heading=document.querySelector("h1");
  document.title=heading.textContent;
  if(zh)heading.replaceChildren("移动双臂操作中的",document.createElement("br"),"力觉与触觉反馈");
  refreshLabels();
  labelClips();
  renderFrame(current);
  showStages();
  updateMediaLabel(hero,el("motion"));
  updateMediaLabel(sensor,el("play"));
}
el("language").onclick=()=>{
  zh=!zh;
  translate();
  const url = new URL(location.href);
  if (zh) url.searchParams.set("lang","zh");
  else url.searchParams.delete("lang");
  try {history.replaceState(null,"",url)} catch { /* Some file viewers block URL changes. */ }
};
createTabs("overview-tabs",loadTask);
createTabs("replay-tabs",loadTask);
createTabs("stage-tabs",key=>{comparison=key;showStages()});
createTabs("policy-tabs",loadClips);
loadClips(archive);
loadTask(task);
showTotals();
translate();
new ResizeObserver(resizePlot).observe(chart.parentElement);
const links=Array.from(document.querySelectorAll("nav a"));
function showLocation(){
  const index=links.findLastIndex(a=>document.querySelector(a.hash).getBoundingClientRect().top <= 100);
  const bottom=window.scrollY + window.innerHeight >= document.documentElement.scrollHeight - 3;
  links.forEach((a,i)=>a.classList.toggle("active",i===(bottom?links.length-1:index)));
}
addEventListener("scroll",showLocation,{passive:true});
showLocation();
