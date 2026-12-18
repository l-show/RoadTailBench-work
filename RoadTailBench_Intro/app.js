'use strict';
(() => {
  const D = window.RTB_DATA;
  let language = 'zh';
  try { if(localStorage.getItem('rtb-intro-language')==='en')language='en'; } catch {}
  const requestedLanguage = new URLSearchParams(window.location.search).get('lang');
  if (requestedLanguage === 'en' || requestedLanguage === 'zh') language = requestedLanguage;
  const t = (zh,en) => language==='en' ? en : zh;
  const pair = values => t(values.join(' / '),values[1]);
  // Cache only explicitly authored static translations; never replace form controls.
  const translations = [...document.querySelectorAll('[data-en]')].map(el=>({el,zh:el.innerHTML,en:el.dataset.en}));
  const translatedAttributes = ['aria-label','placeholder'].flatMap(attr=>
    [...document.querySelectorAll('[data-en-'+attr+']')].map(el=>({el,attr,zh:el.getAttribute(attr),en:el.getAttribute('data-en-'+attr)})));
  let activeModel = 'transfuser_garage';
  const $ = id => document.getElementById(id);
  const esc = value => String(value).replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
  const envs = {'城市场景':['城市','Urban'],'郊区场景':['郊区','Suburban'],'高速场景':['高速','Highway'],'山区场景':['山区','Mountain']};
  const hazards = {
    traffic_signs_markings:['交通标志标线','Signs & markings'],separation_protection:['隔离防护','Separation & protection'],speed_control_facilities:['速度控制设施','Speed-control facilities'],lighting_facilities:['照明设施','Lighting'],road_intersection:['道路交叉','Intersections'],road_surface_condition:['路面情况','Road surface'],road_alignment:['道路线形','Road alignment'],limited_sight_distance:['视距不良','Limited sight distance'],clearance_intrusion:['限界侵入','Clearance intrusion'],adverse_weather:['恶劣天气','Adverse weather']
  };
  const actions = {Overtaking:'超车',Following:'跟驰',Yielding:'让行',Merging:'汇入',Crossing:'穿越',Braking:'制动',Keeping:'保持'};
  const models = {
    transfuser_garage:{name:'TransFuser++',zh:'CARLA Garage 模型。需要 all_towns 三个种子的权重及配套 args/config。',en:'CARLA Garage model. Requires the three all_towns checkpoint seeds and their args/config.'},
    sparsedrive_v2:{name:'SparseDrive v2',zh:'使用 Bench2Drive 分支的被测模型；需要 stage2 权重与 kmeans 锚点。',en:'Evaluated model from the Bench2Drive branch; requires stage2 weights and kmeans anchors.'},
    lmdrive:{name:'LMDrive',zh:'需要基础语言模型、语言适配权重、视觉编码器，以及完整 tokenizer 与分片索引。',en:'Requires the base language model, language adaptation weights, vision encoder, tokenizer and shard index.'},
    uniad:{name:'UniAD · B2D',zh:'使用 Bench2Drive 适配的 UniAD 权重与配套运动锚点。',en:'Uses the Bench2Drive adaptation of UniAD with its corresponding motion anchors.'},
    vad_b2d:{name:'VAD · B2D',zh:'使用 Bench2Drive 适配的 VAD 权重与配套运动锚点。',en:'Uses the Bench2Drive adaptation of VAD with its corresponding motion anchors.'},
    original_uniad:{name:'UniAD v2 · 本地适配 / Local',nameEn:'UniAD v2 · Local adaptation',zh:'nuScenes 权重的本地 CARLA 适配，使用理想仿真定位、标定传感器与外部轨迹控制器；不是官方 CARLA 闭环结果。',en:'Local CARLA adaptation of nuScenes weights with idealized localization, calibrated sensors and an external trajectory controller; not an official CARLA closed-loop result.'},
    expert_replay:{name:'专家参照 / Expert reference',nameEn:'Expert reference'}
  };
  let selected = 'RTB001', environment = '', page = 0;
  const perPage = 16;
  const envLabel = e => pair(envs[e]);
  const modelName = id => t(models[id].name,models[id].nameEn||models[id].name);

  function routeSvg(scene, dark=false, showHazards=true) {
    const points = scene.route;
    const goal = [scene.end.x, scene.end.y];
    const start = [scene.start.x, scene.start.y];
    const bounds = [...points, goal, start];
    for (const h of scene.regions) bounds.push([h.center[0]-h.radius,h.center[1]-h.radius],[h.center[0]+h.radius,h.center[1]+h.radius]);
    const xs=bounds.map(p=>p[0]), ys=bounds.map(p=>p[1]);
    const minX=Math.min(...xs), maxX=Math.max(...xs), minY=Math.min(...ys), maxY=Math.max(...ys);
    const scale=Math.min(430/Math.max(maxX-minX,1),210/Math.max(maxY-minY,1));
    const xy=p=>[260+(p[0]-(minX+maxX)/2)*scale,140-(p[1]-(minY+maxY)/2)*scale];
    const pt=p=>xy(p).map(v=>v.toFixed(2)).join(',');
    const color=dark?'#c9ee8e':'#25686b', ink=dark?'#edf4e9':'#142f32';
    const regionMarkup=showHazards ? scene.regions.map(h=>{const p=xy(h.center);return `<circle cx="${p[0]}" cy="${p[1]}" r="${Math.max(h.radius*scale,3)}" fill="#df8850" fill-opacity=".18" stroke="#df8850" stroke-width="1.5" stroke-dasharray="4 3"/>`;}).join(''):'';
    const marker=(p,label)=>{const [x,y]=xy(p);return `<circle cx="${x}" cy="${y}" r="5" fill="${ink}" stroke="${dark?'#16383c':'#f7f8f3'}" stroke-width="2"/><text x="${x+10}" y="${y+5}" font-size="16" font-family="system-ui,sans-serif" fill="${ink}">${label}</text>`;};
    return `<svg viewBox="0 0 520 280" role="img" aria-label="${esc(scene.id)} ${t('参考轨迹与隐患区域 / Reference route and hazard regions','Reference route and hazard regions')}"><title>${esc(scene.id)} · Authored XY reference, not a recorded drive</title>${regionMarkup}<polyline points="${points.map(pt).join(' ')}" fill="none" stroke="${color}" stroke-width="4" stroke-linejoin="round" stroke-linecap="round"/>${marker(start,'S')}${marker(goal,'G')}<text x="18" y="262" font-size="14" fill="${ink}" font-family="system-ui,sans-serif">XY · ${esc(scene.id)}</text></svg>`;
  }
  $('hero-route').innerHTML = routeSvg(D.scenes.find(s=>s.id==='RTB099'), true);
  const envOptions=[['','全部 / All'],...Object.entries(envs).map(([k,v])=>[k,v.join(' / ')])];
  $('environments').innerHTML = envOptions.map(([key,label])=>`<button class="environment" data-env="${esc(key)}" aria-pressed="${key===environment}"><span>${label}</span><strong>${key?D.counts.environments[key]:D.counts.base}</strong><small>基础场景 / base scenes</small></button>`).join('');
  $('environments').addEventListener('click',event=>{const b=event.target.closest('button');if(!b)return;environment=b.dataset.env;page=0;renderList();});
  for (const [key,label] of Object.entries(hazards)) $('hazard-filter').add(new Option(label.join(' / '), key));
  function filteredScenes() {
    const query=$('scene-search').value.trim().toLowerCase(), hazard=$('hazard-filter').value, scope=$('scope-filter').value;
    return D.scenes.filter(s=>(!environment||s.environment===environment)&&(!hazard||s.hazards.includes(hazard))&&(scope==='all'||(scope==='variant')===s.variant)&&(!query||[s.id,...envs[s.environment],...s.hazards.flatMap(h=>hazards[h]),...s.actions.flatMap(a=>[a,actions[a]])].join(' ').toLowerCase().includes(query)));
  }
  function renderList() {
    const rows=filteredScenes(), pages=Math.ceil(rows.length/perPage);
    page=Math.min(page,Math.max(0,pages-1));
    if(rows.length&&!rows.some(s=>s.id===selected))selected=rows[0].id;
    $('scene-count').textContent=`${rows.length} ${t('个场景 / scenes','scenes')}`;
    $('page-number').textContent=pages?`${page+1} / ${pages}`:'0 / 0';
    $('prev-page').disabled=page===0; $('next-page').disabled=page+1>=pages;
    $('scene-list').innerHTML=rows.length?rows.slice(page*perPage,(page+1)*perPage).map(s=>`<button class="scene-item" data-scene="${s.id}" aria-pressed="${s.id===selected}">${s.id}<span>${s.variant?t('变体 / Variant','Variant'):t('基础 / Base','Base')}</span></button>`).join(''):`<p class="empty">${t('没有匹配场景。请重置筛选。<span class="en" lang="en">No matching scenes. Reset the filters.</span>','No matching scenes. Reset the filters.')}</p>`;
    document.querySelectorAll('[data-env]').forEach(b=>b.setAttribute('aria-pressed',b.dataset.env===environment));
    document.querySelector('.scene-detail').hidden=!rows.length;
    if(rows.length)renderScene();
  }
  function renderScene() {
    const s=D.scenes.find(s=>s.id===selected);
    $('scene-title').textContent=s.id;
    $('scene-env').textContent=envLabel(s.environment)+(s.variant?t(' · E 变体 / variant',' · E variant'):t(' · 基础 / base',' · Base'));
    $('detail-route').innerHTML=routeSvg(s,false,$('show-hazards').checked);
    $('scene-facts').innerHTML=`<div><dt>${t('参考长度 / Length','Length')}</dt><dd>${s.length.toFixed(1)} m</dd></div><div><dt>${t('道路限速 / Road speed','Road speed')}</dt><dd>${s.speed} km/h</dd></div><div><dt>${t('参考点数 / Points','Points')}</dt><dd>${s.route.length}</dd></div>`;
    $('scene-labels').innerHTML=s.hazards.map(h=>`<span class="tag">${esc(pair(hazards[h]))}</span>`).join('')+s.actions.map(a=>`<span class="tag action">${esc(t(actions[a]+' / '+a,a))}</span>`).join('');
  }
  $('scene-list').addEventListener('click',e=>{const b=e.target.closest('[data-scene]');if(b){selected=b.dataset.scene;renderList();}});
  for(const id of ['scene-search','hazard-filter','scope-filter'])$(id).addEventListener(id==='scene-search'?'input':'change',()=>{page=0;renderList();});
  $('reset-filters').addEventListener('click',()=>{environment='';$('scene-search').value='';$('hazard-filter').value='';$('scope-filter').value='all';page=0;renderList();});
  $('prev-page').addEventListener('click',()=>{page--;renderList();});
  $('next-page').addEventListener('click',()=>{page++;renderList();});
  $('show-hazards').addEventListener('change',renderScene);
  let exportUrl = null;
  function download(name, content, type) {
    if(exportUrl)URL.revokeObjectURL(exportUrl);
    exportUrl=URL.createObjectURL(new Blob([content],{type}));
    $('export-filename').textContent=name;
    $('export-content').value=content;
    $('save-export').href=exportUrl;
    $('save-export').download=name;
    $('export-dialog').showModal();
  }
  $('close-export').addEventListener('click',()=>$('export-dialog').close());
  $('export-dialog').addEventListener('close',()=>{if(exportUrl)URL.revokeObjectURL(exportUrl);exportUrl=null;});
  $('select-export').addEventListener('click',()=>{$('export-content').focus();$('export-content').select();});
  $('download-scene').addEventListener('click',()=>{const s=D.scenes.find(s=>s.id===selected);download(`${selected}-summary.json`,JSON.stringify({description:t('Website metadata summary / 网页元数据摘要，不替代完整场景定义','Website metadata summary; not a replacement for the full scene definition'),snapshot:D.snapshot,source:D.sources.find(x=>x.path.endsWith('/'+s.id+'.json')),scene:{...s,environment:t(s.environment,envs[s.environment][1])}},null,2),'application/json');});
  $('model-tabs').innerHTML=Object.entries(models).filter(([k])=>k!=='expert_replay').map(([k,v])=>`<button data-model="${k}" aria-pressed="false">${esc(v.name)}</button>`).join('');
  function renderModel(id) {
    activeModel=id;
    const model=models[id], asset=D.models.find(m=>m.model===id);
    document.querySelectorAll('[data-model]').forEach(b=>b.setAttribute('aria-pressed',b.dataset.model===id));
    $('model-info').innerHTML=`<h3>${esc(modelName(id))}</h3><p>${t(esc(model.zh)+'<span class="en" lang="en">'+esc(model.en)+'</span>',esc(model.en))}</p><p class="small">${t('资产位置 / Asset path','Asset path')}<br><code>RoadTailBench-zoo/${esc(asset.local_weights)}</code></p><div class="actions">${asset.weight_sources.map((url,i)=>`<a class="button" target="_blank" rel="noopener noreferrer" href="${esc(url)}">${t('官方资产 '+(i+1)+' / Publisher '+(i+1),'Publisher asset '+(i+1))}</a>`).join('')}<button class="button dark" id="use-model">${t('用于命令 / Use this model','Use this model')}</button></div>`;
    $('use-model').addEventListener('click',()=>{$('command-model').value=id;if($('command-mode').value==='expert')$('command-mode').value='dry';renderCommand();location.hash='start';});
  }
  $('model-tabs').addEventListener('click',e=>{const b=e.target.closest('[data-model]');if(b)renderModel(b.dataset.model);});
  const metricDescriptions={
    DS:['综合驾驶分，保留冻结表原始分值；条形图以 0–100 展示。','Driving score, shown in its original units on a 0–100 bar scale.'],
    SP:['场景通过率，以百分比展示；按冻结政策的逐次通过判定聚合，不是旧连续能力分。','Scene pass rate, shown as a percentage of per-run pass outcomes under the frozen policy, not a legacy continuous capability score.'],
    RC:['路线完成度，冻结表的 0–1 值转换为百分比展示。','Route completion; frozen values on a 0–1 scale are displayed as percentages.'],
    HR:['隐患响应，冻结表的 0–1 值转换为百分比；单项高分不代表完整路线通过。','Hazard response; frozen 0–1 values are displayed as percentages. A high score alone does not imply route success.']
  };
  function renderResults() {
    const key=$('metric-select').value;
    const [zh,en]=metricDescriptions[key];
    $('metric-description').innerHTML=t(`${zh}<span class="en" lang="en">${en}</span>`,en);
    const rows=[...D.results.filter(r=>r.model!=='expert_replay').sort((a,b)=>b[key]-a[key]),D.results.find(r=>r.model==='expert_replay')];
    $('result-bars').innerHTML=rows.map(r=>{const value=r[key]*(key==='DS'?1:100), expert=r.model==='expert_replay';return `<div class="bar-row ${expert?'expert':''}"><div class="bar-name">${esc(modelName(r.model))}<small>${expert?t('独立参照 / Reference','Separate reference'):t('100 场景 / scenes · n=600','100 scenes · n=600')}</small></div><div class="bar-track" aria-hidden="true"><div class="bar-fill" style="width:${value}%"></div></div><div class="bar-value">${value.toFixed(2)}${key==='DS'?'':'%'}</div></div>`;}).join('');
  }
  $('metric-select').addEventListener('change',renderResults);
  $('download-results').addEventListener('click',()=>{const keys=['model','scene_count','run_count','RC','PA','CF','DE','PS','CO','CS','EE','HR','DS','SP','passed_runs'];const lines=[['snapshot_date','policy',...keys].join(','),...D.results.map(r=>[D.resultsDate,D.policy,...keys.map(k=>r[k])].join(','))];download('RoadTailBench-main-results-20261215.csv','\uFEFF'+lines.join('\r\n')+'\r\n','text/csv;charset=utf-8');});
  Object.entries(models).forEach(([k,v])=>$('command-model').add(new Option(v.name,k)));
  D.scenes.forEach(s=>$('command-scene').add(new Option(s.id+' · '+envLabel(s.environment),s.id)));
  $('command-scene').value='RTB099';
  $('use-scene').addEventListener('click',()=>{$('command-scene').value=selected;renderCommand();location.hash='start';});
  function renderCommand() {
    const gpu=$('command-gpu'), port=$('command-port');
    const valid=gpu.value!==''&&port.value!==''&&gpu.checkValidity()&&port.checkValidity();
    $('copy-command').disabled=!valid;
    $('copy-status').textContent='';
    if(!valid){$('command-text').textContent=t('请填写有效 GPU 编号与端口。 / Enter a valid GPU ID and port.','Enter a valid GPU ID and port.');return;}
    const model=$('command-model').value, scene=$('command-scene').value;
    $('command-text').textContent=`python3 -B rtb.py check --model ${model} &&\npython3 -B rtb.py run --model ${model} --scenes ${scene} --gpu ${Number(gpu.value)} --port ${Number(port.value)}${$('command-mode').value==='dry'?' --dry-run':''}`;
  }
  $('command-model').addEventListener('change',()=>{if($('command-mode').value==='expert'&&$('command-model').value!=='expert_replay')$('command-mode').value='dry';renderCommand();});
  $('command-mode').addEventListener('change',()=>{if($('command-mode').value==='expert')$('command-model').value='expert_replay';renderCommand();});
  for(const id of ['command-scene','command-gpu','command-port'])$(id).addEventListener('input',renderCommand);
  $('copy-command').addEventListener('click',async()=>{
    const value=$('command-text').textContent;
    try { if(!navigator.clipboard)throw new Error('fallback');await navigator.clipboard.writeText(value);$('copy-status').textContent=t('已复制 / Copied','Copied'); }
    catch {const textarea=document.createElement('textarea');textarea.value=value;textarea.style.position='fixed';textarea.style.opacity='0';document.body.append(textarea);textarea.select();let copied=false;try{copied=document.execCommand('copy');}catch{}textarea.remove();$('copy-command').focus();$('copy-status').textContent=copied?t('已复制 / Copied','Copied'):t('请选中上方命令手动复制 / Select the commands above and copy manually.','Select the commands above and copy manually.');}
  });
  $('project-credit').addEventListener('click',()=>$('credit-dialog').showModal());
  $('close-credit').addEventListener('click',()=>$('credit-dialog').close());
  $('credit-dialog').addEventListener('click',event=>{
    if(event.target!==$('credit-dialog'))return;
    const bounds=event.target.getBoundingClientRect();
    if(event.clientX<bounds.left||event.clientX>bounds.right||event.clientY<bounds.top||event.clientY>bounds.bottom)event.target.close();
  });
  function renderLanguage() {
    document.documentElement.lang=language==='en'?'en':'zh-CN';
    document.title=t('RoadTailBench · 长尾道路风险评测 / Long-tail road-risk evaluation','RoadTailBench · Long-tail road-risk evaluation');
    for(const {el,zh,en} of translations)el.innerHTML=t(zh,en);
    for(const {el,attr,zh,en} of translatedAttributes)el.setAttribute(attr,t(zh,en));
    $('language-en').setAttribute('aria-pressed',String(language==='en'));
    $('language-zh').setAttribute('aria-pressed',String(language==='zh'));
    document.querySelector('meta[name=description]').content=t(
      'RoadTailBench：CARLA 长尾道路风险场景与原生闭环评测。Explore 108 scenario definitions, six pretrained models, reference routes and frozen evaluation results.',
      'RoadTailBench: CARLA long-tail road-risk scenarios and native closed-loop evaluation. Explore 108 scene definitions, six models, reference routes and frozen results.');
    document.querySelectorAll('[data-env]').forEach(b=>{
      b.querySelector('span').textContent=b.dataset.env?envLabel(b.dataset.env):t('全部 / All','All');
      b.querySelector('small').textContent=t('基础场景 / base scenes','base scenes');
    });
    for(const option of $('hazard-filter').options)if(option.value)option.textContent=pair(hazards[option.value]);
    document.querySelectorAll('[data-model]').forEach(b=>b.textContent=modelName(b.dataset.model));
    for(const option of $('command-model').options)option.textContent=modelName(option.value);
    for(const option of $('command-scene').options){const scene=D.scenes.find(s=>s.id===option.value);option.textContent=scene.id+' · '+envLabel(scene.environment);}
    $('hero-route').innerHTML=routeSvg(D.scenes.find(s=>s.id==='RTB099'),true);
    renderList();renderModel(activeModel);renderResults();renderCommand();
  }
  for (const next of ['en','zh']) $('language-'+next).addEventListener('click',()=>{
    language=next;
    try { localStorage.setItem('rtb-intro-language',language); } catch {}
    try {
      const url = new URL(window.location.href);
      url.searchParams.set('lang',language);
      window.history.replaceState(null,'',url);
    } catch {}
    renderLanguage();
  });
  renderLanguage();
})();
