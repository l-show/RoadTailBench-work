'use strict';
// Local dictionaries only: switching languages never sends text to a service.
window.RTBI18N = (() => {
  let language=localStorage.getItem('rtb.language')==='en'?'en':'zh';
  const pairs={
    '专家完整脚本 / Expert replay':'Complete expert script / Expert replay','专家脚本运行':'Running expert script','专家准备':'Expert preparation','关闭提示':'Dismiss notice','请求超时，请稍后重试':'Request timed out; try again shortly',
    '清理传感器与场景':'Cleaning sensors and scene','CARLA 不可用':'CARLA unavailable',
    'CARLA或已有实例任务异常，队列已暂停；检查并恢复服务后再继续。':'CARLA or an existing-server task failed. Queue paused; check and restore the server before resuming.',
    '启动仿真服务器':'Starting simulator server','运行错误':'Run error','仿真启动失败，队列已暂停；修复后再继续。':'Simulator startup failed; queue paused. Fix the issue before resuming.',
    '地图／模块检查失败':'Map / module preflight failed','刷新后读取新版本':'Refresh to load the new version',
    'RoadTailBench · 测试台':'RoadTailBench · Test Console','工作空间':'Workspace','创建测试':'Create tests','队列与实时状态':'Queue & live state','结果与论文图':'Results & figures',
    'v4 指标 · 模型独立保存':'v4 metrics · Results by model','每张 GPU 同时运行一个任务。':'One active task per GPU.','人工终止会保留证据，并排除有效评分。':'Manual stops retain evidence and are excluded from scoring.','20 仿真帧/秒':'20 simulation frames/s',
    '创建一组测试':'Plan an experiment','选择模型、显卡和场景，重复运行交给队列。':'Select models, GPUs, scenes and repeat counts.','套场景':'scenes','模型与显卡':'Models & GPUs','运行设置':'Runtime settings','CARLA 实例':'CARLA instance',
    '复用已打开的可视化 CARLA':'Reuse an existing visual CARLA server','自动启动独立 CARLA（离屏）':'Automatically launch CARLA (offscreen)',
    '需要已进入 Play / Simulate 的本机 CARLA；测试会重新加载场景。选择实际推理 GPU，并核对窗口所用 GPU。':'Requires a local CARLA in Play/Simulate. Tests reload the world. Verify the inference and simulator GPUs.',
    '需要本机已进入 Play / Simulate 的 CARLA；测试会重新加载地图。一个实例串行执行。':'Requires local CARLA in Play/Simulate. Reloads maps; one task per server.',
    '每张 GPU 自动启动独立离屏服务器；多卡端口按基础端口 + 100 分配。':'Launches an independent offscreen server per GPU; port groups use base + 100 per lane.',
    'RPC / 基础端口':'RPC / base port','每个场景重复次数':'Repeats per scene','允许已用显存 / MiB':'Maximum existing VRAM usage / MiB','最低剩余显存 / MiB':'Minimum free VRAM / MiB','更多设置':'More settings','单次超时 / 秒':'Attempt timeout / s','CPU 线程':'CPU threads','默认后上方视角跟随 Ego':'Follow Ego from behind and above',
    '选择场景':'Select scenes','搜索 RTB 编号、地区、行为或隐患…':'Search scene ID, region, behavior or hazard…','全部地区':'All regions','全部车辆行为':'All behaviors','全部道路隐患':'All hazards','全选当前筛选':'Select all filtered','取消当前筛选全选':'Deselect all filtered','清空全部选择':'Clear all selections','没有匹配的场景':'No matching scenes',
    '城市场景':'Urban','山区场景':'Mountain','郊区场景':'Suburban','高速场景':'Highway','无行为标签':'No behavior labels','无隐患标签':'No hazard labels','未分类':'Unclassified',
    '恶劣天气':'Adverse weather','标志标线':'Signs & markings','照明设施':'Lighting','视距不良':'Limited sight distance','路面情况':'Road surface','道路交叉':'Intersections','道路线形':'Road alignment','限界侵入':'Clearance intrusion','限速设施':'Speed control','隔离防护':'Separation & protection',
    '加入待测队列':'Add to queue','选择模型与场景':'Select models and scenes','已选':'Selected','个模型':'models','个场景':'scenes','次 =':'repeats =','个任务':'tasks',
    '先检查分配，再开始。正在运行的终止操作会记录为人工终止。':'Review assignments before starting. Stopping an active task records a manual interruption.','暂停派发':'Pause dispatch','开始 / 继续队列':'Start / resume queue','总任务':'Total','待测':'Pending','进行中':'Active','已处理':'Processed','剩余':'Remaining','派发已暂停':'Dispatch paused','队列正在派发':'Dispatch active','预计剩余：':'Estimated remaining: ',
    '按本队列同模型实际耗时中位数估计（含准备时间）':'Estimated from per-model observed median wall time, including setup','等待历史样本':'Awaiting timing samples','暂无状态':'No state yet','状态更新时间未知':'State age unknown','未观测':'Not observed',
    '已完成有效测试':'Valid tests completed','尝试记录':'Attempt history','每项为一次尝试，同一测试名额可有多次重试记录':'Each row is an attempt; a test slot can have multiple retries','顶部按原始测试名额计数，重试不增加总任务。未补足且未排队':'Top counters use original test slots; retries do not add tasks. Unfilled and not queued','历史已结束尝试':'Historical finished attempts','尝试记录总数（含待测）':'Attempt records including pending','有效测试包含正常算法失败；异常不占重复名额，连续5次异常跳过本模型/场景。':'Valid tests include observed algorithm failures; invalid attempts do not consume slots. Five consecutive invalid attempts skip this model/scene.',
    '实时 Ego':'Live Ego','任务列表':'Tasks','取消全部待测':'Cancel all pending','全部状态':'All statuses','每项 = 一个模型 × 一个场景 × 一次重复':'Each task = one model × one scene × one repeat','模型 / 场景':'Model / scene','重复':'Repeat','状态':'Status','耗时':'Duration','操作':'Actions','取消待测':'Cancel pending','手动终止并记录中断状态':'Stop and retain interruption evidence','手动终止':'Stop attempt',
    '还没有任务，从“创建测试”开始':'No tasks yet. Start in Create tests.','暂无运行中的 Ego。开始队列后在此查看；命令行启动的新测试也会自动显示。':'No active Ego. Queued and newly launched CLI attempts appear here.',
    '启动 / 加载地图':'Starting / loading map','连接 CARLA':'Connecting to CARLA','加载场景地图':'Loading scene map','规划导航路线':'Planning navigation','生成 Ego':'Spawning Ego','加载模型':'Loading model','传感器准备':'Preparing sensors','背景初始化':'Initializing background','正式评测':'Evaluating','等待Ego生成':'Awaiting Ego','已结束':'Finished','运行中':'Running','终止清理中':'Stopping / cleaning up','人工终止':'Interrupted','已取消':'Cancelled','诊断':'Diagnostic','完成':'Completed','失败':'Failed',
    '静止':'Stationary','状态距今':'State age','位置':'Position','尚未生成':'Not spawned','仿真':'Simulation','状态更新中断，请查看运行是否阻塞':'Telemetry stale; inspect whether the process is blocked','近期位置轨迹（自动缩放）':'Recent positions (auto-scaled)',
    '按模型和场景展开。只对明确选中的有效重复运行计算均值。':'Explore by model and scene. Means use explicitly selected valid repetitions.',
    '均值包含有观测的正常失败；人工终止、诊断和程序异常单列排除。图中 DS 使用 0–100，其余指标使用 0–1。BC/HC/SP 的全基准统计仍需完整场景集合。':'Means include observed task failures; manual stops, diagnostics and runtime errors are excluded. DS uses 0–100; other scores use 0–1. Benchmark BC/HC/SP require the full intended scene set.',
    '选择已运行场景':'Select a recorded scene','查看运行记录':'View attempts','生成本场景均值数据与图':'Generate scene means & figures','有效评分观测':'Valid scoring observation','尚在运行':'Still running','无效／排除':'Invalid / excluded','请选择有结果的模型和场景':'Select a model and scene with results',
    '均值报告':'Mean report','次有效，':'valid, ','次排除':'excluded','生成中…':'Generating…','展开数据与图':'Open data & figures','下载':'Download','指标':'Metric','均值':'Mean','样本 SD':'Sample SD','最小 / 最大':'Min / max','九项基础指标':'Nine basic metrics','单次通过率':'Run pass rate','展开':'Expand',' 图':' figure','有效 n=':'valid n=',
    '本地测试工具':'Local test console','● 连接中':'● Connecting','● 本地已连接':'● Connected locally','● 连接已断开':'● Disconnected','本地适配':'Local adaptation','已有窗口':'Existing server','自动离屏':'Managed offscreen',
    '已请求终止，正在保存状态和清理资源':'Stop requested; saving state and cleaning up','已请求终止命令行运行，正在等待清理':'CLI stop requested; awaiting cleanup','正在生成数据和图，完成后点击“展开”。':'Generating data and figures. Open the report when ready.','已加入 ':'Added ','检查队列后点击“开始”。':'Review the queue, then click Start.',
    '删除本次结果':'Delete this result','删除结果确认':'Delete result','移入回收站':'Move to recycle bin','取消':'Cancel','本次运行将从结果列表移除，文件保留在该模型回收站，可恢复。':'This attempt will disappear from results. Files remain in the model recycle bin and can be restored.','结果回收站':'Result recycle bin','查看回收站':'Open recycle bin','恢复':'Restore','回收站为空':'Recycle bin is empty','结果已移入回收站':'Result moved to recycle bin','结果已恢复':'Result restored','无评分：启动失败或尚未产生成绩':'No score: startup failed or no metrics produced yet','历史分数／不计入有效统计':'Recorded scores / excluded from valid statistics','相同终端命令':'Equivalent CLI command','保存位置':'Output directory',
    '模型':'Model','场景':'Scene','已移除来源，报告失效':'Source removed; report is stale','秒':'s','分 ':'min '
  };
  Object.assign(pairs, {'算法失败速度上限 / km/h':'Algorithm failure speed limit / km/h','距参考轨迹上限 / m':'Reference path distance limit / m','超过上限立即记为算法失败并继续队列；0表示关闭。速度含垂直分量；距离为二维位置到参考轨迹线段的最近距离，仅用CPU，不占模型显存。仅适用于算法，专家保持原脚本。':'Exceeding a limit records an algorithm failure and continues the queue; 0 disables. Speed includes vertical motion. Distance is CPU-only nearest XY reference-segment distance. Expert scripts are unchanged.'});
  Object.assign(pairs, {'背景启动前稳定帧数':'Model control frames before background startup','保存算法输入相机图片（默认不保存）':'Save model input camera images (off by default)','赋予初速度并稳定运行':'Applying initial speed and stabilizing','打开保存文件夹':'Open output folder','打开结果文件夹':'Open result folder','生成并保存均值数据与图':'Generate and save means and figures','已打开保存文件夹：':'Opened folder: ','服务器启动中，等待RPC就绪':'Server starting; waiting for RPC readiness','自动无渲染':'Managed no rendering','无渲染':'No rendering','渲染方式':'Rendering mode','自动：专家无渲染，算法离屏渲染':'Auto: no rendering for experts, offscreen for models','离屏渲染（保留相机图像）':'Offscreen rendering (camera images retained)','完全无渲染（仅专家独立实例）':'No rendering (owned expert server only)','服务器或地图准备中，尚未进入自车生成阶段':'Preparing server or map; ego spawn has not started','等待自车首帧':'Waiting for the first ego snapshot','工作进程存活，等待本阶段完成；尚无新的车辆观测':'Worker alive; phase still in progress; no new ego sample','每张 GPU 自动启动独立服务器；专家默认无渲染，算法保留相机离屏渲染。多卡端口按基础端口 + 100 分配。':'Each GPU launches an independent server. Experts default to no rendering; camera models use offscreen rendering. Ports use base + 100 per GPU.'});
  Object.assign(pairs,{'当前队列':'Current queue','正式测试队列':'Formal test queue','调试测试队列（独立结果）':'Debug queue (separate results)','连续异常后跳过':'Skipped after consecutive errors','连续异常跳过记录':'Skipped scene records','无效，不占重复名额':'Invalid; repeat slot retained','异常补测 · 尝试 ':'Retry attempt '});
  Object.assign(pairs,{
    '自动启动独立 CARLA（可视化，每次重启）':'Launch owned CARLA (visible, restart per attempt)',
    '使用已有 CARLA（须已加载目标地图）':'Use existing CARLA (target map must be loaded)',
    '自动可视化':'Managed visible',
    '每次结束并回收旧实例后，直接启动下一目标地图；算法保留相机离屏渲染。':'Reap the previous server before booting the next target map; camera models retain offscreen rendering.',
    '须已在目标地图进入 Play，且无遗留车辆、行人或传感器；不会自动切图。地图不符或服务器失联会暂停当前队列。':'Requires Play on the target map with no leftover vehicles, walkers or sensors. No live map switching; map mismatch or server loss pauses this queue.',
    '每次关闭并回收旧实例，再用可视化游戏窗口直接启动目标地图；保留相机渲染与跟车视角。':'Close and reap each server, then boot the target map in a visible game window with camera rendering and chase view.',
    'CARLA需要人工准备或进程清理未完成，队列已暂停；请检查地图、遗留演员和端口后继续。':'Queue paused: CARLA needs manual preparation or process cleanup failed. Check the map, leftover actors and ports before resuming.'
  });
  Object.assign(pairs,{
    '选择当前模型的全部或部分运行生成数据与图，点击按钮复制保存路径。':'Select all or some runs of the current model, generate figures and copy the output path.',
    '保存全部输入相机 JPG（原分辨率，默认不保存）':'Save all input cameras as JPG (native resolution, off by default)',
    '全部已运行场景':'All recorded scenes','全选当前模型有效结果':'Select all valid model results','清空结果选择':'Clear result selection',
    '生成所选结果数据与图':'Generate selected results and figures','复制结果路径':'Copy result path','复制报告路径':'Copy report path',
    '已复制路径：':'Path copied: ','无法自动复制，请手动复制路径：':'Copy failed; copy this path manually: ',
    '当前模型没有匹配的运行结果':'No matching results for this model','所选场景':'Selected scenes','结果报告':'Results report',
    '正在生成所选结果的数据与图，完成后可复制报告路径。':'Generating selected data and figures. Copy the report path when complete.',
    '跨场景先计算各场景均值，再等权汇总；误差线为场景间样本SD，单场景为重复间SD。':'Across scenes, average repeats within each scene, then give scenes equal weight. Error bars show sample SD across scenes (across repeats for one scene).'
  });
  Object.assign(pairs,{
    '须已在目标地图进入 Play，且无遗留车辆、行人或传感器；不会自动切图。异常会记录并自动补测，连续5次无效跳过该场景；不会自动重启用户编辑器。':'Requires Play on the target map without leftover dynamic actors. No hot map switching. Errors retry automatically; five consecutive invalid attempts skip the scene. User-owned editors are never restarted.',
    '；异常已记录，调度将自动重试。':'; error recorded; dispatch will retry automatically.'
  });
  const ordered=Object.entries(pairs).sort((a,b)=>b[0].length-a[0].length);
  const pattern=new RegExp(ordered.map(([s])=>s.replace(/[.*+?^${}()|[\]\\]/g,'\\$&')).join('|'),'g');
  function t(value){return language==='en'?String(value).replace(pattern,match=>pairs[match]):String(value);}
  const originals=new WeakMap();
  let observer;
  function nodeText(node){const previous=originals.get(node);const source=previous&&node.nodeValue===previous.output?previous.source:node.nodeValue;const output=t(source);originals.set(node,{source,output});if(node.nodeValue!==output)node.nodeValue=output;}
  function apply(){if(observer)observer.disconnect();document.documentElement.lang=language==='en'?'en':'zh-CN';const walker=document.createTreeWalker(document.body,NodeFilter.SHOW_TEXT);while(walker.nextNode()){const node=walker.currentNode;if(!['SCRIPT','STYLE'].includes(node.parentElement?.tagName))nodeText(node);}for(const el of document.querySelectorAll('[placeholder],[aria-label],title')){for(const attr of ['placeholder','aria-label'])if(el.hasAttribute(attr)){const key='i18n'+attr.replace('-','');if(!el.dataset[key])el.dataset[key]=el.getAttribute(attr);el.setAttribute(attr,t(el.dataset[key]));}}document.title=t('RoadTailBench · 测试台');document.getElementById('language').value=language;if(observer)observer.observe(document.body,{childList:true,subtree:true,characterData:true});}
  function start(){observer=new MutationObserver(apply);apply();document.getElementById('language').addEventListener('change',event=>{language=event.target.value;localStorage.setItem('rtb.language',language);apply();});}
  return {t,start,apply,get language(){return language;}};
})();
