const { test } = require('node:test');
const assert = require('node:assert/strict');
const { mkdtempSync, rmSync } = require('node:fs');
const { tmpdir } = require('node:os');
const path = require('node:path');
const { webcrypto } = require('node:crypto');
const { buildSync } = require('esbuild');

// Exercise the real composable without a browser, camera, or mounted polling loop.
global.document = { documentElement: {}, hidden: false, createElement:()=>({}) };
global.crypto = webcrypto;
Object.defineProperty(global, 'localStorage', {value:{getItem:()=>null}, configurable:true});
const sessionValues=new Map();
global.sessionStorage={getItem:key=>sessionValues.get(key)||null,setItem:(key,value)=>sessionValues.set(key,value),removeItem:key=>sessionValues.delete(key)};
const temp = mkdtempSync(path.join(tmpdir(), 'capture-test-'));
const outfile = path.join(temp, 'harness.cjs');
buildSync({ stdin: { contents: `
  import { createSSRApp, createRenderer, nextTick } from 'vue';
  import { renderToString } from 'vue/server-renderer';
  import { useCapture, takeDuration, takeDisplayState, deviceStage, deviceHint } from './src/mobile/useCapture.js';
  export { takeDuration, takeDisplayState, deviceStage, deviceHint };
  export { savedCapture, needsClockRecovery, calibrationStatus } from './src/mobile/useCapture.js';
  export { setLanguage } from './src/mobile/i18n.js';
  export async function capture() {
    let result;
    await renderToString(createSSRApp({setup(){result=useCapture();return ()=>null;}}));
    return result;
  }
  export { nextTick };
  export function liveCapture() {
    let result;
    const renderer=createRenderer({createElement:()=>({}),createComment:()=>({}),createText:()=>({}),insert(){},remove(){},setText(){},setElementText(){},parentNode:()=>null,nextSibling:()=>null});
    const app=renderer.createApp({setup(){result=useCapture();return ()=>null;}});
    app.mount({});
    return {value:result,unmount:()=>app.unmount()};
  }`, resolveDir: path.resolve(__dirname, '..') },
  bundle: true, platform: 'node', format: 'cjs', outfile });
const { capture, liveCapture, nextTick, takeDuration, takeDisplayState, deviceStage, deviceHint, savedCapture, needsClockRecovery, calibrationStatus, setLanguage } = require(outfile);
rmSync(temp, { recursive: true });
const snapshot = (state='idle', task='qa', output='/take/1') => ({
  state, output_path: output, task_status: { task: { task_id: task } },
});
const response = (value, status=200) => ({ ok: status < 400, status, json: async()=>value });

test('head progress and wrist evidence stay distinct from a current map match',()=>{
  const head={role:'head',name:'egohalo'},wrist={role:'left_hand',name:'insight1_b'};
  const h={online:true,localization_stage:'building',required_landmarks:10};
  const s={online:true,localized:true,clock_ready:true,tracking_mode:'map_match',map_revision:5};
  const mapping={statuses:{insight9:h,insight1_b:s},map_point_count:1};
  const show=(stage,online=true)=>calibrationStatus(wrist,{...mapping,statuses:{
    insight9:h,insight1_b:{...s,localization_stage:stage}}},online);
  assert.equal(calibrationStatus(head,mapping,true).text,'建图中 · 1/10 点');
  h.localization_stage='mapping';
  h.map_revision=5;
  mapping.map_point_count=433;
  assert.equal(calibrationStatus(head,mapping,true).text,'已建图 · 433 点');
  assert.equal(show('map_matched').tone,'ready');
  assert.equal(show('map_matched',false).text,'离线');
  assert.equal(show('tracking_lost').tone,'bad');
  for(const stage of ['reacquiring','static_hold','updating','vio_only','waiting_map','insufficient_correspondences',
                      'correcting','awaiting_relocalization']){
    assert.equal(show(stage).tone,'pending');
  }
  assert.equal(show('reacquiring').text,'等待重新匹配');
  assert.equal(show('correcting').text,'位姿修正中');
  assert.equal(show('awaiting_relocalization').text,'等待交叉验证');
  assert.equal(show('static_hold').text,'静止保持');
  assert.equal(show().text,'已定位');
  assert.equal(show('vio_only').rates,null);
  Object.assign(s,{match_hz:0,match_attempt_hz:1.2,reference_match_hz:0,match_age_sec:null});
  assert.deepEqual(show('searching').rates,{attempts:1.2,confirmed:0,reference:0,age:'尚未匹配'});
  s.match_age_sec=38.24;
  assert.equal(show('vio_only').rates.age,'38.2 秒前');
  Object.assign(s,{reference_count:7,reference_age_sec:38.61});
  assert.equal(show('vio_only').rates.anchors,7);
  assert.equal(show('vio_only').rates.anchorAge,'38.6 秒前');
  assert.equal(show('map_matched',false).rates,null);
  assert.equal(calibrationStatus(head,null,true).text,'离线');
  try {
    setLanguage('en');
    assert.equal(show('static_hold').text,'Static hold');
    assert.equal(show('correcting').text,'Correcting pose');
    assert.equal(show('vio_only').rates.age,'38.2 s ago');
    assert.equal(show('awaiting_relocalization').text,'Awaiting verification');
    assert.equal(calibrationStatus(head,mapping,true).text,'Mapped · 433 points');
  } finally { setLanguage('zh'); }
});

test('elapsed time uses the recorder start and freezes during saving',()=>{
  const take={task_id:'qa',take_id:1,bag_path:'/take/1',start_epoch_s:100};
  const timing={source:'recorder',started_at_epoch_s:110,stopped_at_epoch_s:null,duration_s:null};
  const status={state:'recording',current_take:take,output_path:take.bag_path,server_time:135.8,recording_timing:timing};
  assert.equal(takeDuration(take,status),'00:25');
  status.state='saving';status.recording_timing={...timing,stopped_at_epoch_s:135.8,duration_s:25.8};
  status.server_time=500;
  assert.equal(takeDuration(take,status),'00:25');
});

test('saved history uses MCAP duration even when task lifecycle lasted longer',()=>{
  const take={task_id:'qa',take_id:1,bag_path:'/take/1',start_epoch_s:100,end_epoch_s:150,
    recording_timing:{source:'mcap_metadata',started_at_epoch_s:110,duration_s:25.541367571}};
  assert.equal(takeDuration(take,{state:'saved',current_take:take,output_path:take.bag_path,recording_timing:{duration_s:25.2}}),'00:25');
});

test('a stale unfinished take cannot borrow another recording clock',()=>{
  const take={task_id:'qa',take_id:1,bag_path:'/take/1',state:'recording',start_epoch_s:100,
    recording_timing:{source:'recorder',started_at_epoch_s:110}};
  const status={state:'recording',current_take:{task_id:'other',take_id:1},output_path:'/take/2',server_time:500};
  assert.equal(takeDuration(take,status),'--:--');
});

test('failed or missing timing stays unknown, while a zero-length saved span is valid',()=>{
  assert.equal(takeDuration({state:'start_failed',start_epoch_s:100,end_epoch_s:120},{}),'--:--');
  assert.equal(takeDuration({recording_timing:{duration_s:NaN}},{}),'--:--');
  assert.equal(takeDuration({recording_timing:{duration_s:0}},{}),'00:00');
});

test('current history follows saving and completion without relabelling another take',()=>{
  const take={task_id:'qa',take_id:1,bag_path:'/take/1',state:'recording'};
  const status={state:'saving',current_take:take,output_path:take.bag_path};
  assert.equal(takeDisplayState(take,status),'finalizing');
  assert.equal(takeDisplayState({...take,task_id:'other'},status),'recording');
  status.state='saved';status.current_take={...take,state:'complete'};
  assert.equal(takeDisplayState(take,status),'complete');
  status.current_take.state='saved';
  assert.equal(takeDisplayState(take,status),'saved');
  assert.equal(take.state,'recording');
});

test('saved timing is already correct when the history request still has the live take',()=>{
  const take={task_id:'qa',take_id:1,bag_path:'/take/1',state:'recording',
    recording_timing:{source:'recorder',started_at_epoch_s:110,duration_s:null}};
  const status={state:'saved',output_path:take.bag_path,current_take:{...take,state:'complete',
    recording_timing:{source:'mcap_metadata',started_at_epoch_s:110,duration_s:25.541367571}}};
  assert.equal(takeDisplayState(take,status),'complete');
  assert.equal(takeDuration(take,status),'00:25');
});
async function harness(initial=snapshot(),keepSession=false) {
  if(!keepSession)sessionValues.clear();
  const value=await capture();
  value.online.value=true;value.status.value=initial;
  return value;
}

for(const background of ['calibration','task'])test(`a stalled ${background} cannot block Stop or cause a duplicate stop`,async()=>{
  const c=await harness(snapshot('recording')),posts=[];
  let release;
  const stalled=new Promise(resolve=>{release=resolve;});
  global.fetch=async(url,options)=>{
    if(options.method==='POST'){
      posts.push({url,body:JSON.parse(options.body)});
      if(url!=='/api/mobile/stop')return stalled;
      return response({state:'running'},202);
    }
    return response(url==='/api/tasks'?{tasks:[]}:snapshot('saved'));
  };
  const work=background==='calibration'?c.calibrate():c.action('/api/tasks/qa/activate');
  try{
    if(background==='calibration')await c.calibrate();
    const stop=c.record('stop');
    await c.record('stop');
    assert.equal(await stop,true);
    assert.equal(posts.length,2);
    assert.equal(posts[1].url,'/api/mobile/stop');
    assert.equal(posts[1].body.output_path,'/take/1');
    assert.equal(c.status.value.state,'saved');
    assert.equal(c.recordPending.value,null);
  }finally{
    release(background==='calibration'?response({message:'Mapper offline'},503):response({}));
    await work;
  }
  assert.equal(c.error.value,'');
  assert.equal(c.calibrationError.value,background==='calibration'?'Mapper offline':'');
});

test('returning to the foreground polls immediately and ignores an older in-flight status',async()=>{
  sessionValues.clear();
  const target=new EventTarget();
  document.addEventListener=target.addEventListener.bind(target);
  document.removeEventListener=target.removeEventListener.bind(target);
  let release,reads=0;
  global.fetch=async url=>{
    if(url!=='/api/mobile/status')return response({tasks:[]});
    if(++reads===1)return new Promise(resolve=>{release=resolve;});
    return response(snapshot('recording'));
  };
  const live=liveCapture();
  try{
    target.dispatchEvent(new Event('visibilitychange'));
    await new Promise(resolve=>setImmediate(resolve));
    assert.equal(live.value.status.value.state,'recording');
    release(response(snapshot('idle')));
    await new Promise(resolve=>setImmediate(resolve));
    assert.equal(live.value.status.value.state,'recording');
  }finally{live.unmount();}
  target.dispatchEvent(new Event('visibilitychange'));
  assert.equal(reads,2);
  delete document.addEventListener;delete document.removeEventListener;
});

test('a stalled task list cannot lock Stop after a confirmed Start', async()=>{
  const c=await harness(),posts=[];
  let command,release;
  const stalled=new Promise(resolve=>{release=resolve;});
  global.fetch=async(url,options)=>{
    if(url==='/api/tasks')return stalled;
    if(options.method==='POST'){
      posts.push(url);
      command={...JSON.parse(options.body),action:url.split('/').pop()};
      return response({...command,state:'running'},202);
    }
    return response({...snapshot(command.action==='start'?'recording':'saved'),
      recording_mode:'capture',operation:{...command,state:'complete'}});
  };
  try{
    const start=c.record('start');
    await new Promise(resolve=>setImmediate(resolve));
    assert.equal(c.status.value.state,'recording');
    assert.equal(c.pending.value,false);
    assert.equal(c.recordPending.value,null);
    assert.equal(await start,true);
    const stop=c.record('stop');
    await new Promise(resolve=>setImmediate(resolve));
    assert.deepEqual(posts,['/api/mobile/start','/api/mobile/stop']);
    assert.equal(c.pending.value,false);
    assert.equal(await stop,true);
  }finally{release(response({tasks:[]}));}
});

test('only the current recording gets its local or distributed save result',()=>{
  const status={...snapshot('saved'),current_take:{bag_path:'/take/1',state:'saved'}};
  assert.equal(savedCapture(status).state,'saved');
  status.current_take.state='complete';
  assert.equal(savedCapture(status).state,'complete');
  assert.equal(savedCapture({...status,output_path:'/take/2'}),null);
  assert.equal(savedCapture({...status,state:'saving'}),null);
  status.current_take.state='finalizing';
  assert.equal(savedCapture(status),null);
});

test('only a visible recovery choice permits camera restarts, including invalid image clocks', async()=>{
  const status={...snapshot(),preflight:{clocks:{ok:true},image_clocks:{devices:{wrist:{state:'ready'}}}}};
  const c=await harness(status),bodies=[];
  global.fetch=async(url,options)=>{
    if(options.method==='POST'){bodies.push(JSON.parse(options.body));return response({state:'synced'});}
    return response(status);
  };
  await c.synchronizeTime(needsClockRecovery(status));
  status.preflight.image_clocks.devices.wrist.state='invalid';
  await c.synchronizeTime(needsClockRecovery(status));
  assert.deepEqual(bodies,[{resync_cameras:true,recover_cameras:false},{resync_cameras:true,recover_cameras:true}]);
  assert.equal(needsClockRecovery({distributed:{clock:{ok:false}},camera_time_sync:{state:'needs_recovery'}}),true);
});

test('an acknowledged task change remains successful when task-list refresh disconnects', async()=>{
  const c=await harness();
  global.fetch=async(url, options)=>{
    if(options.method==='POST')return response({});
    if(url==='/api/mobile/status')return response(snapshot('idle','other'));
    throw new TypeError('Failed to fetch');
  };
  assert.equal(await c.action('/api/tasks/other/activate'),true);
  assert.equal(c.status.value.task_status.task.task_id,'other');
  assert.equal(c.error.value,'');
  assert.equal(c.pending.value,false);
});

test('two clients starting the same task converge on the active recording', async()=>{
  const c=await harness();
  global.fetch=async(url, options)=>options.method==='POST'
    ?response({message:'An operation is still running.'},409)
    :response(url==='/api/tasks'?{tasks:[]}:snapshot('starting'));
  assert.equal(await c.record('start'),true);
  assert.equal(c.status.value.state,'starting');
  assert.equal(c.error.value,'');
  assert.equal(c.recordPending.value,null);
});

test('a conflicting start on another task remains an error', async()=>{
  const c=await harness();
  global.fetch=async(url, options)=>options.method==='POST'
    ?response({message:'Conflict'},409):response(snapshot('recording','other'));
  assert.equal(await c.record('start'),false);
  assert.equal(c.error.value,'Conflict');
});

test('two clients stopping the same take converge on the save result', async()=>{
  const c=await harness(snapshot('recording'));
  global.fetch=async(url, options)=>options.method==='POST'
    ?response({message:'No capture recording is running.'},409)
    :response(url==='/api/tasks'?{tasks:[]}:snapshot('saved'));
  assert.equal(await c.record('stop'),true);
  assert.equal(c.error.value,'');
});

test('a stale stop cannot be reconciled against a later take', async()=>{
  const c=await harness(snapshot('recording'));
  global.fetch=async(url, options)=>options.method==='POST'
    ?response({message:'The recording has changed.'},409)
    :response(snapshot('saving','qa','/take/2'));
  assert.equal(await c.record('stop'),false);
  assert.equal(c.error.value,'The recording has changed.');
});

test('an actual rejected mutation is still reported', async()=>{
  const c=await harness();
  global.fetch=async(url, options)=>options.method==='POST'
    ?response({message:'Disk is full'},400):response(snapshot());
  assert.equal(await c.record('start'),false);
  assert.equal(c.error.value,'Disk is full');
});

test('late task-list responses cannot replace newer task counts', async()=>{
  const c=await harness();let release;
  global.fetch=()=>new Promise(resolve=>{release=resolve;});
  const old=c.loadTasks(),resolveOld=release;
  const newer=c.loadTasks(),resolveNew=release;
  resolveNew(response({tasks:[{task_id:'qa',stats:{recorded_takes:2}}]}));await newer;
  resolveOld(response({tasks:[{task_id:'qa',stats:{recorded_takes:1}}]}));await old;
  assert.equal(c.tasks.value[0].stats.recorded_takes,2);
});

test('a restored task read clears its own warning without clearing command errors', async()=>{
  const c=await harness();c.error.value='A real command failure';
  global.fetch=async()=>{throw new TypeError('Failed to fetch');};
  await assert.rejects(c.loadTasks());
  assert.notEqual(c.tasksError.value,'');
  global.fetch=async()=>response({tasks:[]});
  await c.loadTasks();
  assert.equal(c.tasksError.value,'');
  assert.equal(c.error.value,'A real command failure');
});

test('a lost recording ACK is confirmed by its exact operation ID', async()=>{
  const c=await harness();let command;
  global.fetch=async(url,options)=>{
    if(options.method==='POST'){command=JSON.parse(options.body);throw new TypeError('Failed to fetch');}
    return response(url==='/api/tasks'?{tasks:[]}:{...snapshot('starting'),operation:{command_id:command.command_id,action:'start',state:'running'}});
  };
  assert.equal(await c.record('start'),true);
  assert.equal(c.error.value,'');
  assert.equal(sessionValues.has('insight-capture.record-command'),false);
});

test('lost recording ACK must not be attributed to a different operation', async()=>{
  const c=await harness();
  global.fetch=async(url,options)=>{
    if(options.method==='POST')throw new TypeError('Failed to fetch');
    return response({...snapshot('starting'),operation:{command_id:'another-command',action:'start',state:'running'}});
  };
  assert.equal(await c.record('start'),false);
  assert.match(c.error.value,/待确认/);
  assert.equal(sessionValues.has('insight-capture.record-command'),true);
});

test('a retried unconfirmed recording uses the same command after page reload', async()=>{
  const c=await harness();let first;
  global.fetch=async(url,options)=>{if(options.method==='POST')first=JSON.parse(options.body);throw new TypeError('offline');};
  assert.equal(await c.record('start'),false);
  const restored=await harness(snapshot(),true);let retried;
  global.fetch=async(url,options)=>{
    if(options.method==='POST'){retried=JSON.parse(options.body);return response({});}
    return response(url==='/api/tasks'?{tasks:[]}:snapshot('starting'));
  };
  assert.equal(await restored.record('start'),true);
  assert.equal(retried.command_id,first.command_id);
});

test('lost start ACK is reconciled by its receipt after another client already stopped', async()=>{
  const c=await harness();let command,queries=0,posts=0;
  global.fetch=async(url,options)=>{
    if(options.method==='POST'){posts++;command=JSON.parse(options.body);throw new TypeError('lost ACK');}
    if(url.startsWith('/api/mobile/commands/')){queries++;return response({operation:{command_id:command.command_id,action:'start',state:'complete',error:null}});}
    return response(url==='/api/tasks'?{tasks:[]}:{...snapshot('saved'),operation:{command_id:'other-stop',action:'stop',state:'complete'}});
  };
  assert.equal(await c.record('start'),true);
  assert.equal(posts,1);assert.ok(queries>=1);
  assert.equal(c.error.value,'');assert.equal(sessionValues.has('insight-capture.record-command'),false);
});

test('a historical failed ACK is shown even if the device latest operation succeeded', async()=>{
  const c=await harness();
  global.fetch=async(url,options)=>options.method==='POST'
    ?response({state:'error',error:'Camera was missing'})
    :response(url==='/api/tasks'?{tasks:[]}:{...snapshot('saved'),operation:{command_id:'other-stop',action:'stop',state:'complete'}});
  assert.equal(await c.record('start'),false);
  assert.equal(c.error.value,'Camera was missing');
  assert.equal(sessionValues.has('insight-capture.record-command'),false);
});

test('unavailable receipt lookup keeps current status online and the write unconfirmed', async()=>{
  const c=await harness();let posts=0;
  global.fetch=async(url,options)=>{
    if(options.method==='POST'){posts++;throw new TypeError('lost ACK');}
    if(url.startsWith('/api/mobile/commands/'))throw new TypeError('lookup unavailable');
    return response(snapshot('saved'));
  };
  assert.equal(await c.record('start'),false);
  assert.equal(posts,1);assert.equal(c.online.value,true);assert.equal(c.status.value.state,'saved');
  assert.match(c.error.value,/待确认/);
});

test('interrupted receipt clears pending identity without claiming success or repeating start', async()=>{
  const c=await harness();let command,posts=0;
  global.fetch=async(url,options)=>{
    if(options.method==='POST'){posts++;command=JSON.parse(options.body);throw new TypeError('lost ACK');}
    if(url.startsWith('/api/mobile/commands/'))return response({operation:{command_id:command.command_id,action:'start',state:'interrupted',error:'Service restarted; check the recording'}});
    return response(snapshot('saved'));
  };
  assert.equal(await c.record('start'),false);
  assert.equal(posts,1);assert.equal(c.error.value,'Service restarted; check the recording');
  await nextTick();
  assert.equal(sessionValues.has('insight-capture.record-command'),false);
});

for(const state of ['complete','interrupted','error'])test(`page reload resolves an older ${state} receipt using reads only`,async()=>{
  sessionValues.clear();
  sessionValues.set('insight-capture.record-command',JSON.stringify({command_id:'old-command',action:'start',task_id:'qa',output_path:null}));
  const receiptError=state==='complete'?null:`Previous operation ${state}`;
  let reads=0;
  global.fetch=async(url,options)=>{
    assert.notEqual(options.method,'POST','Reopening a page must not repeat a mutation');
    if(url.startsWith('/api/mobile/commands/')){reads++;return response({operation:{command_id:'old-command',action:'start',state,error:receiptError}});}
    return response(url==='/api/tasks'?{tasks:[]}:{...snapshot('saved'),operation:{command_id:'later-stop',action:'stop',state:'complete',error:null}});
  };
  const live=liveCapture(),c=live.value;
  try{
    await new Promise(resolve=>setImmediate(resolve));await nextTick();
    assert.ok(reads>=1);assert.equal(c.error.value,receiptError||'');
    assert.equal(c.status.value.state,'saved');assert.equal(c.online.value,true);
    assert.equal(sessionValues.has('insight-capture.record-command'),false);
  }finally{live.unmount();}
});

test('slow receipt lookup cannot pause live polling or overwrite a newer Take',async()=>{
  sessionValues.clear();
  sessionValues.set('insight-capture.record-command',JSON.stringify({command_id:'slow-receipt',action:'start',task_id:'qa',output_path:null}));
  const timeout=global.setTimeout;
  let release,pollAgain,reads=0,lookups=0;
  global.setTimeout=(fn,ms,...args)=>{
    if(ms===1500){pollAgain=fn;return;}
    return timeout(fn,ms,...args);
  };
  global.fetch=async(url)=>{
    if(url.startsWith('/api/mobile/commands/')){lookups++;return new Promise(resolve=>{release=resolve;});}
    if(url==='/api/mobile/status')return response(++reads===1?snapshot('saved'):snapshot('recording','qa','/take/2'));
    return response({tasks:[]});
  };
  const live=liveCapture(),c=live.value;
  try{
    await new Promise(resolve=>setImmediate(resolve));
    assert.equal(c.online.value,true);assert.equal(c.status.value.state,'saved');
    assert.equal(typeof pollAgain,'function');
    await pollAgain();
    assert.equal(c.status.value.state,'recording');assert.equal(lookups,1);
    release(response({operation:{command_id:'slow-receipt',action:'start',state:'complete',error:null}}));
    await new Promise(resolve=>setImmediate(resolve));
    assert.equal(c.status.value.output_path,'/take/2');
    assert.equal(sessionValues.has('insight-capture.record-command'),false);
  }finally{
    global.setTimeout=timeout;live.unmount();
  }
});

test('lost creation ACK is recovered without creating a second task', async()=>{
  const c=await harness();let task,posts=0;
  global.fetch=async(url,options)=>{
    if(url==='/api/tasks'&&options.method==='POST'){
      const payload=JSON.parse(options.body);task={...payload,task_id:payload.id};posts++;throw new TypeError('lost ACK');
    }
    if(url==='/api/tasks')return response({tasks:[task]});
    if(options.method==='POST')return response({});
    return response(snapshot('idle',task.task_id));
  };
  assert.equal(await c.createAndActivateTask('QA','instruction'),true);
  assert.equal(posts,1);assert.equal(c.taskDraft.value,null);assert.equal(c.error.value,'');
});

test('unknown creation outcome survives reload and retries the same task ID', async()=>{
  const c=await harness();let created,ids=[];
  global.fetch=async(url,options)=>{
    if(options.method==='POST'){created=JSON.parse(options.body);ids.push(created.id);}
    throw new TypeError('offline');
  };
  assert.equal(await c.createAndActivateTask('QA','instruction'),false);
  const restored=await harness(snapshot(),true);
  global.fetch=async(url,options)=>{
    if(url==='/api/tasks'&&options.method==='POST'){ids.push(JSON.parse(options.body).id);return response({message:'Task already exists'},400);}
    if(url==='/api/tasks')return response({tasks:[{...created,task_id:created.id}]});
    if(options.method==='POST')return response({});
    return response(snapshot('idle',created.id));
  };
  assert.equal(await restored.createAndActivateTask('QA','instruction'),true);
  assert.equal(ids.length,2);assert.equal(new Set(ids).size,1);assert.equal(restored.taskDraft.value,null);
});

test('activation interrupted after creation resumes without creating again', async()=>{
  const c=await harness();let created,createPosts=0,activatePosts=0;
  global.fetch=async(url,options)=>{
    if(url==='/api/tasks'&&options.method==='POST'){createPosts++;created=JSON.parse(options.body);return response({});}
    throw new TypeError('offline');
  };
  assert.equal(await c.createAndActivateTask('QA','instruction'),false);
  assert.equal(c.taskDraft.value.created,true);
  const restored=await harness(snapshot(),true);
  global.fetch=async(url,options)=>{
    if(options.method==='POST'){assert.equal(url,`/api/tasks/${created.id}/activate`);activatePosts++;return response({});}
    return response(url==='/api/tasks'?{tasks:[]}:{...snapshot('idle',created.id),task_status:{active:true,task:{task_id:created.id}}});
  };
  assert.equal(await restored.createAndActivateTask('QA','instruction'),true);
  assert.equal(createPosts,1);assert.equal(activatePosts,1);
});

test('an activation ACK lost after success is confirmed from current task', async()=>{
  const c=await harness();let created;
  global.fetch=async(url,options)=>{
    if(url==='/api/tasks'&&options.method==='POST'){created=JSON.parse(options.body);return response({});}
    if(options.method==='POST')throw new TypeError('lost ACK');
    return response(url==='/api/tasks'?{tasks:[]}:{...snapshot('idle',created.id),task_status:{active:true,task:{task_id:created.id}}});
  };
  assert.equal(await c.createAndActivateTask('QA','instruction'),true);
  assert.equal(c.taskDraft.value,null);assert.equal(c.error.value,'');
});

test('a definite creation rejection unlocks the form and preserves the reason', async()=>{
  const c=await harness();
  global.fetch=async(url,options)=>options.method==='POST'?response({message:'Invalid task'},400):response({tasks:[]});
  assert.equal(await c.createAndActivateTask('QA','instruction'),false);
  assert.equal(c.taskDraft.value,null);assert.equal(c.error.value,'Invalid task');
});

test('poll acknowledgement arriving before a lost POST response must win', async()=>{
  sessionValues.clear();let command,rejectPost,offline=false;
  global.fetch=async(url,options)=>{
    if(options.method==='POST'){
      command=JSON.parse(options.body);
      return new Promise((resolve,reject)=>{rejectPost=reject;});
    }
    if(offline)throw new TypeError('offline');
    return response(url==='/api/tasks'?{tasks:[]}:snapshot('recording'));
  };
  const live=liveCapture(),c=live.value;
  try{
    await new Promise(resolve=>setImmediate(resolve));
    const stopping=c.record('stop');
    c.status.value={...snapshot('saving'),operation:{command_id:command.command_id,action:'stop',state:'running'}};
    await nextTick();
    offline=true;rejectPost(new TypeError('lost stop ACK'));
    await stopping;await nextTick();
    assert.equal(c.error.value,'');
    assert.equal(sessionValues.has('insight-capture.record-command'),false);
  }finally{live.unmount();}
});

test('leaving unfinished setup clears only the browser draft and sends no delete', async()=>{
  const c=await harness();
  global.fetch=async()=>{throw new TypeError('offline');};
  assert.equal(await c.createAndActivateTask('QA','instruction'),false);
  assert.notEqual(c.taskDraft.value,null);
  global.fetch=()=>{assert.fail('Leaving setup must not mutate server data');};
  assert.equal(c.leaveTaskCreation(),true);
  assert.equal(c.taskDraft.value,null);
  assert.equal(sessionValues.has('insight-capture.task-draft'),false);
});


test('cold failure differs from connecting and clears after each automatic reconnect', async()=>{
  sessionValues.clear();let settleInitial,first=true,fail=false;
  global.fetch=async(url)=>{
    if(url==='/api/mobile/status'){
      if(first){first=false;return new Promise(resolve=>{settleInitial=resolve;});}
      return fail?response({error:'QA unavailable'},503):response(snapshot());
    }
    return response(url==='/api/tasks'?{tasks:[]}:{});
  };
  const live=liveCapture(),c=live.value;
  const until=async predicate=>{
    const deadline=Date.now()+2500;
    while(!predicate()){
      assert.ok(Date.now()<deadline,'automatic status transition timed out');
      await new Promise(resolve=>setTimeout(resolve,20));
    }
  };
  try{
    assert.equal(c.online.value,false);
    assert.equal(c.connectionFailed.value,false);
    settleInitial(response({error:'QA initial unavailable'},503));
    await until(()=>c.connectionFailed.value);
    assert.equal(c.online.value,false);assert.equal(c.status.value,null);
    await until(()=>c.online.value);
    assert.equal(c.connectionFailed.value,false);
    const previous=c.status.value;
    fail=true;await until(()=>c.connectionFailed.value);
    assert.equal(c.online.value,false);assert.equal(c.status.value,previous);
    fail=false;await until(()=>c.online.value);
    assert.equal(c.connectionFailed.value,false);
  }finally{live.unmount();settleInitial(response({},503));}
});

test('an older failed status read cannot mark a newer snapshot offline', async()=>{
  sessionValues.clear();let statusReads=0,rejectOld;
  global.fetch=async(url,options)=>{
    if(options.method==='POST')return response({});
    if(url==='/api/mobile/status'){
      statusReads++;
      if(statusReads===2)return new Promise((resolve,reject)=>{rejectOld=reject;});
      return response(snapshot('idle',statusReads===1?'old':'new'));
    }
    return response(url==='/api/tasks'?{tasks:[]}:{});
  };
  const live=liveCapture(),c=live.value;
  try{
    const deadline=Date.now()+3000;
    while(!rejectOld){assert.ok(Date.now()<deadline);await new Promise(resolve=>setTimeout(resolve,20));}
    assert.equal(await c.action('/api/tasks/new/activate'),true);
    assert.equal(c.status.value.task_status.task.task_id,'new');
    rejectOld(new TypeError('late older read failure'));
    await new Promise(resolve=>setImmediate(resolve));
    assert.equal(c.online.value,true);assert.equal(c.connectionFailed.value,false);
    assert.equal(c.status.value.task_status.task.task_id,'new');
  }finally{live.unmount();rejectOld?.(new TypeError('test cleanup'));}
});

test('camera stage separates missing images from a fresh wrong timestamp',()=>{
  const device={name:'left'};
  const status={system:{camera_links:[{namespace:'left'}]},preflight:{
    clocks:{devices:{left:{ok:true}}},camera_health:{left:{image_fresh:true,vio_fresh:true}},
    image_clocks:{devices:{left:{ok:true,state:'ready'}}},
  }};
  assert.equal(deviceStage(device,status),'已就绪');
  status.preflight.image_clocks.devices.left={ok:false,state:'invalid'};
  assert.equal(deviceStage(device,status),'图像时间戳异常');
  status.preflight.image_clocks.devices.left={ok:false,state:'stale'};
  assert.equal(deviceStage(device,status),'等待图像');
  status.preflight.image_clocks.devices.left={ok:false,state:'missing'};
  assert.equal(deviceStage(device,status),'等待图像');
  status.system.camera_links=[];
  assert.equal(deviceStage(device,status),'等待 USB 连接');
});

function cameraStatus(state='NOT_INITED') {
 return {system:{camera_links:[{namespace:'head'}]},preflight:{
  clocks:{devices:{head:{ok:true}}},image_clocks:{devices:{head:{ok:true,state:'ready'}}},
  camera_health:{head:{image_fresh:true,vio_fresh:false,vio_status:state,vio_status_fresh:true}},
 }};
}
test('head stage follows its distributed clock check and recovers on live frames',()=>{
 const device={name:'head'},status=cameraStatus();
 status.system.camera_links[0].host='169.254.10.1';
 status.preflight.clocks=null;
 status.distributed={clock:{devices:{}}};
 assert.equal(deviceStage(device,status),'等待校时结果');
 const clock={host:'169.254.10.1',ok:false,error:'UDP NTP refused'};
 status.distributed.clock.devices.EgoHalo=clock;
 assert.equal(deviceStage(device,status),'校时校验失败');
 clock.ok=true;
 assert.equal(deviceStage(device,status),'定位尚未初始化');
 assert.ok(deviceHint(device,status));
 status.preflight.camera_health.head.vio_fresh=true;
 assert.equal(deviceStage(device,status),'已就绪');
});
test('native VIO states distinguish initialization, tracking, calibration and recovery',()=>{
 for(const [state,label] of Object.entries({NOT_INITED:'定位尚未初始化',NO_CALIBRATION:'缺少相机标定',TRACKING_LOST:'定位跟踪丢失',RESTARTING:'正在恢复定位',STOPPED:'定位已停止',DATA_LOST:'定位输入中断'})){
  const status=cameraStatus(state);
  assert.equal(deviceStage({name:'head'},status),label);
  assert(deviceHint({name:'head'},status).length>10);
 }
 assert.match(deviceHint({name:'head'},cameraStatus('NO_CALIBRATION')),/只重建公共地图/);
});
test('expired and unknown VIO status never become a specific diagnosis',()=>{
 const status=cameraStatus();status.preflight.camera_health.head.vio_status_fresh=false;
 assert.equal(deviceStage({name:'head'},status),'等待定位数据');
 assert.match(deviceHint({name:'head'},status),/暂未收到新的/);
 assert.doesNotMatch(deviceHint({name:'head'},status),/光线/);
 status.preflight.camera_health.head.vio_status_fresh=true;
 status.preflight.camera_health.head.vio_status='FUTURE_STATE';
 assert.equal(deviceStage({name:'head'},status),'等待定位数据');
 assert.match(deviceHint({name:'head'},status),/不能确认原因/);
});
test('earlier connection and clock failures take priority over VIO troubleshooting',()=>{
 for(const change of [s=>s.system.camera_links=[],s=>s.preflight.clocks.devices.head.ok=false,
  s=>s.preflight.camera_health.head.image_fresh=false,s=>s.preflight.image_clocks.devices.head={ok:false,state:'invalid'},
  s=>s.system.managed_camera_startup=true]){
  const status=cameraStatus();change(status);assert.equal(deviceHint({name:'head'},status),'');
  assert.notEqual(deviceStage({name:'head'},status),'定位尚未初始化');
 }
});
test('new pose data clears the diagnostic even before the next status heartbeat',()=>{
 const status=cameraStatus();status.preflight.camera_health.head.vio_fresh=true;
 assert.equal(deviceStage({name:'head'},status),'已就绪');assert.equal(deviceHint({name:'head'},status),'');
});


test('start carries the task displayed when the operator clicked',async()=>{
  const c=await harness(snapshot('idle','displayed'));
  let submitted;
  global.fetch=async(url,options)=>{
    if(options.method==='POST') {
      submitted=JSON.parse(options.body);
      return response({message:'采集任务已变更，请确认当前任务后再开始录制。'},409);
    }
    return response(url==='/api/tasks'?{tasks:[]}:snapshot('idle','other-client-task'));
  };
  assert.equal(await c.record('start'),false);
  assert.equal(submitted.task_id,'displayed');
  assert.equal(c.status.value.task_status.task.task_id,'other-client-task');
  assert.equal(c.error.value,'采集任务已变更，请确认当前任务后再开始录制。');
  assert.equal(c.pending.value,false);
});

for(const outcome of ['removed','present','unreadable','rejected'])test(`task deletion reconciles ${outcome} without repeating the write`,async()=>{
 const c=await harness();let writes=0;
 global.fetch=async(url,options={})=>{
  if(options.method==='POST'){
   writes++;assert.equal(JSON.parse(options.body).expected_recorded_takes,2);
   if(outcome==='rejected')return response({message:'count changed'},409);
   throw new TypeError('Connection lost');
  }
  if(url==='/api/mobile/status')return response(snapshot());
  if(url==='/api/tasks'){
   if(outcome==='unreadable')throw new TypeError('offline');
   return response({tasks:outcome==='removed'?[]:[{task_id:'qa'}]});
  }
  throw new Error(url);
 };
 assert.equal(await c.deleteTask({task_id:'qa',stats:{recorded_takes:2}}),outcome==='removed');
 assert.equal(writes,1);assert.equal(c.pending.value,false);
});

for(const outcome of ['removed','present','unreadable','rejected','already-deleted'])test(`single Take deletion reconciles ${outcome} without a second write`,async()=>{
 const c=await harness();let writes=0;
 global.fetch=async(url,options={})=>{
  if(options.method==='POST'){
   writes++;assert.equal(url,'/api/tasks/qa/recordings/7/delete');assert.equal(JSON.parse(options.body).bag_name,'take7');
   if(outcome==='rejected')return response({message:'recording busy'},409);
   if(outcome==='already-deleted')return response({message:'not found'},404);
   throw new TypeError('Connection lost');
  }
  if(url==='/api/mobile/status')return response(snapshot());
  if(url==='/api/tasks/qa/recordings'){
   if(outcome==='unreadable')throw new TypeError('offline');
   return response({takes:['removed','already-deleted'].includes(outcome)?[]:[{take_id:7}]});
  }
  if(url==='/api/tasks')return response({tasks:[]});
  throw new Error(url);
 };
 assert.equal(await c.deleteTake('qa',{take_id:7,bag_name:'take7'}),['removed','already-deleted'].includes(outcome));
 assert.equal(writes,1);assert.equal(c.pending.value,false);
});
