const {test}=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const os=require('node:os');
const path=require('node:path');
const {build}=require('esbuild');
const {parse,compileScript}=require('@vue/compiler-sfc');

// Compile the actual script setup so these tests exercise the same openTasks
// continuation that the button uses, including useCapture's async task read.
global.document=Object.assign(new EventTarget(),{hidden:false,documentElement:{},createElement:()=>({})});
let hash='#capture';
global.location={host:'fixture'};
Object.defineProperty(location,'hash',{get:()=>hash,set:value=>{hash=value.startsWith('#')?value:'#'+value;}});
global.window={addEventListener(){},removeEventListener(){},scrollTo(){}};
global.localStorage={getItem:()=>null};
global.sessionStorage={getItem:()=>null};
global.cancelAnimationFrame=()=>{};
global.requestAnimationFrame=callback=>setImmediate(()=>callback(performance.now()));
global.history={state:null};
const dir=fs.mkdtempSync(path.join(os.tmpdir(),'mobile-dialog-'));
const outfile=path.join(dir,'component.cjs');
const ready=build({stdin:{contents:`
 import App from './src/mobile/ConsoleApp.vue';
 import {createSSRApp} from 'vue';
 import {renderToString} from 'vue/server-renderer';
 export async function view(){
  let result;
  await renderToString(createSSRApp({setup(props,ctx){
   result=App.setup(props,ctx);return()=>null;
  }}));
  return result;
 }
 `,resolveDir:path.resolve(__dirname,'..')},bundle:true,platform:'node',format:'cjs',outfile,
 plugins:[{name:'actual-vue-setup',setup(builder){builder.onLoad({filter:/\.vue$/},args=>{
  const {descriptor}=parse(fs.readFileSync(args.path,'utf8'),{filename:args.path});
  return {contents:compileScript(descriptor,{id:path.basename(args.path)}).content,loader:'js',resolveDir:path.dirname(args.path)};
 })}}]}).then(()=>{const {view}=require(outfile);fs.rmSync(dir,{recursive:true});return view;});
const response=()=>({ok:true,json:async()=>({tasks:[{task_id:'fixture_a',name:'Task A'}]})});
let currentDialog;
async function scenario(){
 currentDialog?.close();
 location.hash='#capture';document.hidden=false;
 const view=await ready;const v=await view();let shown=0;
 v.online.value=true;v.status.value={state:'idle',task_status:{active:true,task:{task_id:'fixture_a'}}};
 v.dialog.value=Object.assign(new EventTarget(),{ownerDocument:document,open:false,showModal(){this.open=true;shown++},close(){this.open=false;this.dispatchEvent(new Event('close'))}});
 currentDialog=v.dialog.value;
 return {v,shown:()=>shown};
}
function deferred(){let release;const promise=new Promise(resolve=>release=resolve);return{promise,release};}

test('new task and cached choices open without waiting for the task list',async()=>{
 for(const create of [true,false]){
  const {v,shown}=await scenario(),read=deferred();global.fetch=()=>read.promise;
  if(!create)v.tasks.value=[{task_id:'fixture_a',name:'Task A'}];
  const opening=v.openTasks(create);
  try{
   await new Promise(resolve=>setImmediate(resolve));
   assert.equal(shown(),1);assert.equal(v.creating.value,create);assert.equal(v.loadingTasks.value,true);
  }finally{read.release(response());await opening;}
 }
});

test('a task read returning after navigation cannot open the old modal',async()=>{
 const {v,shown}=await scenario(),read=deferred();
 global.fetch=()=>read.promise;
 const open=v.openTasks();
 location.hash='#settings';v.hashChanged();
 read.release(response());await open;
 assert.equal(v.route.value,'settings');assert.equal(shown(),0);
});
test('leaving and returning to capture still cancels the old open request',async()=>{
 const {v,shown}=await scenario(),read=deferred();global.fetch=()=>read.promise;
 const open=v.openTasks();
 location.hash='#settings';v.hashChanged();location.hash='#capture';v.hashChanged();
 read.release(response());await open;
 assert.equal(shown(),0);
});
test('backgrounding the page cancels an outstanding task modal open',async()=>{
 const {v,shown}=await scenario(),read=deferred();global.fetch=()=>read.promise;
 const open=v.openTasks();document.hidden=true;v.visibility();
 read.release(response());await open;assert.equal(shown(),0);document.hidden=false;
});
test('only the newest concurrent open may display the task modal',async()=>{
 const {v,shown}=await scenario(),first=deferred(),second=deferred();let calls=0;
 global.fetch=()=>++calls===1?first.promise:second.promise;
 const a=v.openTasks(),b=v.openTasks();
 second.release(response());await b;assert.equal(shown(),1);
 first.release(response());await a;assert.equal(shown(),1);
 assert.equal(v.openedTaskId.value,'fixture_a');
});
test('a recording started elsewhere while tasks load prevents the modal opening',async()=>{
 const {v,shown}=await scenario(),read=deferred();global.fetch=()=>read.promise;
 const open=v.openTasks();v.status.value={...v.status.value,state:'recording'};
 read.release(response());await open;assert.equal(shown(),0);
});
test('normal task selection still opens with the displayed task identity',async()=>{
 const {v,shown}=await scenario();global.fetch=async()=>response();
 await v.openTasks();assert.equal(shown(),1);assert.equal(v.selectedTask.value,'fixture_a');
});

function navigationFixture(v){
 let backs=0;const storage=new Map();global.sessionStorage={getItem:key=>storage.get(key)||null,setItem:(key,value)=>storage.set(key,value)};
 global.history={state:null,replaceState(state){this.state=state;},pushState(state,_,url){this.state=state;location.hash=url;},back(){backs++;}};
 window.scrollX=0;window.scrollY=0;window.scrollTo=(x,y)=>{window.scrollX=x;window.scrollY=y;};
 window.scrollBy=(x,y)=>{window.scrollX+=x;window.scrollY+=y;};
 let focused='';
 const link={isConnected:true,dataset:{historyRoute:'history/fixture_a/80'},getBoundingClientRect:()=>({top:200}),focus(){focused='take80';}};
 const heading={focus(){focused='heading';}};
 v.shell.value={querySelector:()=>heading,querySelectorAll:()=>[link]};
 return{backs:()=>backs,focused:()=>focused,link};
}
async function go(v,value){await v.navigate(value);if(v.route.value!==value)await v.hashChanged();}
test('page Back uses the existing parent history entry',async()=>{
 const{v}=await scenario();global.fetch=async()=>response();const nav=navigationFixture(v);
 await go(v,'history/fixture_a');await go(v,'history/fixture_a/80');v.back();
 assert.equal(nav.backs(),1,'Page Back pushed another list entry instead of traversing history');
});
test('page Back from a direct deep link stays in the app',async()=>{
 const{v}=await scenario();global.fetch=async()=>response();const nav=navigationFixture(v);
 location.hash='#history/fixture_a/80';await v.hashChanged();v.back();
 assert.equal(nav.backs(),0);assert.equal(location.hash,'#history/fixture_a');
});
test('returning to a loaded history list restores its Take control and position',async()=>{
 const{v}=await scenario();global.fetch=async()=>response();const nav=navigationFixture(v);
 await go(v,'history/fixture_a');window.scrollY=12000;
 await go(v,'history/fixture_a/80');location.hash='#history/fixture_a';await v.hashChanged();
 if(v.restoreView)await v.restoreView(true);
 assert.equal(window.scrollY,12000);assert.equal(nav.focused(),'take80');
});
test('leaving before a restored list loads does not replace its saved position with zero',async()=>{
 const{v}=await scenario();global.fetch=async()=>response();const nav=navigationFixture(v);
 await go(v,'history/fixture_a');window.scrollY=12000;await go(v,'history/fixture_a/80');
 location.hash='#history/fixture_a';await v.hashChanged();await go(v,'settings');
 await go(v,'history/fixture_a');await v.restoreView(true);
 assert.equal(window.scrollY,12000);assert.equal(nav.focused(),'take80');
});

test('page hide saves this history entry for reload without losing its parent',async()=>{
 const{v}=await scenario();global.fetch=async()=>response();navigationFixture(v);
 await go(v,'history/fixture_a');window.scrollY=12000;
 v.savePagePosition();assert.equal(history.state.insightCapture.from,'capture');
 assert.equal(v.pagePosition().y,12000);assert.equal(v.pagePosition().route,'history/fixture_a');
 location.hash='#settings';await v.hashChanged();assert.equal(v.pagePosition(),null);
});
for(const attributes of [{ctrlKey:true},{metaKey:true},{shiftKey:true},{altKey:true},{button:1},{defaultPrevented:true}]){
 test(`native link activation is preserved for ${JSON.stringify(attributes)}`,async()=>{
  const{v}=await scenario();global.fetch=async()=>response();navigationFixture(v);let prevented=false;
  await v.navigate('history',{button:0,preventDefault(){prevented=true;},...attributes});
  assert.equal(v.route.value,'capture');assert.equal(prevented,false);
 });
}
test('ordinary link click uses the current app route exactly once',async()=>{
 const{v}=await scenario();global.fetch=async()=>response();navigationFixture(v);let prevented=0;
 await v.navigate('history',{button:0,preventDefault(){prevented++;}});
 assert.equal(v.route.value,'history');assert.equal(prevented,1);assert.equal(history.state.insightCapture.from,'capture');
});


function paintClock(){
 const previous=global.requestAnimationFrame,queue=[];
 global.requestAnimationFrame=callback=>queue.push(callback);
 return {async paint(){const batch=queue.splice(0);for(const callback of batch)callback(performance.now());await Promise.resolve();},restore(){global.requestAnimationFrame=previous;}};
}
async function deferredHistoryLayout(){
 const{v}=await scenario();global.fetch=async()=>response();const nav=navigationFixture(v);let expanded=0;
 nav.link.getBoundingClientRect=()=>({top:12200+expanded-window.scrollY});
 await go(v,'history/fixture_a');window.scrollY=12000;
 await go(v,'history/fixture_a/80');location.hash='#history/fixture_a';await v.hashChanged();
 return {v,expand(){expanded=116;},top:()=>nav.link.getBoundingClientRect().top};
}
test('history anchor survives deferred row heights resolving after the first layout',async()=>{
 const layout=await deferredHistoryLayout(),clock=paintClock();
 try{
  const restoring=layout.v.restoreView(true);await new Promise(setImmediate);
  layout.expand();await clock.paint();await clock.paint();await restoring;
  assert.equal(layout.top(),200,'Late content-visibility row layout moved the restored Take');
 }finally{clock.restore();}
});
test('a later route cannot be scrolled by an earlier history paint continuation',async()=>{
 const layout=await deferredHistoryLayout(),clock=paintClock();
 try{
  const restoring=layout.v.restoreView(true);await new Promise(setImmediate);
  await go(layout.v,'settings');layout.expand();await clock.paint();await clock.paint();await restoring;
  assert.equal(window.scrollY,0);assert.equal(layout.v.route.value,'settings');
 }finally{clock.restore();}
});
test('user scrolling cancels a pending history anchor adjustment',async()=>{
 const layout=await deferredHistoryLayout(),clock=paintClock();
 try{
  const restoring=layout.v.restoreView(true);await new Promise(setImmediate);
  document.dispatchEvent(new Event('pointerdown'));window.scrollY=11500;
  layout.expand();await clock.paint();await clock.paint();await restoring;
  assert.equal(window.scrollY,11500,'Delayed restoration overrode the user scroll');
 }finally{clock.restore();}
});

test('return from a different section preserves a visible record anchor without stealing heading focus',async()=>{
 const{v}=await scenario();global.fetch=async()=>response();const nav=navigationFixture(v);let expanded=0;
 nav.link.getBoundingClientRect=()=>({top:12200+expanded-window.scrollY});
 const previous=document.elementFromPoint;
 document.elementFromPoint=()=>({closest:()=>nav.link});
 const clock=paintClock();
 try{
  await go(v,'history/fixture_a');window.scrollY=12000;
  await go(v,'settings');await go(v,'history/fixture_a');
  const restoring=v.restoreView(true);await new Promise(setImmediate);
  expanded=116;await clock.paint();await clock.paint();await restoring;
  assert.equal(nav.link.getBoundingClientRect().top,200,'Section return lost the visible record anchor');
  assert.equal(nav.focused(),'heading','A section return should still focus its heading');
 }finally{document.elementFromPoint=previous;clock.restore();}
});

test('optional recording storage fallback is silent without hiding blocking or live faults',async()=>{
 const {v}=await scenario();
 const fallback={code:'storage_fallback',message:'fallback'};
 const warning={code:'inference_pending',message:'pending'};
 const low={code:'storage_low',severity:'critical',message:'low'};
 v.status.value.preflight={ok:true,warnings:[fallback]};
 assert.equal(v.captureNeedsAttention.value,false);
 assert.deepEqual(v.readinessIssues.value,[]);
 v.status.value.preflight.warnings.push(warning);
 assert.deepEqual(v.readinessWarnings.value,[warning]);
 assert.equal(v.readinessSummary.value,warning.message);
 v.status.value.preflight={ok:false,failures:[fallback],warnings:[]};
 assert.deepEqual(v.readinessIssues.value,[fallback]);
 assert.equal(v.readinessSummary.value,fallback.message);
 for(const state of ['recording','saving']){
  v.status.value.state=state;
  v.status.value.live_alerts=[{...fallback,severity:'warning'}];
  assert.deepEqual(v.liveAlerts.value,[]);
  v.status.value.live_alerts.push(low,warning);
  assert.deepEqual(v.liveAlerts.value,[low,warning]);
  assert.equal(v.criticalAlert.value,true);
 }
});
