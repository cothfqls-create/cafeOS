// Run from the project root with Node.js and Playwright. No control server or ROS is used.
const {chromium}=require('playwright'),fs=require('fs'),assert=require('node:assert/strict');
(async()=>{
 const browser=await chromium.launch({executablePath:process.env.CHROME_BIN||'/usr/bin/google-chrome',args:['--disable-background-networking']});
 try{
 const page=await browser.newPage({viewport:{width:1100,height:820}});page.setDefaultTimeout(5500);
 const errors=[];page.on('pageerror',e=>console.log(e.message)||errors.push(e.message));
 const posts=[];
 let finishGoal,delayGoal=false;
 const status={connected:true,ros_joint_fresh:true,control_mode:'normal',config:{mode:'real',home_joint_degrees:[0,0,90,0,90,0],gripper:{}},planning:'대기',joints:Object.fromEntries([1,2,3,4,5,6].map(i=>['joint_'+i,0])),gripper_state:{device_id:1,present_position:320},motion_enabled:false,motion_blockers:[],cameras:{},state:1,moveit:true};
await page.exposeFunction('mockApi',async(path,body)=>{
 if(path==='/api/home'&&body?.execute&&delayGoal){
  status.finite_motion_active=true;
  await new Promise(resolve=>{finishGoal=resolve});
  status.finite_motion_active=false;
 }
 if(body)posts.push({path,body});
 if(path==='/api/arm')status.motion_enabled=true;
 if(path==='/api/cancel')status.motion_enabled=false;

 return path==='/api/cancel'?{ok:true,finite_motion_active:status.finite_motion_active}:path==='/api/status'?status:path==='/api/devices'?[]:{ok:true,message:'mock success',targets_deg:[0,0,90,0,90,0]};
 });
 await page.setContent(fs.readFileSync('src/static/index.html','utf8').replace(/<script src=.*?<\/script>/,'').replace(/<link rel="stylesheet".*?>/,''));
 await page.addStyleTag({path:'src/static/style.css'});
 await page.evaluate(()=>{window.fetch=async(path,init)=>({json:()=>window.mockApi(path,init?.body?JSON.parse(init.body):null)});Object.defineProperty(window,'sessionStorage',{value:{getItem:()=>null,setItem:()=>{}}})});
 await page.addScriptTag({path:'src/static/app.js'});
 await page.waitForTimeout(150);
 await page.waitForFunction(()=>document.querySelector('#cards').childElementCount===5);
 const click=async s=>page.locator(s).click(),choose=async a=>click('[data-action='+a+']');
 const run=()=>click('#actionRun');
 const review=async()=>{await run();await page.waitForFunction(()=>document.querySelector('#actionRun').textContent.includes('실행 확인'))};
 assert.deepEqual(await page.locator('#controlMode option').allTextContents(),['일반 수동 조종','MoveIt 자동 제어']);
 await page.selectOption('#controlMode','moveit');
 assert(await page.isHidden('#armMotion'));
 assert(await page.isHidden('#disarmMotion'));
 assert(await page.isVisible('#moveitHint'));
 assert(await page.isVisible('#jointScope'));
 assert.equal(posts.length,0);
 await page.selectOption('#jointScope','2');await page.fill('#jointTarget1','10');await review();
 assert.deepEqual(posts.at(-1).body.joint_targets,{'2':10});assert.equal(posts.at(-1).body.execute,false);
 await run();await click('#actionBack');assert.equal(posts.length,1);
 await page.fill('#jointTarget1','15');await review();await page.evaluate(()=>window.dispatchEvent(new Event('blur')));
 assert((await page.locator('#actionRun').innerText()).includes('실행 확인'));
 assert.equal(posts.length,2);
 await run();
 await page.evaluate(()=>window.dispatchEvent(new Event('blur')));
 assert(!await page.isVisible('#actionDialog'));
 assert(!posts.some(x=>x.path==='/api/arm'));
 assert.equal(await page.inputValue('#jointTarget1'),'15');
 await choose('home');await review();await run();status.joints.joint_1=0.2;await page.evaluate(()=>document.querySelector('#actionConfirm').click());await page.waitForTimeout(150);
 assert(!posts.some(x=>x.path==='/api/arm'));
 await page.waitForTimeout(600);
 await choose('close');
 await page.fill('#gripperGap','107');
 await run();
 assert(!posts.some(x=>x.path==='/api/arm'));
 await page.fill('#gripperGap','84');await review();await run();await click('#actionConfirm');await page.waitForTimeout(200);

 assert.equal(posts.filter(x=>x.path==='/api/gripper/move'&&x.body.gap_mm===84).length,1);
 assert.equal(posts.at(-1).path,'/api/cancel');
 await choose('open');await page.check('#planOnly');assert(await page.isDisabled('#actionRun'));
 await choose('joint');await page.selectOption('#jointScope','all');await run();await page.waitForTimeout(150);
 assert.equal(posts.at(-1).body.angles_deg.length,6);assert.equal(posts.at(-1).body.execute,false);
 await page.uncheck('#planOnly');await choose('home');await review();await run();await click('#actionConfirm');await page.waitForTimeout(150);
 assert.equal(posts.filter(x=>x.path==='/api/home'&&x.body.execute).length,1);
 await choose('open');await review();await run();
 await page.evaluate(()=>window.dispatchEvent(new Event('blur')));
 assert(!await page.isVisible('#actionDialog'));
 assert.equal(posts.filter(x=>x.path==='/api/arm').length,2);
 await page.selectOption('#controlMode','moveit');
 await choose('home');await review();await run();
 delayGoal=true;
 await click('#actionConfirm');
 await page.waitForFunction(()=>document.querySelector('#motionStatus').textContent.includes('접수한 목표 이동 중'));
 const cutoff=posts.length;
 await page.evaluate(()=>window.dispatchEvent(new Event('blur')));
 await page.waitForFunction(()=>document.querySelector('#motionFeedback').textContent.includes('접수한 목표 이동 계속'));
 assert(await page.isDisabled('#actionRun'));
 assert(posts.slice(cutoff).every(x=>x.path==='/api/cancel'&&x.body.reason==='focus_lost'));
 finishGoal();
 await page.waitForFunction(()=>!document.querySelector('#actionRun').disabled);
 assert.equal(posts.filter(x=>x.path==='/api/home'&&x.body.execute).length,2);
 assert.equal(posts.at(-1).body.reason,'focus_lost');
 await page.selectOption('#controlMode','normal');
 assert(await page.isVisible('#armMotion'));
 assert(!posts.some(x=>x.path==='/api/control-mode'));
 await page.selectOption('#jogInputMode','joint');assert(await page.isVisible('#jointJogKeys'));
 for(const width of [1100,390,320]){
 await page.setViewportSize({width,height:850});
 for(const a of ['manual','joint','home','open','close']){
 await choose(a);assert.equal(await page.evaluate(()=>document.documentElement.scrollWidth-innerWidth),0,a+' width '+width);
 }}
 assert.deepEqual(errors,[]);console.log('UI MOCK PASS');
 }finally{await browser.close()}
})().catch(e=>{console.error(e.stack);process.exitCode=1})
