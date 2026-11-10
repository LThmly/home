const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const test=require('node:test'),assert=require('node:assert/strict');
const context={window:{}};vm.createContext(context);
for(const file of ['js/models/yam.js','js/yam-kinematics.js','js/workcell.js','js/cloth-physics.js','js/models/crumpled-cloth.js','js/idle-tasks.js','js/idle.js'])vm.runInContext(fs.readFileSync(path.join(__dirname,'..',file),'utf8'),context);
const scene=context.window.RESEARCH_WORKCELL,idle=context.window.RESEARCH_IDLE,ik=context.window.createYamKinematics(context.window.YAM_MODEL);
const distance=(a,b)=>Math.hypot(...a.map((v,i)=>v-b[i]));
function initialAngles(state){return [-1,1].map((side,i)=>ik.solve(side,[0,1.8,1.6,-.3,0,0],state.positions[i],state.bases?.[i]||scene.graspBasis(side,state.positions[i]),160));}
test('alternating idle routines keep both arms reachable and continuous',()=>{
  let worst=0,maxSpeed=0;
  for(const routine of ['ball','boxes']){
    const sequence=idle.createSequence({routine});let before=sequence.snapshot(),q=initialAngles(before);const seen=new Set();
    for(let n=0;n<90*60;n++){
      const state=sequence.step(1/60);seen.add(sequence.phase);assert(['ball','boxes','cloth'].includes(state.idleProps.active));
      for(let i=0;i<2;i++){
        const side=i?1:-1,next=ik.solve(side,q[i],state.positions[i],state.bases?.[i]||scene.graspBasis(side,state.positions[i]));
        const error=distance(ik.forward(side,next).position,state.positions[i]);worst=Math.max(worst,error);
        assert(error<.003,`${routine}/${sequence.phase} at ${n/60}s, arm ${i}: ${error*1000} mm`);
        next.forEach((angle,j)=>{maxSpeed=Math.max(maxSpeed,Math.abs(angle-q[i][j])*60);assert(angle>=ik.limits[j][0]&&angle<=ik.limits[j][1]);});q[i]=next;
        assert(distance(before.positions[i],state.positions[i])<.04,`gripper jumps during ${sequence.phase} at ${n/60}s, ${distance(before.positions[i],state.positions[i])}m`);
      }
      if(state.idleProps.active==='ball'&&state.phase!=='idle-roll')assert(state.idleProps.ball[1]>=idle.ballRadius-1e-8,'ball passes through table');
      if(state.idleProps.active==='boxes'&&state.phase!=='idle-push')state.idleProps.boxes.forEach(p=>assert(p[1]>=idle.boxSize/2-1e-8));
      if(state.idleProps.active===before.idleProps.active){const d=distance(state.idleProps.ball,before.idleProps.ball);assert(d<(state.phase==='idle-reset'?.08:.04)||state.phase==='idle-roll','ball teleports');}before=state;
    }
    assert(seen.has('stack')&&seen.has('roll')&&seen.has('rain'),'routines do not alternate');
  }
  console.log({worstIdleErrorMm:worst*1000,peakJointSpeed:maxSpeed});assert(maxSpeed<8,'idle joint rotation is too abrupt');
});
test('ball is airborne on a ballistic arc with matched release and catch velocities',()=>{
  const h=.0001;
  for(const side of [0,1]){
    const at=t=>idle.tossPose(t,side).idleProps.ball;
    for(const t of [idle.timing.release,idle.timing.catch,idle.timing.cushion]){
      const a=at(t-h),b=at(t),c=at(t+h);
      assert(distance(b.map((v,i)=>(v-a[i])/h),c.map((v,i)=>(v-b[i])/h))<.002,'velocity jumps');
    }
    const flight=idle.timing.catch-idle.timing.release;
    const a=at(idle.timing.release+flight*.3),b=at(idle.timing.release+flight*.5),c=at(idle.timing.release+flight*.7);
    assert(Math.abs(a[0]-2*b[0]+c[0])<1e-8);assert(a[1]-2*b[1]+c[1]<0);
    assert(idle.tossPose(idle.timing.release+flight*.5,side).airborne);
  }
});
test('the box routine builds three levels and returns every box to its starting position',()=>{
  const stack=idle.stackPose(idle.timing.transfer*2+.5);
  const heights=stack.idleProps.boxes.map(p=>p[1]).sort((a,b)=>a-b);
  heights.forEach((h,i)=>assert(Math.abs(h-idle.boxSize*(i+.5))<1e-8));
  const final=idle.stackPose(idle.stackDuration);assert(final.safe&&final.done);
  final.idleProps.boxes.forEach((p,i)=>assert(distance(p,idle.boxHomes[i])<1e-8));
});
test('reduced motion keeps the idle scene still',()=>{
  const animation=idle.createAnimation({reducedMotion:true}),before=JSON.stringify(animation.snapshot());
  animation.step(50);assert.equal(JSON.stringify(animation.snapshot()),before);
  animation.setReducedMotion(false);animation.step(idle.startupDelay);assert.equal(animation.mode,'idle');
  animation.step(1);animation.setReducedMotion(true);assert.equal(animation.mode,'rest');
  assert(animation.snapshot().closed.every(v=>v===0));
});

test('arms start empty and rest before either idle routine begins',()=>{
  for(const idleRoutine of ['ball','boxes']){
    const animation=idle.createAnimation({idleRoutine}),state=animation.snapshot();
    assert.equal(state.mode,'rest');assert(state.closed.every(v=>v===0));state.positions.forEach((p,i)=>assert(distance(p,scene.rest[i])<1e-8));
  }
  const animation=idle.createAnimation();animation.step(idle.startupDelay/2);assert.equal(animation.mode,'rest');animation.step(idle.startupDelay);assert.equal(animation.mode,'idle');
});
test('blocks have distinct yaw angles and a calmer complete cycle',()=>{
  const state=idle.stackPose(0);assert.equal(new Set(state.idleProps.boxAngles).size,3);assert(idle.stackDuration>19&&idle.stackDuration<24);
});

 test('intentional clear-outs empty the table and drop the other task into place',()=>{
  const rolled=idle.rollPose(idle.rollDuration,0);assert(rolled.idleProps.ball[1]<-1);assert(rolled.idleProps.ball[2]>.5);
  const pushed=idle.pushPose(idle.pushDuration);pushed.idleProps.boxes.forEach(p=>assert(p[1]<-1&&p[2]>.5));
  for(const routine of ['ball','boxes']){
    const start=idle.rainPose(0,routine),end=idle.rainPose(idle.rainDuration,routine);
    assert(start.idleProps.ball[1]>1||start.idleProps.boxes.every(p=>p[1]>1));
    assert(end.safe);assert(distance(end.idleProps.ball,idle.ballHome)<1e-8);
    end.idleProps.boxes.forEach((p,i)=>assert(distance(p,idle.boxHomes[i])<1e-8));
  }
 });
 test('the rolled ball stays supported until it passes the front edge',()=>{
   for(let t=1.8;t<idle.rollDuration;t+=.01){
     const p=idle.rollPose(t,0).idleProps.ball;
     if(p[2]<.495)assert(Math.abs(p[1]-idle.ballRadius)<1e-8);
     else assert(p[1]<=idle.ballRadius);
   }
 });

test('clear-outs place objects, close empty grippers behind them and push toward the viewer',()=>{
  for(const carrier of [0,1]){
    for(const t of [1.8,2.2,3.1,3.5])assert(distance(idle.rollPose(t,carrier).idleProps.ball,idle.ballHome)<1e-8);
    const open=idle.rollPose(3.1,carrier),closed=idle.rollPose(3.5,carrier),pushing=idle.rollPose(4,carrier);
    assert.equal(open.closed[carrier],0);assert.equal(closed.closed[carrier],1);assert.equal(closed.gripGaps[carrier],.001);
    assert(closed.positions[carrier][2]<closed.idleProps.ball[2]);assert(pushing.idleProps.ball[2]>closed.idleProps.ball[2]);
    assert.equal(pushing.idleProps.ball[0],0);
  }
  const open=idle.pushPose(1.5),closed=idle.pushPose(1.9),pushing=idle.pushPose(2.4);
  assert.equal(open.closed[1],0);assert.equal(closed.closed[1],1);assert.equal(closed.gripGaps[1],.001);
  assert(closed.positions[1][2]<Math.min(...closed.idleProps.boxes.map(p=>p[2])));
  pushing.idleProps.boxes.forEach((p,i)=>assert(p[2]>closed.idleProps.boxes[i][2]));
});

test('CAD arm surfaces clear the table and idle props outside finger contact',()=>{
  const model=context.window.YAM_MODEL;
  const meshes=model.meshes.filter(mesh=>mesh.node>=2).map(mesh=>({node:mesh.node,points:Array.from({length:Math.ceil(mesh.v.length/18)},(_,n)=>mesh.v.slice(n*18,n*18+3)).filter(p=>p.length===3)}));
  const sequence=idle.createSequence({routine:'ball'});let q=initialAngles(sequence.snapshot());
  for(let t=0;t<90;t+=.1){
    const state=sequence.step(.1);
    for(let i=0;i<2;i++){
      const side=i?1:-1;q[i]=ik.solve(side,q[i],state.positions[i],scene.graspBasis(side,state.positions[i]),40);
      const gap=.037*(1-state.closed[i])+(state.gripGaps?.[i]??.026)*state.closed[i],arm=ik.forward(side,q[i],gap);
      for(const mesh of meshes)for(const local of mesh.points){
        const p=ik.point(arm.matrices[mesh.node],local);
        assert(!(p[1]<-.002&&Math.abs(p[0])<.75&&p[2]>-.465&&p[2]<.495),`arm ${i} passes through the tabletop during ${sequence.phase}`);
        if(mesh.node>=7)continue; // Finger contact with the manipulated prop is intentional.
        if(state.idleProps.active==='ball')assert(distance(p,state.idleProps.ball)>=idle.ballRadius-.001,`palm intersects ball during ${sequence.phase}`);
        else if(state.idleProps.active==='boxes')state.idleProps.boxes.forEach((box,j)=>{
          const dx=p[0]-box[0],dy=p[1]-box[1],dz=p[2]-box[2],yaw=state.idleProps.boxAngles[j],tilt=state.idleProps.boxTilts?.[j]||0;
          const x=dx*Math.cos(yaw)-dz*Math.sin(yaw),z0=dx*Math.sin(yaw)+dz*Math.cos(yaw),y=dy*Math.cos(tilt)+z0*Math.sin(tilt),z=-dy*Math.sin(tilt)+z0*Math.cos(tilt);
          assert(!(Math.abs(x)<.0265&&Math.abs(y)<.0265&&Math.abs(z)<.0265),`palm intersects block during ${sequence.phase}`);
        });
      }
    }
  }
});

test('cloth follows grasped corners, folds without stretching, and is tossed off the table',()=>{
  const tasks=context.window.RESEARCH_TASKS;
  for(const t of [1.8,2.3,3.5,4.7,5.5,6.5,10.8,12,13.5,20.2,21.5,22.1]){
    const f=tasks.clothPose(t),cloth=f.idleProps.cloth;
    for(let i=0;i<2;i++){
      const corner=tasks.clothSurface(i,1,cloth),grip=f.positions[i];
      assert(distance(grip,corner.map((v,j)=>v+(j===1?.019:0)))<1e-8,'grasp loses fabric corner');
      assert.equal(f.closed[i],1);
    }
    assert(Math.abs(distance(tasks.clothSurface(0,1,cloth),tasks.clothSurface(1,1,cloth))-.26)<1e-8,'cloth stretches across held edge');
    for(let u=0;u<=1;u+=.1)for(let v=0;v<=1;v+=.1)assert(tasks.clothSurface(u,v,cloth)[1]>=.003,'fabric intersects table');
  }
  const end=tasks.clothPose(tasks.clothDuration);assert(end.done&&end.safe);assert.equal(end.idleProps.cloth.fold,1);assert(end.idleProps.cloth.center[2]>.495&&end.idleProps.cloth.center[1]<0);end.positions.forEach((p,i)=>assert(distance(p,scene.rest[i])<1e-8));
});

test('cloth is exposed only during its own routine',()=>{
  for(const routine of ['ball','boxes']){
    const state=idle.createSequence({routine}).snapshot();
    assert.notEqual(state.idleProps.active,'cloth');assert.equal(state.idleProps.cloth,undefined);
  }
  const cloth=idle.createSequence({routine:'cloth'}).snapshot();assert.equal(cloth.idleProps.active,'cloth');assert(cloth.idleProps.cloth);
});

test('incoming cloth is a crumpled bundle centered above the middle of the table',()=>{
  const cloth=context.window.RESEARCH_TASKS.incomingCloth(),coords=[0,1,2].map(j=>Array.from(cloth.points).filter((_,i)=>i%3===j));
  const mean=coords.map(values=>values.reduce((sum,v)=>sum+v,0)/values.length),extent=coords.map(values=>Math.max(...values)-Math.min(...values));
  assert(Math.abs(mean[0])<1e-5);assert(Math.abs(mean[2]-.015)<1e-5);assert(Math.abs(mean[1]-1.15)<1e-5);
  assert(extent[0]<.16&&extent[2]<.14,'incoming fabric is not gathered into a compact bundle');
  assert(extent[1]>.06,'incoming fabric is flat rather than crumpled');
});
