const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm'),test=require('node:test'),assert=require('node:assert/strict');
const c={window:{},Math};vm.createContext(c);for(const file of ['js/models/yam.js','js/yam-kinematics.js','js/workcell.js','js/cloth-physics.js','js/models/crumpled-cloth.js','js/idle-tasks.js','js/idle.js','js/interaction.js'])vm.runInContext(fs.readFileSync(path.join(__dirname,'..',file),'utf8'),c);
const {RESEARCH_WORKCELL:s,RESEARCH_IDLE:idle,RESEARCH_INTERACTION:api}=c.window,ik=c.window.createYamKinematics(c.window.YAM_MODEL),h=idle.boxSize/2;
const distance=(a,b)=>Math.hypot(...a.map((v,i)=>v-b[i]));
const initial=()=>idle.stackPose(0);
function run(policy,seconds,check=()=>{}){for(let i=0;i<seconds*60&&!policy.done;i++)check(policy.step(1/60),i/60);}
test('moved blocks are picked up from the released location by the nearer arm',()=>{
  const policy=api.createRigidPolicy(initial()),moved=[.25,h,.07];assert(policy.grab(0));policy.move(moved);policy.release();run(policy,3);
  const job=policy.events.find(e=>e.type==='plan'&&e.id===0);assert(job);assert(distance(job.source,moved)<1e-8);assert.equal(job.arm,1);
});
test('adaptive stacking finishes with reachable, continuous arm targets',()=>{
  const policy=api.createRigidPolicy(initial());let before=policy.snapshot(),angles=[-1,1].map((side,i)=>ik.solve(side,[0,1.8,1.6,-.3,0,0],before.positions[i],s.graspBasis(side,before.positions[i]),160)),worst=0,speed=0,where=null;
  run(policy,100,(state,t)=>{
    for(let i=0;i<2;i++){assert(distance(state.positions[i],before.positions[i])<.04,`arm jumps at ${t}`);const side=i?1:-1,next=ik.solve(side,angles[i],state.positions[i],s.graspBasis(side,state.positions[i]));const error=distance(ik.forward(side,next).position,state.positions[i]);if(error>worst){worst=error;where={t,i,p:state.positions[i],phase:state.phase,status:state.status,events:policy.events.slice(-2)};}speed=Math.max(speed,...next.map((v,j)=>Math.abs(v-angles[i][j])*60));angles[i]=next;}
    before=state;
  });
  assert(policy.done,'adaptive policy never finishes');assert(worst<.003,`unreachable pose: ${worst}m`);assert(speed<8,`joint speed ${speed}`);
});
test('taking a held block yields smoothly and replans without teleporting it',()=>{
  const policy=api.createRigidPolicy(initial());let state;
  for(let i=0;i<1200;i++){state=policy.step(1/60);if(policy.bodies.some(b=>b.heldBy!==null)&&state.idleProps.boxes[0][1]>.10)break;}
  const id=policy.bodies.findIndex(b=>b.heldBy!==null);assert(id>=0);const before=policy.snapshot(),p=before.idleProps.boxes[id].slice();assert(policy.grab(id));assert(distance(policy.snapshot().idleProps.boxes[id],p)<1e-8);
  const next=policy.step(1/60);next.positions.forEach((hand,i)=>assert(distance(hand,before.positions[i])<.02));assert(policy.bodies[id].heldBy===null);
  policy.move([-.23,h,.08]);policy.release();run(policy,20);assert(policy.events.some(e=>e.type==='plan'&&e.id===id&&distance(e.source,[-.23,h,.08])<.003));
});
test('moving the support block makes the other blocks fall and triggers recovery',()=>{
  const policy=api.createRigidPolicy(initial());let tower=false;
  for(let i=0;i<2400;i++){policy.step(1/60);if(Math.abs(policy.bodies[2].position[1]-(h+idle.boxSize*2))<.002&&policy.bodies.every(b=>b.heldBy===null)){tower=true;break;}}
  assert(tower);policy.grab(1);policy.move([-.24,h,.07]);run(policy,.5);assert(policy.bodies[0].position[1]<h+idle.boxSize-.005);policy.release();run(policy,40);assert(policy.events.some(e=>e.type==='plan'&&e.id===1&&distance(e.source,[-.24,h,.07])<.003));
});
test('work area limits and reduced motion remain usable during direct manipulation',()=>{
  const policy=api.createRigidPolicy(initial(),{reducedMotion:true});policy.grab(0);policy.move([2,h,2]);policy.release();const before=policy.snapshot();run(policy,2);assert(distance(policy.snapshot().idleProps.boxes[0],[.3,h,.34])<1e-8);assert(distance(before.positions[0],policy.snapshot().positions[0])<1e-8);
});
test('ball interaction uses its new location then returns control to tossing',()=>{
  const autonomous=idle.createAnimation({idleRoutine:'ball'}),controller=api.createController({autonomous});assert(controller.grab('ball',0));controller.move([.20,.027,.09]);controller.release();for(let i=0;i<25*60;i++)controller.step(1/60);assert(!controller.policy);assert.equal(controller.snapshot().idleProps.active,'ball');
});

test('repeated user moves and interrupted grasps remain reachable and smooth',()=>{
 const policy=api.createRigidPolicy(initial());let before=policy.snapshot(),q=[-1,1].map((side,i)=>ik.solve(side,[0,1.8,1.6,-.3,0,0],before.positions[i],s.graspBasis(side,before.positions[i]),160));
 for(let n=0;n<45*60;n++){
  if(n%180===40){const id=Math.floor(n/180)%3;policy.grab(id);policy.move([(id-1)*.24,h,(id%2?.07:.30)]);}
  if(n%180===70)policy.release();
  const f=policy.step(1/60);for(let i=0;i<2;i++){assert(distance(f.positions[i],before.positions[i])<.04);const side=i?1:-1;q[i]=ik.solve(side,q[i],f.positions[i],s.graspBasis(side,f.positions[i]));assert(distance(ik.forward(side,q[i]).position,f.positions[i])<.003,`unreachable after user edit at ${n/60}s`);}before=f;
 }
});

test('loose cloth responds to a user pin while arms wait, then resumes without jumps',()=>{
 const autonomous=idle.createAnimation({idleRoutine:'cloth'}),controller=api.createController({autonomous});
 for(let n=0;n<3*60;n++)controller.step(1/60);
 const before=controller.snapshot(),cloth=before.idleProps.cloth;assert(cloth?.points);
 let index=0;for(let k=3;k<cloth.points.length;k+=3)if(cloth.points[k+1]>cloth.points[index*3+1])index=k/3;
 assert(controller.grab('cloth',index));const k=index*3,target=[cloth.points[k]+.06,cloth.points[k+1],cloth.points[k+2]+.02];controller.move(target);
 for(let n=0;n<15;n++){const f=controller.step(1/60);f.positions.forEach((p,i)=>assert(distance(p,before.positions[i])<1e-8));}
 assert(distance(Array.from(controller.snapshot().idleProps.cloth.points.slice(k,k+3)),target)<1e-6);
 controller.release();let prior=controller.snapshot();for(let n=0;n<90;n++){const f=controller.step(1/60);f.positions.forEach((p,i)=>assert(distance(p,prior.positions[i])<.04));prior=f;}assert(!controller.dragging);
});

test('a drag that bumps the base recovers support before retrieving the moved block',()=>{
 const policy=api.createRigidPolicy(initial()),from=idle.boxHomes[0],target=[.25,h,.08];policy.grab(0);
 for(let i=1;i<=8;i++)policy.move(from.map((v,j)=>v+(target[j]-v)*i/8));policy.release();run(policy,35);
 assert(policy.events.some(e=>e.type==='plan'&&e.id===0&&distance(e.source,target)<.003));
});

test('adaptive pick/place keeps solid arm bodies out of blocks and the tabletop',()=>{
 const policy=api.createRigidPolicy(initial()),model=c.window.YAM_MODEL,meshes=model.meshes.filter(m=>m.node>=2&&m.node<=6);let q=[-1,1].map((side,i)=>ik.solve(side,[0,1.8,1.6,-.3,0,0],s.rest[i],s.graspBasis(side,s.rest[i]),160));
 for(let t=0;t<100&&!policy.done;t+=1/30){const state=policy.step(1/30);for(let arm=0;arm<2;arm++){
  const side=arm?1:-1;q[arm]=ik.solve(side,q[arm],state.positions[arm],s.graspBasis(side,state.positions[arm]));const fk=ik.forward(side,q[arm]);
  for(const mesh of meshes)for(let k=0;k<mesh.v.length;k+=24){const p=ik.point(fk.matrices[mesh.node],mesh.v.slice(k,k+3));if(p.length!==3)continue;assert(p[1]>=-.002,`arm enters table at ${t}`);
   policy.bodies.forEach(body=>{const dx=p[0]-body.position[0],dy=p[1]-body.position[1],dz=p[2]-body.position[2],co=Math.cos(body.yaw),si=Math.sin(body.yaw);assert(!(Math.abs(dx*co-dz*si)<h-.001&&Math.abs(dy)<h-.001&&Math.abs(dx*si+dz*co)<h-.001),`arm body intersects block at ${t}`);});
  }
 }}
});

test('catching the ball during flight yields the moving arms without a pose jump',()=>{
 const autonomous=idle.createAnimation({idleRoutine:'ball'}),controller=api.createController({autonomous});let state=controller.snapshot(),q=[-1,1].map((side,i)=>ik.solve(side,[0,1.8,1.6,-.3,0,0],state.positions[i],s.graspBasis(side,state.positions[i]),160));
 const advance=()=>{const f=controller.step(1/60);for(let i=0;i<2;i++){const side=i?1:-1;q[i]=ik.solve(side,q[i],f.positions[i],s.graspBasis(side,f.positions[i]));assert(distance(ik.forward(side,q[i]).position,f.positions[i])<.003);}return f;};
 for(let n=0;n<600;n++){state=advance();if(state.airborne)break;}
 assert(state.airborne);assert(controller.grab('ball',0));const before=controller.snapshot();assert(distance(state.positions[0],before.positions[0])<1e-8);
 controller.move([.20,idle.ballRadius,.08]);controller.release();let prior=before;for(let n=0;n<10*60;n++){const f=advance();f.positions.forEach((p,i)=>assert(distance(p,prior.positions[i])<.04));prior=f;}
});

function assertTower(policy){
  const boxes=policy.snapshot().idleProps.boxes.slice().sort((a,b)=>a[1]-b[1]);
  assert.equal(boxes.length,4);
  boxes.forEach((p,i)=>assert(distance(p,[0,h*(1+2*i),.22])<.004,JSON.stringify(boxes)));
}
test('four blocks start stacked and stay untouched until moved',()=>{
  const policy=api.createTower();
  assertTower(policy);
  run(policy,30);
  assertTower(policy);
  assert.equal(policy.events.length,0);
});
test('removing any level only prompts a pickup of the displaced block',()=>{
  for(let id=0;id<4;id++){
    const policy=api.createTower();
    assert(policy.grab(id));
    policy.move([id%2?.2:-.2,(2*id+1)*h,.15]);
    run(policy,.4);
    policy.release();
    run(policy,30);
    assertTower(policy);
    assert.deepEqual(Array.from(policy.events.filter(e=>e.type==='plan'),e=>e.id),[id]);
  }
});
test('repeated drags rebuild the tower with no sweep or unstacking',()=>{
  const policy=api.createTower();
  for(let i=0;i<5;i++){
    const id=i%4;
    assert(policy.grab(id));
    policy.move([i%2?.2:-.2,policy.bodies[id].position[1],i<2?.3:.05]);
    policy.release();
    run(policy,.7);
  }
  run(policy,40);
  assertTower(policy);
  assert(!policy.events.some(e=>e.type==='clear'));
});

test('a nudge at the base settles without lifting the blocks above it',()=>{
  const policy=api.createTower();
  assert.equal(policy.moving,false);
  policy.grab(0);
  policy.move([.025,h,.22]);
  policy.release();
  run(policy,5);
  assertTower(policy);
  assert.equal(policy.moving,false);
  assert(!policy.events.some(e=>e.type==='plan'));
});

function scatter(policy){
  for(const [id,x] of [[3,-.2],[2,.2]]){
    assert(policy.grab(id));
    policy.move([x,h,.13]);
    policy.release();
  }
}
test('both arms lift in parallel and take turns at the tower',()=>{
  const policy=api.createTower();
  scatter(policy);
  let liftedTogether=false;
  run(policy,20,state=>{
    if(policy.bodies.filter(b=>b.heldBy!==null&&b.position[1]>.13).length===2)liftedTogether=true;
    assert(distance(...state.positions)>.105);
  });
  assert(liftedTogether);
  assertTower(policy);
  assert.equal(policy.events.filter(e=>e.type==='placed').length,2);
  assert.equal(policy.moving,false);
});
test('dragging during a paired pickup cancels both reservations and replans',()=>{
  for(const id of [0,2,3]){
    const policy=api.createTower();
    scatter(policy);
    run(policy,2.6);
    assert.equal(policy.bodies.filter(b=>b.heldBy!==null).length,2);
    assert(policy.grab(id));
    policy.move([.24,h,.3]);
    policy.release();
    run(policy,30);
    assertTower(policy);
    assert.equal(policy.moving,false);
  }
});

test('tower transfers flow through clearance points at different frame rates',()=>{
  for(const fps of [30,60,120]){
    const policy=api.createTower();
    policy.grab(3);
    policy.move([-.22,h,.14]);
    policy.release();
    let previous=policy.snapshot().positions[0],velocity=[0,0,0],travel=false;
    for(let i=0;i<8*fps&&policy.moving;i++){
      const p=policy.step(1/fps).positions[0];
      const next=p.map((x,j)=>(x-previous[j])*fps);
      assert(distance(next,velocity)*fps<3,'abrupt acceleration at '+fps+' fps');
      if(policy.bodies[3].heldBy===0&&p[1]>.26){
        travel=true;
        assert(Math.hypot(...next)>.12,'unexpected pause above the table');
      }
      previous=p;
      velocity=next;
    }
    assert(travel);
    assertTower(policy);
    assert.equal(policy.moving,false);
  }
});

test('grabbing during a fast transfer preserves velocity into braking',()=>{
  const policy=api.createTower();
  policy.grab(3);
  policy.move([-.22,h,.14]);
  policy.release();
  let previous=policy.snapshot().positions[0];
  for(let i=0;i<360;i++){
    const p=policy.step(1/60).positions[0];
    const vx=(p[0]-previous[0])*60;
    if(vx>.50&&policy.bodies[3].heldBy===0){
      policy.grab(3);
      const next=policy.step(1/60).positions[0];
      assert(Math.abs((next[0]-p[0])*60-vx)<.04);
      policy.release();
      run(policy,20);
      assertTower(policy);
      return;
    }
    previous=p;
  }
  assert.fail('no fast transfer');
});

test('adjacent loose blocks separate before a pickup is planned',()=>{
  for(const axis of [0,2]){
    const policy=api.createTower();
    for(const id of [3,2]){
      const p=[.17,h,.07];
      if(id===2)p[axis]+=idle.boxSize+.008;
      policy.grab(id);policy.move(p);policy.release();
    }
    for(let i=0;i<720&&!policy.events.some(e=>e.type==='plan');i++){
      const before=policy.bodies.map(b=>b.position.slice());
      const state=policy.step(1/60);
      for(const id of [2,3]){
        const p=policy.bodies[id].position;
        if(distance(p,before[id])<1e-8)continue;
        assert(state.positions.some((hand,arm)=>state.closed[arm]>.99&&distance(hand,[p[0],p[1]+h+.021,p[2]])<.001));
      }
    }
    assert(policy.events.some(e=>e.type==='plan'));
    assert(distance(policy.bodies[2].position,policy.bodies[3].position)>.11);
    run(policy,35);
    assertTower(policy);
  }
});

test('a tight cluster at the table edge leaves room for the grippers',()=>{
  const policy=api.createTower();
  for(let id=3;id>=0;id--){
    policy.grab(id);
    policy.move([.30-(id%2)*.075,h,.34-Math.floor(id/2)*.075]);
    policy.release();
  }
  run(policy,60);
  assertTower(policy);
});

test('opening stack locks input until both arms finish all four placements',()=>{
  const policy=api.createTower({intro:true});
  assert(policy.bodies.every(b=>b.position[1]===h));
  for(let i=0;i<1800&&policy.moving;i++){
    assert.equal(policy.grab(3),false);
    policy.step(1/60);
  }
  assertTower(policy);
  assert.equal(policy.moving,false);
  assert.equal(policy.events.filter(e=>e.type==='placed').length,4);
  assert.equal(new Set(policy.events.filter(e=>e.type==='plan').map(e=>e.arm)).size,2);
  assert(policy.grab(3));
  assertTower(api.createTower({intro:true,reducedMotion:true}));
});

test('opening arms follow the same trajectories as a normal rebuild',()=>{
  const opening=api.createTower({intro:true});
  const initial=opening.snapshot();
  const rebuild=api.createRigidPolicy(initial,{tower:true});
  rebuild.grab(3);
  rebuild.release();
  for(let frame=0;frame<1800&&opening.moving;frame++){
    const a=opening.step(1/60),b=rebuild.step(1/60);
    assert.deepEqual(a.positions,b.positions);
    assert.deepEqual(a.closed,b.closed);
  }
  assertTower(opening);
});

test('a busy arm slides an extra cube across for a parallel pickup',()=>{
  for(const side of [-1,1]){
    const policy=api.createTower();
    for(const [id,z] of [[3,.06],[2,.29]]){
      policy.grab(id);policy.move([side*.2,h,z]);policy.release();
    }
    let simultaneous=false;
    run(policy,35,()=>{
      if(policy.bodies.filter(b=>b.heldBy!==null).length===2)simultaneous=true;
    });
    const passes=policy.events.filter(e=>e.type==='handoff');
    assert.equal(passes.length,1);
    assert.equal(passes[0].arm,side>0?1:0);
    assert.equal(policy.events.find(e=>e.type==='plan'&&e.id===passes[0].id).arm,1-passes[0].arm);
    assert(simultaneous);
    assertTower(policy);
  }
});

test('four blocks on one side split evenly across the two arms',()=>{
  const policy=api.createTower();
  [[.2,.06],[.2,.29],[.08,-.07],[.28,-.07]].forEach(([x,z],i)=>{
    policy.grab(3-i);policy.move([x,h,z]);policy.release();
  });
  run(policy,35);
  assertTower(policy);
  for(const arm of [0,1]){
    assert.equal(policy.events.filter(e=>e.type==='plan'&&e.arm===arm).length,2);
  }
});

test('handoffs clear the rear of the tower before crossing and retreat before pickup',()=>{
  for(const side of [-1,1]){
    const policy=api.createTower();
    for(const [id,x,z] of [[3,.14,.28],[2,.29,.32]]){
      policy.grab(id);policy.move([side*x,h,z]);policy.release();
    }
    let crossed=false;
    const arm=side>0?1:0;
    let q=ik.solve(side,[0,1.8,1.6,-.3,0,0],s.rest[arm],s.graspBasis(side,s.rest[arm]),160);
    for(let i=0;i<600;i++){
      const state=policy.step(1/60);
      const pass=policy.events.find(e=>e.type==='handoff');
      if(!pass)continue;
      const hand=state.positions[pass.arm],block=state.idleProps.boxes[pass.id];
      if(policy.events.some(e=>e.type==='plan')){
        assert(hand[0]*side>.12);
        break;
      }
      q=ik.solve(side,q,hand,s.graspBasis(side,hand));
      const fk=ik.forward(side,q,.037*(1-state.closed[arm])+state.gripGaps[arm]*state.closed[arm]);
      assert(distance(fk.position,hand)<.004);
      for(const mesh of c.window.YAM_MODEL.meshes.filter(m=>m.node>=5)){
        for(let j=0;j<mesh.v.length;j+=15){
          const point=ik.point(fk.matrices[mesh.node],mesh.v.slice(j,j+3));
          for(const b of policy.bodies){
            const [x,y,z]=ik.sub(point,b.position),co=Math.cos(b.yaw),si=Math.sin(b.yaw);
            assert(Math.max(Math.abs(x*co-z*si),Math.abs(y),Math.abs(x*si+z*co))>=h-.002);
          }
        }
      }
      if(Math.abs(block[0])<.10){
        assert(block[2]<=.0551);
        assert(hand[2]<=.0551);
        if(Math.abs(block[0])<.06){
          assert(distance(hand,[block[0],block[1]+h+.021,block[2]])<.001);
          crossed=true;
        }
      }
    }
    assert(crossed);
    run(policy,30);
    assertTower(policy);
  }
});
