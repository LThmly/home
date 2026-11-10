/* Live rigid-object state, reactive pick/place planning, and drag ownership. */
(() => {
  'use strict';
  const scene=window.RESEARCH_WORKCELL,idle=window.RESEARCH_IDLE;
  const copy=p=>p.slice(),add=(a,b)=>a.map((v,i)=>v+b[i]),distance=(a,b)=>Math.hypot(...a.map((v,i)=>v-b[i]));
  const clamp=(v,a,b)=>Math.max(a,Math.min(b,v));
  const ease=t=>{t=clamp(t,0,1);return t*t*t*(t*(t*6-15)+10);};
  const mix=(a,b,t)=>a.map((v,i)=>v+(b[i]-v)*ease(t));
  function bridge(a,b,t,T,v=[0,0,0]){const u=clamp(t/T,0,1);return a.map((p,i)=>{const c=v[i]*T,d=b[i]-p-c,w=-c;return p+c*u+(10*d-4*w)*u**3+(-15*d+7*w)*u**4+(6*d-3*w)*u**5;});}
  const safePosition=p=>[clamp(p[0],-.30,.30),Math.max(p[1],idle.boxSize/2),clamp(p[2],-.10,.34)];
  function createRigidPolicy(initial,{kind='boxes',reducedMotion=false,initialVelocity=[[0,0,0],[0,0,0]]}={}){
    const half=kind==='ball'?idle.ballRadius:idle.boxSize/2;
    const bodies=(kind==='ball'?[initial.idleProps.ball]:initial.idleProps.boxes).map((p,i)=>({position:copy(p),velocity:[0,0,0],yaw:kind==='boxes'?initial.idleProps.boxAngles[i]:0,heldBy:null}));
    const hands=initial.positions.map(copy),closed=initial.closed.slice(),velocity=initialVelocity.map(copy);
    let dragged=null,stage=0,plan=[],segment=0,clock=0,job=null,brake=null,holdTime=0,quiet=100,done=false,reduced=reducedMotion,revision=0,pushing=false;
    const events=[];
    function emit(event){events.push(event);if(events.length>200)events.shift();}
    hands.forEach((p,arm)=>{const body=bodies.find(b=>distance(b.position,p)<.01&&closed[arm]>.5);if(body)body.heldBy=arm;});
    function radius(body){return kind==='ball'?half:half*(Math.abs(Math.cos(body.yaw))+Math.abs(Math.sin(body.yaw)));}
    function overlap(a,b,margin=.003){return Math.abs(a.position[0]-b.position[0])<radius(a)+radius(b)-margin&&Math.abs(a.position[2]-b.position[2])<radius(a)+radius(b)-margin;}
    function physics(dt){
      const count=Math.max(1,Math.ceil(dt/(1/120))),h=dt/count;
      for(let n=0;n<count;n++){
        const sorted=bodies.map((b,i)=>i).sort((a,b)=>bodies[a].position[1]-bodies[b].position[1]);
        for(const i of sorted){const b=bodies[i];if(i===dragged||b.heldBy!==null)continue;
          const oldY=b.position[1];b.velocity[1]-=4.8*h;b.position=b.position.map((v,j)=>v+b.velocity[j]*h);
          let floor=Math.abs(b.position[0])<.75&&b.position[2]>-.465&&b.position[2]<.495?half:-Infinity;
          if(kind==='boxes')for(let j=0;j<bodies.length;j++)if(i!==j){const other=bodies[j];if(overlap(b,other)&&oldY-half>=other.position[1]+half-.006)floor=Math.max(floor,other.position[1]+2*half);}
          if(b.position[1]<=floor){b.position[1]=floor;b.velocity[1]=0;b.velocity[0]*=.8;b.velocity[2]*=.8;}
        }
        if(kind==='boxes')for(let i=0;i<bodies.length;i++)for(let j=i+1;j<bodies.length;j++){
          const a=bodies[i],b=bodies[j],dy=Math.abs(a.position[1]-b.position[1]);if(dy>=2*half-.002)continue;
          const extent=radius(a)+radius(b),dx=b.position[0]-a.position[0],dz=b.position[2]-a.position[2],px=extent-Math.abs(dx),pz=extent-Math.abs(dz);if(px<=0||pz<=0)continue;
          const wa=i===dragged||a.heldBy!==null?0:1,wb=j===dragged||b.heldBy!==null?0:1;if(!wa&&!wb)continue;
          const axis=px<pz?0:2,delta=(axis===0?px:pz)+.0005,sign=(axis===0?dx:dz)>=0?1:-1;
          a.position[axis]-=sign*delta*wa/(wa+wb);b.position[axis]+=sign*delta*wb/(wa+wb);
        }
        for(let i=0;i<bodies.length;i++)if(!pushing&&i!==dragged&&bodies[i].heldBy===null&&bodies[i].position[1]<-.8){const home=kind==='ball'?idle.ballHome:idle.boxHomes[i];bodies[i].position=[home[0],1.05,home[2]];bodies[i].velocity=[0,0,0];emit({type:'reset',id:i});}
      }
    }
    function goal(id){if(kind==='ball')return copy(idle.ballHome);if(stage===1)return copy(idle.boxHomes[id]);return [0,half+idle.boxSize*([1,0,2].indexOf(id)),.22];}
    const settled=b=>Math.hypot(...b.velocity)<.025;
    function parking(id){const slots=[[-.23,half,.07],[.23,half,.07],[-.23,half,.31],[.23,half,.31]];return slots.find(p=>bodies.every((b,i)=>i===id||Math.hypot(b.position[0]-p[0],b.position[2]-p[2])>.085))||slots[id%slots.length];}
    function choose(){
      if(dragged!==null||brake||pushing)return;
      const held=bodies.findIndex(b=>b.heldBy!==null);if(held>=0){startJob(held,goal(held),bodies[held].heldBy,true);return;}
      if(!bodies.every(settled))return;
      const order=kind==='ball'?[0]:stage===1?[2,0,1]:[1,0,2];
      let target=order.find(i=>distance(bodies[i].position,goal(i))>.004);
      if(target===undefined){holdTime+=lastDT;if(holdTime<1.1)return;holdTime=0;if(kind==='ball'){done=true;return;}if(stage<2){stage++;return;}if(quiet>=8)startPush();return;}
      holdTime=0;
      // Uncover an obstructed source or destination before inserting a base.
      const intended=goal(target),source=bodies[target];
      const cover=bodies.map((b,i)=>i).filter(i=>i!==target&&overlap(source,bodies[i])&&bodies[i].position[1]>source.position[1]+half).sort((a,b)=>bodies[b].position[1]-bodies[a].position[1])[0];
      const obstruction=bodies.map((b,i)=>i).filter(i=>i!==target&&Math.abs(bodies[i].position[0]-intended[0])<.06&&Math.abs(bodies[i].position[2]-intended[2])<.06&&Math.abs(bodies[i].position[1]-intended[1])<2*half-.002).sort((a,b)=>bodies[b].position[1]-bodies[a].position[1])[0];
      if(cover!==undefined){target=cover;startJob(target,parking(target));}else if(obstruction!==undefined){target=obstruction;startJob(target,parking(target));}else startJob(target,intended);
    }
    function startJob(id,destination,arm=null,holding=false){
      const source=copy(bodies[id].position);
      if(source[0]*destination[0]<-.004)destination=[0,half,.06];
      if(arm===null){const side=Math.abs(source[0])>.025?source[0]:Math.abs(destination[0])>.025?destination[0]:id===2?.1:-.1;arm=side>0?1:0;}
      const ceiling=Math.max(.22,destination[1]+.10,...bodies.filter((_,i)=>i!==id).map(b=>b.position[1]+half+.08));
      const y=Math.min(.285,ceiling),hover=[source[0],y,source[2]],above=[destination[0],y,destination[2]];
      job={id,arm,destination:copy(destination)};segment=0;clock=0;
      const duration=(a,b,min)=>Math.max(min,distance(a,b)/.26);
      plan=holding?[]:[{name:'approach',a:copy(hands[arm]),b:hover,T:duration(hands[arm],hover,1.2),grip:0},{name:'descend',a:hover,b:source,T:.85,grip:0},{name:'grasp',a:source,b:source,T:.4,grip:1}];
      plan.push({name:'lift',a:holding?copy(hands[arm]):source,b:hover,T:1.1,grip:1,carry:true},{name:'carry',a:hover,b:above,T:duration(hover,above,1.3),grip:1,carry:true},{name:'place',a:above,b:copy(destination),T:1.05,grip:1,carry:true},{name:'release',a:copy(destination),b:copy(destination),T:.4,grip:0},{name:'withdraw',a:copy(destination),b:above,T:.9,grip:0},{name:'rest',a:above,b:copy(scene.rest[arm]),T:duration(above,scene.rest[arm],1.1),grip:0});
      emit({type:'plan',id,source,destination:copy(destination),arm});
    }
    function interrupt(){
      const starts=hands.map(copy),speeds=velocity.map(v=>v.map(n=>clamp(n,-.35,.35)));
      brake={starts,speeds,ends:starts.map((p,i)=>p.map((v,j)=>j===1?clamp(v+speeds[i][j]*.20+.025,.065,.37):clamp(v+speeds[i][j]*.20,j===0?-.31:-.13,j===0?.31:.36))),closed:closed.slice(),time:0};
      plan=[];job=null;segment=0;clock=0;pushing=false;holdTime=0;
    }
    function startPush(){
      pushing={time:0,starts:hands.map(copy),blocks:bodies.map(b=>copy(b.position))};emit({type:'clear'});
    }
    function tickPush(dt){
      const push=pushing;push.time+=dt;const t=push.time,behind=[0,.13,.14],end=add(behind,[0,0,.19]);
      if(t<1.3)hands[1]=mix(push.starts[1],behind,t/1.3);
      else if(t<1.7){hands[1]=behind;closed[1]=ease((t-1.3)/.4);}
      else {const d=t-1.7;hands[1]=d<1?mix(behind,end,d):mix(end,scene.rest[1],(d-1)/1.3);closed[1]=1-ease((d-2.3)/.4);
        for(let i=0;i<bodies.length;i++){const b=bodies[i],elapsed=Math.max(0,d-i*.08),z=.19*ease(Math.min(1,elapsed))+.25*Math.max(0,elapsed-1);b.position[0]=push.blocks[i][0]+(i-1)*.025*ease(elapsed);b.position[2]=push.blocks[i][2]+z;if(elapsed<1.34){b.position[1]=push.blocks[i][1];b.velocity=[0,0,0];}}
      }
      if(t>5.2){done=true;hands[1]=copy(scene.rest[1]);closed[1]=0;}
    }
    let lastDT=0;
    function step(dt){
      if(reduced||done)return snapshot();lastDT=dt;quiet+=dt;const before=hands.map(copy);
      if(brake){brake.time+=dt;hands.forEach((_,i)=>{hands[i]=bridge(brake.starts[i],brake.ends[i],brake.time,.65,brake.speeds[i]);closed[i]=bodies.some(b=>b.heldBy===i)?1:brake.closed[i]*(1-ease(brake.time/.35));});if(brake.time>=.65)brake=null;}
      else if(pushing)tickPush(dt);
      else if(dragged===null&&plan.length){
        const p=plan[segment],arm=job.arm,b=bodies[job.id];clock+=dt;
        hands[arm]=mix(p.a,p.b,clock/p.T);
        if(p.name==='grasp'){closed[arm]=ease(clock/p.T);if(clock>=p.T){if(distance(b.position,hands[arm])>.007){interrupt();}else b.heldBy=arm;}}
        else if(p.name==='release'){closed[arm]=1-ease(clock/p.T);if(clock>=p.T){b.heldBy=null;b.velocity=[0,0,0];}}
        else closed[arm]=p.grip;
        if(plan.length&&clock>=p.T){segment++;clock=0;if(segment>=plan.length){emit({type:'placed',id:job.id,position:copy(b.position)});plan=[];job=null;}}
      }else if(dragged===null)choose();
      for(const b of bodies)if(b.heldBy!==null){b.position=copy(hands[b.heldBy]);b.velocity=[0,0,0];}
      physics(dt);
      for(let i=0;i<2;i++)velocity[i]=hands[i].map((v,j)=>dt?(v-before[i][j])/dt:0);
      return snapshot();
    }
    function snapshot(){
      const props={active:kind,ball:kind==='ball'?copy(bodies[0].position):copy(idle.ballHome),boxes:kind==='boxes'?bodies.map(b=>copy(b.position)):idle.boxHomes.map(copy),boxAngles:kind==='boxes'?bodies.map(b=>b.yaw):idle.boxAngles.slice()};
      const gaps=[.026,.026];if(kind==='boxes')for(const b of bodies)if(b.heldBy!==null)gaps[b.heldBy]=radius(b)-.00058;
      if(job&&kind==='boxes')gaps[job.arm]=radius(bodies[job.id])-.00058;
      if(pushing)gaps[1]=.001;
      return {positions:hands.map(copy),closed:closed.slice(),gripGaps:gaps,idleProps:props,mode:'interactive',phase:dragged!==null?'user-drag':brake?'yielding':pushing?'idle-push':'reactive-'+kind,done,status:dragged!==null?'Move the object; release to let the arms respond.':brake?'Giving you space.':pushing?'Clearing the workbench.':job?'Picking up from the current position.':'Planning from the objects on the table.',revision};
    }
    return {step,snapshot,bodies,events,
      grab(id){if(!bodies[id]||bodies[id].position[1]<half-.01)return false;dragged=id;quiet=0;revision++;const b=bodies[id];if(b.heldBy!==null){closed[b.heldBy]=Math.min(closed[b.heldBy],1);b.heldBy=null;}b.velocity=[0,0,0];interrupt();return true;},
      move(position){if(dragged===null)return;const b=bodies[dragged],p=safePosition(position);p[1]=Math.max(position[1],half);
        if(kind==='boxes')for(let i=0;i<bodies.length;i++)if(i!==dragged&&bodies[i].heldBy!==null){const other=bodies[i],extent=radius(b)+radius(other)+.001,dx=p[0]-other.position[0],dz=p[2]-other.position[2];if(Math.abs(p[1]-other.position[1])<2*half-.002&&Math.abs(dx)<extent&&Math.abs(dz)<extent){const axis=extent-Math.abs(dx)<extent-Math.abs(dz)?0:2;p[axis]=other.position[axis]+((axis===0?dx:dz)>=0?1:-1)*extent;}}
        b.position=p;b.velocity=[0,0,0];physics(0);quiet=0;revision++;},
      release(){if(dragged===null)return;emit({type:'user-release',id:dragged,position:copy(bodies[dragged].position)});dragged=null;quiet=0;revision++;},
      setReducedMotion(v){reduced=v;},get dragged(){return dragged;},get done(){return done;},get moving(){return !done&&!reduced;}
    };
  }
  function createController({autonomous,reducedMotion=false}={}){
    let policy=null,reduced=reducedMotion,dragType=null,observedVelocity=[[0,0,0],[0,0,0]];
    function ensure(kind){if(!policy){policy=createRigidPolicy(autonomous.snapshot(),{kind,reducedMotion:reduced,initialVelocity:observedVelocity});}return policy;}
    return {
      snapshot(){return policy?policy.snapshot():autonomous.snapshot();},
      step(dt){
        if(policy){policy.step(dt);if(policy.done&&dragType===null){const kind=policy.snapshot().idleProps.active;policy=null;if(kind==='boxes')autonomous.finishBlocks();else autonomous.restartBall();}}
        else {const before=autonomous.snapshot();autonomous.step(dt);const state=autonomous.snapshot();if(dt>0)observedVelocity=state.positions.map((p,i)=>p.map((v,j)=>(v-before.positions[i][j])/dt));if(state.mode==='idle'&&state.idleProps.active==='boxes'&&state.phase==='idle-boxes')ensure('boxes');}
        return this.snapshot();
      },
      grab(type,id){const state=this.snapshot();if(type==='cloth'){if(reduced||!autonomous.beginClothDrag(id))return false;dragType=type;return true;}if((type==='block'&&state.idleProps.active!=='boxes')||(type==='ball'&&state.idleProps.active!=='ball'))return false;const ok=ensure(type==='block'?'boxes':'ball').grab(id);if(ok)dragType=type;return ok;},
      move(position){if(dragType==='cloth')autonomous.moveClothDrag(position);else policy?.move(position);},
      release(){if(dragType==='cloth')autonomous.endClothDrag();else policy?.release();dragType=null;},
      setReducedMotion(v){reduced=v;this.release();autonomous.setReducedMotion(v);policy?.setReducedMotion(v);},
      get moving(){return policy?policy.moving:autonomous.moving;},get dragging(){return dragType!==null;},get policy(){return policy;}
    };
  }
  // Column-major inverse/unprojection, shared by mouse, pen, and touch input.
  function inverse(matrix){const rows=Array.from({length:4},(_,i)=>[...Array.from({length:4},(_,j)=>matrix[j*4+i]),...Array.from({length:4},(_,j)=>+(i===j))]);for(let i=0;i<4;i++){let pivot=i;for(let j=i+1;j<4;j++)if(Math.abs(rows[j][i])>Math.abs(rows[pivot][i]))pivot=j;if(Math.abs(rows[pivot][i])<1e-12)return null;[rows[i],rows[pivot]]=[rows[pivot],rows[i]];const scale=rows[i][i];for(let k=0;k<8;k++)rows[i][k]/=scale;for(let j=0;j<4;j++)if(j!==i){const factor=rows[j][i];for(let k=0;k<8;k++)rows[j][k]-=factor*rows[i][k];}}return Array.from({length:16},(_,i)=>rows[i%4][4+Math.floor(i/4)]);}
  function ray(matrix,x,y){const inv=inverse(matrix);if(!inv)return null;const at=z=>{const v=[x,y,z,1],p=Array.from({length:4},(_,i)=>v.reduce((sum,n,j)=>sum+inv[j*4+i]*n,0));return p.slice(0,3).map(n=>n/p[3]);};const origin=at(-1),far=at(1),length=distance(origin,far);return {origin,direction:far.map((v,i)=>(v-origin[i])/length)};}
  function plane(ray,y){if(!ray||Math.abs(ray.direction[1])<1e-8)return null;const t=(y-ray.origin[1])/ray.direction[1];return t>=0?ray.origin.map((v,i)=>v+ray.direction[i]*t):null;}
  window.RESEARCH_INTERACTION={createRigidPolicy,createController,ray,plane,safePosition};
})();
