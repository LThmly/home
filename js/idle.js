/* Continuous idle tasks, with physical props and safe interruption points. */
(() => {
  'use strict';
  const scene=window.RESEARCH_WORKCELL;
  const add=(a,b)=>a.map((v,i)=>v+b[i]),scale=(a,s)=>a.map(v=>v*s);
  const ease=t=>{t=Math.max(0,Math.min(1,t));return t*t*t*(t*(t*6-15)+10);};
  const mix=(a,b,t)=>{const u=ease(t);return a.map((v,i)=>v+(b[i]-v)*u);};
  const arc=(a,b,t,h=.1)=>add(mix(a,b,t),[0,h*Math.sin(Math.PI*ease(t)),0]);
  const zero=[0,0,0];
  // Match position, velocity and acceleration at launch and catch.
  function bridge(a,b,u,duration,va=zero,vb=zero,aa=zero,ab=zero){
    u=Math.max(0,Math.min(1,u));
    return a.map((p,i)=>{
      const c1=va[i]*duration,c2=aa[i]*duration*duration/2;
      const d=b[i]-p-c1-c2,v=vb[i]*duration-c1-2*c2,acc=ab[i]*duration*duration-2*c2;
      return p+c1*u+c2*u*u+(10*d-4*v+acc/2)*u**3+(-15*d+7*v-acc)*u**4+(6*d-3*v+acc/2)*u**5;
    });
  }
  const ballRadius=.027,boxSize=.055;
  const ballHome=[0,ballRadius,.29];
  const boxHomes=[[-.12,boxSize/2,.22],[0,boxSize/2,.22],[.12,boxSize/2,.22]];
  const hold=side=>[side===0?-.18:.18,.20,.22];
  const boxSpeed=.95,startupDelay=1.4;
  const boxAngles=[-.22,.12,.28];
  const timing={pickup:3.3,toss:3.4,release:1.5,catch:2.0,cushion:2.25,park:2.4,transfer:4.2/boxSpeed};
  const gravity=4.8,flightDuration=timing.catch-timing.release;
  const ballGeometry=new scene.Geometry().sphere(zero,ballRadius);
  const boxGeometry=new scene.Geometry(),half=boxSize/2,bevel=.0035;
  const rings=[[-half,half-bevel],[-half+bevel,half],[half-bevel,half],[half,half-bevel]].map(([y,r])=>[[-r,y,-r],[-r,y,r],[r,y,r],[r,y,-r]]);
  boxGeometry.face([...rings[0]].reverse());boxGeometry.face(rings[3]);
  for(let r=0;r<3;r++)for(let e=0;e<4;e++){const n=(e+1)%4;boxGeometry.face([rings[r][e],rings[r][n],rings[r+1][n],rings[r+1][e]]);}
  function frame(){return {positions:scene.rest.map(p=>p.slice()),closed:[0,0],idleProps:{active:'ball',ball:ballHome.slice(),boxes:boxHomes.map(p=>p.slice()),boxAngles:boxAngles.slice()},phase:'idle',safe:false,done:false};}
  function pickupPose(t,carrier=0){
    const f=frame(),target=hold(carrier);f.phase='idle-ball';
    if(t<1.3)f.positions[carrier]=arc(scene.rest[carrier],ballHome,t/1.3,.1);
    else if(t<1.6){f.positions[carrier]=ballHome.slice();f.closed[carrier]=ease((t-1.3)/.3);}
    else {f.idleProps.ball=arc(ballHome,target,(t-1.6)/1.5,.08);f.positions[carrier]=f.idleProps.ball;f.closed[carrier]=1;}
    f.done=t>=timing.pickup;return f;
  }
  function tossPose(t,carrier=0){
    const f=frame(),receiver=1-carrier,dir=carrier===0?1:-1,side=carrier===0?-1:1;
    const windup=[side*.21,.19,.22],release=[side*.11,.33,.22],catchPoint=[-side*.16,.30,.22];
    const v=[(catchPoint[0]-release[0])/flightDuration,(catchPoint[1]-release[1]+gravity*flightDuration**2/2)/flightDuration,0];
    const incoming=[v[0],v[1]-gravity*flightDuration,0],acc=[0,-gravity,0];
    const ready=[-side*.19,.42,.22];let ball;
    if(t<1.05)ball=mix(hold(carrier),windup,t/1.05);
    else if(t<timing.release)ball=bridge(windup,release,(t-1.05)/(timing.release-1.05),timing.release-1.05,zero,v,zero,acc);
    else if(t<timing.catch){const dt=t-timing.release;ball=add(add(release,scale(v,dt)),[0,-gravity*dt*dt/2,0]);}
    else if(t<timing.cushion)ball=bridge(catchPoint,hold(receiver),(t-timing.catch)/(timing.cushion-timing.catch),timing.cushion-timing.catch,incoming,zero,acc,zero);
    else ball=hold(receiver);
    const follow=[side*.24,.29,.15],elapsed=t-timing.release;
    f.positions[carrier]=elapsed<0?ball:elapsed<.5?bridge(release,follow,elapsed/.5,.5,v,zero,acc,zero):mix(follow,scene.rest[carrier],(elapsed-.5)/.85);
    const catchApproach=timing.catch-.3;
    if(t<catchApproach)f.positions[receiver]=mix(scene.rest[receiver],ready,t/timing.release);
    else if(t<timing.catch)f.positions[receiver]=bridge(ready,catchPoint,(t-catchApproach)/.3,.3,zero,incoming,zero,acc);
    else f.positions[receiver]=ball;
    f.closed[carrier]=1-ease((t-timing.release)/.16);f.closed[receiver]=ease((t-(timing.catch-.08))/.16);
    f.idleProps.ball=ball;f.phase='idle-ball';f.airborne=t>=timing.release&&t<timing.catch;
    f.canPark=t>=Math.max(timing.cushion,timing.release+1.35);f.ballCarrier=receiver;f.done=t>=timing.toss;return f;
  }
  function parkPose(t,carrier=0){
    const f=frame();f.phase='idle-ball';
    if(t<1.4){f.idleProps.ball=arc(hold(carrier),ballHome,t/1.4,.06);f.positions[carrier]=f.idleProps.ball;f.closed[carrier]=1;}
    else if(t<1.7){f.positions[carrier]=ballHome.slice();f.closed[carrier]=1-ease((t-1.4)/.3);}
    else f.positions[carrier]=arc(ballHome,scene.rest[carrier],(t-1.7)/.7,.05);
    f.done=t>=timing.park;f.safe=f.done;return f;
  }
  function transferPose(source,destination,t,carrier){
    t*=boxSpeed;const f=frame();let p=source;
    if(t<1.35)f.positions[carrier]=arc(scene.rest[carrier],source,t/1.35,.1);
    else if(t<1.65){f.positions[carrier]=source;f.closed[carrier]=ease((t-1.35)/.3);}
    else if(t<3.05){p=arc(source,destination,(t-1.65)/1.4,.14);f.positions[carrier]=p;f.closed[carrier]=1;}
    else if(t<3.35){p=destination;f.positions[carrier]=p;f.closed[carrier]=1-ease((t-3.05)/.3);}
    else {p=destination;f.positions[carrier]=arc(destination,scene.rest[carrier],(t-3.35)/.8,.05);}
    return {...f,prop:p,safe:t>=4.15};
  }
  const middle=[0,boxSize*1.5,.22],top=[0,boxSize*2.5,.22];
  const stackSteps=[
    {box:0,source:boxHomes[0],destination:middle,carrier:0,duration:timing.transfer},
    {box:2,source:boxHomes[2],destination:top,carrier:1,duration:timing.transfer},
    {duration:1.2/boxSpeed},
    {box:2,source:top,destination:boxHomes[2],carrier:1,duration:timing.transfer},
    {box:0,source:middle,destination:boxHomes[0],carrier:0,duration:timing.transfer},
    {duration:1.2/boxSpeed}
  ];
  const stackDuration=stackSteps.reduce((n,step)=>n+step.duration,0);
  function stackPose(t){
    const f=frame();f.phase='idle-boxes';f.idleProps.active='boxes';
    for(const step of stackSteps){
      if(t>=step.duration-1e-9){if(step.box!==undefined)f.idleProps.boxes[step.box]=step.destination.slice();t-=step.duration;continue;}
      if(step.box===undefined){f.safe=true;return f;}
      const moving=transferPose(step.source,step.destination,t,step.carrier);
      f.positions=moving.positions;f.closed=moving.closed;f.idleProps.boxes[step.box]=moving.prop;f.safe=moving.safe;
      f.gripGaps=[.026,.026];const angle=boxAngles[step.box];f.gripGaps[step.carrier]=boxSize/2*(Math.abs(Math.cos(angle))+Math.abs(Math.sin(angle)))-.00058;return f;
    }
    f.safe=true;f.done=true;return f;
  }
  // A deliberate clear-out closes each routine. Outgoing props clear the workbench before
  // the next set falls in; hands stay clear throughout the reset.
  const rollDuration=7.4,pushDuration=5.4,rainDuration=2.25;
  const pushStackTime=timing.transfer+3.05/boxSpeed;
  function rollPose(t,carrier){
    const f=frame(),contact=ballHome.slice(),behind=add(contact,[0,.012,-.05]);
    const pushStart=3.5,pushTime=.9,pushEnd=.35,edge=.495;
    const acceleration=2*(pushEnd-contact[2])/pushTime**2,velocity=acceleration*pushTime;
    const releaseTime=pushStart+pushTime,edgeTime=releaseTime+(edge-pushEnd)/velocity;
    const releasePoint=[0,ballRadius,pushEnd],edgePoint=[0,ballRadius,edge];
    f.idleProps.ball=contact;f.gripGaps=[.026,.026];
    if(t<1.8){f.idleProps.ball=arc(hold(carrier),contact,t/1.8,.04);f.positions[carrier]=f.idleProps.ball;f.closed[carrier]=1;}
    else if(t<2.2){f.positions[carrier]=contact;f.closed[carrier]=1-ease((t-1.8)/.4);}
    else if(t<3.1){f.positions[carrier]=arc(contact,behind,(t-2.2)/.9,.035);}
    else if(t<pushStart){f.positions[carrier]=behind;f.closed[carrier]=ease((t-3.1)/.4);}
    else {
      const d=t-pushStart;
      if(t<releaseTime)f.idleProps.ball=add(contact,[0,0,acceleration*d*d/2]);
      else if(t<edgeTime)f.idleProps.ball=add(releasePoint,[0,0,velocity*(t-releaseTime)]);
      else {const fall=t-edgeTime;f.idleProps.ball=add(edgePoint,[0,-gravity*fall*fall/2,velocity*fall]);}
      const endHand=add(releasePoint,[0,.012,-.05]);
      f.positions[carrier]=t<releaseTime?add(f.idleProps.ball,[0,.012,-.05]):bridge(endHand,scene.rest[carrier],(t-releaseTime)/1.2,1.2,[0,0,velocity]);
      f.closed[carrier]=1;
    }
    if(t>=2.2)f.gripGaps[carrier]=.001;
    if(t>releaseTime+1.2)f.closed[carrier]=1-ease((t-releaseTime-1.2)/.4);
    f.phase='idle-roll';f.safe=false;f.done=t>=rollDuration;return f;
  }
  function pushPose(t){
    const start=stackPose(pushStackTime),f=frame();f.idleProps.active='boxes';f.phase='idle-push';
    const behind=[0,.13,.14],pushStart=1.9,pushTime=1.0,endHand=add(behind,[0,0,.19]);
    f.idleProps.boxes=start.idleProps.boxes;f.gripGaps=start.gripGaps||[.026,.026];
    if(t<.5){f.positions[1]=start.positions[1];f.closed[1]=start.closed[1]*(1-ease(t/.5));}
    else if(t<1.5)f.positions[1]=arc(start.positions[1],behind,(t-.5),.06);
    else if(t<pushStart){f.positions[1]=behind;f.closed[1]=ease((t-1.5)/.4);}
    else {
      const d=t-pushStart;
      f.positions[1]=d<pushTime?mix(behind,endHand,d/pushTime):mix(endHand,scene.rest[1],(d-pushTime)/1.2);
      f.closed[1]=1-ease((d-pushTime-1.2)/.4);
      f.idleProps.boxes=start.idleProps.boxes.map((p,i)=>{
        const delay=i===2?0:i===0?.08:.16,elapsed=Math.max(0,d-delay),edgeTime=1.34;
        const forward=elapsed<1?.19*ease(elapsed):.19+.25*(elapsed-1);
        if(elapsed<edgeTime)return [p[0]+(i-1)*.04*ease(elapsed),p[1],p[2]+forward];
        const fall=elapsed-edgeTime;return [p[0]+(i-1)*(.04+.08*fall),p[1]-gravity*fall*fall/2,p[2]+forward];
      });
      f.idleProps.boxTilts=boxAngles.map((_,i)=>(i%2?-1:1)*1.4*Math.max(0,d-1.-i*.08));
      f.idleProps.boxAngles=boxAngles.map((angle,i)=>angle+(i-1)*d*.45);
    }
    if(t>=.5)f.gripGaps[1]=.001;
    f.done=t>=pushDuration;return f;
  }
  function rainPose(t,routine){
    const f=frame();f.idleProps.active=routine;f.phase='idle-reset';
    // Staggered free fall with a small, damped contact bounce.
    function falling(home,delay){
      const d=Math.max(0,t-delay),height=1.35,land=Math.sqrt(2*height/gravity),impact=gravity*land;
      if(d<land)return add(home,[0,height-gravity*d*d/2,0]);
      const bounce=d-land,v=impact*.10;
      return add(home,[0,Math.max(0,v*bounce-gravity*bounce*bounce/2),0]);
    }
    if(routine==='ball')f.idleProps.ball=falling(ballHome,0);
    else f.idleProps.boxes=boxHomes.map((p,i)=>falling(p,i*.19));
    f.safe=t>=rainDuration;f.done=f.safe;return f;
  }
  function createSequence({routine='ball'}={}){
    let clothSimulation=null,clothClock=0,clothRemainder=0,clothAttachment=null,clothOffsets=null,clothAttachmentTime=0,clothSettle=0,userClothPin=null,clothDragHands=null,clothResumeStarts=null,clothResumeTime=1;
    let current=routine,phase=current==='boxes'?'stack':current==='cloth'?'cloth-rain':'pickup',time=0,carrier=0,throws=0,ready=false,abortStarts=null;
    function initializeIncomingCloth(){
      const initial=window.RESEARCH_TASKS.incomingCloth();
      clothSimulation=window.createClothPhysics((u,v)=>window.RESEARCH_TASKS.clothSurface(u,v,initial),{nx:initial.nx,nz:initial.nz});
    }
    function clothFrame(dropping=false){
      const f=window.RESEARCH_TASKS.clothPose(dropping?0:time);
      if(dropping){f.idleProps.cloth=window.RESEARCH_TASKS.incomingCloth();f.phase='idle-cloth-drop';}
      if(clothSimulation){
        const cloth=f.idleProps.cloth;cloth.points=clothSimulation.position;cloth.nx=clothSimulation.nx;cloth.nz=clothSimulation.nz;cloth.revision=clothSimulation.id+':'+clothSimulation.revision;
        if(clothAttachment&&!dropping)f.positions=[0,1].map(i=>{const k=clothSimulation.corner(i)*3;return [cloth.points[k],cloth.points[k+1]+.019,cloth.points[k+2]];});
        else if(!dropping){
          const approach=time<1.82?ease(time/1.4):time>=9.2&&time<10.82?ease((time-9.2)/1.2):time>=18.3&&time<19.72?ease(time-18.3):0;
          if(approach){const reference=window.RESEARCH_TASKS.clothPose(time).idleProps.cloth;
            f.positions=f.positions.map((p,i)=>{const k=clothSimulation.corner(i)*3,ideal=window.RESEARCH_TASKS.clothSurface(i,1,reference);return p.map((v,j)=>v+(cloth.points[k+j]-ideal[j])*approach);});
          }
        }
      }
      if(userClothPin){f.positions=clothDragHands.map(p=>p.slice());f.closed=[0,0];f.userDragging=true;}
      else if(clothResumeStarts&&clothResumeTime<1){f.positions=f.positions.map((p,i)=>mix(clothResumeStarts[i],p,clothResumeTime));f.closed=[0,0];}
      return f;
    }
    function advanceCloth(dt,freeze=false){
      if(!clothSimulation){const initial=window.RESEARCH_TASKS.storedCloth();clothSimulation=window.createClothPhysics((u,v)=>window.RESEARCH_TASKS.clothSurface(u,v,initial));clothClock=0;clothRemainder=0;}
      clothRemainder+=dt;const h=1/90;
      while(clothRemainder>=h){
        if(!freeze)clothClock+=h;clothRemainder-=h;const f=window.RESEARCH_TASKS.clothPose(clothClock);
        const held=(clothClock>=1.8&&clothClock<8)||(clothClock>=10.8&&clothClock<14)||(clothClock>=19.7&&clothClock<22.4);
        const kind=held?(clothClock>=19.7?'layers':'edge'):null;
        if(kind&&!clothAttachment){clothOffsets=[0,1].map(i=>{const k=clothSimulation.corner(i)*3;return [0,1,2].map(j=>clothSimulation.position[k+j]-(f.positions[i][j]-(j===1?.019:0)));});clothAttachmentTime=clothClock;}
        clothAttachment=kind;const pins=[];
        if(kind)for(let i=0;i<2;i++){
          const decay=1-ease((clothClock-clothAttachmentTime)/1.2),target=f.positions[i].map((v,j)=>v-(j===1?.019:0)+clothOffsets[i][j]*decay);
          pins.push({index:clothSimulation.corner(i),target});
          if(kind==='layers')pins.push({index:clothSimulation.corner(i,false),target:target.map((v,j)=>v-(j===1?.0032:0))});
        }
        if(userClothPin)pins.push(userClothPin);
        clothSimulation.step(h,pins);
      }
    }
    function rawSnapshot(){
      if(phase==='cloth')return clothFrame();
      if(phase==='cloth-rain')return clothFrame(true);
      if(phase==='pickup')return pickupPose(time,carrier);
      if(phase==='toss')return tossPose(time,carrier);
      if(phase==='roll')return rollPose(time,carrier);
      if(phase==='push')return pushPose(time);
      if(phase==='rain')return rainPose(time,current);
      if(phase==='park')return parkPose(time,carrier);
      if(phase==='stack'||phase==='push-stack')return stackPose(time);
      if(phase==='pause'){const f=frame();f.safe=true;f.done=time>=.6;return f;}
      const f=frame();f.positions=abortStarts.map((p,i)=>mix(p,scene.rest[i],time/.9));f.safe=time>=.9;return f;
    }
    function snapshot(){return rawSnapshot();}
    function enter(next){if(phase==='cloth'&&next!=='cloth')clothSettle=1.5;phase=next;time=0;if(next==='cloth-rain'){initializeIncomingCloth();clothClock=0;clothRemainder=0;clothAttachment=null;}else if(next==='cloth'){clothClock=0;clothRemainder=0;clothAttachment=null;}}
    function step(dt,stop=false){
      if(ready)return snapshot();
      if(stop&&((phase==='pickup'&&time===0)||phase==='pause')){ready=true;return snapshot();}
      if(stop&&phase==='pickup'&&time<1.3){abortStarts=snapshot().positions;enter('abort');}
      const freezeCloth=(phase==='cloth'||phase==='cloth-rain')&&(userClothPin||clothResumeTime<1);
      if(!freezeCloth)time+=dt;if(!userClothPin&&clothResumeTime<1)clothResumeTime+=dt;
      if(phase==='cloth-rain'){if(!clothSimulation){initializeIncomingCloth();}clothRemainder+=dt;while(clothRemainder>=1/90){clothSimulation.step(1/90,userClothPin?[userClothPin]:[]);clothRemainder-=1/90;}}else if(phase==='cloth')advanceCloth(dt,freezeCloth);else if(clothSimulation&&clothSettle>0){clothSettle-=dt;clothRemainder+=dt;while(clothRemainder>=1/90){clothSimulation.step(1/90);clothRemainder-=1/90;}}const f=snapshot();
      if(phase==='abort'&&f.safe){enter('pickup');carrier=0;ready=true;}
      else if(phase==='pickup'&&f.done){enter(stop?'park':'toss');throws=0;}
      else if(phase==='toss'&&((stop&&f.canPark)||f.done)){
        carrier=1-carrier;throws++;enter(stop?'park':throws>=2?'roll':'toss');
      }else if(phase==='roll'&&f.done){current='boxes';enter('rain');carrier=0;}
      else if(phase==='push'&&f.done){current='cloth';enter('cloth-rain');carrier=0;}
      else if(phase==='cloth-rain'&&time>=window.RESEARCH_TASKS.clothRainDuration){enter('cloth');}
      else if(phase==='cloth'&&f.done){current='ball';enter('rain');carrier=0;}
      else if(phase==='rain'&&f.done){enter(current==='ball'?'pickup':'stack');if(stop)ready=true;}
      else if(phase==='park'&&f.done){enter('pause');if(stop)ready=true;}
      else if(phase==='pause'&&f.done){enter('pickup');carrier=0;}
      else if(phase==='stack'||phase==='push-stack'){
        if(stop&&f.safe)ready=true;
        else if(phase==='push-stack'&&time>=pushStackTime)enter('push');
        else if(f.done)enter('push-stack');
      }
      return snapshot();
    }
    return {step,snapshot,resume(){ready=false;},get ready(){return ready;},get phase(){return phase;},
      finishBlocks(){current='cloth';enter('cloth-rain');},
      beginClothDrag(index){const f=snapshot();if(!clothSimulation||!['cloth','cloth-rain'].includes(phase)||f.closed.some(v=>v>.1)||index<0||index>=clothSimulation.position.length/3)return false;clothDragHands=f.positions.map(p=>p.slice());clothResumeStarts=null;userClothPin={index,target:Array.from(clothSimulation.position.slice(index*3,index*3+3))};return true;},
      moveClothDrag(p){if(userClothPin)userClothPin.target=[Math.max(-.30,Math.min(.30,p[0])),Math.max(.006,p[1]),Math.max(-.10,Math.min(.34,p[2]))];},
      endClothDrag(){if(userClothPin){userClothPin=null;clothResumeStarts=clothDragHands.map(p=>p.slice());clothResumeTime=0;}}
    };
  }
  function createAnimation({reducedMotion=false,idleRoutine='ball'}={}){
    let sequence=createSequence({routine:idleRoutine}),mode='rest',clock=0,reduced=reducedMotion;
    function snapshot(){
      const state=sequence.snapshot();state.mode=mode;
      state.status=state.userDragging?'Move the cloth; release to let the arms respond.':mode==='rest'?'Ready.':state.phase==='idle-roll'?'Rolling the ball off the table.':state.phase==='idle-push'?'Pushing the boxes off the table.':state.phase==='idle-reset'?'Resetting workbench.':state.phase==='idle-cloth-drop'?'Cloth falling into place.':state.phase==='idle-cloth'?'Folding cloth and tossing it off the table.':state.phase==='idle-boxes'?'Stacking and unstacking boxes.':'Tossing a ball.';
      return state;
    }
    return {
      snapshot,
      finishBlocks(){sequence.finishBlocks();mode='idle';clock=0;},
      restartBall(){sequence=createSequence({routine:'ball'});mode='idle';clock=0;},
      beginClothDrag(index){return !reduced&&sequence.beginClothDrag(index);},moveClothDrag(p){sequence.moveClothDrag(p);},endClothDrag(){sequence.endClothDrag();},
      step(dt){if(!reduced){if(mode==='rest'){clock+=dt;if(clock>=startupDelay)mode='idle';}else sequence.step(dt);}return snapshot();},
      setReducedMotion(value){reduced=value;if(value){sequence=createSequence({routine:idleRoutine});mode='rest';clock=0;}},
      get moving(){return mode==='idle';},get mode(){return mode;}
    };
  }
  window.RESEARCH_IDLE={ballGeometry,boxGeometry,ballRadius,boxSize,ballHome,boxHomes,boxAngles,boxSpeed,startupDelay,hold,timing,stackSteps,stackDuration,pickupPose,tossPose,parkPose,stackPose,rollPose,pushPose,rainPose,rollDuration,pushDuration,rainDuration,pushStackTime,createSequence,createAnimation};
})();
