/* Cloth task targets; the live fabric is integrated by cloth-physics.js. */
(() => {
  'use strict';
  const scene=window.RESEARCH_WORKCELL,zero=[0,0,0];
  const add=(a,b)=>a.map((v,i)=>v+b[i]);
  const ease=t=>{t=Math.max(0,Math.min(1,t));return t*t*t*(t*(t*6-15)+10);};
  const mix=(a,b,t)=>a.map((v,i)=>v+(b[i]-v)*ease(t));
  const arc=(a,b,t,h=.06)=>add(mix(a,b,t),[0,h*Math.sin(Math.PI*ease(t)),0]);
  function bridge(a,b,u,T,va=zero,vb=zero){u=Math.max(0,Math.min(1,u));return a.map((p,i)=>{const c1=va[i]*T,d=b[i]-p-c1,v=vb[i]*T-c1;return p+c1*u+(10*d-4*v)*u**3+(-15*d+7*v)*u**4+(6*d-3*v)*u**5;});}
  const storedCloth=()=>({center:[0,.006,.015],fold:1,pressed:1});
  function incomingCloth(){
    const model=window.CRUMPLED_CLOTH,center=[0,1.15,.015];
    return {center,fold:0,pressed:0,nx:model.nx,nz:model.nz,points:Float64Array.from(model.points,(v,i)=>v+center[i%3])};
  }
  function frame(active){return {positions:scene.rest.map(p=>p.slice()),closed:[0,0],gripGaps:[.002,.002],idleProps:{active,cloth:storedCloth(),ball:window.RESEARCH_IDLE.ballHome.slice(),boxes:window.RESEARCH_IDLE.boxHomes.map(p=>p.slice()),boxAngles:window.RESEARCH_IDLE.boxAngles.slice()},phase:'idle-'+active,safe:false,done:false};}
  function clothSurface(u,v,cloth){
    if(cloth.points){
      const x=Math.max(0,Math.min(cloth.nx,u*cloth.nx)),z=Math.max(0,Math.min(cloth.nz,v*cloth.nz)),a=Math.min(cloth.nx-1,Math.floor(x)),b=Math.min(cloth.nz-1,Math.floor(z)),du=x-a,dv=z-b;
      const ids=[b*(cloth.nx+1)+a,b*(cloth.nx+1)+a+1,(b+1)*(cloth.nx+1)+a,(b+1)*(cloth.nx+1)+a+1],weights=[(1-du)*(1-dv),du*(1-dv),(1-du)*dv,du*dv];
      return [0,1,2].map(j=>ids.reduce((sum,k,n)=>sum+cloth.points[k*3+j]*weights[n],0));
    }
    const theta=Math.PI*cloth.fold,x=(u-.5)*.26,z=(v-.5)*.20;
    let y=0,depth=z;
    if(z>0){y=z*Math.sin(theta)+.004*cloth.fold*ease(z/.02);depth=z*Math.cos(theta);}
    const wrinkle=.0018*(1-.8*(cloth.pressed||0))*Math.sin(Math.PI*u)*Math.sin(4*Math.PI*v);
    return add(cloth.center,[x,y+wrinkle,depth]);
  }
  function clothPose(t){
    const f=frame('cloth'),cloth=f.idleProps.cloth,front=[0,.006,.20],rear=[0,.006,.015];
    const corners=()=>[0,1].map(u=>add(clothSurface(u,1,cloth),[0,.019,0]));
    const hold=()=>{f.positions=corners();f.closed=[1,1];};
    if(t<1.4)f.positions=corners().map((p,i)=>arc(scene.rest[i],p,t/1.4));
    else if(t<1.8){f.positions=corners();f.closed=[ease((t-1.4)/.4),ease((t-1.4)/.4)];}
    else if(t<5.2){
      if(t<2.8)cloth.center=mix(rear,add(rear,[0,.194,0]),(t-1.8));
      else if(t<4.2)cloth.center=mix(add(rear,[0,.194,0]),add(front,[0,.194,0]),(t-2.8)/1.4);
      else cloth.center=mix(add(front,[0,.194,0]),front,(t-4.2));hold();
    }else if(t<7.8){cloth.center=front;cloth.fold=1-ease((t-5.2)/2.6);cloth.pressed=0;hold();}
    else if(t<9.2){cloth.center=front;cloth.fold=0;cloth.pressed=0;const at=corners();f.positions=t<8.2?at:at.map((p,i)=>arc(p,scene.rest[i],(t-8.2)));f.closed=t<8.2?[1-ease((t-7.8)/.4),1-ease((t-7.8)/.4)]:[0,0];}
    else if(t<10.8){cloth.center=front;cloth.fold=0;cloth.pressed=0;f.positions=corners().map((p,i)=>arc(scene.rest[i],p,(t-9.2)/1.2));if(t>=10.4)f.closed=[ease((t-10.4)/.4),ease((t-10.4)/.4)];}
    else if(t<14.2){cloth.center=front;cloth.fold=ease((t-10.8)/3);cloth.pressed=0;hold();if(t>13.8)f.closed=[1-ease((t-13.8)/.4),1-ease((t-13.8)/.4)];}
    else if(t<18.3){
      cloth.center=front;cloth.pressed=ease((t-16.2)/1.3);const at=corners(),hover=[[-.055,.13,.15],[.055,.13,.15]],press=[[-.055,.032,.15],[.055,.032,.15]],end=[[-.11,.032,.15],[.11,.032,.15]];
      if(t<15.3)f.positions=at.map((p,i)=>arc(p,hover[i],(t-14.2)/1.1,.035));
      else if(t<15.6){f.positions=hover;f.closed=[ease((t-15.3)/.3),ease((t-15.3)/.3)];}
      else if(t<16.2){f.positions=hover.map((p,i)=>mix(p,press[i],(t-15.6)/.6));f.closed=[1,1];}
      else if(t<17.5){f.positions=press.map((p,i)=>mix(p,end[i],(t-16.2)/1.3));f.closed=[1,1];}
      else {f.positions=end.map((p,i)=>mix(p,hover[i],(t-17.5)/.8));f.closed=[1-ease((t-17.5)/.8),1-ease((t-17.5)/.8)];}
    }else if(t<19.7){cloth.center=front;const hover=[[-.055,.13,.15],[.055,.13,.15]];f.positions=corners().map((p,i)=>arc(hover[i],p,(t-18.3),.025));if(t>=19.3)f.closed=[ease((t-19.3)/.4),ease((t-19.3)/.4)];}
    else if(t<22.4){
      if(t<20.8)cloth.center=mix(front,add(front,[0,.124,0]),(t-19.7)/1.1);
      else if(t<21.5)cloth.center=mix(add(front,[0,.124,0]),[0,.20,.12],(t-20.8)/.7);
      else cloth.center=bridge([0,.20,.12],[0,.24,.44],(t-21.5)/.9,.9,zero,[0,.25,.8]);
      hold();
    }else {
      const elapsed=t-22.4,velocity=[0,.25,.8];
      cloth.center=[0,.24+.25*elapsed-2.4*elapsed*elapsed,.44+.8*elapsed];
      const release=[[-.13,.263,.34],[.13,.263,.34]],follow=[[-.22,.25,.34],[.22,.25,.34]];
      f.positions=release.map((p,i)=>elapsed<.45?bridge(p,follow[i],elapsed/.45,.45,velocity):mix(follow[i],scene.rest[i],(elapsed-.45)/1.3));
      f.closed=[1-ease(elapsed/.22),1-ease(elapsed/.22)];
    }
    f.done=t>=25.2;f.safe=f.done;return f;
  }
  window.RESEARCH_TASKS={storedCloth,incomingCloth,clothSurface,clothPose,clothDuration:25.2,clothRainDuration:2.2,clothRelease:22.4};
})();
