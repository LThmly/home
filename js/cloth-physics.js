/* Position-based fabric dynamics: stretch/shear, compliant bending, gravity,
   table contact, self contact, and explicit corner grasp constraints. */
(() => {
  'use strict';
  let nextId=0;
  function createClothPhysics(surface,{nx=20,nz=14}={}){
    const count=(nx+1)*(nz+1),position=new Float64Array(count*3),previous=new Float64Array(count*3),mass=new Float64Array(count).fill(1),constraints=[];
    const index=(x,z)=>z*(nx+1)+x;
    for(let z=0;z<=nz;z++)for(let x=0;x<=nx;x++){
      const p=surface(x/nx,z/nz);position.set(p,index(x,z)*3);previous.set(p,index(x,z)*3);
      for(const [dx,dz,compliance,tether=false] of [[1,0,2e-9],[0,1,2e-9],[1,1,2e-7],[-1,1,2e-7],[2,0,6e-4],[0,2,6e-4],[4,0,0,true],[0,4,0,true],[8,0,0,true],[0,8,0,true]]){
        if(x+dx<0||x+dx>nx||z+dz>nz)continue;
        constraints.push({a:index(x,z),b:index(x+dx,z+dz),rest:Math.hypot(dx*.26/nx,dz*.20/nz),compliance,tether,lambda:0});
      }
    }
    const warp=constraints.filter(c=>!c.tether&&c.compliance<1e-8);
    const id=++nextId;let revision=0;
    function selfContact(){
      const buckets=new Map(),cell=.012,thickness=.0032;
      for(let a=0;a<count;a++){
        const ai=a*3,cx=Math.floor(position[ai]/cell),cy=Math.floor(position[ai+1]/cell),cz=Math.floor(position[ai+2]/cell);
        for(let dz=-1;dz<=1;dz++)for(let dy=-1;dy<=1;dy++)for(let dx=-1;dx<=1;dx++){
          const peers=buckets.get(((cx+dx+512)*1024+cy+dy+512)*1024+cz+dz+512);if(!peers)continue;
          for(const b of peers){
            if(Math.abs(a%(nx+1)-b%(nx+1))<=1&&Math.abs(Math.floor(a/(nx+1))-Math.floor(b/(nx+1)))<=1)continue;
            const bi=b*3,x=position[bi]-position[ai],y=position[bi+1]-position[ai+1],z=position[bi+2]-position[ai+2],distance=Math.sqrt(x*x+y*y+z*z),weight=mass[a]+mass[b];
            if(distance>=thickness||!weight)continue;
            const normal=distance>1e-7?[x/distance,y/distance,z/distance]:[0,1,0],correction=(thickness-distance)/weight;
            for(let j=0;j<3;j++){position[ai+j]-=normal[j]*correction*mass[a];position[bi+j]+=normal[j]*correction*mass[b];}
          }
        }
        const key=((cx+512)*1024+cy+512)*1024+cz+512;if(!buckets.has(key))buckets.set(key,[]);buckets.get(key).push(a);
      }
    }
    function step(dt,pins=[]){
      mass.fill(1);for(const pin of pins)mass[pin.index]=0;
      for(let i=0;i<count;i++){
        const k=i*3;if(!mass[i])continue;
        for(let j=0;j<3;j++){const p=position[k+j],velocity=(p-previous[k+j])*.985;previous[k+j]=p;position[k+j]=p+velocity+(j===1?-4.8*dt*dt:0);}
      }
      for(const c of constraints)c.lambda=0;
      // Preserve the last anchor displacement so release inherits hand velocity.
      for(const pin of pins){const k=pin.index*3;previous[k]=position[k];previous[k+1]=position[k+1];previous[k+2]=position[k+2];}
      const pinPositions=()=>{for(const pin of pins)position.set(pin.target,pin.index*3);};
      const onTable=k=>Math.abs(position[k])<.75&&position[k+2]>-.465&&position[k+2]<.495;
      pinPositions();
      for(let iteration=0;iteration<12;iteration++){
        for(const c of constraints){
          const a=c.a*3,b=c.b*3,x=position[b]-position[a],y=position[b+1]-position[a+1],z=position[b+2]-position[a+2],length=Math.sqrt(x*x+y*y+z*z),alpha=c.compliance/(dt*dt),weight=mass[c.a]+mass[c.b];
          if(length<1e-8||!weight||(c.tether&&length<=c.rest))continue;
          const correction=(-(length-c.rest)-alpha*c.lambda)/(weight+alpha);c.lambda+=correction;
          const wa=mass[c.a]*correction/length,wb=mass[c.b]*correction/length;position[a]-=wa*x;position[a+1]-=wa*y;position[a+2]-=wa*z;position[b]+=wb*x;position[b+1]+=wb*y;position[b+2]+=wb*z;
        }
        for(let i=0;i<count;i++){const k=i*3;if(mass[i]&&onTable(k)&&position[k+1]<.002){position[k+1]=.002;previous[k]=position[k]-(position[k]-previous[k])*.72;previous[k+2]=position[k+2]-(position[k+2]-previous[k+2])*.72;previous[k+1]=position[k+1];}}
        if(iteration===5||iteration===11)selfContact();pinPositions();
      }
      // Limit warp/weft extension without resisting diagonal shear or folding.
      for(let sweep=0;sweep<6;sweep++)for(let n=0;n<warp.length;n++){
        const c=warp[sweep%2?warp.length-1-n:n],a=c.a*3,b=c.b*3,x=position[b]-position[a],y=position[b+1]-position[a+1],z=position[b+2]-position[a+2],length=Math.sqrt(x*x+y*y+z*z),weight=mass[c.a]+mass[c.b];
        if(!weight||length<=c.rest*1.025)continue;
        const correction=(length-c.rest*1.025)/(length*weight),wa=mass[c.a]*correction,wb=mass[c.b]*correction;
        position[a]+=wa*x;position[a+1]+=wa*y;position[a+2]+=wa*z;position[b]-=wb*x;position[b+1]-=wb*y;position[b+2]-=wb*z;
      }
      for(let i=0;i<count;i++)if(mass[i]&&onTable(i*3)&&position[i*3+1]<.002)position[i*3+1]=.002;
      revision++;
    }
    return {id,nx,nz,position,previous,constraints,step,get revision(){return revision;},corner:(side,front=true)=>index(side?nx:0,front?nz:0)};
  }
  window.createClothPhysics=createClothPhysics;
})();
