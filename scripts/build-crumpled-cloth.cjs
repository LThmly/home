/* Prepare a gathered fabric state with the same solver used by the scene. */
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const root=path.resolve(__dirname,'..'),context={window:{},Math,Float64Array};vm.createContext(context);
vm.runInContext(fs.readFileSync(path.join(root,'js/cloth-physics.js'),'utf8'),context);
const sim=context.window.createClothPhysics((u,v)=>[(u-.5)*.26,.12+.007*Math.sin(5*Math.PI*u)*Math.cos(3*Math.PI*v),(v-.5)*.20]);
const ease=t=>{t=Math.max(0,Math.min(1,t));return t*t*t*(t*(t*6-15)+10);},center=[0,.12,0];
for(let n=0;n<200;n++){
  const progress=ease(n/150),pins=[0,1].map(i=>({index:sim.corner(i),target:[(i?1:-1)*(.13-.07*progress),.12+.035*progress,.1-.065*progress]}));
  sim.step(1/90,pins);
  if(n<200){const radius=.18-.125*ease(n/160),skip=new Set(pins.map(p=>p.index));
    for(let i=0;i<sim.position.length;i+=3){if(skip.has(i/3))continue;const delta=center.map((v,j)=>sim.position[i+j]-v),distance=Math.hypot(...delta);if(distance<=radius)continue;
      const amount=(distance-radius)*.65/distance;for(let j=0;j<3;j++){sim.position[i+j]-=delta[j]*amount;sim.previous[i+j]=sim.position[i+j];}
    }
  }
}
const mean=[0,1,2].map(j=>{let total=0;for(let i=j;i<sim.position.length;i+=3)total+=sim.position[i];return total/(sim.position.length/3);});
const points=Array.from(sim.position,(v,i)=>Number((v-mean[i%3]).toFixed(6)));
const model={nx:sim.nx,nz:sim.nz,points};
fs.writeFileSync(path.join(root,'js/models/crumpled-cloth.js'),'/* Gathered cloth, prepared using scripts/build-crumpled-cloth.cjs. */\nwindow.CRUMPLED_CLOTH='+JSON.stringify(model)+';\n');
console.log({width:Math.max(...points.filter((_,i)=>i%3===0))-Math.min(...points.filter((_,i)=>i%3===0)),height:Math.max(...points.filter((_,i)=>i%3===1))-Math.min(...points.filter((_,i)=>i%3===1)),depth:Math.max(...points.filter((_,i)=>i%3===2))-Math.min(...points.filter((_,i)=>i%3===2))});
