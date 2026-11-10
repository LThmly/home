const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm'),test=require('node:test'),assert=require('node:assert/strict');
const context={window:{},Math,Float64Array};vm.createContext(context);vm.runInContext(fs.readFileSync(path.join(__dirname,'../js/cloth-physics.js'),'utf8'),context);
const create=context.window.createClothPhysics,h=1/90;
test('fabric sags under gravity while its held corners stay attached',()=>{
  const cloth=create((u,v)=>[(u-.5)*.26,.20,(v-.5)*.2]),pins=[0,1].map(i=>({index:cloth.corner(i),target:[i?.13:-.13,.20,.1]}));
  for(let n=0;n<90;n++)cloth.step(h,pins);
  pins.forEach(pin=>assert(Math.hypot(...pin.target.map((v,j)=>v-cloth.position[pin.index*3+j]))<1e-8));
  const center=(7*21+10)*3;assert(cloth.position[center+1]<.16,'free fabric remains rigid at grasp height');
  for(const constraint of cloth.constraints.filter(c=>!c.tether&&c.compliance<1e-8)){
    const a=constraint.a*3,b=constraint.b*3,length=Math.hypot(...[0,1,2].map(j=>cloth.position[a+j]-cloth.position[b+j]));
    assert(Math.abs(length/constraint.rest-1)<.06,`fabric strain ${length/constraint.rest-1}, nodes ${constraint.a}/${constraint.b}`);
  }
});
test('released fabric settles on the table with damped motion',()=>{
  const cloth=create((u,v)=>[(u-.5)*.26,.15,(v-.5)*.2]);
  for(let n=0;n<180;n++)cloth.step(h);
  let velocity=0;for(let i=0;i<cloth.position.length;i+=3){assert(cloth.position[i+1]>=.002-1e-8);velocity=Math.max(velocity,Math.hypot(...[0,1,2].map(j=>(cloth.position[i+j]-cloth.previous[i+j])/h)));}
  assert(velocity<.03,'cloth keeps oscillating after contact');
});

test('fabric beyond the table edge falls instead of hitting an invisible floor',()=>{
  const cloth=create((u,v)=>[(u-.5)*.26,.02,.70+(v-.5)*.20],{nx:4,nz:4});
  for(let n=0;n<90;n++)cloth.step(h);
  for(let i=1;i<cloth.position.length;i+=3)assert(cloth.position[i]<-.5);
});
test('released fabric inherits the velocity of its grasp constraints',()=>{
  const cloth=create((u,v)=>[(u-.5)*.26,.3,(v-.5)*.20],{nx:4,nz:4});
  for(let n=1;n<=3;n++){
    const pins=Array.from({length:25},(_,i)=>({index:i,target:[(i%5/4-.5)*.26,.3,(Math.floor(i/5)/4-.5)*.2+n*.01]}));cloth.step(h,pins);
  }
  const before=cloth.position[2];cloth.step(h);assert(cloth.position[2]-before>.008,'release loses horizontal momentum');
});
