/* YAM geometry and joint frames: MuJoCo Menagerie / I2RT, MIT.
   Interactive CAD surface scan with kinematic arms and live object controllers. */
(() => {
  'use strict';
  const canvas = document.querySelector('#yam-scene');
  if (!canvas || !window.YAM_MODEL || !window.RESEARCH_WORKCELL || !window.RESEARCH_IDLE || !window.RESEARCH_INTERACTION || !window.RESEARCH_TASKS) return;
  const figure = canvas.closest('.arm-scene');
  const fallback = () => { figure.classList.add('scene-fallback'); };
  const gl = canvas.getContext('webgl', { antialias: true, alpha: true, preserveDrawingBuffer: true });
  if (!gl) { fallback(); return; }
  const model=window.YAM_MODEL;
  const {add,sub,scale,dot,cross,unit,multiply,point,transform,rotation,forward,solve,limits}=window.createYamKinematics(model);
  const arms=[{side:-1,q:[0,1.8,1.6,-.3,0,0]},{side:1,q:[0,1.8,1.6,-.3,0,0]}];
  function shader(type,source){const s=gl.createShader(type);gl.shaderSource(s,source);gl.compileShader(s);if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(s));return s;}
  let program;
  try{
    program=gl.createProgram();
    gl.attachShader(program,shader(gl.VERTEX_SHADER,`attribute vec3 position;attribute vec3 normal;uniform mat4 model;uniform mat4 viewProjection;uniform float pointScale;uniform float scanFrame;uniform float noiseAmount;varying float light;varying float depth;varying float returnConfidence;
      float hash(vec3 p){p=fract(p*.1031);p+=dot(p,p.yzx+33.33);return fract((p.x+p.y)*p.z);}
      void main(){vec3 n=normalize(mat3(model)*normal);light=.78+.22*max(0.,dot(n,normalize(vec3(-.5,1.,1.))));vec3 key=position*211.13+normal*3.23;float frame=scanFrame;
      float measurementSeed=hash(key+frame*vec3(.771,.137,.373));returnConfidence=fract(measurementSeed*97.13);vec3 measurement=fract(measurementSeed*vec3(1.,71.73,137.19))-.5;
      vec3 p=position+noiseAmount*(measurement*.0005+normal*.00035);
      gl_Position=viewProjection*model*vec4(p,1.);depth=gl_Position.w;gl_PointSize=clamp(pointScale/max(.4,gl_Position.w),1.,7.);}`));
    gl.attachShader(program,shader(gl.FRAGMENT_SHADER,`precision mediump float;uniform vec3 color;uniform float depthPass;varying float light;varying float depth;varying float returnConfidence;
      vec3 depthColor(float t){vec3 p=vec3(.35,.12,.64),r=vec3(.91,.16,.29),o=vec3(1.,.43,.12),y=vec3(1.,.87,.48);if(t<.33)return mix(p,r,t/.33);if(t<.67)return mix(r,o,(t-.33)/.34);return mix(o,y,(t-.67)/.33);}
      void main(){if(depthPass>.5){gl_FragColor=vec4(0.);return;}float r=length(gl_PointCoord-vec2(.5))*2.;if(r>1.)discard;
      if(returnConfidence<.003)discard;
      float t=clamp((3.25-depth)/1.05,0.,1.);gl_FragColor=vec4(depthColor(t)*color*light,smoothstep(1.,.5,r)*.96);}`));
    gl.linkProgram(program);if(!gl.getProgramParameter(program,gl.LINK_STATUS))throw Error(gl.getProgramInfoLog(program)||'WebGL link failed');
  }catch(error){console.warn('Point cloud unavailable:',error);fallback();return;}
  gl.useProgram(program);gl.enable(gl.DEPTH_TEST);gl.enable(gl.BLEND);gl.blendFunc(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA);
  const attributes={position:gl.getAttribLocation(program,'position'),normal:gl.getAttribLocation(program,'normal')};
  const uniforms=Object.fromEntries(['model','viewProjection','color','pointScale','depthPass','scanFrame','noiseAmount'].map(name=>[name,gl.getUniformLocation(program,name)]));
  // Sample actual CAD triangle surfaces, rather than a screen-space dot filter.
  // Keep surface samples fixed; small GPU perturbations evolve each scan frame.
  const triangleArea=(a,b,c)=>Math.hypot(...cross(sub(b,a),sub(c,a)))/2;
  const totalArea=model.meshes.reduce((sum,m)=>{
    for(let i=0;i<m.i.length;i+=3){const p=m.i.slice(i,i+3).map(index=>m.v.slice(index*3,index*3+3));sum+=triangleArea(...p);}
    return sum;
  },0);
  let seed=17;
  const random=()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296;};
  function pointMesh(vertices,indices,density=45000/totalArea){
    const data=[];
    for(let i=0;i<indices.length;i+=3){
      const p=indices.slice(i,i+3).map(index=>vertices.slice(index*3,index*3+3));
      const normal=unit(cross(sub(p[1],p[0]),sub(p[2],p[0])));
      const count=Math.max(1,Math.round(triangleArea(...p)*density));
      for(let j=0;j<count;j++){
        const u=Math.sqrt(random()),v=random();
        const sample=add(scale(p[0],1-u),add(scale(p[1],u*(1-v)),scale(p[2],u*v)));
        data.push(...sample,...normal);
      }
    }
    return bufferPoints(data);
  }
  function bufferPoints(data){
    const buffer=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,buffer);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(data),gl.STATIC_DRAW);
    return {buffer,count:data.length/6};
  }
  function triangleMesh(vertices,indices){
    const data=[];
    for(let i=0;i<indices.length;i+=3){const p=indices.slice(i,i+3).map(index=>vertices.slice(index*3,index*3+3));const n=unit(cross(sub(p[1],p[0]),sub(p[2],p[0])));p.forEach(v=>data.push(...v,...n));}
    return bufferPoints(data);
  }
  const visuals=model.meshes.map(m=>({node:m.node,white:m.white,gpu:pointMesh(m.v,m.i),solid:triangleMesh(m.v,m.i)}));
  const workcell=window.RESEARCH_WORKCELL;
  const table=pointMesh(workcell.table.v,workcell.table.i,19000);
  const hardware=pointMesh(workcell.hardware.v,workcell.hardware.i,28000);
  const apparatus=pointMesh(workcell.apparatus.v,workcell.apparatus.i,50000);
  const benchSolids=[workcell.table,workcell.hardware,workcell.apparatus].map(g=>triangleMesh(g.v,g.i));
  const idle=window.RESEARCH_IDLE;
  const idleBall={gpu:pointMesh(idle.ballGeometry.v,idle.ballGeometry.i,260000),solid:triangleMesh(idle.ballGeometry.v,idle.ballGeometry.i)};
  const idleBox={gpu:pointMesh(idle.boxGeometry.v,idle.boxGeometry.i,220000),solid:triangleMesh(idle.boxGeometry.v,idle.boxGeometry.i)};
  const tasks=window.RESEARCH_TASKS;
  // Fixed surface coordinates keep the cloth scan stable while its shape folds.
  const clothNX=32,clothNZ=24,clothUV=Array.from({length:7000},()=>[random(),random()]);
  const clothPoints=new Float32Array(clothUV.length*6),clothTriangles=new Float32Array(clothNX*clothNZ*36);
  const clothGPU={gpu:bufferPoints(clothPoints),solid:bufferPoints(clothTriangles)};let clothKey='';
  function updateCloth(cloth){
    const key=cloth.revision!==undefined?'physics:'+cloth.revision:JSON.stringify(cloth);if(key===clothKey)return;clothKey=key;
    const grid=Array.from({length:(clothNX+1)*(clothNZ+1)},(_,i)=>tasks.clothSurface(i%(clothNX+1)/clothNX,Math.floor(i/(clothNX+1))/clothNZ,cloth));
    const at=(x,z)=>grid[Math.max(0,Math.min(clothNZ,z))*(clothNX+1)+Math.max(0,Math.min(clothNX,x))];
    const normals=grid.map((p,i)=>{const x=i%(clothNX+1),z=Math.floor(i/(clothNX+1));return unit(cross(sub(at(x,z+1),at(x,z-1)),sub(at(x+1,z),at(x-1,z))));});
    clothUV.forEach(([u,v],i)=>{
      const x=u*clothNX,z=v*clothNZ,a=Math.min(clothNX-1,Math.floor(x)),b=Math.min(clothNZ-1,Math.floor(z)),du=x-a,dv=z-b;
      const indices=[b*(clothNX+1)+a,b*(clothNX+1)+a+1,(b+1)*(clothNX+1)+a,(b+1)*(clothNX+1)+a+1],weights=[(1-du)*(1-dv),du*(1-dv),(1-du)*dv,du*dv];
      for(let j=0;j<3;j++){clothPoints[i*6+j]=indices.reduce((sum,k,n)=>sum+grid[k][j]*weights[n],0);clothPoints[i*6+j+3]=indices.reduce((sum,k,n)=>sum+normals[k][j]*weights[n],0);}
    });
    let cursor=0;for(let z=0;z<clothNZ;z++)for(let x=0;x<clothNX;x++){
      const a=z*(clothNX+1)+x,b=a+1,c=a+clothNX+1,d=c+1;
      for(const i of [a,c,b,b,c,d]){clothTriangles.set(grid[i],cursor);clothTriangles.set(normals[i],cursor+3);cursor+=6;}
    }
    for(const [gpu,data] of [[clothGPU.gpu,clothPoints],[clothGPU.solid,clothTriangles]]){gl.bindBuffer(gl.ARRAY_BUFFER,gpu.buffer);gl.bufferSubData(gl.ARRAY_BUFFER,0,data);}
  }
  const floorData=[];
  for(let x=-1.3;x<=1.3;x+=.065)for(let z=-.85;z<=1;z+=.065)floorData.push(x+(random()-.5)*.008,-.56+(random()-.5)*.001,z+(random()-.5)*.008,0,1,0);
  const floor=bufferPoints(floorData);
  function draw(gpu,m,color,size=4.5,mode=gl.POINTS){
    gl.bindBuffer(gl.ARRAY_BUFFER,gpu.buffer);
    for(const [name,offset] of [['position',0],['normal',12]]){gl.enableVertexAttribArray(attributes[name]);gl.vertexAttribPointer(attributes[name],3,gl.FLOAT,false,24,offset);}
    gl.uniformMatrix4fv(uniforms.model,false,new Float32Array(m));gl.uniform3fv(uniforms.color,color);
    gl.uniform1f(uniforms.pointScale,size*Math.min(devicePixelRatio||1,2));gl.drawArrays(mode,0,gpu.count);
  }
  let width=0,height=0,vp,scanFrame=0,depthDirty=true;
  const camera={yaw:0,pitch:.55,distance:2.8};
  const status=document.querySelector('#collection-status');
  let paused=matchMedia('(prefers-reduced-motion: reduce)').matches;
  const autonomous=idle.createAnimation({reducedMotion:paused,idleRoutine:'boxes'});
  const animation=window.RESEARCH_INTERACTION.createController({autonomous,reducedMotion:paused});
  let hovered=null,drag=null,keyboardId=0;
  let phaseMessage='';
  function viewProjection(aspect){
    const target=[0,-.015,.02];
    const eye=add(target,[Math.sin(camera.yaw)*Math.cos(camera.pitch)*camera.distance,Math.sin(camera.pitch)*camera.distance,Math.cos(camera.yaw)*Math.cos(camera.pitch)*camera.distance]);
    const z=unit(sub(eye,target)),x=unit(cross([0,1,0],z)),y=cross(z,x);
    const view=[x[0],y[0],z[0],0,x[1],y[1],z[1],0,x[2],y[2],z[2],0,-dot(x,eye),-dot(y,eye),-dot(z,eye),1];
    const f=2.8/Math.max(.68,.89/aspect),near=.1,far=12;
    return multiply([f/aspect,0,0,0,0,f,0,0,0,0,(far+near)/(near-far),-1,0,0,2*far*near/(near-far),0],view);
  }
  function project(p){const w=vp[3]*p[0]+vp[7]*p[1]+vp[11]*p[2]+vp[15];return [(vp[0]*p[0]+vp[4]*p[1]+vp[8]*p[2]+vp[12])/w*width/2+width/2,height/2-(vp[1]*p[0]+vp[5]*p[1]+vp[9]*p[2]+vp[13])/w*height/2,w];}
  function pointerRay(event){const r=canvas.getBoundingClientRect();return window.RESEARCH_INTERACTION.ray(vp,(event.clientX-r.left)/r.width*2-1,1-(event.clientY-r.top)/r.height*2);}
  function pick(event){
    if(!vp)return null;const ray=pointerRay(event),state=animation.snapshot(),candidates=[];if(!ray)return null;
    const props=state.idleProps,local=canvas.getBoundingClientRect(),screen=[event.clientX-local.left,event.clientY-local.top];
    if(props.active==='boxes')props.boxes.forEach((p,id)=>{
      if(p[1]<0)return;const yaw=props.boxAngles[id],c=Math.cos(yaw),sn=Math.sin(yaw),delta=sub(ray.origin,p),o=[delta[0]*c-delta[2]*sn,delta[1],delta[0]*sn+delta[2]*c],v=[ray.direction[0]*c-ray.direction[2]*sn,ray.direction[1],ray.direction[0]*sn+ray.direction[2]*c];let near=-Infinity,far=Infinity;
      for(let i=0;i<3;i++){if(Math.abs(v[i])<1e-9){if(Math.abs(o[i])>idle.boxSize/2){far=-Infinity;break;}}else{const a=(-idle.boxSize/2-o[i])/v[i],b=(idle.boxSize/2-o[i])/v[i];near=Math.max(near,Math.min(a,b));far=Math.min(far,Math.max(a,b));}}
      const center=project(p),pixels=Math.hypot(center[0]-screen[0],center[1]-screen[1]);if(far>=Math.max(0,near)||pixels<18)candidates.push({type:'block',id,position:p,distance:far>=Math.max(0,near)?Math.max(0,near):100+pixels});
    });
    if(props.active==='ball'&&props.ball[1]>=0){const p=props.ball,o=sub(ray.origin,p),b=dot(o,ray.direction),discriminant=b*b-dot(o,o)+idle.ballRadius**2,center=project(p),pixels=Math.hypot(center[0]-screen[0],center[1]-screen[1]);if(discriminant>=0||pixels<18)candidates.push({type:'ball',id:0,position:p,distance:discriminant>=0?-b-Math.sqrt(discriminant):100+pixels});}
    if(props.active==='cloth'&&state.mode!=='rest'&&props.cloth?.points&&state.closed.every(v=>v<.1)){
      const points=props.cloth.points;let best=null;for(let k=0;k<points.length;k+=3){const p=Array.from(points.slice(k,k+3)),center=project(p),pixels=Math.hypot(center[0]-screen[0],center[1]-screen[1]);if(center[2]>0&&pixels<18&&(!best||pixels<best.pixels))best={type:'cloth',id:k/3,position:p,distance:100+pixels,pixels};}if(best)candidates.push(best);
    }
    return candidates.sort((a,b)=>a.distance-b.distance)[0]||null;
  }
  function finishDrag(){if(!drag)return;const id=drag.pointerId;drag=null;animation.release();canvas.classList.remove('is-dragging');canvas.style.cursor='grab';if(id!==null&&canvas.hasPointerCapture?.(id))canvas.releasePointerCapture(id);depthDirty=true;render();schedule();}
  canvas.style.touchAction='none';
  canvas.addEventListener('pointerdown',event=>{
    if(event.button!==0||drag)return;const hit=pick(event);if(!hit||!animation.grab(hit.type,hit.id))return;
    const onPlane=window.RESEARCH_INTERACTION.plane(pointerRay(event),hit.position[1]);if(!onPlane){animation.release();return;}
    drag={pointerId:event.pointerId,type:hit.type,id:hit.id,planeY:hit.position[1],offset:sub(hit.position,onPlane)};hovered=hit;canvas.setPointerCapture(event.pointerId);canvas.style.cursor='grabbing';canvas.classList.add('is-dragging','pointer-focus');canvas.focus({preventScroll:true});event.preventDefault();depthDirty=true;render();schedule();
  });
  canvas.addEventListener('pointermove',event=>{
    if(drag){if(drag.pointerId!==event.pointerId)return;const p=window.RESEARCH_INTERACTION.plane(pointerRay(event),drag.planeY);if(p){animation.move(add(p,drag.offset));depthDirty=true;render();schedule();}event.preventDefault();}
    else {hovered=pick(event);canvas.style.cursor=hovered?'grab':'default';}
  });
  canvas.addEventListener('pointerup',finishDrag);canvas.addEventListener('pointercancel',finishDrag);canvas.addEventListener('lostpointercapture',finishDrag);
  canvas.addEventListener('pointerleave',()=>{if(!drag){hovered=null;canvas.style.cursor='default';}});
  window.addEventListener('blur',finishDrag);
  canvas.addEventListener('keydown',event=>{
    canvas.classList.remove('pointer-focus');
    const state=animation.snapshot();if(state.idleProps.active!=='boxes')return;
    if(/^[1-3]$/.test(event.key)){if(drag)finishDrag();keyboardId=Number(event.key)-1;depthDirty=true;render();event.preventDefault();return;}
    if(event.key==='Escape'){finishDrag();event.preventDefault();return;}
    const offsets={ArrowLeft:[-.02,0,0],ArrowRight:[.02,0,0],ArrowUp:[0,0,-.02],ArrowDown:[0,0,.02]};
    if(event.key==='Enter'||event.key===' '){if(drag)finishDrag();else if(animation.grab('block',keyboardId))drag={pointerId:null,type:'block',id:keyboardId};event.preventDefault();}
    else if(offsets[event.key]){if(!drag&&animation.grab('block',keyboardId))drag={pointerId:null,type:'block',id:keyboardId};if(drag){animation.move(add(animation.snapshot().idleProps.boxes[keyboardId],offsets[event.key]));event.preventDefault();}}
    depthDirty=true;render();schedule();
  });
  let last=0,request=null,visible=true;
  function announce(state){if(state.status!==phaseMessage){phaseMessage=state.status;status.textContent=phaseMessage;}}
  function render(){
    if(!width||gl.isContextLost())return;
    if(animation.moving&&!paused)depthDirty=true;
    const state=animation.snapshot();announce(state);
    vp=viewProjection(width/height);
    gl.viewport(0,0,canvas.width,canvas.height);gl.clearColor(0,0,0,0);
    if(!paused)scanFrame=(scanFrame+1)%65536;
    gl.uniform1f(uniforms.scanFrame,scanFrame);
    gl.uniformMatrix4fv(uniforms.viewProjection,false,new Float32Array(vp));
    const world=transform([0,0,0]);
    const commands=[
      [table,benchSolids[0],world,[.74,.74,.83],3.8],
      [hardware,benchSolids[1],world,[.9,.9,.95],4],
      [apparatus,benchSolids[2],world,[.78,.8,.88],4]
    ];
    arms.forEach((arm,i)=>{
      arm.q=solve(arm.side,arm.q,state.positions[i],workcell.graspBasis(arm.side,state.positions[i]));
      const current=forward(arm.side,arm.q,.037*(1-state.closed[i])+(state.gripGaps?.[i]??.026)*state.closed[i]);
      visuals.forEach(visual=>commands.push([visual.gpu,visual.solid,current.matrices[visual.node],visual.white?[1.,1.,1.]:[.92,.92,1.],4.8]));
    });
    if(state.idleProps.active==='ball')commands.push([idleBall.gpu,idleBall.solid,transform(state.idleProps.ball),[1.,1.,1.],4.4]);
    else if(state.idleProps.active==='boxes')state.idleProps.boxes.forEach((p,i)=>commands.push([idleBox.gpu,idleBox.solid,multiply(transform(p),multiply(rotation([0,1,0],state.idleProps.boxAngles[i]),rotation([1,0,0],state.idleProps.boxTilts?.[i]||0))),[1.-i*.045,1.-i*.035,1.],((hovered?.type==='block'&&hovered.id===i)||(drag?.type==='block'&&drag.id===i)||(document.activeElement===canvas&&keyboardId===i))?5.1:4.2]));
    if(state.idleProps.active==='cloth'&&state.mode!=='rest'){
      updateCloth(state.idleProps.cloth);
      commands.push([clothGPU.gpu,clothGPU.solid,world,[.85,.87,1.],3.7]);
    }
    // Reuse the solid depth buffer while idle; only the fine point noise changes.
    if(depthDirty){
      gl.depthMask(true);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
      gl.uniform1f(uniforms.depthPass,1);gl.uniform1f(uniforms.noiseAmount,0);gl.colorMask(false,false,false,false);
      gl.enable(gl.POLYGON_OFFSET_FILL);gl.polygonOffset(1,1);gl.depthFunc(gl.LESS);
      commands.forEach(([,solid,m,color,size])=>draw(solid,m,color,size,gl.TRIANGLES));
      gl.disable(gl.POLYGON_OFFSET_FILL);gl.colorMask(true,true,true,true);depthDirty=false;
    }else gl.clear(gl.COLOR_BUFFER_BIT);
    gl.depthMask(false);gl.depthFunc(gl.LEQUAL);gl.uniform1f(uniforms.depthPass,0);gl.uniform1f(uniforms.noiseAmount,paused?0:1);
    draw(floor,world,[.28,.25,.35],1.8);
    commands.forEach(([gpu,,m,color,size])=>draw(gpu,m,color,size));

  }
  function resize(){
    const bounds=canvas.getBoundingClientRect();width=bounds.width;height=bounds.height;depthDirty=true;
    const dpr=Math.min(devicePixelRatio||1,2);canvas.width=Math.round(width*dpr);canvas.height=Math.round(height*dpr);render();
  }
  function settleArms(){
    depthDirty=true;const state=animation.snapshot();
    arms.forEach((arm,i)=>{arm.q=solve(arm.side,arm.q,state.positions[i],workcell.graspBasis(arm.side,state.positions[i]),160);});
  }
  matchMedia('(prefers-reduced-motion: reduce)').addEventListener('change',event=>{
    finishDrag();paused=event.matches;animation.setReducedMotion(paused);last=0;if(paused)settleArms();render();if(!paused)schedule();
  });
  function tick(stamp){
    request=null;const dt=last?Math.min(.08,(stamp-last)/1000):0;
    last=stamp;
    if(!paused&&visible&&!document.hidden){const wasMoving=animation.moving;animation.step(dt);if(wasMoving||animation.moving)depthDirty=true;render();schedule();}
  }
  function schedule(){if(request===null&&!paused&&visible&&!document.hidden)request=requestAnimationFrame(tick);}
  document.addEventListener('visibilitychange',()=>{if(document.hidden)finishDrag();last=0;schedule();});
  new IntersectionObserver(entries=>{visible=entries[0].isIntersecting;last=0;schedule();}).observe(canvas);
  canvas.addEventListener('webglcontextlost',event=>{event.preventDefault();paused=true;fallback();});
  settleArms();
  try{new ResizeObserver(resize).observe(canvas);resize();figure.classList.add('scene-ready');
    schedule();}
  catch(error){console.warn('Point cloud unavailable:',error);fallback();}
})();
