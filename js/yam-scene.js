/* YAM geometry and joint frames: MuJoCo Menagerie / I2RT, MIT.
   Interactive solid model with kinematic arms and live object controllers. */
(() => {
  'use strict';
  const canvas = document.querySelector('#yam-scene');
  if (!canvas || !window.YAM_MODEL || !window.RESEARCH_WORKCELL || !window.RESEARCH_IDLE || !window.RESEARCH_INTERACTION) return;
  const figure = canvas.closest('.arm-scene');
  const fallback = () => { figure.classList.add('scene-fallback'); };
  const gl = canvas.getContext('webgl', { antialias: true, alpha: true, preserveDrawingBuffer: true });
  if (!gl) { fallback(); return; }
  const model=window.YAM_MODEL;
  const {add,sub,dot,cross,unit,multiply,transform,rotation,forward,solve}=window.createYamKinematics(model);
  const arms=[{side:-1,q:[0,1.8,1.6,-.3,0,0]},{side:1,q:[0,1.8,1.6,-.3,0,0]}];
  function shader(type,source){const s=gl.createShader(type);gl.shaderSource(s,source);gl.compileShader(s);if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(s));return s;}
  let program;
  try{
    program=gl.createProgram();
    gl.attachShader(program,shader(gl.VERTEX_SHADER,`
      attribute vec3 position, normal;
      uniform mat4 model, viewProjection;
      uniform bool shadowPass;
      varying vec3 world, surface;
      varying vec2 lightUV;
      void main(){
        world=(model*vec4(position,1.)).xyz;
        surface=mat3(model)*normal;
        // Orthographic projection along the studio light direction.
        vec2 projected=world.xz+world.y*vec2(.38,.32);
        lightUV=projected*.5+.5;
        gl_Position=shadowPass ? vec4(projected,-world.y,1.) : viewProjection*vec4(world,1.);
      }`));
    gl.attachShader(program,shader(gl.FRAGMENT_SHADER,`
      precision highp float;
      varying vec3 world, surface;
      varying vec2 lightUV;
      uniform vec3 eye, boxes[4], contacts[14];
      uniform float inkLight;
      uniform bool shadowPass, tabletop, arm, block;
      uniform sampler2D heights;

      // Anchor the torn scan boundary to the work surface so it never flickers.
      float hash(vec2 p){
        vec3 q=fract(p.xyx*vec3(.1031,.1030,.0973));
        q+=dot(q,q.yzx+33.33);
        return fract((q.x+q.y)*q.z);
      }
      float noise(vec2 p){
        vec2 i=floor(p),f=fract(p);
        f=f*f*(3.-2.*f);
        return mix(mix(hash(i),hash(i+vec2(1,0)),f.x),
                   mix(hash(i+vec2(0,1)),hash(i+1.),f.x),f.y);
      }
      float visibility(vec3 n){
        // Filter the projected silhouettes separately for low and high objects.
        // The table gets broad soft shadows while resting blocks stay grounded.
        if(tabletop){
          float low=0.,high=0.;
          for(int x=-1;x<=1;x++)for(int y=-1;y<=1;y++){
            vec2 delta=vec2(float(x),float(y));
            float weight=(x==0?2.:1.)*(y==0?2.:1.)/16.;
            low+=weight*texture2D(heights,lightUV+.002*delta,2.5).g;
            high+=weight*texture2D(heights,lightUV+.009*delta,4.5).b;
          }
          return 1.-min(.90,low*.85+high*.59);
        }
        // A wider penumbra for surfaces further from their shadow casters.
        float bias=.004+.006*(1.-abs(n.y));
        float occluded=0.;
        vec2 dir=vec2(.707,.707);
        for(int i=0;i<16;i++){
          float r=sqrt((float(i)+.5)/16.);
          vec2 offset=dir*r;
          float gap=texture2D(heights,lightUV+offset*.014).r-world.y;
          float radius=clamp(gap*.055,.001,.023);
          float h=texture2D(heights,lightUV+offset*radius).r;
          occluded+=smoothstep(bias,bias+.005,h-world.y);
          dir=mat2(-.7374,.6755,-.6755,-.7374)*dir;
        }
        return 1.-occluded/16.;
      }
      float falloff(vec2 p,float width){
        return exp(-dot(p,p)/(width*width));
      }
      float proximity(vec2 delta,float height,float width){
        return (.32*falloff(delta,width)+.17*falloff(delta,2.*width))/(1.+25.*max(height,0.));
      }
      float contact(){
        vec2 p=world.xz;
        vec2 base=max(abs(vec2(abs(p.x)-.55,p.y))-vec2(.085,.075),0.);
        float ao=.32*falloff(base,.015)+.17*falloff(base,.09);
        for(int i=0;i<4;i++){
          vec2 delta=p-boxes[i].xz;
          float height=max(0.,boxes[i].y-.032);
          ao+=proximity(delta,height,.036);
        }
        float armAO=0.;
        for(int i=0;i<14;i++){
          vec3 tip=contacts[i];
          float width=(i==5 || i==6 || i>=12) ? .024 : .05;
          armAO=max(armAO,proximity(p-tip.xz,tip.y,width));
        }
        ao+=armAO;
        return max(.2,1.-ao);
      }
      // Convert modeled light and cast shadows to ink coverage.
      // Coordinates stay fixed on the printed page as the arms move.
      float printInk(float shade,vec2 px){
        float grit=hash(floor(px));
        float fiber=noise(px*.21)-.5;
        float toner=shade+.53*(grit-.5)+.29*fiber;
        return smoothstep(.42,.51,toner);
      }
      void main(){
        if(shadowPass){
          float height=smoothstep(.055,.22,world.y);
          gl_FragColor=vec4(world.y,vec2(1.-height,height)*((arm || block) ? .45 : 1.),1.);
          return;
        }
        vec2 px=gl_FragCoord.xy;
        vec3 n=normalize(surface);
        vec3 v=normalize(eye-world);
        if(dot(n,v)<0.)n=-n;
        float visible=visibility(n);
        if(arm || block)visible=mix(1.,visible,.45);
        float shade;
        if(tabletop){
          vec2 p=world.xz;
          float tear=.19*(noise(p*6.)-.5)+.115*(noise(p*22.)-.5)+.08*(noise(p*80.)-.5);
          float d=length(vec2(p.x/.73,(p.y-.07+p.x*.11)/.39))+tear;
          if(d>1.18)discard;
          float edge=1.-smoothstep(.78,1.16,d);
          if(edge<hash(floor(px)))discard;
          shade=.09+1.25*(1.-visible*contact());
          shade+=.22*smoothstep(.72,1.,d);
        }else{
          float key=max(0.,dot(n,normalize(vec3(-.38,1.,-.32))));
          float rim=pow(1.-dot(n,v),3.);
          shade=1.-key*visible*inkLight-.46*rim;
          // Reserve white ink gaps along the bevels between stacked cubes.
          if(block){
            if(abs(n.y)>.4 && abs(n.y)<.9)shade=.04;
            else if(abs(n.y)<.4)shade=.93-.42*inkLight*visible;
            else shade=.68-.42*inkLight*visible;
          }
        }
        float ink=printInk(shade,px);
        gl_FragColor=vec4(vec3(1.-.96*ink),1.);
      }
`));
    gl.linkProgram(program);
    if(!gl.getProgramParameter(program,gl.LINK_STATUS))throw Error(gl.getProgramInfoLog(program));
  }catch(error){console.warn(error);fallback();return;}
  gl.useProgram(program);
  gl.enable(gl.DEPTH_TEST);
  const position=gl.getAttribLocation(program,'position');
  const normal=gl.getAttribLocation(program,'normal');
  gl.enableVertexAttribArray(position);
  gl.enableVertexAttribArray(normal);
  const uniforms={};
  for(const name of ['model','viewProjection','eye','shadowPass','inkLight','arm','block','tabletop','contacts','boxes']){
    uniforms[name]=gl.getUniformLocation(program,name);
  }

  const resolution=1024;
  const shadowMap=gl.createTexture();
  gl.bindTexture(gl.TEXTURE_2D,shadowMap);
  gl.texImage2D(gl.TEXTURE_2D,0,gl.RGBA,resolution,resolution,0,gl.RGBA,gl.UNSIGNED_BYTE,null);
  gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MIN_FILTER,gl.LINEAR_MIPMAP_LINEAR);
  gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_WRAP_S,gl.CLAMP_TO_EDGE);
  gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_WRAP_T,gl.CLAMP_TO_EDGE);
  const depth=gl.createRenderbuffer();
  gl.bindRenderbuffer(gl.RENDERBUFFER,depth);
  gl.renderbufferStorage(gl.RENDERBUFFER,gl.DEPTH_COMPONENT16,resolution,resolution);
  const shadowTarget=gl.createFramebuffer();
  gl.bindFramebuffer(gl.FRAMEBUFFER,shadowTarget);
  gl.framebufferTexture2D(gl.FRAMEBUFFER,gl.COLOR_ATTACHMENT0,gl.TEXTURE_2D,shadowMap,0);
  gl.framebufferRenderbuffer(gl.FRAMEBUFFER,gl.DEPTH_ATTACHMENT,gl.RENDERBUFFER,depth);
  if(gl.checkFramebufferStatus(gl.FRAMEBUFFER)!==gl.FRAMEBUFFER_COMPLETE){fallback();return;}
  gl.bindFramebuffer(gl.FRAMEBUFFER,null);
  // Bind a separate complete texture during the shadow pass to avoid feedback.
  const empty=gl.createTexture();
  gl.bindTexture(gl.TEXTURE_2D,empty);
  gl.texImage2D(gl.TEXTURE_2D,0,gl.RGBA,1,1,0,gl.RGBA,gl.UNSIGNED_BYTE,null);

  const workcell=window.RESEARCH_WORKCELL;
  const idle=window.RESEARCH_IDLE;
  function mesh({v,i},inkLight,benchPart=false){
    const vertices=[];
    for(let j=0;j<v.length;j+=3)vertices.push(v.slice(j,j+3));
    const adjacent=vertices.map(()=>[]);
    const faces=[];
    for(let k=0;k<i.length;k+=3){
      const ids=i.slice(k,k+3);
      const [a,b,c]=ids.map(j=>vertices[j]);
      if(benchPart && Math.min(a[1],b[1],c[1])<-.06)continue;
      const n=unit(cross(sub(b,a),sub(c,a)));
      faces.push({ids,n});
      ids.forEach(j=>adjacent[j].push(n));
    }
    // Smooth the cylinders without rounding off machined corners.
    const data=[];
    for(const {ids,n} of faces)for(const j of ids){
      const smooth=adjacent[j].filter(other=>dot(n,other)>.74);
      data.push(...vertices[j],...unit(smooth.reduce(add,[0,0,0])));
    }
    const buffer=gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER,buffer);
    gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(data),gl.STATIC_DRAW);
    return {buffer,count:data.length/6,inkLight};
  }
  const visuals=model.meshes.map(m=>({
    node:m.node,...mesh(m,m.white ? .94 : .51)
  }));
  // Average the lowest centimeter of each moving link to avoid flicker
  // when adjacent vertices trade places as the arm rotates.
  const contactLinks=[2,3,4,5,6,7,10].map(node=>({
    node, vertices:model.meshes.filter(m=>m.node===node).flatMap(m=>m.v)
  }));
  function linkContact(m,v){
    let low=Infinity,x=0,z=0,count=0;
    const height=j=>m[1]*v[j]+m[5]*v[j+1]+m[9]*v[j+2]+m[13];
    for(let j=0;j<v.length;j+=3)low=Math.min(low,height(j));
    for(let j=0;j<v.length;j+=3){
      const weight=Math.max(0,low+.01-height(j));
      x+=weight*(m[0]*v[j]+m[4]*v[j+1]+m[8]*v[j+2]+m[12]);
      z+=weight*(m[2]*v[j]+m[6]*v[j+1]+m[10]*v[j+2]+m[14]);
      count+=weight;
    }
    return [x/count,low,z/count];
  }
  // Extend the receiving plane beyond the scan instead of drawing a table rim.
  const scanPlane=new workcell.Geometry();
  scanPlane.face([[-1,0,-.7],[-1,0,.7],[1,0,.7],[1,0,-.7]]);
  const bench=[
    mesh(scanPlane,1,true),
    mesh(workcell.hardware,.63,true)
  ];
  const blocks=[.65,.92,.60,.84].map(value=>mesh(idle.boxGeometry,value));

  function draw(commands,shadow){
    gl.bindFramebuffer(gl.FRAMEBUFFER,shadow?shadowTarget:null);
    gl.bindTexture(gl.TEXTURE_2D,shadow?empty:shadowMap);
    if(!shadow)gl.generateMipmap(gl.TEXTURE_2D);
    gl.viewport(0,0,shadow?resolution:canvas.width,shadow?resolution:canvas.height);
    gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
    gl.uniform1i(uniforms.shadowPass,shadow);
    for(const [mesh,m] of commands){
      if(shadow && mesh===bench[0])continue;
      gl.bindBuffer(gl.ARRAY_BUFFER,mesh.buffer);
      gl.vertexAttribPointer(position,3,gl.FLOAT,false,24,0);
      gl.vertexAttribPointer(normal,3,gl.FLOAT,false,24,12);
      gl.uniformMatrix4fv(uniforms.model,false,m);
      gl.uniform1f(uniforms.inkLight,mesh.inkLight);
      gl.uniform1i(uniforms.arm,mesh.node!==undefined);
      gl.uniform1i(uniforms.block,blocks.includes(mesh));
      gl.uniform1i(uniforms.tabletop,mesh===bench[0]);
      gl.drawArrays(gl.TRIANGLES,0,mesh.count);
    }
  }
  let width=0,height=0,vp;
  const camera={yaw:.055,pitch:.8,distance:2.45};
  const status=document.querySelector('#collection-status');
  let paused=matchMedia('(prefers-reduced-motion: reduce)').matches;
  let animation=window.RESEARCH_INTERACTION.createTower({reducedMotion:paused,intro:true});
  let entering=!paused;
  canvas.inert=entering;
  function finishEntrance(){
    entering=false;
    canvas.inert=false;
    last=0;
    figure.classList.add('tower-ready');
  }
  let drag=null,keyboardId=3;
  let phaseMessage='';
  function viewProjection(aspect){
    const target=[0,.12,.065];
    const eye=add(target,[Math.sin(camera.yaw)*Math.cos(camera.pitch)*camera.distance,Math.sin(camera.pitch)*camera.distance,Math.cos(camera.yaw)*Math.cos(camera.pitch)*camera.distance]);
    gl.uniform3fv(uniforms.eye,eye);
    const z=unit(sub(eye,target)),x=unit(cross([0,1,0],z)),y=cross(z,x);
    const view=[x[0],y[0],z[0],0,x[1],y[1],z[1],0,x[2],y[2],z[2],0,-dot(x,eye),-dot(y,eye),-dot(z,eye),1];
    const f=Math.min(4.05,2.82*aspect),near=.1,far=12;

    return multiply([f/aspect,0,0,0,0,f,0,0,0,0,(far+near)/(near-far),-1,0,0,2*far*near/(near-far),0],view);
  }
  function project(p){const w=vp[3]*p[0]+vp[7]*p[1]+vp[11]*p[2]+vp[15];return [(vp[0]*p[0]+vp[4]*p[1]+vp[8]*p[2]+vp[12])/w*width/2+width/2,height/2-(vp[1]*p[0]+vp[5]*p[1]+vp[9]*p[2]+vp[13])/w*height/2,w];}
  function pointerRay(event){const r=canvas.getBoundingClientRect();return window.RESEARCH_INTERACTION.ray(vp,(event.clientX-r.left)/r.width*2-1,1-(event.clientY-r.top)/r.height*2);}
  function pick(event){
    if(entering||!vp)return null;const ray=pointerRay(event),state=animation.snapshot(),candidates=[];if(!ray)return null;
    const props=state.idleProps,local=canvas.getBoundingClientRect(),screen=[event.clientX-local.left,event.clientY-local.top];
    if(props.active==='boxes')props.boxes.forEach((p,id)=>{
      if(p[1]<0)return;const yaw=props.boxAngles[id],c=Math.cos(yaw),sn=Math.sin(yaw),delta=sub(ray.origin,p),o=[delta[0]*c-delta[2]*sn,delta[1],delta[0]*sn+delta[2]*c],v=[ray.direction[0]*c-ray.direction[2]*sn,ray.direction[1],ray.direction[0]*sn+ray.direction[2]*c];let near=-Infinity,far=Infinity;
      for(let i=0;i<3;i++){if(Math.abs(v[i])<1e-9){if(Math.abs(o[i])>idle.boxSize/2){far=-Infinity;break;}}else{const a=(-idle.boxSize/2-o[i])/v[i],b=(idle.boxSize/2-o[i])/v[i];near=Math.max(near,Math.min(a,b));far=Math.min(far,Math.max(a,b));}}
      const center=project(p),pixels=Math.hypot(center[0]-screen[0],center[1]-screen[1]);if(far>=Math.max(0,near)||pixels<18)candidates.push({type:'block',id,position:p,distance:far>=Math.max(0,near)?Math.max(0,near):100+pixels});
    });
    return candidates.sort((a,b)=>a.distance-b.distance)[0]||null;
  }
  function finishDrag(){if(!drag)return;const id=drag.pointerId;drag=null;animation.release();canvas.classList.remove('is-dragging');canvas.style.cursor='grab';if(id!==null&&canvas.hasPointerCapture?.(id))canvas.releasePointerCapture(id);render();schedule();}
  canvas.style.touchAction='none';
  canvas.addEventListener('pointerdown',event=>{
    if(event.button!==0||drag)return;const hit=pick(event);if(!hit||!animation.grab(hit.id))return;
    const onPlane=window.RESEARCH_INTERACTION.plane(pointerRay(event),hit.position[1]);if(!onPlane){animation.release();return;}
    figure.classList.add('has-played');
    drag={pointerId:event.pointerId,type:hit.type,id:hit.id,planeY:hit.position[1],offset:sub(hit.position,onPlane)};canvas.setPointerCapture(event.pointerId);canvas.style.cursor='grabbing';canvas.classList.add('is-dragging','pointer-focus');canvas.focus({preventScroll:true});event.preventDefault();render();schedule();
  });
  canvas.addEventListener('pointermove',event=>{
    if(drag){if(drag.pointerId!==event.pointerId)return;const p=window.RESEARCH_INTERACTION.plane(pointerRay(event),drag.planeY);if(p){animation.move(add(p,drag.offset));if(paused)render();else schedule();}event.preventDefault();}
    else {canvas.style.cursor=pick(event)?'grab':'default';}
  });
  canvas.addEventListener('pointerup',finishDrag);canvas.addEventListener('pointercancel',finishDrag);canvas.addEventListener('lostpointercapture',finishDrag);
  canvas.addEventListener('pointerleave',()=>{if(!drag){canvas.style.cursor='default';}});
  window.addEventListener('blur',finishDrag);
  canvas.addEventListener('keydown',event=>{
    if(entering)return;
    canvas.classList.remove('pointer-focus');
    const state=animation.snapshot();if(state.idleProps.active!=='boxes')return;
    if(/^[1-4]$/.test(event.key)){if(drag)finishDrag();keyboardId=Number(event.key)-1;render();event.preventDefault();return;}
    if(event.key==='Escape'){finishDrag();event.preventDefault();return;}
    const offsets={ArrowLeft:[-.02,0,0],ArrowRight:[.02,0,0],ArrowUp:[0,0,-.02],ArrowDown:[0,0,.02]};
    if(event.key==='Enter'||event.key===' '){if(drag)finishDrag();else if(animation.grab(keyboardId))drag={pointerId:null,type:'block',id:keyboardId};event.preventDefault();}
    else if(offsets[event.key]){if(!drag&&animation.grab(keyboardId))drag={pointerId:null,type:'block',id:keyboardId};if(drag){animation.move(add(animation.snapshot().idleProps.boxes[keyboardId],offsets[event.key]));event.preventDefault();}}
    if(drag)figure.classList.add('has-played');
    render();schedule();
  });
  let last=0,request=null,visible=true;
  function announce(state){if(state.status!==phaseMessage){phaseMessage=state.status;status.textContent=phaseMessage;}}
  function render(){
    if(!width||gl.isContextLost())return;

    const state=animation.snapshot();announce(state);
    vp=viewProjection(width/height);
    gl.viewport(0,0,canvas.width,canvas.height);gl.clearColor(0,0,0,0);
    gl.uniformMatrix4fv(uniforms.viewProjection,false,vp);
    const world=transform([0,0,0]);
    const contacts=[];
    const commands=bench.map(mesh=>[mesh,world]);
    arms.forEach((arm,i)=>{
      const hand=state.positions[i],basis=workcell.graspBasis(arm.side,hand);
      arm.q=solve(arm.side,arm.q,hand,basis);
      const current=forward(arm.side,arm.q,.037*(1-state.closed[i])+(state.gripGaps?.[i]??.026)*state.closed[i]);
      for(const {node,vertices} of contactLinks)contacts.push(...linkContact(current.matrices[node],vertices));
      visuals.forEach(visual=>commands.push([visual,current.matrices[visual.node]]));
    });
    const props=state.idleProps;
    const positions=props.boxes;
    positions.forEach((p,i)=>{
      if(!p)return;
      const orientation=multiply(rotation([0,1,0],props.boxAngles[i]),rotation([1,0,0],props.boxTilts?.[i]||0));
      commands.push([blocks[i],multiply(transform(p),orientation)]);
    });
    gl.uniform3fv(uniforms.boxes,positions.flatMap(p=>p||[2,2,2]));
    gl.uniform3fv(uniforms.contacts,contacts);
    draw(commands,true);
    draw(commands,false);
  }
  function resize(){
    const bounds=canvas.getBoundingClientRect();width=bounds.width;height=bounds.height;
    const dpr=Math.min(3,Math.max(1,1600/width,devicePixelRatio||1));canvas.width=Math.round(width*dpr);canvas.height=Math.round(height*dpr);render();
  }
  function settleArms(){
    const state=animation.snapshot();
    arms.forEach((arm,i)=>{arm.q=solve(arm.side,arm.q,state.positions[i],workcell.graspBasis(arm.side,state.positions[i]),160);});
  }
  matchMedia('(prefers-reduced-motion: reduce)').addEventListener('change',event=>{
    if(event.matches&&entering){
      animation=window.RESEARCH_INTERACTION.createTower({reducedMotion:true});
      finishEntrance();
    }
    finishDrag();paused=event.matches;animation.setReducedMotion(paused);last=0;if(paused)settleArms();render();if(!paused)schedule();
  });
  function tick(stamp){
    request=null;const dt=last?Math.min(.08,(stamp-last)/1000):0;
    last=stamp;
    if(paused||!visible||document.hidden)return;
    animation.step(dt);
    if(entering&&!animation.moving)finishEntrance();
    render();
    schedule();
  }
  function schedule(){
    if(!animation.moving){last=0;return;}
    if(request===null&&!paused&&visible&&!document.hidden)request=requestAnimationFrame(tick);
  }
  document.addEventListener('visibilitychange',()=>{if(document.hidden)finishDrag();last=0;schedule();});
  new IntersectionObserver(entries=>{visible=entries[0].isIntersecting;last=0;schedule();}).observe(canvas);
  canvas.addEventListener('webglcontextlost',event=>{event.preventDefault();paused=true;fallback();});
  settleArms();
  try{new ResizeObserver(resize).observe(canvas);resize();figure.classList.add('scene-ready');
    if(entering)schedule();
    else finishEntrance();}
  catch(error){console.warn('Scene unavailable:',error);fallback();}
})();
