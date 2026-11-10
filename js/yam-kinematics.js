/* Six-axis YAM forward kinematics and damped least-squares IK. */
window.createYamKinematics = (model,baseSpacing=.55) => {

  const vec = {
    add: (a,b) => a.map((v,i)=>v+b[i]), sub:(a,b)=>a.map((v,i)=>v-b[i]),
    scale:(a,s)=>a.map(v=>v*s), dot:(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0),
    cross:(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],
    unit:a=>{const n=Math.hypot(...a)||1;return a.map(v=>v/n);}
  };
  const {add,sub,scale,dot,cross,unit}=vec;
  function multiply(a,b){const c=new Array(16).fill(0);for(let j=0;j<4;j++)for(let i=0;i<4;i++)for(let k=0;k<4;k++)c[j*4+i]+=a[k*4+i]*b[j*4+k];return c;}
  const point=(m,p)=>[m[0]*p[0]+m[4]*p[1]+m[8]*p[2]+m[12],m[1]*p[0]+m[5]*p[1]+m[9]*p[2]+m[13],m[2]*p[0]+m[6]*p[1]+m[10]*p[2]+m[14]];
  const direction=(m,p)=>[m[0]*p[0]+m[4]*p[1]+m[8]*p[2],m[1]*p[0]+m[5]*p[1]+m[9]*p[2],m[2]*p[0]+m[6]*p[1]+m[10]*p[2]];
  function transform(p,q=[1,0,0,0]){
    const d=Math.hypot(...q),[w,x,y,z]=q.map(v=>v/d);
    return [1-2*(y*y+z*z),2*(x*y+z*w),2*(x*z-y*w),0,2*(x*y-z*w),1-2*(x*x+z*z),2*(y*z+x*w),0,2*(x*z+y*w),2*(y*z-x*w),1-2*(x*x+y*y),0,...p,1];
  }
  function rotation(axis,angle){return transform([0,0,0],[Math.cos(angle/2),...scale(axis,Math.sin(angle/2))]);}
  const origins=model.nodes.map(n=>transform(n.p,n.q));
  const jointNodes=model.nodes.map((n,i)=>/^joint[1-6]$/.test(n.joint||'')?i:-1).filter(i=>i>=0);
  const limits=jointNodes.map(i=>model.nodes[i].limits);
  const toolNode=model.nodes.findIndex(n=>n.name==='link_6');
  // Center of the visual finger pads (relative to the wrist flange).
  const toolOffset=[0,-.0335,.1338];

  const root=(side)=>multiply(transform([side*baseSpacing,.018,0]),multiply(rotation([0,1,0],side===-1?0:Math.PI),rotation([1,0,0],-Math.PI/2)));
  function forward(side,q,gap=.024){
    const matrices=[],axes=[],pivots=[];
    model.nodes.forEach((node,i)=>{
      let m=multiply(node.parent<0?root(side):matrices[node.parent],origins[i]);
      if(node.joint){
        const j=jointNodes.indexOf(i);
        if(j>=0){axes[j]=direction(m,node.axis);pivots[j]=point(m,[0,0,0]);m=multiply(m,rotation(node.axis,q[j]));}
        else if(node.slide)m=multiply(m,transform(scale(node.axis,node.joint==='right_finger'?-gap:gap)));
      }
      matrices.push(m);
    });
    const tool=matrices[toolNode];
    return {matrices,axes,pivots,position:point(tool,toolOffset),tool};
  }
  function solveLinear(a,b){
    const m=a.map((row,i)=>[...row,b[i]]);
    for(let i=0;i<b.length;i++){
      let pivot=i;for(let j=i+1;j<b.length;j++)if(Math.abs(m[j][i])>Math.abs(m[pivot][i]))pivot=j;
      [m[i],m[pivot]]=[m[pivot],m[i]];const divisor=m[i][i]||1e-12;
      for(let k=i;k<=b.length;k++)m[i][k]/=divisor;
      for(let j=0;j<b.length;j++)if(j!==i){const f=m[j][i];for(let k=i;k<=b.length;k++)m[j][k]-=f*m[i][k];}
    }
    return m.map(row=>row[b.length]);
  }
  // Damped least-squares IK for all six revolute joints, including tool orientation.
  function solve(side,q,target,basis,iterations=14){
    for(let iteration=0;iteration<iterations;iteration++){
      const state=forward(side,q),error=sub(target,state.position);
      let orient=[0,0,0];for(let i=0;i<3;i++)orient=add(orient,scale(cross(state.tool.slice(i*4,i*4+3),basis[i]),.5));
      const e=[...error,...scale(orient,.24)];
      if(Math.hypot(...error)<.0004&&Math.hypot(...orient)<.004)break;
      const columns=state.axes.map((axis,i)=>[...cross(axis,sub(state.position,state.pivots[i])),...scale(axis,.24)]);
      const a=Array.from({length:6},(_,r)=>Array.from({length:6},(_,c)=>columns.reduce((s,column)=>s+column[r]*column[c],0)+(r===c?.00016:0)));
      const step=solveLinear(a,e);
      q=q.map((v,i)=>Math.max(limits[i][0]+.001,Math.min(limits[i][1]-.001,v+Math.max(-.22,Math.min(.22,dot(columns[i],step))))));
    }
    return q;
  }

  return {add,sub,scale,dot,cross,unit,multiply,point,transform,rotation,forward,solve,limits};
};
