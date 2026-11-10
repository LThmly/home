/* Research workbench geometry and shared arm poses. */
(() => {
  'use strict';
  const add=(a,b)=>a.map((v,i)=>v+b[i]);
  const sub=(a,b)=>a.map((v,i)=>v-b[i]);
  const scale=(a,s)=>a.map(v=>v*s);
  const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
  const unit=a=>scale(a,1/(Math.hypot(...a)||1));
  const ease=t=>{t=Math.max(0,Math.min(1,t));return t*t*t*(t*(t*6-15)+10);};
  const mix=(a,b,t)=>add(a,scale(sub(b,a),ease(t)));
  const arc=(a,b,t,height=.10)=>add(mix(a,b,t),[0,height*Math.sin(Math.PI*ease(t)),0]);
  class Geometry {
    constructor(){this.v=[];this.i=[];}
    face(points){const start=this.v.length/3;points.forEach(p=>this.v.push(...p));for(let j=1;j<points.length-1;j++)this.i.push(start,start+j,start+j+1);}
    box(p,s){
      const v=[];for(let j=0;j<8;j++)v.push(add(p,[j&1?s[0]/2:-s[0]/2,j&2?s[1]/2:-s[1]/2,j&4?s[2]/2:-s[2]/2]));
      [[0,4,6,2],[1,3,7,5],[0,1,5,4],[2,6,7,3],[0,2,3,1],[4,5,7,6]].forEach(f=>this.face(f.map(i=>v[i])));return this;
    }
    cylinder(a,b,r1,r2=r1,sides=16){
      const axis=unit(sub(b,a)),u=unit(cross(axis,Math.abs(axis[1])>.9?[1,0,0]:[0,1,0])),v=cross(axis,u);
      const ring=[];for(let j=0;j<sides;j++)ring.push(add(scale(u,Math.cos(j*2*Math.PI/sides)),scale(v,Math.sin(j*2*Math.PI/sides))));
      const first=ring.map(p=>add(a,scale(p,r1))),last=ring.map(p=>add(b,scale(p,r2)));
      this.face([...first].reverse());this.face(last);
      for(let j=0;j<sides;j++){const k=(j+1)%sides;this.face([first[j],first[k],last[k],last[j]]);}return this;
    }
    sphere(p,r){
      const at=(a,b)=>add(p,[r*Math.sin(a)*Math.cos(b),r*Math.cos(a),r*Math.sin(a)*Math.sin(b)]);
      for(let a=0;a<8;a++)for(let b=0;b<12;b++)this.face([at(a*Math.PI/8,b*Math.PI/6),at((a+1)*Math.PI/8,b*Math.PI/6),at((a+1)*Math.PI/8,(b+1)*Math.PI/6),at(a*Math.PI/8,(b+1)*Math.PI/6)]);return this;
    }
    line(points,r=.003){for(let j=1;j<points.length;j++)this.cylinder(points[j-1],points[j],r,r,8);return this;}
  }
  const table=new Geometry(),hardware=new Geometry(),apparatus=new Geometry();
  table.box([0,-.026,.015],[1.50,.052,.96]);
  for(const x of [-.65,.65])for(const z of [-.36,.39]){
    table.box([x,-.28,z],[.04,.51,.04]);hardware.box([x,-.545,z],[.072,.02,.072]);
  }
  for(const z of [-.36,.39])table.box([0,-.15,z],[1.32,.035,.035]);
  for(const x of [-.65,.65])table.box([x,-.15,.015],[.035,.035,.78]);
  // Mount plates sit on the tabletop. The YAM root is at their 18 mm top face.
  for(const x of [-.55,.55]){
    hardware.box([x,.009,0],[.17,.018,.15]);
    for(const dx of [-.068,.068])for(const z of [-.055,.055])hardware.cylinder([x+dx,.018,z],[x+dx,.025,z],.007);
    apparatus.line([[x,.02,-.04],[x*.98,.022,-.27],[x*.90,.02,-.42],[x*.90,-.12,-.45]],.004);
  }
  const rest=[[-.26,.37,.07],[.26,.37,.07]];
  function graspBasis(side,p){
    const pitch=.75-.50*ease((p[1]-.02)/.29);
    const z=[-side*Math.cos(pitch),-Math.sin(pitch),0],x=[0,0,side];
    return [x,cross(z,x),z];
  }
  window.RESEARCH_WORKCELL={table,hardware,apparatus,rest,graspBasis,Geometry};
})();
