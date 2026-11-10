/* Run with node --test tests/workcell.test.cjs. No external dependencies. */
const fs=require('node:fs');
const path=require('node:path');
const vm=require('node:vm');
const test=require('node:test');
const assert=require('node:assert/strict');
const sandbox={window:{}};vm.createContext(sandbox);
for(const file of ['js/models/yam.js','js/yam-kinematics.js','js/workcell.js'])vm.runInContext(fs.readFileSync(path.join(__dirname,'..',file),'utf8'),sandbox);
const {RESEARCH_WORKCELL:scene,createYamKinematics,YAM_MODEL}=sandbox.window;
const ik=createYamKinematics(YAM_MODEL);
test('both arms start at the physical mount height on a table with a zero-height top',()=>{
  const maxTableY=Math.max(...scene.table.v.filter((_,i)=>i%3===1));assert(Math.abs(maxTableY)<1e-8);
  for(const side of [-1,1])assert.equal(ik.forward(side,[0,1,1,0,0,0]).matrices[0][13],.018);
});
