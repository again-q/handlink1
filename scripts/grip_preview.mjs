// Offline geometry test + standalone viewer. No service or controller required.
import * as THREE from '../handlink/static/three.module.js';
import {readFileSync,writeFileSync} from 'node:fs';
import assert from 'node:assert/strict';
import vm from 'node:vm';
const file = path => new URL('../'+path,import.meta.url);
const src=readFileSync(file('handlink/armview.py'),'utf8');
function part(start,end){const i=src.indexOf(start),j=src.indexOf(end,i);assert(i>=0&&j>i);return src.slice(i,j)}
const code=part('const MAT = {','// ---------------------------------------------------------------- 工位')+part('const fingerChains = [];','// ---------------------------------------------------------------- 碰撞代理')+`
const $=id=>document.getElementById(id), PAD={penLine:{visible:false}},handCurl=[1,1,1,1,1];
const hand=buildHand(),linkMeshes={6:hand};updateHand();`;
assert(!/fetch\(|apiFetch|jpost|WebSocket|XMLHttpRequest/i.test(code));
const ui={gripView:{value:'thumb'},gripViewTilt:{}};
const scope=vm.createContext({THREE,document:{getElementById:id=>ui[id]}});
const run=s=>vm.runInContext(s,scope);run(code);
for(const [mode,sign] of [['thumb',-1],['little',1],['axial',0]]){
 ui.gripView.value=mode;run('updateHand()');
 const p=run('penHeld');assert(p.visible);assert.equal(run('PAD.penLine.visible'),!sign);
 const v=new THREE.Vector3(0,0,1).applyQuaternion(p.quaternion);
 assert(v.distanceTo(new THREE.Vector3(sign,0,sign?0:1))<1e-8);
 if(sign)assert(p.position.clone().addScaledVector(v,.070).distanceTo(new THREE.Vector3(0,-.023,.102))<1e-8);
 assert.match(ui.gripViewTilt.textContent,sign?/90\.0°/:/180\.0°/);
}
assert.match(part('<select id="gripView"','</select>'), /^<select[^>]+>\s*<option value="little">/);
ui.gripView.value='little';run('hand.rotation.y=Math.PI/2;updateHand()');assert.match(ui.gripViewTilt.textContent,/ 0\.0°/);
const pos=run('hand.updateMatrixWorld(true);fingerChains.map(f=>f.j2.children.at(-1).getWorldPosition(new THREE.Vector3()))');
assert(pos[0].z>pos[3].z && pos[4].z>pos[0].z);
assert(run('penHeld.localToWorld(new THREE.Vector3(0,0,.178)).z') < pos[3].z);
ui.gripView.value='thumb';run('updateHand()');assert.match(ui.gripViewTilt.textContent,/180\.0°/);
run('handCurl.fill(0);updateHand()');assert(!run('penHeld.visible'));assert(!run('PAD.penLine.visible'));
const lib=readFileSync(file('handlink/static/three.module.js')).toString('base64');
const html=`<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><meta http-equiv="Content-Security-Policy" content="default-src 'none'; script-src 'unsafe-inline' data:; style-src 'unsafe-inline'; connect-src 'none'"><title>LG-603 · 拳握对照</title>
<style>body{margin:0;background:#101b26;color:#e3edf4;font:16px/1.6 system-ui;text-align:center}main{padding:3vh 4vw}small{color:#6ed9c7;letter-spacing:2px}h1{margin:.3em 0;font-size:26px}canvas{width:100%;height:56vh;touch-action:none;cursor:grab;display:block}select,button{background:#213749;color:white;border:1px solid #45657b;border-radius:8px;padding:9px;margin:4px;font:inherit}p{color:#acc4d6;font-size:14px}#gripViewTilt{color:#73e3cf}</style>
<main><small>LG-603　/　离线模型</small><h1>拳握毛笔 · 方向对照</h1>${part('<select id="gripView"','</select>')}</select><button id="flip">从另一侧看</button><button id="reset">复位视角</button><canvas id="view"></canvas><div id="gripViewTilt"></div><p>拖动画面旋转视角 · 示例手腕水平，非实机姿态<br>不连接设备，不保存标定。角度相对示例基座，不随视角改变。</p></main>
<script type="module">import * as THREE from 'data:text/javascript;base64,${lib}';
${code}
const canvas=$('view'), renderer=new THREE.WebGLRenderer({canvas,antialias:true,alpha:true});renderer.setPixelRatio(Math.min(devicePixelRatio,2));
const scene=new THREE.Scene(),camera=new THREE.PerspectiveCamera(32,1,.001,5),pivot=new THREE.Group();
scene.add(new THREE.HemisphereLight(0xffffff,0x91aacc,1.8));const light=new THREE.DirectionalLight(0xfff4d7,3);light.position.set(2,-3,4);scene.add(light,pivot);
hand.rotation.y=Math.PI/2;hand.position.x=-.086;pivot.add(hand);
let yaw=-.38,pitch=.18;function draw(){updateHand();const w=canvas.clientWidth,h=canvas.clientHeight;renderer.setSize(w,h,false);camera.aspect=w/h;camera.updateProjectionMatrix();camera.position.set(0,-.47/Math.min(1,w/h),0);camera.up.set(0,0,1);camera.lookAt(0,0,0);pivot.rotation.set(pitch,0,yaw,'XZY');renderer.render(scene,camera)}
$('gripView').onchange=draw;$('flip').onclick=()=>{yaw+=Math.PI;draw()};$('reset').onclick=()=>{yaw=-.38;pitch=.18;draw()};canvas.onpointerdown=e=>canvas.setPointerCapture(e.pointerId);canvas.onpointermove=e=>{if(canvas.hasPointerCapture(e.pointerId)){yaw+=e.movementX*.012;pitch=Math.max(-1.55,Math.min(1.55,pitch+e.movementY*.012));draw()}};window.onresize=draw;draw();</script></html>`;
new vm.SourceTextModule(html.split('<script type="module">')[1].split('</script>')[0]);
new vm.SourceTextModule(part('<script type="module">','</script>').split('>\n').slice(1).join('>\n'));
writeFileSync(file('docs/LG603-拳握离线预览.html'),html);console.log('PASS: three orientations, pivot, flange rotation, open hand, overlay, module syntax');