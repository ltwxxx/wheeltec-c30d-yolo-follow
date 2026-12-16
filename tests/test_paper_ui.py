"""Run the actual paper page script with synthetic camera and dataset responses."""
import shutil
import subprocess

import pytest
from flask import Flask, render_template

from runtime_paths import TEMPLATES_DIR


def test_paper_workspace():
    app = Flask(__name__, template_folder=str(TEMPLATES_DIR))
    with app.app_context():
        page = render_template('paper.html')
    assert 'src="/stream.mjpg' not in page  # A hidden or review-only tab must not start the camera.
    node = shutil.which('node')
    if not node:
        pytest.skip('Node.js is needed to exercise the page handlers')
    harness = r"""
const assert = require('node:assert/strict');
const {runInNewContext} = require('node:vm');
const page = require('node:fs').readFileSync(0, 'utf8');
const script = page.split('<script>')[1].split('</script>')[0];
const events = {}, requests = [], strokes = [];
const ctx = {setTransform(){}, drawImage(){}, fillRect(){}, fillText(){},
             strokeRect(...args){strokes.push(args)}};
function element() {
  return {
    dataset:{}, classList:{toggle(){}}, naturalWidth:320, naturalHeight:240,
    setAttribute(k,v){this[k]=v}, removeAttribute(k){delete this[k]},
    querySelector(){return element()}, replaceChildren(){}, setPointerCapture(){},
    getContext(){return ctx}, getBoundingClientRect(){return {width:840,height:480,left:5,top:11}},
    async decode(){}
  };
}
const ui = Object.fromEntries(Array.from(page.matchAll(/\bid="([^"]+)"/g), m=>[m[1],element()]));
ui.filter.value = 'pending';
const document = {
  hidden:false, getElementById:id=>ui[id], createElement:element, querySelectorAll:()=>[],
  addEventListener(name,handler){events[name]=handler}
};
const model = {paper_only:true,width:512,height:384,sha256:'a'.repeat(64),threshold:.45};
const counts = {train:1,val:1,boxes:2,pending:0,backgrounds:0};
async function fetch(path, options) {
  requests.push(path);
  const responses = {
    '/status':{model,online:true,sequence:20,tracked_fps:30,
      tracks:[{id:1,source:'yolo',confidence:.9},{id:2,source:'motion'}]},
    '/dataset/status':{active:false,counts},
    '/dataset/item?state=approved&at=0':{item:{id:17,state:'approved',source:'yolo',version:3,
      width:320,height:240,split:'val',boxes:[[20,20,60,60]]}},
    '/dataset/17/predict':{model,detections:[{xyxy:[7,8,10,11],confidence:.82}]}
  };
  if (path === '/snapshot.jpg') return {ok:true,blob:async()=>new Blob(),
    headers:{get:key=>key==='X-Sequence' ? '18' : '[{"id":2,"source":"motion"}]'}};
  assert.ok(path in responses,path);
  return {ok:true,json:async()=>responses[path]};
}
const tick = () => new Promise(done=>setImmediate(done));
async function test() {
  runInNewContext(script, {
    window:{addEventListener(){}}, document, fetch, location:{search:'',hash:''}, URLSearchParams,
    URL, AbortSignal, performance, Image:element, setTimeout(){}, clearTimeout(){}
  });
  await tick();
  assert.match(ui.video.src,/^\/stream.mjpg/);
  assert.equal(ui.detected.textContent,1);
  assert.equal(ui.moving.textContent,1);
  assert.ok(!requests.some(p=>p.startsWith('/dataset/item')));
  await ui.toggle.onclick();
  assert.equal(ui.video.src,undefined);
  assert.equal(ui.detail.textContent,'#18');
  assert.equal(ui.detected.textContent,0);
  assert.equal(ui.moving.textContent,1);
  ui.toggle.onclick();
  await tick();
  assert.match(ui.video.src,/^\/stream.mjpg/);
  ui.reviewTab.onclick();
  await tick();
  assert.equal(ui.video.src,undefined);
  assert.match(ui.sampleInfo.textContent,/#17.*1 个框/);
  assert.deepEqual(strokes.at(-1),[20,20,40,40]);
  await ui.tryModel.onclick();
  assert.equal(ui.actions.hidden,true);
  assert.deepEqual(strokes.at(-1),[7,8,3,3]);
  await ui.tryModel.onclick();
  assert.equal(ui.actions.hidden,false);

  // 840x480 holds a 640x480 photo with 100px of margin on each side.
  const mouse = (x,y) => ({clientX:x,clientY:y,isPrimary:true,button:0});
  ui.editor.onpointerdown(mouse(50,31));
  ui.editor.onpointerup(mouse(165,91));
  assert.equal(ui.undo.disabled,true);
  ui.editor.onpointerdown(mouse(305,111));
  ui.editor.onpointerup(mouse(375,151));
  assert.deepEqual(strokes.at(-1),[100,50,35,20]);
  assert.match(ui.sampleInfo.textContent,/2 个框.*未保存/);
  ui.liveTab.onclick();
  ui.reviewTab.onclick();
  await tick();
  assert.match(ui.sampleInfo.textContent,/2 个框.*未保存/);
  ui.undo.onclick();
  assert.equal(ui.undo.disabled,true);
  assert.equal(requests.filter(p=>p.startsWith('/dataset/item')).length,1);
  ui.liveTab.onclick();
  document.hidden = true;
  events.visibilitychange();
  assert.equal(ui.video.src,undefined);
  document.hidden = false;
  events.visibilitychange();
  await tick();
  assert.match(ui.video.src,/^\/stream.mjpg/);
  assert.equal(ui.viewer.dataset.mode,'live');
  assert.ok(!requests.some(p=>p.endsWith('/review') || p.endsWith('/start')));
}
test().catch(err=>{console.error(err); process.exitCode=1});
"""
    subprocess.run([node, '-e', harness], input=page, encoding='utf-8', timeout=15, check=True)
