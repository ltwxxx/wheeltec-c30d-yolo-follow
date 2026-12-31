"""Check the merged driving page against a fake clock, camera and control API."""
from html.parser import HTMLParser
import shutil
import subprocess

from jinja2 import Environment, FileSystemLoader, StrictUndefined
import pytest

from runtime_paths import TEMPLATES_DIR


class Page(HTMLParser):
    def __init__(self):
        super().__init__()
        self.ids = {}

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if 'id' in attrs:
            assert attrs['id'] not in self.ids
            self.ids[attrs['id']] = attrs


def test_direct_view_uses_shared_navigation_and_persistent_stop():
    env = Environment(loader=FileSystemLoader(TEMPLATES_DIR), undefined=StrictUndefined, autoescape=True)
    html = env.get_template('direct.html').render()
    page = Page()
    page.feed(html)
    assert {'theme', 'arm', 'camera', 'speed', 'release', 'stop', 'i-direct'} <= page.ids.keys()
    assert 'disabled' in page.ids['arm']
    assert not {'disabled', 'hidden'} & page.ids['stop'].keys()
    assert page.ids['stop']['aria-keyshortcuts'] == 'Escape'
    assert 'href="/direct" aria-current="page"' in html
    assert 'href="/teleop"' in html and 'href="/lab"' in html
    assert '192.168.' not in html and '<iframe' not in html
    viewer = env.get_template('teleop.html')
    assert 'href="/direct"' not in viewer.render(video_timeout_ms=350)
    assert 'href="/direct"' in viewer.render(video_timeout_ms=350, request={'headers': {'X-Wheeltec-Direct': '1'}})


@pytest.mark.skipif(not shutil.which('node'), reason='Node.js required to exercise browser callbacks')
def test_direct_key_release_asynchronous_stop_and_watchdog():
    harness = r"""
const assert = require('node:assert/strict');
const vm = require('node:vm');
const callbacks = {}, timers = {}, nodes = {}, calls = [], beacons = [];
const frames = [], requests = [];
const button = () => ({
  dataset:{}, classList:{toggle(){}}, setAttribute(){}, setPointerCapture(){}, replaceChildren(){},
  getContext(){return {drawImage(image){frames.push(image.id)}}},
  addEventListener(name,fn){this[name]=fn}
});
const pad = ['W','A','S','D'].map(key=>({...button(),dataset:{key}}));
let time=0, finish=null, hold=false;
let id='one', age='30', fail=false, finishDecode;
const state = {can_arm:true, motion:{mode:'idle',lease_held:false,logs:[]},
               sensor:{camera_stream:{available:true,age_ms:70,rate_hz:8}}};
const env = vm.createContext({
  AbortSignal, AbortController, Blob, performance:{now:()=>time},
  createImageBitmap:async blob=>{
    if (blob.id==='delayed') await new Promise(resolve=>finishDecode=resolve);
    if (blob.id==='broken') throw Error('corrupt image');
    return {id:blob.id, width:320, height:240, close(){}};
  },
  navigator:{sendBeacon(path,body){beacons.push(path);return true}},
  document:{
    getElementById(id){return nodes[id] ||= button()},
    querySelectorAll:selector=>selector==='[data-key]'?pad:[],
    hidden:false, hasFocus:()=>true, addEventListener(name,fn){callbacks[name]=fn}
  },
  window:{addEventListener(name,fn){callbacks[name]=fn}},
  setInterval(fn,ms){timers[ms]=fn}, clearTimeout(){},
  setTimeout(fn,ms){if(ms<=160)timers.nextFrame=fn;if(ms===300)timers.backup=fn},
  fetch:async(path,options)=>{
    if(path.includes('camera.jpg')){
      requests.push([path,options.signal]);
      if(fail) throw Error('offline');
      return {ok:true,headers:{get:key=>key==='X-Wheeltec-Frame'?id:age},blob:async()=>({id})};
    }
    if(options.method==='POST'){
      calls.push([path,JSON.parse(options.body)]);
      if (hold) await new Promise(resolve=>finish=resolve);
    }
    return {ok:true,blob:async()=>({}),json:async()=>path.endsWith('state')?state:{ok:true,owner:'mock'}};
  }
});
const tick=()=>new Promise(resolve=>setImmediate(resolve));
const down=code=>callbacks.keydown({code,target:{},preventDefault(){}});
const up=code=>callbacks.keyup({code});
function checkVector(f,t){
  const [path,v]=calls.at(-1);
  assert.equal(path,'/direct/api/manual');
  assert.deepEqual([v.forward_mps,v.turn_rad_s,v.owner],[f,t,'mock']);
}
(async()=>{
  vm.runInContext(require('node:fs').readFileSync(0,'utf8'),env);
  await tick(); await timers.nextFrame(); timers[110]();
  assert.equal(nodes.arm.disabled,false);
  assert.deepEqual(frames,['one']);
  assert.match(requests[0][0],/quality=low/);
  down('KeyW'); callbacks.blur(); await timers[600]();
  assert.equal(calls.length,0); assert.equal(beacons.length,0);
  await nodes.arm.onclick();
  assert.equal(calls[0][0],'/direct/api/arm');
  down('KeyW');await tick();checkVector(.25,0);
  down('KeyD');await tick();checkVector(.25,-2.5);
  up('KeyW');await tick();checkVector(0,-4);
  up('KeyD');await tick();checkVector(0,0);
  hold=true;
  pad[2].onpointerdown({pointerId:7,button:0,preventDefault(){}});checkVector(-.25,0);
  pad[2].pointercancel({pointerId:7});
  hold=false;finish();await tick();checkVector(0,0);
  // Repeated bytes and a fresh status poll cannot keep a frozen image alive.
  time=600;await timers[480]();await timers.nextFrame();
  time=821;timers[110]();await tick();
  assert.deepEqual(beacons,['/direct/api/release']);
  assert.equal(pad[0].disabled,true);
  assert.equal(nodes.camera.hidden,true);
  assert.deepEqual(frames,['one']);
  const before=calls.length;
  down('KeyW');await timers[600]();assert.equal(calls.length,before);
  id='stale';age='751';await timers.nextFrame();
  age='invalid';await timers.nextFrame();
  age='10';id='broken';await timers.nextFrame();
  id='delayed';let late=timers.nextFrame();await tick();
  time+=801;finishDecode();await late;
  fail=true;await timers.nextFrame();fail=false;
  assert.deepEqual(frames,['one']);
  // A good JPEG can be displayed during a delayed sensor update, never used to drive.
  state.sensor.camera_stream.available=false;await timers[480]();
  id='two';await timers.nextFrame();timers[110]();
  assert.deepEqual(frames,['one','two']);
  assert.equal(nodes.camera.hidden,false);
  assert.equal(nodes.arm.disabled,true);
  state.sensor.camera_stream.available=true;await timers[480]();
  assert.equal(nodes.arm.disabled,false);
  id='delayed';late=timers.nextFrame();await tick();
  env.document.hidden=true;callbacks.visibilitychange();
  assert.equal(requests.at(-1)[1].aborted,true);
  assert.equal(nodes.camera.hidden,true);
  env.document.hidden=false;id='three';age=null;callbacks.visibilitychange();await tick();
  await timers.nextFrame(); // A headerless hub may need the first status response.
  finishDecode();await late;await tick();
  assert.deepEqual(frames,['one','two','three']);
  callbacks['console-depart']();assert.equal(nodes.camera.hidden,true);
  const count=requests.length;await timers.nextFrame();assert.equal(requests.length,count);
  id='four';age='25';callbacks['console-resume']();await tick();
  assert.deepEqual(frames,['one','two','three','four']);
  for(let i=0;i<26;i++){time+=120;id='fast'+i;await timers[480]();await timers.nextFrame();}
  assert.match(requests.at(-1)[0],/quality=medium/);
  fail=true;await timers.nextFrame();fail=false;await timers.nextFrame();
  assert.match(requests.at(-1)[0],/quality=low/);
  time+=120;id='delayed';late=timers.nextFrame();await tick();
  time+=300;id='recovery';const fallback=timers.backup();
  const pendingCount=requests.length;
  await timers.backup();assert.equal(requests.length,pendingCount);
  await fallback;
  assert.match(requests.at(-1)[0],/quality=low&retry=1/);
  finishDecode();await late;
  assert.equal(frames.at(-1),'recovery'); // Late decode cannot overwrite a newer frame.
  down('Escape');await tick();assert.equal(calls.at(-1)[0],'/direct/api/estop');
})().catch(e=>{console.error(e);process.exitCode=1});
"""
    script = (TEMPLATES_DIR / 'direct.js').read_text(encoding='utf-8')
    subprocess.run(['node', '-e', harness], input=script, encoding='utf-8', check=True, timeout=10)
