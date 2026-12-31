"""Run the gateway preview loop with a fake network and a monotonic clock."""
import shutil
import subprocess

from jinja2 import Environment, FileSystemLoader
import pytest

from runtime_paths import TEMPLATES_DIR
from teleop import VIDEO_TIMEOUT


@pytest.mark.skipif(not shutil.which('node'), reason='Requires Node.js')
def test_preview_slow_response_does_not_flash_or_overwrite_a_newer_exposure():
    page = Environment(loader=FileSystemLoader(TEMPLATES_DIR)).get_template('teleop.html').render(
        video_timeout_ms=round(VIDEO_TIMEOUT * 1000), pull_preview=True)
    script = page.split('<script>', 1)[1].split('</script>', 1)[0]
    harness = r"""
const assert = require('node:assert/strict'), vm = require('node:vm');
const nodes={}, draws=[], calls=[], listeners={};
let now=1000, next;
const element=()=>({dataset:{}, classList:{toggle(){}},
  getContext(){return {drawImage(frame){draws.push(frame.id)}}}});
const env=vm.createContext({
  window:{addEventListener(name,fn){listeners[name]=fn}},
  document:{hidden:false,getElementById:id=>nodes[id] ||= element(),querySelectorAll:()=>[],
            addEventListener(name,fn){listeners[name]=fn}},
  performance:{now:()=>now}, AbortController, AbortSignal,
  ResizeObserver:class{observe(){}}, setInterval(){}, clearTimeout(){},
  setTimeout(fn,ms){if(ms<=150)next=fn},
  createImageBitmap:async blob=>({id:blob.id,width:224,height:168,close(){}}),
  fetch(path,opts){
    assert.ok(!opts.method);
    return new Promise(resolve=>{
      if(path.startsWith('/teleop/frame.jpg')) calls.push({path,resolve,signal:opts.signal});
    });
  }
});
const run=src=>vm.runInContext(src,env);
const reply=async (call,id,stamp)=>{
  const headers=new Headers({'X-Frame-Id':id,'X-Stamp-Ns':String(stamp*1e6)});
  call.resolve({ok:true,status:200,headers,blob:async()=>({id})});
  await new Promise(setImmediate);
};
(async()=>{
  run(require('node:fs').readFileSync(0,'utf8'));
  assert.equal(calls.length,0);
  run("syncVideoClock(['a',1],1000);ensureVideo()");
  assert.match(calls[0].path,/preview=small&boot=a/);
  now=1150;next();next();run('ensureVideo(true)');
  assert.equal(calls.length,2);
  assert.match(calls[1].path,/retry=1/);
  await reply(calls[1],'new',1110);
  now=1180;await reply(calls[0],'old',990);
  assert.deepEqual(draws,['new']);
  now=1250;next();assert.match(calls.at(-1).path,/after=new/);
  await reply(calls.at(-1),'new',1210);
  now=1470;run('render()');
  assert.equal(run('freshVideo()'),false);
  assert.equal(nodes.media.dataset.buffering,true);
  assert.equal(nodes.overlay.hidden,false);
  assert.equal(nodes.arm.disabled,true);
  run("lease='test';render()");
  assert.equal(nodes.media.dataset.buffering,false);
  run('lease=null');next();
  await reply(calls.at(-1),'expired',1100);
  assert.deepEqual(draws,['new']);
  next();const beforeRestart=calls.at(-1);
  run("syncVideoClock(['b',1.47],1470)");
  await reply(beforeRestart,'wrong-boot',1460);
  assert.deepEqual(draws,['new']);
  next();assert.match(calls.at(-1).path,/boot=b/);
  await reply(calls.at(-1),'fresh',1450);
  assert.deepEqual(draws,['new','fresh']);
  next();const late=calls.at(-1);
  listeners['console-depart']();
  assert.equal(late.signal.aborted,true);
  await reply(late,'cancelled',1460);
  assert.equal(run('freshVideo()'),false);
  listeners['console-resume']();
  await reply(calls.at(-1),'back',1465);
  assert.deepEqual(draws,['new','fresh','back']);
  assert.equal(run('freshVideo()'),true);
})().catch(e=>{console.error(e);process.exitCode=1});
"""
    subprocess.run(['node', '-e', harness], input=script, encoding='utf-8', check=True, timeout=10)
