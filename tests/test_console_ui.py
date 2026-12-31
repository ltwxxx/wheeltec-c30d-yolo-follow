"""Check navigation, controls and scripts in both web services without hardware."""

from html.parser import HTMLParser
import re
import shutil
import subprocess

from jinja2 import Environment, FileSystemLoader, StrictUndefined
import pytest

from runtime_paths import TEMPLATES_DIR


templates = Environment(loader=FileSystemLoader(TEMPLATES_DIR), undefined=StrictUndefined, autoescape=True)
PAGES = {
    'follow.html': '/',
    'teleop.html': '/teleop',
    'lab_mapper.html': '/lab',
    'room.html': '/room',
    'paper.html': 'http://127.0.0.1:8770/',
}


class Console(HTMLParser):
    def __init__(self, edge=True, name='follow.html'):
        super().__init__()
        self.ids = {}
        self.references = []
        self.links = []
        context = {}
        if name == 'follow.html':
            context = dict(edge=edge, max_speed=.25, follow_distance=.30, trial_speed=.04, trial_seconds=10)
        elif name == 'teleop.html':
            context = dict(video_timeout_ms=350)
        self.html = templates.get_template(name).render(**context)
        self.feed(self.html)

    def handle_starttag(self, tag, attrs):
        fields = dict(attrs)
        if 'id' in fields:
            assert fields['id'] not in self.ids
            self.ids[fields['id']] = fields
        for key in ('for', 'aria-controls', 'aria-labelledby'):
            self.references.extend(fields.get(key, '').split())
        href = fields.get('href', '')
        if tag == 'a' and fields.get('class') == 'link':
            self.links.append((href, fields.get('aria-current')))
        if href.startswith('#'):
            self.references.append(href[1:])


@pytest.mark.parametrize('edge', [True, False])
def test_console_modes_keep_stop_reachable_and_launches_locked_until_status(edge):
    view = Console(edge)
    assert not set(view.references) - set(view.ids)
    assert view.ids['stop']['aria-keyshortcuts'] == 'Escape'
    assert not {'hidden', 'disabled'} & view.ids['stop'].keys()
    assert 'disabled' in view.ids['start']
    assert 'disabled' in view.ids['detection-toggle']
    assert {'focus', 'guides', 'theme', 'camera-message', 'action-error', 'follow-status'} <= view.ids.keys()
    if edge:
        for name in ('start-unlocked', 'passage-drive', 'passage-watch', 'search-start',
                     'search-patrol', 'remember', 'model-pause', 'model-resume'):
            assert 'disabled' in view.ids[name]
        for name in ('passage-drive', 'search-patrol', 'model-panel'):
            assert 'hidden' in view.ids[name]
        assert view.ids['video']['data-snapshots'] == '1'
        assert all('sector-' + side in view.ids for side in ('front', 'left', 'right', 'rear'))
    else:
        assert view.links == [('/', 'page')]
        assert not {'start-unlocked', 'mode-search', 'passage-drive', 'model-panel'} & view.ids.keys()
        assert view.ids['video']['src'] == '/video'


@pytest.mark.parametrize('name', PAGES)
def test_workspace_navigation_and_controls(name):
    view = Console(name=name)
    assert not set(view.references) - set(view.ids)
    origin = 'http://127.0.0.1:8769' if name == 'paper.html' else ''
    assert view.links == [
        (origin + path if path.startswith('/') else path, 'page' if page == name else None)
        for page, path in PAGES.items()
    ]
    assert {'theme', 'theme-init'} <= view.ids.keys()
    if name == 'teleop.html':
        assert 'disabled' in view.ids['arm']
        assert not {'hidden', 'disabled'} & view.ids['stop'].keys()
        assert {'camera', 'fullscreen', 'record', 'trail', 'export'} <= view.ids.keys()
    elif name == 'lab_mapper.html':
        assert 'disabled' in view.ids['xp-drive']
        assert not {'hidden', 'disabled'} & view.ids['xp-stop'].keys()
        assert {'xp-map', 'xp-rehearse', 'model', 'export'} <= view.ids.keys()
    elif name == 'room.html':
        assert all('disabled' in view.ids[key] for key in ('add', 'undo', 'save', 'initial'))
    elif name == 'paper.html':
        assert {'liveTab', 'reviewTab', 'editor', 'record', 'tryModel'} <= view.ids.keys()


@pytest.mark.skipif(not shutil.which('node'), reason='Node.js required to check browser scripts')
@pytest.mark.parametrize('name,edge', [(name, True) for name in PAGES] + [('follow.html', False)])
def test_console_scripts_parse_after_rendering(name, edge):
    view = Console(edge, name)
    scripts = re.findall(r'<script\b[^>]*>(.*?)</script>', view.html, re.DOTALL)
    assert scripts
    subprocess.run(['node', '--check'], input='\n'.join(scripts), encoding='utf-8', check=True)


@pytest.mark.skipif(not shutil.which('node'), reason='Node.js required for navigation events')
def test_navigation_suspends_previews_only_for_confirmed_same_tab_clicks():
    script = re.search(r'<script id="navigation">(.*?)</script>', Console().html, re.DOTALL).group(1)
    harness = r"""
const assert = require('node:assert/strict');
const events = [], handlers = {}, reads = [];
let resume;
const link = {
  hasAttribute(){return false},
  setAttribute(name, value){this[name]=value},
  removeAttribute(name){delete this[name]}
};
require('node:vm').runInNewContext(require('node:fs').readFileSync(0,'utf8'), {
  window:{
    addEventListener(name, fn){handlers[name]=fn},
    dispatchEvent(e){events.push(e.type)}
  },
  Event:class{constructor(type){this.type=type}},
  document:{hidden:false}, location:{protocol:'https:',pathname:'/direct'},
  AbortSignal, fetch:async(path,opts)=>reads.push([path,opts.method||'GET']),
  clearTimeout(){}, setTimeout(fn){resume=fn}
});
const click = args=>handlers.click({target:{closest:()=>link}, ...args});
click({defaultPrevented:true}); // Direct control has deliberately blocked the switch.
click({ctrlKey:true});click({metaKey:true});click({button:1});
assert.deepEqual(events,[]);
click({});
assert.equal(link['aria-busy'],'true');
assert.deepEqual(events,['console-depart']);
resume(); // The user cancelled navigation.
assert.equal(link['aria-busy'],undefined);
click({});handlers.pageshow();handlers.pageshow();
assert.deepEqual(events,['console-depart','console-resume','console-depart','console-resume']);
handlers['console-unauthorized']();handlers['console-unauthorized']();
assert.deepEqual(reads,[['/direct','GET']]);
"""
    subprocess.run(['node', '-e', harness], input=script, encoding='utf-8', check=True, timeout=10)
