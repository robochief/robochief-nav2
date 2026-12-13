#!/usr/bin/env python3
# Copyright 2026 TU Dortmund University
# SPDX-License-Identifier: Apache-2.0
"""Live view of the running behaviour tree in a browser: the active node is filled, the way to it
outlined, and every node keeps the colour of its last result.

    ros2 run robochief_nav2_bringup bt_viewer.py [--port 8099] [--no-browser] [tree.xml ...]
    show_bt:=true on nav2 / warehouse.launch.py

Reads only /behavior_tree_log, which bt_navigator publishes anyway, so it can run on the robot or on any
PC in the same ROS domain. The log has node names but not the tree they belong to: the tree is the first
XML (default: all in config/) that has all the names of a log message. Nodes with the same name in one
tree can't be told apart, so name them (a warning lists them). Self-check: bt_viewer.py --test
"""
import argparse
import collections
import glob
import json
import os
import threading
import time
import webbrowser
import xml.etree.ElementTree as ET
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


def load(path):
    """Nodes in document order: name, type, ports, parent index."""
    root = ET.parse(path).getroot()
    trees = {t.get('ID'): t for t in root.iter('BehaviorTree')}
    out = []

    def add(el, parent):
        if el.tag == 'SubTree':
            for child in trees[el.get('ID')]:
                add(child, parent)
            return
        kind = el.get('ID') if el.tag in ('Action', 'Condition', 'Control', 'Decorator') else el.tag
        ports = {k: v for k, v in el.attrib.items() if k not in ('name', 'ID')}
        out.append({'name': el.get('name') or kind, 'type': kind, 'ports': ports, 'parent': parent})
        i = len(out) - 1
        for child in el:
            add(child, i)
    main = trees.get(root.get('main_tree_to_execute')) or next(iter(trees.values()))
    for child in main:
        add(child, -1)
    return out


class State:
    def __init__(self, trees):
        self.trees = trees                                   # file name -> nodes
        self.names = {f: {n['name'] for n in t} for f, t in trees.items()}
        self.tree, self.status, self.version = next(iter(trees), None), {}, 0     # the first until a log comes
        self.changed = threading.Condition()

    def update(self, events):
        """events: (node name, new status)"""
        with self.changed:
            names = {n for n, _ in events}
            if self.tree is None or not names <= self.names[self.tree]:
                fits = [f for f in self.trees if names <= self.names[f]]
                self.tree, self.status = (fits[0] if fits else None), {}
            if self.tree and (self.trees[self.tree][0]['name'], 'RUNNING') in events:
                self.status = {}                             # a new goal: forget the last one's results
            for name, status in events:
                s = self.status.setdefault(name, {'now': 'IDLE', 'last': ''})
                s['now'] = status
                if status in ('SUCCESS', 'FAILURE'):
                    s['last'] = status
            self.version += 1
            self.changed.notify_all()

    def json(self):
        return json.dumps({'tree': self.tree, 'nodes': self.trees.get(self.tree, []), 'status': self.status})


class Handler(BaseHTTPRequestHandler):
    state = None

    def log_message(self, *_):
        pass

    def do_GET(self):
        if self.path == '/events':
            return self.events()
        self.send_response(200 if self.path == '/' else 404)
        self.send_header('Content-Type', 'text/html; charset=utf-8')
        self.end_headers()
        if self.path == '/':
            self.wfile.write(PAGE.encode())

    def events(self):
        self.send_response(200)
        self.send_header('Content-Type', 'text/event-stream')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        seen = -1
        try:
            while True:
                with self.state.changed:
                    self.state.changed.wait_for(lambda: self.state.version != seen, timeout=5)
                    data, seen = self.state.json(), self.state.version
                self.wfile.write(f'data: {data}\n\n'.encode())
                self.wfile.flush()
                time.sleep(0.1)                              # at most 10 updates/s
        except OSError:                                      # browser closed
            pass


PAGE = '''<!DOCTYPE html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>Behaviour tree</title>
<style>
:root{color-scheme:light dark;--bg:#f6f7f9;--box:#fff;--ink:#1c2330;--dim:#667085;--line:#c3c9d4;--run:#1d6fe0;--ok:#238551;--bad:#cc3333}
@media(prefers-color-scheme:dark){:root{--bg:#14181f;--box:#1e242e;--ink:#e8ebf0;--dim:#97a1b3;--line:#3d4656;--run:#4c93f5;--ok:#45a873;--bad:#e8605c}}
body{margin:0;background:var(--bg);color:var(--ink);font:14px system-ui,sans-serif;height:100vh;display:flex;flex-direction:column}
header{padding:12px 18px;display:flex;gap:18px;align-items:baseline;flex-wrap:wrap}
h1{font-size:16px;margin:0}#state{color:var(--dim)}.key{color:var(--dim);margin-left:auto}
.key i{display:inline-block;width:10px;height:10px;border-radius:2px;margin:0 5px 0 14px}
svg{flex:1;min-height:0;width:100%}
rect{fill:var(--box);stroke:var(--line);stroke-width:1.5}path{fill:none;stroke:var(--line);stroke-width:1.5}
text{fill:var(--ink);font-size:13px;font-weight:600}text.sub{fill:var(--dim);font-size:10.5px;font-weight:400}
.SUCCESS rect{stroke:var(--ok)}.FAILURE rect{stroke:var(--bad)}
.SUCCESS .bar{fill:var(--ok)}.FAILURE .bar{fill:var(--bad)}.bar{stroke:none;fill:none}
g.RUNNING rect{stroke:var(--run);stroke-width:2.5}path.RUNNING{stroke:var(--run);stroke-width:2.5}
g.RUNNING .bar{stroke:none;fill:var(--run)}
g.active rect{fill:var(--run)}g.active text{fill:#fff}
</style>
<header><h1 id="tree">Behaviour tree</h1><span id="state">connecting…</span>
<span class="key"><i style="background:var(--run)"></i>running<i style="background:var(--ok)"></i>last result: success<i style="background:var(--bad)"></i>last result: failure</span></header>
<svg id="svg"></svg>
<script>
const W=204,H=46,DX=236,DY=60,NS='http://www.w3.org/2000/svg',$=id=>document.getElementById(id);
let shown=null,els=[];
const el=(p,tag,attrs,text)=>{const e=document.createElementNS(NS,tag);for(const k in attrs)e.setAttribute(k,attrs[k]);if(text!==undefined)e.textContent=text;p.append(e);return e};
const cut=(s,n)=>s.length>n?s.slice(0,n-1)+'…':s;
function draw(nodes){            // left to right; leaves one per row, a parent centred on its children
  const svg=$('svg');svg.replaceChildren();els=[];let row=0,deep=0;
  const kids=nodes.map((_,i)=>nodes.flatMap((n,j)=>n.parent===i?[j]:[])),pos=[];
  const place=(i,d)=>{deep=Math.max(deep,d);kids[i].forEach(k=>place(k,d+1));
    pos[i]=[d*DX,kids[i].length?(pos[kids[i][0]][1]+pos[kids[i].at(-1)][1])/2:row++*DY]};
  nodes.forEach((n,i)=>{if(n.parent<0)place(i,0)});
  nodes.forEach((n,i)=>{const [x,y]=pos[i];let edge=null;
    if(n.parent>=0){const [px,py]=pos[n.parent],a=px+W,m=(a+x)/2;
      edge=el(svg,'path',{d:`M${a} ${py+H/2}C${m} ${py+H/2} ${m} ${y+H/2} ${x} ${y+H/2}`})}
    const g=el(svg,'g',{transform:`translate(${x} ${y})`}),ports=Object.entries(n.ports).map(([k,v])=>k+'='+v).join('  ');
    el(g,'rect',{width:W,height:H,rx:6});el(g,'rect',{class:'bar',x:0,y:8,width:4,height:H-16,rx:2});
    el(g,'text',{x:12,y:19},cut(n.name,26));
    el(g,'text',{x:12,y:35,class:'sub'},cut([n.type!==n.name?n.type:'',ports].filter(Boolean).join('  '),32));
    el(g,'title',{},`${n.name} (${n.type})\\n${ports}`);els[i]={g,edge,leaf:!kids[i].length}});
  svg.setAttribute('viewBox',`-16 -16 ${deep*DX+W+32} ${row*DY-DY+H+32}`);
}
const es=new EventSource('/events');
es.onerror=()=>$('state').textContent='viewer disconnected';
es.onmessage=e=>{const d=JSON.parse(e.data);
  if(d.tree!==shown){shown=d.tree;draw(d.nodes)}
  $('tree').textContent=d.tree||'Behaviour tree';let active=[];
  d.nodes.forEach((n,i)=>{const s=d.status[n.name]||{now:'IDLE',last:''},run=s.now==='RUNNING',c=run?'RUNNING':s.last;
    els[i].g.setAttribute('class',c+(run&&els[i].leaf?' active':''));els[i].edge&&els[i].edge.setAttribute('class',run?'RUNNING':'');
    if(run&&els[i].leaf)active.push(n.name)});
  const root=d.nodes[0]&&d.status[d.nodes[0].name];
  $('state').textContent=active.length?'running: '+active.join(', '):root&&root.last?'finished: '+root.last.toLowerCase():'waiting for a goal'};
</script></html>'''


def test():
    share = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config')
    st = State({f: load(os.path.join(share, f)) for f in ('docking.xml', 'navigate.xml')})
    for f, t in st.trees.items():
        assert len(st.names[f]) == len(t), f'{f}: names not unique'
        assert [n['parent'] for n in t].count(-1) == 1
    st.update([('Navigate', 'RUNNING'), ('FollowPath', 'RUNNING')])
    assert st.tree == 'navigate.xml' and st.status['FollowPath']['now'] == 'RUNNING'
    st.update([('Dock', 'RUNNING'), ('StagingPose', 'SUCCESS'), ('StagingPose', 'IDLE')])
    assert st.tree == 'docking.xml' and st.status['StagingPose'] == {'now': 'IDLE', 'last': 'SUCCESS'}
    st.update([('Dock', 'RUNNING')])
    assert 'StagingPose' not in st.status
    st.update([('NoSuchNode', 'RUNNING')])
    assert st.tree is None and json.loads(st.json())['nodes'] == []
    print('ok')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('trees', nargs='*')
    ap.add_argument('--port', type=int, default=8099)
    ap.add_argument('--no-browser', action='store_true')
    ap.add_argument('--test', action='store_true')
    args, ros_args = ap.parse_known_args()
    if args.test:
        return test()
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from nav2_msgs.msg import BehaviorTreeLog
    rclpy.init(args=ros_args)
    node = rclpy.create_node('bt_viewer')
    files = args.trees or sorted(glob.glob(os.path.join(
        get_package_share_directory('robochief_nav2_bringup'), 'config', '*.xml')))
    state = Handler.state = State({os.path.basename(f): load(f) for f in files})
    for f, t in state.trees.items():
        twice = [n for n, c in collections.Counter(n['name'] for n in t).items() if c > 1]
        if twice:
            node.get_logger().warn(f'{f}: {", ".join(twice)}: same name more than once, they light up together')

    def log(msg):
        state.update([(e.node_name, e.current_status) for e in msg.event_log])
        if state.tree is None:
            node.get_logger().warn(f'no XML has all of: {", ".join({e.node_name for e in msg.event_log})}',
                                   throttle_duration_sec=5.0)
    node.create_subscription(BehaviorTreeLog, 'behavior_tree_log', log, 50)
    server = ThreadingHTTPServer(('', args.port), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f'behaviour tree: http://{os.uname().nodename}:{args.port}/')
    if os.environ.get('DISPLAY') and not args.no_browser:
        webbrowser.open(f'http://localhost:{args.port}/')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
